/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_MD1_CONTROL_H
#define __MT6763_MD1_CONTROL_H

/* The control file can outlive the platform device on driver removal. */
struct md1_control {
	struct miscdevice misc;
	struct kref ref;
	struct mutex owner;
	struct mt6763_md1 *md;
};

static void md1_control_free(struct kref *ref)
{
	kfree(container_of(ref, struct md1_control, ref));
}

static int md1_control_open(struct inode *inode, struct file *file)
{
	struct md1_control *ctl = container_of(file->private_data, struct md1_control, misc);

	/* misc_open() serializes the first reference against misc_deregister(). */
	kref_get(&ctl->ref);
	file->private_data = ctl;
	return nonseekable_open(inode, file);
}

static int md1_control_release(struct inode *inode, struct file *file)
{
	struct md1_control *ctl = file->private_data;

	kref_put(&ctl->ref, md1_control_free);
	return 0;
}

static int md1_control_check(struct mt6763_md1 *md)
{
	struct mt6763_ccci_layout layout;
	int ret;

	guard(mutex)(&md->lock);
	if (!of_machine_is_compatible("volla,yggdrasil"))
		return -ENODEV;
	for (unsigned int i = 0; i < TAINT_FLAGS_COUNT; i++)
		if (test_taint(i))
			return -EUCLEAN;
	if (READ_ONCE(md->blocked))
		return -ERFKILL;
	if (READ_ONCE(md->suspending) || md->fault || md->state != MD1_STATE_OFF ||
	    !md1_idle(md) || !md1_gated(md))
		return -EHOSTDOWN;

	ret = mt6763_ccci_snapshot(md->handoff, &layout);
	if (ret)
		return ret;
	if (!layout.emi_checked || layout.emi_invalid || layout.emi_overlaps ||
	    layout.emi_grants || !layout.ap_checked || layout.consumed != md->restartable)
		return -EACCES;
	if (!md->policy.attempted) {
		/*
		 * The connectivity driver may still be probing. With only
		 * the LK regions present, defer startup without acknowledging
		 * the inherited fault. Reject a partial layout as before.
		 */
		if (layout.ap_empty && layout.emi_active == 0x71fe0b)
			return -EHOSTDOWN;
		return layout.ap_empty && layout.emi_active == 0x1f1fe0b ? 0 : -EACCES;
	}
	if (md->policy.groups != 3 || md->policy.violation || !layout.ap_protected ||
	    layout.emi_active != 0x81f1fe0b)
		return -EACCES;
	return 0;
}

static int md1_managed_prepare(struct mt6763_md1 *md)
{
	int ret;

	ret = md1_control_check(md);
	if (ret)
		return ret;

	if (!md->policy.attempted) {
		/* Only the exact A9 probe-time AP read may be acknowledged. */
		ret = md1_run_request(md, MD1_BOOT_FAULT, 0, 0, NULL);
		if (ret)
			return ret;
		ret = md1_run_request(md, MD1_AUDIT, 0, 0, NULL);
		if (ret)
			return ret;
		ret = md1_run_request(md, MD1_LOCKS, 0, 0, NULL);
		if (ret != -EACCES || md->locks.applied || md->locks.failed ||
		    md->locks.denied != MD1_REQUIRED_LOCKS)
			return ret ?: -EACCES;
		ret = md1_control_check(md);
		if (ret)
			return ret;
		ret = md1_run_request(md, MD1_PROTECT, 0, 0, NULL);
		if (ret)
			return ret;
	}

	/*
	 * After deep sleep VMODEM can still be at the sleep voltage. Only
	 * the isolated turn can restore a qualified session's saved voltage
	 * after checking the AP policy. A standalone audit requires the
	 * active voltage and would reject the restart before that point.
	 */
	if (!md->restartable) {
		ret = md1_run_request(md, MD1_AUDIT, 0, 0, NULL);
		if (ret)
			return ret;
	}
	ret = md1_run_request(md, MD1_A9_TURN, 0, 0, NULL);
	if (ret)
		return ret;
	if (!md->turn_verified || md->confirmed != MD1_A9_LOCKS || md->events ||
	    md->released || md->hw.wdt_before != 0x33 || md->hw.wdt_after != 0x30 ||
	    md->hw.boot_before || md->hw.boot_after)
		return -EACCES;
	return md1_control_check(md);
}

static long md1_control_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct md1_control *ctl = file->private_data;
	int fd;

	if (!capable(CAP_SYS_ADMIN) || !capable(CAP_NET_ADMIN))
		return -EPERM;
	ACQUIRE(mutex_try, owner)(&ctl->owner);
	if (ACQUIRE_ERR(mutex_try, &owner))
		return -EBUSY;
	if (!ctl->md)
		return -ENODEV;

	switch (cmd) {
	case MT6293_CHECK:
		return md1_control_check(ctl->md);
	case MT6293_RUN:
		if (!(file->f_mode & FMODE_WRITE))
			return -EBADF;
		if (get_user(fd, (int __user *)arg))
			return -EFAULT;
		return md1_session_run(ctl->md, fd, true, true);
	default:
		return -ENOTTY;
	}
}

static const struct file_operations md1_control_ops = {
	.owner = THIS_MODULE,
	.open = md1_control_open,
	.release = md1_control_release,
	.unlocked_ioctl = md1_control_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static int md1_control_register(struct mt6763_md1 *md)
{
	struct md1_control *ctl;
	int ret;

	ctl = kzalloc_obj(*ctl);
	if (!ctl)
		return -ENOMEM;
	ctl->md = md;
	kref_init(&ctl->ref);
	mutex_init(&ctl->owner);
	ctl->misc.minor = MISC_DYNAMIC_MINOR;
	ctl->misc.name = "mt6293-md1";
	ctl->misc.mode = 0600;
	ctl->misc.fops = &md1_control_ops;
	ctl->misc.parent = md->dev;
	md->ctl = ctl;
	ret = misc_register(&ctl->misc);
	if (ret)
		kref_put(&ctl->ref, md1_control_free);
	return ret;
}

static void md1_control_unregister(struct mt6763_md1 *md)
{
	struct md1_control *ctl = md->ctl;

	misc_deregister(&ctl->misc);
	scoped_guard(mutex, &ctl->owner)
		ctl->md = NULL;
	kref_put(&ctl->ref, md1_control_free);
}

#endif
