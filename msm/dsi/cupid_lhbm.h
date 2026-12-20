/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2026 The KleeUI Project
 *
 * Xiaomi 12 L3 local fingerprint illumination. Include from dsi_panel.c to
 * share the checked DSI packet parser, not its ESD state. Only commands from
 * the selected L3 panel's device tree are accepted. No DCS passthrough.
 */
#include <linux/fs.h>
#include <linux/poll.h>
#include <linux/soc/qcom/smem.h>
#include <linux/uaccess.h>
#include "cupid_mi_disp.h"
#include "cupid_l3_alpha.h"

#define CUPID_LHBM_ON "mi,mdss-dsi-local-hbm-normal-white-1000nit-command"
#define CUPID_LHBM_OFF "mi,mdss-dsi-local-hbm-off-to-normal-command"
#define CUPID_LHBM_SMEM 498
#define CUPID_LHBM_TIMEOUT_MS 2500

struct cupid_event {
	struct disp_event header;
	__u32 value;
};

struct cupid_client {
	wait_queue_head_t wait;
	struct mutex read_lock;
	struct cupid_event reading;
	unsigned int offset;
	bool pending;
	bool detached;
	u32 value;
};

/* Lifetime -> panel_lock -> event_lock. Panel callbacks never take lifetime. */
static DEFINE_MUTEX(cupid_bind_lock);
static DEFINE_MUTEX(cupid_lifetime);
static DEFINE_MUTEX(cupid_event_lock);
static struct dsi_panel *cupid_panel;
static struct class *cupid_class;
static int cupid_major;
static struct cupid_client *cupid_listener;
static struct cupid_client *cupid_owner;
static struct dsi_panel_cmd_set cupid_off;
static u32 cupid_dbv;
static bool cupid_suspended;
static unsigned long cupid_deadline;
static unsigned int cupid_retries;
static void cupid_timeout(struct work_struct *work);
static DECLARE_DELAYED_WORK(cupid_guard, cupid_timeout);

static void cupid_notify(u32 ready)
{
	mutex_lock(&cupid_event_lock);
	if (cupid_listener) {
		cupid_listener->value = ready;
		WRITE_ONCE(cupid_listener->pending, true);
		wake_up_interruptible(&cupid_listener->wait);
	}
	mutex_unlock(&cupid_event_lock);
}

static int cupid_send(struct dsi_panel *panel, const struct dsi_panel_cmd_set *set)
{
	u32 i;
	int ret;

	for (i = 0; i < set->count; i++) {
		struct dsi_cmd_desc cmd = set->cmds[i];

		if (atomic_read(&panel->esd_recovery_pending))
			return -EAGAIN;
		if (set->state == DSI_CMD_SET_STATE_LP)
			cmd.msg.flags |= MIPI_DSI_MSG_USE_LPM;
		ret = dsi_host_transfer_sub(panel->host, &cmd);
		if (ret < 0)
			return ret;
		if (cmd.post_wait_ms)
			usleep_range(cmd.post_wait_ms * 1000,
				     cmd.post_wait_ms * 1000 + 10);
	}
	return atomic_read(&panel->esd_recovery_pending) ? -EAGAIN : 0;
}

/* All panel operations below run with the existing DSI panel mutex held. */
static void cupid_idle_locked(void)
{
	cupid_owner = NULL;
	cancel_delayed_work(&cupid_guard);
	dsi_panel_esd_cmds_release(&cupid_off);
	cupid_notify(LOCAL_HBM_UI_NONE);
}

static int cupid_off_locked(struct dsi_panel *panel)
{
	u8 *dbv;
	int ret = 0;

	if (!cupid_off.count)
		return 0;
	if (panel->panel_initialized && !cupid_suspended && panel->host) {
		dbv = (u8 *)cupid_off.cmds[1].msg.tx_buf;
		dbv[1] = cupid_dbv >> 8;
		dbv[2] = cupid_dbv & 0xff;
		ret = cupid_send(panel, &cupid_off);
		if (ret < 0 && cupid_retries++ < 2) {
			cupid_owner = NULL;
			cupid_deadline = jiffies + msecs_to_jiffies(50);
			mod_delayed_work(system_wq, &cupid_guard, msecs_to_jiffies(50));
			return ret;
		}
		if (ret < 0)
			DSI_ERR("L3 fingerprint illumination stop failed: %d\n", ret);
	}
	cupid_idle_locked();
	return ret;
}

static void cupid_suspend_locked(struct dsi_panel *panel)
{
	if (READ_ONCE(cupid_panel) != panel)
		return;
	if (cupid_off_locked(panel) && cupid_off.count)
		cupid_idle_locked();
	cupid_suspended = true;
}

static void cupid_timeout(struct work_struct *work)
{
	mutex_lock(&cupid_lifetime);
	if (cupid_panel) {
		mutex_lock(&cupid_panel->panel_lock);
		if (cupid_off.count) {
			unsigned long now = jiffies;

			if (time_after_eq(now, cupid_deadline))
				cupid_off_locked(cupid_panel);
			else
				mod_delayed_work(system_wq, &cupid_guard,
						 cupid_deadline - now);
		}
		mutex_unlock(&cupid_panel->panel_lock);
	}
	mutex_unlock(&cupid_lifetime);
}

/* L3 bootloader table: 6 bytes white/flat, then 6 white/normal.
 * If the panel has no valid factory calibration, keep the DT defaults. */
static void cupid_calibrate(u8 *rgb)
{
	size_t size = 0;
	const u8 *table = qcom_smem_get(QCOM_SMEM_HOST_ANY,
					 CUPID_LHBM_SMEM, &size);
	int i;

	if (IS_ERR_OR_NULL(table) || size < 12)
		return;
	for (i = 6; i < 12; i += 2)
		if (table[i] > 0x0f || !(table[i] | table[i + 1]))
			return;
	memcpy(rgb, table + 6, 6);
}

static int cupid_get_sets(struct dsi_panel *panel, struct dsi_panel_cmd_set *on)
{
	struct dsi_parser_utils utils = *dsi_parser_get_of_utils();
	struct device_node *timings, *child;
	u32 hz, fps = panel->cur_mode->timing.refresh_rate;
	int ret = -ENOENT;

	timings = of_get_child_by_name(panel->panel_of_node,
					"qcom,mdss-dsi-display-timings");
	if (!timings)
		return -ENOENT;
	for_each_child_of_node(timings, child) {
		if (of_property_read_u32(child, "qcom,mdss-dsi-panel-framerate", &hz)
		    || hz != fps)
			continue;
		utils.data = child;
		ret = dsi_panel_parse_esd_cmds(on, &utils, CUPID_LHBM_ON,
					       CUPID_LHBM_ON "-state", false);
		if (!ret)
			ret = dsi_panel_parse_esd_cmds(&cupid_off, &utils,
						       CUPID_LHBM_OFF,
						       CUPID_LHBM_OFF "-state", false);
		of_node_put(child);
		break;
	}
	of_node_put(timings);
	return ret;
}

static bool cupid_register_is(struct dsi_cmd_desc *cmd, u8 reg, size_t length)
{
	const u8 *buf = cmd->msg.tx_buf;

	return cmd->msg.tx_len == length && buf && buf[0] == reg;
}

static int cupid_on_locked(struct dsi_panel *panel, struct cupid_client *client)
{
	struct dsi_panel_cmd_set on = {0};
	u16 alpha;
	u8 *payload;
	int ret;

	if (cupid_off.count)
		return cupid_owner == client ? 0 : -EBUSY;
	if (!panel->panel_initialized || !panel->cur_mode || !panel->host ||
	    panel->power_mode == SDE_MODE_DPMS_LP1 ||
	    panel->power_mode == SDE_MODE_DPMS_LP2 ||
	    cupid_suspended || atomic_read(&panel->esd_recovery_pending) ||
	    !cupid_dbv || cupid_dbv >= ARRAY_SIZE(aa_alpha_set))
		return -EAGAIN;
	mutex_lock(&cupid_event_lock);
	ret = cupid_listener ? 0 : -ENOTCONN;
	mutex_unlock(&cupid_event_lock);
	if (ret)
		return ret;

	ret = cupid_get_sets(panel, &on);
	if (ret)
		goto free_sets;
	if (on.count != 7 || cupid_off.count != 3 ||
	    !cupid_register_is(&on.cmds[2], 0xd0, 7) ||
	    !cupid_register_is(&on.cmds[4], 0x87, 3) ||
	    !cupid_register_is(&cupid_off.cmds[1], 0x51, 3) ||
	    !cupid_register_is(&cupid_off.cmds[2], 0x87, 4)) {
		ret = -EINVAL;
		goto free_sets;
	}
	cupid_calibrate((u8 *)on.cmds[2].msg.tx_buf + 1);
	alpha = aa_alpha_set[cupid_dbv];
	payload = (u8 *)on.cmds[4].msg.tx_buf;
	payload[1] = (alpha >> 8) & 0xf;
	payload[2] = alpha & 0xff;
	cupid_retries = 0;
	ret = cupid_send(panel, &on);
	dsi_panel_esd_cmds_release(&on);
	if (ret) {
		cupid_off_locked(panel);
		return ret;
	}
	cupid_owner = client;
	cupid_deadline = jiffies + msecs_to_jiffies(CUPID_LHBM_TIMEOUT_MS);
	mod_delayed_work(system_wq, &cupid_guard, msecs_to_jiffies(CUPID_LHBM_TIMEOUT_MS));
	cupid_notify(LOCAL_HBM_UI_READY);
	return 0;
free_sets:
	dsi_panel_esd_cmds_release(&on);
	dsi_panel_esd_cmds_release(&cupid_off);
	return ret;
}

static long cupid_ioctl(struct file *file, unsigned int op, unsigned long arg)
{
	struct cupid_client *client = file->private_data;
	struct disp_event_req event;
	struct disp_local_hbm_req request;
	int ret = 0;

	if (READ_ONCE(client->detached))
		return -ENODEV;
	if (op == MI_DISP_IOCTL_REGISTER_EVENT || op == MI_DISP_IOCTL_DEREGISTER_EVENT) {
		if (copy_from_user(&event, (void __user *)arg, sizeof(event)))
			return -EFAULT;
		if (event.base.disp_id != MI_DISP_PRIMARY || event.base.flag ||
		    event.type != MI_DISP_EVENT_FOD)
			return -EINVAL;
		mutex_lock(&cupid_event_lock);
		if (client->detached)
			ret = -ENODEV;
		else if (cupid_listener && cupid_listener != client)
			ret = -EBUSY;
		else
			cupid_listener = op == MI_DISP_IOCTL_REGISTER_EVENT ? client : NULL;
		mutex_unlock(&cupid_event_lock);
		return ret;
	}
	if (op != MI_DISP_IOCTL_SET_LOCAL_HBM)
		return -ENOTTY;
	if (copy_from_user(&request, (void __user *)arg, sizeof(request)))
		return -EFAULT;
	if (request.base.disp_id != MI_DISP_PRIMARY || request.base.flag)
		return -EINVAL;

	mutex_lock(&cupid_lifetime);
	if (!cupid_panel) {
		ret = -ENODEV;
		goto unlock;
	}
	mutex_lock(&cupid_panel->panel_lock);
	switch (request.local_hbm_value) {
	case LHBM_TARGET_BRIGHTNESS_WHITE_1000NIT:
		ret = cupid_on_locked(cupid_panel, client);
		break;
	case LHBM_TARGET_BRIGHTNESS_OFF_FINGER_UP:
	case LHBM_TARGET_BRIGHTNESS_OFF_AUTH_STOP:
		ret = cupid_off_locked(cupid_panel);
		break;
	default:
		ret = -EINVAL;
	}
	mutex_unlock(&cupid_panel->panel_lock);
unlock:
	mutex_unlock(&cupid_lifetime);
	return ret;
}

static __poll_t cupid_poll(struct file *file, poll_table *wait)
{
	struct cupid_client *client = file->private_data;

	poll_wait(file, &client->wait, wait);
	if (READ_ONCE(client->detached))
		return EPOLLERR | EPOLLHUP;
	if (READ_ONCE(client->pending) ||
	    READ_ONCE(client->offset) < sizeof(client->reading))
		return EPOLLIN | EPOLLRDNORM;
	return 0;
}

/* The HAL reads header and payload separately. Do not replace a message
 * mid-read with the following state transition. */
static ssize_t cupid_read(struct file *file, char __user *dst, size_t len, loff_t *pos)
{
	struct cupid_client *client = file->private_data;
	ssize_t ret;

	if (!len)
		return 0;
	if (mutex_lock_interruptible(&client->read_lock))
		return -ERESTARTSYS;
	if (client->offset == sizeof(client->reading)) {
		if (file->f_flags & O_NONBLOCK && !READ_ONCE(client->pending)) {
			ret = -EAGAIN;
			goto out;
		}
		ret = wait_event_interruptible(client->wait,
				READ_ONCE(client->pending) || READ_ONCE(client->detached));
		if (ret)
			goto out;
		mutex_lock(&cupid_event_lock);
		if (client->detached) {
			mutex_unlock(&cupid_event_lock);
			ret = -ENODEV;
			goto out;
		}
		client->reading.header.disp_id = MI_DISP_PRIMARY;
		client->reading.header.type = MI_DISP_EVENT_FOD;
		client->reading.header.length = sizeof(client->reading);
		client->reading.value = client->value;
		WRITE_ONCE(client->offset, 0);
		WRITE_ONCE(client->pending, false);
		mutex_unlock(&cupid_event_lock);
	}
	len = min(len, sizeof(client->reading) - client->offset);
	if (copy_to_user(dst, (u8 *)&client->reading + client->offset, len))
		ret = -EFAULT;
	else {
		WRITE_ONCE(client->offset, client->offset + len);
		ret = len;
	}
out:
	mutex_unlock(&client->read_lock);
	return ret;
}

static int cupid_open(struct inode *inode, struct file *file)
{
	struct cupid_client *client = kzalloc(sizeof(*client), GFP_KERNEL);

	if (!client)
		return -ENOMEM;
	mutex_init(&client->read_lock);
	init_waitqueue_head(&client->wait);
	client->offset = sizeof(client->reading);
	file->private_data = client;
	return nonseekable_open(inode, file);
}

static int cupid_release(struct inode *inode, struct file *file)
{
	struct cupid_client *client = file->private_data;
	bool listener;

	mutex_lock(&cupid_lifetime);
	mutex_lock(&cupid_event_lock);
	listener = cupid_listener == client;
	if (listener)
		cupid_listener = NULL;
	mutex_unlock(&cupid_event_lock);
	if (cupid_panel) {
		mutex_lock(&cupid_panel->panel_lock);
		if (listener || cupid_owner == client)
			cupid_off_locked(cupid_panel);
		mutex_unlock(&cupid_panel->panel_lock);
	}
	mutex_unlock(&cupid_lifetime);
	kfree(client);
	return 0;
}

static const struct file_operations cupid_ops = {
	.owner = THIS_MODULE,
	.open = cupid_open,
	.release = cupid_release,
	.read = cupid_read,
	.poll = cupid_poll,
	.unlocked_ioctl = cupid_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = compat_ptr_ioctl,
#endif
	.llseek = no_llseek,
};

static void cupid_register(struct dsi_panel *panel)
{
	u32 id[2];
	struct device *dev;

	if (!panel->panel_of_node ||
	    of_property_read_u32_array(panel->panel_of_node, "mi,panel-id", id, 2) ||
	    id[0] != 0x4c33 || id[1] != 0x420200 ||
	    !of_property_read_bool(panel->panel_of_node, "mi,local-hbm-enabled"))
		return;
	mutex_lock(&cupid_bind_lock);
	mutex_lock(&cupid_lifetime);
	if (cupid_panel)
		goto out;
	cupid_major = register_chrdev(0, "mi_display", &cupid_ops);
	if (cupid_major < 0)
		goto fail;
	cupid_class = class_create(THIS_MODULE, "mi_display");
	if (IS_ERR(cupid_class))
		goto unreg;
	cupid_dbv = 0;
	cupid_suspended = false;
	dev = device_create(cupid_class, NULL, MKDEV(cupid_major, 0), NULL, "disp_feature");
	if (IS_ERR(dev))
		goto destroy;
	WRITE_ONCE(cupid_panel, panel);
	goto out;
destroy:
	class_destroy(cupid_class);
unreg:
	unregister_chrdev(cupid_major, "mi_display");
fail:
	DSI_ERR("L3 illumination interface unavailable\n");
out:
	mutex_unlock(&cupid_lifetime);
	mutex_unlock(&cupid_bind_lock);
}

void dsi_panel_unregister_cupid_fod(struct dsi_panel *panel)
{
	if (!panel)
		return;
	mutex_lock(&cupid_bind_lock);
	mutex_lock(&cupid_lifetime);
	if (cupid_panel != panel) {
		mutex_unlock(&cupid_lifetime);
		mutex_unlock(&cupid_bind_lock);
		return;
	}
	mutex_lock(&panel->panel_lock);
	cupid_suspend_locked(panel);
	WRITE_ONCE(cupid_panel, NULL);
	mutex_unlock(&panel->panel_lock);
	mutex_lock(&cupid_event_lock);
	if (cupid_listener) {
		WRITE_ONCE(cupid_listener->detached, true);
		wake_up_interruptible(&cupid_listener->wait);
		cupid_listener = NULL;
	}
	mutex_unlock(&cupid_event_lock);
	device_destroy(cupid_class, MKDEV(cupid_major, 0));
	class_destroy(cupid_class);
	unregister_chrdev(cupid_major, "mi_display");
	mutex_unlock(&cupid_lifetime);
	cancel_delayed_work_sync(&cupid_guard);
	mutex_unlock(&cupid_bind_lock);
}

static void cupid_backlight_locked(struct dsi_panel *panel, u32 level)
{
	if (READ_ONCE(cupid_panel) == panel) {
		cupid_dbv = level;
		if (!level)
			cupid_off_locked(panel);
	}
}
