// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2020-21 Intel Corporation.
 */

#include <linux/ctype.h>
#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/mutex.h>
#include <linux/sizes.h>
#include <linux/unaligned.h>

#include "iosm_ipc_chnl_cfg.h"
#include "iosm_ipc_devlink.h"
#include "iosm_ipc_flash.h"
#include "iosm_ipc_hbi.h"
#include "iosm_ipc_imem.h"
#include "iosm_ipc_rti.h"
#include "iosm_ipc_port.h"
#include "iosm_ipc_protocol.h"
#include "iosm_ipc_trace.h"
#include "iosm_ipc_debugfs.h"

static bool auto_flash;
static struct iosm_imem *auto_flash_imem;
static DEFINE_MUTEX(auto_flash_lock);

/* Apple ICE16's default runtime profile uses 32 TDs for AT on pipes 8/9.
 * Generic four-entry opens received completion ERROR on D111; keep this
 * controlled ring-count experiment separate from the generic modem profile.
 */
static bool probe_apple_at_ring;
module_param(probe_apple_at_ring, bool, 0644);
MODULE_PARM_DESC(probe_apple_at_ring,
		 "Use 32 TDs on runtime AT pipes 8/9; set before entering RUN");

/* Apple ARI on 2/3 uses 32 TDs and packed oc/reliable flags, unlike the
 * generic XMMRPC profile. Keep this first transport-open experiment opt-in.
 */
bool iosm_probe_apple_ari;
module_param_named(probe_apple_ari, iosm_probe_apple_ari, bool, 0644);
MODULE_PARM_DESC(probe_apple_ari,
		 "Use Apple's 32-entry oc/reliable ARI profile on RUN pipes 2/3");

/* Check the wwan ips if it is valid with Channel as input. */
static int ipc_imem_check_wwan_ips(struct ipc_mem_channel *chnl)
{
	if (chnl)
		return chnl->ctype == IPC_CTYPE_WWAN &&
		       chnl->if_id == IPC_MEM_MUX_IP_CH_IF_ID;
	return false;
}

static int ipc_imem_msg_send_device_sleep(struct iosm_imem *ipc_imem, u32 state)
{
	union ipc_msg_prep_args prep_args = {
		.sleep.target = 1,
		.sleep.state = state,
	};

	ipc_imem->device_sleep = state;

	return ipc_protocol_tq_msg_send(ipc_imem->ipc_protocol,
					IPC_MSG_PREP_SLEEP, &prep_args, NULL);
}

static bool ipc_imem_dl_skb_alloc(struct iosm_imem *ipc_imem,
				  struct ipc_pipe *pipe)
{
	/* limit max. nr of entries */
	if (pipe->nr_of_queued_entries >= pipe->max_nr_of_queued_entries)
		return false;

	return ipc_protocol_dl_td_prepare(ipc_imem->ipc_protocol, pipe);
}

/* This timer handler will retry DL buff allocation if a pipe has no free buf
 * and gives doorbell if TD is available
 */
static int ipc_imem_tq_td_alloc_timer(struct iosm_imem *ipc_imem, int arg,
				      void *msg, size_t size)
{
	bool new_buffers_available = false;
	bool retry_allocation = false;
	int i;

	for (i = 0; i < IPC_MEM_MAX_CHANNELS; i++) {
		struct ipc_pipe *pipe = &ipc_imem->channels[i].dl_pipe;

		if (!pipe->is_open || pipe->nr_of_queued_entries > 0)
			continue;

		while (ipc_imem_dl_skb_alloc(ipc_imem, pipe))
			new_buffers_available = true;

		if (pipe->nr_of_queued_entries == 0)
			retry_allocation = true;
	}

	if (new_buffers_available)
		ipc_protocol_doorbell_trigger(ipc_imem->ipc_protocol,
					      IPC_HP_DL_PROCESS);

	if (retry_allocation) {
		ipc_imem->hrtimer_period =
		ktime_set(0, IPC_TD_ALLOC_TIMER_PERIOD_MS * 1000 * 1000ULL);
		if (!hrtimer_active(&ipc_imem->td_alloc_timer))
			hrtimer_start(&ipc_imem->td_alloc_timer,
				      ipc_imem->hrtimer_period,
				      HRTIMER_MODE_REL);
	}
	return 0;
}

static enum hrtimer_restart ipc_imem_td_alloc_timer_cb(struct hrtimer *hr_timer)
{
	struct iosm_imem *ipc_imem =
		container_of(hr_timer, struct iosm_imem, td_alloc_timer);
	/* Post an async tasklet event to trigger HP update Doorbell */
	ipc_task_queue_send_task(ipc_imem, ipc_imem_tq_td_alloc_timer, 0, NULL,
				 0, false);
	return HRTIMER_NORESTART;
}

/* Fast update timer tasklet handler to trigger HP update */
static int ipc_imem_tq_fast_update_timer_cb(struct iosm_imem *ipc_imem, int arg,
					    void *msg, size_t size)
{
	ipc_protocol_doorbell_trigger(ipc_imem->ipc_protocol,
				      IPC_HP_FAST_TD_UPD_TMR);

	return 0;
}

static enum hrtimer_restart
ipc_imem_fast_update_timer_cb(struct hrtimer *hr_timer)
{
	struct iosm_imem *ipc_imem =
		container_of(hr_timer, struct iosm_imem, fast_update_timer);
	/* Post an async tasklet event to trigger HP update Doorbell */
	ipc_task_queue_send_task(ipc_imem, ipc_imem_tq_fast_update_timer_cb, 0,
				 NULL, 0, false);
	return HRTIMER_NORESTART;
}

static int ipc_imem_tq_adb_timer_cb(struct iosm_imem *ipc_imem, int arg,
				    void *msg, size_t size)
{
	ipc_mux_ul_adb_finish(ipc_imem->mux);
	return 0;
}

static enum hrtimer_restart
ipc_imem_adb_timer_cb(struct hrtimer *hr_timer)
{
	struct iosm_imem *ipc_imem =
		container_of(hr_timer, struct iosm_imem, adb_timer);

	ipc_task_queue_send_task(ipc_imem, ipc_imem_tq_adb_timer_cb, 0,
				 NULL, 0, false);
	return HRTIMER_NORESTART;
}

static int ipc_imem_setup_cp_mux_cap_init(struct iosm_imem *ipc_imem,
					  struct ipc_mux_config *cfg)
{
	ipc_mmio_update_cp_capability(ipc_imem->mmio);

	if (ipc_imem->mmio->mux_protocol == MUX_UNKNOWN) {
		dev_err(ipc_imem->dev, "Failed to get Mux capability.");
		return -EINVAL;
	}

	cfg->protocol = ipc_imem->mmio->mux_protocol;

	cfg->ul_flow = (ipc_imem->mmio->has_ul_flow_credit == 1) ?
			       MUX_UL_ON_CREDITS :
			       MUX_UL;

	/* The instance ID is same as channel ID because this is been reused
	 * for channel alloc function.
	 */
	cfg->instance_id = IPC_MEM_MUX_IP_CH_IF_ID;

	return 0;
}

void ipc_imem_msg_send_feature_set(struct iosm_imem *ipc_imem,
				   unsigned int reset_enable, bool atomic_ctx)
{
	union ipc_msg_prep_args prep_args = { .feature_set.reset_enable =
						      reset_enable };

	if (atomic_ctx)
		ipc_protocol_tq_msg_send(ipc_imem->ipc_protocol,
					 IPC_MSG_PREP_FEATURE_SET, &prep_args,
					 NULL);
	else
		ipc_protocol_msg_send(ipc_imem->ipc_protocol,
				      IPC_MSG_PREP_FEATURE_SET, &prep_args);
}

/**
 * ipc_imem_td_update_timer_start - Starts the TD Update Timer if not started.
 * @ipc_imem:                       Pointer to imem data-struct
 */
void ipc_imem_td_update_timer_start(struct iosm_imem *ipc_imem)
{
	/* Use the TD update timer only in the runtime phase */
	if (!ipc_imem->enter_runtime || ipc_imem->td_update_timer_suspended) {
		/* trigger the doorbell irq on CP directly. */
		ipc_protocol_doorbell_trigger(ipc_imem->ipc_protocol,
					      IPC_HP_TD_UPD_TMR_START);
		return;
	}

	if (!hrtimer_active(&ipc_imem->tdupdate_timer)) {
		ipc_imem->hrtimer_period =
		ktime_set(0, TD_UPDATE_DEFAULT_TIMEOUT_USEC * 1000ULL);
		if (!hrtimer_active(&ipc_imem->tdupdate_timer))
			hrtimer_start(&ipc_imem->tdupdate_timer,
				      ipc_imem->hrtimer_period,
				      HRTIMER_MODE_REL);
	}
}

void ipc_imem_hrtimer_stop(struct hrtimer *hr_timer)
{
	if (hrtimer_active(hr_timer))
		hrtimer_cancel(hr_timer);
}

/**
 * ipc_imem_adb_timer_start -	Starts the adb Timer if not starting.
 * @ipc_imem:			Pointer to imem data-struct
 */
void ipc_imem_adb_timer_start(struct iosm_imem *ipc_imem)
{
	if (!hrtimer_active(&ipc_imem->adb_timer)) {
		ipc_imem->hrtimer_period =
			ktime_set(0, IOSM_AGGR_MUX_ADB_FINISH_TIMEOUT_NSEC);
		hrtimer_start(&ipc_imem->adb_timer,
			      ipc_imem->hrtimer_period,
			      HRTIMER_MODE_REL);
	}
}

bool ipc_imem_ul_write_td(struct iosm_imem *ipc_imem)
{
	struct ipc_mem_channel *channel;
	bool hpda_ctrl_pending = false;
	struct sk_buff_head *ul_list;
	bool hpda_pending = false;
	struct ipc_pipe *pipe;
	int i;

	/* Analyze the uplink pipe of all active channels. */
	for (i = 0; i < ipc_imem->nr_of_channels; i++) {
		channel = &ipc_imem->channels[i];

		if (channel->state != IMEM_CHANNEL_ACTIVE)
			continue;

		pipe = &channel->ul_pipe;

		/* Get the reference to the skbuf accumulator list. */
		ul_list = &channel->ul_list;

		/* Fill the transfer descriptor with the uplink buffer info. */
		if (!ipc_imem_check_wwan_ips(channel)) {
			hpda_ctrl_pending |=
				ipc_protocol_ul_td_send(ipc_imem->ipc_protocol,
							pipe, ul_list);
		} else {
			hpda_pending |=
				ipc_protocol_ul_td_send(ipc_imem->ipc_protocol,
							pipe, ul_list);
		}
	}

	/* forced HP update needed for non data channels */
	if (hpda_ctrl_pending) {
		hpda_pending = false;
		ipc_protocol_doorbell_trigger(ipc_imem->ipc_protocol,
					      IPC_HP_UL_WRITE_TD);
	}

	return hpda_pending;
}

void ipc_imem_ipc_init_check(struct iosm_imem *ipc_imem)
{
	int timeout = IPC_MODEM_BOOT_TIMEOUT;

	ipc_imem->ipc_requested_state = IPC_MEM_DEVICE_IPC_INIT;

	/* Trigger the CP interrupt to enter the init state. */
	ipc_doorbell_fire(ipc_imem->pcie, IPC_DOORBELL_IRQ_IPC,
			  IPC_MEM_DEVICE_IPC_INIT);
	/* Wait for the CP update. */
	do {
		if (ipc_mmio_get_ipc_state(ipc_imem->mmio) ==
		    ipc_imem->ipc_requested_state) {
			/* Prepare the MMIO space */
			ipc_mmio_config(ipc_imem->mmio);

			/* Trigger the CP irq to enter the running state. */
			ipc_imem->ipc_requested_state =
				IPC_MEM_DEVICE_IPC_RUNNING;
			ipc_doorbell_fire(ipc_imem->pcie, IPC_DOORBELL_IRQ_IPC,
					  IPC_MEM_DEVICE_IPC_RUNNING);

			return;
		}
		msleep(20);
	} while (--timeout);

	/* timeout */
	dev_err(ipc_imem->dev, "%s: ipc_status(%d) ne. IPC_MEM_DEVICE_IPC_INIT",
		ipc_imem_phase_get_string(ipc_imem->phase),
		ipc_mmio_get_ipc_state(ipc_imem->mmio));

	ipc_uevent_send(ipc_imem->dev, UEVENT_MDM_TIMEOUT);
}

/* Analyze the packet type and distribute it. */
static void ipc_imem_dl_skb_process(struct iosm_imem *ipc_imem,
				    struct ipc_pipe *pipe, struct sk_buff *skb)
{
	u16 port_id;

	if (!skb)
		return;

	/* An AT/control or IP packet is expected. */
	switch (pipe->channel->ctype) {
	case IPC_CTYPE_CTRL:
		port_id = pipe->channel->channel_id;
		ipc_pcie_addr_unmap(ipc_imem->pcie, IPC_CB(skb)->len,
				    IPC_CB(skb)->mapping,
				    IPC_CB(skb)->direction);
		if (port_id == IPC_MEM_CTRL_CHL_ID_7)
			ipc_imem_sys_devlink_notify_rx(ipc_imem->ipc_devlink,
						       skb);
		else if (ipc_is_trace_channel(ipc_imem, port_id))
			ipc_trace_port_rx(ipc_imem, skb);
		else
			wwan_port_rx(ipc_imem->ipc_port[port_id]->iosm_port,
				     skb);
		break;

	case IPC_CTYPE_WWAN:
		if (pipe->channel->if_id == IPC_MEM_MUX_IP_CH_IF_ID)
			ipc_mux_dl_decode(ipc_imem->mux, skb);
		break;
	default:
		dev_err(ipc_imem->dev, "Invalid channel type");
		break;
	}
}

/* Process the downlink data and pass them to the char or net layer. */
static void ipc_imem_dl_pipe_process(struct iosm_imem *ipc_imem,
				     struct ipc_pipe *pipe)
{
	s32 cnt = 0, processed_td_cnt = 0;
	struct ipc_mem_channel *channel;
	u32 head = 0, tail = 0;
	bool processed = false;
	struct sk_buff *skb;

	channel = pipe->channel;

	ipc_protocol_get_head_tail_index(ipc_imem->ipc_protocol, pipe, &head,
					 &tail);
	if (pipe->old_tail != tail) {
		if (pipe->old_tail < tail)
			cnt = tail - pipe->old_tail;
		else
			cnt = pipe->nr_of_entries - pipe->old_tail + tail;
	}

	processed_td_cnt = cnt;

	/* Seek for pipes with pending DL data. */
	while (cnt--) {
		skb = ipc_protocol_dl_td_process(ipc_imem->ipc_protocol, pipe);

		/* Analyze the packet type and distribute it. */
		ipc_imem_dl_skb_process(ipc_imem, pipe, skb);
	}

	/* try to allocate new empty DL SKbs from head..tail - 1*/
	while (ipc_imem_dl_skb_alloc(ipc_imem, pipe))
		processed = true;

	if (processed && !ipc_imem_check_wwan_ips(channel)) {
		/* Force HP update for non IP channels */
		ipc_protocol_doorbell_trigger(ipc_imem->ipc_protocol,
					      IPC_HP_DL_PROCESS);
		processed = false;

		/* If Fast Update timer is already running then stop */
		ipc_imem_hrtimer_stop(&ipc_imem->fast_update_timer);
	}

	/* Any control channel process will get immediate HP update.
	 * Start Fast update timer only for IP channel if all the TDs were
	 * used in last process.
	 */
	if (processed && (processed_td_cnt == pipe->nr_of_entries - 1)) {
		ipc_imem->hrtimer_period =
		ktime_set(0, FORCE_UPDATE_DEFAULT_TIMEOUT_USEC * 1000ULL);
		hrtimer_start(&ipc_imem->fast_update_timer,
			      ipc_imem->hrtimer_period, HRTIMER_MODE_REL);
	}

	if (ipc_imem->app_notify_dl_pend)
		complete(&ipc_imem->dl_pend_sem);
}

/* Bring-up helper: process pending DL TDs without waiting for the CP IRQ.
 * The CP signals produced buffers in tail_array; head_array is the host's
 * free-buffer producer.  Reuse the normal DL processor so the ring indices
 * stay consistent.
 */
static int ipc_imem_tq_probe_dl_poll(struct iosm_imem *ipc_imem, int arg,
				     void *msg, size_t size)
{
	struct ipc_mem_channel *ch;

	if (!ipc_imem->ipc_devlink)
		return 0;
	ch = ipc_imem->ipc_devlink->devlink_sio.channel;
	if (ch && ch->dl_pipe.is_open)
		ipc_imem_dl_pipe_process(ipc_imem, &ch->dl_pipe);
	return 0;
}

int ipc_imem_probe_dl_poll(struct iosm_imem *ipc_imem)
{
	struct ipc_mem_channel *ch;

	if (!ipc_imem || !ipc_imem->ipc_protocol || !ipc_imem->ipc_devlink)
		return -EINVAL;
	ch = ipc_imem->ipc_devlink->devlink_sio.channel;
	if (!ch || !ch->dl_pipe.is_open)
		return -ENODEV;
	/* Serialize with the normal IPC tasklet: it owns the same ring
	 * indices and skb references.  A full queue is not permission to
	 * touch the ring from this context; propagate the error instead.
	 */
	return ipc_task_queue_send_task(ipc_imem, ipc_imem_tq_probe_dl_poll,
					0, NULL, 0, true);
}

/* process open uplink pipe */
static void ipc_imem_ul_pipe_process(struct iosm_imem *ipc_imem,
				     struct ipc_pipe *pipe)
{
	struct ipc_mem_channel *channel;
	u32 tail = 0, head = 0;
	struct sk_buff *skb;
	s32 cnt = 0;

	channel = pipe->channel;

	/* Get the internal phase. */
	ipc_protocol_get_head_tail_index(ipc_imem->ipc_protocol, pipe, &head,
					 &tail);

	if (pipe->old_tail != tail) {
		if (pipe->old_tail < tail)
			cnt = tail - pipe->old_tail;
		else
			cnt = pipe->nr_of_entries - pipe->old_tail + tail;
	}

	/* Free UL buffers. */
	while (cnt--) {
		skb = ipc_protocol_ul_td_process(ipc_imem->ipc_protocol, pipe);

		if (!skb)
			continue;

		/* If the user app was suspended in uplink direction - blocking
		 * write, resume it.  Bring-up sends have their own completion
		 * so a late completion from a timed-out transfer cannot wake a
		 * different waiter.
		 */
		if (IPC_CB(skb)->op_type == UL_USR_OP_BLOCKED) {
			if (IPC_CB(skb)->probe_completion) {
				complete(&channel->probe_ul_sem);
				/* Release the drain only after the completion is
				 * visible; the next send may then reinit safely.
				 */
				smp_store_release(&channel->probe_ul_pending,
						  false);
			} else {
				complete(&channel->ul_sem);
			}
		}

		/* Free the skbuf element. */
		if (IPC_CB(skb)->op_type == UL_MUX_OP_ADB) {
			if (channel->if_id == IPC_MEM_MUX_IP_CH_IF_ID)
				ipc_mux_ul_encoded_process(ipc_imem->mux, skb);
			else
				dev_err(ipc_imem->dev,
					"OP Type is UL_MUX, unknown if_id %d",
					channel->if_id);
		} else {
			ipc_pcie_kfree_skb(ipc_imem->pcie, skb);
		}
	}

	/* Trace channel stats for IP UL pipe. */
	if (ipc_imem_check_wwan_ips(pipe->channel))
		ipc_mux_check_n_restart_tx(ipc_imem->mux);

	if (ipc_imem->app_notify_ul_pend)
		complete(&ipc_imem->ul_pend_sem);
}

/* Executes the irq. */
static void ipc_imem_rom_irq_exec(struct iosm_imem *ipc_imem)
{
	struct ipc_mem_channel *channel;

	channel = ipc_imem->ipc_devlink->devlink_sio.channel;
	ipc_imem->rom_exit_code = ipc_mmio_get_rom_exit_code(ipc_imem->mmio);
	complete(&channel->ul_sem);
}

/* Execute the UL bundle timer actions, generating the doorbell irq. */
static int ipc_imem_tq_td_update_timer_cb(struct iosm_imem *ipc_imem, int arg,
					  void *msg, size_t size)
{
	ipc_protocol_doorbell_trigger(ipc_imem->ipc_protocol,
				      IPC_HP_TD_UPD_TMR);
	return 0;
}

/* Consider link power management in the runtime phase. */
static void ipc_imem_slp_control_exec(struct iosm_imem *ipc_imem)
{
	    /* link will go down, Test pending UL packets.*/
	if (ipc_protocol_pm_dev_sleep_handle(ipc_imem->ipc_protocol) &&
	    hrtimer_active(&ipc_imem->tdupdate_timer)) {
		/* Generate the doorbell irq. */
		ipc_imem_tq_td_update_timer_cb(ipc_imem, 0, NULL, 0);
		/* Stop the TD update timer. */
		ipc_imem_hrtimer_stop(&ipc_imem->tdupdate_timer);
		/* Stop the fast update timer. */
		ipc_imem_hrtimer_stop(&ipc_imem->fast_update_timer);
	}
}

/* Execute startup timer and wait for delayed start (e.g. NAND) */
static int ipc_imem_tq_startup_timer_cb(struct iosm_imem *ipc_imem, int arg,
					void *msg, size_t size)
{
	/* Update & check the current operation phase. */
	if (ipc_imem_phase_update(ipc_imem) != IPC_P_RUN)
		return -EIO;

	if (ipc_mmio_get_ipc_state(ipc_imem->mmio) ==
	    IPC_MEM_DEVICE_IPC_UNINIT) {
		ipc_imem->ipc_requested_state = IPC_MEM_DEVICE_IPC_INIT;

		ipc_doorbell_fire(ipc_imem->pcie, IPC_DOORBELL_IRQ_IPC,
				  IPC_MEM_DEVICE_IPC_INIT);

		ipc_imem->hrtimer_period = ktime_set(0, 100 * 1000UL * 1000ULL);
		/* reduce period to 100 ms to check for mmio init state */
		if (!hrtimer_active(&ipc_imem->startup_timer))
			hrtimer_start(&ipc_imem->startup_timer,
				      ipc_imem->hrtimer_period,
				      HRTIMER_MODE_REL);
	} else if (ipc_mmio_get_ipc_state(ipc_imem->mmio) ==
		   IPC_MEM_DEVICE_IPC_INIT) {
		/* Startup complete  - disable timer */
		ipc_imem_hrtimer_stop(&ipc_imem->startup_timer);

		/* Prepare the MMIO space */
		ipc_mmio_config(ipc_imem->mmio);
		ipc_imem->ipc_requested_state = IPC_MEM_DEVICE_IPC_RUNNING;
		ipc_doorbell_fire(ipc_imem->pcie, IPC_DOORBELL_IRQ_IPC,
				  IPC_MEM_DEVICE_IPC_RUNNING);
	}

	return 0;
}

static enum hrtimer_restart ipc_imem_startup_timer_cb(struct hrtimer *hr_timer)
{
	enum hrtimer_restart result = HRTIMER_NORESTART;
	struct iosm_imem *ipc_imem =
		container_of(hr_timer, struct iosm_imem, startup_timer);

	if (ktime_to_ns(ipc_imem->hrtimer_period)) {
		hrtimer_forward_now(&ipc_imem->startup_timer,
				    ipc_imem->hrtimer_period);
		result = HRTIMER_RESTART;
	}

	ipc_task_queue_send_task(ipc_imem, ipc_imem_tq_startup_timer_cb, 0,
				 NULL, 0, false);
	return result;
}

/* Get the CP execution stage */
static enum ipc_mem_exec_stage
ipc_imem_get_exec_stage_buffered(struct iosm_imem *ipc_imem)
{
	return (ipc_imem->phase == IPC_P_RUN &&
		ipc_imem->ipc_status == IPC_MEM_DEVICE_IPC_RUNNING) ?
		       ipc_protocol_get_ap_exec_stage(ipc_imem->ipc_protocol) :
		       ipc_mmio_get_exec_stage(ipc_imem->mmio);
}

/* Callback to send the modem ready uevent */
static int ipc_imem_send_mdm_rdy_cb(struct iosm_imem *ipc_imem, int arg,
				    void *msg, size_t size)
{
	enum ipc_mem_exec_stage exec_stage =
		ipc_imem_get_exec_stage_buffered(ipc_imem);

	if (exec_stage == IPC_MEM_EXEC_STAGE_RUN)
		ipc_uevent_send(ipc_imem->dev, UEVENT_MDM_READY);

	return 0;
}

/* This function is executed in a task context via an ipc_worker object,
 * as the creation or removal of device can't be done from tasklet.
 */
static void ipc_imem_run_state_worker(struct work_struct *instance)
{
	struct ipc_chnl_cfg chnl_cfg_port = { 0 };
	struct ipc_mux_config mux_cfg;
	struct iosm_imem *ipc_imem;
	u8 ctrl_chl_idx = 0;
	int ret;

	ipc_imem = container_of(instance, struct iosm_imem, run_state_worker);

	if (ipc_imem->phase != IPC_P_RUN) {
		dev_err(ipc_imem->dev,
			"Modem link down. Exit run state worker.");
		goto err_out;
	}

	if (test_and_clear_bit(IOSM_DEVLINK_INIT, &ipc_imem->flag))
		ipc_devlink_deinit(ipc_imem->ipc_devlink);

	ret = ipc_imem_setup_cp_mux_cap_init(ipc_imem, &mux_cfg);
	if (ret < 0)
		goto err_out;

	ipc_imem->mux = ipc_mux_init(&mux_cfg, ipc_imem);
	if (!ipc_imem->mux)
		goto err_out;

	ret = ipc_imem_wwan_channel_init(ipc_imem, mux_cfg.protocol);
	if (ret < 0)
		goto err_ipc_mux_deinit;

	ipc_imem->mux->wwan = ipc_imem->wwan;

	while (ctrl_chl_idx < IPC_MEM_MAX_CHANNELS) {
		if (!ipc_chnl_cfg_get(&chnl_cfg_port, ctrl_chl_idx)) {
			ipc_imem->ipc_port[ctrl_chl_idx] = NULL;

			if (ipc_imem->pcie->pci->device == INTEL_CP_DEVICE_7560_ID &&
			    chnl_cfg_port.wwan_port_type == WWAN_PORT_XMMRPC) {
				ctrl_chl_idx++;
				continue;
			}

			if (ipc_imem->pcie->pci->device == INTEL_CP_DEVICE_7360_ID &&
			    chnl_cfg_port.wwan_port_type == WWAN_PORT_MBIM) {
				ctrl_chl_idx++;
				continue;
			}
			if (chnl_cfg_port.wwan_port_type != WWAN_PORT_UNKNOWN) {
				if (READ_ONCE(iosm_probe_apple_ari) &&
				    chnl_cfg_port.id == IPC_MEM_CTRL_CHL_ID_1 &&
				    chnl_cfg_port.ul_pipe == IPC_MEM_PIPE_2 &&
				    chnl_cfg_port.dl_pipe == IPC_MEM_PIPE_3 &&
				    chnl_cfg_port.wwan_port_type == WWAN_PORT_XMMRPC) {
					chnl_cfg_port.ul_nr_of_entries = 32;
					chnl_cfg_port.dl_nr_of_entries = 32;
					dev_info(ipc_imem->dev,
						 "probe: Apple ARI rings 32/32 on pipes 2/3\n");
				}
				if (READ_ONCE(probe_apple_at_ring) &&
				    chnl_cfg_port.id == IPC_MEM_CTRL_CHL_ID_4 &&
				    chnl_cfg_port.ul_pipe == IPC_MEM_PIPE_8 &&
				    chnl_cfg_port.dl_pipe == IPC_MEM_PIPE_9 &&
				    chnl_cfg_port.wwan_port_type == WWAN_PORT_AT) {
					chnl_cfg_port.ul_nr_of_entries = 32;
					chnl_cfg_port.dl_nr_of_entries = 32;
					dev_info(ipc_imem->dev,
						 "probe: Apple AT rings 32/32 on pipes 8/9\n");
				}
				ipc_imem_channel_init(ipc_imem, IPC_CTYPE_CTRL,
						      chnl_cfg_port,
						      IRQ_MOD_OFF);
				ipc_imem->ipc_port[ctrl_chl_idx] =
					ipc_port_init(ipc_imem, chnl_cfg_port);
			}
		}
		ctrl_chl_idx++;
	}

	ipc_debugfs_init(ipc_imem);

	ipc_task_queue_send_task(ipc_imem, ipc_imem_send_mdm_rdy_cb, 0, NULL, 0,
				 false);

	/* Complete all memory stores before setting bit */
	smp_mb__before_atomic();

	set_bit(FULLY_FUNCTIONAL, &ipc_imem->flag);

	/* Complete all memory stores after setting bit */
	smp_mb__after_atomic();

	return;

err_ipc_mux_deinit:
	ipc_mux_deinit(ipc_imem->mux);
err_out:
	ipc_uevent_send(ipc_imem->dev, UEVENT_CD_READY_LINK_DOWN);
}

static void ipc_imem_handle_irq(struct iosm_imem *ipc_imem, int irq)
{
	enum ipc_mem_device_ipc_state curr_ipc_status;
	enum ipc_phase old_phase, phase;
	bool retry_allocation = false;
	bool ul_pending = false;
	int i;

	if (irq != IMEM_IRQ_DONT_CARE)
		ipc_imem->ev_irq_pending[irq] = false;

	/* Get the internal phase. */
	old_phase = ipc_imem->phase;

	if (old_phase == IPC_P_OFF_REQ) {
		dev_dbg(ipc_imem->dev,
			"[%s]: Ignoring MSI. Deinit sequence in progress!",
			ipc_imem_phase_get_string(old_phase));
		return;
	}

	/* Update the phase controlled by CP. */
	phase = ipc_imem_phase_update(ipc_imem);

	switch (phase) {
	case IPC_P_RUN:
		if (!ipc_imem->enter_runtime) {
			/* Excute the transition from flash/boot to runtime. */
			ipc_imem->enter_runtime = 1;

			/* allow device to sleep, default value is
			 * IPC_HOST_SLEEP_ENTER_SLEEP
			 */
			ipc_imem_msg_send_device_sleep(ipc_imem,
						       ipc_imem->device_sleep);

			ipc_imem_msg_send_feature_set(ipc_imem,
						      IPC_MEM_INBAND_CRASH_SIG,
						  true);
		}

		curr_ipc_status =
			ipc_protocol_get_ipc_status(ipc_imem->ipc_protocol);

		/* check ipc_status change */
		if (ipc_imem->ipc_status != curr_ipc_status) {
			ipc_imem->ipc_status = curr_ipc_status;

			if (ipc_imem->ipc_status ==
			    IPC_MEM_DEVICE_IPC_RUNNING) {
				schedule_work(&ipc_imem->run_state_worker);
			}
		}

		/* Consider power management in the runtime phase. */
		ipc_imem_slp_control_exec(ipc_imem);
		break; /* Continue with skbuf processing. */

		/* Unexpected phases. */
	case IPC_P_OFF:
	case IPC_P_OFF_REQ:
		dev_err(ipc_imem->dev, "confused phase %s",
			ipc_imem_phase_get_string(phase));
		return;

	case IPC_P_PSI:
		if (old_phase != IPC_P_ROM)
			break;

		fallthrough;
		/* On CP the PSI phase is already active. */

	case IPC_P_ROM:
		/* Before CP ROM driver starts the PSI image, it sets
		 * the exit_code field on the doorbell scratchpad and
		 * triggers the irq.
		 */
		ipc_imem_rom_irq_exec(ipc_imem);
		return;

	default:
		break;
	}

	/* process message ring */
	ipc_protocol_msg_process(ipc_imem, irq);

	/* process all open pipes */
	for (i = 0; i < IPC_MEM_MAX_CHANNELS; i++) {
		struct ipc_pipe *ul_pipe = &ipc_imem->channels[i].ul_pipe;
		struct ipc_pipe *dl_pipe = &ipc_imem->channels[i].dl_pipe;

		if (dl_pipe->is_open &&
		    (irq == IMEM_IRQ_DONT_CARE || irq == dl_pipe->irq)) {
			ipc_imem_dl_pipe_process(ipc_imem, dl_pipe);

			if (dl_pipe->nr_of_queued_entries == 0)
				retry_allocation = true;
		}

		if (ul_pipe->is_open)
			ipc_imem_ul_pipe_process(ipc_imem, ul_pipe);
	}

	/* Try to generate new ADB or ADGH. */
	if (ipc_mux_ul_data_encode(ipc_imem->mux)) {
		ipc_imem_td_update_timer_start(ipc_imem);
		if (ipc_imem->mux->protocol == MUX_AGGREGATION)
			ipc_imem_adb_timer_start(ipc_imem);
	}

	/* Continue the send procedure with accumulated SIO or NETIF packets.
	 * Reset the debounce flags.
	 */
	ul_pending |= ipc_imem_ul_write_td(ipc_imem);

	/* if UL data is pending restart TD update timer */
	if (ul_pending) {
		ipc_imem->hrtimer_period =
		ktime_set(0, TD_UPDATE_DEFAULT_TIMEOUT_USEC * 1000ULL);
		if (!hrtimer_active(&ipc_imem->tdupdate_timer))
			hrtimer_start(&ipc_imem->tdupdate_timer,
				      ipc_imem->hrtimer_period,
				      HRTIMER_MODE_REL);
	}

	/* If CP has executed the transition
	 * from IPC_INIT to IPC_RUNNING in the PSI
	 * phase, wake up the flash app to open the pipes.
	 */
	if ((phase == IPC_P_PSI || phase == IPC_P_EBL) &&
	    ipc_imem->ipc_requested_state == IPC_MEM_DEVICE_IPC_RUNNING &&
	    ipc_mmio_get_ipc_state(ipc_imem->mmio) ==
						IPC_MEM_DEVICE_IPC_RUNNING) {
		complete(&ipc_imem->ipc_devlink->devlink_sio.channel->ul_sem);
	}

	/* Reset the expected CP state. */
	ipc_imem->ipc_requested_state = IPC_MEM_DEVICE_IPC_DONT_CARE;

	if (retry_allocation) {
		ipc_imem->hrtimer_period =
		ktime_set(0, IPC_TD_ALLOC_TIMER_PERIOD_MS * 1000 * 1000ULL);
		if (!hrtimer_active(&ipc_imem->td_alloc_timer))
			hrtimer_start(&ipc_imem->td_alloc_timer,
				      ipc_imem->hrtimer_period,
				      HRTIMER_MODE_REL);
	}
}

/* Callback by tasklet for handling interrupt events. */
static int ipc_imem_tq_irq_cb(struct iosm_imem *ipc_imem, int arg, void *msg,
			      size_t size)
{
	ipc_imem_handle_irq(ipc_imem, arg);

	return 0;
}

void ipc_imem_ul_send(struct iosm_imem *ipc_imem)
{
	/* start doorbell irq delay timer if UL is pending */
	if (ipc_imem_ul_write_td(ipc_imem))
		ipc_imem_td_update_timer_start(ipc_imem);
}

/* Check the execution stage and update the AP phase */
static enum ipc_phase ipc_imem_phase_update_check(struct iosm_imem *ipc_imem,
						  enum ipc_mem_exec_stage stage)
{
	switch (stage) {
	case IPC_MEM_EXEC_STAGE_BOOT:
		if (ipc_imem->phase != IPC_P_ROM) {
			/* Send this event only once */
			ipc_uevent_send(ipc_imem->dev, UEVENT_ROM_READY);
		}

		ipc_imem->phase = IPC_P_ROM;
		break;

	case IPC_MEM_EXEC_STAGE_PSI:
		ipc_imem->phase = IPC_P_PSI;
		break;

	case IPC_MEM_EXEC_STAGE_EBL:
		ipc_imem->phase = IPC_P_EBL;
		break;

	case IPC_MEM_EXEC_STAGE_RUN:
		if (ipc_imem->phase != IPC_P_RUN &&
		    ipc_imem->ipc_status == IPC_MEM_DEVICE_IPC_RUNNING) {
			ipc_uevent_send(ipc_imem->dev, UEVENT_MDM_READY);
		}
		ipc_imem->phase = IPC_P_RUN;
		break;

	case IPC_MEM_EXEC_STAGE_CRASH:
		if (ipc_imem->phase != IPC_P_CRASH)
			ipc_uevent_send(ipc_imem->dev, UEVENT_CRASH);

		ipc_imem->phase = IPC_P_CRASH;
		break;

	case IPC_MEM_EXEC_STAGE_CD_READY:
		if (ipc_imem->phase != IPC_P_CD_READY)
			ipc_uevent_send(ipc_imem->dev, UEVENT_CD_READY);
		ipc_imem->phase = IPC_P_CD_READY;
		break;

	default:
		/* unknown exec stage:
		 * assume that link is down and send info to listeners
		 */
		ipc_uevent_send(ipc_imem->dev, UEVENT_CD_READY_LINK_DOWN);
		break;
	}

	return ipc_imem->phase;
}

/* Send msg to device to open pipe */
static bool ipc_imem_pipe_open(struct iosm_imem *ipc_imem,
			       struct ipc_pipe *pipe)
{
	union ipc_msg_prep_args prep_args = {
		.pipe_open.pipe = pipe,
	};
	int ret;

	ret = ipc_protocol_msg_send(ipc_imem->ipc_protocol,
				    IPC_MSG_PREP_PIPE_OPEN, &prep_args);
	if (!ret)
		pipe->is_open = true;
	else
		dev_err(ipc_imem->dev,
			"pipe %u open failed: ret %d entries %u irq %u backoff %u\n",
			pipe->pipe_nr, ret, pipe->nr_of_entries, pipe->irq,
			pipe->accumulation_backoff);

	return pipe->is_open;
}

/* Allocates the TDs for the given pipe along with firing HP update DB. */
static int ipc_imem_tq_pipe_td_alloc(struct iosm_imem *ipc_imem, int arg,
				     void *msg, size_t size)
{
	struct ipc_pipe *dl_pipe = msg;
	bool processed = false;
	int i;

	for (i = 0; i < dl_pipe->nr_of_entries - 1; i++)
		processed |= ipc_imem_dl_skb_alloc(ipc_imem, dl_pipe);

	/* Trigger the doorbell irq to inform CP that new downlink buffers are
	 * available.
	 */
	if (processed)
		ipc_protocol_doorbell_trigger(ipc_imem->ipc_protocol, arg);

	return 0;
}

static enum hrtimer_restart
ipc_imem_td_update_timer_cb(struct hrtimer *hr_timer)
{
	struct iosm_imem *ipc_imem =
		container_of(hr_timer, struct iosm_imem, tdupdate_timer);

	ipc_task_queue_send_task(ipc_imem, ipc_imem_tq_td_update_timer_cb, 0,
				 NULL, 0, false);
	return HRTIMER_NORESTART;
}

/* Get the CP execution state and map it to the AP phase. */
enum ipc_phase ipc_imem_phase_update(struct iosm_imem *ipc_imem)
{
	enum ipc_mem_exec_stage exec_stage =
				ipc_imem_get_exec_stage_buffered(ipc_imem);
	/* If the CP stage is undef, return the internal precalculated phase. */
	return ipc_imem->phase == IPC_P_OFF_REQ ?
		       ipc_imem->phase :
		       ipc_imem_phase_update_check(ipc_imem, exec_stage);
}

const char *ipc_imem_phase_get_string(enum ipc_phase phase)
{
	switch (phase) {
	case IPC_P_RUN:
		return "A-RUN";

	case IPC_P_OFF:
		return "A-OFF";

	case IPC_P_ROM:
		return "A-ROM";

	case IPC_P_PSI:
		return "A-PSI";

	case IPC_P_EBL:
		return "A-EBL";

	case IPC_P_CRASH:
		return "A-CRASH";

	case IPC_P_CD_READY:
		return "A-CD_READY";

	case IPC_P_OFF_REQ:
		return "A-OFF_REQ";

	default:
		return "A-???";
	}
}

void ipc_imem_pipe_close(struct iosm_imem *ipc_imem, struct ipc_pipe *pipe)
{
	union ipc_msg_prep_args prep_args = { .pipe_close.pipe = pipe };

	pipe->is_open = false;
	ipc_protocol_msg_send(ipc_imem->ipc_protocol, IPC_MSG_PREP_PIPE_CLOSE,
			      &prep_args);

	ipc_imem_pipe_cleanup(ipc_imem, pipe);
}

void ipc_imem_channel_close(struct iosm_imem *ipc_imem, int channel_id)
{
	struct ipc_mem_channel *channel;

	if (channel_id < 0 || channel_id >= ipc_imem->nr_of_channels) {
		dev_err(ipc_imem->dev, "invalid channel id %d", channel_id);
		return;
	}

	channel = &ipc_imem->channels[channel_id];

	if (channel->state == IMEM_CHANNEL_FREE) {
		dev_err(ipc_imem->dev, "ch[%d]: invalid channel state %d",
			channel_id, channel->state);
		return;
	}

	/* Free only the channel id in the CP power off mode. */
	if (channel->state == IMEM_CHANNEL_RESERVED)
		/* Release only the channel id. */
		goto channel_free;

	if (ipc_imem->phase == IPC_P_RUN) {
		ipc_imem_pipe_close(ipc_imem, &channel->ul_pipe);
		ipc_imem_pipe_close(ipc_imem, &channel->dl_pipe);
	}

	ipc_imem_pipe_cleanup(ipc_imem, &channel->ul_pipe);
	ipc_imem_pipe_cleanup(ipc_imem, &channel->dl_pipe);

channel_free:
	ipc_imem_channel_free(channel);
}

struct ipc_mem_channel *ipc_imem_channel_open(struct iosm_imem *ipc_imem,
					      int channel_id, u32 db_id)
{
	struct ipc_mem_channel *channel;

	if (channel_id < 0 || channel_id >= IPC_MEM_MAX_CHANNELS) {
		dev_err(ipc_imem->dev, "invalid channel ID: %d", channel_id);
		return NULL;
	}

	channel = &ipc_imem->channels[channel_id];

	channel->state = IMEM_CHANNEL_ACTIVE;

	if (!ipc_imem_pipe_open(ipc_imem, &channel->ul_pipe))
		goto ul_pipe_err;

	if (!ipc_imem_pipe_open(ipc_imem, &channel->dl_pipe))
		goto dl_pipe_err;

	/* Allocate the downlink buffers in tasklet context. */
	if (ipc_task_queue_send_task(ipc_imem, ipc_imem_tq_pipe_td_alloc, db_id,
				     &channel->dl_pipe, 0, false)) {
		dev_err(ipc_imem->dev, "td allocation failed : %d", channel_id);
		goto task_failed;
	}

	/* Active channel. */
	return channel;
task_failed:
	ipc_imem_pipe_close(ipc_imem, &channel->dl_pipe);
dl_pipe_err:
	ipc_imem_pipe_close(ipc_imem, &channel->ul_pipe);
ul_pipe_err:
	ipc_imem_channel_free(channel);
	return NULL;
}

void ipc_imem_pm_suspend(struct iosm_imem *ipc_imem)
{
	ipc_protocol_suspend(ipc_imem->ipc_protocol);
}

void ipc_imem_pm_s2idle_sleep(struct iosm_imem *ipc_imem, bool sleep)
{
	ipc_protocol_s2idle_sleep(ipc_imem->ipc_protocol, sleep);
}

void ipc_imem_pm_resume(struct iosm_imem *ipc_imem)
{
	enum ipc_mem_exec_stage stage;

	if (ipc_protocol_resume(ipc_imem->ipc_protocol)) {
		stage = ipc_mmio_get_exec_stage(ipc_imem->mmio);
		ipc_imem_phase_update_check(ipc_imem, stage);
	}
}

void ipc_imem_channel_free(struct ipc_mem_channel *channel)
{
	/* Reset dynamic channel elements. */
	channel->state = IMEM_CHANNEL_FREE;
}

int ipc_imem_channel_alloc(struct iosm_imem *ipc_imem, int index,
			   enum ipc_ctype ctype)
{
	struct ipc_mem_channel *channel;
	int i;

	/* Find channel of given type/index */
	for (i = 0; i < ipc_imem->nr_of_channels; i++) {
		channel = &ipc_imem->channels[i];
		if (channel->ctype == ctype && channel->index == index)
			break;
	}

	if (i >= ipc_imem->nr_of_channels) {
		dev_dbg(ipc_imem->dev,
			"no channel definition for index=%d ctype=%d", index,
			ctype);
		return -ECHRNG;
	}

	if (ipc_imem->channels[i].state != IMEM_CHANNEL_FREE) {
		dev_dbg(ipc_imem->dev, "channel is in use");
		return -EBUSY;
	}

	if (channel->ctype == IPC_CTYPE_WWAN &&
	    index == IPC_MEM_MUX_IP_CH_IF_ID)
		channel->if_id = index;

	channel->channel_id = index;
	channel->state = IMEM_CHANNEL_RESERVED;

	return i;
}

void ipc_imem_channel_init(struct iosm_imem *ipc_imem, enum ipc_ctype ctype,
			   struct ipc_chnl_cfg chnl_cfg, u32 irq_moderation)
{
	struct ipc_mem_channel *channel;

	if (chnl_cfg.ul_pipe >= IPC_MEM_MAX_PIPES ||
	    chnl_cfg.dl_pipe >= IPC_MEM_MAX_PIPES) {
		dev_err(ipc_imem->dev, "invalid pipe: ul_pipe=%d, dl_pipe=%d",
			chnl_cfg.ul_pipe, chnl_cfg.dl_pipe);
		return;
	}

	if (ipc_imem->nr_of_channels >= IPC_MEM_MAX_CHANNELS) {
		dev_err(ipc_imem->dev, "too many channels");
		return;
	}

	channel = &ipc_imem->channels[ipc_imem->nr_of_channels];
	channel->channel_id = ipc_imem->nr_of_channels;
	channel->ctype = ctype;
	channel->index = chnl_cfg.id;
	channel->net_err_count = 0;
	channel->state = IMEM_CHANNEL_FREE;
	ipc_imem->nr_of_channels++;

	ipc_imem_channel_update(ipc_imem, channel->channel_id, chnl_cfg,
				IRQ_MOD_OFF);

	skb_queue_head_init(&channel->ul_list);

	init_completion(&channel->ul_sem);
	mutex_init(&channel->probe_lock);
	init_completion(&channel->probe_ul_sem);
	channel->probe_ul_pending = false;
}

void ipc_imem_channel_update(struct iosm_imem *ipc_imem, int id,
			     struct ipc_chnl_cfg chnl_cfg, u32 irq_moderation)
{
	struct ipc_mem_channel *channel;

	if (id < 0 || id >= ipc_imem->nr_of_channels) {
		dev_err(ipc_imem->dev, "invalid channel id %d", id);
		return;
	}

	channel = &ipc_imem->channels[id];

	if (channel->state != IMEM_CHANNEL_FREE &&
	    channel->state != IMEM_CHANNEL_RESERVED) {
		dev_err(ipc_imem->dev, "invalid channel state %d",
			channel->state);
		return;
	}

	channel->ul_pipe.nr_of_entries = chnl_cfg.ul_nr_of_entries;
	channel->ul_pipe.pipe_nr = chnl_cfg.ul_pipe;
	channel->ul_pipe.is_open = false;
	channel->ul_pipe.irq = IPC_UL_PIPE_IRQ_VECTOR;
	channel->ul_pipe.channel = channel;
	channel->ul_pipe.dir = IPC_MEM_DIR_UL;
	channel->ul_pipe.accumulation_backoff = chnl_cfg.accumulation_backoff;
	channel->ul_pipe.irq_moderation = irq_moderation;
	channel->ul_pipe.buf_size = 0;

	channel->dl_pipe.nr_of_entries = chnl_cfg.dl_nr_of_entries;
	channel->dl_pipe.pipe_nr = chnl_cfg.dl_pipe;
	channel->dl_pipe.is_open = false;
	channel->dl_pipe.irq = IPC_DL_PIPE_IRQ_VECTOR;
	channel->dl_pipe.channel = channel;
	channel->dl_pipe.dir = IPC_MEM_DIR_DL;
	channel->dl_pipe.accumulation_backoff = chnl_cfg.accumulation_backoff;
	channel->dl_pipe.irq_moderation = irq_moderation;
	channel->dl_pipe.buf_size = chnl_cfg.dl_buf_size;
}

static void ipc_imem_channel_reset(struct iosm_imem *ipc_imem)
{
	int i;

	for (i = 0; i < ipc_imem->nr_of_channels; i++) {
		struct ipc_mem_channel *channel;

		channel = &ipc_imem->channels[i];

		ipc_imem_pipe_cleanup(ipc_imem, &channel->dl_pipe);
		ipc_imem_pipe_cleanup(ipc_imem, &channel->ul_pipe);

		ipc_imem_channel_free(channel);
	}
}

void ipc_imem_pipe_cleanup(struct iosm_imem *ipc_imem, struct ipc_pipe *pipe)
{
	struct sk_buff *skb;

	/* Force pipe to closed state also when not explicitly closed through
	 * ipc_imem_pipe_close()
	 */
	pipe->is_open = false;

	/* Empty the uplink skb accumulator. */
	while ((skb = skb_dequeue(&pipe->channel->ul_list)))
		ipc_pcie_kfree_skb(ipc_imem->pcie, skb);

	ipc_protocol_pipe_cleanup(ipc_imem->ipc_protocol, pipe);
}

/* Send IPC protocol uninit to the modem when Link is active. */
static void ipc_imem_device_ipc_uninit(struct iosm_imem *ipc_imem)
{
	int timeout = IPC_MODEM_UNINIT_TIMEOUT_MS;
	enum ipc_mem_device_ipc_state ipc_state;

	/* When PCIe link is up set IPC_UNINIT
	 * of the modem otherwise ignore it when PCIe link down happens.
	 */
	if (ipc_pcie_check_data_link_active(ipc_imem->pcie)) {
		/* set modem to UNINIT
		 * (in case we want to reload the AP driver without resetting
		 * the modem)
		 */
		ipc_doorbell_fire(ipc_imem->pcie, IPC_DOORBELL_IRQ_IPC,
				  IPC_MEM_DEVICE_IPC_UNINIT);
		ipc_state = ipc_mmio_get_ipc_state(ipc_imem->mmio);

		/* Wait for maximum 30ms to allow the Modem to uninitialize the
		 * protocol.
		 */
		while ((ipc_state <= IPC_MEM_DEVICE_IPC_DONT_CARE) &&
		       (ipc_state != IPC_MEM_DEVICE_IPC_UNINIT) &&
		       (timeout > 0)) {
			usleep_range(1000, 1250);
			timeout--;
			ipc_state = ipc_mmio_get_ipc_state(ipc_imem->mmio);
		}
	}
}

void ipc_imem_cleanup(struct iosm_imem *ipc_imem)
{
	WRITE_ONCE(ipc_imem->phase, IPC_P_OFF_REQ);

	/* Stop parameter-triggered work before draining workers that use imem. */
	mutex_lock(&auto_flash_lock);
	if (auto_flash_imem == ipc_imem)
		auto_flash_imem = NULL;
	mutex_unlock(&auto_flash_lock);
	cancel_delayed_work_sync(&ipc_imem->probe_work);
	cancel_delayed_work_sync(&ipc_imem->auto_flash_work);

	/* forward MDM_NOT_READY to listeners */
	ipc_uevent_send(ipc_imem->dev, UEVENT_MDM_NOT_READY);

	hrtimer_cancel(&ipc_imem->td_alloc_timer);
	hrtimer_cancel(&ipc_imem->tdupdate_timer);
	hrtimer_cancel(&ipc_imem->fast_update_timer);
	hrtimer_cancel(&ipc_imem->startup_timer);

	/* cancel the workqueue */
	cancel_work_sync(&ipc_imem->run_state_worker);

	if (test_and_clear_bit(FULLY_FUNCTIONAL, &ipc_imem->flag)) {
		ipc_mux_deinit(ipc_imem->mux);
		ipc_debugfs_deinit(ipc_imem);
		ipc_wwan_deinit(ipc_imem->wwan);
		ipc_port_deinit(ipc_imem->ipc_port);
	}

	if (test_and_clear_bit(IOSM_DEVLINK_INIT, &ipc_imem->flag))
		ipc_devlink_deinit(ipc_imem->ipc_devlink);

	ipc_imem_device_ipc_uninit(ipc_imem);
	ipc_imem_channel_reset(ipc_imem);

	iosm_hbi_deinit(ipc_imem);
	iosm_rti_deinit(ipc_imem);
	ipc_protocol_deinit(ipc_imem->ipc_protocol);
	ipc_task_deinit(ipc_imem->ipc_task);

	kfree(ipc_imem->ipc_task);
	kfree(ipc_imem->mmio);

	ipc_imem->phase = IPC_P_OFF;
}

/* After CP has unblocked the PCIe link, save the start address of the doorbell
 * scratchpad and prepare the shared memory region. If the flashing to RAM
 * procedure shall be executed, copy the chip information from the doorbell
 * scratchtpad to the application buffer and wake up the flash app.
 */
static int ipc_imem_config(struct iosm_imem *ipc_imem)
{
	enum ipc_phase phase;

	/* Initialize the semaphore for the blocking read UL/DL transfer. */
	init_completion(&ipc_imem->ul_pend_sem);

	init_completion(&ipc_imem->dl_pend_sem);

	/* clear internal flags */
	ipc_imem->ipc_status = IPC_MEM_DEVICE_IPC_UNINIT;
	ipc_imem->enter_runtime = 0;

	phase = ipc_imem_phase_update(ipc_imem);

	/* Either CP shall be in the power off or power on phase. */
	switch (phase) {
	case IPC_P_ROM:
		ipc_imem->hrtimer_period = ktime_set(0, 1000 * 1000 * 1000ULL);
		/* poll execution stage (for delayed start, e.g. NAND) */
		if (!hrtimer_active(&ipc_imem->startup_timer))
			hrtimer_start(&ipc_imem->startup_timer,
				      ipc_imem->hrtimer_period,
				      HRTIMER_MODE_REL);
		return 0;

	case IPC_P_PSI:
	case IPC_P_EBL:
	case IPC_P_RUN:
		/* The initial IPC state is IPC_MEM_DEVICE_IPC_UNINIT. */
		ipc_imem->ipc_requested_state = IPC_MEM_DEVICE_IPC_UNINIT;

		/* Verify the exepected initial state. */
		if (ipc_imem->ipc_requested_state ==
		    ipc_mmio_get_ipc_state(ipc_imem->mmio)) {
			ipc_imem_ipc_init_check(ipc_imem);

			return 0;
		}
		dev_err(ipc_imem->dev,
			"ipc_status(%d) != IPC_MEM_DEVICE_IPC_UNINIT",
			ipc_mmio_get_ipc_state(ipc_imem->mmio));
		break;
	case IPC_P_CRASH:
	case IPC_P_CD_READY:
		dev_dbg(ipc_imem->dev,
			"Modem is in phase %d, reset Modem to collect CD",
			phase);
		return 0;
	default:
		dev_err(ipc_imem->dev, "unexpected operation phase %d", phase);
		break;
	}

	complete(&ipc_imem->dl_pend_sem);
	complete(&ipc_imem->ul_pend_sem);
	ipc_imem->phase = IPC_P_OFF;
	return -EIO;
}

/*
 * Bring-up aid: load the ROM's PSI and the EBL from /lib/firmware as soon as
 * the flash link is established, instead of waiting for a userspace devlink
 * client. The iPhone 7 Plus baseband has no flash of its own and its ROM
 * times out if nothing is loaded.
 */
static bool probe_personalization;
module_param(probe_personalization, bool, 0644);
MODULE_PARM_DESC(probe_personalization,
		 "Load restore PSI and query the 0xEE personalization info (bring-up)");

static bool probe_ebl;
module_param(probe_ebl, bool, 0644);
MODULE_PARM_DESC(probe_ebl,
		 "After PSI is up, load the EBL image (bring-up)");

static bool probe_restore;
module_param(probe_restore, bool, 0644);
MODULE_PARM_DESC(probe_restore,
		 "Try the restore PSI first instead of the normal PSI (bring-up)");

static bool probe_ticket;
module_param(probe_ticket, bool, 0644);
MODULE_PARM_DESC(probe_ticket,
		 "Push bbticket.der to the secure PSI before the EBL (bring-up)");

static bool probe_ticket_wait;
module_param(probe_ticket_wait, bool, 0644);
MODULE_PARM_DESC(probe_ticket_wait,
		 "Wait for bbticket_live.der after reading the PSI nonce (bring-up)");

static bool probe_ticket_stop_before_close;
module_param(probe_ticket_stop_before_close, bool, 0644);
MODULE_PARM_DESC(probe_ticket_stop_before_close,
		 "Stop after the ticket response, before secure close (bring-up)");

bool iosm_probe_ebl_swap;
module_param_named(probe_ebl_swap, iosm_probe_ebl_swap, bool, 0644);
MODULE_PARM_DESC(probe_ebl_swap,
		 "Try the boot pair with the uplink/downlink pipes swapped (bring-up)");

bool iosm_probe_ebl_reopen;
module_param_named(probe_ebl_reopen, iosm_probe_ebl_reopen, bool, 0644);
MODULE_PARM_DESC(probe_ebl_reopen,
		 "Close and reopen the boot pipes after the secure close (bring-up)");

/* The iPhone PSI uses Apple's RTI personality: boot pipes 0/1 carry 128
 * transfer descriptors at exec stage 0xfeedbeef, not the 6/3 entries of the
 * Intel HBI flash channel.  With the small rings the CP's head/tail (modulo
 * 128) stops matching the driver's after the secure exchange, so later TDs
 * are queued but never consumed.
 */
bool iosm_probe_rti_boot;
module_param_named(probe_rti_boot, iosm_probe_rti_boot, bool, 0644);
MODULE_PARM_DESC(probe_rti_boot,
		 "Open the boot pipes with the RTI 128-entry rings (bring-up)");

bool iosm_probe_hbi;
module_param_named(probe_hbi, iosm_probe_hbi, bool, 0644);
MODULE_PARM_DESC(probe_hbi,
		 "Use the Apple/HBI control page for the post-secure EBL (bring-up)");

bool iosm_probe_hbi_early;
module_param_named(probe_hbi_early, iosm_probe_hbi_early, bool, 0644);
MODULE_PARM_DESC(probe_hbi_early,
		 "Install the HBI control page before PSI load and test 0xEE (bring-up)");

bool iosm_probe_rti_pool;
module_param_named(probe_rti_pool, iosm_probe_rti_pool, bool, 0644);
MODULE_PARM_DESC(probe_rti_pool,
		 "Use Apple's RTI control page for the post-secure EBL (bring-up)");

bool iosm_probe_ktl_read;
module_param_named(probe_ktl, iosm_probe_ktl_read, bool, 0644);
MODULE_PARM_DESC(probe_ktl_read,
		 "Let the PSI send 0xAA00 before loading the EBL (bring-up)");

static bool probe_ebl_preclose;
module_param_named(probe_ebl_preclose, probe_ebl_preclose, bool, 0644);
MODULE_PARM_DESC(probe_ebl_preclose,
		 "Send the EBL start before the secure close (bring-up)");

static bool probe_rti_preclose;
module_param_named(probe_rti_preclose, probe_rti_preclose, bool, 0644);
MODULE_PARM_DESC(probe_rti_preclose,
		 "Build the RTI page before the close and send close/cmd2 over it");

bool iosm_probe_dl4;
module_param_named(probe_dl4, iosm_probe_dl4, bool, 0644);
MODULE_PARM_DESC(iosm_probe_dl4,
		 "Open the flash DL ring with four entries (bring-up)");

static bool probe_close2;
module_param_named(probe_close2, probe_close2, bool, 0644);
MODULE_PARM_DESC(probe_close2,
		 "Send a second secure close after the first is consumed (bring-up)");

static unsigned int probe_close_delay_ms;
module_param_named(probe_close_delay_ms, probe_close_delay_ms, uint, 0644);
MODULE_PARM_DESC(probe_close_delay_ms,
		 "Delay the secure close by this many milliseconds (bring-up)");

static bool probe_close_pad;
module_param_named(probe_close_pad, probe_close_pad, bool, 0644);
MODULE_PARM_DESC(probe_close_pad,
		 "Send the close with SCS length 2 in an 8-byte DMA buffer (bring-up)");

static bool probe_close_sticky;
module_param_named(probe_close_sticky, probe_close_sticky, bool, 0644);
MODULE_PARM_DESC(probe_close_sticky,
		 "Send the close from a coherent buffer that is never freed (bring-up)");

static bool probe_close_coherent;
module_param_named(probe_close_coherent, probe_close_coherent, bool, 0644);
MODULE_PARM_DESC(probe_close_coherent,
		 "Send the close from a coherent DMA buffer with TD length 2 (bring-up)");

static bool probe_close_td8;
module_param_named(probe_close_td8, probe_close_td8, bool, 0644);
MODULE_PARM_DESC(probe_close_td8,
		 "Send the close as an 8-byte TD (C1 0E + 6 zero bytes) (bring-up)");

static bool probe_close_repeat;
module_param_named(probe_close_repeat, probe_close_repeat, bool, 0644);
MODULE_PARM_DESC(probe_close_repeat,
		 "Send a 2-byte close backed by a repeated C1 0E buffer (bring-up)");

static bool probe_close_fast;
module_param_named(probe_close_fast, probe_close_fast, bool, 0644);
MODULE_PARM_DESC(probe_close_fast,
		 "Send the 0x02 EBL start immediately after the close (bring-up)");

bool iosm_probe_ktl_stop_ack;
module_param_named(probe_ktl_stop_ack, iosm_probe_ktl_stop_ack, bool, 0644);
MODULE_PARM_DESC(iosm_probe_ktl_stop_ack,
		 "Stop after the PSI 0xAA00 start ACK, before the EBL image");

static unsigned int probe_ebl_start_ack_word = U32_MAX;
module_param(probe_ebl_start_ack_word, uint, 0644);
MODULE_PARM_DESC(probe_ebl_start_ack_word,
		 "EBL StartAck product/config word; UINT_MAX stops before acknowledgment");

/* Keep file-data transfer separate from the metadata-only diagnostics. */
static bool probe_ebl_serve_sys_sw;
module_param(probe_ebl_serve_sys_sw, bool, 0644);
MODULE_PARM_DESC(probe_ebl_serve_sys_sw,
		 "Serve bounded SYS_SW.elf ranges; stop before other files or DoneAck");

static bool probe_ebl_serve_radio;
module_param(probe_ebl_serve_radio, bool, 0644);
MODULE_PARM_DESC(probe_ebl_serve_radio,
		 "Also serve LTEFW.elf and TDSFW.elf when SYS_SW serving is enabled");

static bool probe_ebl_serve_nvm;
module_param(probe_ebl_serve_nvm, bool, 0644);
MODULE_PARM_DESC(probe_ebl_serve_nvm,
		 "Also serve private dynamic/static NVM read data when radio serving is enabled");

/* Calibration is a separate unit-specific FDR input, absent from bbfs. */
static bool probe_ebl_serve_calib;
module_param(probe_ebl_serve_calib, bool, 0644);
MODULE_PARM_DESC(probe_ebl_serve_calib,
		 "Also serve private calib.nvm read data when NVM serving is enabled");

/* Provisioning is a separate unit-specific factory input. */
static bool probe_ebl_serve_prov;
module_param(probe_ebl_serve_prov, bool, 0644);
MODULE_PARM_DESC(probe_ebl_serve_prov,
		 "Also serve private prov.der read data when calibration serving is enabled");

/* Keep configuration and unit-specific PAC reads independently opt-in. */
static bool probe_ebl_serve_bbcfg;
module_param(probe_ebl_serve_bbcfg, bool, 0644);
MODULE_PARM_DESC(probe_ebl_serve_bbcfg,
		 "Also serve bbcfg.bin read data when provisioning serving is enabled");

static bool probe_ebl_serve_bbpac;
module_param(probe_ebl_serve_bbpac, bool, 0644);
MODULE_PARM_DESC(probe_ebl_serve_bbpac,
		 "Also serve private bbpac.der read data when configuration serving is enabled");

/* Execution is separate from loading; require the complete serving chain. */
static bool probe_ebl_done_ack;
module_param(probe_ebl_done_ack, bool, 0644);
MODULE_PARM_DESC(probe_ebl_done_ack,
		 "Acknowledge successful EBL Done after complete ordered reads; observe main stage");

static bool probe_ipc_init;
module_param_named(probe_ipc_init, probe_ipc_init, bool, 0644);
MODULE_PARM_DESC(probe_ipc_init,
		 "Run the IPC INIT->RUNNING handshake after the secure close (bring-up)");

static bool probe_dl_free;
module_param_named(probe_dl_free, probe_dl_free, bool, 0644);
MODULE_PARM_DESC(probe_dl_free,
		 "Post one extra DL buffer after the ticket (bring-up)");

static bool probe_td_dump;
module_param_named(probe_td_dump, probe_td_dump, bool, 0644);
MODULE_PARM_DESC(probe_td_dump,
		 "Dump the last DL/UL TD SCS in probe dumps (bring-up)");

static bool probe_bar2_dump;
module_param_named(probe_bar2_dump, probe_bar2_dump, bool, 0644);
MODULE_PARM_DESC(probe_bar2_dump,
		 "Dump the BAR2 scratchpad at probe checkpoints (bring-up)");

static unsigned int probe_post_poll_s;
module_param_named(probe_post_poll_s, probe_post_poll_s, uint, 0644);
MODULE_PARM_DESC(probe_post_poll_s,
		 "Poll the modem state for this many seconds after the secure close (bring-up)");

static void ipc_imem_probe_bar2_dump(struct iosm_imem *imem, const char *tag)
{
	struct iosm_pcie *pcie = imem->pcie;
	int len, n, i;

	if (!probe_bar2_dump)
		return;

	len = pci_resource_len(pcie->pci, pcie->scratchpad_bar_nr);
	n = min_t(int, len, 0x200);
	for (i = 0; i < n; i += 16) {
		u8 row[16];
		int j;

		for (j = 0; j < 16 && i + j < n; j++)
			row[j] = ioread8(pcie->scratchpad + i + j);
		dev_info(imem->dev, "probe[%s]: bar2 %#04x: %*phN\n",
			 tag, i, j, row);
	}
}

static void ipc_imem_probe_shm_dump(struct iosm_imem *imem, const char *tag)
{
	struct ipc_protocol_ap_shm *shm;
	int i;

	if (!probe_bar2_dump || !imem->ipc_protocol)
		return;
	shm = imem->ipc_protocol->p_ap_shm;
	if (!shm)
		return;
	for (i = 0; i < 0x100; i += 16)
		dev_info(imem->dev, "probe[%s]: shm %#04x: %*phN\n",
			 tag, i, 16, (u8 *)shm + i);
}

static void ipc_imem_probe_dump(struct iosm_imem *imem, const char *tag);

static void ipc_imem_probe_post_poll(struct iosm_imem *imem, const char *tag)
{
	unsigned int waited = 0;
	char ntag[40];

	if (!probe_post_poll_s)
		return;

	dev_info(imem->dev, "probe: post-close poll %u s\n",
		 probe_post_poll_s);
	while (waited < probe_post_poll_s) {
		msleep(1000);
		waited++;
		if (waited == 1 || waited == 5 || waited == 15 ||
		    waited == 30 || waited == 60 || waited == probe_post_poll_s) {
			snprintf(ntag, sizeof(ntag), "%s+%us", tag, waited);
			ipc_imem_probe_dump(imem, ntag);
			ipc_imem_probe_bar2_dump(imem, ntag);
			ipc_imem_probe_shm_dump(imem, ntag);
		}
	}
}

static void ipc_imem_probe_dump(struct iosm_imem *imem, const char *tag)
{
	struct iosm_mmio *m = imem->mmio;
	u32 lo = ioread32(m->base + m->offset.psi_address);
	u32 hi = ioread32(m->base + m->offset.psi_address + 4);
	u32 size = ioread32(m->base + m->offset.psi_size);

	dev_info(imem->dev,
		 "probe[%s]: stage %#x chip %#x rom_exit %#x psi %#x%08x/%#x ipc %#x db %#x %#x %#x %#x\n",
		 tag, ioread32(m->base + m->offset.exec_stage),
		 ioread32(m->base + m->offset.chip_info),
		 ioread32(m->base + m->offset.rom_exit_code),
		 hi, lo, size,
		 ioread32(m->base + m->offset.ipc_status),
		 ioread32(imem->pcie->ipc_regs + 0x0),
		 ioread32(imem->pcie->ipc_regs + 0x4),
		 ioread32(imem->pcie->ipc_regs + 0x8),
		 ioread32(imem->pcie->ipc_regs + 0xc));
	dev_info(imem->dev,
		 "probe[%s]: bar0 %#x %#x %#x %#x %#x %#x %#x %#x\n",
		 tag,
		 ioread32(imem->pcie->ipc_regs + 0x10),
		 ioread32(imem->pcie->ipc_regs + 0x14),
		 ioread32(imem->pcie->ipc_regs + 0x18),
		 ioread32(imem->pcie->ipc_regs + 0x1c),
		 ioread32(imem->pcie->ipc_regs + 0x20),
		 ioread32(imem->pcie->ipc_regs + 0x24),
		 ioread32(imem->pcie->ipc_regs + 0x28),
		 ioread32(imem->pcie->ipc_regs + 0x2c));
	if (imem->ipc_protocol) {
		struct iosm_pm *pm = &imem->ipc_protocol->pm;

		dev_info(imem->dev,
			 "probe[%s]: pm host %d ap %d cp %d pend %d dbw %#x %#x %#x\n",
			 tag, pm->host_pm_state, pm->ap_state, pm->cp_state,
			 pm->pending_hpda_update,
			 ioread32(imem->pcie->ipc_regs +
				  imem->pcie->doorbell_write),
			 ioread32(imem->pcie->ipc_regs +
				  imem->pcie->doorbell_write +
				  imem->pcie->doorbell_reg_offset),
			 ioread32(imem->pcie->ipc_regs +
				  imem->pcie->doorbell_write +
				  2 * imem->pcie->doorbell_reg_offset));
	}
	if (imem->ipc_devlink && imem->ipc_devlink->devlink_sio.channel) {
		struct ipc_mem_channel *ch =
			imem->ipc_devlink->devlink_sio.channel;

		dev_info(imem->dev,
			 "probe[%s]: ch %d state %d open %d ul %u q %u\n",
			 tag, ch->channel_id, ch->state,
			 ch->ul_pipe.is_open, skb_queue_len(&ch->ul_list),
			 ch->ul_pipe.nr_of_queued_entries);
		dev_info(imem->dev,
			 "probe[%s]: ulp %d h%d t%d n%d | dlp %d h%d t%d n%d\n",
			 tag, ch->ul_pipe.pipe_nr, ch->ul_pipe.old_head,
			 ch->ul_pipe.old_tail, ch->ul_pipe.nr_of_entries,
			 ch->dl_pipe.pipe_nr, ch->dl_pipe.old_head,
			 ch->dl_pipe.old_tail, ch->dl_pipe.nr_of_entries);
		if (probe_td_dump && ch->ul_pipe.tdr_start &&
		    ch->dl_pipe.tdr_start) {
			u32 dn = ch->dl_pipe.nr_of_entries;
			u32 un = ch->ul_pipe.nr_of_entries;
			u32 di = (ch->dl_pipe.old_tail + dn - 1) % dn;
			u32 ui = (ch->ul_pipe.old_tail + un - 1) % un;
			u32 ds = le32_to_cpu(ch->dl_pipe.tdr_start[di].scs);
			u32 us = le32_to_cpu(ch->ul_pipe.tdr_start[ui].scs);

			dev_info(imem->dev,
				 "probe[%s]: td dl[%u] %#x len %u st %u | ul[%u] %#x len %u st %u\n",
				 tag, di, ds, ds & SIZE_MASK,
				 ds >> COMPLETION_STATUS, ui, us,
				 us & SIZE_MASK, us >> COMPLETION_STATUS);
		}
	}
	if (imem->ipc_protocol && imem->ipc_protocol->p_ap_shm) {
		struct ipc_protocol_ap_shm *shm =
			imem->ipc_protocol->p_ap_shm;
		int p;

		dev_info(imem->dev,
			 "probe[%s]: shm msg h%u t%u | p0 h%u t%u | p1 h%u t%u\n",
			 tag, le32_to_cpu(shm->msg_head),
			 le32_to_cpu(shm->msg_tail),
			 le32_to_cpu(shm->head_array[0]),
			 le32_to_cpu(shm->tail_array[0]),
			 le32_to_cpu(shm->head_array[1]),
			 le32_to_cpu(shm->tail_array[1]));
		if (imem->ipc_devlink &&
		    imem->ipc_devlink->devlink_sio.channel) {
			struct ipc_mem_channel *ch =
				imem->ipc_devlink->devlink_sio.channel;

			p = ch->ul_pipe.pipe_nr;
			dev_info(imem->dev,
				 "probe[%s]: shm ulp%d h%u t%u | dlp%d h%u t%u\n",
				 tag, p, le32_to_cpu(shm->head_array[p]),
				 le32_to_cpu(shm->tail_array[p]),
				 ch->dl_pipe.pipe_nr,
				 le32_to_cpu(shm->head_array[ch->dl_pipe.pipe_nr]),
				 le32_to_cpu(shm->tail_array[ch->dl_pipe.pipe_nr]));
		}
	}
}

/* Bring-up helper: the flash DL ring is left at head + 1 == tail after
 * the ticket hash reply, so the normal allocator refuses to post the buffer
 * the CP is waiting on.  Temporarily move tail one slot to let the normal
 * allocator post exactly one buffer, then restore it.  The CP sees head
 * advance and can complete the 680-byte hash send.
 */
static void ipc_imem_probe_dl_free_one(struct iosm_imem *imem)
{
	struct ipc_protocol_ap_shm *shm;
	struct ipc_mem_channel *ch;
	struct ipc_pipe *pipe;
	u32 p, head, tail, save, save_max;
	bool ok;

	if (!imem->ipc_protocol || !imem->ipc_devlink)
		return;
	shm = imem->ipc_protocol->p_ap_shm;
	ch = imem->ipc_devlink->devlink_sio.channel;
	if (!shm || !ch || !ch->dl_pipe.is_open)
		return;
	pipe = &ch->dl_pipe;
	p = pipe->pipe_nr;
	head = le32_to_cpu(shm->head_array[p]);
	tail = le32_to_cpu(shm->tail_array[p]);
	dev_info(imem->dev,
		 "probe: dl free queued %u/%u h%u t%u n%u\n",
		 pipe->nr_of_queued_entries, pipe->max_nr_of_queued_entries,
		 head, tail, pipe->nr_of_entries);
	save = tail;
	save_max = pipe->max_nr_of_queued_entries;
	pipe->max_nr_of_queued_entries = pipe->nr_of_entries;
	shm->tail_array[p] = cpu_to_le32((tail + 1) % pipe->nr_of_entries);
	ok = ipc_imem_dl_skb_alloc(imem, pipe);
	shm->tail_array[p] = cpu_to_le32(save);
	pipe->max_nr_of_queued_entries = save_max;
	dev_info(imem->dev,
		 "probe: dl free one %d h%u->%u t%u n%u q%u\n",
		 ok, head, le32_to_cpu(shm->head_array[p]), save,
		 pipe->nr_of_entries, pipe->nr_of_queued_entries);
}

static bool ipc_imem_wait_close_consumed(struct iosm_imem *imem)
{
	struct ipc_protocol_ap_shm *shm;
	struct ipc_mem_channel *ch;
	u32 head;
	int p, i;

	if (!imem->ipc_protocol || !imem->ipc_devlink)
		return false;
	shm = imem->ipc_protocol->p_ap_shm;
	ch = imem->ipc_devlink->devlink_sio.channel;
	if (!shm || !ch)
		return false;

	p = ch->ul_pipe.pipe_nr;
	head = le32_to_cpu(shm->head_array[p]);
	for (i = 0; i < 100; i++) {
		if (le32_to_cpu(shm->tail_array[p]) == head)
			return true;
		usleep_range(500, 1000);
	}
	return le32_to_cpu(shm->tail_array[p]) == head;
}

#define IPC_PROBE_EBL_PACKET_SIZE 1024
#define IPC_PROBE_EBL_MAX_REQUESTS 256

static int ipc_imem_probe_ebl_packet(struct iosm_imem *imem, u8 *packet,
				     u32 *size)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(5000);
	u32 received = 0, expected = 0, count, payload;
	int ret;

	*size = 0;
	do {
		if (READ_ONCE(imem->phase) == IPC_P_OFF_REQ)
			return -ESHUTDOWN;
		if (time_after_eq(jiffies, deadline))
			return -ETIMEDOUT;
		count = 0;
		ret = ipc_imem_sys_devlink_read(imem->ipc_devlink,
						packet + received,
						IPC_PROBE_EBL_PACKET_SIZE - received,
						&count);
		if (ret)
			return ret;
		if (!count)
			return -EPROTO;
		received += count;
		*size = received;
		if (received >= 8) {
			payload = get_unaligned_le32(packet + 4);
			if (payload > IPC_PROBE_EBL_PACKET_SIZE - 8)
				return -EPROTO;
			expected = payload + 8;
			if (received > expected)
				return -EPROTO;
		}
	} while (!expected || received < expected);
	return 0;
}

static int ipc_imem_probe_ebl_filename(const u8 *packet, u32 size,
				       u32 *name_len)
{
	u32 len, i;

	if (size < 20)
		return -EPROTO;
	len = get_unaligned_le32(packet + 16);
	if (!len || len != size - 20)
		return -EPROTO;
	/* Tolerate a single trailing NUL, but no embedded controls. */
	if (!packet[size - 1])
		len--;
	if (!len)
		return -EPROTO;
	for (i = 0; i < len; i++) {
		if (!isprint(packet[20 + i]))
			return -EPROTO;
	}
	*name_len = len;
	return 0;
}

static int ipc_imem_probe_ebl_main(struct iosm_imem *imem)
{
	__le32 ack[] = { cpu_to_le32(5), 0 };
	u32 stage, ipc, previous = U32_MAX;
	bool run_seen = false;
	int i, ret;

	if (READ_ONCE(imem->phase) == IPC_P_OFF_REQ)
		return -ESHUTDOWN;
	stage = ipc_mmio_get_exec_stage(imem->mmio);
	dev_info(imem->dev, "probe: EBL pre-DoneAck stage %#x\n", stage);
	if (stage != IPC_MEM_EXEC_STAGE_EBL)
		return -EPROTO;
	ret = ipc_imem_sys_devlink_write_nowait(imem->ipc_devlink,
						(u8 *)ack, sizeof(ack));
	dev_info(imem->dev, "probe: EBL DoneAck queue ret %d\n", ret);
	if (ret)
		return ret;

	/* Queueing the ACK is not proof of execution. No IPC INIT is added here;
	 * normal IOSM interrupt handling remains active during this observation.
	 */
	for (i = 0; i <= 100; i++) {
		if (READ_ONCE(imem->phase) == IPC_P_OFF_REQ)
			return -ESHUTDOWN;
		stage = ipc_mmio_get_exec_stage(imem->mmio);
		ipc = ipc_mmio_get_ipc_state(imem->mmio);
		if (stage != previous) {
			dev_info(imem->dev,
				 "probe: EBL post-DoneAck stage %#x ipc %#x after %u ms\n",
				 stage, ipc, i * 100);
			previous = stage;
		}
		if (stage == IPC_MEM_EXEC_STAGE_RUN && !run_seen) {
			dev_info(imem->dev,
				 "probe: EBL main execution observed stage %#x ipc %#x after %u ms\n",
				 stage, ipc, i * 100);
			run_seen = true;
		}
		if (stage == IPC_MEM_EXEC_STAGE_CRASH ||
		    stage == IPC_MEM_EXEC_STAGE_CD_READY)
			return -EIO;
		if (i < 100)
			msleep(100);
	}
	dev_info(imem->dev,
		 "probe: EBL main observation final stage %#x ipc %#x after 10000 ms\n",
		 stage, ipc);
	if (stage == IPC_MEM_EXEC_STAGE_RUN)
		return 0;
	dev_info(imem->dev, "probe: EBL main execution observation timed out\n");
	return -ETIMEDOUT;
}

enum ipc_probe_ebl_file_stage {
	IPC_PROBE_EBL_METADATA,
	IPC_PROBE_EBL_SYS_SW,
	IPC_PROBE_EBL_RADIO,
	IPC_PROBE_EBL_NVM,
	IPC_PROBE_EBL_CALIB,
	IPC_PROBE_EBL_PROV,
	IPC_PROBE_EBL_BBCFG,
	IPC_PROBE_EBL_BBPAC,
};

/* Acknowledge Start only with an explicit product/config word. File-data
 * serving is a separate opt-in and never opens a modem-supplied path.
 */
static int ipc_imem_probe_ebl_readfile(struct iosm_imem *imem, u32 word)
{
	__le32 ack[] = {
		cpu_to_le32(2), cpu_to_le32(16), cpu_to_le32(word), 0, 0, 0,
	};
	static const struct {
		const char *name;
		const char *path;
		enum ipc_probe_ebl_file_stage min_stage;
	} files[] = {
		{ "SYS_SW.elf", "intel/xmm7360/SYS_SW.elf", IPC_PROBE_EBL_SYS_SW },
		{ "LTEFW.elf", "intel/xmm7360/LTEFW.elf", IPC_PROBE_EBL_RADIO },
		{ "TDSFW.elf", "intel/xmm7360/TDSFW.elf", IPC_PROBE_EBL_RADIO },
		{ "dynamic.nvm", "intel/xmm7360/dynamic.nvm", IPC_PROBE_EBL_NVM },
		{ "static.nvm", "intel/xmm7360/static.nvm", IPC_PROBE_EBL_NVM },
		{ "calib.nvm", "intel/xmm7360/calib.nvm", IPC_PROBE_EBL_CALIB },
		{ "prov.der", "intel/xmm7360/prov.der", IPC_PROBE_EBL_PROV },
		{ "bbcfg.bin", "intel/xmm7360/bbcfg.bin", IPC_PROBE_EBL_BBCFG },
		{ "bbpac.der", "intel/xmm7360/bbpac.der", IPC_PROBE_EBL_BBPAC },
	};
	const struct firmware *images[ARRAY_SIZE(files)] = {};
	u32 file_bytes[ARRAY_SIZE(files)] = {};
	u32 file_requests[ARRAY_SIZE(files)] = {};
	bool serve = READ_ONCE(probe_ebl_serve_sys_sw);
	bool radio = serve && READ_ONCE(probe_ebl_serve_radio);
	bool nvm = radio && READ_ONCE(probe_ebl_serve_nvm);
	bool calib = nvm && READ_ONCE(probe_ebl_serve_calib);
	bool prov = calib && READ_ONCE(probe_ebl_serve_prov);
	bool bbcfg = prov && READ_ONCE(probe_ebl_serve_bbcfg);
	bool bbpac = bbcfg && READ_ONCE(probe_ebl_serve_bbpac);
	bool done_ack = READ_ONCE(probe_ebl_done_ack);
	enum ipc_probe_ebl_file_stage stage = IPC_PROBE_EBL_METADATA;
	u32 size = 0, type, name_len, offset, length, sent, chunk, total = 0;
	u32 requests = 0, loaded = 0, i, j, status;
	unsigned long deadline;
	u8 *packet;
	int ret;

	if (done_ack && !bbpac)
		return -EINVAL;
	if (serve)
		stage = IPC_PROBE_EBL_SYS_SW;
	if (radio)
		stage = IPC_PROBE_EBL_RADIO;
	if (nvm)
		stage = IPC_PROBE_EBL_NVM;
	if (calib)
		stage = IPC_PROBE_EBL_CALIB;
	if (prov)
		stage = IPC_PROBE_EBL_PROV;
	if (bbcfg)
		stage = IPC_PROBE_EBL_BBCFG;
	if (bbpac)
		stage = IPC_PROBE_EBL_BBPAC;

	/* Apple's control-packet limit does not bound raw file-data writes. */
	packet = kmalloc(IPC_PROBE_EBL_PACKET_SIZE, GFP_KERNEL);
	if (!packet)
		return -ENOMEM;
	if (serve) {
		for (j = 0; j < ARRAY_SIZE(files); j++) {
			if (files[j].min_stage > stage)
				continue;
			ret = request_firmware_direct(&images[j], files[j].path,
						      imem->dev);
			if (ret)
				goto out;
			if (!images[j]->size || images[j]->size > SZ_64M - loaded) {
				ret = -EFBIG;
				goto out;
			}
			loaded += images[j]->size;
		}
	}
	if (READ_ONCE(imem->phase) == IPC_P_OFF_REQ) {
		ret = -ESHUTDOWN;
		goto out;
	}
	ret = ipc_imem_sys_devlink_write_nowait(imem->ipc_devlink,
						(u8 *)ack, sizeof(ack));
	dev_info(imem->dev, "probe: EBL StartAck queue ret %d word %#x\n",
		 ret, word);
	if (ret)
		goto out;

	deadline = jiffies + msecs_to_jiffies(60000);
	for (i = 0; i < IPC_PROBE_EBL_MAX_REQUESTS; i++) {
		if (time_after_eq(jiffies, deadline)) {
			ret = -ETIMEDOUT;
			goto out;
		}
		ret = ipc_imem_probe_ebl_packet(imem, packet, &size);
		if (ret)
			goto out;
		type = get_unaligned_le32(packet);
		if (type == 4 && serve && size == 12 && requests) {
			status = get_unaligned_le32(packet + 8);
			dev_info(imem->dev, "probe: EBL Done status %#x\n", status);
			if (status != 0x100) {
				ret = -EIO;
				goto out;
			}
			if (done_ack) {
				for (j = 0; j < ARRAY_SIZE(files); j++) {
					if (files[j].min_stage > stage)
						continue;
					if (file_bytes[j] != images[j]->size) {
						dev_err(imem->dev,
							"probe: refusing EBL DoneAck: incomplete %s (%u/%zu)\n",
							files[j].name, file_bytes[j],
							images[j]->size);
						ret = -ENODATA;
						goto out;
					}
				}
				ret = ipc_imem_probe_ebl_main(imem);
				goto out;
			}
			dev_info(imem->dev, "probe: stopped before EBL DoneAck\n");
			goto out;
		}
		if (type != 3) {
			ret = -EPROTO;
			goto out;
		}
		ret = ipc_imem_probe_ebl_filename(packet, size, &name_len);
		if (ret)
			goto out;
		offset = get_unaligned_le32(packet + 8);
		length = get_unaligned_le32(packet + 12);
		dev_info(imem->dev,
			 "probe: EBL Readfile offset %u length %u name %.*s\n",
			 offset, length, (int)name_len, packet + 20);
		if (!serve) {
			dev_info(imem->dev, "probe: stopped before EBL file data\n");
			goto out;
		}
		for (j = 0; j < ARRAY_SIZE(files); j++) {
			if (images[j] && name_len == strlen(files[j].name) &&
			    !memcmp(packet + 20, files[j].name, name_len))
				break;
		}
		if (j == ARRAY_SIZE(files)) {
			dev_info(imem->dev,
				 "probe: stopped before unserved EBL file %.*s\n",
				 (int)name_len, packet + 20);
			if (!requests)
				ret = -EOPNOTSUPP;
			goto out;
		}
		/* Subtract before comparing so offset + length cannot overflow. */
		if (!length || offset > images[j]->size ||
		    length > images[j]->size - offset) {
			ret = -ERANGE;
			goto out;
		}
		if (done_ack && offset != file_bytes[j]) {
			dev_err(imem->dev,
				"probe: refusing unordered pre-DoneAck read for %s\n",
				files[j].name);
			ret = -EPROTO;
			goto out;
		}
		if (length > SZ_64M - total) {
			dev_err(imem->dev,
				"probe: EBL cumulative transfer limit at %u bytes\n",
				total);
			ret = -ERANGE;
			goto out;
		}
		for (sent = 0; sent < length; sent += chunk) {
			if (READ_ONCE(imem->phase) == IPC_P_OFF_REQ) {
				ret = -ESHUTDOWN;
				goto out;
			}
			if (time_after_eq(jiffies, deadline)) {
				ret = -ETIMEDOUT;
				goto out;
			}
			chunk = min_t(u32, SZ_512K, length - sent);
			ret = ipc_imem_sys_devlink_send_cmd(imem->ipc_devlink,
							    (u8 *)images[j]->data + offset + sent,
							    chunk, 3000);
			if (ret)
				goto out;
			total += chunk;
			file_bytes[j] += chunk;
		}
		requests++;
		file_requests[j]++;
		if (radio)
			dev_info(imem->dev,
				 "probe: EBL firmware served name %s offset %u length %u total %u requests %u\n",
				 files[j].name, offset, length, total, requests);
		else
			dev_info(imem->dev,
				 "probe: EBL SYS_SW served offset %u length %u total %u requests %u\n",
				 offset, length, total, requests);
	}
	dev_err(imem->dev, "probe: EBL control request limit reached (%u)\n",
		IPC_PROBE_EBL_MAX_REQUESTS);
	ret = -E2BIG;
out:
	if (radio) {
		dev_info(imem->dev,
			 "probe: EBL firmware summary ret %d bytes %u requests %u\n",
			 ret, total, requests);
		for (j = 0; j < ARRAY_SIZE(files); j++) {
			if (files[j].min_stage > stage)
				continue;
			dev_info(imem->dev,
				 "probe: EBL file summary name %s bytes %u requests %u\n",
				 files[j].name, file_bytes[j], file_requests[j]);
		}
	} else if (serve) {
		dev_info(imem->dev,
			 "probe: EBL SYS_SW summary ret %d bytes %u requests %u\n",
			 ret, total, requests);
	}
	if (ret)
		dev_err(imem->dev,
			"probe: EBL Readfile ret %d bytes %u header %*phN\n",
			ret, size, (int)min_t(u32, size, 8), packet);
	for (j = 0; j < ARRAY_SIZE(files); j++)
		release_firmware(images[j]);
	kfree(packet);
	return ret;
}

/* Observe the ICE16 EBL Start packet. The download ACK precedes EBL
 * authentication and execution, so wait for the stage change before
 * reading the new protocol. File-data serving is separately opt-in.
 */
static int ipc_imem_probe_ebl_start(struct iosm_imem *imem)
{
	u8 packet[20];
	u32 stage, received = 0, count, start_word;
	int i, ret;

	for (i = 0; i < 100; i++) {
		if (READ_ONCE(imem->phase) == IPC_P_OFF_REQ)
			return -ESHUTDOWN;
		stage = ipc_mmio_get_exec_stage(imem->mmio);
		if (stage == IPC_MEM_EXEC_STAGE_EBL)
			break;
		if (stage != IPC_MEM_EXEC_STAGE_PSI)
			return -EPROTO;
		msleep(20);
	}
	dev_info(imem->dev, "probe: EBL execution stage %#x after %u ms\n",
		 stage, i * 20);
	if (stage != IPC_MEM_EXEC_STAGE_EBL)
		return -ETIMEDOUT;

	/* A Start packet has an eight-byte header and twelve-byte payload.
	 * Accept a header/body split across DL buffers as well as one packet.
	 */
	while (received < sizeof(packet)) {
		if (READ_ONCE(imem->phase) == IPC_P_OFF_REQ)
			return -ESHUTDOWN;
		count = 0;
		ret = ipc_imem_sys_devlink_read(imem->ipc_devlink,
						packet + received,
						sizeof(packet) - received,
						&count);
		if (ret)
			return ret;
		if (!count)
			return -EPROTO;
		received += count;
		if (received >= 8 &&
		    (get_unaligned_le32(packet) != 1 ||
		     get_unaligned_le32(packet + 4) != 12)) {
			dev_err(imem->dev, "probe: invalid EBL Start header %8phN\n",
				packet);
			return -EPROTO;
		}
	}
	dev_info(imem->dev, "probe: EBL Start packet len %u: %*phN\n",
		 received, (int)received, packet);
	start_word = READ_ONCE(probe_ebl_start_ack_word);
	if (start_word != U32_MAX)
		return ipc_imem_probe_ebl_readfile(imem, start_word);
	dev_info(imem->dev,
		 "probe: stopped before EBL StartAck and file requests\n");
	return 0;
}

static void ipc_imem_probe_work(struct work_struct *work)
{
	static const char *const images_normal[] = {
		"intel/xmm7360/psi.img",
		"intel/xmm7360/restorepsi.img",
	};
	static const char *const images_restore[] = {
		"intel/xmm7360/restorepsi.img",
		"intel/xmm7360/psi.img",
	};
	const char *const *images = probe_restore ? images_restore :
							 images_normal;
	struct iosm_imem *imem = container_of(work, struct iosm_imem,
					      probe_work.work);
	struct iosm_rpsi_cmd cmd;
	const struct firmware *psi;
	const struct firmware *fast_ebl = NULL;
	u8 rsp[128] = {0};
	u32 n = 0;
	int ret, i;

	ipc_imem_probe_dump(imem, "pre");

	if (iosm_probe_hbi_early) {
		ret = iosm_hbi_build_page(imem, false);
		dev_info(imem->dev, "HBI early: build page ret %d\n", ret);
		if (ret)
			iosm_hbi_deinit(imem);
	}

	for (i = 0; i < ARRAY_SIZE(images_normal); i++) {
		ret = request_firmware(&psi, images[i], imem->dev);
		if (ret) {
			dev_err(imem->dev, "probe: no %s: %d\n", images[i],
				ret);
			continue;
		}
		dev_info(imem->dev, "probe: trying %s (%zu bytes), stage %#x\n",
			 images[i], psi->size,
			 ipc_mmio_get_exec_stage(imem->mmio));
		ret = ipc_flash_boot_psi(imem->ipc_devlink, psi);
		release_firmware(psi);
		dev_info(imem->dev,
			 "probe: %s ret %d rom_exit %#x stage %#x phase %d\n",
			 images[i], ret, imem->rom_exit_code,
			 ipc_mmio_get_exec_stage(imem->mmio), imem->phase);
		ipc_imem_probe_dump(imem, images[i]);
		if (!ret)
			break;
	}
	if (ret) {
		dev_err(imem->dev, "probe: the ROM refuses both PSI images\n");
		return;
	}

	/* ipc_flash_boot_psi() already brought PSI up and opened the flash
	 * channel; the query can go straight out.
	 */
	dev_info(imem->dev, "probe: PSI is running, ipc state %#x\n",
		 ipc_mmio_get_ipc_state(imem->mmio));
	ipc_imem_probe_bar2_dump(imem, "pre");
	ipc_imem_probe_shm_dump(imem, "pre");

	if (iosm_probe_hbi_early && imem->hbi) {
		ret = iosm_hbi_early_test(imem);
		dev_info(imem->dev, "HBI early: test ret %d\n", ret);
		/* The PSI has read the HBI page; do not free it or fall back
		 * to the IOSM context while the PSI may still use it.
		 */
		return;
	}

	for (i = 0; i < 3; i++) {
		u8 dbuf[64];
		u32 dn = 0;

		ret = ipc_imem_sys_devlink_read(imem->ipc_devlink, dbuf,
						sizeof(dbuf), &dn);
		if (ret) {
			dev_info(imem->dev, "probe: drain %d ret %d\n", i, ret);
			break;
		}
		dev_info(imem->dev, "probe: drain %d len %u: %*phN\n", i, dn,
			 (int)min_t(u32, dn, 64), dbuf);
	}
	ret = 0;

	if (probe_personalization) {
		cmd.param.dword = 0;
		cmd.cmd = cpu_to_le16(0xEE);
		cmd.crc = cpu_to_le16(0xEE);
		ret = ipc_imem_sys_devlink_send_cmd(imem->ipc_devlink,
						    (u8 *)&cmd, sizeof(cmd),
						    1000);
		dev_info(imem->dev, "probe: 0xEE send %d\n", ret);
		if (ret)
			return;

		for (i = 0; i < 3; i++) {
			ret = ipc_imem_sys_devlink_read(imem->ipc_devlink, rsp,
							sizeof(rsp), &n);
			if (!ret && n)
				break;
			msleep(100);
		}
		dev_info(imem->dev, "probe: 0xEE read %d len %u: %*phN\n",
			 ret, n, (int)min_t(u32, n, (u32)sizeof(rsp)), rsp);
	}

	if (probe_close_fast) {
		int fret = request_firmware(&fast_ebl, "intel/xmm7360/ebl.img",
					    imem->dev);

		if (fret) {
			dev_err(imem->dev,
				"probe: fast close cannot preload ebl.img: %d\n",
				fret);
			fast_ebl = NULL;
		} else {
			dev_info(imem->dev,
				 "probe: fast close preloaded EBL (%zu bytes)\n",
				 fast_ebl->size);
		}
	}

	if (probe_ticket) {
		const char *tname = probe_ticket_wait ?
			"intel/xmm7360/bbticket_live.der" :
			"intel/xmm7360/bbticket.der";
		const struct firmware *ticket = NULL;
		u8 *frame, *treq;
		u32 tn = 0;
		u16 tlen;

		if (probe_ticket_wait) {
			if (n >= 0x48 && rsp[0] == 0xC1 && rsp[1] == 0x0E)
				dev_info(imem->dev,
					 "probe: live serial %*phN nonce %*phN\n",
					 12, rsp + 0x08, 20, rsp + 0x14);
			else
				dev_warn(imem->dev,
					 "probe: no live 0xEE identity to wait on\n");
			dev_info(imem->dev,
				 "probe: waiting up to %d s for %s\n", 180,
				 tname);
			for (i = 0; i < 720; i++) {
				if (READ_ONCE(imem->phase) == IPC_P_OFF_REQ)
					goto out_release_fast_ebl;
				ret = request_firmware_direct(&ticket, tname,
							      imem->dev);
				if (!ret && ticket->size >= 66)
					break;
				if (!ret) {
					release_firmware(ticket);
					ticket = NULL;
					ret = -EINVAL;
				}
				msleep(250);
			}
		} else {
			ret = request_firmware(&ticket, tname, imem->dev);
		}
		if (ret || !ticket || ticket->size < 66) {
			dev_err(imem->dev, "probe: no %s: %d\n", tname, ret);
			if (ticket)
				release_firmware(ticket);
			goto out_release_fast_ebl;
		}
		tlen = (u16)ticket->size;
		frame = kmalloc(2 + tlen, GFP_KERNEL);
		treq = kmalloc(4096, GFP_KERNEL);
		if (!frame || !treq) {
			kfree(frame);
			kfree(treq);
			release_firmware(ticket);
			goto out_release_fast_ebl;
		}
		frame[0] = tlen & 0xff;
		frame[1] = (tlen >> 8) & 0xff;
		memcpy(frame + 2, ticket->data, tlen);
		if (tlen >= 66) {
			dev_info(imem->dev,
				 "probe: ticket serial %*phN nonce %*phN\n",
				 12, ticket->data + 24, 20, ticket->data + 46);
			if (n >= 0x48 && rsp[0] == 0xC1 && rsp[1] == 0x0E)
				dev_info(imem->dev,
					 "probe: ticket vs live serial %d nonce %d\n",
					 !memcmp(ticket->data + 24, rsp + 0x08, 12),
					 !memcmp(ticket->data + 46, rsp + 0x14, 20));
		}
		release_firmware(ticket);

		dev_info(imem->dev, "probe: ticket push %u bytes (frame %u)\n",
			 tlen, 2 + tlen);
		ipc_imem_probe_dump(imem, "pre-ticket");
		ret = ipc_imem_sys_devlink_send_cmd(imem->ipc_devlink, frame,
						    2 + tlen, 1000);
		kfree(frame);
		dev_info(imem->dev, "probe: ticket send %d\n", ret);
		if (ret)
			goto ticket_out;

		for (i = 0; i < 3; i++) {
			ret = ipc_imem_sys_devlink_read(imem->ipc_devlink, treq,
							4096, &tn);
			if (!ret && tn)
				break;
			msleep(100);
		}
		dev_info(imem->dev, "probe: ticket read %d len %u: %*phN\n",
			 ret, tn, (int)min_t(u32, tn, 256), treq);
		if (!ret && tn >= 8)
			dev_info(imem->dev,
				 "probe: ticket records magic %#x len %u count %u\n",
				 treq[0] | (treq[1] << 8), treq[2] | (treq[3] << 8),
				 treq[4] | (treq[5] << 8) | (treq[6] << 16) |
				 ((u32)treq[7] << 24));
		ipc_imem_probe_dump(imem, "post-ticket");
		ipc_imem_probe_bar2_dump(imem, "post-ticket");
		ipc_imem_probe_shm_dump(imem, "post-ticket");

		if (probe_ticket_stop_before_close) {
			dev_info(imem->dev,
				 "probe: stopped before secure close, ticket ret %d len %u\n",
				 ret, tn);
			kfree(treq);
			goto out_release_fast_ebl;
		}

		if (probe_dl_free)
			ipc_imem_probe_dl_free_one(imem);

		if (probe_rti_preclose) {
			dev_info(imem->dev,
				 "probe: RTI preclose test, stage %#x\n",
				 ipc_mmio_get_exec_stage(imem->mmio));
			ret = iosm_rti_preclose_test(imem);
			dev_info(imem->dev,
				 "probe: RTI preclose ret %d stage %#x\n", ret,
				 ipc_mmio_get_exec_stage(imem->mmio));
			kfree(treq);
			goto out_release_fast_ebl;
		}

		if (probe_ebl_preclose) {
			const struct firmware *ebl;

			ret = request_firmware(&ebl, "intel/xmm7360/ebl.img",
					       imem->dev);
			if (ret) {
				dev_err(imem->dev,
					"probe: pre-close no ebl.img: %d\n",
					ret);
			} else {
				dev_info(imem->dev,
					 "probe: pre-close EBL (%zu bytes), stage %#x\n",
					 ebl->size,
					 ipc_mmio_get_exec_stage(imem->mmio));
				ret = ipc_flash_boot_ebl_ktl_read(
					imem->ipc_devlink, ebl);
				dev_info(imem->dev,
					 "probe: pre-close EBL ret %d stage %#x\n",
					 ret,
					 ipc_mmio_get_exec_stage(imem->mmio));
				release_firmware(ebl);
				if (!ret) {
					u8 sbuf[128];
					u32 sn = 0;
					int sret;

					sret = ipc_imem_sys_devlink_read(
						imem->ipc_devlink, sbuf,
						sizeof(sbuf), &sn);
					dev_info(imem->dev,
						 "probe: pre-close EBL start packet ret %d len %u: %*phN\n",
						 sret, sn,
						 (int)min_t(u32, sn, 128),
						 sbuf);
					kfree(treq);
					goto out_release_fast_ebl;
				}
			}
		}

		/* Bare u16 0x0EC1: make the PSI leave Secure mode. */
		{
			u8 close[2] = { 0xC1, 0x0E };

			if (probe_close_delay_ms) {
				dev_info(imem->dev,
					 "probe: close delay %u ms\n",
					 probe_close_delay_ms);
				msleep(probe_close_delay_ms);
			}

			if (probe_close_repeat)
				ret = ipc_imem_sys_devlink_send_cmd_repeat(
					imem->ipc_devlink, close, sizeof(close),
					1000);
			else if (probe_close_td8)
				ret = ipc_imem_sys_devlink_send_cmd_td8(
					imem->ipc_devlink, close, sizeof(close),
					1000);
			else if (probe_close_sticky)
				ret = ipc_imem_sys_devlink_send_cmd_sticky(
					imem->ipc_devlink, close, sizeof(close),
					1000);
			else if (probe_close_coherent)
				ret = ipc_imem_sys_devlink_send_cmd_coherent(
					imem->ipc_devlink, close, sizeof(close),
					1000);
			else if (probe_close_pad)
				ret = ipc_imem_sys_devlink_send_cmd_pad(
					imem->ipc_devlink, close, sizeof(close), 6,
					1000);
			else
				ret = ipc_imem_sys_devlink_send_cmd(
					imem->ipc_devlink, close, sizeof(close),
					1000);
			dev_info(imem->dev, "probe: ticket close %d%s\n", ret,
				 probe_close_repeat ? " (repeat C1 0E/scs 2)" :
				 probe_close_td8 ? " (td 8/scs 8)" :
				 probe_close_sticky ? " (sticky coherent/scs 2)" :
				 probe_close_coherent ? " (coherent/scs 2)" :
				 probe_close_pad ? " (pad 8/scs 2)" : "");
			if (probe_close_fast) {
				if (!ret && fast_ebl) {
					ret = ipc_flash_boot_ebl_ktl_read(
						imem->ipc_devlink, fast_ebl);
					dev_info(imem->dev,
						 "probe: fast EBL ret %d stage %#x\n",
						 ret,
						 ipc_mmio_get_exec_stage(imem->mmio));
				} else if (!fast_ebl) {
					dev_err(imem->dev,
						"probe: fast close without ebl.img\n");
					ret = -ENOENT;
				}
				kfree(treq);
				goto out_release_fast_ebl;
			}
			if (ipc_imem_wait_close_consumed(imem)) {
				/* The PSI has consumed the close.  Now switch
				 * the context-info address to the HBI page and
				 * stop the IOSM handler from touching it.
				 */
				if (iosm_probe_hbi && imem->hbi) {
					if (!imem->hbi->irq_disabled &&
					    imem->pcie->pci->irq > 0) {
						disable_irq(imem->pcie->pci->irq);
						imem->hbi->irq_disabled = true;
					}
					iosm_hbi_install_page(imem);
				}
				if (ret) {
					dev_info(imem->dev,
						 "HBI: close consumed despite ret %d\n",
						 ret);
					ret = 0;
				}
				if (probe_close2) {
					u8 close2[2] = { 0xC1, 0x0E };
					int cret2;

					cret2 = ipc_imem_sys_devlink_send_cmd(
						imem->ipc_devlink, close2,
						sizeof(close2), 1000);
					dev_info(imem->dev,
						 "probe: second close %d\n",
						 cret2);
				}
				msleep(50);
			} else {
				dev_err(imem->dev,
					"probe: close not consumed (ret %d)\n",
					ret);
				if (!ret)
					ret = -ETIMEDOUT;
			}
			ipc_imem_probe_dump(imem, "post-close");
			ipc_imem_probe_bar2_dump(imem, "post-close");
			ipc_imem_probe_shm_dump(imem, "post-close");
			ipc_imem_probe_post_poll(imem, "post-close");
			if (!ret && iosm_probe_rti_boot) {
				u8 mbuf[8];
				u32 mn = 0;
				int mret;

				mret = ipc_imem_sys_devlink_read(imem->ipc_devlink,
								 mbuf,
								 sizeof(mbuf),
								 &mn);
				dev_info(imem->dev,
					 "probe: post-close read ret %d len %u: %*phN\n",
					 mret, mn, (int)mn, mbuf);
			}
		}

ticket_out:
		kfree(treq);
		if (ret)
			goto out_release_fast_ebl;
	}

	if (probe_ebl) {
		const struct firmware *ebl;

		/* The CP may drop to a low-power state once the secure
		 * exchange is done; wake it before the EBL handshake.
		 */
		if (probe_ticket && imem->ipc_protocol && !iosm_probe_hbi)
			ipc_pm_trigger(&imem->ipc_protocol->pm,
				       IPC_PM_UNIT_IRQ, true);

		/* The probe already ran the INIT->RUNNING handshake once,
		 * from ipc_imem_config() before the PSI transfer, and the
		 * status register still reads RUNNING after the close.  A
		 * re-init is a bring-up test for the case where the secure
		 * close wedged the CP's IPC task without changing the
		 * status.  If the CP accepts INIT it may reset its message
		 * ring and pipes; the host protocol state is not reset, so
		 * the first run keeps the existing channel and a later
		 * variant adds probe_ebl_reopen.
		 */
		if (probe_ipc_init && imem->ipc_protocol && imem->ipc_devlink) {
			dev_info(imem->dev,
				 "probe: post-close IPC init pre-state %#x\n",
				 ipc_mmio_get_ipc_state(imem->mmio));
			ipc_imem_ipc_init_check(imem);
			dev_info(imem->dev,
				 "probe: post-close IPC init -> state %#x\n",
				 ipc_mmio_get_ipc_state(imem->mmio));
		}

		ipc_imem_probe_dump(imem, "pre-ebl");
		msleep(iosm_probe_hbi ? 50 :
		       (iosm_probe_rti_boot ? 1000 : 200));
		ret = request_firmware(&ebl, "intel/xmm7360/ebl.img", imem->dev);
		if (ret) {
			dev_err(imem->dev, "probe: no ebl.img: %d\n", ret);
			goto out_release_fast_ebl;
		}
		dev_info(imem->dev, "probe: loading EBL (%zu bytes), stage %#x\n",
			 ebl->size, ipc_mmio_get_exec_stage(imem->mmio));
		if (iosm_probe_ktl_read)
			ret = ipc_flash_boot_ebl_ktl_read(imem->ipc_devlink,
							  ebl);
		else if (iosm_probe_rti_pool)
			ret = iosm_rti_boot_ebl(imem, ebl);
		else if (iosm_probe_hbi)
			ret = iosm_hbi_boot_ebl(imem, ebl);
		else if (iosm_probe_rti_boot)
			ret = ipc_flash_boot_ebl_ktl(imem->ipc_devlink, ebl);
		else
			ret = ipc_flash_boot_ebl(imem->ipc_devlink, ebl,
						 probe_ticket);
		dev_info(imem->dev, "probe: EBL ret %d stage %#x\n", ret,
			 ipc_mmio_get_exec_stage(imem->mmio));
		if (!iosm_probe_hbi)
			ipc_imem_probe_dump(imem, "post-ebl");
		if (!ret && iosm_probe_ktl_read && !iosm_probe_ktl_stop_ack &&
		    !iosm_probe_hbi) {
			int sret = ipc_imem_probe_ebl_start(imem);

			dev_info(imem->dev, "probe: EBL Start observation ret %d\n",
				 sret);
		} else if (!ret && iosm_probe_rti_boot && !iosm_probe_hbi) {
			u8 sbuf[128];
			u32 sn = 0;
			int sret = ipc_imem_sys_devlink_read(imem->ipc_devlink,
							     sbuf,
							     sizeof(sbuf),
							     &sn);

			dev_info(imem->dev,
				 "probe: EBL start packet ret %d len %u: %*phN\n",
				 sret, sn, (int)min_t(u32, sn, 128), sbuf);
		}
		if (ret && probe_ticket && iosm_probe_ebl_swap &&
		    !iosm_probe_hbi) {
			struct ipc_mem_channel *ch =
				imem->ipc_devlink->devlink_sio.channel;
			struct ipc_pipe tmp;

			dev_info(imem->dev,
				 "probe: swapping boot pipes ul %d dl %d\n",
				 ch->ul_pipe.pipe_nr, ch->dl_pipe.pipe_nr);
			tmp = ch->ul_pipe;
			ch->ul_pipe = ch->dl_pipe;
			ch->dl_pipe = tmp;
			ch->ul_pipe.old_head = 0;
			ch->ul_pipe.old_tail = 0;
			ch->ul_pipe.nr_of_queued_entries = 0;
			ch->dl_pipe.old_head = 0;
			ch->dl_pipe.old_tail = 0;
			ch->dl_pipe.nr_of_queued_entries = 0;
			if (imem->ipc_protocol && imem->ipc_protocol->p_ap_shm)
				imem->ipc_protocol->p_ap_shm->
					head_array[ch->ul_pipe.pipe_nr] = 0;
			ipc_imem_probe_dump(imem, "post-swap");
			ret = ipc_flash_boot_ebl(imem->ipc_devlink, ebl, true);
			dev_info(imem->dev,
				 "probe: swapped EBL ret %d stage %#x\n",
				 ret, ipc_mmio_get_exec_stage(imem->mmio));
			ipc_imem_probe_dump(imem, "post-swap-ebl");
		}
		release_firmware(ebl);
	}

out_release_fast_ebl:
	release_firmware(fast_ebl);
}


static int ipc_imem_auto_flash_set(const char *val,
				   const struct kernel_param *kp)
{
	bool enable;
	int ret;

	ret = kstrtobool(val, &enable);
	if (ret)
		return ret;

	mutex_lock(&auto_flash_lock);
	auto_flash = enable;
	if (enable && auto_flash_imem && auto_flash_imem->ipc_devlink)
		schedule_delayed_work(&auto_flash_imem->auto_flash_work, 0);
	mutex_unlock(&auto_flash_lock);

	return 0;
}

static const struct kernel_param_ops auto_flash_ops = {
	.set = ipc_imem_auto_flash_set,
	.get = param_get_bool,
};
module_param_cb(auto_flash, &auto_flash_ops, &auto_flash, 0644);
MODULE_PARM_DESC(auto_flash, "Load baseband PSI and EBL (bring-up)");

static void ipc_imem_auto_flash_work(struct work_struct *work)
{
	struct iosm_imem *imem = container_of(work, struct iosm_imem,
					      auto_flash_work.work);
	const struct firmware *psi, *ebl;
	enum ipc_mem_exec_stage stage;
	int ret, i;

	dev_info(imem->dev, "auto-flash: starting, stage %#x\n",
		 ipc_mmio_get_exec_stage(imem->mmio));

	ret = request_firmware(&psi, "intel/xmm7360/psi.img", imem->dev);
	if (ret) {
		dev_err(imem->dev, "auto-flash: no PSI image: %d\n", ret);
		return;
	}
	/* Open the AP memory window so the ROM may read the image. */
	ipc_mmio_config(imem->mmio);
	dev_info(imem->dev, "auto-flash: got PSI, %zu bytes, sending\n", psi->size);
	ret = ipc_flash_boot_psi(imem->ipc_devlink, psi);
	dev_info(imem->dev, "auto-flash: PSI %s (%d), stage %#x\n",
		 ret ? "failed" : "sent", ret,
		 ipc_mmio_get_exec_stage(imem->mmio));
	release_firmware(psi);
	if (ret)
		return;

	for (i = 0; i < 250; i++) {
		stage = ipc_mmio_get_exec_stage(imem->mmio);
		if (stage == IPC_MEM_EXEC_STAGE_PSI ||
		    stage == IPC_MEM_EXEC_STAGE_EBL)
			break;
		msleep(20);
	}
	dev_info(imem->dev, "auto-flash: stage %#x after %d ms\n",
		 ipc_mmio_get_exec_stage(imem->mmio), i * 20);

	ret = request_firmware(&ebl, "intel/xmm7360/ebl.img", imem->dev);
	if (ret) {
		dev_err(imem->dev, "auto-flash: no EBL image: %d\n", ret);
		return;
	}
	if (ipc_mmio_get_exec_stage(imem->mmio) == IPC_MEM_EXEC_STAGE_PSI)
		ret = ipc_flash_boot_ebl(imem->ipc_devlink, ebl, false);
	else
		ret = -EINVAL;
	if (!ret) {
		u8 *rsp = kzalloc(IOSM_EBL_DW_PACK_SIZE, GFP_KERNEL);

		if (rsp) {
			ipc_flash_boot_set_capabilities(imem->ipc_devlink, rsp);
			ipc_flash_read_swid(imem->ipc_devlink, rsp);
			kfree(rsp);
		}
	}
	dev_info(imem->dev, "auto-flash: EBL %s, stage %#x\n",
		 ret ? "failed" : "sent", ipc_mmio_get_exec_stage(imem->mmio));
	release_firmware(ebl);
}

/* Pass the dev ptr to the shared memory driver and request the entry points */
struct iosm_imem *ipc_imem_init(struct iosm_pcie *pcie, unsigned int device_id,
				void __iomem *mmio, struct device *dev)
{
	struct iosm_imem *ipc_imem = kzalloc_obj(*pcie->imem);
	enum ipc_mem_exec_stage stage;

	if (!ipc_imem)
		return NULL;

	/* Save the device address. */
	ipc_imem->pcie = pcie;
	ipc_imem->dev = dev;

	ipc_imem->pci_device_id = device_id;

	ipc_imem->cp_version = 0;
	ipc_imem->device_sleep = IPC_HOST_SLEEP_ENTER_SLEEP;

	/* Reset the max number of configured channels */
	ipc_imem->nr_of_channels = 0;

	/* allocate IPC MMIO */
	ipc_imem->mmio = ipc_mmio_init(mmio, ipc_imem->dev);
	if (!ipc_imem->mmio) {
		dev_err(ipc_imem->dev, "failed to initialize mmio region");
		goto mmio_init_fail;
	}

	ipc_imem->ipc_task = kzalloc_obj(*ipc_imem->ipc_task);

	/* Create tasklet for event handling*/
	if (!ipc_imem->ipc_task)
		goto ipc_task_fail;

	if (ipc_task_init(ipc_imem->ipc_task))
		goto ipc_task_init_fail;

	ipc_imem->ipc_task->dev = ipc_imem->dev;

	INIT_WORK(&ipc_imem->run_state_worker, ipc_imem_run_state_worker);
	INIT_DELAYED_WORK(&ipc_imem->auto_flash_work, ipc_imem_auto_flash_work);
	INIT_DELAYED_WORK(&ipc_imem->probe_work, ipc_imem_probe_work);

	ipc_imem->ipc_protocol = ipc_protocol_init(ipc_imem);

	if (!ipc_imem->ipc_protocol)
		goto protocol_init_fail;

	/* The phase is set to power off. */
	ipc_imem->phase = IPC_P_OFF;

	hrtimer_setup(&ipc_imem->startup_timer, ipc_imem_startup_timer_cb, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);

	hrtimer_setup(&ipc_imem->tdupdate_timer, ipc_imem_td_update_timer_cb, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);

	hrtimer_setup(&ipc_imem->fast_update_timer, ipc_imem_fast_update_timer_cb, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);

	hrtimer_setup(&ipc_imem->td_alloc_timer, ipc_imem_td_alloc_timer_cb, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);

	hrtimer_setup(&ipc_imem->adb_timer, ipc_imem_adb_timer_cb, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);

	if (ipc_imem_config(ipc_imem)) {
		dev_err(ipc_imem->dev, "failed to initialize the imem");
		goto imem_config_fail;
	}

	stage = ipc_mmio_get_exec_stage(ipc_imem->mmio);
	if (stage == IPC_MEM_EXEC_STAGE_BOOT) {
		/* Alloc and Register devlink */
		ipc_imem->ipc_devlink = ipc_devlink_init(ipc_imem);
		if (!ipc_imem->ipc_devlink) {
			dev_err(ipc_imem->dev, "Devlink register failed");
			goto imem_config_fail;
		}

		if (ipc_flash_link_establish(ipc_imem))
			goto devlink_channel_fail;

		set_bit(IOSM_DEVLINK_INIT, &ipc_imem->flag);
		if (auto_flash)
			schedule_delayed_work(&ipc_imem->auto_flash_work, 0);
		if (probe_personalization || probe_ebl ||
		    iosm_probe_hbi_early)
			schedule_delayed_work(&ipc_imem->probe_work, 0);
	}
	mutex_lock(&auto_flash_lock);
	auto_flash_imem = ipc_imem;
	mutex_unlock(&auto_flash_lock);
	return ipc_imem;
devlink_channel_fail:
	ipc_devlink_deinit(ipc_imem->ipc_devlink);
imem_config_fail:
	hrtimer_cancel(&ipc_imem->td_alloc_timer);
	hrtimer_cancel(&ipc_imem->fast_update_timer);
	hrtimer_cancel(&ipc_imem->tdupdate_timer);
	hrtimer_cancel(&ipc_imem->startup_timer);
protocol_init_fail:
	cancel_work_sync(&ipc_imem->run_state_worker);
	ipc_task_deinit(ipc_imem->ipc_task);
	if (ipc_imem->ipc_protocol)
		ipc_protocol_deinit(ipc_imem->ipc_protocol);
ipc_task_init_fail:
	kfree(ipc_imem->ipc_task);
ipc_task_fail:
	kfree(ipc_imem->mmio);
mmio_init_fail:
	kfree(ipc_imem);
	return NULL;
}

void ipc_imem_irq_process(struct iosm_imem *ipc_imem, int irq)
{
	/* Debounce IPC_EV_IRQ. */
	if (ipc_imem && !ipc_imem->ev_irq_pending[irq]) {
		ipc_imem->ev_irq_pending[irq] = true;
		ipc_task_queue_send_task(ipc_imem, ipc_imem_tq_irq_cb, irq,
					 NULL, 0, false);
	}
}

void ipc_imem_td_update_timer_suspend(struct iosm_imem *ipc_imem, bool suspend)
{
	ipc_imem->td_update_timer_suspended = suspend;
}

/* Verify the CP execution state, copy the chip info,
 * change the execution phase to ROM
 */
static int ipc_imem_devlink_trigger_chip_info_cb(struct iosm_imem *ipc_imem,
						 int arg, void *msg,
						 size_t msgsize)
{
	enum ipc_mem_exec_stage stage;
	struct sk_buff *skb;
	int rc = -EINVAL;
	size_t size;

	/* Test the CP execution state. */
	stage = ipc_mmio_get_exec_stage(ipc_imem->mmio);
	if (stage != IPC_MEM_EXEC_STAGE_BOOT) {
		dev_err(ipc_imem->dev,
			"Execution_stage: expected BOOT, received = %X", stage);
		goto trigger_chip_info_fail;
	}
	/* Allocate a new sk buf for the chip info. */
	size = ipc_imem->mmio->chip_info_size;
	if (size > IOSM_CHIP_INFO_SIZE_MAX)
		goto trigger_chip_info_fail;

	skb = ipc_pcie_alloc_local_skb(ipc_imem->pcie, GFP_ATOMIC, size);
	if (!skb) {
		dev_err(ipc_imem->dev, "exhausted skbuf kernel DL memory");
		rc = -ENOMEM;
		goto trigger_chip_info_fail;
	}
	/* Copy the chip info characters into the ipc_skb. */
	ipc_mmio_copy_chip_info(ipc_imem->mmio, skb_put(skb, size), size);
	/* First change to the ROM boot phase. */
	dev_dbg(ipc_imem->dev, "execution_stage[%X] eq. BOOT", stage);
	ipc_imem->phase = ipc_imem_phase_update(ipc_imem);
	ipc_imem_sys_devlink_notify_rx(ipc_imem->ipc_devlink, skb);
	rc = 0;
trigger_chip_info_fail:
	return rc;
}

int ipc_imem_devlink_trigger_chip_info(struct iosm_imem *ipc_imem)
{
	return ipc_task_queue_send_task(ipc_imem,
					ipc_imem_devlink_trigger_chip_info_cb,
					0, NULL, 0, true);
}
