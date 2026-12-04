// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple S5L H2FMI + Hynix PPN NAND.
 *
 * The iPad mini 1 has two PPN packages, one on CE0 of each of the SoC's two
 * flash buses.  "PPN" means the package has its own controller: it does the
 * ECC and part of the bad-block work itself, so this is a *managed* NAND and
 * deliberately NOT a driver on top of drivers/mtd/nand/raw -- that framework
 * assumes the host computes ECC and would have to be fought the whole way.
 * What it is instead is a plain mtd_info per die with its own _read.
 *
 * Every register use and every command sequence here comes from iBEC's own
 * disassembly (H2fmi.c, H2fmi_ppn.c, fmiss_ppn.c) by way of the userspace tool
 * this is a port of, tools/nand/ppn.c, which read the whole NAND bit-for-bit
 * repeatably.  docs/research/p105-nand.md is the notebook.  When iBoot did not
 * leave the interface in DDR, the SDR bring-up and transfer shapes follow
 * Project Cascadia's PIO driver (apple_ppn.c) and its specification.
 *
 * Geometry is read from each PPN package before registering any MTDs.
 * The supported packages have one CE per bus and either two or eight CAUs.
 * A page has 16448 bytes: four chunks of 1024 data bytes, 16 metadata
 * bytes and 3072 more data bytes.  The metadata is the FTL's, and becomes MTD's OOB; strip it and a
 * page is 16 KiB of data with 64 bytes of OOB. One MTD is exported per
 * CAU. Raw MTD offsets are independent of the iOS logical block addresses.
 *
 * Pages are read and programmed whole, data and metadata together.  The
 * raw MTD devices provide no erase. A page is only programmed when it
 * reads back erased, and every program is read back and compared.  After a
 * failed transaction the packages are reset before the next one.
 * Logical-address translation and allocation belong to the FTL above.
 */

#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/fault-inject.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/mm.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/panic.h>
#include <linux/workqueue.h>
#include <linux/vmalloc.h>
#include <linux/mtd/apple-ppn-access.h>
#include <linux/mtd/apple-ppn.h>
#include <linux/ktime.h>
#include <linux/mtd/mtd.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/sched/mm.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include "mtd-apple-h2fmi.h"

/*
 * Per-SoC policy.  read_only: no program, erase or mutation-status command
 * is ever sent, no MTD is writable and SFTL gets no program or erase
 * callback.  no_sdr_reset: the packages are never reset to SDR (NAND
 * reset 0xff, set feature 0xef), neither at probe nor to recover from a
 * failed transaction. The driver only
 * runs on the DDR interface iBoot leaves.
 */
struct h2fmi_soc {
	bool read_only;
	bool no_sdr_reset;
	bool clean_by_status;	/* status 49 alone means erased (read-only only) */
};

/* A5 (P105): the measured platform, writes and SDR recovery as before. */
static const struct h2fmi_soc h2fmi_s5l8940x = { };

/* A6 uses a fenced SFTL writer and always exports read-only raw MTDs. */
static const struct h2fmi_soc h2fmi_s5l8950x = {
	.read_only = !IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_WRITE),
	.no_sdr_reset = true,
	.clean_by_status = true,
};

/*
 * Page data by CDMA instead of the PIO FIFO.  Bit 0: page reads, the
 * sequence of iBEC's raw page receive (h2fmi_read_raw_page).  Bit 1: page
 * programs, the same engine and FIFO in the other direction (iBEC only
 * transmits through the FMI sequencer, so this pairing is inferred).
 * Without the CDMA window and "apple,dma-channels" in the node, PIO.
 * On by default since the iPhone 5 installs of 2026-11-30 ran reads and
 * programs by CDMA (dma=3); 0 brings back PIO.
 */
#define H2FMI_DMA_READ		BIT(0)
#define H2FMI_DMA_PROGRAM	BIT(1)
static unsigned int dma = H2FMI_DMA_READ | H2FMI_DMA_PROGRAM;
module_param(dma, uint, 0644);
MODULE_PARM_DESC(dma, "Move page data by CDMA: bit 0 reads, bit 1 programs (0: PIO)");

static bool multi_read = true;
module_param(multi_read, bool, 0644);
MODULE_PARM_DESC(multi_read, "Use the N42 DDR PPN sequencer for batched reads");
static ulong xfer_multi_reads, xfer_multi_read_pages, xfer_multi_read_us;
module_param(xfer_multi_reads, ulong, 0444);
module_param(xfer_multi_read_pages, ulong, 0444);
module_param(xfer_multi_read_us, ulong, 0444);

/* Data-phase time and pages, [0] PIO and [1] CDMA, for measuring a flight. */
static ulong xfer_read_us[2], xfer_read_pages[2], xfer_prog_us[2], xfer_prog_pages[2];
module_param_array(xfer_read_us, ulong, NULL, 0644);
module_param_array(xfer_read_pages, ulong, NULL, 0644);
module_param_array(xfer_prog_us, ulong, NULL, 0644);
module_param_array(xfer_prog_pages, ulong, NULL, 0644);

/*
 * Status waits, [0] program/erase (79 and its 77/7D) and [1] reads: count,
 * time and, for interrupt waits, misses (the interrupt did not come in time
 * and the poll took over).  Erases are counted apart from programs.
 */
static ulong xfer_wait_us[2], xfer_waits[2], xfer_irq_waits[2], xfer_irq_misses;
static ulong xfer_bus_resets;
static ulong xfer_erases, xfer_erase_us, xfer_stripes, xfer_stripe_pages, xfer_stripe_us;
module_param_array(xfer_wait_us, ulong, NULL, 0644);
module_param_array(xfer_waits, ulong, NULL, 0644);
module_param_array(xfer_irq_waits, ulong, NULL, 0644);
module_param(xfer_irq_misses, ulong, 0644);
module_param(xfer_bus_resets, ulong, 0444);
MODULE_PARM_DESC(xfer_bus_resets, "Controller gate pulses during DDR recovery");
module_param(xfer_erases, ulong, 0644);
module_param(xfer_erase_us, ulong, 0644);
module_param(xfer_stripes, ulong, 0644);
module_param(xfer_stripe_pages, ulong, 0644);
module_param(xfer_stripe_us, ulong, 0644);
/* The buses can run at once (program_pages): counters are updated under this. */
static DEFINE_SPINLOCK(h2fmi_stats_lock);

static unsigned int xfer_multi_max_pages[2];
module_param_array(xfer_multi_max_pages, uint, NULL, 0444);
MODULE_PARM_DESC(xfer_multi_max_pages, "Largest single-bus command in rows: program,read");

/* There are exactly two buses: each accrues the same intersection. Keep
 * a single 64-bit total and take a coherent snapshot on 32-bit ARM.
 */
static u64 h2fmi_overlap_us;

static int h2fmi_get_overlap(char *buffer, const struct kernel_param *kp)
{
	u64 us;

	spin_lock(&h2fmi_stats_lock);
	us = h2fmi_overlap_us;
	spin_unlock(&h2fmi_stats_lock);
	return sysfs_emit(buffer, "%llu,%llu\n", us, us);
}

static const struct kernel_param_ops h2fmi_overlap_ops = {
	.get = h2fmi_get_overlap,
};
module_param_cb(xfer_multi_overlap_us, &h2fmi_overlap_ops, NULL, 0444);
MODULE_PARM_DESC(xfer_multi_overlap_us, "Us with both multi commands outstanding: bus0,bus1");

struct h2fmi_command_time {
	ktime_t submit, complete;
};

/* Wall time common to the two observed submit-to-completion intervals.
 * Excludes software staging before submission, cleanup and recovery.
 */
static void h2fmi_count_overlap(const struct h2fmi_command_time *a,
				const struct h2fmi_command_time *b)
{
	s64 us = ktime_us_delta(min(a->complete, b->complete), max(a->submit, b->submit));

	if (us > 0) {
		spin_lock(&h2fmi_stats_lock);
		h2fmi_overlap_us += us;
		spin_unlock(&h2fmi_stats_lock);
	}
}

static void h2fmi_count(ulong *us, ulong *n, ktime_t start)
{
	ulong delta = ktime_us_delta(ktime_get(), start);

	spin_lock(&h2fmi_stats_lock);
	*us += delta;
	(*n)++;
	spin_unlock(&h2fmi_stats_lock);
}

/* A5 verifies every program and erase. N42 can use package status alone. */
static bool verify;
module_param(verify, bool, 0644);
MODULE_PARM_DESC(verify, "Verify N42 programs and erases by reading the NAND back");

/*
 * Status waits on the FMC interrupt, as iBEC does (h2fmi_wait_status,
 * 0xbff05b04, waits on an event the ISR at 0xbff060fc signals).  Bit 0:
 * program and erase status, bit 1: read status.  0: poll, the flown path.
 * The interrupt is requested at probe only when this is non-zero at boot;
 * the bits can be changed at runtime after that. A miss falls back to
 * polling for the current comparison.
 */
#define H2FMI_IRQ_MUTATE	BIT(0)
#define H2FMI_IRQ_READ		BIT(1)
static unsigned int irq_wait;
module_param(irq_wait, uint, 0644);
MODULE_PARM_DESC(irq_wait,
		 "Wait for NAND status on the FMC interrupt: bit 0 program/erase, bit 1 reads (0: poll). Must be set at boot to request the interrupt");
static unsigned int irq_wait_ms = 50;
module_param(irq_wait_ms, uint, 0644);
MODULE_PARM_DESC(irq_wait_ms,
		 "Milliseconds to wait for an interrupt before polling the current comparison");

/* program_pages: run bus 0 and bus 1 at once (1) or one after the other (0). */
static bool parallel_buses = true;
module_param(parallel_buses, bool, 0644);
MODULE_PARM_DESC(parallel_buses,
		 "program_pages programs bus 0 and bus 1 at the same time (only used when SFTL's program_batch > 1)");

static bool multi_program = true;
module_param(multi_program, bool, 0644);
MODULE_PARM_DESC(multi_program, "Queue multiple N42 pages per bus (0: individual programs)");
static ulong xfer_multi_programs, xfer_multi_pages, xfer_multi_us;
module_param(xfer_multi_programs, ulong, 0444);
module_param(xfer_multi_pages, ulong, 0444);
module_param(xfer_multi_us, ulong, 0444);

#define H2FMI_QUEUE_MAX		32
#define CDMA_CHAIN_ROWS		31
#define SEQ_DEPTH		32
#define SEQ_CMD			0x00
#define SEQ_CMD_LEVEL		0x04
#define SEQ_EVENT_DATA		0x10
#define SEQ_ARG			0x14
#define SEQ_ARG_LEVEL		0x18
#define SEQ_EVENT		0x20
#define SEQ_CLOCK		0x2c
#define SEQ_RESULT		0x30
#define SEQ_RESULT_LEVEL	0x34
#define SEQ_RAM			0x1000
#define SEQ_CMD_RAM		0x2000
#define SEQ_ARG_RAM		0x3000
#define SEQ_SELECT		0x09000000
#define SEQ_DATA		0x0b000000
#define SEQ_DELAY		0x0e000000
#define SEQ_ROW_STATUS		0x11000a04
#define SEQ_WAIT_US		2000000

#define H2FMI_BUSES		2
#define H2FMI_PAGE_MASK		(H2FMI_PAGE_DATA - 1)

/* The ADT's ce-bitmap is 0x101: CE0 on each bus, and nothing else.  Addressing
 * a CE with no chip behind it wedges the FMC in DDR -- it waits for a DQS that
 * never comes -- so this is never computed, only ever CE0. */
#define H2FMI_CE			0

/* FMI: the DMA/PIO side.  FMC: the NAND bus.  Offsets as iBEC uses them. */
#define FMI_CONFIG		0x00
#define FMI_CONTROL		0x04
#define FMI_STATUS		0x0c
#define FMI_INTEN		0x10
#define FMI_DATA		0x14	/* PIO FIFO; a read pops it */
#define FMI_DMA_STATUS		0x1c
#define FMI_PIO_CONFIG		0x34

#define FMC_ON			0x00
#define FMC_IF_CTRL		0x08
#define FMC_CE_CTRL		0x0c
#define FMC_RW_CTRL		0x10
#define FMC_CMD			0x14
#define FMC_ADDR0		0x18
#define FMC_ADDRNUM		0x20
#define FMC_DATANUM		0x24
#define FMC_INTMASK		0x40
#define FMC_STATUS		0x44
#define FMC_NAND_STATUS		0x48
#define FMC_STATUS_MASK		0x4c
#define FMC_DDR_TIMING0		0x70	/* three consecutive timing words */
#define FMC_ADDR1		0x1c

#define ECC_INIT		0x14	/* FMI + 0x80014 */
#define FMI_ALL_EVENTS		0x10f
#define FMI_POLL_DONE		BIT(8)
#define FMC_ON_SDR		1
#define FMC_ON_DDR		5

/* Direct FMC commands. The N42 sequencer and its fixed DDR list-clear
 * transaction below also issue the package operations used by iBEC. */
static const u8 h2fmi_ops[][2] = {
	{ 0x70, 0x00 },		/* read status */
	{ 0x92, 0x97 },		/* PPN device parameters */
	{ 0x77, 0x7d },		/* PPN operation status */
	{ 0x77, 0x00 },		/* PPN end of operation */
	{ 0x7a, 0x00 },		/* PPN data out */
	{ 0x0a, 0x37 },		/* PPN page read */
	{ 0x8a, 0x00 },		/* PPN program, address phase */
	{ 0x17, 0x00 },		/* PPN program confirm */
	{ 0x79, 0x00 },		/* PPN mutation status */
	{ 0x6a, 0xd7 },		/* PPN erase, one normal row */
	{ 0xff, 0x00 },		/* NAND reset (SDR bring-up) */
	{ 0x90, 0x00 },		/* read ID (SDR bring-up) */
	{ 0xee, 0xe7 },		/* PPN get feature */
	{ 0xef, 0x00 },		/* PPN set feature, address phase */
	{ 0xe7, 0x00 },		/* PPN set feature confirm */
};

struct h2fmi_ddr_state {
	u32 on, if_ctrl, timing[3];
	bool status_timeout;
};

/* DMA storage belongs to the bus, including during cancellation. */
struct h2fmi_queue_dma {
	__le32 rows[H2FMI_QUEUE_MAX];
	u8 meta[H2FMI_QUEUE_MAX][APPLE_PPN_OOB_SIZE];
};

struct h2fmi_multi {
	__le32 *desc[2];	/* data, metadata */
	dma_addr_t desc_addr[2], meta_addr;
	u8 *meta;
	dma_addr_t data_addr[4 * APPLE_PPN_READ_MAX_PER_BUS];
	u16 data_len[4 * APPLE_PPN_READ_MAX_PER_BUS];
	u32 row[APPLE_PPN_READ_MAX_PER_BUS];
};

struct h2fmi_dma_irq {
	int irq;
	atomic_t armed;
	struct completion done;
};

struct h2fmi_bus {
	struct h2fmi_dma_irq dma_irq[2];
	struct h2fmi_multi *multi;
	void __iomem *gate;	/* S5L8950X FMI PMGR gate */
	void __iomem *fmi;
	void __iomem *fmc;
	void __iomem *ecc;
	struct mutex lock;	/* one command sequence on this bus at a time */
	u8 *page;		/* one raw page; only touched under lock */
	__le32 *cmds;		/* CDMA command list; NULL: PIO only */
	dma_addr_t cmds_bus;
	u32 fifo;		/* bus address of FMI_DATA */
	u32 dma_ch, dma_req;
	void __iomem *seq;
	unsigned int queue_depth;
	u32 seq_clock, delay100, delay60;
	bool seq_loaded;
	struct h2fmi_queue_dma *queue;
	dma_addr_t queue_bus, tx_desc_bus;
	__le32 *tx_desc;
	struct {
		dma_addr_t addr;
		u32 len;
	} tx_segments[H2FMI_QUEUE_MAX * (DIV_ROUND_UP(H2FMI_PAGE_DATA, PAGE_SIZE) + 1)];
	struct h2fmi_geometry geometry;
	u32 if_ctrl;		/* SDR timing restored by every software reset */
	bool sdr;		/* this driver reset the package to SDR */
	bool failed;		/* block further I/O in this driver instance */
	int irq;		/* FMC interrupt; 0: none requested */
	atomic_t irq_armed;	/* winner masks the Linux IRQ line */
	u32 irq_status;		/* FMI_STATUS as the ISR found it */
	struct completion irq_done;
};

/* Resets after failed transactions in one driver instance. */
#define H2FMI_MAX_RESETS	8

/*
 * Test-only failure injection (CONFIG_MTD_APPLE_H2FMI_FAULT_INJECT), as
 * Cascadia's driver offers it for exercising the translation layer's
 * failure paths on a tablet: debugfs apple-h2fmi/fail_program makes a page
 * program fail without programming, fail_program_landed reports failure
 * after the page was programmed and read back, and fail_erase fails a
 * block erase before it starts. Each takes the usual fault-injection
 * attributes (probability, interval, times, ...).
 */
#ifdef CONFIG_MTD_APPLE_H2FMI_FAULT_INJECT
static DECLARE_FAULT_ATTR(h2fmi_fail_program);
static DECLARE_FAULT_ATTR(h2fmi_fail_program_landed);
static DECLARE_FAULT_ATTR(h2fmi_fail_erase);

static void h2fmi_remove_debugfs(void *dir)
{
	debugfs_remove_recursive(dir);
}

static int h2fmi_fault_init(struct device *dev)
{
	struct dentry *dir = debugfs_create_dir("apple-h2fmi", NULL);

	fault_create_debugfs_attr("fail_program", dir, &h2fmi_fail_program);
	fault_create_debugfs_attr("fail_program_landed", dir, &h2fmi_fail_program_landed);
	fault_create_debugfs_attr("fail_erase", dir, &h2fmi_fail_erase);
	dev_warn(dev, "test-only failure injection is built in\n");
	return devm_add_action_or_reset(dev, h2fmi_remove_debugfs, dir);
}

#define h2fmi_inject(attr)	should_fail(&(attr), 1)
#else
static int h2fmi_fault_init(struct device *dev)
{
	return 0;
}

#define h2fmi_inject(attr)	false
#endif

struct h2fmi_die {
	struct h2fmi *fmi;
	u8 bus;
	u8 cau;
};

struct h2fmi {
	struct device *dev;
	struct workqueue_struct *wq;	/* independent bus requests */
	struct h2fmi_bus bus[H2FMI_BUSES];
	void __iomem *cdma;
	struct mtd_info *mtd;
	struct h2fmi_die *die;
	unsigned int ndies;
	struct platform_device *sftl;
	struct apple_ppn_ops ppn_ops;
	struct apple_ppn_access access;
	struct clk_bulk_data *clks;
	int nclks;
	bool reset_needed;	/* a transaction failed; reset before the next */
	unsigned int resets;
	bool read_only;		/* no program/erase command ever reaches a package */
	bool n42;		/* raw MTD is read-only on the iPhone 5 */
	bool sdr_allowed;	/* the packages may be reset to SDR */
	bool clean_by_status;	/* a 49 page is erased within bounded disturb */
	unsigned int clean_logged;
};

/*
 * h2fmi_wait_done: poll until (reg & mask) == want, then write want back --
 * these bits are write-one-to-clear.  iBEC gives up after 100 ms and so do we.
 */
static int h2fmi_wait(struct h2fmi *fmi, void __iomem *base, u32 off,
		      u32 mask, u32 want)
{
	u32 v;
	int ret;

	ret = readl_poll_timeout(base + off, v, (v & mask) == want, 0, 100000);
	if (ret) {
		dev_err(fmi->dev, "timeout: reg +0x%x = 0x%08x, wanted 0x%x/0x%x\n",
			off, v, mask, want);
		return ret;
	}
	writel(want, base + off);
	return 0;
}

/*
 * FMC_CMD holds the first command byte, and the second one in bits 15:8.
 * Direct command helpers use the opcode list above.
 */
static int h2fmi_cmd_write(struct h2fmi *fmi, struct h2fmi_bus *b, u8 op, u8 op2)
{
	int i;

	/*
	 * Read-only: program (8A, 17), its status (79) and erase (6A D7)
	 * never leave the controller.  Without SDR permission neither does
	 * the reset (FF) or set feature (EF, E7) the SDR bring-up needs.
	 */
	if (fmi->read_only && (op == 0x8a || op == 0x17 || op == 0x79 || op == 0x6a)) {
		dev_err(fmi->dev, "read-only: refusing NAND opcodes %02x %02x\n", op, op2);
		return -EROFS;
	}
	if (!fmi->sdr_allowed && (op == 0xff || op == 0xef || op == 0xe7)) {
		dev_err(fmi->dev, "no SDR reset on this platform: refusing NAND opcodes %02x %02x\n",
			op, op2);
		return -EPERM;
	}
	for (i = 0; i < ARRAY_SIZE(h2fmi_ops); i++)
		if (h2fmi_ops[i][0] == op && h2fmi_ops[i][1] == op2) {
			writel(op | op2 << 8, b->fmc + FMC_CMD);
			return 0;
		}

	dev_err(fmi->dev, "refusing NAND opcodes %02x %02x\n", op, op2);
	return -EPERM;
}

static void h2fmi_clear_irqs(struct h2fmi_bus *b)
{
	writel(0, b->fmc + FMC_INTMASK);
	writel(0, b->fmi + FMI_INTEN);
	writel(0x31ffff, b->fmc + FMC_STATUS);
	writel(0xf, b->fmi + FMI_STATUS);
}

/* single command, FMC_RW_CTRL bit 0 */
static int h2fmi_cmd1(struct h2fmi *fmi, struct h2fmi_bus *b, u8 op)
{
	int ret = h2fmi_cmd_write(fmi, b, op, 0);

	if (ret)
		return ret;
	writel(1, b->fmc + FMC_RW_CTRL);
	return h2fmi_wait(fmi, b->fmc, FMC_STATUS, 1, 1);
}

/* command, address bytes, second command: RW_CTRL 0xb */
static int h2fmi_cmd_addr_cmd(struct h2fmi *fmi, struct h2fmi_bus *b,
			      u8 op, u8 op2, u32 addr, int naddr)
{
	int ret;

	if (naddr < 1 || naddr > sizeof(addr))
		return -EINVAL;
	ret = h2fmi_cmd_write(fmi, b, op, op2);
	if (ret)
		return ret;
	writel(addr, b->fmc + FMC_ADDR0);
	writel((naddr + 7) & 7, b->fmc + FMC_ADDRNUM);
	writel(0xb, b->fmc + FMC_RW_CTRL);
	return h2fmi_wait(fmi, b->fmc, FMC_STATUS, 0xb, 0xb);
}

/* One disable per enable, whether the first IRQ or the waiter gets here first. */
static bool h2fmi_mask_irq(int irq, atomic_t *armed)
{
	unsigned long flags;
	bool masked;

	/* A level IRQ must not preempt its new mask owner before the disable. */
	local_irq_save(flags);
	masked = atomic_xchg(armed, 0);
	if (masked)
		disable_irq_nosync(irq);
	local_irq_restore(flags);
	return masked;
}

static irqreturn_t h2fmi_dma_irq(int irq, void *data)
{
	struct h2fmi_dma_irq *line = data;

	if (h2fmi_mask_irq(irq, &line->armed))
		complete(&line->done);
	return IRQ_HANDLED;
}

/* Level-triggered halt/error is left pending in CSR. The normal channel
 * owner still acknowledges it, checks the residual and advances the chain.
 */
static void h2fmi_wait_dma_irq(struct h2fmi *fmi, struct h2fmi_bus *b, unsigned int stream,
			       unsigned int mask)
{
	struct h2fmi_dma_irq *line = &b->dma_irq[stream];
	void __iomem *ch = fmi->cdma + CDMA_CH(b->dma_ch + stream);
	unsigned long signaled;

	if (!line->irq || !(READ_ONCE(irq_wait) & mask) || (readl(ch + CDMA_CSR) & CDMA_CSR_CLEAR))
		return;
	reinit_completion(&line->done);
	atomic_set(&line->armed, 1);
	enable_irq(line->irq);
	signaled = wait_for_completion_timeout(&line->done,
			msecs_to_jiffies(clamp(READ_ONCE(irq_wait_ms), 1U, 2000U)));
	h2fmi_mask_irq(line->irq, &line->armed);
	synchronize_irq(line->irq);
	if (!signaled || !(readl(ch + CDMA_CSR) & CDMA_CSR_CLEAR)) {
		spin_lock(&h2fmi_stats_lock);
		xfer_irq_misses++;
		spin_unlock(&h2fmi_stats_lock);
	}
}

static irqreturn_t h2fmi_irq(int irq, void *data)
{
	struct h2fmi_bus *b = data;

	if (h2fmi_mask_irq(b->irq, &b->irq_armed)) {
		/* iBEC saves bit 8 before W1C. The polling fallback also needs
		 * FMC bit 5, so only the waiter performs the Apple mask/W1C.
		 */
		WRITE_ONCE(b->irq_status, readl(b->fmi + FMI_STATUS));
		complete(&b->irq_done);
	}
	return IRQ_HANDLED;
}

enum { H2FMI_WAIT_MUTATE, H2FMI_WAIT_READ };

/*
 * h2fmi_ppn_get_operation_status + h2fmi_get_nand_status: 77 7D, then let the
 * FMC poll the status byte until it is ready.  By default this polls
 * FMC_STATUS bit 5, as the userspace tool does.  With irq_wait it sleeps
 * on the interrupt as iBEC does; the line is enabled only for that wait, so
 * a polled wait never meets the handler.  If the interrupt does not come
 * with bit 8 before the deadline, poll the same comparison with the line masked.
 * Recovery passes no transaction state and always polls the fresh comparator.
 */
static int h2fmi_poll_status(struct h2fmi *fmi, struct h2fmi_bus *b, u8 *st,
			     unsigned int kind, struct h2fmi_ddr_state *state)
{
	bool by_irq = state && b->irq &&
		      (READ_ONCE(irq_wait) & (kind == H2FMI_WAIT_READ ? H2FMI_IRQ_READ :
								 H2FMI_IRQ_MUTATE));
	ktime_t start = ktime_get();
	int ret;
	u32 v;

	h2fmi_clear_irqs(b);
	if (by_irq) {
		reinit_completion(&b->irq_done);
		WRITE_ONCE(b->irq_status, 0);
	}
	writel(FMI_POLL_DONE, b->fmi + FMI_INTEN);
	writel(readl(b->fmc + FMC_IF_CTRL) & ~0x100000u, b->fmc + FMC_IF_CTRL);
	writel(0x4040, b->fmc + FMC_STATUS_MASK);
	writel(0, b->fmc + FMC_DATANUM);
	writel(0x20, b->fmc + FMC_INTMASK);
	writel(0x50, b->fmc + FMC_RW_CTRL);

	if (by_irq) {
		atomic_set(&b->irq_armed, 1);
		enable_irq(b->irq);
		wait_for_completion_timeout(&b->irq_done,
					    msecs_to_jiffies(max(READ_ONCE(irq_wait_ms), 1U)));
		h2fmi_mask_irq(b->irq, &b->irq_armed);
		synchronize_irq(b->irq);
		if (READ_ONCE(b->irq_status) & FMI_POLL_DONE) {
			spin_lock(&h2fmi_stats_lock);
			xfer_irq_waits[kind]++;
			spin_unlock(&h2fmi_stats_lock);
			goto ready;
		}
		/* Even an unrelated wake leaves the live FMC latch intact. */
		spin_lock(&h2fmi_stats_lock);
		xfer_irq_misses++;
		spin_unlock(&h2fmi_stats_lock);
	}

	ret = readl_poll_timeout(b->fmc + FMC_STATUS, v, v & 0x20, 0, 2000000);
	if (ret) {
		if (state) {
			state->status_timeout = true;
			dev_err(fmi->dev, "status timeout: FMC+0x44 0x%08x FMI+0xc 0x%08x byte 0x%02x\n",
				v, readl(b->fmi + FMI_STATUS),
				(u8)readl(b->fmc + FMC_NAND_STATUS));
		}
		writel(0, b->fmc + FMC_RW_CTRL);
		if (b->gate)
			writel(0, b->fmc + FMC_CE_CTRL);
		h2fmi_clear_irqs(b);
		return ret;
	}

ready:
	*st = readl(b->fmc + FMC_NAND_STATUS);
	writel(0, b->fmc + FMC_RW_CTRL);
	h2fmi_clear_irqs(b);
	if (state)
		h2fmi_count(&xfer_wait_us[kind], &xfer_waits[kind], start);
	return 0;
}

static int h2fmi_status(struct h2fmi *fmi, struct h2fmi_bus *b, u8 *st,
			unsigned int kind, struct h2fmi_ddr_state *state)
{
	int ret = h2fmi_cmd_write(fmi, b, 0x77, 0x7d);

	if (ret)
		return ret;
	writel(3, b->fmc + FMC_RW_CTRL);
	ret = h2fmi_wait(fmi, b->fmc, FMC_STATUS, 3, 3);
	if (ret)
		return ret;
	return h2fmi_poll_status(fmi, b, st, kind, state);
}

static int h2fmi_pio_read(struct h2fmi *fmi, struct h2fmi_bus *b,
			  u32 *dst, u32 bytes)
{
	u32 v;
	int ret;
	u32 i;

	ret = readl_poll_timeout(b->fmi + FMI_DMA_STATUS, v, v & 0x18, 0, 100000);
	if (ret) {
		dev_err(fmi->dev, "PIO timeout: FMI+0x1c = 0x%08x\n", v);
		return ret;
	}
	for (i = 0; i < bytes / 4; i++)
		dst[i] = readl(b->fmi + FMI_DATA);
	return 0;
}

static void h2fmi_cdma_clock(struct h2fmi *fmi, unsigned int channel, bool on)
{
	writel(BIT(channel % 32),
	       fmi->cdma + (on ? CDMA_CLK_ON : CDMA_CLK_OFF) + 4 * (channel / 32));
}

/* dma_cancel: stop a channel that is still running, and gate it. */
static int h2fmi_cdma_cancel(struct h2fmi *fmi, unsigned int channel)
{
	void __iomem *ch = fmi->cdma + CDMA_CH(channel);
	u32 v;
	int ret = 0;

	h2fmi_cdma_clock(fmi, channel, true);
	if ((readl(ch + CDMA_CSR) & CDMA_CSR_STATE) == CDMA_CSR_RUNNING) {
		writel(CDMA_CSR_ABORT, ch + CDMA_CSR);
		ret = readl_poll_timeout(ch + CDMA_CSR, v,
				       (v & CDMA_CSR_STATE) != CDMA_CSR_RUNNING, 0, 10000);
		if (ret)
			dev_err(fmi->dev, "CDMA channel %u did not stop: CSR %08x\n",
				channel, v);
	}
	h2fmi_cdma_clock(fmi, channel, false);
	return ret;
}

static void h2fmi_cdma_start(struct h2fmi *fmi, unsigned int channel, u32 dcr,
			     u32 fifo, u32 len, dma_addr_t commands)
{
	void __iomem *ch = fmi->cdma + CDMA_CH(channel);

	h2fmi_cdma_clock(fmi, channel, true);
	writel(CDMA_CSR_ABORT, ch + CDMA_CSR);
	writel(dcr, ch + CDMA_DCR);
	writel(fifo, ch + CDMA_DAR);
	writel(len, ch + CDMA_DBR);
	dma_wmb();
	writel(commands, ch + CDMA_CAR);
	writel(CDMA_CSR_START, ch + CDMA_CSR);
}

/*
 * One run of page data between the FMI FIFO and memory, in iBEC's order
 * (0xbff063ac): start the channel (dma_execute_cmd, dma_continue_async),
 * start the FMI, wait for its last sector, then for the channel, which
 * iBEC polls for 2 s with the interrupt masked.  Caller holds b->lock and
 * has mapped the memory.
 */
static int h2fmi_dma_run(struct h2fmi *fmi, struct h2fmi_bus *b, u32 addr,
			 u32 len, bool tx, u32 config, u32 burst)
{
	void __iomem *ch = fmi->cdma + CDMA_CH(b->dma_ch);
	u32 dcr, size, csr = 0;
	int ret;

	ret = h2fmi_cdma_dcr(b->dma_req, 4, burst, tx, &dcr);
	if (!ret)
		ret = h2fmi_data_size(len, &size);
	if (!ret)
		ret = h2fmi_cdma_commands(b->cmds, b->cmds_bus, addr, len, tx);
	if (ret)
		return ret;

	h2fmi_cdma_start(fmi, b->dma_ch, dcr, b->fifo, len, b->cmds_bus);

	writel(config, b->fmi + FMI_CONFIG);
	writel(size, b->fmi + FMI_PIO_CONFIG);
	writel(tx ? 5 : 3, b->fmi + FMI_CONTROL);
	ret = h2fmi_wait(fmi, b->fmi, FMI_STATUS, 2, 2);
	if (!ret)
		ret = readl_poll_timeout(ch + CDMA_CSR, csr,
					 csr & (CDMA_CSR_ERROR | CDMA_CSR_HALTED),
					 0, 2000000);
	if (!ret && ((csr & CDMA_CSR_ERROR) || readl(ch + CDMA_DBR)))
		ret = -EIO;
	if (ret) {
		dev_err(fmi->dev,
			"CDMA channel %u %s %u bytes failed (%d): CSR %08x DCR %08x DBR %08x MAR %08x CAR %08x ERR %08x, FMI status %08x fifo %08x\n",
			b->dma_ch, tx ? "to FMI" : "from FMI", len, ret,
			readl(ch + CDMA_CSR), readl(ch + CDMA_DCR),
			readl(ch + CDMA_DBR), readl(ch + CDMA_MAR),
			readl(ch + CDMA_CAR), readl(ch + CDMA_ERR),
			readl(b->fmi + FMI_STATUS), readl(b->fmi + FMI_DMA_STATUS));
		h2fmi_cdma_cancel(fmi, b->dma_ch);
		return ret;
	}
	writel(CDMA_CSR_HALTED, ch + CDMA_CSR);
	h2fmi_cdma_clock(fmi, b->dma_ch, false);
	return 0;
}

/* CDMA moves whole raw pages only, and only out of the linear map. */
static bool h2fmi_dma_ok(struct h2fmi_bus *b, const u8 *buf, u32 len,
			 unsigned int direction)
{
	return (READ_ONCE(dma) & direction) && b->cmds &&
	       len == H2FMI_PAGE_RAW && virt_addr_valid(buf) &&
	       virt_addr_valid(buf + len - 1);
}

/*
 * A raw page in, in the two runs of iBEC's h2fmi_read_raw_page
 * (0xbff063ac): whole 1024-byte sectors with FMI_CONFIG 5 and bursts of 32
 * words, then the rest as one short sector with FMI_CONFIG 0 and
 * single-word requests.  iBEC takes the two lengths from its fmi state
 * (+0x38 and +0x24 rounded up to words); here they are the 16384 and 64
 * bytes the PIO path already splits a page into.
 */
static int h2fmi_dma_page_in(struct h2fmi *fmi, struct h2fmi_bus *b, u8 *buf)
{
	dma_addr_t addr;
	int ret;

	addr = dma_map_single(fmi->dev, buf, H2FMI_PAGE_RAW, DMA_FROM_DEVICE);
	if (dma_mapping_error(fmi->dev, addr))
		return -ENOMEM;
	ret = h2fmi_dma_run(fmi, b, addr, H2FMI_DMA_BODY, false, 5, 32);
	if (!ret)
		ret = h2fmi_dma_run(fmi, b, addr + H2FMI_DMA_BODY, H2FMI_DMA_TAIL,
				    false, 0, 1);
	dma_unmap_single(fmi->dev, addr, H2FMI_PAGE_RAW, DMA_FROM_DEVICE);
	return ret;
}

/*
 * h2fmi_ppn_read_data_out: 7A, then the bytes: a whole page by CDMA where
 * the node has it, else by PIO in runs of at most 0x400.
 * FMI_PIO_CONFIG is (bytes << 8) | sectors.
 */
static int h2fmi_data_out(struct h2fmi *fmi, struct h2fmi_bus *b,
			  u8 *buf, u32 len)
{
	bool by_dma = h2fmi_dma_ok(b, buf, len, H2FMI_DMA_READ);
	ktime_t start;
	u32 off;
	int ret;

	ret = h2fmi_cmd1(fmi, b, 0x7a);
	if (ret)
		return ret;

	start = ktime_get();
	if (by_dma) {
		ret = h2fmi_dma_page_in(fmi, b, buf);
		if (ret)
			return ret;
		goto done;
	}

	for (off = 0; off < len; ) {
		u32 n = min_t(u32, len - off, 0x400);
		u32 nw = n < 4 ? 4 : n & ~3u;

		writel(5, b->fmi + FMI_CONFIG);
		writel((nw << 8 & 0x7fc00) | 1, b->fmi + FMI_PIO_CONFIG);
		writel(3, b->fmi + FMI_CONTROL);
		ret = h2fmi_pio_read(fmi, b, (u32 *)(buf + off), nw);
		if (ret)
			return ret;
		off += nw;
	}
done:
	if (len == H2FMI_PAGE_RAW) {
		h2fmi_count(&xfer_read_us[by_dma], &xfer_read_pages[by_dma], start);
	}
	return 0;
}

static void h2fmi_save_ddr(struct h2fmi_bus *b, struct h2fmi_ddr_state *state)
{
	unsigned int i;

	state->on = readl(b->fmc + FMC_ON);
	state->if_ctrl = readl(b->fmc + FMC_IF_CTRL);
	state->status_timeout = false;
	if (b->gate)
		for (i = 0; i < ARRAY_SIZE(state->timing); i++)
			state->timing[i] = readl(b->fmc + FMC_DDR_TIMING0 + i * sizeof(u32));
}

/* Normally just stop the FMI and restore the inherited interface. On a
 * status timeout iBEC also pulses PMGR bit 31 and restores the DDR timings.
 */
static void h2fmi_device_reset(struct h2fmi_bus *b, const struct h2fmi_ddr_state *state,
			       bool pulse)
{
	unsigned int i;

	if (pulse) {
		b->seq_loaded = false;
		writel(readl(b->gate) | BIT(31), b->gate);
		readl(b->gate);
		udelay(1);
		writel(readl(b->gate) & ~BIT(31), b->gate);
		readl(b->gate);
		spin_lock(&h2fmi_stats_lock);
		xfer_bus_resets++;
		spin_unlock(&h2fmi_stats_lock);
	}
	writel(6, b->fmi + FMI_CONTROL);
	writel(state->on, b->fmc + FMC_ON);
	if (pulse)
		for (i = 0; i < ARRAY_SIZE(state->timing); i++)
			writel(state->timing[i], b->fmc + FMC_DDR_TIMING0 + i * sizeof(u32));
	writel(state->if_ctrl, b->fmc + FMC_IF_CTRL);
}

/*
 * SDR operation. Cascadia's driver resets the package and runs it in SDR,
 * where every operation starts and ends with a software reset of the bus,
 * a status poll completes on FMI status bit 8 and a page moves as four
 * units of 4112 bytes, each one start of four 1028-byte sectors. A page read
 * sends the full address and clocks the page out unless the package reports
 * a general error.
 */
static void h2fmi_sdr_reset(struct h2fmi_bus *b)
{
	writel(6, b->fmi + FMI_CONTROL);
	writel(FMC_ON_SDR, b->fmc + FMC_ON);
	writel(b->if_ctrl, b->fmc + FMC_IF_CTRL);
}

static void h2fmi_sdr_clear(struct h2fmi_bus *b)
{
	writel(0, b->fmc + FMC_INTMASK);
	writel(0, b->fmi + FMI_INTEN);
	writel(0x31ffff, b->fmc + FMC_STATUS);
	writel(FMI_ALL_EVENTS, b->fmi + FMI_STATUS);
}

static int h2fmi_sdr_poll(struct h2fmi *fmi, struct h2fmi_bus *b, u8 *status)
{
	ktime_t end = ktime_add_us(ktime_get(), 2000000);

	h2fmi_sdr_clear(b);
	writel(b->if_ctrl & ~0x100000u, b->fmc + FMC_IF_CTRL);
	writel(0x4040, b->fmc + FMC_STATUS_MASK);
	writel(0, b->fmc + FMC_DATANUM);
	writel(0x20, b->fmc + FMC_INTMASK);
	writel(0x50, b->fmc + FMC_RW_CTRL);
	while (!(readl(b->fmi + FMI_STATUS) & FMI_POLL_DONE)) {
		if (ktime_after(ktime_get(), end)) {
			writel(0, b->fmc + FMC_RW_CTRL);
			writel(b->if_ctrl, b->fmc + FMC_IF_CTRL);
			dev_err(fmi->dev, "SDR status timeout\n");
			return -ETIMEDOUT;
		}
		cpu_relax();
	}
	*status = readl(b->fmc + FMC_NAND_STATUS);
	writel(FMI_POLL_DONE, b->fmi + FMI_STATUS);
	writel(0, b->fmc + FMC_RW_CTRL);
	writel(b->if_ctrl, b->fmc + FMC_IF_CTRL);
	return 0;
}

/* Operation status (77 7D) and its poll. */
static int h2fmi_sdr_status(struct h2fmi *fmi, struct h2fmi_bus *b, u8 *status)
{
	int ret = h2fmi_cmd_write(fmi, b, 0x77, 0x7d);

	if (ret)
		return ret;
	writel(3, b->fmc + FMC_RW_CTRL);
	ret = h2fmi_wait(fmi, b->fmc, FMC_STATUS, 3, 3);
	return ret ? ret : h2fmi_sdr_poll(fmi, b, status);
}

static int h2fmi_sdr_fifo(struct h2fmi *fmi, struct h2fmi_bus *b)
{
	u32 v;
	int ret;

	ret = readl_poll_timeout(b->fmi + FMI_DMA_STATUS, v, v & 0x18, 0, 100000);
	if (ret)
		dev_err(fmi->dev, "SDR PIO timeout: FMI+0x1c = 0x%08x\n", v);
	return ret;
}

/* One start per 4112-byte unit: four sectors of 1028 bytes. */
static void h2fmi_sdr_unit_start(struct h2fmi_bus *b, bool transmit)
{
	h2fmi_sdr_clear(b);
	writel(5, b->fmi + FMI_CONFIG);
	writel(H2FMI_SDR_SECTOR << 8 | 4, b->fmi + FMI_PIO_CONFIG);
	writel(transmit ? 5 : 3, b->fmi + FMI_CONTROL);
}

/* The units arrive in the stream order of the raw page. */
static int h2fmi_sdr_receive(struct h2fmi *fmi, struct h2fmi_bus *b, u8 *raw)
{
	unsigned int sector, word;
	int ret;

	for (sector = 0; sector < H2FMI_PAGE_RAW / H2FMI_SDR_SECTOR; sector++) {
		u8 *p = raw + sector * H2FMI_SDR_SECTOR;

		if (!(sector % 4))
			h2fmi_sdr_unit_start(b, false);
		ret = h2fmi_sdr_fifo(fmi, b);
		if (ret)
			return ret;
		for (word = 0; word < H2FMI_SDR_SECTOR; word += 4)
			put_unaligned_le32(readl(b->fmi + FMI_DATA), p + word);
	}
	return 0;
}

/* Transmit mirrors the receive; each unit ends with the done bit. */
static int h2fmi_sdr_transmit(struct h2fmi *fmi, struct h2fmi_bus *b, const u8 *raw)
{
	unsigned int sector, word;
	int ret;

	for (sector = 0; sector < H2FMI_PAGE_RAW / H2FMI_SDR_SECTOR; sector++) {
		const u8 *p = raw + sector * H2FMI_SDR_SECTOR;

		if (!(sector % 4))
			h2fmi_sdr_unit_start(b, true);
		ret = h2fmi_sdr_fifo(fmi, b);
		if (ret)
			return ret;
		for (word = 0; word < H2FMI_SDR_SECTOR; word += 4)
			writel(get_unaligned_le32(p + word), b->fmi + FMI_DATA);
		if (sector % 4 == 3) {
			ret = h2fmi_wait(fmi, b->fmi, FMI_STATUS, 2, 2);
			if (ret)
				return ret;
		}
	}
	return 0;
}

/* One transfer of at most 1024 bytes, as feature data moves. */
static int h2fmi_sdr_burst(struct h2fmi *fmi, struct h2fmi_bus *b, u8 *buf, u32 bytes,
			   bool transmit)
{
	u32 word;
	int ret;

	writel(5, b->fmi + FMI_CONFIG);
	writel((bytes << 8 & 0x7fc00) | 1, b->fmi + FMI_PIO_CONFIG);
	writel(transmit ? 5 : 3, b->fmi + FMI_CONTROL);
	ret = h2fmi_sdr_fifo(fmi, b);
	if (ret)
		return ret;
	for (word = 0; word < bytes; word += 4) {
		if (transmit)
			writel(get_unaligned_le32(buf + word), b->fmi + FMI_DATA);
		else
			put_unaligned_le32(readl(b->fmi + FMI_DATA), buf + word);
	}
	return transmit ? h2fmi_wait(fmi, b->fmi, FMI_STATUS, 2, 2) : 0;
}

static int h2fmi_cmd_addr(struct h2fmi *fmi, struct h2fmi_bus *b, u8 op, u32 addr, int naddr)
{
	int ret = h2fmi_cmd_write(fmi, b, op, 0);

	if (ret)
		return ret;
	writel(addr, b->fmc + FMC_ADDR0);
	writel((naddr + 7) & 7, b->fmc + FMC_ADDRNUM);
	writel(9, b->fmc + FMC_RW_CTRL);
	return h2fmi_wait(fmi, b->fmc, FMC_STATUS, 9, 9);
}

/* Parameters (92 97) or a feature (EE E7): status, 7A, data, 77. A tail
 * shorter than a word moves as one more 4-byte transfer.
 */
static int h2fmi_sdr_get(struct h2fmi *fmi, struct h2fmi_bus *b, u8 op, u8 op2, u32 address,
			 int naddr, u8 *buf, u32 length)
{
	u32 done = 0;
	u8 status = 0;
	int ret;

	writel(1u << H2FMI_CE, b->fmc + FMC_CE_CTRL);
	h2fmi_sdr_clear(b);
	ret = h2fmi_cmd_addr_cmd(fmi, b, op, op2, address, naddr);
	if (!ret)
		ret = h2fmi_sdr_status(fmi, b, &status);
	if (!ret && status != PPN_ST_GOOD)
		ret = -EIO;
	if (!ret)
		ret = h2fmi_cmd1(fmi, b, 0x7a);
	while (!ret && done < length) {
		u32 bytes = min_t(u32, length - done, 0x400);
		u8 tail[4];

		if (bytes >= 4) {
			bytes &= ~3u;
			ret = h2fmi_sdr_burst(fmi, b, buf + done, bytes, false);
		} else {
			ret = h2fmi_sdr_burst(fmi, b, tail, 4, false);
			memcpy(buf + done, tail, bytes);
		}
		done += bytes;
	}
	writel(6, b->fmi + FMI_CONTROL);
	if (!ret)
		ret = h2fmi_cmd1(fmi, b, 0x77);
	writel(0, b->fmc + FMC_CE_CTRL);
	return ret;
}

/* Set feature: EF and two address bytes, one word out, E7, status, 77. */
static int h2fmi_sdr_set(struct h2fmi *fmi, struct h2fmi_bus *b, u16 feature, u32 value)
{
	u8 word[4], status = 0;
	int ret;

	put_unaligned_le32(value, word);
	writel(1u << H2FMI_CE, b->fmc + FMC_CE_CTRL);
	writel(6, b->fmi + FMI_CONTROL);
	ret = h2fmi_cmd_addr(fmi, b, 0xef, feature, 2);
	if (!ret) {
		h2fmi_sdr_clear(b);
		ret = h2fmi_sdr_burst(fmi, b, word, sizeof(word), true);
	}
	if (!ret)
		ret = h2fmi_cmd1(fmi, b, 0xe7);
	if (!ret)
		ret = h2fmi_sdr_status(fmi, b, &status);
	if (!ret && status != PPN_ST_GOOD)
		ret = -EIO;
	if (!ret)
		ret = h2fmi_cmd1(fmi, b, 0x77);
	writel(6, b->fmi + FMI_CONTROL);
	writel(0, b->fmc + FMC_CE_CTRL);
	h2fmi_sdr_reset(b);
	return ret;
}

static int h2fmi_sdr_id(struct h2fmi *fmi, struct h2fmi_bus *b, u8 *id)
{
	u32 v;
	int ret;

	writel(1u << H2FMI_CE, b->fmc + FMC_CE_CTRL);
	h2fmi_sdr_clear(b);
	ret = h2fmi_cmd_addr(fmi, b, 0x90, 0, 1);
	if (!ret) {
		writel(0, b->fmi + FMI_CONFIG);
		writel(H2FMI_ID_SIZE << 8 | 1, b->fmi + FMI_PIO_CONFIG);
		writel(3, b->fmi + FMI_CONTROL);
		ret = readl_poll_timeout(b->fmi + FMI_STATUS, v, v & 2, 0, 100000);
	}
	if (!ret) {
		put_unaligned_le32(readl(b->fmi + FMI_DATA), id);
		put_unaligned_le32(readl(b->fmi + FMI_DATA), id + 4);
	}
	writel(0, b->fmc + FMC_CE_CTRL);
	h2fmi_sdr_reset(b);
	return ret;
}

/*
 * Bring both packages up in SDR in the order Cascadia's driver read the
 * whole 16 GB device with: software resets, the ECC window's init register,
 * a NAND reset of the populated CE at the low-power timing, read ID, the
 * parameters, the asynchronous power state on each CE once both are reset
 * (without it every array read fails), the working timing, the firmware
 * version and every CAU's bad-block table. Caller holds both bus locks.
 * After a failure, expect is the geometry already in use.
 */
static int h2fmi_sdr_bringup(struct h2fmi *fmi, const struct h2fmi_geometry *expect)
{
	struct h2fmi_geometry g;
	u8 id[H2FMI_ID_SIZE], firmware[H2FMI_FIRMWARE_SIZE];
	unsigned int i, cau;
	int ret;

	for (i = 0; i < H2FMI_BUSES; i++) {
		struct h2fmi_bus *b = &fmi->bus[i];

		b->sdr = true;
		b->if_ctrl = 0;
		h2fmi_sdr_reset(b);
		writel(0, b->ecc + ECC_INIT);
	}
	for (i = 0; i < H2FMI_BUSES; i++) {
		struct h2fmi_bus *b = &fmi->bus[i];

		writel(1u << H2FMI_CE, b->fmc + FMC_CE_CTRL);
		udelay(10);
		ret = h2fmi_cmd1(fmi, b, 0xff);
		writel(0, b->fmc + FMC_CE_CTRL);
		if (ret)
			return ret;
		msleep(50);
		b->if_ctrl = H2FMI_IF_CTRL_LOW_POWER;
		writel(b->if_ctrl, b->fmc + FMC_IF_CTRL);
		ret = h2fmi_sdr_id(fmi, b, id);
		if (ret)
			return ret;
		if (!h2fmi_ppn_id(id)) {
			dev_err(fmi->dev, "bus %u: ID %*ph is not PPN 1.5\n", i, H2FMI_ID_SIZE, id);
			return -ENODEV;
		}
	}
	ret = h2fmi_sdr_get(fmi, &fmi->bus[0], 0x92, 0x97, 0, 1, fmi->bus[0].page,
			    H2FMI_PARAMS_SIZE);
	if (!ret)
		ret = h2fmi_parse_geometry(fmi->bus[0].page, H2FMI_PARAMS_SIZE, &g);
	if (ret)
		return ret;
	/* After a failure, the parameters must describe the package in use. */
	if (expect && memcmp(expect, &g, sizeof(g)))
		return -ENODEV;
	for (i = 0; i < H2FMI_BUSES; i++) {
		ret = h2fmi_sdr_set(fmi, &fmi->bus[i], H2FMI_FEATURE_POWER, H2FMI_POWER_ASYNC);
		if (ret) {
			dev_err(fmi->dev, "bus %u: power state: %d\n", i, ret);
			return ret;
		}
	}
	for (i = 0; i < H2FMI_BUSES; i++) {
		fmi->bus[i].if_ctrl = H2FMI_IF_CTRL_SDR;
		writel(H2FMI_IF_CTRL_SDR, fmi->bus[i].fmc + FMC_IF_CTRL);
	}
	ret = h2fmi_sdr_get(fmi, &fmi->bus[0], 0xee, 0xe7, H2FMI_FEATURE_FIRMWARE, 2,
			    firmware, sizeof(firmware));
	if (ret)
		return ret;
	for (i = 0; i < H2FMI_BUSES; i++)
		for (cau = 0; cau < g.caus; cau++) {
			ret = h2fmi_sdr_get(fmi, &fmi->bus[i], 0xee, 0xe7,
					    h2fmi_bad_block_feature(cau), 2, fmi->bus[i].page,
					    h2fmi_bad_block_bytes(&g));
			if (ret) {
				dev_err(fmi->dev, "bus %u CAU %u: bad-block table: %d\n",
					i, cau, ret);
				return ret;
			}
		}
	dev_info(fmi->dev, "PPN %*ph, firmware %*pE, SDR\n", H2FMI_ID_SIZE, id,
		 H2FMI_FIRMWARE_SIZE, firmware);
	return 0;
}

/*
 * A failed transaction leaves the package state unknown. iBEC and Cascadia
 * recover by resetting the packages and running the bring-up again; the
 * failed operation itself is still reported. Caller holds b->lock.
 */
static void h2fmi_fail(struct h2fmi *fmi)
{
	WRITE_ONCE(fmi->reset_needed, true);
}

/* The comparator timeout has already stopped RW_CTRL, dropped CE and
 * cleared the latches. Verify CE0 with a fresh PPN operation-status cycle.
 * Its response establishes communication only; the caller keeps its error.
 */
static int h2fmi_revalidate_bus(struct h2fmi *fmi, struct h2fmi_bus *b,
				const struct h2fmi_ddr_state *state)
{
	u8 status;
	int ret;

	h2fmi_device_reset(b, state, true);
	h2fmi_clear_irqs(b);
	writel(BIT(H2FMI_CE), b->fmc + FMC_CE_CTRL);
	ret = h2fmi_status(fmi, b, &status, H2FMI_WAIT_READ, NULL);
	if (!ret) {
		ret = h2fmi_cmd1(fmi, b, 0x77);
		if (!ret && (!(status & BIT(6)) || (status & BIT(4))))
			ret = -EIO;
	}
	writel(0, b->fmc + FMC_CE_CTRL);
	h2fmi_device_reset(b, state, false);
	return ret;
}

static void h2fmi_finish_transaction(struct h2fmi *fmi, struct h2fmi_bus *b,
				     const struct h2fmi_ddr_state *state, int ret)
{
	if (!b->sdr) {
		if (state->status_timeout && b->gate) {
			int err = h2fmi_revalidate_bus(fmi, b, state);

			if (!err)
				return;
			dev_err(fmi->dev, "bus %ld: DDR reset revalidation failed (%d)\n",
				(long)(b - fmi->bus), err);
		} else {
			writel(0, b->fmc + FMC_CE_CTRL);
			h2fmi_device_reset(b, state, false);
		}
	}
	if (ret)
		h2fmi_fail(fmi);
}

static int h2fmi_recover(struct h2fmi *fmi)
{
	unsigned int i;
	int ret = 0;

	mutex_lock(&fmi->bus[0].lock);
	mutex_lock_nested(&fmi->bus[1].lock, SINGLE_DEPTH_NESTING);
	if (fmi->bus[0].failed || fmi->bus[1].failed) {
		ret = -EIO;
	} else if (fmi->reset_needed && !fmi->sdr_allowed) {
		/* Recovery is a reset to SDR, which this platform does not do. */
		for (i = 0; i < H2FMI_BUSES; i++)
			fmi->bus[i].failed = true;
		dev_err(fmi->dev, "PPN transaction failed and no reset is allowed, stopping\n");
		fmi->reset_needed = false;
		ret = -EIO;
	} else if (fmi->reset_needed) {
		ret = fmi->resets++ < H2FMI_MAX_RESETS ?
		      h2fmi_sdr_bringup(fmi, &fmi->bus[0].geometry) : -EIO;
		for (i = 0; ret && i < H2FMI_BUSES; i++)
			fmi->bus[i].failed = true;
		if (ret)
			dev_err(fmi->dev, "PPN reset %u failed (%d), stopping\n", fmi->resets, ret);
		else
			dev_warn(fmi->dev, "PPN packages reset after a failed transaction (%u)\n",
				 fmi->resets);
		fmi->reset_needed = false;
	}
	mutex_unlock(&fmi->bus[1].lock);
	mutex_unlock(&fmi->bus[0].lock);
	return ret;
}

/* Take a bus for one transaction, resetting the packages first if needed. */
static int h2fmi_lock(struct h2fmi *fmi, struct h2fmi_bus *b)
{
	int ret;

	mutex_lock(&b->lock);
	while (READ_ONCE(fmi->reset_needed)) {
		mutex_unlock(&b->lock);
		ret = h2fmi_recover(fmi);
		if (ret)
			return ret;
		mutex_lock(&b->lock);
	}
	return 0;
}

/* Caller holds b->lock. A page read in SDR, or the parameters. */
static int h2fmi_sdr_read(struct h2fmi *fmi, struct h2fmi_bus *b, u8 op, u32 row,
			  u8 *buffer, u32 length, u8 *status)
{
	u32 addr0, addr1;
	int ret, end_ret = 0;

	if (op == 0x92) {
		h2fmi_sdr_reset(b);
		ret = h2fmi_sdr_get(fmi, b, 0x92, 0x97, 0, 1, buffer, length);
		*status = ret ? 0 : PPN_ST_GOOD;
		h2fmi_sdr_reset(b);
		return ret;
	}
	if (length != H2FMI_PAGE_RAW)
		return -EINVAL;
	h2fmi_full_address(row, &addr0, &addr1);
	h2fmi_sdr_reset(b);
	writel(1u << H2FMI_CE, b->fmc + FMC_CE_CTRL);
	h2fmi_sdr_clear(b);
	ret = h2fmi_cmd_write(fmi, b, 0x0a, 0x37);
	if (!ret) {
		writel(addr0, b->fmc + FMC_ADDR0);
		writel(addr1, b->fmc + FMC_ADDR1);
		writel((8 + 7) & 7, b->fmc + FMC_ADDRNUM);
		writel(0xb, b->fmc + FMC_RW_CTRL);
		ret = h2fmi_wait(fmi, b->fmc, FMC_STATUS, 0xb, 0xb);
	}
	if (!ret)
		ret = h2fmi_sdr_status(fmi, b, status);
	/* The package has committed to the data unless it reports a general error. */
	if (!ret && !(*status & BIT(4))) {
		ret = h2fmi_cmd1(fmi, b, 0x7a);
		if (!ret)
			ret = h2fmi_sdr_receive(fmi, b, buffer);
		end_ret = h2fmi_cmd1(fmi, b, 0x77);
	}
	writel(0, b->fmc + FMC_CE_CTRL);
	h2fmi_sdr_reset(b);
	return ret ? ret : end_ret;
}

/* Caller holds b->lock. All exits release CE and restore inherited state. */
static int h2fmi_read_transaction(struct h2fmi *fmi, struct h2fmi_bus *b,
				  u8 op, u8 op2, u32 address, int naddr,
				  u8 *buffer, u32 length, u8 *status)
{
	struct h2fmi_ddr_state state;
	int ret, end_ret;

	*status = 0;
	if (b->failed)
		return -EIO;
	if (b->sdr) {
		ret = h2fmi_sdr_read(fmi, b, op, address, buffer, length, status);
		if (ret)
			h2fmi_fail(fmi);
		return ret;
	}
	h2fmi_save_ddr(b, &state);
	if (state.on != FMC_ON_DDR) {
		h2fmi_fail(fmi);
		return -EIO;
	}

	writel(1u << H2FMI_CE, b->fmc + FMC_CE_CTRL);
	h2fmi_clear_irqs(b);
	ret = h2fmi_cmd_addr_cmd(fmi, b, op, op2, address, naddr);
	if (!ret)
		ret = h2fmi_status(fmi, b, status, H2FMI_WAIT_READ, &state);
	/* An error status has no data phase. Device parameters require GOOD;
	 * normal pages also admit REFRESH and ERASED. Keep the status for the
	 * MTD reader and bad-block query without copying a stale page buffer.
	 */
	if (!ret && (op == 0x92 ? *status == PPN_ST_GOOD :
		     h2fmi_page_status(*status) >= 0))
		ret = h2fmi_data_out(fmi, b, buffer, length);

	/* A status timeout goes directly to controller recovery. */
	if (!(state.status_timeout && b->gate)) {
		writel(6, b->fmi + FMI_CONTROL);
		end_ret = h2fmi_cmd1(fmi, b, 0x77);
		if (!ret)
			ret = end_ret;
	}
	h2fmi_finish_transaction(fmi, b, &state, ret);
	return ret;
}

static int h2fmi_read_geometry(struct h2fmi *fmi, struct h2fmi_bus *b)
{
	u8 status = 0;
	int ret;

	mutex_lock(&b->lock);
	ret = h2fmi_read_transaction(fmi, b, 0x92, 0x97, 0, 1,
				     b->page, H2FMI_PARAMS_SIZE, &status);
	if (!ret && status != PPN_ST_GOOD)
		ret = -EIO;
	if (!ret) {
		ret = h2fmi_parse_geometry(b->page, H2FMI_PARAMS_SIZE,
					   &b->geometry);
		/* The 92/97 parameter page is P in iBEC 0xbff088da. */
		if (!ret)
			b->queue_depth = min(get_unaligned_le32(b->page + 0xe4),
					     (u32)H2FMI_QUEUE_MAX);
		/* Keep what the package said, so a new profile can be added. */
		if (ret)
			dev_err(fmi->dev, "unsupported PPN parameters: %*ph\n",
				64, b->page);
	}
	mutex_unlock(&b->lock);
	return ret;
}

/* Strip the FTL's metadata out of a raw page: 4 x (1024 data, 16 meta, 3072
 * data) becomes 16384 of data and, if asked, 64 of OOB. */
static void h2fmi_split_page(const u8 *raw, u8 *data, u8 *oob)
{
	int c;

	for (c = 0; c < H2FMI_CHUNKS; c++) {
		const u8 *src = raw + c * H2FMI_CHUNK_RAW;

		if (data) {
			u8 *dst = data + c * (H2FMI_CHUNK_LO + H2FMI_CHUNK_HI);

			memcpy(dst, src, H2FMI_CHUNK_LO);
			memcpy(dst + H2FMI_CHUNK_LO,
			       src + H2FMI_CHUNK_LO + H2FMI_CHUNK_META,
			       H2FMI_CHUNK_HI);
		}
		if (oob)
			memcpy(oob + c * H2FMI_CHUNK_META,
			       src + H2FMI_CHUNK_LO, H2FMI_CHUNK_META);
	}
}

/* Four row-address cycles follow the PPN program command. */
static int h2fmi_write_address(struct h2fmi *fmi, struct h2fmi_bus *b,
			       u32 row)
{
	int ret = h2fmi_cmd_write(fmi, b, 0x8a, 0);

	if (ret)
		return ret;
	writel(row, b->fmc + FMC_ADDR0);
	writel(3, b->fmc + FMC_ADDRNUM);
	writel(9, b->fmc + FMC_RW_CTRL);
	return h2fmi_wait(fmi, b->fmc, FMC_STATUS, 9, 9);
}

/* Same PIO FIFO used by iBEC's feature writer, with CONTROL=5 for data in.
 * Every chunk must finish before the next one or the program confirm.
 * With dma bit 1, CDMA fills the FIFO for the sixteen whole sectors: the
 * channel, FIFO, FMI_CONFIG 5 and burst iBEC's fmiss_ppn_write_multi
 * transmits with (0xbff0afda), started by CONTROL=5 as here.  The last 64
 * bytes stay PIO.
 */
static int h2fmi_data_in(struct h2fmi *fmi, struct h2fmi_bus *b,
			 const u8 *buffer, u32 length)
{
	bool by_dma = h2fmi_dma_ok(b, buffer, length, H2FMI_DMA_PROGRAM);
	ktime_t start = ktime_get();
	u32 offset = 0, index, value;
	int ret;

	if (!length || length & 3)
		return -EINVAL;
	if (by_dma) {
		dma_addr_t addr = dma_map_single(fmi->dev, (void *)buffer,
						 H2FMI_DMA_BODY, DMA_TO_DEVICE);

		if (dma_mapping_error(fmi->dev, addr))
			return -ENOMEM;
		ret = h2fmi_dma_run(fmi, b, addr, H2FMI_DMA_BODY, true, 5, 32);
		dma_unmap_single(fmi->dev, addr, H2FMI_DMA_BODY, DMA_TO_DEVICE);
		if (ret)
			return ret;
		offset = H2FMI_DMA_BODY;
	}
	for (; offset < length; ) {
		u32 bytes = min_t(u32, length - offset, 0x400);

		writel(5, b->fmi + FMI_CONFIG);
		writel((bytes << 8 & 0x7fc00) | 1,
		       b->fmi + FMI_PIO_CONFIG);
		writel(5, b->fmi + FMI_CONTROL);
		ret = readl_poll_timeout(b->fmi + FMI_DMA_STATUS, value,
					 value & 0x18, 0, 100000);
		if (ret)
			return ret;
		for (index = 0; index < bytes; index += 4)
			writel(get_unaligned_le32(buffer + offset + index),
			       b->fmi + FMI_DATA);
		ret = h2fmi_wait(fmi, b->fmi, FMI_STATUS, 2, 2);
		if (ret)
			return ret;
		offset += bytes;
	}
	if (length == H2FMI_PAGE_RAW) {
		h2fmi_count(&xfer_prog_us[by_dma], &xfer_prog_pages[by_dma], start);
	}
	return 0;
}

/* Both page programming and the iBEC erase queue use status command 79. */
static int h2fmi_write_status(struct h2fmi *fmi, struct h2fmi_bus *b, u8 *status,
			      struct h2fmi_ddr_state *state)
{
	int ret = h2fmi_cmd1(fmi, b, 0x79);

	if (ret)
		return ret;
	return h2fmi_poll_status(fmi, b, status, H2FMI_WAIT_MUTATE, state);
}

/* Caller holds the bus lock through completion and any timeout recovery. */
static int h2fmi_program_transaction(struct h2fmi *fmi, struct h2fmi_bus *b,
				     u32 row, const u8 *raw)
{
	struct h2fmi_ddr_state state;
	u8 status = 0;
	int ret;

	if (b->failed)
		return -EIO;
	if (b->sdr) {
		/* The confirm follows the last unit with no stop in between. */
		h2fmi_sdr_reset(b);
		writel(1u << H2FMI_CE, b->fmc + FMC_CE_CTRL);
		h2fmi_sdr_clear(b);
		ret = h2fmi_write_address(fmi, b, row);
		if (!ret)
			ret = h2fmi_sdr_transmit(fmi, b, raw);
		if (!ret)
			ret = h2fmi_cmd1(fmi, b, 0x17);
		if (!ret)
			ret = h2fmi_cmd1(fmi, b, 0x79);
		if (!ret)
			ret = h2fmi_sdr_poll(fmi, b, &status);
		if (!ret)
			ret = h2fmi_program_status(status);
		writel(0, b->fmc + FMC_CE_CTRL);
		h2fmi_sdr_reset(b);
		goto done;
	}
	h2fmi_save_ddr(b, &state);
	if (state.on != FMC_ON_DDR) {
		h2fmi_fail(fmi);
		return -EIO;
	}
	writel(1u << H2FMI_CE, b->fmc + FMC_CE_CTRL);
	h2fmi_clear_irqs(b);
	ret = h2fmi_write_address(fmi, b, row);
	if (!ret)
		ret = h2fmi_data_in(fmi, b, raw, H2FMI_PAGE_RAW);
	if (!ret)
		ret = h2fmi_cmd1(fmi, b, 0x17);
	if (!ret)
		ret = h2fmi_write_status(fmi, b, &status, &state);
	/* CMD 79 returns NAND write status, not the managed read result.
	 * iBEC 12H321 tests failure bits 0 and 4 after ready bit 6.
	 */
	if (!ret)
		ret = h2fmi_program_status(status);
done:
	h2fmi_finish_transaction(fmi, b, &state, ret);
	if (ret) {
		dev_err(fmi->dev, "PPN program row %08x: status %02x, error %d\n",
			row, status, ret);
	}
	return ret;
}

static void h2fmi_join_page(u8 *raw, const u8 *data, const u8 *oob)
{
	unsigned int chunk;

	for (chunk = 0; chunk < H2FMI_CHUNKS; chunk++) {
		u8 *dst = raw + chunk * H2FMI_CHUNK_RAW;
		const u8 *src = data + chunk * 4096;

		memcpy(dst, src, H2FMI_CHUNK_LO);
		memcpy(dst + H2FMI_CHUNK_LO, oob + chunk * H2FMI_CHUNK_META,
		       H2FMI_CHUNK_META);
		memcpy(dst + H2FMI_CHUNK_LO + H2FMI_CHUNK_META,
		       src + H2FMI_CHUNK_LO, H2FMI_CHUNK_HI);
	}
}

static bool h2fmi_page_erased(const struct h2fmi *fmi, u8 status, const u8 *raw)
{
	if (!fmi->clean_by_status)
		return h2fmi_raw_page_erased(status, raw);
	return h2fmi_raw_page_erased_bounded(status, raw,
					     H2FMI_CLEAN_MAX_NON_FF_BYTES,
					     H2FMI_CLEAN_MAX_ZERO_BITS);
}

/* Canonical data and metadata form one complete PPN program unit. */
static int h2fmi_program_page(struct h2fmi *fmi, struct h2fmi_bus *b,
			      unsigned int cau, unsigned int block,
			      unsigned int page, const u8 *data, const u8 *oob)
{
	u32 row;
	u8 status, *expected;
	bool checked;
	int ret;

	if (fmi->read_only)
		return -EROFS;
	if (!data || !oob)
		return -EINVAL;
	/* Preserve the boot block, BFN/package tail and VFL blocks. */
	ret = h2fmi_program_row(&b->geometry, cau, block, page, &row);
	if (ret)
		return ret;
	expected = kmalloc(H2FMI_PAGE_RAW, GFP_KERNEL);
	if (!expected)
		return -ENOMEM;
	h2fmi_join_page(expected, data, oob);
	/* Long SFTL jobs reach the NAND page by page: let the scheduler (and the
	 * watchdog's pinger) run between pages on a non-preemptible kernel. */
	cond_resched();
	ret = h2fmi_lock(fmi, b);
	if (ret) {
		kfree(expected);
		return ret;
	}
	/* verify=0: no blank check before and no read-back after; status 79
	 * alone decides (h2fmi_program_transaction), as in iOS and iBEC. */
	checked = !fmi->n42 || READ_ONCE(verify);
	if (checked) {
		ret = h2fmi_read_transaction(fmi, b, 0x0a, 0x37, row, 4,
					     b->page, H2FMI_PAGE_RAW, &status);
		if (ret)
			goto out;
		if (!h2fmi_page_erased(fmi, status, b->page)) {
			ret = -EEXIST;
			goto out;
		}
	}
	if (h2fmi_inject(h2fmi_fail_program)) {
		dev_warn(fmi->dev, "PPN program row %08x: injected failure\n", row);
		ret = -EIO;
		goto out;
	}
	ret = h2fmi_program_transaction(fmi, b, row, expected);
	if (ret || !checked)
		goto landed;
	ret = h2fmi_read_transaction(fmi, b, 0x0a, 0x37, row, 4,
				     b->page, H2FMI_PAGE_RAW, &status);
	if (ret || status != PPN_ST_GOOD ||
	    memcmp(b->page, expected, H2FMI_PAGE_RAW)) {
		if (!ret) {
			h2fmi_fail(fmi);
			ret = -EIO;
		}
		dev_err(fmi->dev, "PPN readback row %08x: status %02x, error %d\n",
			row, status, ret);
		goto out;
	}
landed:
	if (!ret && h2fmi_inject(h2fmi_fail_program_landed)) {
		dev_warn(fmi->dev, "PPN program row %08x: injected failure after programming\n",
			 row);
		h2fmi_fail(fmi);
		ret = -EIO;
	}
out:
	mutex_unlock(&b->lock);
	kfree(expected);
	return ret;
}

/* Publish MTD progress after the whole data/OOB unit passes readback. */
static int h2fmi_mtd_write_oob(struct mtd_info *mtd, loff_t to,
			       struct mtd_oob_ops *ops)
{
	struct h2fmi_die *die = mtd->priv;
	struct h2fmi *fmi = die->fmi;
	struct h2fmi_bus *b = &fmi->bus[die->bus];
	u64 page = (u64)to >> H2FMI_PAGE_SHIFT;
	u32 block = page >> b->geometry.page_bits;
	u32 pg = page & (b->geometry.pages - 1);
	int ret;

	ops->retlen = 0;
	ops->oobretlen = 0;
	if (to < 0 || to >= mtd->size || to & H2FMI_PAGE_MASK ||
	    ops->mode != MTD_OPS_PLACE_OOB || ops->len != H2FMI_PAGE_DATA ||
	    ops->ooblen != H2FMI_PAGE_OOB || ops->ooboffs ||
	    !ops->datbuf || !ops->oobbuf)
		return -EINVAL;
	ret = apple_ppn_begin_raw_write(&fmi->access);
	if (ret)
		return ret;
	ret = h2fmi_program_page(fmi, b, die->cau, block, pg,
				 ops->datbuf, ops->oobbuf);
	apple_ppn_end_raw_write(&fmi->access);
	if (!ret) {
		ops->retlen = H2FMI_PAGE_DATA;
		ops->oobretlen = H2FMI_PAGE_OOB;
	}
	return ret;
}

/*
 * A page the package reports clean (49) whose data phase was not all FF.
 * On the A5 an erased page always read back FF, and the driver insists on
 * it, since erase and program verification rely on it.  The iPhone 5's
 * SanDisk package reports erased status (0x49) directly (iBEC 12H321
 * 0xbff09908 and AppleSwissPPNFTL s_read.c 0x80dd52ba trust status without
 * scanning payload bytes), and isolated erased pages can show single-bit
 * read disturb (observed once across >2,500 Flight 1 0x49 reads: 16,447 of
 * 16,448 FF bytes on block 164 lane 0 page 0).  Where clean_by_status is
 * set (S5L8950X), accept bounded erased-cell disturb and normalize the page
 * to FF, while still refusing genuinely programmed or torn data that reports
 * status 0x49.
 * Caller holds b->lock.
 */
static bool h2fmi_clean_by_status(struct h2fmi *fmi, struct h2fmi_bus *b, u32 row)
{
	unsigned int i, ff = 0, zero = 0;
	bool bounded;

	if (!fmi->clean_by_status)
		return false;
	bounded = h2fmi_raw_page_erased_bounded(PPN_ST_ERASED, b->page,
						H2FMI_CLEAN_MAX_NON_FF_BYTES,
						H2FMI_CLEAN_MAX_ZERO_BITS);
	if (!bounded || fmi->clean_logged < 8) {
		for (i = 0; i < H2FMI_PAGE_RAW; i++) {
			ff += b->page[i] == 0xff;
			zero += !b->page[i];
		}
		if (!bounded) {
			dev_err(fmi->dev,
				"row %08x status 49 rejected: %u FF, %u 00 of %u bytes, data %16ph meta %16ph\n",
				row, ff, zero, H2FMI_PAGE_RAW, b->page,
				b->page + H2FMI_CHUNK_LO);
			return false;
		}
		fmi->clean_logged++;
		dev_info(fmi->dev,
			 "row %08x status 49 with bounded disturb: %u FF, %u 00 of %u bytes, data %16ph meta %16ph; taken as erased (%u/8)\n",
			 row, ff, zero, H2FMI_PAGE_RAW, b->page, b->page + H2FMI_CHUNK_LO,
			 fmi->clean_logged);
	}
	memset(b->page, 0xff, H2FMI_PAGE_RAW);
	return true;
}

static int h2fmi_read_page_at(struct mtd_info *mtd, loff_t from,
			      u8 *data, u8 *oob, u8 *stp)
{
	struct h2fmi_die *die = mtd->priv;
	struct h2fmi *fmi = die->fmi;
	struct h2fmi_bus *b = &fmi->bus[die->bus];
	u64 page = (u64)from >> H2FMI_PAGE_SHIFT;
	u32 blk = page >> b->geometry.page_bits;
	u32 pg = page & (b->geometry.pages - 1);
	u32 row;
	u8 st = 0;
	int ret;

	if (from < 0 || from >= mtd->size || (from & H2FMI_PAGE_MASK))
		return -EINVAL;
	ret = h2fmi_page_row(&b->geometry, die->cau, blk, pg, &row);
	if (ret)
		return ret;

	/* Long SFTL jobs reach the NAND page by page: let the scheduler (and the
	 * watchdog's pinger) run between pages on a non-preemptible kernel. */
	cond_resched();
	ret = h2fmi_lock(fmi, b);
	if (ret)
		return ret;
	/* Supported PPN 1.5 packages require four row cycles, even when the
	 * fourth byte is zero. This is independent of the geometry's width.
	 */
	ret = h2fmi_read_transaction(fmi, b, 0x0a, 0x37, row, 4,
				     b->page, H2FMI_PAGE_RAW, &st);
	if (!ret && h2fmi_page_status(st) >= 0) {
		if (st == PPN_ST_ERASED &&
		    memchr_inv(b->page, 0xff, H2FMI_PAGE_RAW) &&
		    !h2fmi_clean_by_status(fmi, b, row))
			ret = -EBADMSG;
		else
			h2fmi_split_page(b->page, data, oob);
	}
	mutex_unlock(&b->lock);

	*stp = st;
	return ret;
}

/* Canonical normal/context reads share the same complete transaction lock. */
static int h2fmi_ppn_read(void *priv, unsigned int bus, unsigned int cau,
			unsigned int block, unsigned int page, bool context,
			u8 *data, u8 *oob, u8 *status)
{
	struct h2fmi *fmi = priv;
	struct h2fmi_bus *b;
	u32 row;
	int ret;

	if (bus >= H2FMI_BUSES || !data || !oob || !status)
		return -EINVAL;
	b = &fmi->bus[bus];
	if (context)
		ret = h2fmi_slc_row(&b->geometry, cau, block, page, &row);
	else
		ret = h2fmi_page_row(&b->geometry, cau, block, page, &row);
	if (ret)
		return ret;

	/* Retired pages have no data phase. Never return a stale page buffer. */
	memset(data, 0, H2FMI_PAGE_DATA);
	memset(oob, 0, H2FMI_PAGE_OOB);
	/* Long SFTL jobs reach the NAND page by page: let the scheduler (and the
	 * watchdog's pinger) run between pages on a non-preemptible kernel. */
	cond_resched();
	ret = h2fmi_lock(fmi, b);
	if (ret)
		return ret;
	ret = h2fmi_read_transaction(fmi, b, 0x0a, 0x37, row, 4,
				     b->page, H2FMI_PAGE_RAW, status);
	if (!ret && h2fmi_page_status(*status) >= 0) {
		if (*status == PPN_ST_ERASED && memchr_inv(b->page, 0xff, H2FMI_PAGE_RAW) &&
		    !h2fmi_clean_by_status(fmi, b, row))
			ret = -EIO;
		else
			h2fmi_split_page(b->page, data, oob);
	} else if (!ret && *status != PPN_ST_RETIRED) {
		ret = -EIO;
	}
	mutex_unlock(&b->lock);
	return ret;
}

/* N42 iBEC 12H321, fmiss channel program RAM at 0xbff45248. */
static const u32 h2fmi_seq_ram[] = {
	0x08000077, 0x0800007d, SEQ_DELAY, 0x0a004040, 0x14040048,
	0x08000079, SEQ_DELAY, 0x0a004040, 0x0cff0000, 0x0d000000,
	0x08000079, SEQ_DELAY, 0x0a015140, 0x14040048,
	0x10040020, 0x10040018, 0x1004001c, 0x10040014, 0x0f040010,
	0x0000000b, 0x12040044, 0x0000000b, 0x0000000b, 0x0f040044,
	0x0000000b, SEQ_DELAY | 1,
	0x10040018, 0x10040014, 0x0f040010, 9, 0x12040044, 9, 9, 0x0f040044, 9,
	0x0f040014, 0xb0, 0x10040018, 0x0f040020, 2, 0x0f040010, 9,
	0x12040044, 9, 9, 0x0f040044, 9,
};

static void h2fmi_seq_load(struct h2fmi_bus *b)
{
	unsigned int i;

	lockdep_assert_held(&b->lock);
	if (b->seq_loaded)
		return;
	for (i = 0; i < ARRAY_SIZE(h2fmi_seq_ram); i++) {
		u32 word = h2fmi_seq_ram[i];

		if (word == SEQ_DELAY)
			word = b->delay100;
		else if (word == (SEQ_DELAY | 1))
			word = b->delay60;
		writel(word, b->seq + SEQ_RAM + 4 * i);
	}
	b->seq_loaded = true;
}

/* Each transaction supplies its own entry mode and clears pending events. */
static void h2fmi_seq_start(struct h2fmi_bus *b, u32 control)
{
	writel(b->seq_clock, b->seq + SEQ_CLOCK);
	writel(control, b->fmi + FMI_CONTROL);
	writel(U32_MAX, b->seq + SEQ_EVENT);
}

/* Both batch engines stop their DMA streams before resetting the controller. */
static void h2fmi_seq_recover(struct h2fmi *fmi, struct h2fmi_bus *b,
			      const struct h2fmi_ddr_state *state)
{
	writel(0x300, b->fmi + FMI_CONTROL);
	writel(0, b->fmc + FMC_RW_CTRL);
	writel(0, b->fmc + FMC_CE_CTRL);
	h2fmi_clear_irqs(b);
	if (h2fmi_revalidate_bus(fmi, b, state))
		h2fmi_fail(fmi);
}

struct h2fmi_read_job {
	struct h2fmi_command_time time;
	struct work_struct work;
	struct h2fmi *fmi;
	struct h2fmi_bus *b;
	struct apple_ppn_read *pages;
	unsigned int n, segments, next_dma, cmd_level, arg_level, results;
	void (*scatter)(void *);
	void *scatter_ctx;
	unsigned long deadline;
	bool active[2];
	int ret;
};

/* A logical data transfer can cross several 1 KiB hardware command lists.
 * DBR describes the entire stream and is programmed only on first start.
 */
static void h2fmi_read_chain(struct h2fmi_read_job *j, unsigned int stream)
{
	struct h2fmi_multi *m = j->b->multi;
	void __iomem *ch = j->fmi->cdma + CDMA_CH(j->b->dma_ch + stream);
	__le32 *d = m->desc[stream];
	u32 base = m->desc_addr[stream];
	unsigned int count = stream ? 1 : min(j->segments - j->next_dma, (unsigned int)CDMA_CHAIN_ROWS);
	unsigned int i;

	for (i = 0; i < count; i++, d += CDMA_CMD_SIZE / sizeof(*d)) {
		u32 flags = CDMA_ATTR_RX << 24 | CDMA_CMD_MEM;

		if (i + 1 == count)
			flags |= CDMA_CMD_LAST;
		d[0] = cpu_to_le32(base + (i + 1) * CDMA_CMD_SIZE);
		d[1] = cpu_to_le32(flags);
		d[2] = cpu_to_le32(stream ? m->meta_addr : m->data_addr[j->next_dma]);
		d[3] = cpu_to_le32(stream ? j->n * H2FMI_PAGE_OOB : m->data_len[j->next_dma++]);
	}
	d[1] = 0;
	dma_wmb();
	writel(base, ch + CDMA_CAR);
	writel(CDMA_CSR_START, ch + CDMA_CSR);
}

static void h2fmi_read_dma_start(struct h2fmi_read_job *j, unsigned int stream)
{
	struct h2fmi_bus *b = j->b;
	unsigned int channel = b->dma_ch + stream;
	void __iomem *ch = j->fmi->cdma + CDMA_CH(channel);

	if (!(readl(j->fmi->cdma + CDMA_CLK_STATUS) & BIT(channel)))
		h2fmi_cdma_clock(j->fmi, channel, true);
	writel(CDMA_CSR_ABORT, ch + CDMA_CSR);
	writel(((b->dma_req + stream) << 16) | (stream ? 0x28 : 0x38), ch + CDMA_DCR);
	writel(b->fifo + 4 * stream, ch + CDMA_DAR);
	writel(j->n * (stream ? H2FMI_PAGE_OOB : H2FMI_PAGE_DATA), ch + CDMA_DBR);
	j->active[stream] = true;
	h2fmi_read_chain(j, stream);
}

static int h2fmi_read_dma_poll(struct h2fmi_read_job *j, unsigned int stream)
{
	unsigned int channel = j->b->dma_ch + stream;
	void __iomem *ch = j->fmi->cdma + CDMA_CH(channel);
	u32 csr;

	if (!j->active[stream])
		return 0;
	csr = readl(ch + CDMA_CSR);
	if (csr & (CDMA_CSR_ERROR | CDMA_CSR_CMD_IRQ))
		return -EIO;
	if (!(csr & CDMA_CSR_HALTED))
		return 0;
	writel(CDMA_CSR_HALTED, ch + CDMA_CSR);
	if (!stream && j->next_dma < j->segments) {
		h2fmi_read_chain(j, stream);
		return 0;
	}
	if (readl(ch + CDMA_DBR))
		return -EIO;
	h2fmi_cdma_clock(j->fmi, channel, false);
	j->active[stream] = false;
	return 0;
}

static int h2fmi_read_service(struct h2fmi_read_job *j)
{
	if (readl(j->b->seq + SEQ_EVENT) & BIT(7))
		return -EIO;
	if (time_after_eq(jiffies, j->deadline))
		return -ETIMEDOUT;
	cond_resched();
	/* Data can stop at descriptor 31 while the sequencer waits for its
	 * FIFO to drain. Service that halt even inside a FIFO-space wait.
	 */
	return h2fmi_read_dma_poll(j, 0);
}

static int h2fmi_read_push(struct h2fmi_read_job *j, unsigned int port, u32 word)
{
	void __iomem *seq = j->b->seq;
	unsigned int *level = port == SEQ_ARG ? &j->arg_level : &j->cmd_level;
	int ret;

	while (*level >= SEQ_DEPTH) {
		*level = readl(seq + port + 4) & 0x3f;
		if (*level < SEQ_DEPTH)
			break;
		ret = h2fmi_read_service(j);
		if (ret)
			return ret;
	}
	writel(word, seq + port);
	(*level)++;
	return 0;
}

static int h2fmi_read_issue(struct h2fmi_read_job *j, unsigned int i)
{
	const u32 args[] = { 7, H2FMI_PAGE_RAW, j->b->multi->row[i],
			     i + 1 == j->n ? 0x370a : 0x3707 };
	unsigned int k;
	int ret;

	ret = h2fmi_read_push(j, SEQ_CMD, SEQ_SELECT | BIT(H2FMI_CE));
	for (k = 0; !ret && k < ARRAY_SIZE(args); k++)
		ret = h2fmi_read_push(j, SEQ_ARG, args[k]);
	return ret ?: h2fmi_read_push(j, SEQ_CMD, 0x11000e0c);
}

static int h2fmi_read_result(struct h2fmi_read_job *j, unsigned int i)
{
	struct apple_ppn_read *p = &j->pages[i];
	void __iomem *seq = j->b->seq;
	int ret;

	while (!j->results) {
		j->results = readl(seq + SEQ_RESULT_LEVEL) & 0x3f;
		if (j->results)
			break;
		ret = h2fmi_read_service(j);
		if (ret)
			return ret;
	}
	p->status = readl(seq + SEQ_RESULT);
	j->results--;
	switch (p->status) {
	case 0x40:
	case 0x42:
	case 0x44:
	case 0x49:
		p->ret = 0;
		break;
	default:
		p->ret = -EBADMSG;
	}
	return p->status & BIT(4) ? -EIO : 0;
}

static int h2fmi_read_output(struct h2fmi_read_job *j)
{
	struct h2fmi_bus *b = j->b;
	/* Toggle DDR has no inter-unit delay (bff05ab4-bff05acc). */
	const u32 words[] = {
		0x11000005, b->delay100, 0x0800007a, b->delay60,
		SEQ_DATA, SEQ_DATA, SEQ_DATA, SEQ_DATA, b->delay100,
	};
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(words); i++) {
		ret = h2fmi_read_push(j, SEQ_CMD, words[i]);
		if (ret)
			return ret;
	}
	return 0;
}

static int h2fmi_read_sequence(struct h2fmi_read_job *j)
{
	struct h2fmi_bus *b = j->b;
	unsigned int issued = 0, consumed = 0, i, stream;
	int ret;

	h2fmi_seq_load(b);
	writel(6, b->fmi + FMI_CONTROL);
	writel(0x2403, b->fmi + FMI_CONFIG);
	writel(0x20840004, b->fmi + FMI_PIO_CONFIG);
	h2fmi_seq_start(b, 0x5302);
	j->time.submit = ktime_get();

	j->deadline = jiffies + 2 * HZ;
	for (i = 0; i < j->n; i++) {
		while (issued < j->n && issued - i < SEQ_DEPTH) {
			ret = h2fmi_read_issue(j, issued++);
			if (ret)
				return ret;
		}
		if (!i) {
			h2fmi_read_dma_start(j, 0);
			h2fmi_read_dma_start(j, 1);
			if (j->scatter)
				j->scatter(j->scatter_ctx);
		}
		ret = h2fmi_read_push(j, SEQ_CMD, SEQ_SELECT | BIT(H2FMI_CE));
		if (!ret && i >= SEQ_DEPTH)
			ret = h2fmi_read_result(j, consumed++);
		if (!ret)
			ret = h2fmi_read_output(j);
		if (ret)
			return ret;
	}
	ret = h2fmi_read_push(j, SEQ_CMD, SEQ_SELECT | BIT(H2FMI_CE));
	if (!ret)
		ret = h2fmi_read_push(j, SEQ_CMD, 0x08000077);
	if (!ret)
		ret = h2fmi_read_push(j, SEQ_CMD, SEQ_SELECT);
	while (!ret && consumed < j->n)
		ret = h2fmi_read_result(j, consumed++);
	for (stream = 0; !ret && stream < 2; stream++) {
		j->deadline = jiffies + 2 * HZ;
		while (!ret && j->active[stream]) {
			h2fmi_wait_dma_irq(j->fmi, b, stream, H2FMI_IRQ_READ);
			ret = h2fmi_read_dma_poll(j, stream);
			if (!ret && j->active[stream])
				ret = h2fmi_read_service(j);
		}
	}
	return ret;
}

static void h2fmi_read_bus(struct h2fmi_read_job *j)
{
	struct h2fmi_bus *b = j->b;
	struct h2fmi_multi *m = b->multi;
	struct h2fmi_ddr_state state;
	unsigned int i, k;
	int ret;

	ret = h2fmi_lock(j->fmi, b);
	if (ret)
		goto failed;
	if (b->failed || b->sdr) {
		ret = -EIO;
		goto unlock;
	}
	for (i = 0; i < j->n; i++) {
		struct apple_ppn_read *p = &j->pages[i];

		ret = h2fmi_page_row(&b->geometry, p->cau, p->block, p->page, &m->row[i]);
		if (ret)
			goto unmap;
		if (!p->target[0] && !p->target[1] && !p->target[2] && !p->target[3]) {
			dma_addr_t addr = dma_map_page(j->fmi->dev, virt_to_page(p->data),
						      offset_in_page(p->data), H2FMI_PAGE_DATA, DMA_FROM_DEVICE);

			if (dma_mapping_error(j->fmi->dev, addr)) {
				ret = -ENOMEM;
				goto unmap;
			}
			m->data_len[j->segments] = H2FMI_PAGE_DATA;
			m->data_addr[j->segments++] = addr;
			continue;
		}
		for (k = 0; k < 4; k++) {
			u8 *bounce = p->data ? p->data + k * 4096 : NULL;
			struct page *dest = p->target[k] ?: virt_to_page(bounce);
			unsigned int off = p->target[k] ? 0 : offset_in_page(bounce);
			dma_addr_t addr = dma_map_page(j->fmi->dev, dest, off, 4096, DMA_FROM_DEVICE);

			if (dma_mapping_error(j->fmi->dev, addr)) {
				ret = -ENOMEM;
				goto unmap;
			}
			m->data_len[j->segments] = 4096;
			m->data_addr[j->segments++] = addr;
		}
	}
	h2fmi_save_ddr(b, &state);
	ret = h2fmi_read_sequence(j);
	j->time.complete = ktime_get();
	if (ret) {
		for (i = 2; i-- > 0; )
			if (j->active[i] && h2fmi_cdma_cancel(j->fmi, b->dma_ch + i))
				b->failed = true;
		h2fmi_seq_recover(j->fmi, b, &state);
	} else {
		dma_rmb();
		for (i = 0; i < j->n; i++)
			memcpy(j->pages[i].oob, m->meta + i * H2FMI_PAGE_OOB, H2FMI_PAGE_OOB);
	}
unmap:
	for (i = 0; i < j->segments; i++)
		dma_unmap_page(j->fmi->dev, m->data_addr[i], m->data_len[i], DMA_FROM_DEVICE);
unlock:
	mutex_unlock(&b->lock);
failed:
	j->ret = ret;
	if (ret)
		for (i = 0; i < j->n; i++)
			j->pages[i].ret = ret;
}

static void h2fmi_read_work(struct work_struct *work)
{
	struct h2fmi_read_job *j = container_of(work, struct h2fmi_read_job, work);
	unsigned int noio = memalloc_noio_save();

	h2fmi_read_bus(j);
	memalloc_noio_restore(noio);
}

static bool h2fmi_multi_read_enabled(void *priv)
{
	struct h2fmi *fmi = priv;

	return READ_ONCE(multi_read) && (READ_ONCE(dma) & H2FMI_DMA_READ) &&
	       !READ_ONCE(fmi->bus[0].sdr) && !READ_ONCE(fmi->bus[1].sdr);
}

static int h2fmi_ppn_read_overlap(void *priv, struct apple_ppn_read *pages, unsigned int n,
				  void (*scatter)(void *), void *ctx)
{
	struct h2fmi *fmi = priv;
	struct h2fmi_read_job jobs[H2FMI_BUSES] = {};
	unsigned int bus, i;
	ktime_t start = ktime_get();

	if (!h2fmi_multi_read_enabled(fmi))
		return -EOPNOTSUPP;
	if (!pages || !n || n > H2FMI_BUSES * APPLE_PPN_READ_MAX_PER_BUS)
		return -EINVAL;
	for (i = 0; i < n; i++) {
		struct apple_ppn_read *p = &pages[i];
		struct h2fmi_read_job *j;

		bus = p->bus;
		if (bus >= H2FMI_BUSES || (i && pages[i - 1].bus > bus) || !p->oob ||
		    (!p->data && (!p->target[0] || !p->target[1] || !p->target[2] || !p->target[3])))
			return -EINVAL;
		j = &jobs[bus];
		if (!j->n) {
			j->b = &fmi->bus[bus];
			j->fmi = fmi;
			j->pages = p;
		}
		if (++j->n > APPLE_PPN_READ_MAX_PER_BUS)
			return -E2BIG;
		p->status = 0;
		p->ret = -ECANCELED;
	}
	jobs[!jobs[0].n].scatter = scatter;
	jobs[!jobs[0].n].scatter_ctx = ctx;
	if (jobs[0].n && jobs[1].n) {
		INIT_WORK_ONSTACK(&jobs[1].work, h2fmi_read_work);
		queue_work(fmi->wq, &jobs[1].work);
		h2fmi_read_bus(&jobs[0]);
		flush_work(&jobs[1].work);
		destroy_work_on_stack(&jobs[1].work);
	} else {
		h2fmi_read_bus(jobs[0].n ? &jobs[0] : &jobs[1]);
	}
	h2fmi_count_overlap(&jobs[0].time, &jobs[1].time);
	spin_lock(&h2fmi_stats_lock);
	for (bus = 0; bus < H2FMI_BUSES; bus++)
		if (jobs[bus].time.submit)
			xfer_multi_max_pages[1] = max(xfer_multi_max_pages[1], jobs[bus].n);
	xfer_multi_reads++;
	xfer_multi_read_pages += n;
	xfer_multi_read_us += ktime_us_delta(ktime_get(), start);
	spin_unlock(&h2fmi_stats_lock);
	return jobs[0].ret ?: jobs[1].ret;
}

static int h2fmi_ppn_read_pages(void *priv, struct apple_ppn_read *pages, unsigned int n)
{
	return h2fmi_ppn_read_overlap(priv, pages, n, NULL, NULL);
}

/* A sequencer exception can end the data stream before every row has
 * produced bytes. In that case the caller retries the window individually.
 * For exceptional rows of a completed stream use the canonical reader:
 * it owns retirement, uECC and the bounded clean-status normalization.
 */
static int h2fmi_ppn_read_scan_pages(void *priv, struct apple_ppn_read *pages, unsigned int n)
{
	unsigned int i;
	int ret = h2fmi_ppn_read_pages(priv, pages, n);

	if (ret)
		return ret;
	for (i = 0; i < n; i++) {
		struct apple_ppn_read *p = &pages[i];

		/* Status belongs to this row of a transport-complete command.
		 * These three VFL results carry the uncorrectable bit. A general
		 * error (0x51) has already taken the controller recovery path.
		 */
		if (p->status == 0x43 || p->status == PPN_ST_RETIRED || p->status == 0xc1) {
			p->ret = -EBADMSG;
			continue;
		}
		if (!p->ret && (p->status == PPN_ST_GOOD || p->status == PPN_ST_REFRESH ||
		    (p->status == PPN_ST_ERASED && !memchr_inv(p->data, 0xff, H2FMI_PAGE_DATA) &&
		     !memchr_inv(p->oob, 0xff, H2FMI_PAGE_OOB))))
			continue;
		p->ret = h2fmi_ppn_read(priv, p->bus, p->cau, p->block, p->page, false,
					p->data, p->oob, &p->status);
	}
	return 0;
}

static int h2fmi_ppn_program(void *priv, unsigned int bus, unsigned int cau,
			     unsigned int block, unsigned int page,
			     const u8 *data, const u8 *oob)
{
	struct h2fmi *fmi = priv;

	if (bus >= H2FMI_BUSES)
		return -EINVAL;
	return h2fmi_program_page(fmi, &fmi->bus[bus], cau, block, page, data, oob);
}

/*
 * The single-row iBEC erase queue sends 6A/D7, checks queue status (79)
 * and operation status (77/7D), then ends the operation (77). Do not
 * retry an uncertain erase. The caller holds the bus lock through readback.
 */
static int h2fmi_erase_transaction(struct h2fmi *fmi, struct h2fmi_bus *b, u32 row)
{
	struct h2fmi_ddr_state state;
	u8 queued = 0, completed = 0;
	int ret;

	if (b->failed)
		return -EIO;
	if (b->sdr) {
		h2fmi_sdr_reset(b);
		writel(1u << H2FMI_CE, b->fmc + FMC_CE_CTRL);
		h2fmi_sdr_clear(b);
		ret = h2fmi_cmd_addr_cmd(fmi, b, 0x6a, 0xd7, row, 4);
		if (!ret)
			ret = h2fmi_cmd1(fmi, b, 0x79);
		if (!ret)
			ret = h2fmi_sdr_poll(fmi, b, &queued);
		if (!ret)
			ret = h2fmi_sdr_status(fmi, b, &completed);
		if (!ret)
			ret = h2fmi_cmd1(fmi, b, 0x77);
		writel(0, b->fmc + FMC_CE_CTRL);
		h2fmi_sdr_reset(b);
		goto done;
	}
	h2fmi_save_ddr(b, &state);
	if (state.on != FMC_ON_DDR) {
		h2fmi_fail(fmi);
		return -EIO;
	}

	writel(1u << H2FMI_CE, b->fmc + FMC_CE_CTRL);
	h2fmi_clear_irqs(b);
	ret = h2fmi_cmd_addr_cmd(fmi, b, 0x6a, 0xd7, row, 4);
	if (!ret)
		ret = h2fmi_write_status(fmi, b, &queued, &state);
	if (!ret)
		ret = h2fmi_status(fmi, b, &completed, H2FMI_WAIT_MUTATE, &state);
	if (!ret)
		ret = h2fmi_cmd1(fmi, b, 0x77);
done:
	/*
	 * As the 12H321 iBEC's erase queue judges it (0xbff08204, 0xbff079a4):
	 * a status is taken once ready (40) is set, and the erase failed only
	 * if bit 4 (10) is set in the queue or the completion status. A queue
	 * status of 44 (bit 2 set) is a pass there. Every erased page is still
	 * read back afterwards.
	 */
	if (!ret && (!(queued & PPN_ST_GOOD) || (queued & 0x10) ||
		     !(completed & PPN_ST_GOOD) || (completed & 0x10))) {
		dev_err(fmi->dev, "PPN erase row %08x: queue %02x, completion %02x\n",
			row, queued, completed);
		ret = -EIO;
	} else if (!ret && (queued != PPN_ST_GOOD || completed != PPN_ST_GOOD)) {
		dev_dbg(fmi->dev, "PPN erase row %08x: queue %02x, completion %02x (pass)\n",
			 row, queued, completed);
	}
	h2fmi_finish_transaction(fmi, b, &state, ret);
	return ret;
}

static int h2fmi_ppn_erase(void *priv, unsigned int bus, unsigned int cau,
			   unsigned int block)
{
	struct h2fmi *fmi = priv;
	struct h2fmi_bus *b;
	unsigned int page;
	ktime_t start;
	u32 row;
	u8 status;
	int ret;

	if (fmi->read_only)
		return -EROFS;
	if (bus >= H2FMI_BUSES)
		return -EINVAL;
	b = &fmi->bus[bus];
	ret = h2fmi_erase_row(&b->geometry, cau, block, &row);
	if (ret)
		return ret;

	if (h2fmi_inject(h2fmi_fail_erase)) {
		dev_warn(fmi->dev, "PPN erase row %08x: injected failure\n", row);
		return -EIO;
	}
	/* Long SFTL jobs reach the NAND page by page: let the scheduler (and the
	 * watchdog's pinger) run between pages on a non-preemptible kernel. */
	cond_resched();
	ret = h2fmi_lock(fmi, b);
	if (ret)
		return ret;
	start = ktime_get();
	ret = h2fmi_erase_transaction(fmi, b, row);
	/* verify=0: the queue and completion statuses alone decide, as the
	 * PPNVFL erase (0x80de1a10) and iBEC's erase queue do. */
	for (page = 0; !ret && (!fmi->n42 || READ_ONCE(verify)) && page < b->geometry.pages; page++) {
		ret = h2fmi_read_transaction(fmi, b, 0x0a, 0x37, row + page, 4,
					     b->page, H2FMI_PAGE_RAW, &status);
		if (!ret && !h2fmi_page_erased(fmi, status, b->page)) {
			h2fmi_fail(fmi);
			dev_err(fmi->dev, "PPN erase readback row %08x: status %02x\n",
				row + page, status);
			ret = -EIO;
		}
	}
	if (!ret)
		h2fmi_count(&xfer_erase_us, &xfer_erases, start);
	mutex_unlock(&b->lock);
	return ret;
}

struct h2fmi_erase_work {
	struct work_struct work;
	struct h2fmi *fmi;
	unsigned long deadline;
	unsigned int block, bus;
	u16 lanes;
	int ret;
};

static void h2fmi_erase_bus(struct h2fmi_erase_work *job)
{
	unsigned int lane;

	for (lane = job->bus; lane < 4; lane += 2) {
		if (!(job->lanes & BIT(lane)))
			continue;
		if (time_after_eq(jiffies, job->deadline)) {
			job->ret = -ETIMEDOUT;
			return;
		}
		job->ret = h2fmi_ppn_erase(job->fmi, job->bus, lane >> 1, job->block);
		if (job->ret)
			return;
	}
}

static void h2fmi_erase_worker(struct work_struct *work)
{
	struct h2fmi_erase_work *job = container_of(work, struct h2fmi_erase_work, work);
	unsigned int noio = memalloc_noio_save();

	h2fmi_erase_bus(job);
	memalloc_noio_restore(noio);
}

static int h2fmi_erase_lanes(void *priv, unsigned int block, u16 lanes, unsigned long deadline)
{
	struct h2fmi *fmi = priv;
	struct h2fmi_erase_work a = { .fmi = fmi, .deadline = deadline, .block = block, .lanes = lanes };
	struct h2fmi_erase_work b = a;

	if (!lanes || (lanes & ~0xf))
		return -EINVAL;
	b.bus = 1;
	if (fmi->wq && READ_ONCE(parallel_buses) && (lanes & 5) && (lanes & 10)) {
		INIT_WORK_ONSTACK(&b.work, h2fmi_erase_worker);
		queue_work(fmi->wq, &b.work);
		h2fmi_erase_bus(&a);
		flush_work(&b.work);
		destroy_work_on_stack(&b.work);
	} else {
		h2fmi_erase_bus(&a);
		if (!a.ret)
			h2fmi_erase_bus(&b);
	}
	return a.ret ?: b.ret;
}

struct h2fmi_batch {
	struct h2fmi *fmi;
	struct h2fmi_batch *peer;
	struct h2fmi_command_time time;
	struct apple_ppn_program *page[H2FMI_QUEUE_MAX];
	struct h2fmi_bus *b;
	unsigned int n, done, cmd_level, arg_level;
	unsigned int mapped, submitted;
	int error;
	struct h2fmi_ddr_state state;
	ktime_t start;
	bool started, payload, flagged, end_event, row_errors;
};

/* Data and metadata use separate descriptor pairs in the bus's four slots.
 * The list borrows the data channel until prep completes.
 */
static int h2fmi_seq_dma_start(struct h2fmi *fmi, struct h2fmi_bus *b,
				bool meta, dma_addr_t addr, u32 len, u32 burst)
{
	u32 offset = meta ? 2 * CDMA_CMD_SIZE : 0;
	dma_addr_t commands = b->cmds_bus + offset;
	u32 dcr;
	int ret;

	ret = h2fmi_cdma_dcr(b->dma_req + meta, 4, burst, true, &dcr);
	if (ret)
		return ret;
	ret = h2fmi_cdma_commands(b->cmds + offset / sizeof(__le32), commands, addr, len, true);
	if (ret)
		return ret;
	h2fmi_cdma_start(fmi, b->dma_ch + meta, dcr, b->fifo + 4 * meta, len, commands);
	return 0;
}

static int h2fmi_seq_dma_wait(struct h2fmi *fmi, struct h2fmi_bus *b, unsigned int stream)
{
	unsigned int channel = b->dma_ch + stream;
	void __iomem *ch = fmi->cdma + CDMA_CH(channel);
	u32 csr;
	int ret;

	h2fmi_wait_dma_irq(fmi, b, stream, H2FMI_IRQ_MUTATE);
	ret = readl_poll_timeout(ch + CDMA_CSR, csr,
				 csr & CDMA_CSR_CLEAR, 5, SEQ_WAIT_US);
	if (ret)
		return ret;
	if ((csr & CDMA_CSR_CLEAR) != CDMA_CSR_HALTED)
		return -EIO;
	writel(CDMA_CSR_HALTED, ch + CDMA_CSR);
	if (readl(ch + CDMA_DBR))
		return -EIO;
	h2fmi_cdma_clock(fmi, channel, false);
	return 0;
}

/* On a write exception the sequencer is stopped. Snapshot the unconsumed
 * operands and commands, flush, discard its outstanding result, and replay
 * (0xbff0bf84). N42 has just CE0: suppress its selects and status macros.
 */
static int h2fmi_seq_repair(struct h2fmi_batch *q)
{
	struct h2fmi_bus *b = q->b;
	u32 args[32], cmds[32], ce, a, c, level;
	unsigned int i;
	int ret;

	ce = readl(b->fmc + FMC_CE_CTRL);
	a = readl(b->seq + SEQ_ARG_LEVEL);
	c = readl(b->seq + SEQ_CMD_LEVEL);
	q->arg_level = a & 63;
	q->cmd_level = c & 63;
	if (ce != BIT(H2FMI_CE) || q->arg_level > 32 || q->cmd_level > 32)
		return -EIO;
	for (i = 0; i < q->arg_level; i++)
		args[i] = readl(b->seq + SEQ_ARG_RAM + 4 * (((a >> 16) + i) & 31));
	for (i = 0; i < q->cmd_level; i++)
		cmds[i] = readl(b->seq + SEQ_CMD_RAM + 4 * (((c >> 16) + i) & 31));

	writel(readl(b->fmi + FMI_CONTROL) | 0x300, b->fmi + FMI_CONTROL);
	ret = readl_poll_timeout(b->seq + SEQ_RESULT_LEVEL, level, level & 63, 5, SEQ_WAIT_US);
	if (ret)
		return ret;
	readl(b->seq + SEQ_RESULT);
	for (i = 0; i < q->arg_level; i++)
		writel(args[i], b->seq + SEQ_ARG);
	for (i = 0; i < q->cmd_level; i++) {
		if (cmds[i] == SEQ_ROW_STATUS)
			continue;
		if (cmds[i] == (SEQ_SELECT | BIT(H2FMI_CE)))
			cmds[i] = SEQ_SELECT;
		writel(cmds[i], b->seq + SEQ_CMD);
	}
	return 0;
}

/* Keep one mapping per source page until both streams have stopped. The
 * block frontend's vm_map_ram alias resolves to the original bio pages.
 */
static int h2fmi_map_payload(struct h2fmi *fmi, struct h2fmi_batch *q)
{
	struct h2fmi_bus *b = q->b;
	unsigned int i;

	for (i = 0; i < q->n; i++) {
		const u8 *src = q->page[i]->data;
		unsigned int left = APPLE_PPN_PAGE_SIZE;

		memcpy(b->queue->meta[i], q->page[i]->oob, APPLE_PPN_OOB_SIZE);
		while (left) {
			unsigned int off = offset_in_page(src), len = min_t(unsigned int, left, PAGE_SIZE - off);
			struct page *page = is_vmalloc_addr(src) ? vmalloc_to_page(src) : virt_to_page(src);
			dma_addr_t addr = dma_map_page(fmi->dev, page, off, len, DMA_TO_DEVICE);

			if (dma_mapping_error(fmi->dev, addr))
				return -ENOMEM;
			b->tx_segments[q->mapped].addr = addr;
			b->tx_segments[q->mapped++].len = len;
			src += len;
			left -= len;
		}
	}
	return 0;
}

static void h2fmi_tx_chain(struct h2fmi_batch *q)
{
	struct h2fmi_bus *b = q->b;
	unsigned int n = min_t(unsigned int, CDMA_CHAIN_ROWS, q->mapped - q->submitted), i;
	__le32 *d = b->tx_desc;

	for (i = 0; i < n; i++, d += CDMA_CMD_SIZE / sizeof(*d)) {
		unsigned int seg = q->submitted++;

		d[0] = cpu_to_le32(b->tx_desc_bus + (i + 1) * CDMA_CMD_SIZE);
		d[1] = cpu_to_le32((CDMA_ATTR_TX << 24) | CDMA_CMD_MEM |
				  (i + 1 == n ? CDMA_CMD_LAST : 0));
		d[2] = cpu_to_le32(b->tx_segments[seg].addr);
		d[3] = cpu_to_le32(b->tx_segments[seg].len);
	}
	d[1] = 0;
	dma_wmb();
}

/* The sequencer can block on data while the CPU waits for FIFO room. */
static int h2fmi_tx_continue(struct h2fmi_batch *q)
{
	struct h2fmi_bus *b = q->b;
	void __iomem *ch;
	u32 csr;

	if (!q->payload || q->submitted >= q->mapped)
		return 0;
	ch = q->fmi->cdma + CDMA_CH(b->dma_ch);
	csr = readl(ch + CDMA_CSR);
	if (csr & (CDMA_CSR_ERROR | CDMA_CSR_CMD_IRQ))
		return -EIO;
	if (csr & CDMA_CSR_HALTED) {
		writel(CDMA_CSR_HALTED, ch + CDMA_CSR);
		h2fmi_tx_chain(q);
		writel(b->tx_desc_bus, ch + CDMA_CAR);
		writel(CDMA_CSR_START, ch + CDMA_CSR);
	}
	return 0;
}

/* fmiss_seq_take_status_and_yield (0xbff0ad98). Results precede the
 * exception that stopped the FIFO. Without an event take at most one.
 */
static int h2fmi_seq_status(struct h2fmi_batch *q)
{
	struct h2fmi_bus *b = q->b;
	u32 flags = readl(b->seq + SEQ_EVENT), event = 0, count;
	bool abort = flags & BIT(7);
	u8 status;
	int ret = h2fmi_tx_continue(q);

	/* The other bus can halt at its descriptor boundary while this bus
	 * is waiting for FIFO room or collecting the last program results.
	 */
	if (q->peer && !q->peer->error)
		q->peer->error = h2fmi_tx_continue(q->peer);
	if (ret)
		return ret;

	if (!abort && (flags & 1)) {
		event = readl(b->seq + SEQ_EVENT_DATA) & 0xffffff;
		writel(1, b->seq + SEQ_EVENT);
		if (event == 0xff0001)
			q->end_event = true;
		else if ((event >> 16) != 1)
			return -EIO;
	}

	count = readl(b->seq + SEQ_RESULT_LEVEL) & 63;
	if (count > 32 || count > q->n - q->done)
		return -EIO;
	if (!event && !abort)
		count = min(count, 1U);
	while (count--) {
		status = readl(b->seq + SEQ_RESULT);
		q->page[q->done++]->ret = h2fmi_program_status(status);
	}
	if (!abort && (event >> 16) != 1)
		return 0;
	status = event;
	if (q->flagged || q->done == q->n)
		return -EIO;
	if ((status & BIT(4)) || !(status & BIT(0))) {
		if (status & BIT(4))
			pr_err_ratelimited("h2fmi: general error on FIFO %#x CE mask %#x\n",
					   b->fifo, readl(b->fmc + FMC_CE_CTRL));
		q->page[q->done++]->ret = -EIO;
		while (q->done < q->n)
			q->page[q->done++]->ret = -ECANCELED;
		q->row_errors = true;
		return -EIO;
	}

	/* The three package lists identify the actual affected rows. */
	q->page[q->done++]->ret = 0;
	q->flagged = true;
	return h2fmi_seq_repair(q);
}

/* Check occupancy only when our upper bound reaches the 32-word depth.
 * An exception handled during backpressure can change the pending push.
 */
static void h2fmi_seq_push(struct h2fmi_batch *q, unsigned int fifo, u32 word)
{
	bool cmd = fifo == SEQ_CMD;
	u32 *level = cmd ? &q->cmd_level : &q->arg_level;
	ktime_t deadline;

	if (q->error)
		return;
	if (*level >= 32) {
		deadline = ktime_add_us(ktime_get(), SEQ_WAIT_US);
		for (;;) {
			*level = readl(q->b->seq + fifo + 4) & 63;
			if (*level < 32)
				break;
			if (ktime_after(ktime_get(), deadline))
				q->error = -ETIMEDOUT;
			else if (q->payload)
				q->error = h2fmi_seq_status(q);
			if (q->error)
				return;
			cond_resched();
		}
	}
	if (cmd && q->flagged) {
		if (word == (SEQ_SELECT | BIT(H2FMI_CE)))
			word = SEQ_SELECT;
		else if (word == SEQ_ROW_STATUS)
			word = SEQ_DELAY;
	}
	writel(word, q->b->seq + fifo);
	(*level)++;
}

static void h2fmi_multi_prep(struct h2fmi *fmi, struct h2fmi_batch *q)
{
	struct h2fmi_bus *b = q->b;

	h2fmi_seq_load(b);
	writel(6, b->fmi + FMI_CONTROL);
	h2fmi_seq_start(b, 0x100);
	if (q->n == 1) {
		/* iBEC branches past the address-list transfer for one row. */
		q->time.submit = ktime_get();
		return;
	}

	q->error = h2fmi_seq_dma_start(fmi, b, false, b->queue_bus, 4 * q->n, 32);
	if (q->error)
		return;
	q->time.submit = ktime_get();
	writel(5, b->fmi + FMI_CONFIG);
	h2fmi_seq_push(q, SEQ_CMD, SEQ_SELECT | BIT(H2FMI_CE));
	h2fmi_seq_push(q, SEQ_ARG, (q->n << 8) | 0x87);
	h2fmi_seq_push(q, SEQ_CMD, 0x1100230c);
	h2fmi_seq_push(q, SEQ_CMD, 0x0f000034);
	h2fmi_seq_push(q, SEQ_CMD, (4 * q->n << 8) | 1);
	h2fmi_seq_push(q, SEQ_CMD, 0x10000004);
	h2fmi_seq_push(q, SEQ_ARG, 0x5104);
	h2fmi_seq_push(q, SEQ_CMD, SEQ_DELAY);
	h2fmi_seq_push(q, SEQ_CMD, SEQ_DATA);
	h2fmi_seq_push(q, SEQ_CMD, 0x080000b8);
	h2fmi_seq_push(q, SEQ_CMD, 0x11000505);
}

static int h2fmi_multi_prep_done(struct h2fmi *fmi, struct h2fmi_batch *q)
{
	struct h2fmi_bus *b = q->b;
	u32 flags;
	int ret;

	ret = readl_poll_timeout(b->seq + SEQ_EVENT, flags, flags & 0x81, 5, SEQ_WAIT_US);
	if (ret)
		return ret;
	writel(flags & 0x81, b->seq + SEQ_EVENT);
	if (!(flags & 1))
		return -EIO;
	if (readl(b->fmc + FMC_NAND_STATUS) & BIT(4)) {
		dev_err(fmi->dev, "bus %td: general error during address prep, CE mask %#x\n",
			b - fmi->bus, readl(b->fmc + FMC_CE_CTRL));
		return -EIO;
	}
	writel(readl(b->fmi + FMI_CONTROL) | 0x100, b->fmi + FMI_CONTROL);
	return h2fmi_seq_dma_wait(fmi, b, 0);
}

static void h2fmi_multi_payload(struct h2fmi *fmi, struct h2fmi_batch *q)
{
	struct h2fmi_bus *b = q->b;

	writel(0x2403, b->fmi + FMI_CONFIG);
	writel(0x20840004, b->fmi + FMI_PIO_CONFIG);
	writel(3, b->fmc + FMC_ADDRNUM);
	writel(0x5104, b->fmi + FMI_CONTROL);
	h2fmi_tx_chain(q);
	h2fmi_cdma_start(fmi, b->dma_ch, (b->dma_req << 16) | 0x3a, b->fifo,
			 q->n * APPLE_PPN_PAGE_SIZE, b->tx_desc_bus);
	q->error = h2fmi_seq_dma_start(fmi, b, true,
				       b->queue_bus + offsetof(struct h2fmi_queue_dma, meta),
				       q->n * APPLE_PPN_OOB_SIZE, 4);
	q->payload = true;
}

/* Feed one row on each active bus before advancing to the next row. */
static void h2fmi_multi_row(struct h2fmi_batch *q, unsigned int i)
{
	struct h2fmi_bus *b = q->b;
	unsigned int k;

	h2fmi_seq_push(q, SEQ_CMD, SEQ_SELECT | BIT(H2FMI_CE));
	h2fmi_seq_push(q, SEQ_ARG, le32_to_cpu(b->queue->rows[i]));
	h2fmi_seq_push(q, SEQ_ARG, i + 1 == q->n ? 0x8a : 0x87);
	h2fmi_seq_push(q, SEQ_CMD, 0x11001a09);
	for (k = 0; k < 4; k++)
		h2fmi_seq_push(q, SEQ_CMD, SEQ_DATA);
	h2fmi_seq_push(q, SEQ_CMD, 0x08000017);
	if (!q->flagged)
		h2fmi_seq_push(q, SEQ_CMD, SEQ_ROW_STATUS);
	if (i + 1 == q->n)
		h2fmi_seq_push(q, SEQ_CMD, 0x0cff0001);
}

static int h2fmi_collect_rows(struct h2fmi_batch *q)
{
	ktime_t deadline = ktime_add_us(ktime_get(), SEQ_WAIT_US);
	int ret;

	while (q->flagged ? !q->end_event : q->done < q->n) {
		unsigned int before = q->done;

		ret = h2fmi_seq_status(q);
		if (ret || (q->flagged ? q->end_event : q->done == q->n))
			return ret;
		if (ktime_after(ktime_get(), deadline))
			return -ETIMEDOUT;
		if (before == q->done)
			usleep_range(5, 15);
	}
	return 0;
}

/* Only this DDR error path may set feature 3380 without permission to
 * reset the package to SDR. Neither the address nor the value is supplied
 * by a caller. iBEC 0xbff07800, 0xbff0be06.
 */
static int h2fmi_clear_program_lists(struct h2fmi *fmi, struct h2fmi_bus *b,
				     struct h2fmi_ddr_state *state)
{
	__le32 one = cpu_to_le32(1);
	u8 status;
	int ret;

	writel(0, b->fmc + FMC_CE_CTRL);
	writel(BIT(H2FMI_CE), b->fmc + FMC_CE_CTRL);
	writel(6, b->fmi + FMI_CONTROL);
	writel(0xef, b->fmc + FMC_CMD);
	writel(0x3380, b->fmc + FMC_ADDR0);
	writel(1, b->fmc + FMC_ADDRNUM);
	writel(9, b->fmc + FMC_RW_CTRL);
	ret = h2fmi_wait(fmi, b->fmc, FMC_STATUS, 9, 9);
	if (!ret) {
		h2fmi_clear_irqs(b);
		ret = h2fmi_data_in(fmi, b, (const u8 *)&one, sizeof(one));
	}
	if (!ret) {
		writel(0xe7, b->fmc + FMC_CMD);
		writel(1, b->fmc + FMC_RW_CTRL);
		ret = h2fmi_wait(fmi, b->fmc, FMC_STATUS, 1, 1);
	}
	if (!ret)
		ret = h2fmi_status(fmi, b, &status, H2FMI_WAIT_MUTATE, state);
	if (!ret && status != PPN_ST_GOOD)
		ret = -EIO;
	if (!ret)
		ret = h2fmi_cmd1(fmi, b, 0x77);
	writel(6, b->fmi + FMI_CONTROL);
	writel(0, b->fmc + FMC_CE_CTRL);
	h2fmi_device_reset(b, state, true);
	return ret;
}

static int h2fmi_program_lists(struct h2fmi *fmi, struct h2fmi_batch *q,
			       struct h2fmi_ddr_state *state)
{
	static const u16 features[] = { 0x3080, 0x3280, 0x3180 };
	struct h2fmi_bus *b = q->b;
	unsigned int f, i, j;
	bool found = false;
	int ret;

	writel(0x300, b->fmi + FMI_CONTROL);
	h2fmi_device_reset(b, state, true);
	for (f = 0; f < ARRAY_SIZE(features); f++) {
		u32 count;
		u8 status;

		writel(0, b->fmc + FMC_CE_CTRL);
		writel(BIT(H2FMI_CE), b->fmc + FMC_CE_CTRL);
		h2fmi_clear_irqs(b);
		ret = h2fmi_cmd_addr_cmd(fmi, b, 0xee, 0xe7, features[f], 2);
		if (!ret)
			ret = h2fmi_status(fmi, b, &status, H2FMI_WAIT_MUTATE, state);
		if (!ret && status != PPN_ST_GOOD)
			ret = -EIO;
		if (!ret)
			ret = h2fmi_data_out(fmi, b, b->page, 512);
		writel(6, b->fmi + FMI_CONTROL);
		if (!ret)
			ret = h2fmi_cmd1(fmi, b, 0x77);
		writel(0, b->fmc + FMC_CE_CTRL);
		if (ret)
			return ret;

		count = get_unaligned_le32(b->page);
		if (count > 127)
			return -EIO;
		for (i = 0; i < count; i++) {
			u32 row = get_unaligned_le32(b->page + 4 + 4 * i);

			for (j = 0; j < q->n; j++) {
				if (le32_to_cpu(b->queue->rows[j]) != row)
					continue;
				if (!q->page[j]->ret || f != 1)
					q->page[j]->ret = f == 1 ? -ECANCELED : -EIO;
				found = true;
				break;
			}
			if (j == q->n)
				dev_warn(fmi->dev, "program list %04x: unrequested row %08x\n",
					 features[f], row);
		}
	}
	ret = h2fmi_clear_program_lists(fmi, b, state);
	return ret ?: (found ? 0 : -EIO);
}

static bool h2fmi_multi_program_enabled(struct h2fmi_bus *b)
{
	return b->tx_desc && !READ_ONCE(b->sdr) && READ_ONCE(multi_program) &&
	       !READ_ONCE(verify) && (READ_ONCE(dma) & H2FMI_DMA_PROGRAM) &&
	       !IS_ENABLED(CONFIG_MTD_APPLE_H2FMI_FAULT_INJECT);
}

/* Caller holds the bus lock. All targets must pass the single-page write
 * fence before any DMA or sequencer command is submitted on this bus.
 */
static int h2fmi_multi_stage(struct h2fmi *fmi, struct h2fmi_batch *q)
{
	struct h2fmi_bus *b = q->b;
	unsigned int i, j;
	int ret;

	if (fmi->read_only || b->failed)
		return fmi->read_only ? -EROFS : -EIO;
	for (i = 0; i < q->n; i++) {
		struct apple_ppn_program *p = q->page[i];
		u32 row;

		ret = h2fmi_program_row(&b->geometry, p->cau, p->block, p->page, &row);
		if (!p->data || !p->oob)
			ret = -EINVAL;
		if (ret) {
			for (j = 0; j < q->n; j++)
				q->page[j]->ret = j == i ? ret : -ECANCELED;
			q->row_errors = true;
			return ret;
		}
		b->queue->rows[i] = cpu_to_le32(row);
	}
	h2fmi_save_ddr(b, &q->state);
	return q->state.on == FMC_ON_DDR ? 0 : -EIO;
}

static void h2fmi_multi_finish(struct h2fmi *fmi, struct h2fmi_batch *q)
{
	struct h2fmi_bus *b = q->b;
	int ret = q->error;

	if (!ret)
		ret = h2fmi_collect_rows(q);
	if (!ret)
		ret = h2fmi_seq_dma_wait(fmi, b, 0);
	if (!ret)
		ret = h2fmi_seq_dma_wait(fmi, b, 1);
	if (q->time.submit)
		q->time.complete = ktime_get();
	if (ret) {
		if (q->payload && h2fmi_cdma_cancel(fmi, b->dma_ch + 1))
			b->failed = true;
		if (h2fmi_cdma_cancel(fmi, b->dma_ch))
			b->failed = true;
	} else if (q->flagged) {
		ret = h2fmi_program_lists(fmi, q, &q->state);
	}
	if (ret)
		h2fmi_seq_recover(fmi, b, &q->state);

	spin_lock(&h2fmi_stats_lock);
	if (q->time.submit)
		xfer_multi_max_pages[0] = max(xfer_multi_max_pages[0], q->n);
	xfer_multi_programs++;
	xfer_multi_pages += q->n;
	xfer_multi_us += ktime_us_delta(ktime_get(), q->start);
	spin_unlock(&h2fmi_stats_lock);
	while (q->mapped) {
		unsigned int seg = --q->mapped;

		dma_unmap_page(fmi->dev, b->tx_segments[seg].addr, b->tx_segments[seg].len,
			       DMA_TO_DEVICE);
	}
	q->error = ret;
}

/* The pages of @pages on @bus, in order; after a failure the rest are cancelled. */
static int h2fmi_program_bus(struct h2fmi *fmi, struct apple_ppn_program *pages,
			     unsigned int n, unsigned int bus)
{
	bool stop = false;
	unsigned int i;
	int ret = 0;

	for (i = 0; i < n; i++) {
		struct apple_ppn_program *p = &pages[i];

		if (p->bus != bus)
			continue;
		if (stop) {
			p->ret = -ECANCELED;
			continue;
		}
		p->ret = h2fmi_program_page(fmi, &fmi->bus[bus], p->cau, p->block,
					    p->page, p->data, p->oob);
		if (p->ret) {
			stop = true;
			ret = ret ? ret : p->ret;
		}
	}
	return ret;
}

struct h2fmi_bus_work {
	struct work_struct work;
	struct h2fmi *fmi;
	struct apple_ppn_program *pages;
	unsigned int n, bus;
};

static void h2fmi_bus_work(struct work_struct *work)
{
	struct h2fmi_bus_work *w = container_of(work, struct h2fmi_bus_work, work);
	/* This is block I/O: no allocation may wait on it. */
	unsigned int noio = memalloc_noio_save();

	h2fmi_program_bus(w->fmi, w->pages, w->n, w->bus);
	memalloc_noio_restore(noio);
}

static void h2fmi_singles(struct h2fmi *fmi, struct h2fmi_batch *q)
{
	unsigned int i;
	int ret = 0;

	for (i = 0; i < q->n; i++) {
		struct apple_ppn_program *p = q->page[i];

		if (ret)
			p->ret = -ECANCELED;
		else
			ret = p->ret = h2fmi_program_page(fmi, q->b, p->cau, p->block, p->page,
							  p->data, p->oob);
	}
}

static void h2fmi_multi_submit(struct h2fmi *fmi, struct h2fmi_batch *q, unsigned int buses)
{
	unsigned int i, row, rows = 0;

	for (i = 0; i < buses; i++) {
		q[i].start = ktime_get();
		q[i].error = h2fmi_multi_stage(fmi, &q[i]);
		if (!q[i].error) {
			q[i].started = true;
			h2fmi_multi_prep(fmi, &q[i]);
		}
	}
	for (i = 0; i < buses; i++) {
		if (q[i].error)
			continue;
		q[i].error = h2fmi_map_payload(fmi, &q[i]);
		if (!q[i].error && q[i].n > 1)
			q[i].error = h2fmi_multi_prep_done(fmi, &q[i]);
		if (!q[i].error) {
			h2fmi_multi_payload(fmi, &q[i]);
			h2fmi_multi_row(&q[i], 0);
			rows = max(rows, q[i].n);
		}
	}
	for (row = 1; row < rows; row++)
		for (i = 0; i < buses; i++)
			if (row < q[i].n && !q[i].error)
				h2fmi_multi_row(&q[i], row);
	for (i = 0; i < buses; i++)
		if (!q[i].error)
			h2fmi_seq_push(&q[i], SEQ_CMD, SEQ_SELECT);
}

static void h2fmi_multi_wait(struct h2fmi *fmi, struct h2fmi_batch *q, unsigned int buses)
{
	unsigned int i;

	for (i = 0; i < buses; i++)
		if (q[i].started)
			h2fmi_multi_finish(fmi, &q[i]);
}

/* One or both CE0 queues. With two buses the caller owns the mutexes in
 * recovery order. Both prep lists go out before the first prep wait. Feed
 * the first row as soon as its payload is ready, so that one sequencer
 * can program while the CPU is packing the other bus's payload. Both
 * deselects precede collection.
 */
static void h2fmi_run_queues(struct h2fmi *fmi, struct h2fmi_batch *q, unsigned int buses,
			     void (*prepare)(void *), void *ctx)
{
	unsigned int i, row;
	int ret;

	for (;;) {
		ret = h2fmi_lock(fmi, q[0].b);
		if (ret)
			goto failed;
		if (buses == 1)
			break;
		mutex_lock_nested(&q[1].b->lock, SINGLE_DEPTH_NESTING);
		if (!READ_ONCE(fmi->reset_needed))
			break;
		mutex_unlock(&q[1].b->lock);
		mutex_unlock(&q[0].b->lock);
	}
	for (i = 0; i < buses; i++) {
		if (!h2fmi_multi_program_enabled(q[i].b)) {
			/* Recovery or a parameter change selected individual programs. */
			if (buses == 2)
				mutex_unlock(&q[1].b->lock);
			mutex_unlock(&q[0].b->lock);
			for (i = 0; i < buses; i++)
				h2fmi_singles(fmi, &q[i]);
			return;
		}
	}
	if (buses == 2) {
		q[0].peer = &q[1];
		q[1].peer = &q[0];
	}
	h2fmi_multi_submit(fmi, q, buses);
	if (prepare)
		prepare(ctx);
	h2fmi_multi_wait(fmi, q, buses);
	if (buses == 2) {
		h2fmi_count_overlap(&q[0].time, &q[1].time);
		mutex_unlock(&q[1].b->lock);
	}
	mutex_unlock(&q[0].b->lock);
failed:
	for (i = 0; i < buses; i++)
		if ((ret || q[i].error) && !q[i].row_errors)
			for (row = 0; row < q[i].n; row++)
				q[i].page[row]->ret = ret ?: q[i].error;
}

static void h2fmi_run_one(struct h2fmi *fmi, struct h2fmi_batch *q)
{
	if (q->n && h2fmi_multi_program_enabled(q->b))
		h2fmi_run_queues(fmi, q, 1, NULL, NULL);
	else
		h2fmi_singles(fmi, q);
}

static void h2fmi_program_round(struct h2fmi *fmi, struct h2fmi_batch *q,
				void (*prepare)(void *), void *ctx)
{
	unsigned int single;
	struct h2fmi_bus_work w;

	if (!q[0].n || !q[1].n || !READ_ONCE(parallel_buses)) {
		h2fmi_run_one(fmi, &q[0]);
		h2fmi_run_one(fmi, &q[1]);
		return;
	}
	if ((q[0].n > 1 && q[1].n > 1) ||
	    (h2fmi_multi_program_enabled(q[0].b) && h2fmi_multi_program_enabled(q[1].b))) {
		h2fmi_run_queues(fmi, q, 2, prepare, ctx);
		return;
	}

	/* A one-row tail uses the existing single-page transaction. */
	single = q[0].n == 1 ? 0 : 1;
	if (fmi->wq) {
		w.fmi = fmi;
		w.bus = single;
		w.pages = q[single].page[0];
		w.n = 1;
		INIT_WORK_ONSTACK(&w.work, h2fmi_bus_work);
		queue_work(fmi->wq, &w.work);
	} else {
		h2fmi_singles(fmi, &q[single]);
	}
	h2fmi_run_one(fmi, &q[!single]);
	if (fmi->wq) {
		flush_work(&w.work);
		destroy_work_on_stack(&w.work);
	}
}

static void h2fmi_queue_pages(struct h2fmi *fmi, struct apple_ppn_program *pages,
			      unsigned int n, void (*prepare)(void *), void *ctx)
{
	unsigned int cursor[H2FMI_BUSES] = { };
	bool stopped[H2FMI_BUSES] = { };
	unsigned int bus, i;

	while (cursor[0] < n || cursor[1] < n) {
		struct h2fmi_batch q[H2FMI_BUSES] = { };

		for (bus = 0; bus < H2FMI_BUSES; bus++) {
			struct h2fmi_bus *b = &fmi->bus[bus];
			unsigned int depth = h2fmi_multi_program_enabled(b) ? b->queue_depth : 1;

			q[bus].fmi = fmi;
			q[bus].b = b;
			while (cursor[bus] < n && q[bus].n < depth) {
				struct apple_ppn_program *p = &pages[cursor[bus]++];

				if (p->bus != bus)
					continue;
				if (stopped[bus])
					p->ret = -ECANCELED;
				else
					q[bus].page[q[bus].n++] = p;
			}
		}
		h2fmi_program_round(fmi, q, prepare, ctx);
		prepare = NULL;
		for (bus = 0; bus < H2FMI_BUSES; bus++)
			for (i = 0; i < q[bus].n; i++)
				if (q[bus].page[i]->ret)
					stopped[bus] = true;
	}
}

/* K5b queues both buses. K5a remains the individual-program fallback. */
static int h2fmi_ppn_program_prepare(void *priv, struct apple_ppn_program *pages,
				     unsigned int n, void (*prepare)(void *), void *ctx)
{
	struct h2fmi *fmi = priv;
	ktime_t start = ktime_get();
	unsigned int i, on = 0;
	ulong us;
	int ret = 0;

	if (!pages || !n)
		return -EINVAL;
	for (i = 0; i < n; i++) {
		if (pages[i].bus >= H2FMI_BUSES)
			ret = -EINVAL;
		else
			on |= BIT(pages[i].bus);
		pages[i].ret = 0;
	}
	if (ret) {
		for (i = 0; i < n; i++)
			pages[i].ret = pages[i].bus >= H2FMI_BUSES ? ret : -ECANCELED;
		return ret;
	}
	if (h2fmi_multi_program_enabled(&fmi->bus[0]) || h2fmi_multi_program_enabled(&fmi->bus[1])) {
		h2fmi_queue_pages(fmi, pages, n, prepare, ctx);
	} else if (on == (BIT(0) | BIT(1)) && READ_ONCE(parallel_buses) && fmi->wq) {
		struct h2fmi_bus_work w = { .fmi = fmi, .pages = pages, .n = n, .bus = 1 };

		INIT_WORK_ONSTACK(&w.work, h2fmi_bus_work);
		queue_work(fmi->wq, &w.work);
		h2fmi_program_bus(fmi, pages, n, 0);
		flush_work(&w.work);
		destroy_work_on_stack(&w.work);
	} else {
		for (i = 0; i < n; i++) {
			if (ret) {
				pages[i].ret = -ECANCELED;
				continue;
			}
			pages[i].ret = h2fmi_program_page(fmi, &fmi->bus[pages[i].bus],
							  pages[i].cau, pages[i].block,
							  pages[i].page, pages[i].data,
							  pages[i].oob);
			ret = pages[i].ret;
		}
	}
	for (i = 0, ret = 0; i < n && !ret; i++)
		ret = pages[i].ret;
	us = ktime_us_delta(ktime_get(), start);
	spin_lock(&h2fmi_stats_lock);
	xfer_stripes++;
	xfer_stripe_pages += n;
	xfer_stripe_us += us;
	spin_unlock(&h2fmi_stats_lock);
	return ret;
}

static int h2fmi_ppn_program_pages(void *priv, struct apple_ppn_program *pages, unsigned int n)
{
	return h2fmi_ppn_program_prepare(priv, pages, n, NULL, NULL);
}

static void h2fmi_destroy_wq(void *wq)
{
	destroy_workqueue(wq);
}

/* SFTL skips its own blank check after an erase when this says so. */
static bool h2fmi_ppn_status_only(void *priv)
{
	return !READ_ONCE(verify);
}

static bool h2fmi_read_dma_init(struct h2fmi *fmi)
{
	struct device *dev = fmi->dev;
	unsigned int i, stream;

	for (i = 0; i < H2FMI_BUSES; i++) {
		struct h2fmi_bus *b = &fmi->bus[i];
		struct h2fmi_multi *m;

		if (!b->seq)
			return false;
		m = devm_kzalloc(dev, sizeof(*m), GFP_KERNEL);
		if (!m)
			return false;
		for (stream = 0; stream < 2; stream++) {
			m->desc[stream] = dmam_alloc_coherent(dev, 0x400, &m->desc_addr[stream],
							     GFP_KERNEL);
			if (!m->desc[stream])
				return false;
		}
		m->meta = dmam_alloc_coherent(dev, APPLE_PPN_READ_MAX_PER_BUS * H2FMI_PAGE_OOB,
					     &m->meta_addr, GFP_KERNEL);
		if (!m->meta)
			return false;
		b->multi = m;
	}
	return true;
}

static int h2fmi_register_sftl(struct h2fmi *fmi)
{
	const struct h2fmi_geometry *g = &fmi->bus[0].geometry;
	struct apple_ppn provider = {
		.dev = fmi->dev,
		.ops = &fmi->ppn_ops,
		.priv = fmi,
		.access = &fmi->access,
		.buses = H2FMI_BUSES,
		.caus = g->caus,
		.blocks = g->blocks,
		.pages = g->pages,
	};

	/* The recovery supports the measured 64 GB and 16 GB profiles. */
	if (!IS_ENABLED(CONFIG_MTD_APPLE_SFTL) ||
	    !((g->caus == 8 && g->blocks == 2088 && g->pages == 128 && g->slc_pages == 64) ||
	      (g->caus == 2 && g->blocks == 1064 && g->pages == 256 && g->slc_pages == 128) ||
	      (g->caus == 2 && g->blocks == 1056 && g->pages == 256 && g->slc_pages == 128)))
		return 0;
	fmi->ppn_ops.read_page = h2fmi_ppn_read;
	if (fmi->n42)
		fmi->wq = alloc_workqueue("h2fmi", WQ_MEM_RECLAIM | WQ_UNBOUND | WQ_HIGHPRI, 1);
	if (fmi->wq && devm_add_action_or_reset(fmi->dev, h2fmi_destroy_wq, fmi->wq))
		fmi->wq = NULL;
	if (fmi->wq && h2fmi_read_dma_init(fmi)) {
		fmi->ppn_ops.read_pages = h2fmi_ppn_read_pages;
		fmi->ppn_ops.read_pages_overlap = h2fmi_ppn_read_overlap;
		fmi->ppn_ops.read_scan_pages = h2fmi_ppn_read_scan_pages;
		fmi->ppn_ops.read_pages_enabled = h2fmi_multi_read_enabled;
	}
	/* A read-only provider has neither program nor erase: SFTL stays read-only. */
	if (fmi->read_only)
		goto publish;
	fmi->ppn_ops.program_page = h2fmi_ppn_program;
	if (fmi->n42) {
		fmi->ppn_ops.status_only = h2fmi_ppn_status_only;
		fmi->ppn_ops.program_pages = h2fmi_ppn_program_pages;
		fmi->ppn_ops.program_pages_prepare = h2fmi_ppn_program_prepare;
	}
	/*
	 * Erase follows the discovered geometry. SFTL verifies every erased
	 * block blank in both views and checks its accounting before reuse.
	 */
	if (h2fmi_erase_geometry_valid(g)) {
		fmi->ppn_ops.erase_block = h2fmi_ppn_erase;
		if (fmi->n42 && g->blocks == H2FMI_N42_BLOCKS && g->caus == 2)
			fmi->ppn_ops.erase_lanes = h2fmi_erase_lanes;
	} else
		dev_info(fmi->dev,
			 "PPN geometry %u CAUs x %u blocks x %u pages: erase disabled; reclamation stays off\n",
			 g->caus, g->blocks, g->pages);
publish:
	fmi->sftl = platform_device_register_data(fmi->dev, "apple-sftl",
						 PLATFORM_DEVID_AUTO,
						 &provider, sizeof(provider));
	if (IS_ERR(fmi->sftl))
		return PTR_ERR(fmi->sftl);
	return 0;
}

/*
 * Turn the PPN's status byte into what MTD expects back from _read_oob: a
 * count of corrected bitflips, or a negative errno.
 *
 * The package corrects its own data and will not say how much it had to
 * correct, only whether the page wants rewriting -- so "wants rewriting"
 * becomes one bitflip, which is bitflip_threshold, which is what makes
 * mtd_read_oob() hand the caller -EUCLEAN.  That is the signal UBI scrubs on.
 * An erased page is not an error; a retired block is.
 */
static int h2fmi_bitflips(struct mtd_info *mtd, u8 st)
{
	int ret = h2fmi_page_status(st);

	if (ret < 0)
		dev_err_ratelimited(mtd->dev.parent,
				    "%s: page status 0x%02x\n", mtd->name, st);
	return ret;
}

/*
 * The whole read path.  mtd_read() builds an mtd_oob_ops and comes through
 * here too, so this has to cope with an unaligned start, any length, and
 * either buffer on its own -- a driver may implement _read or _read_oob but
 * not both, and _read_oob is the one that can carry the metadata.
 */
static int h2fmi_mtd_read_oob(struct mtd_info *mtd, loff_t from,
			      struct mtd_oob_ops *ops)
{
	size_t oobavail = mtd_oobavail(mtd, ops);
	size_t len = ops->len, ooblen = ops->ooblen;
	u8 *datbuf = ops->datbuf, *oobbuf = ops->oobbuf;
	u32 ooboffs = ops->ooboffs;
	u8 oob[H2FMI_PAGE_OOB];
	int maxbitflips = 0;
	u8 *page = NULL;
	int ret = 0;

	ops->retlen = 0;
	ops->oobretlen = 0;
	if (!len && !ooblen)
		return 0;

	while (len || ooblen) {
		loff_t base = from & ~(loff_t)H2FMI_PAGE_MASK;
		u32 skip = (u32)(from - base);
		bool direct = false;
		u8 *dst = NULL;
		u8 st = 0;
		int bf;

		/* A whole aligned page -- which is every page of a large read,
		 * and so nearly all of them -- is split straight into the
		 * caller's buffer.  The bounce is only for a partial page, and
		 * is only allocated if one turns up. */
		if (len) {
			if (!skip && len >= H2FMI_PAGE_DATA) {
				dst = datbuf;
				direct = true;
			} else {
				if (!page) {
					page = kmalloc(H2FMI_PAGE_DATA, GFP_KERNEL);
					if (!page) {
						ret = -ENOMEM;
						break;
					}
				}
				dst = page;
			}
		}

		ret = h2fmi_read_page_at(mtd, base, dst, oob, &st);
		if (ret) {
			/* MEMREAD retries ECC errors. No bytes were returned, so
			 * report a terminal error instead of repeating this page.
			 */
			if (ret == -EBADMSG)
				ret = -EIO;
			break;
		}

		bf = h2fmi_bitflips(mtd, st);
		if (bf < 0) {
			mtd->ecc_stats.failed++;
			ret = -EIO;
			break;
		}
		mtd->ecc_stats.corrected += bf;
		maxbitflips = max(maxbitflips, bf);

		if (len) {
			size_t n = min_t(size_t, len, H2FMI_PAGE_DATA - skip);

			if (!direct)
				memcpy(datbuf, page + skip, n);
			datbuf += n;
			len -= n;
			ops->retlen += n;
		}
		if (ooblen) {
			size_t n = min_t(size_t, ooblen, oobavail - ooboffs);

			memcpy(oobbuf, oob + ooboffs, n);
			oobbuf += n;
			ooblen -= n;
			ops->oobretlen += n;
			ooboffs = 0;
		}

		from = base + H2FMI_PAGE_DATA;
		if (from >= mtd->size)
			break;
	}

	kfree(page);
	return ret ? ret : maxbitflips;
}

/*
 * A retired block answers 0x45 on every page, which is the PPN saying so
 * directly -- there is no marker to interpret and no table to keep.
 */
static int h2fmi_mtd_block_isbad(struct mtd_info *mtd, loff_t ofs)
{
	u8 st = 0;
	int ret;

	ofs &= ~(loff_t)(mtd->erasesize - 1);
	ret = h2fmi_read_page_at(mtd, ofs, NULL, NULL, &st);
	if (ret)
		return ret;
	if (st == PPN_ST_RETIRED)
		return 1;
	return h2fmi_page_status(st) < 0 ? -EIO : 0;
}

static int h2fmi_setup_mtd(struct h2fmi *fmi, int idx)
{
	struct mtd_info *mtd = &fmi->mtd[idx];
	struct h2fmi_die *die = &fmi->die[idx];
	const struct h2fmi_geometry *g = &fmi->bus[0].geometry;

	die->fmi = fmi;
	die->bus = idx / g->caus;
	die->cau = idx % g->caus;

	mtd->priv = die;
	mtd->dev.parent = fmi->dev;
	mtd->owner = THIS_MODULE;
	mtd->name = devm_kasprintf(fmi->dev, GFP_KERNEL, "apple-nand%d", idx);
	if (!mtd->name)
		return -ENOMEM;

	mtd->type = MTD_NANDFLASH;
	/* Page metadata is MTD OOB.  Pages are programmed whole, data and OOB
	 * together; there is no erase.  A read-only instance has no write
	 * method at all, so the MTD core answers every write with an error. */
	mtd->flags = (fmi->read_only || fmi->n42) ?
		     MTD_NO_ERASE : MTD_WRITEABLE | MTD_NO_ERASE;
	mtd->erasesize = g->pages * H2FMI_PAGE_DATA;
	mtd->size = (u64)g->blocks * mtd->erasesize;
	mtd->writesize = H2FMI_PAGE_DATA;
	mtd->writebufsize = H2FMI_PAGE_DATA;
	mtd->oobsize = H2FMI_PAGE_OOB;
	mtd->oobavail = H2FMI_PAGE_OOB;
	/* The package corrects its own data and never says by how much, only
	 * whether the page wants rewriting.  So: one notional bit of strength,
	 * a threshold of one, and _read_oob returns 1 for "wants rewriting" --
	 * which mtd_read_oob() then reports to the caller as -EUCLEAN.  With
	 * ecc_strength left at 0 the core treats the device as having no ECC
	 * and throws that signal away. */
	mtd->ecc_strength = 1;
	mtd->bitflip_threshold = 1;

	/* _read_oob only: add_mtd_device() rejects a driver that has both. */
	mtd->_read_oob = h2fmi_mtd_read_oob;
	if (!fmi->read_only && !fmi->n42)
		mtd->_write_oob = h2fmi_mtd_write_oob;
	mtd->_block_isbad = h2fmi_mtd_block_isbad;

	return mtd_device_register(mtd, NULL, 0);
}

/*
 * The PMGR gates listed in the node's clocks (S5L8950X: FMI0, FMI0-BCH,
 * FMI1, FMI1-BCH, FMI-DLL) are switched on before the first register
 * access: on the A6 a read of a gated block stalls the bus without an
 * abort.  Each gate's state as iBoot left it is logged.  A node without
 * clocks (P105) is unchanged: nothing is switched.
 *
 * They are never switched off again, not after a failed probe and not on
 * unbind: the ADT lists the same ids as power gates, so switching them off
 * would drop the DDR and DLL state iBoot trained, which only a reboot
 * restores, and would turn any later access into a bus stall.  The enable
 * count is kept, so clk_disable_unused leaves them alone too.
 */
static int h2fmi_clocks(struct h2fmi *fmi)
{
	int i, ret;

	fmi->nclks = devm_clk_bulk_get_all(fmi->dev, &fmi->clks);
	if (fmi->nclks < 0)
		return dev_err_probe(fmi->dev, fmi->nclks, "PMGR gates\n");
	if (!fmi->nclks)
		return 0;
	for (i = 0; i < fmi->nclks; i++)
		dev_info(fmi->dev, "PMGR gate %s was %s\n",
			 __clk_get_name(fmi->clks[i].clk),
			 __clk_is_enabled(fmi->clks[i].clk) ? "on" : "off");
	ret = clk_bulk_prepare_enable(fmi->nclks, fmi->clks);
	if (ret)
		return dev_err_probe(fmi->dev, ret, "enabling the PMGR gates\n");
	return 0;
}

/*
 * CDMA for page data: the node's seventh window and one <channel request>
 * pair per bus in "apple,dma-channels".  Anything missing leaves PIO.
 */
static void h2fmi_dma_init(struct platform_device *pdev, struct h2fmi *fmi)
{
	struct device *dev = &pdev->dev;
	struct resource *cdma, *res;
	u32 pair[2 * H2FMI_BUSES];
	int i;

	cdma = platform_get_resource(pdev, IORESOURCE_MEM, H2FMI_BUSES * 3);
	if (!cdma || of_property_read_u32_array(dev->of_node, "apple,dma-channels",
						pair, ARRAY_SIZE(pair))) {
		dev_info(dev, "no CDMA in the node: page data by PIO\n");
		return;
	}
	for (i = 0; i < H2FMI_BUSES; i++)
		if (!pair[2 * i] || pair[2 * i + 1] > 0x3f ||
		    CDMA_CH(pair[2 * i] + 1) > resource_size(cdma)) {
			dev_warn(dev, "bad apple,dma-channels: page data by PIO\n");
			return;
		}
	if (dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32)))
		return;
	/* devm_ioremap, not _resource: the engine serves other blocks too. */
	fmi->cdma = devm_ioremap(dev, cdma->start, resource_size(cdma));
	if (!fmi->cdma)
		return;
	for (i = 0; i < H2FMI_BUSES; i++) {
		struct h2fmi_bus *b = &fmi->bus[i];

		res = platform_get_resource(pdev, IORESOURCE_MEM, i * 3);
		b->fifo = res->start + FMI_DATA;
		b->dma_ch = pair[2 * i];
		b->dma_req = pair[2 * i + 1];
		b->cmds = dmam_alloc_coherent(dev, 4 * CDMA_CMD_SIZE, &b->cmds_bus,
					      GFP_KERNEL);
		if (!b->cmds) {
			fmi->bus[0].cmds = NULL;
			dev_warn(dev, "no CDMA command memory: page data by PIO\n");
			return;
		}
		dev_info(dev, "bus %d: CDMA channel %u, request %u, FIFO 0x%08x\n",
			 i, b->dma_ch, b->dma_req, b->fifo);
	}
	dev_info(dev, "CDMA channel clocks 0x%08x, dma=%u\n",
		 readl(fmi->cdma + CDMA_CLK_STATUS), dma);
}

static void h2fmi_seq_init(struct platform_device *pdev, struct h2fmi *fmi, unsigned int bus)
{
	struct h2fmi_bus *b = &fmi->bus[bus];
	struct resource *cdma = platform_get_resource(pdev, IORESOURCE_MEM, H2FMI_BUSES * 3);
	struct resource *base = platform_get_resource(pdev, IORESOURCE_MEM, bus * 3);
	struct device *dev = fmi->dev;

	if (!b->gate || b->sdr || !b->cmds ||
	    b->geometry.blocks != H2FMI_N42_BLOCKS || b->dma_ch != 5 + 2 * bus ||
	    b->dma_req != 2 * bus || CDMA_CH(b->dma_ch + 2) > resource_size(cdma))
		return;

	b->seq = devm_ioremap(dev, base->start + 0xc0000, 0x4000);
	if (!b->seq) {
		dev_warn(dev, "bus %u: sequencer mapping failed, using single pages\n", bus);
		return;
	}
	/* Keep the clock iBoot programmed. The N42 ADT identifies the FMI
	 * clock as 0x12a, arm-io/clock-frequencies[0x2a] = 256500000 Hz.
	 */
	b->seq_clock = readl(b->seq + SEQ_CLOCK) ?: 256500000;
	b->delay100 = SEQ_DELAY | ((b->seq_clock / 1000) * 100 / 1000000);
	b->delay60 = SEQ_DELAY | ((b->seq_clock / 1000) * 60 / 1000000);

	if (fmi->read_only || b->queue_depth < 2)
		return;
	b->queue = dmam_alloc_coherent(dev, sizeof(*b->queue), &b->queue_bus, GFP_KERNEL);
	if (!b->queue)
		goto fallback;
	b->tx_desc = dmam_alloc_coherent(dev, 0x400, &b->tx_desc_bus, GFP_KERNEL);
	if (!b->tx_desc)
		goto fallback;
	dev_info(dev, "bus %u: PPN program queue %u rows, sequencer clock %u Hz\n",
		 bus, b->queue_depth, b->seq_clock);
	return;
fallback:
	dev_warn(dev, "bus %u: multi-program allocation failed, using single pages\n", bus);
}

/*
 * The FMC interrupts (ADT: 33 for bus 0, 34 for bus 1), for irq_wait.  They
 * stay disabled except during an interrupt status wait.  Without them the
 * waits poll, as before.
 */
static void h2fmi_request_irqs(struct platform_device *pdev, struct h2fmi *fmi)
{
	int i, irq, ret;

	for (i = 0; i < H2FMI_BUSES; i++) {
		struct h2fmi_bus *b = &fmi->bus[i];

		unsigned int stream;

		for (stream = 0; b->seq && stream < 2; stream++) {
			struct h2fmi_dma_irq *line = &b->dma_irq[stream];

			irq = platform_get_irq_optional(pdev, 2 + i * 2 + stream);
			if (irq <= 0)
				continue;
			init_completion(&line->done);
			ret = devm_request_irq(&pdev->dev, irq, h2fmi_dma_irq, IRQF_NO_AUTOEN,
					       "h2fmi-cdma", line);
			if (!ret)
				line->irq = irq;
		}

		irq = platform_get_irq_optional(pdev, i);
		if (irq <= 0) {
			dev_warn(&pdev->dev, "bus %d: no interrupt (%d); status waits poll\n", i, irq);
			continue;
		}
		ret = devm_request_irq(&pdev->dev, irq, h2fmi_irq, IRQF_NO_AUTOEN,
				       i ? "h2fmi1" : "h2fmi0", b);
		if (ret) {
			dev_warn(&pdev->dev, "bus %d: interrupt %d not requested (%d); status waits poll\n",
				 i, irq, ret);
			continue;
		}
		b->irq = irq;
		dev_info(&pdev->dev, "bus %d: status waits on interrupt %d (irq_wait=%u)\n",
			 i, irq, irq_wait);
	}
}

static int h2fmi_probe(struct platform_device *pdev)
{
	const struct h2fmi_soc *soc;
	struct h2fmi *fmi;
	int i, ret;

	BUILD_BUG_ON(H2FMI_PAGE_DATA != (1 << H2FMI_PAGE_SHIFT));
	BUILD_BUG_ON(H2FMI_PAGE_RAW != 16448);

	soc = of_device_get_match_data(&pdev->dev);
	if (!soc)
		return -ENODEV;
	fmi = devm_kzalloc(&pdev->dev, sizeof(*fmi), GFP_KERNEL);
	if (!fmi)
		return -ENOMEM;
	fmi->dev = &pdev->dev;
	fmi->n42 = soc == &h2fmi_s5l8950x;
	/* Both guards hold from the first command on. */
	/* Only the N42 has a qualified A6 installation layout. */
	fmi->read_only = soc->read_only ||
		(fmi->n42 && !of_machine_is_compatible("apple,n42ap"));
	fmi->sdr_allowed = !soc->no_sdr_reset;
	/* Bounded 0x49 disturb tolerance on SanDisk N42 (read-only or Step-1 test). */
	fmi->clean_by_status = soc->clean_by_status &&
			       (fmi->read_only || IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_WRITE));
	apple_ppn_access_init(&fmi->access);

	ret = h2fmi_clocks(fmi);
	if (ret)
		return ret;

	/* Six regions, in the ADT's order: FMI, FMC, ECC for bus 0, then bus 1. */
	for (i = 0; i < H2FMI_BUSES; i++) {
		struct h2fmi_bus *b = &fmi->bus[i];

		b->fmi = devm_platform_ioremap_resource(pdev, i * 3 + 0);
		if (IS_ERR(b->fmi))
			return PTR_ERR(b->fmi);
		b->fmc = devm_platform_ioremap_resource(pdev, i * 3 + 1);
		if (IS_ERR(b->fmc))
			return PTR_ERR(b->fmc);
		b->ecc = devm_platform_ioremap_resource(pdev, i * 3 + 2);
		if (IS_ERR(b->ecc))
			return PTR_ERR(b->ecc);

		if (soc == &h2fmi_s5l8950x) {
			/* S5L8950X PMGR indices 0x32 (FMI0) and 0x34 (FMI1). */
			b->gate = devm_ioremap(&pdev->dev, 0x3f1010c8 + 8 * i, sizeof(u32));
			if (!b->gate)
				return -ENOMEM;
		}
		mutex_init(&b->lock);
		init_completion(&b->irq_done);
		b->page = devm_kzalloc(&pdev->dev, H2FMI_PAGE_RAW, GFP_KERNEL);
		if (!b->page)
			return -ENOMEM;

		/* iBoot read the NAND to boot and leaves the block clocked and
		 * in DDR.  Only gates named in the node are switched on (see
		 * h2fmi_clocks()).  If the interface is not in DDR, the packages
		 * are reset and run in SDR where the platform allows it. */
		dev_info(&pdev->dev, "bus %d: FMC_ON=0x%08x IF_CTRL=0x%08x\n",
			 i, readl(b->fmc + FMC_ON), readl(b->fmc + FMC_IF_CTRL));
	}

	h2fmi_dma_init(pdev, fmi);

	/* Without iBoot's DDR state, bring both packages up in SDR first. */
	if (readl(fmi->bus[0].fmc + FMC_ON) != FMC_ON_DDR ||
	    readl(fmi->bus[1].fmc + FMC_ON) != FMC_ON_DDR) {
		if (!fmi->sdr_allowed)
			return dev_err_probe(&pdev->dev, -ENODEV,
					     "interface not in DDR and no SDR reset allowed\n");
		mutex_lock(&fmi->bus[0].lock);
		mutex_lock_nested(&fmi->bus[1].lock, SINGLE_DEPTH_NESTING);
		ret = h2fmi_sdr_bringup(fmi, NULL);
		mutex_unlock(&fmi->bus[1].lock);
		mutex_unlock(&fmi->bus[0].lock);
		if (ret)
			return dev_err_probe(&pdev->dev, ret, "PPN SDR bring-up failed\n");
	}

	/* Query both packages before publishing any part of the inventory. */
	for (i = 0; i < H2FMI_BUSES; i++) {
		ret = h2fmi_read_geometry(fmi, &fmi->bus[i]);
		if (ret)
			return dev_err_probe(&pdev->dev, ret,
					     "bus %d: PPN discovery failed\n", i);
		if (i && memcmp(&fmi->bus[0].geometry, &fmi->bus[i].geometry,
				sizeof(fmi->bus[0].geometry)))
			return dev_err_probe(&pdev->dev, -EINVAL,
					     "PPN package geometries disagree\n");
	}
	if (!h2fmi_geometry_writable(&fmi->bus[0].geometry) ||
	    fmi->n42 != (fmi->bus[0].geometry.blocks == H2FMI_N42_BLOCKS))
		fmi->read_only = true;
	if (fmi->n42) {
		for (i = 0; i < H2FMI_BUSES; i++)
			h2fmi_seq_init(pdev, fmi, i);
		if (irq_wait)
			h2fmi_request_irqs(pdev, fmi);
	}
	fmi->ndies = H2FMI_BUSES * fmi->bus[0].geometry.caus;
	fmi->mtd = devm_kcalloc(&pdev->dev, fmi->ndies, sizeof(*fmi->mtd), GFP_KERNEL);
	fmi->die = devm_kcalloc(&pdev->dev, fmi->ndies, sizeof(*fmi->die), GFP_KERNEL);
	if (!fmi->mtd || !fmi->die)
		return -ENOMEM;

	for (i = 0; i < fmi->ndies; i++) {
		ret = h2fmi_setup_mtd(fmi, i);
		if (ret) {
			while (--i >= 0)
				mtd_device_unregister(&fmi->mtd[i]);
			return ret;
		}
	}

	ret = h2fmi_fault_init(&pdev->dev);
	if (!ret)
		ret = h2fmi_register_sftl(fmi);
	if (ret) {
		for (i = 0; i < fmi->ndies; i++)
			mtd_device_unregister(&fmi->mtd[i]);
		return ret;
	}

	platform_set_drvdata(pdev, fmi);
	dev_info(&pdev->dev, "%u CAUs, %u blocks of %u KiB each%s\n",
		 fmi->ndies, fmi->bus[0].geometry.blocks,
		 fmi->mtd[0].erasesize / 1024,
		 fmi->read_only ? ", read-only" : "");
	return 0;
}

static void h2fmi_remove(struct platform_device *pdev)
{
	struct h2fmi *fmi = platform_get_drvdata(pdev);
	int i;

	if (fmi->sftl)
		platform_device_unregister(fmi->sftl);
	for (i = 0; i < fmi->ndies; i++)
		mtd_device_unregister(&fmi->mtd[i]);
}

static const struct of_device_id h2fmi_of_match[] = {
	{ .compatible = "apple,s5l8940x-fmi", .data = &h2fmi_s5l8940x },
	/* No fallback to s5l8940x-fmi in the DT: an older driver would bind it writable. */
	{ .compatible = "apple,s5l8950x-fmi", .data = &h2fmi_s5l8950x },
	{ }
};
MODULE_DEVICE_TABLE(of, h2fmi_of_match);

static struct platform_driver h2fmi_driver = {
	.probe = h2fmi_probe,
	.remove = h2fmi_remove,
	.driver = {
		.name = "apple-h2fmi",
		.of_match_table = h2fmi_of_match,
	},
};
module_platform_driver(h2fmi_driver);

MODULE_DESCRIPTION("Apple S5L H2FMI / Hynix PPN NAND");
MODULE_LICENSE("GPL");
