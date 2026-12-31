// SPDX-License-Identifier: GPL-2.0-only
/*
 * apple-h2fmi-ro: access to the S5L8945X (A5X) H2FMI and its PPN NAND
 * packages, as measured on a 32 GB iPad3,3: read-only as MTDs, and for the
 * SFTL also program and erase where a package's sequences are measured.
 *
 * Derived from OrchardLinux/linux armv7 drivers/mtd/devices/mtd-apple-h2fmi.c
 * (register use and command sequences from iBEC by way of Orchard and Project
 * Cascadia), cut down to the read sequences and generalised to any CE and any
 * page size.
 *
 * At probe it brings the bus up (SDR, unless iBoot left it in DDR), checks
 * every package the CE bitmap lists against the iPad3,3 geometry measured on
 * 2026-12-02, and registers 16 READ-ONLY MTDs: j2a-lane0..7 (normal view, 256
 * pages a block) and j2a-lane0..7-slc (SLC view, 128 pages a block), 8192
 * data + 32 OOB bytes a page. They have no write or erase method and no
 * MTD_WRITEABLE flag, so the MTD core answers every write with -EROFS. With
 * CONFIG_MTD_APPLE_SFTL it also registers a page provider for Orchard's SFTL.
 * A package geometry whose program and erase sequences are measured (struct
 * ro_geom, mutable) also gets program_page and erase_block; the others get
 * read_page only, so their disk is read-only. A package with any other
 * geometry (another capacity) is left alone after its parameter page, and
 * nothing is registered.
 *
 * What it can NOT do, by construction:
 *   - program or erase outside the SFTL provider: 8A / 17 and 6A D7 are
 *     refused unless issued by ro_lane_program() and ro_lane_erase(), which
 *     the MTDs cannot reach. Which blocks the SFTL may change is its
 *     decision, from the medium's own tables;
 *   - set feature: EF is refused unless issued by sdr_set_power(), which only
 *     writes feature 0x180 = 2 (the volatile interface power state).
 * Addressing a CE that the device tree does not list (apple,ce-bitmap) is
 * refused, because on the P105 that wedges the FMC.
 */

#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/cpumask.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/hrtimer.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/mm.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mtd/mtd.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/sched.h>
#include <linux/sched/mm.h>
#include <linux/slab.h>
#include <linux/smp.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#define RO_BUSES		2
#define RO_RESULT_MAX		16448
#define RO_PARAMS_SIZE		512
#define RO_SDR_SECTOR		1028
#define RO_ID_SIZE		8
#define RO_GATES		4

#define FMI_CONFIG		0x00
#define FMI_CONTROL		0x04
#define FMI_STATUS		0x0c
#define FMI_INTEN		0x10
#define FMI_DATA		0x14
#define FMI_DMA_STATUS		0x1c
#define FMI_PIO_CONFIG		0x34

#define FMC_ON			0x00
#define FMC_IF_CTRL		0x08
#define FMC_CE_CTRL		0x0c
#define FMC_RW_CTRL		0x10
#define FMC_CMD			0x14
#define FMC_ADDR0		0x18
#define FMC_ADDR1		0x1c
#define FMC_ADDRNUM		0x20
#define FMC_DATANUM		0x24
#define FMC_INTMASK		0x40
#define FMC_STATUS		0x44
#define FMC_NAND_STATUS		0x48
#define FMC_STATUS_MASK		0x4c

#define ECC_INIT		0x14
#define FMI_ALL_EVENTS		0x10f
#define FMI_POLL_DONE		BIT(8)
#define FMI_CTRL_SDR_RX		BIT(13)
#define FMC_ON_SDR		1
#define FMC_ON_DDR		5

#define IF_CTRL_LOW_POWER	0xffff
#define IF_CTRL_SDR		0x23210
#define FEATURE_POWER		0x0180
#define POWER_ASYNC		2

#define PPN_ST_GOOD		0x40
#define PPN_ST_REFRESH		0x42
#define PPN_ST_ERASED		0x49

/*
 * S5L8945X CDMA engine (cdma-version 4, shared with audio at 0x37000000).
 * Channels 5/6 (FMI0 data/meta) and 7/8 (FMI1 data/meta) are independent of
 * audio's channels 31/32. Version 4 uses attribute nibble 0x2 for CSR, TX,
 * and RX commands and does not set DCR bit 7 (version 5 only).
 */
#define CDMA_CLK_ON		0x00
#define CDMA_CLK_OFF		0x08
#define CDMA_CLK_STATUS		0x10
#define CDMA_CH(ch)		(0x1000 * (ch))
#define CDMA_CSR		0x00
#define CDMA_DCR		0x04
#define CDMA_DAR		0x08
#define CDMA_DBR		0x0c
#define CDMA_MAR		0x10
#define CDMA_CAR		0x14
#define CDMA_ERR		0x18

#define CDMA_CSR_RUN		BIT(0)
#define CDMA_CSR_ABORT		BIT(1)
#define CDMA_CSR_HALT_IE	BIT(3)
#define CDMA_CSR_STATE		(BIT(16) | BIT(17))
#define CDMA_CSR_RUNNING	BIT(16)
#define CDMA_CSR_ERROR		BIT(18)
#define CDMA_CSR_HALTED		BIT(19)
#define CDMA_CSR_CMD_IRQ	BIT(20)
#define CDMA_CSR_CLEAR		(BIT(18) | BIT(19) | BIT(20))

#define CDMA_ATTR_V4		0x2u
#define CDMA_CSR_START		((CDMA_ATTR_V4 << 24) | CDMA_CSR_CLEAR | \
				 CDMA_CSR_HALT_IE | CDMA_CSR_RUN)
#define CDMA_DCR_TX		BIT(1)
#define CDMA_CMD_MEM		0x3u
#define CDMA_CMD_LAST		BIT(8)
#define CDMA_CMD_SIZE		32
#define CDMA_CMD_BYTES		(4 * CDMA_CMD_SIZE)
#define CDMA_SEGMENT_MAX	0x1000000

#define J2A_RAW			8224
#define J2A_CHUNKS		2
#define J2A_CHUNK_LO		1024
#define J2A_CHUNK_META		16
#define J2A_CHUNK_RAW		4112
#define J2A_DATA		8192
#define J2A_OOB			32
#define J2A_DMA_SECTOR		1024
#define J2A_DMA_BODY		J2A_DATA
#define J2A_DMA_TAIL		(J2A_RAW - J2A_DMA_BODY)
#define RO_DMA_VERIFY		64
#define RO_FMISS_VERIFY		8

/* S5L8945X FMISS hardware sequencer (iBEC.j2a 0xbff0a580). */
#define CDMA_CHAIN_ROWS		255
#define RO_FMISS_DESC_BYTES	((CDMA_CHAIN_ROWS + 1) * CDMA_CMD_SIZE)
#define SEQ_DEPTH		32
#define RO_DMA_RUN_MAX		(4U * J2A_DATA)
#define SEQ_CMD			0x00
#define SEQ_CMD_LEVEL		0x04
#define SEQ_ARG			0x14
#define SEQ_ARG_LEVEL		0x18
#define SEQ_EVENT		0x20
#define SEQ_CLOCK		0x2c
#define SEQ_RESULT		0x30
#define SEQ_RESULT_LEVEL	0x34
#define SEQ_RAM			0x1000
#define SEQ_SELECT		0x09000000
#define SEQ_DATA		0x0b000000
#define SEQ_DELAY		0x0e000000
#define RO_SEQ_SLEEP_US		40U
#define RO_DMA_IRQ_WAIT_MS	50U
#define RO_FMISS_MAX_PAGES	128
#define RO_DMA_FIRST_ROWS	6U
#define RO_DMA_WINDOW		16U

static_assert(RO_DMA_FIRST_ROWS >= 1 && RO_DMA_FIRST_ROWS <= RO_FMISS_MAX_PAGES);
static_assert(RO_DMA_WINDOW >= 1 && RO_DMA_WINDOW < RO_FMISS_MAX_PAGES);
static_assert(RO_SEQ_SLEEP_US > 0);
static_assert(J2A_DATA / J2A_CHUNKS == 4096);
static_assert(RO_DMA_RUN_MAX <= U16_MAX);
static_assert(RO_DMA_RUN_MAX <= CDMA_SEGMENT_MAX);
static_assert(J2A_DATA == 1 << 13 && J2A_RAW % RO_SDR_SECTOR == 0);

/* The only NAND command sequences this driver can put on the bus. */
static const u8 ro_ops[][2] = {
	{ 0x92, 0x97 },		/* PPN device parameters */
	{ 0x77, 0x7d },		/* PPN operation status */
	{ 0x77, 0x00 },		/* PPN end of operation */
	{ 0x7a, 0x00 },		/* PPN data out */
	{ 0x0a, 0x37 },		/* PPN page read */
	{ 0xee, 0xe7 },		/* PPN get feature */
	{ 0x90, 0x00 },		/* read ID (SDR bring-up) */
	{ 0xff, 0x00 },		/* NAND reset (SDR bring-up) */
	{ 0xef, 0x00 },		/* set feature: only via sdr_set_power() */
	{ 0xe7, 0x00 },		/* set feature confirm */
	{ 0x8a, 0x00 },		/* PPN program: only via ro_lane_program() */
	{ 0x17, 0x00 },		/* PPN program confirm */
	{ 0x6a, 0xd7 },		/* PPN block erase: only via ro_lane_erase() */
	{ 0x79, 0x00 },		/* PPN mutation status */
};

enum ro_mode { RO_UNKNOWN, RO_NONE, RO_DDR, RO_SDR };

struct ro_dma_irq {
	int irq;
	atomic_t armed;
	struct completion done;
};

struct ro_multi {
	__le32 *desc[2];
	dma_addr_t desc_addr[2], meta_addr;
	u8 *meta;
	dma_addr_t data_addr[2 * RO_FMISS_MAX_PAGES];
	u16 data_len[2 * RO_FMISS_MAX_PAGES];
	bool data_is_discard[2 * RO_FMISS_MAX_PAGES];
	u16 list_end[RO_FMISS_MAX_PAGES];	/* exclusive segment ends */
	u32 row[RO_FMISS_MAX_PAGES];
	u8 ce[RO_FMISS_MAX_PAGES];
	bool last_for_ce[RO_FMISS_MAX_PAGES];
};

struct ro_bus {
	void __iomem *fmi, *fmc, *ecc, *seq;
	enum ro_mode mode;
	u32 if_ctrl;		/* SDR timing */
	struct mutex lock;
	u8 *raw;		/* J2A_RAW per-bus scratch buffer */
	__le32 *cmds;		/* CDMA command list; NULL: PIO only */
	dma_addr_t cmds_bus;
	u32 fifo;		/* bus address of FMI_DATA */
	u32 dma_ch, dma_req;
	unsigned long dma_off;	/* bit 0: CDMA off, bit 1: FMISS off */
	u8 *verify;		/* page read by CDMA while checked vs PIO */
	u8 *fmiss_data;		/* J2A_DATA scratch for FMISS PIO cross-check */
	u8 *fmiss_oob;		/* J2A_OOB scratch for FMISS PIO cross-check */
	unsigned int verify_left;
	unsigned int fmiss_verify_left;
	struct ro_dma_irq dma_irq[2];
	struct ro_multi *multi;
	void *discard_buf;	/* coherent write-only sink for missing direct chunks */
	dma_addr_t discard_dma;
	u32 seq_clock, delay100, delay60;
	bool seq_loaded;
	bool set_power_ok;
	bool program_ok;
	bool erase_ok;
};

struct ro_geom {
	u32 caus;
	u32 cau_bits;
	u32 blocks;
	u32 block_bits;
	u32 pages;
	u32 slc_pages;
	u32 page_bits;
	u32 lanes;
	u8 row_bytes;
	u8 full_bytes;
	bool mutable;		/* program and erase sequences are measured */
	bool clean_by_status;	/* status 49 means erased (ro_clean_by_status()) */
};

struct apple_ppn_read;
struct ro;
struct ro_bus;

struct ro_fmiss_job {
	struct work_struct work;
	struct ro *ro;
	struct ro_bus *b;
	unsigned int bus;
	struct apple_ppn_read *rows[RO_FMISS_MAX_PAGES];
	unsigned int n, segments, next_dma, cmd_level, arg_level, results;
	/* Map cursors count 4 KiB chunks. Retirement cursors count segments. */
	unsigned int mapped, map_end, retired, unmapped;
	/* Complete windows in list_end[], including any queued ahead by SEQ. */
	unsigned int prepared, submitted;
	unsigned int run_max;
	int map_error;
	unsigned long deadline;
	u8 ce_mask;
	bool active[2];
	int ret;
};

struct ro {
	struct device *dev;
	struct ro_bus bus[RO_BUSES];
	void __iomem *ps;	/* four PMGR power-state registers */
	void __iomem *cdma;	/* CDMA engine; NULL: PIO only */
	resource_size_t cdma_size;
	u32 ce_bitmap;
	const struct ro_geom *geom;
	atomic_t failed;
	atomic_t clean_logged;
	struct mutex lock;	/* protects init/ro->res */
	struct mutex fmiss_lock;
	struct ro_fmiss_job fmiss_jobs[RO_BUSES];
	struct workqueue_struct *wq;
	u8 *res;
	size_t res_len;
};

static int ro_wait(struct ro *ro, void __iomem *base, u32 off, u32 mask, u32 want)
{
	u32 v;
	int ret = readl_poll_timeout(base + off, v, (v & mask) == want, 0, 100000);

	if (ret) {
		dev_err(ro->dev, "timeout: reg +0x%x = 0x%08x, wanted 0x%x/0x%x\n",
			off, v, mask, want);
		return ret;
	}
	writel(want, base + off);
	return 0;
}

static int ro_cmd_write(struct ro *ro, struct ro_bus *b, u8 op, u8 op2)
{
	int i;

	if (op == 0xef && !b->set_power_ok)
		goto refuse;
	if ((op == 0x8a || op == 0x17) && !b->program_ok)
		goto refuse;
	if (op == 0x6a && !b->erase_ok)
		goto refuse;
	if (op == 0x79 && !b->program_ok && !b->erase_ok)
		goto refuse;
	for (i = 0; i < ARRAY_SIZE(ro_ops); i++)
		if (ro_ops[i][0] == op && ro_ops[i][1] == op2) {
			writel(op | op2 << 8, b->fmc + FMC_CMD);
			return 0;
		}
refuse:
	dev_err(ro->dev, "refusing NAND opcodes %02x %02x\n", op, op2);
	return -EPERM;
}

static void ro_clear_irqs(struct ro_bus *b)
{
	writel(0, b->fmc + FMC_INTMASK);
	writel(0, b->fmi + FMI_INTEN);
	writel(0x31ffff, b->fmc + FMC_STATUS);
	writel(0xf, b->fmi + FMI_STATUS);
}

static int ro_cmd1(struct ro *ro, struct ro_bus *b, u8 op)
{
	int ret = ro_cmd_write(ro, b, op, 0);

	if (ret)
		return ret;
	writel(1, b->fmc + FMC_RW_CTRL);
	return ro_wait(ro, b->fmc, FMC_STATUS, 1, 1);
}

static int ro_cmd_addr_cmd(struct ro *ro, struct ro_bus *b, u8 op, u8 op2,
			   u32 addr, int naddr)
{
	int ret;

	if (naddr < 1 || naddr > 4)
		return -EINVAL;
	ret = ro_cmd_write(ro, b, op, op2);
	if (ret)
		return ret;
	writel(addr, b->fmc + FMC_ADDR0);
	writel((naddr + 7) & 7, b->fmc + FMC_ADDRNUM);
	writel(0xb, b->fmc + FMC_RW_CTRL);
	return ro_wait(ro, b->fmc, FMC_STATUS, 0xb, 0xb);
}

static int ro_cmd_addr(struct ro *ro, struct ro_bus *b, u8 op, u32 addr, int naddr)
{
	int ret = ro_cmd_write(ro, b, op, 0);

	if (ret)
		return ret;
	writel(addr, b->fmc + FMC_ADDR0);
	writel((naddr + 7) & 7, b->fmc + FMC_ADDRNUM);
	writel(9, b->fmc + FMC_RW_CTRL);
	return ro_wait(ro, b->fmc, FMC_STATUS, 9, 9);
}

/* ---- DDR, as iBoot left it ---- */

static int ro_ddr_poll(struct ro *ro, struct ro_bus *b, u8 *st)
{
	u32 v;
	int ret;

	ro_clear_irqs(b);
	writel(0x100, b->fmi + FMI_INTEN);
	writel(readl(b->fmc + FMC_IF_CTRL) & ~0x100000u, b->fmc + FMC_IF_CTRL);
	writel(0x4040, b->fmc + FMC_STATUS_MASK);
	writel(0, b->fmc + FMC_DATANUM);
	writel(0x20, b->fmc + FMC_INTMASK);
	writel(0x50, b->fmc + FMC_RW_CTRL);
	ret = readl_poll_timeout(b->fmc + FMC_STATUS, v, v & 0x20, 0, 2000000);
	if (ret)
		dev_err(ro->dev, "status timeout: FMC+0x44 0x%08x FMI+0xc 0x%08x byte 0x%02x\n",
			v, readl(b->fmi + FMI_STATUS), (u8)readl(b->fmc + FMC_NAND_STATUS));
	else
		*st = readl(b->fmc + FMC_NAND_STATUS);
	writel(0, b->fmc + FMC_RW_CTRL);
	ro_clear_irqs(b);
	return ret;
}

static int ro_ddr_status(struct ro *ro, struct ro_bus *b, u8 *st)
{
	int ret = ro_cmd_write(ro, b, 0x77, 0x7d);

	if (ret)
		return ret;
	writel(3, b->fmc + FMC_RW_CTRL);
	ret = ro_wait(ro, b->fmc, FMC_STATUS, 3, 3);
	return ret ? ret : ro_ddr_poll(ro, b, st);
}

static int ro_pio_read(struct ro *ro, struct ro_bus *b, u8 *dst, u32 bytes)
{
	u32 v, i;
	int ret = readl_poll_timeout(b->fmi + FMI_DMA_STATUS, v, v & 0x18, 0, 100000);

	if (ret) {
		dev_err(ro->dev, "PIO timeout: FMI+0x1c = 0x%08x\n", v);
		return ret;
	}
	if (IS_ALIGNED((unsigned long)dst, 4)) {
		readsl(b->fmi + FMI_DATA, dst, bytes >> 2);
	} else {
		for (i = 0; i < bytes; i += 4)
			put_unaligned_le32(readl_relaxed(b->fmi + FMI_DATA), dst + i);
	}
	/* Order MMIO FIFO reads before caller accesses dst/buf. */
	rmb();
	return 0;
}

static void ro_cdma_clock(struct ro *ro, unsigned int channel, bool on)
{
	writel(BIT(channel % 32),
	       ro->cdma + (on ? CDMA_CLK_ON : CDMA_CLK_OFF) + 4 * (channel / 32));
}

static int ro_cdma_cancel(struct ro *ro, unsigned int channel)
{
	void __iomem *ch = ro->cdma + CDMA_CH(channel);
	u32 v;
	int ret = 0;

	ro_cdma_clock(ro, channel, true);
	if ((readl(ch + CDMA_CSR) & CDMA_CSR_STATE) == CDMA_CSR_RUNNING) {
		writel(CDMA_CSR_ABORT, ch + CDMA_CSR);
		ret = readl_poll_timeout(ch + CDMA_CSR, v,
					 (v & CDMA_CSR_STATE) != CDMA_CSR_RUNNING,
					 0, 10000);
		if (ret)
			dev_err(ro->dev, "CDMA channel %u did not stop: CSR %08x\n",
				channel, v);
	}
	ro_cdma_clock(ro, channel, false);
	return ret;
}

static int ro_cdma_dcr(u32 req, u32 burst, bool tx, u32 *dcr)
{
	u32 v = 0x08;	/* 32-bit word transfers */

	if (req > 0x3f)
		return -EINVAL;
	switch (burst) {
	case 1:
		break;
	case 32:
		v |= 0x50;
		break;
	default:
		return -EINVAL;
	}
	*dcr = (req << 16) | v | (tx ? CDMA_DCR_TX : 0);
	return 0;
}

static int ro_fmi_data_size(u32 bytes, u32 *reg)
{
	if (!bytes || (bytes & 3))
		return -EINVAL;
	if (bytes < J2A_DMA_SECTOR) {
		*reg = (bytes << 8) | 1;
		return 0;
	}
	if (bytes % J2A_DMA_SECTOR || bytes / J2A_DMA_SECTOR > 0xff)
		return -EINVAL;
	*reg = (J2A_DMA_SECTOR << 8) | (bytes / J2A_DMA_SECTOR);
	return 0;
}

static int ro_dma_run(struct ro *ro, struct ro_bus *b, dma_addr_t addr,
		      u32 len, bool tx, u32 config, u32 burst)
{
	void __iomem *ch = ro->cdma + CDMA_CH(b->dma_ch);
	u32 dcr, size, csr = 0;
	int ret;

	if (!len || len > CDMA_SEGMENT_MAX)
		return -EAGAIN;
	ret = ro_cdma_dcr(b->dma_req, burst, tx, &dcr);
	if (!ret)
		ret = ro_fmi_data_size(len, &size);
	if (ret)
		return -EAGAIN;

	b->cmds[0] = cpu_to_le32(b->cmds_bus + CDMA_CMD_SIZE);
	b->cmds[1] = cpu_to_le32((CDMA_ATTR_V4 << 24) | CDMA_CMD_LAST | CDMA_CMD_MEM);
	b->cmds[2] = cpu_to_le32(addr);
	b->cmds[3] = cpu_to_le32(len);
	b->cmds[8] = cpu_to_le32(b->cmds_bus + 2 * CDMA_CMD_SIZE);
	b->cmds[9] = 0;

	ro_cdma_clock(ro, b->dma_ch, true);
	writel(CDMA_CSR_ABORT, ch + CDMA_CSR);
	writel(dcr, ch + CDMA_DCR);
	writel(b->fifo, ch + CDMA_DAR);
	writel(len, ch + CDMA_DBR);
	/* Publish CDMA descriptor list before arming channel CAR/CSR. */
	dma_wmb();
	writel(b->cmds_bus, ch + CDMA_CAR);
	writel(CDMA_CSR_START, ch + CDMA_CSR);

	writel(FMI_ALL_EVENTS, b->fmi + FMI_STATUS);
	writel(config, b->fmi + FMI_CONFIG);
	writel(size, b->fmi + FMI_PIO_CONFIG);
	writel(tx ? 5 : (b->mode == RO_SDR ? (3 | FMI_CTRL_SDR_RX) : 3),
	       b->fmi + FMI_CONTROL);
	ret = ro_wait(ro, b->fmi, FMI_STATUS, 2, 2);
	if (!ret)
		ret = readl_poll_timeout(ch + CDMA_CSR, csr,
					 csr & (CDMA_CSR_ERROR | CDMA_CSR_HALTED),
					 0, 2000000);
	if (!ret && ((csr & CDMA_CSR_ERROR) || readl(ch + CDMA_DBR)))
		ret = -EIO;
	if (ret) {
		dev_err(ro->dev,
			"CDMA ch %u %s %u B failed (%d): CSR %08x DCR %08x DBR %08x MAR %08x CAR %08x ERR %08x, FMI st %08x fifo %08x\n",
			b->dma_ch, tx ? "to FMI" : "from FMI", len, ret,
			readl(ch + CDMA_CSR), readl(ch + CDMA_DCR),
			readl(ch + CDMA_DBR), readl(ch + CDMA_MAR),
			readl(ch + CDMA_CAR), readl(ch + CDMA_ERR),
			readl(b->fmi + FMI_STATUS), readl(b->fmi + FMI_DMA_STATUS));
		if (!ro_cdma_cancel(ro, b->dma_ch))
			return -EAGAIN;
		set_bit(0, &b->dma_off);
		set_bit(1, &b->dma_off);
		return -EIO;
	}
	writel(CDMA_CSR_HALTED, ch + CDMA_CSR);
	ro_cdma_clock(ro, b->dma_ch, false);
	return 0;
}

static bool ro_dma_on(struct ro *ro, struct ro_bus *b)
{
	return b->cmds && !test_bit(0, &b->dma_off);
}

static bool ro_dma_ok(struct ro *ro, struct ro_bus *b, const u8 *buf, u32 len)
{
	return ro_dma_on(ro, b) && len == J2A_RAW &&
	       virt_addr_valid(buf) && virt_addr_valid(buf + len - 1);
}

static void ro_dma_disable(struct ro *ro, struct ro_bus *b, u32 row, const char *why)
{
	if (!test_and_set_bit(0, &b->dma_off))
		dev_warn(ro->dev, "bus %u row %06x: %s; page data by PIO until reboot\n",
			 (unsigned int)(b - ro->bus), row, why);
}

/*
 * Two-run raw page read matching iBEC.j2a (0xbff06562):
 *   1. 8192 B (8 x 1024 B sectors), FMI_CONFIG=5, CDMA burst=32
 *   2. 32 B tail, FMI_CONFIG=0, CDMA burst=1
 */
static int ro_dma_page_in(struct ro *ro, struct ro_bus *b, u8 *buf)
{
	dma_addr_t addr;
	int ret;

	addr = dma_map_single(ro->dev, buf, J2A_RAW, DMA_FROM_DEVICE);
	if (dma_mapping_error(ro->dev, addr))
		return -EAGAIN;
	ret = ro_dma_run(ro, b, addr, J2A_DMA_BODY, false, 5, 32);
	if (!ret)
		ret = ro_dma_run(ro, b, addr + J2A_DMA_BODY, J2A_DMA_TAIL,
				 false, 0, 1);
	if (ret != -EIO)
		dma_unmap_single(ro->dev, addr, J2A_RAW, DMA_FROM_DEVICE);
	return ret;
}

static int ro_ddr_data_out(struct ro *ro, struct ro_bus *b, u8 *buf, u32 len,
			   bool by_dma)
{
	u32 off;
	int ret = ro_cmd1(ro, b, 0x7a);

	if (ret)
		return ret;
	if (by_dma && ro_dma_ok(ro, b, buf, len))
		return ro_dma_page_in(ro, b, buf);

	for (off = 0; !ret && off < len; ) {
		u32 n = min_t(u32, len - off, 0x400);
		u32 nw = n < 4 ? 4 : n & ~3u;

		writel(5, b->fmi + FMI_CONFIG);
		writel((nw << 8 & 0x7fc00) | 1, b->fmi + FMI_PIO_CONFIG);
		writel(3, b->fmi + FMI_CONTROL);
		ret = ro_pio_read(ro, b, buf + off, nw);
		off += nw;
	}
	return ret;
}

/* One read-type transaction in inherited DDR: command + address, status,
 * data out when the status allows it, end of operation, and the FMC put back
 * exactly as found. */
static int ro_ddr_get(struct ro *ro, struct ro_bus *b, unsigned int ce, u8 op, u8 op2,
		      u32 addr, int naddr, u8 *buf, u32 len, bool page, u8 *st,
		      bool by_dma)
{
	u32 on = readl(b->fmc + FMC_ON), if_ctrl = readl(b->fmc + FMC_IF_CTRL);
	int ret, end_ret;

	*st = 0;
	if (on != FMC_ON_DDR)
		return -EIO;
	writel(1u << ce, b->fmc + FMC_CE_CTRL);
	ro_clear_irqs(b);
	ret = ro_cmd_addr_cmd(ro, b, op, op2, addr, naddr);
	if (!ret)
		ret = ro_ddr_status(ro, b, st);
	if (!ret && (*st == PPN_ST_GOOD ||
		     (page && (*st == PPN_ST_ERASED || *st == PPN_ST_REFRESH))))
		ret = ro_ddr_data_out(ro, b, buf, len, by_dma && page);
	writel(6, b->fmi + FMI_CONTROL);
	end_ret = ro_cmd1(ro, b, 0x77);
	writel(0, b->fmc + FMC_CE_CTRL);
	writel(6, b->fmi + FMI_CONTROL);
	writel(on, b->fmc + FMC_ON);
	writel(if_ctrl, b->fmc + FMC_IF_CTRL);
	if (!ret || (ret == -EAGAIN && end_ret))
		return end_ret;
	return ret;
}

/* ---- SDR, after this driver's own bring-up ---- */

static void ro_sdr_reset(struct ro_bus *b)
{
	writel(6, b->fmi + FMI_CONTROL);
	writel(FMC_ON_SDR, b->fmc + FMC_ON);
	writel(b->if_ctrl, b->fmc + FMC_IF_CTRL);
}

static void ro_sdr_clear(struct ro_bus *b)
{
	writel(0, b->fmc + FMC_INTMASK);
	writel(0, b->fmi + FMI_INTEN);
	writel(0x31ffff, b->fmc + FMC_STATUS);
	writel(FMI_ALL_EVENTS, b->fmi + FMI_STATUS);
}

static int ro_sdr_poll(struct ro *ro, struct ro_bus *b, u8 *st)
{
	ktime_t end = ktime_add_us(ktime_get(), 2000000);

	ro_sdr_clear(b);
	writel(b->if_ctrl & ~0x100000u, b->fmc + FMC_IF_CTRL);
	writel(0x4040, b->fmc + FMC_STATUS_MASK);
	writel(0, b->fmc + FMC_DATANUM);
	writel(0x20, b->fmc + FMC_INTMASK);
	writel(0x50, b->fmc + FMC_RW_CTRL);
	while (!(readl(b->fmi + FMI_STATUS) & FMI_POLL_DONE)) {
		if (ktime_after(ktime_get(), end)) {
			writel(0, b->fmc + FMC_RW_CTRL);
			writel(b->if_ctrl, b->fmc + FMC_IF_CTRL);
			dev_err(ro->dev, "SDR status timeout\n");
			return -ETIMEDOUT;
		}
		cpu_relax();
	}
	*st = readl(b->fmc + FMC_NAND_STATUS);
	writel(FMI_POLL_DONE, b->fmi + FMI_STATUS);
	writel(0, b->fmc + FMC_RW_CTRL);
	writel(b->if_ctrl, b->fmc + FMC_IF_CTRL);
	return 0;
}

static int ro_sdr_status(struct ro *ro, struct ro_bus *b, u8 *st)
{
	int ret = ro_cmd_write(ro, b, 0x77, 0x7d);

	if (ret)
		return ret;
	writel(3, b->fmc + FMC_RW_CTRL);
	ret = ro_wait(ro, b->fmc, FMC_STATUS, 3, 3);
	return ret ? ret : ro_sdr_poll(ro, b, st);
}

static int ro_sdr_fifo(struct ro *ro, struct ro_bus *b)
{
	u32 v;
	int ret = readl_poll_timeout(b->fmi + FMI_DMA_STATUS, v, v & 0x18, 0, 100000);

	if (ret)
		dev_err(ro->dev, "SDR PIO timeout: FMI+0x1c = 0x%08x\n", v);
	return ret;
}

/* Page data in units of four 1028-byte sectors, receive only. */
static int ro_sdr_receive(struct ro *ro, struct ro_bus *b, u8 *raw, u32 len)
{
	unsigned int sector, word;
	int ret;

	for (sector = 0; sector < len / RO_SDR_SECTOR; sector++) {
		u8 *p = raw + sector * RO_SDR_SECTOR;

		if (!(sector % 4)) {
			ro_sdr_clear(b);
			writel(5, b->fmi + FMI_CONFIG);
			writel(RO_SDR_SECTOR << 8 | 4, b->fmi + FMI_PIO_CONFIG);
			writel(3, b->fmi + FMI_CONTROL);
		}
		ret = ro_sdr_fifo(ro, b);
		if (ret)
			return ret;
		if (IS_ALIGNED((unsigned long)p, 4)) {
			readsl(b->fmi + FMI_DATA, p, RO_SDR_SECTOR >> 2);
		} else {
			for (word = 0; word < RO_SDR_SECTOR; word += 4)
				put_unaligned_le32(readl_relaxed(b->fmi + FMI_DATA), p + word);
		}
		/* Order MMIO FIFO reads before caller accesses raw buffer. */
		rmb();
	}
	return 0;
}

/* At most 1024 bytes in, as parameters and features move. */
static int ro_sdr_burst_in(struct ro *ro, struct ro_bus *b, u8 *buf, u32 bytes)
{
	u32 word;
	int ret;

	writel(5, b->fmi + FMI_CONFIG);
	writel((bytes << 8 & 0x7fc00) | 1, b->fmi + FMI_PIO_CONFIG);
	writel(3, b->fmi + FMI_CONTROL);
	ret = ro_sdr_fifo(ro, b);
	if (ret)
		return ret;
	if (IS_ALIGNED((unsigned long)buf, 4)) {
		readsl(b->fmi + FMI_DATA, buf, bytes >> 2);
	} else {
		for (word = 0; word < bytes; word += 4)
			put_unaligned_le32(readl_relaxed(b->fmi + FMI_DATA), buf + word);
	}
	/* Order MMIO FIFO reads before caller accesses buf. */
	rmb();
	return 0;
}

static int ro_sdr_get(struct ro *ro, struct ro_bus *b, unsigned int ce, u8 op, u8 op2,
		      u32 addr, int naddr, u8 *buf, u32 len, u8 *st)
{
	u32 done = 0;
	int ret;

	*st = 0;
	ro_sdr_reset(b);
	writel(1u << ce, b->fmc + FMC_CE_CTRL);
	ro_sdr_clear(b);
	ret = ro_cmd_addr_cmd(ro, b, op, op2, addr, naddr);
	if (!ret)
		ret = ro_sdr_status(ro, b, st);
	if (!ret && *st != PPN_ST_GOOD)
		ret = -EIO;
	if (!ret)
		ret = ro_cmd1(ro, b, 0x7a);
	while (!ret && done < len) {
		u32 bytes = min_t(u32, len - done, 0x400);
		u8 tail[4];

		if (bytes >= 4) {
			bytes &= ~3u;
			ret = ro_sdr_burst_in(ro, b, buf + done, bytes);
		} else {
			ret = ro_sdr_burst_in(ro, b, tail, 4);
			memcpy(buf + done, tail, bytes);
		}
		done += bytes;
	}
	writel(6, b->fmi + FMI_CONTROL);
	if (!ret)
		ret = ro_cmd1(ro, b, 0x77);
	writel(0, b->fmc + FMC_CE_CTRL);
	ro_sdr_reset(b);
	return ret;
}

/* Page read in SDR: the full address is a u16 byte count, u16 column, row. */
static int ro_sdr_page(struct ro *ro, struct ro_bus *b, unsigned int ce, u32 row,
		       unsigned int full_bytes, u8 *buf, u32 len, u8 *st, bool by_dma)
{
	int ret, end_ret = 0;

	*st = 0;
	ro_sdr_reset(b);
	writel(1u << ce, b->fmc + FMC_CE_CTRL);
	ro_sdr_clear(b);
	ret = ro_cmd_write(ro, b, 0x0a, 0x37);
	if (!ret) {
		writel(len & 0xffff, b->fmc + FMC_ADDR0);
		writel(row, b->fmc + FMC_ADDR1);
		writel((full_bytes + 7) & 7, b->fmc + FMC_ADDRNUM);
		writel(0xb, b->fmc + FMC_RW_CTRL);
		ret = ro_wait(ro, b->fmc, FMC_STATUS, 0xb, 0xb);
	}
	if (!ret)
		ret = ro_sdr_status(ro, b, st);
	if (!ret && !(*st & BIT(4))) {
		ret = ro_cmd1(ro, b, 0x7a);
		if (!ret)
			ret = (by_dma && ro_dma_ok(ro, b, buf, len)) ?
			      ro_dma_page_in(ro, b, buf) :
			      ro_sdr_receive(ro, b, buf, len);
		writel(6, b->fmi + FMI_CONTROL);
		end_ret = ro_cmd1(ro, b, 0x77);
	}
	writel(0, b->fmc + FMC_CE_CTRL);
	ro_sdr_reset(b);
	if (!ret || (ret == -EAGAIN && end_ret))
		return end_ret;
	return ret;
}

/* Feature 0x180 = 2, the volatile interface power state; nothing else. */
static int ro_sdr_set_power(struct ro *ro, struct ro_bus *b, unsigned int ce)
{
	u8 st = 0;
	int ret;

	writel(1u << ce, b->fmc + FMC_CE_CTRL);
	writel(6, b->fmi + FMI_CONTROL);
	b->set_power_ok = true;
	ret = ro_cmd_addr(ro, b, 0xef, FEATURE_POWER, 2);
	b->set_power_ok = false;
	if (!ret) {
		ro_sdr_clear(b);
		writel(5, b->fmi + FMI_CONFIG);
		writel((4 << 8 & 0x7fc00) | 1, b->fmi + FMI_PIO_CONFIG);
		writel(5, b->fmi + FMI_CONTROL);
		ret = ro_sdr_fifo(ro, b);
		if (!ret) {
			writel(POWER_ASYNC, b->fmi + FMI_DATA);
			ret = ro_wait(ro, b->fmi, FMI_STATUS, 2, 2);
		}
	}
	if (!ret)
		ret = ro_cmd1(ro, b, 0xe7);
	if (!ret)
		ret = ro_sdr_status(ro, b, &st);
	if (!ret && st != PPN_ST_GOOD)
		ret = -EIO;
	if (!ret)
		ret = ro_cmd1(ro, b, 0x77);
	writel(6, b->fmi + FMI_CONTROL);
	writel(0, b->fmc + FMC_CE_CTRL);
	ro_sdr_reset(b);
	return ret;
}

static int ro_sdr_id(struct ro *ro, struct ro_bus *b, unsigned int ce, u8 *id)
{
	u32 v;
	int ret;

	writel(1u << ce, b->fmc + FMC_CE_CTRL);
	ro_sdr_clear(b);
	ret = ro_cmd_addr(ro, b, 0x90, 0, 1);
	if (!ret) {
		writel(0, b->fmi + FMI_CONFIG);
		writel(RO_ID_SIZE << 8 | 1, b->fmi + FMI_PIO_CONFIG);
		writel(3, b->fmi + FMI_CONTROL);
		ret = readl_poll_timeout(b->fmi + FMI_STATUS, v, v & 2, 0, 100000);
	}
	if (!ret) {
		put_unaligned_le32(readl(b->fmi + FMI_DATA), id);
		put_unaligned_le32(readl(b->fmi + FMI_DATA), id + 4);
	}
	writel(0, b->fmc + FMC_CE_CTRL);
	ro_sdr_reset(b);
	return ret;
}

/* ---- commands ---- */

static bool ro_ce_ok(struct ro *ro, unsigned int bus, unsigned int ce)
{
	return bus < RO_BUSES && ce < 8 && (ro->ce_bitmap >> (bus * 8 + ce) & 1);
}

static bool ro_gates_on(struct ro *ro)
{
	int i;

	for (i = 0; i < RO_GATES; i++)
		if ((readl(ro->ps + 4 * i) >> 4 & 15) != 15)
			return false;
	return true;
}

static void ro_learn_mode(struct ro *ro)
{
	int i;

	for (i = 0; i < RO_BUSES; i++) {
		struct ro_bus *b = &ro->bus[i];
		u32 on, if_ctrl;

		if (b->mode != RO_UNKNOWN)
			continue;
		on = readl(b->fmc + FMC_ON);
		if_ctrl = readl(b->fmc + FMC_IF_CTRL);
		if (on == FMC_ON_DDR) {
			b->mode = RO_DDR;
			dev_info(ro->dev, "bus %d: inherited DDR (IF_CTRL=0x%08x)\n",
				 i, if_ctrl);
		} else if (on == FMC_ON_SDR && if_ctrl &&
			   if_ctrl != IF_CTRL_LOW_POWER) {
			b->mode = RO_SDR;
			b->if_ctrl = if_ctrl;
			dev_info(ro->dev, "bus %d: inherited SDR (IF_CTRL=0x%08x)\n",
				 i, if_ctrl);
		} else {
			b->mode = RO_NONE;
			dev_info(ro->dev, "bus %d: cold bus (FMC_ON=0x%x IF_CTRL=0x%08x)\n",
				 i, on, if_ctrl);
		}
	}
}

static int ro_out(struct ro *ro, const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	ro->res_len += vscnprintf(ro->res + ro->res_len, RO_RESULT_MAX - ro->res_len, fmt, ap);
	va_end(ap);
	return 0;
}

static int ro_do_bringup(struct ro *ro)
{
	u8 id[RO_ID_SIZE];
	unsigned int i, ce;
	int ret;

	ro_learn_mode(ro);
	if (ro->bus[0].mode == RO_DDR || ro->bus[1].mode == RO_DDR) {
		ro_out(ro, "refused: a bus is in iBoot's DDR; use it as it is\n");
		return -EBUSY;
	}
	for (i = 0; i < RO_BUSES; i++) {
		struct ro_bus *b = &ro->bus[i];

		b->mode = RO_SDR;
		b->if_ctrl = 0;
		ro_sdr_reset(b);
		writel(0, b->ecc + ECC_INIT);
	}
	for (i = 0; i < RO_BUSES; i++) {
		struct ro_bus *b = &ro->bus[i];

		for (ce = 0; ce < 8; ce++) {
			if (!ro_ce_ok(ro, i, ce))
				continue;
			b->if_ctrl = 0;
			ro_sdr_reset(b);
			writel(1u << ce, b->fmc + FMC_CE_CTRL);
			udelay(10);
			ret = ro_cmd1(ro, b, 0xff);
			writel(0, b->fmc + FMC_CE_CTRL);
			if (ret)
				goto fail;
			msleep(50);
			b->if_ctrl = IF_CTRL_LOW_POWER;
			writel(b->if_ctrl, b->fmc + FMC_IF_CTRL);
			ret = ro_sdr_id(ro, b, ce, id);
			ro_out(ro, "bus %u ce %u: reset ok, ID %*ph (%d)\n", i, ce, RO_ID_SIZE, id, ret);
			if (ret)
				goto fail;
		}
	}
	for (i = 0; i < RO_BUSES; i++)
		for (ce = 0; ce < 8; ce++) {
			if (!ro_ce_ok(ro, i, ce))
				continue;
			ret = ro_sdr_set_power(ro, &ro->bus[i], ce);
			ro_out(ro, "bus %u ce %u: power async %d\n", i, ce, ret);
			if (ret)
				goto fail;
		}
	for (i = 0; i < RO_BUSES; i++) {
		ro->bus[i].if_ctrl = IF_CTRL_SDR;
		writel(IF_CTRL_SDR, ro->bus[i].fmc + FMC_IF_CTRL);
	}
	return 0;
fail:
	for (i = 0; i < RO_BUSES; i++)
		ro->bus[i].mode = RO_NONE;
	return ret;
}

static int ro_do_get(struct ro *ro, unsigned int bus, unsigned int ce, u8 op, u8 op2,
		     u32 addr, int naddr, u32 len, bool page)
{
	struct ro_bus *b;
	u8 st = 0;
	int ret;

	if (!ro_ce_ok(ro, bus, ce) || !len || len > RO_RESULT_MAX || len % 4)
		return -EINVAL;
	ro_learn_mode(ro);
	b = &ro->bus[bus];
	memset(ro->res, 0, len);
	if (b->mode == RO_DDR) {
		ret = ro_ddr_get(ro, b, ce, op, op2, addr, naddr, ro->res, len, page, &st, false);
	} else if (b->mode == RO_SDR) {
		if (page && len % RO_SDR_SECTOR)
			return -EINVAL;
		ret = page ? ro_sdr_page(ro, b, ce, addr,
					 ro->geom ? ro->geom->full_bytes : 8,
					 ro->res, len, &st, false) :
			     ro_sdr_get(ro, b, ce, op, op2, addr, naddr, ro->res, len, &st);
	} else {
		return -ENODEV;
	}
	dev_info(ro->dev, "%02x%02x bus %u ce %u addr 0x%x len %u: ret %d status 0x%02x\n",
		 op, op2, bus, ce, addr, len, ret, st);
	if (!ret)
		ro->res_len = len;
	return ret;
}

/* ---- read-only MTD view (needs CONFIG_MTD) ----
 *
 * Measured iPad3,3 geometries (8 KiB data + 32 B OOB pages):
 *   - 16 GB PPN 1.3: CE0 on both buses (0x101), 2 CAUs/CE (cau_bits 1),
 *     2064 blocks (12 bits), 4 lanes
 *   - 32 GB PPN 1.6: CE0/CE1 on both buses (0x303), 2 CAUs/CE (cau_bits 3),
 *     2048 blocks (11 bits), 8 lanes
 *   - 64 GB PPN 1.3: CE0/CE1 on both buses (0x303), 4 CAUs/CE (cau_bits 2),
 *     2064 blocks (12 bits), 16 lanes
 *
 * Each lane is a read-only MTD twice: the normal (MLC) view and the SLC view
 * the VFL and FTL context use. lane = bus + 2 * (caus * ce + cau).
 */
static const struct ro_geom ro_geoms[] = {
	{ /* 32 GB PPN 1.0.6 (020076P, 23 row bits -> 3-byte row, 7-byte SDR full addr) */
		.caus = 2, .cau_bits = 3, .blocks = 2048, .block_bits = 11,
		.pages = 256, .slc_pages = 128, .page_bits = 8, .lanes = 8,
		.row_bytes = 3, .full_bytes = 7,
		.mutable = true,
		.clean_by_status = true,
	},
	{ /* 64 GB PPN 1.3 */
		.caus = 4, .cau_bits = 2, .blocks = 2064, .block_bits = 12,
		.pages = 256, .slc_pages = 128, .page_bits = 8, .lanes = 16,
		.row_bytes = 3, .full_bytes = 7,
		/* linux#167: programs, erases and iOS round trips on a j2a */
		.mutable = true,
	},
	{ /* 16 GB PPN 1.3 */
		.caus = 2, .cau_bits = 1, .blocks = 2064, .block_bits = 12,
		.pages = 256, .slc_pages = 128, .page_bits = 8, .lanes = 4,
		.row_bytes = 3, .full_bytes = 7,
		.mutable = true,
	},
};

static int ro_read_raw_once(struct ro *ro, struct ro_bus *b, unsigned int ce,
			    u32 row, u8 *raw, u8 *st, bool by_dma)
{
	const struct ro_geom *g = ro->geom;

	if (b->mode == RO_SDR)
		return ro_sdr_page(ro, b, ce, row, g->full_bytes, raw, J2A_RAW, st, by_dma);
	if (b->mode == RO_DDR)
		return ro_ddr_get(ro, b, ce, 0x0a, 0x37, row, g->row_bytes,
				  raw, J2A_RAW, true, st, by_dma);
	return -ENODEV;
}

/* One raw page of one lane; caller holds b->lock. */
static int ro_lane_page(struct ro *ro, unsigned int lane, bool slc, u32 block, u32 page,
			u8 *raw, u8 *st)
{
	const struct ro_geom *g = ro->geom;
	unsigned int bus = lane & 1, idx = lane >> 1;
	unsigned int ce, cau;
	struct ro_bus *b = &ro->bus[bus];
	bool fallback = false;
	u8 first_st;
	u32 row;
	int ret;

	if (!g || lane >= g->lanes)
		return -EINVAL;
	ce = idx / g->caus;
	cau = idx % g->caus;
	if (block >= g->blocks || page >= (slc ? g->slc_pages : g->pages) ||
	    !ro_ce_ok(ro, bus, ce))
		return -EINVAL;
	row = page | block << g->page_bits | cau << (g->page_bits + g->block_bits) |
	      (slc ? 1u << (g->page_bits + g->block_bits + g->cau_bits) : 0);
	if (b->mode != RO_SDR && b->mode != RO_DDR)
		return -ENODEV;

	if (!ro_dma_on(ro, b))
		return ro_read_raw_once(ro, b, ce, row, raw, st, false);

	ret = ro_read_raw_once(ro, b, ce, row, raw, st, true);
	if (ret == -EAGAIN) {
		ro_dma_disable(ro, b, row, "a CDMA transfer failed");
		fallback = true;
		ret = ro_read_raw_once(ro, b, ce, row, raw, st, false);
		if (ret)
			return ret;
	} else if (ret || !b->verify_left ||
		   (*st != PPN_ST_GOOD && *st != PPN_ST_REFRESH)) {
		return ret;
	}

	first_st = *st;
	memcpy(b->verify, raw, J2A_RAW);
	ret = ro_read_raw_once(ro, b, ce, row, raw, st, false);
	if (ret)
		return ret;
	if (*st == first_st && !memcmp(b->verify, raw, J2A_RAW)) {
		if (!fallback && !--b->verify_left)
			dev_info(ro->dev, "bus %u: %u CDMA pages matched their PIO reads\n",
				 bus, RO_DMA_VERIFY);
		return 0;
	}
	if (!fallback) {
		ro_dma_disable(ro, b, row, "a CDMA page differs from its PIO read");
		return 0;
	}
	dev_err(ro->dev, "bus %u row %06x: two PIO reads after a CDMA failure disagree\n",
		bus, row);
	return -EIO;
}


struct ro_lane_mtd {
	struct mtd_info mtd;
	struct ro *ro;
	u8 lane;
	bool slc;
};

static struct ro_lane_mtd *ro_mtds;

static const struct ro_geom *ro_match_params(const u8 *p, int *err)
{
	unsigned int g, i;

	if (memcmp(p, "PPN Device Info", 15)) {
		*err = -ENODEV;
		return NULL;
	}
	for (g = 0; g < ARRAY_SIZE(ro_geoms); g++) {
		const struct ro_geom *cand = &ro_geoms[g];
		const u32 want[] = {
			cand->caus, cand->cau_bits, cand->blocks, cand->block_bits,
			cand->pages, cand->slc_pages, cand->page_bits,
			1, J2A_CHUNKS, J2A_RAW,
		};

		for (i = 0; i < ARRAY_SIZE(want); i++)
			if (get_unaligned_le32(p + 0x10 + 4 * i) != want[i])
				break;
		if (i == ARRAY_SIZE(want)) {
			*err = 0;
			return cand;
		}
	}
	*err = -EOPNOTSUPP;
	return NULL;
}

static void ro_split(const u8 *raw, u8 *data, u8 *oob)
{
	int c;

	for (c = 0; c < J2A_CHUNKS; c++) {
		const u8 *src = raw + c * J2A_CHUNK_RAW;

		if (data) {
			memcpy(data + c * 4096, src, J2A_CHUNK_LO);
			memcpy(data + c * 4096 + J2A_CHUNK_LO, src + J2A_CHUNK_LO + J2A_CHUNK_META,
			       4096 - J2A_CHUNK_LO);
		}
		if (oob)
			memcpy(oob + c * J2A_CHUNK_META, src + J2A_CHUNK_LO, J2A_CHUNK_META);
	}
}

/*
 * Bounded disturb tolerance for packages whose status 49 (erased) pages can
 * show isolated bit flips (measured on 32 GB Hynix PPN 1.0.6 during MLC
 * programming: 1 non-FF byte, 1 zero bit on an unprogrammed page). Matches
 * H2FMI_CLEAN_MAX_* in mtd-apple-h2fmi.h so a programmed or torn page that
 * falsely reports 49 is still refused before programming or after erase.
 */
#define RO_CLEAN_MAX_NON_FF_BYTES	8U
#define RO_CLEAN_MAX_ZERO_BITS		16U

static bool ro_page_erased(const struct ro *ro, u8 st, const u8 *raw)
{
	unsigned int i, non_ff = 0, zero_bits = 0;

	if (st != PPN_ST_ERASED)
		return false;
	if (!ro->geom->clean_by_status)
		return !memchr_inv(raw, 0xff, J2A_RAW);
	for (i = 0; i < J2A_RAW; i++) {
		if (raw[i] == 0xff)
			continue;
		if (++non_ff > RO_CLEAN_MAX_NON_FF_BYTES)
			return false;
		zero_bits += hweight8((u8)~raw[i]);
		if (zero_bits > RO_CLEAN_MAX_ZERO_BITS)
			return false;
	}
	return true;
}

static bool ro_clean_by_status(struct ro *ro, u8 *raw, unsigned int lane,
			       bool slc, u32 block, u32 page)
{
	unsigned int i, non_ff = 0, zero_bits = 0;
	int logged;

	if (!ro->geom->clean_by_status)
		return false;
	logged = atomic_inc_return(&ro->clean_logged);
	if (logged <= 8) {
		for (i = 0; i < J2A_RAW; i++) {
			if (raw[i] == 0xff)
				continue;
			non_ff++;
			zero_bits += hweight8((u8)~raw[i]);
		}
		dev_dbg(ro->dev,
			"lane %u%s blk %u pg %u: status 49 with %u non-FF bytes (%u zero bits); taken as erased (%d/8)\n",
			lane, slc ? " (SLC)" : "", block, page,
			non_ff, zero_bits, logged);
	}
	memset(raw, 0xff, J2A_RAW);
	return true;
}

/* 0x40 good, 0x42 wants refresh (one notional bitflip), 0x49 erased (data must be blank
 * unless clean_by_status), anything else (0x45 retired, errors) is an I/O error. */
static int ro_mtd_read_page(struct ro_lane_mtd *m, loff_t ofs, u8 *data, u8 *oob)
{
	const struct ro_geom *g = m->ro->geom;
	struct ro_bus *b = &m->ro->bus[m->lane & 1];
	u32 pages = m->slc ? g->slc_pages : g->pages;
	u32 index = (u32)(ofs >> 13);	/* J2A_DATA = 8192 */
	u32 block = index / pages, page = index % pages;
	u8 st = 0;
	int ret;

	mutex_lock(&b->lock);
	ret = ro_lane_page(m->ro, m->lane, m->slc, block, page, b->raw, &st);
	if (!ret) {
		if (st == PPN_ST_GOOD || st == PPN_ST_REFRESH ||
		    (st == PPN_ST_ERASED &&
		     (!memchr_inv(b->raw, 0xff, J2A_RAW) ||
		      ro_clean_by_status(m->ro, b->raw, m->lane, m->slc, block, page))))
			ro_split(b->raw, data, oob);
		else
			ret = -EIO;
	}
	mutex_unlock(&b->lock);
	if (ret)
		dev_dbg(m->ro->dev, "%s: page %u status 0x%02x: %d\n", m->mtd.name, index, st, ret);
	return ret ? ret : st == PPN_ST_REFRESH;
}

static int ro_mtd_read_oob(struct mtd_info *mtd, loff_t from, struct mtd_oob_ops *ops)
{
	struct ro_lane_mtd *m = container_of(mtd, struct ro_lane_mtd, mtd);
	size_t len = ops->len, ooblen = ops->ooblen, oobavail = mtd_oobavail(mtd, ops);
	u8 *datbuf = ops->datbuf, *oobbuf = ops->oobbuf, *page = NULL, oob[J2A_OOB];
	u32 ooboffs = ops->ooboffs;
	int maxbf = 0, ret = 0;

	ops->retlen = 0;
	ops->oobretlen = 0;
	while (len || ooblen) {
		loff_t base = from & ~(loff_t)(J2A_DATA - 1);
		u32 skip = (u32)(from - base);
		bool direct = len && !skip && len >= J2A_DATA;
		int bf;

		if (len && !direct && !page) {
			page = kmalloc(J2A_DATA, GFP_KERNEL);
			if (!page) {
				ret = -ENOMEM;
				break;
			}
		}
		bf = ro_mtd_read_page(m, base, len ? (direct ? datbuf : page) : NULL, oob);
		if (bf < 0) {
			mtd->ecc_stats.failed++;
			ret = bf;
			break;
		}
		maxbf = max(maxbf, bf);
		if (len) {
			size_t n = min_t(size_t, len, J2A_DATA - skip);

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
		from = base + J2A_DATA;
		if (from >= mtd->size)
			break;
	}
	kfree(page);
	return ret ? ret : maxbf;
}

static int ro_mtd_isbad(struct mtd_info *mtd, loff_t ofs)
{
	struct ro_lane_mtd *m = container_of(mtd, struct ro_lane_mtd, mtd);
	int ret = ro_mtd_read_page(m, ofs & ~(loff_t)(mtd->erasesize - 1), NULL, NULL);

	return ret == -EIO ? 1 : (ret < 0 ? ret : 0);
}

/* Bring the bus up (inheriting iBoot DDR/SDR when live), check every package, register. */
static int ro_mtd_init(struct ro *ro)
{
	const struct ro_geom *geom = NULL;
	unsigned int bus, ce, i;
	bool inherited_sdr;
	int ret;

	if (!ro_gates_on(ro))
		return dev_err_probe(ro->dev, -ENXIO, "FMI clock gates are off: no MTD\n");
	mutex_lock(&ro->lock);
	ro_learn_mode(ro);
	inherited_sdr = ro->bus[0].mode == RO_SDR && ro->bus[1].mode == RO_SDR;
	ro->res_len = 0;
	ret = (ro->bus[0].mode == RO_NONE || ro->bus[1].mode == RO_NONE) ? ro_do_bringup(ro) : 0;
	if (ret)
		dev_err(ro->dev, "SDR bring-up: %d\n%.*s", ret, (int)ro->res_len, ro->res);
retry_params:
	geom = NULL;
	for (bus = 0; !ret && bus < RO_BUSES; bus++)
		for (ce = 0; !ret && ce < 8; ce++) {
			const struct ro_geom *cand;

			if (!ro_ce_ok(ro, bus, ce))
				continue;
			ret = ro_do_get(ro, bus, ce, 0x92, 0x97, 0, 1, RO_PARAMS_SIZE, false);
			if (!ret) {
				cand = ro_match_params(ro->res, &ret);
				if (!ret && geom && cand != geom)
					ret = -EOPNOTSUPP;
				else if (!ret)
					geom = cand;
			}
			if (ret)
				dev_err(ro->dev, "bus %u ce %u: parameters %d: unsupported J2A geometry\n",
					bus, ce, ret);
		}
	if (ret && inherited_sdr) {
		dev_warn(ro->dev, "inherited SDR params failed (%d); falling back to full bring-up\n",
			 ret);
		inherited_sdr = false;
		ro->bus[0].mode = RO_NONE;
		ro->bus[1].mode = RO_NONE;
		ro->res_len = 0;
		ret = ro_do_bringup(ro);
		if (!ret)
			goto retry_params;
	}
	ro->res_len = 0;
	mutex_unlock(&ro->lock);
	if (ret)
		return ret;
	if (!geom)
		return -ENODEV;
	ro->geom = geom;

	for (bus = 0; bus < RO_BUSES; bus++) {
		ro->bus[bus].raw = devm_kmalloc(ro->dev, J2A_RAW, GFP_KERNEL);
		if (!ro->bus[bus].raw)
			return -ENOMEM;
	}
	ro_mtds = devm_kcalloc(ro->dev, 2 * geom->lanes, sizeof(*ro_mtds), GFP_KERNEL);
	if (!ro_mtds)
		return -ENOMEM;
	for (i = 0; i < 2 * geom->lanes; i++) {
		struct ro_lane_mtd *m = &ro_mtds[i];
		struct mtd_info *mtd = &m->mtd;
		u32 pages;

		m->ro = ro;
		m->lane = i % geom->lanes;
		m->slc = i >= geom->lanes;
		pages = m->slc ? geom->slc_pages : geom->pages;
		mtd->name = devm_kasprintf(ro->dev, GFP_KERNEL, "j2a-lane%u%s", m->lane,
					   m->slc ? "-slc" : "");
		if (!mtd->name)
			return -ENOMEM;
		mtd->dev.parent = ro->dev;
		mtd->owner = THIS_MODULE;
		mtd->type = MTD_NANDFLASH;
		mtd->flags = MTD_NO_ERASE;	/* and no MTD_WRITEABLE: the core returns -EROFS */
		mtd->erasesize = pages * J2A_DATA;
		mtd->size = (u64)geom->blocks * mtd->erasesize;
		mtd->writesize = J2A_DATA;
		mtd->writebufsize = J2A_DATA;
		mtd->oobsize = J2A_OOB;
		mtd->oobavail = J2A_OOB;
		mtd->ecc_strength = 1;
		mtd->bitflip_threshold = 1;
		mtd->_read_oob = ro_mtd_read_oob;
		mtd->_block_isbad = ro_mtd_isbad;
		ret = mtd_device_register(mtd, NULL, 0);
		if (ret) {
			while (i--)
				mtd_device_unregister(&ro_mtds[i].mtd);
			return ret;
		}
	}
	dev_info(ro->dev, "%u read-only MTDs: lanes 0-%u normal (%u pages) and SLC (%u pages), %u blocks\n",
		 2 * geom->lanes, geom->lanes - 1, geom->pages, geom->slc_pages, geom->blocks);
	return 0;
}

static bool ro_mask_irq(int irq, atomic_t *armed)
{
	unsigned long flags;
	bool masked;

	local_irq_save(flags);
	masked = atomic_xchg(armed, 0);
	if (masked)
		disable_irq_nosync(irq);
	local_irq_restore(flags);
	return masked;
}

static irqreturn_t ro_dma_irq_handler(int irq, void *data)
{
	struct ro_dma_irq *line = data;

	if (ro_mask_irq(irq, &line->armed))
		complete(&line->done);
	return IRQ_HANDLED;
}

#if IS_REACHABLE(CONFIG_MTD_APPLE_SFTL)
#include <linux/mtd/apple-ppn.h>
#include <linux/mtd/apple-ppn-access.h>

static_assert(RO_FMISS_MAX_PAGES == APPLE_PPN_READ_MAX_PER_BUS);

static struct apple_ppn_access ro_ppn_access;
static struct apple_ppn_ops ro_ppn_ops;

static bool ro_row_has_target(const struct apple_ppn_read *p)
{
	return p->target[0] || p->target[1];
}

/*
 * The SFTL's (bus, cau) is a lane: lane = bus + 2 * cau, cau counting the
 * bus's CAUs across its populated CEs. Status as Orchard's h2fmi_ppn_read:
 * GOOD, REFRESH and a truly blank ERASED page return data; RETIRED returns
 * zeros and its status; anything else is an I/O error. There is no program
 * or erase operation.
 */
static int ro_ppn_read(void *priv, unsigned int bus, unsigned int cau, unsigned int block,
		       unsigned int page, bool context, u8 *data, u8 *oob, u8 *status)
{
	struct ro *ro = priv;
	struct ro_bus *b;
	int ret;

	if (!ro->geom || bus > 1 || cau >= ro->geom->lanes / 2 || !data || !oob || !status)
		return -EINVAL;
	b = &ro->bus[bus];
	mutex_lock(&b->lock);
	ret = ro_lane_page(ro, bus + 2 * cau, context, block, page, b->raw, status);
	if (!ret) {
		if (*status == PPN_ST_GOOD || *status == PPN_ST_REFRESH ||
		    (*status == PPN_ST_ERASED &&
		     (!memchr_inv(b->raw, 0xff, J2A_RAW) ||
		      ro_clean_by_status(ro, b->raw, bus + 2 * cau, context, block, page)))) {
			ro_split(b->raw, data, oob);
		} else if (*status == 0x45) {
			memset(data, 0, J2A_DATA);
			memset(oob, 0, J2A_OOB);
		} else {
			dev_warn_ratelimited(ro->dev,
					     "bus %u CAU %u block %u page %u%s: page status %#04x\n",
					     bus, cau, block, page, context ? " (SLC)" : "",
					     *status);
			memset(data, 0, J2A_DATA);
			memset(oob, 0, J2A_OOB);
			ret = -EIO;
		}
	} else {
		memset(data, 0, J2A_DATA);
		memset(oob, 0, J2A_OOB);
	}
	mutex_unlock(&b->lock);
	return ret;
}

struct ro_bus_read_work {
	struct work_struct work;
	struct ro *ro;
	struct apple_ppn_read *pages;
	unsigned int n;
	unsigned int bus;
};

static void ro_read_bus_rows(struct ro *ro, struct apple_ppn_read *pages,
			     unsigned int n, unsigned int bus)
{
	struct ro_bus *b = &ro->bus[bus];
	unsigned int i;

	mutex_lock(&b->lock);
	for (i = 0; i < n; i++) {
		struct apple_ppn_read *r = &pages[i];
		u8 st = 0;
		int ret;

		if (r->bus != bus)
			continue;
		if (ro_row_has_target(r)) {
			r->status = 0;
			r->ret = -EAGAIN;
			continue;
		}
		if (!r->data || !r->oob || r->cau >= ro->geom->lanes / 2) {
			r->status = 0;
			r->ret = -EINVAL;
			continue;
		}
		ret = ro_lane_page(ro, bus + 2 * r->cau, false, r->block, r->page,
				   b->raw, &st);
		r->status = st;
		if (!ret) {
			if (st == PPN_ST_GOOD || st == PPN_ST_REFRESH ||
			    (st == PPN_ST_ERASED &&
			     (!memchr_inv(b->raw, 0xff, J2A_RAW) ||
			      ro_clean_by_status(ro, b->raw, bus + 2 * r->cau, false,
						 r->block, r->page)))) {
				ro_split(b->raw, r->data, r->oob);
				r->ret = 0;
			} else if (st == 0x45) {
				memset(r->data, 0, J2A_DATA);
				memset(r->oob, 0, J2A_OOB);
				r->ret = 0;
			} else {
				r->ret = -EIO;
			}
		} else {
			r->ret = ret;
		}
	}
	mutex_unlock(&b->lock);
}

static void ro_read_bus_worker(struct work_struct *w)
{
	struct ro_bus_read_work *rw = container_of(w, struct ro_bus_read_work, work);

	ro_read_bus_rows(rw->ro, rw->pages, rw->n, rw->bus);
}

static void ro_queue_peer(struct workqueue_struct *wq, struct work_struct *w)
{
	unsigned int cpu, peer;

	cpu = get_cpu();
	peer = cpumask_any_but(cpu_online_mask, cpu);
	if (peer < nr_cpu_ids)
		queue_work_on(peer, wq, w);
	else
		queue_work(wq, w);
	put_cpu();
}

/* ---- S5L8945X FMISS hardware sequencer (iBEC.j2a 0xbff0a580, RAM 0xbff46208) ---- */

static const u32 ro_seq_ram[] = {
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

static void ro_wait_dma_irq(struct ro *ro, struct ro_bus *b, unsigned int stream)
{
	struct ro_dma_irq *line = &b->dma_irq[stream];
	void __iomem *ch = ro->cdma + CDMA_CH(b->dma_ch + stream);
	unsigned long rem;

	if (!line->irq || (readl(ch + CDMA_CSR) & CDMA_CSR_CLEAR))
		return;
	reinit_completion(&line->done);
	atomic_set(&line->armed, 1);
	enable_irq(line->irq);
	rem = wait_for_completion_timeout(&line->done,
					  msecs_to_jiffies(RO_DMA_IRQ_WAIT_MS));
	if (ro_mask_irq(line->irq, &line->armed) || !rem)
		synchronize_irq(line->irq);
}

static void ro_seq_load(struct ro_bus *b)
{
	unsigned int i;

	lockdep_assert_held(&b->lock);
	if (b->seq_loaded)
		return;
	for (i = 0; i < ARRAY_SIZE(ro_seq_ram); i++) {
		u32 word = ro_seq_ram[i];

		if (word == SEQ_DELAY)
			word = b->delay100;
		else if (word == (SEQ_DELAY | 1))
			word = b->delay60;
		writel(word, b->seq + SEQ_RAM + 4 * i);
	}
	b->seq_loaded = true;
}

static void ro_fmiss_recover(struct ro_bus *b, u32 saved_on, u32 saved_if_ctrl)
{
	b->seq_loaded = false;
	writel(0x300, b->fmi + FMI_CONTROL);
	writel(0, b->fmc + FMC_RW_CTRL);
	writel(0, b->fmc + FMC_CE_CTRL);
	if (b->mode == RO_SDR) {
		ro_sdr_clear(b);
		ro_sdr_reset(b);
	} else {
		ro_clear_irqs(b);
		writel(6, b->fmi + FMI_CONTROL);
		writel(saved_on, b->fmc + FMC_ON);
		writel(saved_if_ctrl, b->fmc + FMC_IF_CTRL);
	}
}

/*
 * Keep the original wire order. Only adjacent lowmem destinations can share
 * a streaming mapping, and a mapping never straddles two command lists.
 */
static int ro_fmiss_map_next(struct ro_fmiss_job *j)
{
	const unsigned int bytes = J2A_DATA / J2A_CHUNKS;
	struct apple_ppn_read *p = j->rows[j->mapped / J2A_CHUNKS];
	unsigned int k = j->mapped % J2A_CHUNKS;
	struct ro_multi *m = j->b->multi;
	struct page *page = p->target[k];
	unsigned int off = 0, chunks = 1;
	dma_addr_t addr;

	/* A bus writes these segments serially. Never stream-map its sink. */
	m->data_is_discard[j->segments] = !page && !p->data;
	if (m->data_is_discard[j->segments]) {
		addr = j->b->discard_dma;
		goto record;
	}
	if (!page) {
		u8 *buf = p->data + k * bytes;

		page = virt_to_page(buf);
		off = offset_in_page(buf);
		if (!k && !p->target[1] && j->run_max >= J2A_DATA)
			chunks = J2A_CHUNKS;
	} else if (!PageHighMem(page)) {
		unsigned long pfn = page_to_pfn(page);

		while (j->mapped + chunks < j->map_end &&
		       (chunks + 1) * bytes <= j->run_max) {
			unsigned int i = j->mapped + chunks;
			struct page *next = j->rows[i / J2A_CHUNKS]->target[i % J2A_CHUNKS];

			if (!next || PageHighMem(next) || page_to_pfn(next) != pfn + chunks)
				break;
			chunks++;
		}
	}
	addr = dma_map_page(j->ro->dev, page, off, chunks * bytes, DMA_FROM_DEVICE);
	if (dma_mapping_error(j->ro->dev, addr))
		return -ENOMEM;
record:
	m->data_len[j->segments] = chunks * bytes;
	m->data_addr[j->segments++] = addr;
	j->mapped += chunks;
	if (j->mapped == j->map_end)
		m->list_end[j->prepared++] = j->segments;
	return 0;
}

static int ro_fmiss_map_list(struct ro_fmiss_job *j)
{
	while (j->mapped < j->map_end) {
		int ret = ro_fmiss_map_next(j);

		if (ret)
			return ret;
	}
	return 0;
}

static void ro_fmiss_unmap_next(struct ro_fmiss_job *j)
{
	struct ro_multi *m = j->b->multi;
	unsigned int i = j->unmapped++;

	if (!m->data_is_discard[i])
		dma_unmap_page(j->ro->dev, m->data_addr[i], m->data_len[i], DMA_FROM_DEVICE);
}

static void ro_fmiss_chain(struct ro_fmiss_job *j, unsigned int stream)
{
	struct ro_multi *m = j->b->multi;
	void __iomem *ch = j->ro->cdma + CDMA_CH(j->b->dma_ch + stream);
	__le32 *d = m->desc[stream];
	u32 base = m->desc_addr[stream];
	unsigned int count = 1, i;

	if (!stream)
		count = min_t(unsigned int, CDMA_CHAIN_ROWS,
			      m->list_end[j->submitted] - j->next_dma);

	for (i = 0; i < count; i++, d += CDMA_CMD_SIZE / sizeof(*d)) {
		u32 flags = (CDMA_ATTR_V4 << 24) | CDMA_CMD_MEM;

		if (i + 1 == count)
			flags |= CDMA_CMD_LAST;
		d[0] = cpu_to_le32(base + (i + 1) * CDMA_CMD_SIZE);
		d[1] = cpu_to_le32(flags);
		d[2] = cpu_to_le32(stream ? m->meta_addr : m->data_addr[j->next_dma]);
		d[3] = cpu_to_le32(stream ? j->n * J2A_OOB : m->data_len[j->next_dma++]);
	}
	d[1] = 0;
	/*
	 * Keep one full window ahead of CDMA. A descriptor-limit split
	 * consumes the same prepared window until its final segment.
	 */
	if (!stream && j->next_dma == m->list_end[j->submitted]) {
		j->submitted++;
		if (j->submitted == j->prepared)
			j->map_end = min(j->n * J2A_CHUNKS,
					 j->mapped + RO_DMA_WINDOW * J2A_CHUNKS);
	}
	/* Publish FMISS CDMA descriptor chain before arming channel. */
	dma_wmb();
	writel(base, ch + CDMA_CAR);
	writel(CDMA_CSR_START, ch + CDMA_CSR);
}

static void ro_fmiss_dma_start(struct ro_fmiss_job *j, unsigned int stream)
{
	struct ro_bus *b = j->b;
	unsigned int channel = b->dma_ch + stream;
	void __iomem *ch = j->ro->cdma + CDMA_CH(channel);

	ro_cdma_clock(j->ro, channel, true);
	writel(CDMA_CSR_ABORT, ch + CDMA_CSR);
	/* Data FIFO (+0x14): burst 8 (0x38); Meta FIFO (+0x18): burst 4 (0x28). */
	writel(((b->dma_req + stream) << 16) | (stream ? 0x28 : 0x38), ch + CDMA_DCR);
	writel(b->fifo + 4 * stream, ch + CDMA_DAR);
	writel(j->n * (stream ? J2A_OOB : J2A_DATA), ch + CDMA_DBR);
	j->active[stream] = true;
	ro_fmiss_chain(j, stream);
}

static int ro_fmiss_dma_poll(struct ro_fmiss_job *j, unsigned int stream)
{
	unsigned int channel = j->b->dma_ch + stream;
	void __iomem *ch = j->ro->cdma + CDMA_CH(channel);
	u32 csr;

	if (!j->active[stream])
		return 0;
	csr = readl(ch + CDMA_CSR);
	if (csr & (CDMA_CSR_ERROR | CDMA_CSR_CMD_IRQ))
		return -EIO;
	if (!(csr & CDMA_CSR_HALTED))
		return 0;
	writel(CDMA_CSR_HALTED, ch + CDMA_CSR);
	if (!stream && (j->next_dma < j->segments || j->mapped < j->n * J2A_CHUNKS)) {
		/*
		 * Only a clean HALTED ends ownership of this command list.
		 * RESULT can precede the data. Never infer progress from CAR,
		 * MAR or a running channel's residual. DBR covers all lists.
		 */
		dma_rmb();
		j->retired = j->next_dma;
		if (j->map_error)
			return j->map_error;
		if (unlikely(j->submitted == j->prepared)) {
			/* Defensive recovery for a halt before the last output. */
			j->map_error = ro_fmiss_map_list(j);
			if (j->map_error)
				return j->map_error;
		}
		ro_fmiss_chain(j, 0);
		return 0;
	}
	if (readl(ch + CDMA_DBR))
		return -EIO;
	ro_cdma_clock(j->ro, channel, false);
	j->active[stream] = false;
	return 0;
}

static int ro_fmiss_service(struct ro_fmiss_job *j, unsigned int spin)
{
	int ret;

	if (readl(j->b->seq + SEQ_EVENT) & BIT(7))
		return -EIO;
	if (time_after_eq(jiffies, j->deadline))
		return -ETIMEDOUT;
	ret = ro_fmiss_dma_poll(j, 0);
	if (ret)
		return ret;

	/* Do at most one bounded run before rechecking FIFO space or results. */
	if (j->mapped < j->map_end && !j->map_error) {
		/*
		 * A failed lookahead must not abort a live data list. Let
		 * that list halt, then fail before submitting the next one.
		 */
		j->map_error = ro_fmiss_map_next(j);
		return 0;
	}
	if (j->unmapped < j->retired) {
		ro_fmiss_unmap_next(j);
		return 0;
	}
	if (spin < 4) {
		cpu_relax();
	} else if (hrtimer_resolution > RO_SEQ_SLEEP_US * NSEC_PER_USEC) {
		/* A whole tick could drain the FIFO on low-resolution timers. */
		udelay(2);
		cond_resched();
	} else {
		usleep_range(RO_SEQ_SLEEP_US / 2, RO_SEQ_SLEEP_US);
	}
	return 0;
}

static int ro_fmiss_push(struct ro_fmiss_job *j, unsigned int port, u32 word)
{
	void __iomem *seq = j->b->seq;
	unsigned int *level = port == SEQ_ARG ? &j->arg_level : &j->cmd_level;
	unsigned int spin = 0;
	int ret;

	while (*level >= SEQ_DEPTH) {
		*level = readl(seq + port + 4) & 0x3f;
		if (*level < SEQ_DEPTH)
			break;
		ret = ro_fmiss_service(j, spin++);
		if (ret)
			return ret;
	}
	writel(word, seq + port);
	(*level)++;
	return 0;
}

static int ro_fmiss_issue(struct ro_fmiss_job *j, unsigned int i)
{
	struct ro_multi *m = j->b->multi;
	const u32 args[] = {
		j->ro->geom->full_bytes - 1,
		J2A_RAW,
		m->row[i],
		m->last_for_ce[i] ? 0x370a : 0x3707,
	};
	unsigned int k;
	int ret;

	ret = ro_fmiss_push(j, SEQ_CMD, SEQ_SELECT | BIT(m->ce[i]));
	for (k = 0; !ret && k < ARRAY_SIZE(args); k++)
		ret = ro_fmiss_push(j, SEQ_ARG, args[k]);
	return ret ?: ro_fmiss_push(j, SEQ_CMD, 0x11000e0c);
}

static int ro_fmiss_result(struct ro_fmiss_job *j, unsigned int i)
{
	struct apple_ppn_read *p = j->rows[i];
	void __iomem *seq = j->b->seq;
	unsigned int spin = 0;
	int ret;

	while (!j->results) {
		j->results = readl(seq + SEQ_RESULT_LEVEL) & 0x3f;
		if (j->results)
			break;
		ret = ro_fmiss_service(j, spin++);
		if (ret)
			return ret;
	}
	p->status = readl(seq + SEQ_RESULT);
	j->results--;
	return (p->status & BIT(4)) ? -EIO : 0;
}

static int ro_fmiss_output(struct ro_fmiss_job *j)
{
	struct ro_bus *b = j->b;
	const u32 words[] = {
		0x11000005, b->delay100, 0x0800007a, b->delay60,
		SEQ_DATA, SEQ_DATA, b->delay100,
	};
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(words); i++) {
		ret = ro_fmiss_push(j, SEQ_CMD, words[i]);
		if (ret)
			return ret;
	}
	return 0;
}

static int ro_fmiss_sequence(struct ro_fmiss_job *j)
{
	struct ro_bus *b = j->b;
	struct ro_multi *m = b->multi;
	unsigned int issued = 0, consumed = 0, i, ce, stream;
	unsigned int boundary = j->map_end / J2A_CHUNKS;
	u32 fmi_ctrl = b->mode == RO_SDR ? (0x5302 | FMI_CTRL_SDR_RX) : 0x5302;
	int ret;

	ro_seq_load(b);
	writel(6, b->fmi + FMI_CONTROL);
	writel(0x2403, b->fmi + FMI_CONFIG);
	writel(0x20840004, b->fmi + FMI_PIO_CONFIG);
	writel(b->seq_clock, b->seq + SEQ_CLOCK);
	writel(fmi_ctrl, b->fmi + FMI_CONTROL);
	writel(U32_MAX, b->seq + SEQ_EVENT);

	j->deadline = jiffies + 2 * HZ;
	for (i = 0; i < j->n; i++) {
		/* Each issue consumes four ARG slots. RESULT has its own limit. */
		while (issued < j->n && issued - i < SEQ_DEPTH) {
			ret = ro_fmiss_issue(j, issued++);
			if (ret)
				return ret;
		}
		if (!i) {
			ro_fmiss_dma_start(j, 0);
			ro_fmiss_dma_start(j, 1);
		}
		ret = ro_fmiss_dma_poll(j, 0);
		if (ret)
			return ret;
		ret = ro_fmiss_push(j, SEQ_CMD, SEQ_SELECT | BIT(m->ce[i]));
		if (!ret && i - consumed >= SEQ_DEPTH)
			ret = ro_fmiss_result(j, consumed++);
		/*
		 * A short window may fit in the FIFO several times. Before
		 * queuing its last output, ensure the next list is ready even
		 * if the previous list is still running. Defer errors to HALT.
		 */
		if (!ret && i + 1 == boundary && boundary < j->n && !j->map_error) {
			boundary = min(j->n, boundary + RO_DMA_WINDOW);
			if (j->mapped < boundary * J2A_CHUNKS) {
				j->map_end = boundary * J2A_CHUNKS;
				j->map_error = ro_fmiss_map_list(j);
			}
		}
		if (!ret)
			ret = ro_fmiss_output(j);
		if (ret)
			return ret;
	}
	for (ce = 0; !ret && ce < 8; ce++) {
		if (!(j->ce_mask & BIT(ce)))
			continue;
		ret = ro_fmiss_push(j, SEQ_CMD, SEQ_SELECT | BIT(ce));
		if (!ret)
			ret = ro_fmiss_push(j, SEQ_CMD, 0x08000077);
	}
	if (!ret)
		ret = ro_fmiss_push(j, SEQ_CMD, SEQ_SELECT);
	while (!ret && consumed < j->n)
		ret = ro_fmiss_result(j, consumed++);
	for (stream = 0; !ret && stream < 2; stream++) {
		unsigned int spin = 0;

		j->deadline = jiffies + 2 * HZ;
		while (!ret && j->active[stream]) {
			ro_wait_dma_irq(j->ro, b, stream);
			ret = ro_fmiss_dma_poll(j, stream);
			if (!ret && j->active[stream])
				ret = ro_fmiss_service(j, spin++);
		}
	}
	return ret;
}

static void ro_fmiss_bus(struct ro_fmiss_job *j)
{
	struct ro *ro = j->ro;
	struct ro_bus *b = j->b;
	struct ro_multi *m = b->multi;
	const struct ro_geom *g = ro->geom;
	u32 saved_on, saved_if_ctrl;
	u8 seen_ce = 0;
	unsigned int i;
	bool cancel_failed = false;
	int ret = 0;

	mutex_lock(&b->lock);
	if (test_bit(1, &b->dma_off) || test_bit(0, &b->dma_off) ||
	    (b->mode != RO_SDR && b->mode != RO_DDR)) {
		ret = -EOPNOTSUPP;
		goto unlock;
	}
	for (i = 0; i < j->n; i++) {
		struct apple_ppn_read *p = j->rows[i];
		bool has_target = ro_row_has_target(p);
		unsigned int ce, cau;

		if (!p->oob || p->target[2] || p->target[3] || (!p->data && !has_target) ||
		    p->cau >= g->lanes / 2 || p->block >= g->blocks ||
		    p->page >= g->pages) {
			ret = -EINVAL;
			goto unmap;
		}
		ce = p->cau / g->caus;
		cau = p->cau % g->caus;
		if (!ro_ce_ok(ro, j->bus, ce)) {
			ret = -EINVAL;
			goto unmap;
		}
		m->ce[i] = ce;
		m->row[i] = p->page | (p->block << g->page_bits) |
			    (cau << (g->page_bits + g->block_bits));
		j->ce_mask |= BIT(ce);

		if (has_target && b->fmiss_verify_left) {
			ret = -EOPNOTSUPP;
			goto unmap;
		}
		if (p->data && (!p->target[0] || !p->target[1]) &&
		    (!virt_addr_valid(p->data) ||
		     !virt_addr_valid(p->data + J2A_DATA - 1))) {
			ret = has_target ? -EINVAL : -EOPNOTSUPP;
			goto unmap;
		}
	}
	for (i = j->n; i-- > 0; ) {
		m->last_for_ce[i] = !(seen_ce & BIT(m->ce[i]));
		seen_ce |= BIT(m->ce[i]);
	}

	/* Prepare the first list before starting either stream. */
	j->run_max = min_t(size_t, RO_DMA_RUN_MAX, dma_max_mapping_size(ro->dev));
	j->run_max = min(j->run_max, dma_get_max_seg_size(ro->dev));
	if (dma_get_seg_boundary(ro->dev) < DMA_BIT_MASK(32) ||
	    j->run_max < J2A_DATA / J2A_CHUNKS) {
		ret = -EOPNOTSUPP;
		goto unmap;
	}
	/*
	 * Pipeline SDR mapping across windows. DDR maps up front; a
	 * fragmented 256th descriptor still needs its own list after the
	 * 255-descriptor hardware limit.
	 */
	j->map_end = j->n * J2A_CHUNKS;
	if (b->mode == RO_SDR)
		j->map_end = min(j->n, RO_DMA_FIRST_ROWS) * J2A_CHUNKS;
	ret = ro_fmiss_map_list(j);
	if (ret)
		goto unmap;
	saved_on = readl(b->fmc + FMC_ON);
	saved_if_ctrl = readl(b->fmc + FMC_IF_CTRL);
	ret = ro_fmiss_sequence(j);
	if (ret) {
		for (i = 2; i-- > 0; )
			if (j->active[i] && ro_cdma_cancel(ro, b->dma_ch + i))
				cancel_failed = true;
		ro_fmiss_recover(b, saved_on, saved_if_ctrl);
		if (cancel_failed) {
			set_bit(0, &b->dma_off);
			set_bit(1, &b->dma_off);
			dev_err(ro->dev,
				"bus %u: FMISS CDMA channel did not stop; leaving targets mapped and disabling DMA\n",
				j->bus);
		} else if (!test_and_set_bit(1, &b->dma_off)) {
			dev_warn(ro->dev,
				 "bus %u: FMISS read failed (%d); using single-page CDMA\n",
				 j->bus, ret);
		}
	} else {
		/* Order CDMA completion status read before reading DMA buffers. */
		dma_rmb();
		writel(6, b->fmi + FMI_CONTROL);
		writel(0, b->fmc + FMC_CE_CTRL);
		if (b->mode == RO_SDR) {
			ro_sdr_reset(b);
		} else {
			writel(saved_on, b->fmc + FMC_ON);
			writel(saved_if_ctrl, b->fmc + FMC_IF_CTRL);
		}
	}
unmap:
	if (!cancel_failed) {
		while (j->unmapped < j->segments)
			ro_fmiss_unmap_next(j);
	}

	if (!ret) {
		for (i = 0; i < j->n; i++) {
			struct apple_ppn_read *p = j->rows[i];

			memcpy(p->oob, m->meta + i * J2A_OOB, J2A_OOB);
			if (p->status == PPN_ST_GOOD || p->status == PPN_ST_REFRESH) {
				p->ret = 0;
			} else if (ro_row_has_target(p)) {
				p->ret = -EAGAIN;
			} else if (p->status == PPN_ST_ERASED) {
				if (!memchr_inv(p->data, 0xff, J2A_DATA) &&
				    !memchr_inv(p->oob, 0xff, J2A_OOB)) {
					p->ret = 0;
				} else if (ro->geom->clean_by_status) {
					memset(p->data, 0xff, J2A_DATA);
					memset(p->oob, 0xff, J2A_OOB);
					p->ret = 0;
				} else {
					p->ret = -EIO;
				}
			} else if (p->status == 0x45) {
				memset(p->data, 0, J2A_DATA);
				memset(p->oob, 0, J2A_OOB);
				p->ret = 0;
			} else {
				p->ret = -EIO;
			}
		}
	}

	/* Cross-verify first RO_FMISS_VERIFY good pages per bus bit-for-bit against PIO. */
	if (!ret && b->fmiss_verify_left) {
		for (i = 0; i < j->n && b->fmiss_verify_left; i++) {
			struct apple_ppn_read *p = j->rows[i];
			u8 pio_st = 0;
			int vret;

			if (p->ret || ro_row_has_target(p) ||
			    (p->status != PPN_ST_GOOD && p->status != PPN_ST_REFRESH))
				continue;
			vret = ro_read_raw_once(ro, b, m->ce[i], m->row[i], b->verify,
						&pio_st, false);
			if (vret) {
				ret = vret;
				break;
			}
			ro_split(b->verify, b->fmiss_data, b->fmiss_oob);
			if (pio_st != p->status ||
			    memcmp(b->fmiss_data, p->data, J2A_DATA) ||
			    memcmp(b->fmiss_oob, p->oob, J2A_OOB)) {
				if (!test_and_set_bit(1, &b->dma_off))
					dev_warn(ro->dev,
						 "bus %u: FMISS page mismatch vs PIO (st %02x/%02x); using single-page CDMA\n",
						 j->bus, p->status, pio_st);
				ret = -EAGAIN;
				break;
			}
			WRITE_ONCE(b->fmiss_verify_left, b->fmiss_verify_left - 1);
			if (!b->fmiss_verify_left)
				dev_info(ro->dev,
					 "bus %u: FMISS sequencer verified (%u pages matched PIO bit-for-bit)\n",
					 j->bus, RO_FMISS_VERIFY);
		}
	}
unlock:
	mutex_unlock(&b->lock);
	j->ret = ret;
}

static void ro_fmiss_worker(struct work_struct *w)
{
	struct ro_fmiss_job *j = container_of(w, struct ro_fmiss_job, work);
	unsigned int noio = memalloc_noio_save();

	ro_fmiss_bus(j);
	memalloc_noio_restore(noio);
}

static bool ro_bus_fmiss_enabled(const struct ro_bus *b)
{
	return !test_bit(0, &b->dma_off) && !test_bit(1, &b->dma_off) &&
	       b->seq && b->multi;
}

static bool ro_fmiss_enabled(struct ro *ro)
{
	return ro_bus_fmiss_enabled(&ro->bus[0]) && ro_bus_fmiss_enabled(&ro->bus[1]);
}

static void ro_fmiss_job_reset(struct ro_fmiss_job *j, struct ro *ro,
			       unsigned int bus)
{
	j->ro = ro;
	j->b = &ro->bus[bus];
	j->bus = bus;
	j->n = 0;
	j->segments = 0;
	j->next_dma = 0;
	j->mapped = 0;
	j->prepared = 0;
	j->submitted = 0;
	j->map_error = 0;
	j->retired = 0;
	j->unmapped = 0;
	j->cmd_level = 0;
	j->arg_level = 0;
	j->results = 0;
	j->deadline = 0;
	j->ce_mask = 0;
	j->active[0] = false;
	j->active[1] = false;
	j->ret = 0;
}

static int ro_ppn_read_pages(void *priv, struct apple_ppn_read *pages, unsigned int n)
{
	struct ro *ro = priv;
	struct ro_bus_read_work b1;
	bool has_b0 = false, has_b1 = false, has_target = false;
	unsigned int i;

	if (!ro->geom || !pages || !n)
		return -EINVAL;
	for (i = 0; i < n; i++) {
		struct apple_ppn_read *p = &pages[i];

		if (p->target[2] || p->target[3] || (!p->data && !ro_row_has_target(p)))
			return -EINVAL;
		if (ro_row_has_target(p))
			has_target = true;
	}
	if (has_target &&
	    (!ro_fmiss_enabled(ro) ||
	     READ_ONCE(ro->bus[0].fmiss_verify_left) ||
	     READ_ONCE(ro->bus[1].fmiss_verify_left)))
		return -EOPNOTSUPP;
	if (ro_fmiss_enabled(ro) && n >= 2 && n <= RO_BUSES * RO_FMISS_MAX_PAGES) {
		struct ro_fmiss_job *jobs = ro->fmiss_jobs;
		unsigned int n0, n1;
		int ret0, ret1;
		bool ok = true;

		mutex_lock(&ro->fmiss_lock);
		ro_fmiss_job_reset(&jobs[0], ro, 0);
		ro_fmiss_job_reset(&jobs[1], ro, 1);
		for (i = 0; i < n; i++) {
			unsigned int bus = pages[i].bus;

			if (bus >= RO_BUSES || jobs[bus].n >= RO_FMISS_MAX_PAGES) {
				ok = false;
				break;
			}
			jobs[bus].rows[jobs[bus].n++] = &pages[i];
		}
		if (ok) {
			if (jobs[0].n && jobs[1].n && ro->wq) {
				ro_queue_peer(ro->wq, &jobs[1].work);
				ro_fmiss_bus(&jobs[0]);
				flush_work(&jobs[1].work);
			} else if (jobs[0].n) {
				ro_fmiss_bus(&jobs[0]);
			} else if (jobs[1].n) {
				ro_fmiss_bus(&jobs[1]);
			}
			n0 = jobs[0].n;
			ret0 = jobs[0].ret;
			n1 = jobs[1].n;
			ret1 = jobs[1].ret;
			mutex_unlock(&ro->fmiss_lock);
			if (n0 && ret0)
				ro_read_bus_rows(ro, pages, n, 0);
			if (n1 && ret1)
				ro_read_bus_rows(ro, pages, n, 1);
			return 0;
		}
		mutex_unlock(&ro->fmiss_lock);
	}
	for (i = 0; i < n; i++) {
		if (pages[i].bus == 0)
			has_b0 = true;
		else if (pages[i].bus == 1)
			has_b1 = true;
		else
			return -EINVAL;
	}
	if (has_b0 && has_b1 && ro->wq) {
		INIT_WORK_ONSTACK(&b1.work, ro_read_bus_worker);
		b1.ro = ro;
		b1.pages = pages;
		b1.n = n;
		b1.bus = 1;
		ro_queue_peer(ro->wq, &b1.work);
		ro_read_bus_rows(ro, pages, n, 0);
		flush_work(&b1.work);
		destroy_work_on_stack(&b1.work);
	} else {
		if (has_b0)
			ro_read_bus_rows(ro, pages, n, 0);
		if (has_b1)
			ro_read_bus_rows(ro, pages, n, 1);
	}
	return 0;
}

static void ro_join(u8 *raw, const u8 *data, const u8 *oob)
{
	int c;

	for (c = 0; c < J2A_CHUNKS; c++) {
		u8 *dst = raw + c * J2A_CHUNK_RAW;
		const u8 *src = data + c * 4096;

		memcpy(dst, src, J2A_CHUNK_LO);
		memcpy(dst + J2A_CHUNK_LO, oob + c * J2A_CHUNK_META, J2A_CHUNK_META);
		memcpy(dst + J2A_CHUNK_LO + J2A_CHUNK_META, src + J2A_CHUNK_LO,
		       4096 - J2A_CHUNK_LO);
	}
}

static int ro_ddr_data_in(struct ro *ro, struct ro_bus *b, const u8 *buf, u32 len);

static int ro_sdr_transmit(struct ro *ro, struct ro_bus *b, const u8 *raw, u32 len)
{
	unsigned int sector, word;
	int ret;

	if (ro_dma_ok(ro, b, raw, len) && !b->verify_left) {
		ro_sdr_clear(b);
		return ro_ddr_data_in(ro, b, raw, len);
	}
	for (sector = 0; sector < len / RO_SDR_SECTOR; sector++) {
		const u8 *p = raw + sector * RO_SDR_SECTOR;

		if (!(sector % 4)) {
			ro_sdr_clear(b);
			writel(5, b->fmi + FMI_CONFIG);
			writel(RO_SDR_SECTOR << 8 | 4, b->fmi + FMI_PIO_CONFIG);
			writel(5, b->fmi + FMI_CONTROL);
		}
		ret = ro_sdr_fifo(ro, b);
		if (ret)
			return ret;
		/* Order caller writes to raw buffer before MMIO FIFO writes. */
		wmb();
		if (IS_ALIGNED((unsigned long)p, 4)) {
			writesl(b->fmi + FMI_DATA, p, RO_SDR_SECTOR >> 2);
		} else {
			for (word = 0; word < RO_SDR_SECTOR; word += 4)
				writel_relaxed(get_unaligned_le32(p + word), b->fmi + FMI_DATA);
		}
		if (sector % 4 == 3) {
			ret = ro_wait(ro, b->fmi, FMI_STATUS, 2, 2);
			if (ret)
				return ret;
		}
	}
	return 0;
}

static int ro_ddr_data_in(struct ro *ro, struct ro_bus *b, const u8 *buf, u32 len)
{
	u32 off = 0, i, v;
	int ret;

	if (!len || len & 3)
		return -EINVAL;
	/* Only use CDMA TX after RX verification has completed on this bus. */
	if (ro_dma_ok(ro, b, buf, len) && !b->verify_left) {
		dma_addr_t addr = dma_map_single(ro->dev, (void *)buf,
						 J2A_DMA_BODY, DMA_TO_DEVICE);

		if (dma_mapping_error(ro->dev, addr))
			return -ENOMEM;
		ret = ro_dma_run(ro, b, addr, J2A_DMA_BODY, true, 5, 32);
		if (ret != -EIO)
			dma_unmap_single(ro->dev, addr, J2A_DMA_BODY, DMA_TO_DEVICE);
		if (ret)
			return ret == -EAGAIN ? -EIO : ret;
		off = J2A_DMA_BODY;
	}
	for (; off < len; ) {
		u32 bytes = min_t(u32, len - off, 0x400);

		writel(5, b->fmi + FMI_CONFIG);
		writel((bytes << 8 & 0x7fc00) | 1, b->fmi + FMI_PIO_CONFIG);
		writel(5, b->fmi + FMI_CONTROL);
		ret = readl_poll_timeout(b->fmi + FMI_DMA_STATUS, v, v & 0x18, 0, 100000);
		if (ret)
			return ret;
		/* Order caller writes to buf before MMIO FIFO writes. */
		wmb();
		if (IS_ALIGNED((unsigned long)(buf + off), 4)) {
			writesl(b->fmi + FMI_DATA, buf + off, bytes >> 2);
		} else {
			for (i = 0; i < bytes; i += 4)
				writel_relaxed(get_unaligned_le32(buf + off + i),
					       b->fmi + FMI_DATA);
		}
		ret = ro_wait(ro, b->fmi, FMI_STATUS, 2, 2);
		if (ret)
			return ret;
		off += bytes;
	}
	return 0;
}

static int ro_program_status(u8 st)
{
	if (!(st & BIT(6)) || (st & (BIT(0) | BIT(4))))
		return -EIO;
	return 0;
}

/* One 64 GB PPN 1.3 page program; caller holds b->lock. */
static int ro_lane_program(struct ro *ro, unsigned int lane, u32 block, u32 page,
			   const u8 *expected)
{
	const struct ro_geom *g = ro->geom;
	unsigned int bus = lane & 1, idx = lane >> 1;
	unsigned int ce, cau;
	struct ro_bus *b = &ro->bus[bus];
	u32 row, on, if_ctrl;
	u8 st = 0;
	int ret;

	if (atomic_read(&ro->failed))
		return -EIO;
	if (!g->mutable || lane >= g->lanes)
		return -EINVAL;
	ce = idx / g->caus;
	cau = idx % g->caus;
	/* Which blocks may change is the SFTL's decision, from the medium. */
	if (block >= g->blocks || page >= g->pages || !ro_ce_ok(ro, bus, ce))
		return -EINVAL;

	/* Verify target page is erased before putting 0x8a on the bus. */
	ret = ro_lane_page(ro, lane, false, block, page, b->raw, &st);
	if (ret)
		return ret;
	if (!ro_page_erased(ro, st, b->raw))
		return -EEXIST;

	row = page | block << g->page_bits | cau << (g->page_bits + g->block_bits);
	b->program_ok = true;
	if (b->mode == RO_SDR) {
		ro_sdr_reset(b);
		writel(1u << ce, b->fmc + FMC_CE_CTRL);
		ro_sdr_clear(b);
		ret = ro_cmd_addr(ro, b, 0x8a, row, g->row_bytes);
		if (!ret)
			ret = ro_sdr_transmit(ro, b, expected, J2A_RAW);
		if (!ret)
			ret = ro_cmd1(ro, b, 0x17);
		if (!ret)
			ret = ro_cmd1(ro, b, 0x79);
		if (!ret)
			ret = ro_sdr_poll(ro, b, &st);
		if (!ret)
			ret = ro_program_status(st);
		writel(0, b->fmc + FMC_CE_CTRL);
		ro_sdr_reset(b);
	} else if (b->mode == RO_DDR) {
		on = readl(b->fmc + FMC_ON);
		if_ctrl = readl(b->fmc + FMC_IF_CTRL);
		if (on != FMC_ON_DDR) {
			ret = -EIO;
		} else {
			writel(1u << ce, b->fmc + FMC_CE_CTRL);
			ro_clear_irqs(b);
			ret = ro_cmd_addr(ro, b, 0x8a, row, g->row_bytes);
			if (!ret)
				ret = ro_ddr_data_in(ro, b, expected, J2A_RAW);
			if (!ret)
				ret = ro_cmd1(ro, b, 0x17);
			if (!ret)
				ret = ro_cmd1(ro, b, 0x79);
			if (!ret)
				ret = ro_ddr_poll(ro, b, &st);
			if (!ret)
				ret = ro_program_status(st);
			writel(0, b->fmc + FMC_CE_CTRL);
			writel(6, b->fmi + FMI_CONTROL);
			writel(on, b->fmc + FMC_ON);
			writel(if_ctrl, b->fmc + FMC_IF_CTRL);
		}
	} else {
		ret = -ENODEV;
	}
	b->program_ok = false;
	if (ret) {
		atomic_set(&ro->failed, 1);
		dev_err(ro->dev, "PPN program lane %u blk %u pg %u row 0x%06x: st 0x%02x err %d\n",
			lane, block, page, row, st, ret);
		return ret;
	}

	/* Mandatory byte-for-byte readback verification. */
	ret = ro_lane_page(ro, lane, false, block, page, b->raw, &st);
	if (ret || st != PPN_ST_GOOD || memcmp(b->raw, expected, J2A_RAW)) {
		atomic_set(&ro->failed, 1);
		ret = ret ? ret : -EIO;
		dev_err(ro->dev, "PPN readback lane %u blk %u pg %u: st 0x%02x err %d\n",
			lane, block, page, st, ret);
		return ret;
	}
	return 0;
}

static int ro_ppn_program(void *priv, unsigned int bus, unsigned int cau,
			  unsigned int block, unsigned int page,
			  const u8 *data, const u8 *oob)
{
	struct ro *ro = priv;
	u8 *expected;
	int ret;

	if (!ro->geom || !ro->geom->mutable || bus > 1 ||
	    cau >= ro->geom->lanes / 2 || !data || !oob)
		return -EINVAL;
	expected = kmalloc(J2A_RAW, GFP_KERNEL);
	if (!expected)
		return -ENOMEM;
	ro_join(expected, data, oob);
	mutex_lock(&ro->bus[bus].lock);
	ret = ro_lane_program(ro, bus + 2 * cau, block, page, expected);
	mutex_unlock(&ro->bus[bus].lock);
	kfree(expected);
	return ret;
}

/* One 64 GB PPN 1.3 block erase; caller holds b->lock. */
static int ro_lane_erase(struct ro *ro, unsigned int lane, u32 block, bool verify)
{
	const struct ro_geom *g = ro->geom;
	unsigned int bus = lane & 1, idx = lane >> 1;
	unsigned int ce, cau, page;
	struct ro_bus *b = &ro->bus[bus];
	u32 row, on, if_ctrl;
	u8 queued = 0, completed = 0, st = 0;
	int ret;

	if (atomic_read(&ro->failed))
		return -EIO;
	if (!g->mutable || lane >= g->lanes)
		return -EINVAL;
	ce = idx / g->caus;
	cau = idx % g->caus;
	if (block >= g->blocks || !ro_ce_ok(ro, bus, ce))
		return -EINVAL;

	row = block << g->page_bits | cau << (g->page_bits + g->block_bits);
	b->erase_ok = true;
	if (b->mode == RO_SDR) {
		ro_sdr_reset(b);
		writel(1u << ce, b->fmc + FMC_CE_CTRL);
		ro_sdr_clear(b);
		ret = ro_cmd_addr_cmd(ro, b, 0x6a, 0xd7, row, g->row_bytes);
		if (!ret)
			ret = ro_cmd1(ro, b, 0x79);
		if (!ret)
			ret = ro_sdr_poll(ro, b, &queued);
		if (!ret)
			ret = ro_sdr_status(ro, b, &completed);
		if (!ret)
			ret = ro_cmd1(ro, b, 0x77);
		writel(0, b->fmc + FMC_CE_CTRL);
		ro_sdr_reset(b);
	} else if (b->mode == RO_DDR) {
		on = readl(b->fmc + FMC_ON);
		if_ctrl = readl(b->fmc + FMC_IF_CTRL);
		if (on != FMC_ON_DDR) {
			ret = -EIO;
		} else {
			writel(1u << ce, b->fmc + FMC_CE_CTRL);
			ro_clear_irqs(b);
			ret = ro_cmd_addr_cmd(ro, b, 0x6a, 0xd7, row, g->row_bytes);
			if (!ret)
				ret = ro_cmd1(ro, b, 0x79);
			if (!ret)
				ret = ro_ddr_poll(ro, b, &queued);
			if (!ret)
				ret = ro_ddr_status(ro, b, &completed);
			if (!ret)
				ret = ro_cmd1(ro, b, 0x77);
			writel(0, b->fmc + FMC_CE_CTRL);
			writel(6, b->fmi + FMI_CONTROL);
			writel(on, b->fmc + FMC_ON);
			writel(if_ctrl, b->fmc + FMC_IF_CTRL);
		}
	} else {
		ret = -ENODEV;
	}
	b->erase_ok = false;
	/*
	 * CMD 79 returns NAND mutation/queue status: on PPN 1.3 (64 GB j2a),
	 * erase queue status returns 0x64 (BIT(6) ready, BIT(0)|BIT(4) clear),
	 * followed by 0x77 0x7d completion status 0x40 (PPN_ST_GOOD).
	 */
	if (!ret && (ro_program_status(queued) || completed != PPN_ST_GOOD))
		ret = -EIO;
	if (ret) {
		atomic_set(&ro->failed, 1);
		dev_err(ro->dev, "PPN erase lane %u blk %u row 0x%06x: q 0x%02x c 0x%02x err %d\n",
			lane, block, row, queued, completed, ret);
		return ret;
	}

	if (!verify)
		return 0;

	/* Verify every page of the erased block reads back erased. */
	for (page = 0; page < g->pages; page++) {
		ret = ro_lane_page(ro, lane, false, block, page, b->raw, &st);
		if (ret || !ro_page_erased(ro, st, b->raw)) {
			atomic_set(&ro->failed, 1);
			ret = ret ? ret : -EIO;
			dev_err(ro->dev, "PPN erase readback lane %u blk %u pg %u: st 0x%02x err %d\n",
				lane, block, page, st, ret);
			return ret;
		}
	}
	return 0;
}

static int ro_ppn_erase(void *priv, unsigned int bus, unsigned int cau,
			unsigned int block)
{
	struct ro *ro = priv;
	int ret;

	if (!ro->geom || !ro->geom->mutable || bus > 1 ||
	    cau >= ro->geom->lanes / 2)
		return -EINVAL;
	mutex_lock(&ro->bus[bus].lock);
	ret = ro_lane_erase(ro, bus + 2 * cau, block, true);
	mutex_unlock(&ro->bus[bus].lock);
	return ret;
}

struct ro_bus_erase_work {
	struct work_struct work;
	struct ro *ro;
	unsigned int block;
	unsigned int bus;
	u16 lanes;
	unsigned long deadline;
	int ret;
};

static int ro_erase_bus_lanes(struct ro *ro, unsigned int block, u16 lanes,
			      unsigned int bus, unsigned long deadline)
{
	struct ro_bus *b = &ro->bus[bus];
	unsigned int lane;
	int ret = 0;

	mutex_lock(&b->lock);
	for (lane = bus; lane < ro->geom->lanes; lane += 2) {
		if (!(lanes & BIT(lane)))
			continue;
		if (time_after_eq(jiffies, deadline)) {
			ret = -ETIMEDOUT;
			break;
		}
		/*
		 * sftl_erase_verified() reads back all 4096 pages via dual-bus
		 * sftl_block_blank() right after erase_lanes() returns, so do
		 * not read back every page a second time here.
		 */
		ret = ro_lane_erase(ro, lane, block, false);
		if (ret)
			break;
	}
	mutex_unlock(&b->lock);
	return ret;
}

static void ro_erase_bus_worker(struct work_struct *w)
{
	struct ro_bus_erase_work *ew = container_of(w, struct ro_bus_erase_work, work);

	ew->ret = ro_erase_bus_lanes(ew->ro, ew->block, ew->lanes, ew->bus, ew->deadline);
}

static int ro_ppn_erase_lanes(void *priv, unsigned int block, u16 lanes,
			      unsigned long deadline)
{
	struct ro *ro = priv;
	struct ro_bus_erase_work b1;
	bool has_b0, has_b1;
	int ret0 = 0, ret1 = 0;

	if (!ro->geom || !ro->geom->mutable || !lanes ||
	    (lanes & ~((1u << ro->geom->lanes) - 1)))
		return -EINVAL;
	has_b0 = (lanes & 0x5555u) != 0;
	has_b1 = (lanes & 0xaaaau) != 0;
	if (has_b0 && has_b1 && ro->wq) {
		INIT_WORK_ONSTACK(&b1.work, ro_erase_bus_worker);
		b1.ro = ro;
		b1.block = block;
		b1.bus = 1;
		b1.lanes = lanes;
		b1.deadline = deadline;
		b1.ret = 0;
		ro_queue_peer(ro->wq, &b1.work);
		ret0 = ro_erase_bus_lanes(ro, block, lanes, 0, deadline);
		flush_work(&b1.work);
		ret1 = b1.ret;
		destroy_work_on_stack(&b1.work);
	} else {
		if (has_b0)
			ret0 = ro_erase_bus_lanes(ro, block, lanes, 0, deadline);
		if (!ret0 && has_b1)
			ret1 = ro_erase_bus_lanes(ro, block, lanes, 1, deadline);
	}
	return ret0 ? ret0 : ret1;
}

static int ro_sftl_init(struct ro *ro)
{
	struct apple_ppn provider = {
		.dev = ro->dev, .ops = &ro_ppn_ops, .priv = ro, .access = &ro_ppn_access,
		.buses = 2, .caus = ro->geom->lanes / 2, .blocks = ro->geom->blocks,
		.pages = ro->geom->pages, .page_size = J2A_DATA, .oob_size = J2A_OOB,
		.clean_by_status = ro->geom->clean_by_status,
	};
	struct platform_device *pdev;

	apple_ppn_access_init(&ro_ppn_access);
	INIT_WORK(&ro->fmiss_jobs[0].work, ro_fmiss_worker);
	INIT_WORK(&ro->fmiss_jobs[1].work, ro_fmiss_worker);
	ro_ppn_ops.read_page = ro_ppn_read;
	ro_ppn_ops.read_pages = ro_ppn_read_pages;
	ro_ppn_ops.program_page = NULL;
	ro_ppn_ops.erase_block = NULL;
	ro_ppn_ops.erase_lanes = NULL;
	if (ro->geom->mutable) {
		ro_ppn_ops.program_page = ro_ppn_program;
		ro_ppn_ops.erase_block = ro_ppn_erase;
		ro_ppn_ops.erase_lanes = ro_ppn_erase_lanes;
	}
	pdev = platform_device_register_data(ro->dev, "apple-sftl", PLATFORM_DEVID_AUTO,
					     &provider, sizeof(provider));
	if (IS_ERR(pdev))
		return PTR_ERR(pdev);
	dev_info(ro->dev, "%s PPN provider registered for the SFTL (dual-bus read_pages%s)\n",
		 ro_ppn_ops.program_page ? "program and erase" : "read-only",
		 ro_ppn_ops.erase_lanes ? " + erase_lanes" : "");
	return 0;
}
#else
static int ro_sftl_init(struct ro *ro)
{
	return 0;	/* no SFTL disk without CONFIG_MTD_APPLE_SFTL; the MTDs stay */
}
#endif

static void ro_destroy_wq(void *wq)
{
	destroy_workqueue(wq);
}

static void ro_dma_init(struct platform_device *pdev, struct ro *ro)
{
	struct device *dev = &pdev->dev;
	struct resource *cdma, *res;
	u32 pair[2 * RO_BUSES];
	int i;

	cdma = platform_get_resource(pdev, IORESOURCE_MEM, 7);
	if (!cdma || of_property_read_u32_array(dev->of_node, "apple,dma-channels",
						pair, ARRAY_SIZE(pair))) {
		dev_info(dev, "no CDMA in the node: page data by PIO\n");
		return;
	}
	for (i = 0; i < RO_BUSES; i++)
		if (!pair[2 * i] || pair[2 * i + 1] > 0x3f ||
		    CDMA_CH(pair[2 * i] + 1) > resource_size(cdma)) {
			dev_warn(dev, "bad apple,dma-channels: page data by PIO\n");
			return;
		}
	if (dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32)))
		return;
	/* Shared with audio-controller@4190000: map without claiming. */
	ro->cdma = devm_ioremap(dev, cdma->start, resource_size(cdma));
	if (!ro->cdma)
		return;
	ro->cdma_size = resource_size(cdma);
	for (i = 0; i < RO_BUSES; i++) {
		struct ro_bus *b = &ro->bus[i];

		res = platform_get_resource(pdev, IORESOURCE_MEM, i * 3);
		b->fifo = res->start + FMI_DATA;
		b->dma_ch = pair[2 * i];
		b->dma_req = pair[2 * i + 1];
		b->verify_left = RO_DMA_VERIFY;
		b->verify = devm_kmalloc(dev, J2A_RAW, GFP_KERNEL);
		b->cmds = dmam_alloc_coherent(dev, CDMA_CMD_BYTES, &b->cmds_bus,
					      GFP_KERNEL);
		if (!b->verify || !b->cmds) {
			ro->bus[0].cmds = NULL;
			ro->bus[1].cmds = NULL;
			dev_warn(dev, "no CDMA memory: page data by PIO\n");
			return;
		}
		memset(b->cmds, 0, CDMA_CMD_BYTES);
		dev_info(dev, "bus %d: CDMA v4 ch %u, req %u, FIFO 0x%08x\n",
			 i, b->dma_ch, b->dma_req, b->fifo);
	}
	dev_info(dev, "CDMA channel clocks 0x%08x\n",
		 readl(ro->cdma + CDMA_CLK_STATUS));

	for (i = 0; i < RO_BUSES; i++) {
		struct ro_bus *b = &ro->bus[i];
		struct ro_multi *m;
		unsigned int stream;

		if (b->dma_req + 1 > 0x3f ||
		    CDMA_CH(b->dma_ch + 2) > ro->cdma_size)
			continue;
		res = platform_get_resource(pdev, IORESOURCE_MEM, 8 + i);
		if (!res || resource_size(res) < SEQ_RAM + 0x100)
			continue;
		b->seq = devm_ioremap_resource(dev, res);
		if (IS_ERR(b->seq)) {
			b->seq = NULL;
			continue;
		}
		m = devm_kzalloc(dev, sizeof(*m), GFP_KERNEL);
		b->fmiss_data = devm_kmalloc(dev, J2A_DATA, GFP_KERNEL);
		b->fmiss_oob = devm_kmalloc(dev, J2A_OOB, GFP_KERNEL);
		if (!m || !b->fmiss_data || !b->fmiss_oob) {
			b->seq = NULL;
			continue;
		}
		m->desc[0] = dmam_alloc_coherent(dev, RO_FMISS_DESC_BYTES,
						 &m->desc_addr[0], GFP_KERNEL);
		m->desc[1] = dmam_alloc_coherent(dev, 1024, &m->desc_addr[1], GFP_KERNEL);
		m->meta = dmam_alloc_coherent(dev, RO_FMISS_MAX_PAGES * J2A_OOB,
					      &m->meta_addr, GFP_KERNEL);
		b->discard_buf = dmam_alloc_coherent(dev, 4096, &b->discard_dma, GFP_KERNEL);
		if (!m->desc[0] || !m->desc[1] || !m->meta || !b->discard_buf) {
			b->seq = NULL;
			continue;
		}
		memset(m->desc[0], 0, RO_FMISS_DESC_BYTES);
		memset(m->desc[1], 0, 1024);
		b->multi = m;
		b->fmiss_verify_left = RO_FMISS_VERIFY;
		b->seq_clock = ro_gates_on(ro) ? readl(b->seq + SEQ_CLOCK) : 0;
		if (b->seq_clock < 50000000 || b->seq_clock > 400000000)
			b->seq_clock = 200000000;
		b->delay100 = SEQ_DELAY | ((b->seq_clock / 1000) * 100 / 1000000);
		b->delay60 = SEQ_DELAY | ((b->seq_clock / 1000) * 60 / 1000000);
		for (stream = 0; stream < 2; stream++) {
			struct ro_dma_irq *line = &b->dma_irq[stream];
			int irq = platform_get_irq_optional(pdev, 2 + i * 2 + stream);

			if (irq <= 0)
				continue;
			init_completion(&line->done);
			irq_set_status_flags(irq, IRQ_DISABLE_UNLAZY);
			if (!devm_request_irq(dev, irq, ro_dma_irq_handler,
					      IRQF_NO_AUTOEN, "apple-h2fmi-ro-cdma", line))
				line->irq = irq;
		}
		dev_info(dev, "bus %d: FMISS sequencer @%pa clk %u Hz IRQs %d/%d\n",
			 i, &res->start, b->seq_clock,
			 b->dma_irq[0].irq, b->dma_irq[1].irq);
	}
}

static int ro_probe(struct platform_device *pdev)
{
	struct ro *ro;
	struct resource *r;
	int i, ret;

	ro = devm_kzalloc(&pdev->dev, sizeof(*ro), GFP_KERNEL);
	if (!ro)
		return -ENOMEM;
	ro->dev = &pdev->dev;
	mutex_init(&ro->lock);
	mutex_init(&ro->fmiss_lock);
	for (i = 0; i < RO_BUSES; i++)
		mutex_init(&ro->bus[i].lock);
	ro->wq = alloc_workqueue("apple-h2fmi-ro", WQ_MEM_RECLAIM | WQ_HIGHPRI, 1);
	if (!ro->wq)
		return -ENOMEM;
	ret = devm_add_action_or_reset(&pdev->dev, ro_destroy_wq, ro->wq);
	if (ret)
		return ret;
	ro->res = devm_kzalloc(&pdev->dev, RO_RESULT_MAX, GFP_KERNEL);
	if (!ro->res)
		return -ENOMEM;
	if (of_property_read_u32(pdev->dev.of_node, "apple,ce-bitmap", &ro->ce_bitmap))
		return dev_err_probe(&pdev->dev, -EINVAL, "no apple,ce-bitmap\n");

	for (i = 0; i < RO_BUSES; i++) {
		struct ro_bus *b = &ro->bus[i];

		b->fmi = devm_platform_ioremap_resource(pdev, i * 3 + 0);
		if (IS_ERR(b->fmi))
			return PTR_ERR(b->fmi);
		b->fmc = devm_platform_ioremap_resource(pdev, i * 3 + 1);
		if (IS_ERR(b->fmc))
			return PTR_ERR(b->fmc);
		b->ecc = devm_platform_ioremap_resource(pdev, i * 3 + 2);
		if (IS_ERR(b->ecc))
			return PTR_ERR(b->ecc);
	}
	/* The PMGR window is shared with the clock-gate drivers: map, don't claim. */
	r = platform_get_resource(pdev, IORESOURCE_MEM, 6);
	if (!r || resource_size(r) < 4 * RO_GATES)
		return dev_err_probe(&pdev->dev, -EINVAL, "no PMGR power-state window\n");
	ro->ps = devm_ioremap(&pdev->dev, r->start, resource_size(r));
	if (!ro->ps)
		return -ENOMEM;

	ro_dma_init(pdev, ro);

	platform_set_drvdata(pdev, ro);
	/* Bring the bus up now and publish the read-only MTDs, then the
	 * read-only SFTL disk on top of the same checked bring-up. */
	ret = ro_mtd_init(ro);
	if (ret) {
		dev_err(&pdev->dev, "no MTDs (%d)\n", ret);
		return 0;
	}
	ret = ro_sftl_init(ro);
	if (ret)
		dev_err(&pdev->dev, "no SFTL provider (%d)\n", ret);
	return 0;
}

static void ro_shutdown(struct platform_device *pdev)
{
	struct ro *ro = platform_get_drvdata(pdev);
	unsigned int i, stream;

	if (!ro)
		return;
	for (i = 0; i < RO_BUSES; i++) {
		struct ro_bus *b = &ro->bus[i];

		/* Held through shutdown so no worker starts another transfer. */
		mutex_lock(&b->lock);
		if (ro->cdma && b->cmds) {
			ro_cdma_cancel(ro, b->dma_ch);
			if (CDMA_CH(b->dma_ch + 2) <= ro->cdma_size)
				ro_cdma_cancel(ro, b->dma_ch + 1);
		}
		for (stream = 0; stream < 2; stream++)
			if (b->dma_irq[stream].irq > 0)
				disable_irq(b->dma_irq[stream].irq);
		if (b->mode == RO_SDR)
			ro_sdr_clear(b);
		else if (b->mode == RO_DDR)
			ro_clear_irqs(b);
	}
}

static const struct of_device_id ro_of_match[] = {
	{ .compatible = "apple,s5l8945x-fmi" },
	{ }
};
MODULE_DEVICE_TABLE(of, ro_of_match);

static struct platform_driver ro_driver = {
	.probe = ro_probe,
	.shutdown = ro_shutdown,
	.driver = {
		.name = "apple-h2fmi-ro",
		.of_match_table = ro_of_match,
		/* the MTDs and the SFTL provider are never torn down */
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(ro_driver);

MODULE_DESCRIPTION("Read-only access to the Apple S5L8945X H2FMI / PPN NAND");
MODULE_LICENSE("GPL");
