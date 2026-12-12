// SPDX-License-Identifier: GPL-2.0-only
/*
 * TB8703N-M178: read-only autopsy of the lk2nd simplefb scanout chain.
 *
 * Under the TB8703N-M49 KMS deferral the user still sees a lit backlight
 * over black glass even though TB8703N-M176 holds the GCC link-clock
 * branches enabled.  Live clk_summary on such sessions shows the entire
 * DSI0 PLL subtree at rate 0 (DEC_START reads back 0), which no software
 * path writes after the M176 claim - so either the lk2nd handoff arrives
 * already dead, or some Linux-side power/reset event wipes the MDSS block
 * in the first seconds.  This tracer answers WHEN with raw register
 * snapshots: one at subsys_initcall (before any display driver probes)
 * and a decaying schedule of follow-ups past clk_disable_unused (~2.3 s),
 * genpd cleanup and regulator_late_cleanup (+30 s).
 *
 * Strictly read-only.  Every MDSS-domain access is gated on the MDSS
 * GDSC PWR_ON bit and the gcc_mdss_ahb CBCR CLK_OFF bit so a powered-down
 * domain can never be touched (G1-TLMM-SKIPGPIO abort family caution).
 */

#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/kthread.h>
#include <linux/ktime.h>
#include <linux/hrtimer.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/dma-fence.h>
#include <linux/dma-mapping.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/gfp.h>
#include <linux/list.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/sizes.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/sync_file.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <asm/cacheflush.h>
#include <dt-bindings/clock/qcom,gcc-msm8953.h>

#define M178_GCC_MDSS_PAGE	0x0184d000	/* GCC + 0x4d000 */
#define M178_MDSS_BCR		0x074		/* GCC_MDSS_BCR (block reset) */
#define M178_GDSCR		0x078		/* mdss_gdsc GDSCR */
#define M178_AHB_CBCR		0x07c
#define M178_AXI_CBCR		0x080
#define M178_PCLK0_CBCR		0x084
#define M178_MDP_CBCR		0x088
#define M178_VSYNC_CBCR		0x090
#define M178_BYTE0_CBCR		0x094
#define M178_ESC0_CBCR		0x098

#define M178_INTF1_BASE		0x01a6b800	/* MDP 0x1a01000 + INTF_1 0x6a800 */
#define M178_INTF_TIMING_EN	0x000
#define M178_INTF_CONFIG	0x004	/* bit31 = programmable fetch en */
#define M178_INTF_FRAME_COUNT	0x0ac
#define M178_INTF_LINE_COUNT	0x0b0
#define M178_INTF_PROG_FETCH	0x170

/*
 * DSI-6G register block: HW_VERSION sits at +0x000 and every dsi.xml
 * offset is shifted by DSI_6G_REG_SHIFT(4).  The M180 log analysis was
 * initially misled by this: "DSI_CTRL=10040002" was really the constant
 * HW_VERSION (v1.4.1) and the true DSI_CTRL (+0x004) went 0x1f3 -> 0 at
 * the kill, i.e. the controller register file was wiped too.
 */
#define M178_DSI0_BASE		0x01a94000
#define M178_DSI_HWVER		0x000
#define M178_DSI_CTRL		0x004
#define M178_DSI_STATUS0	0x008
#define M178_DSI_FIFO_STATUS	0x00c

#define M178_PHY_CMN_BASE	0x01a94400
#define M178_CMN_GLBL_TEST	0x018
#define M178_CMN_PLL_CNTRL	0x048

#define M178_PLL_BASE		0x01a94800
#define M178_PLL_VREF_CFG1	0x05c
#define M178_PLL_DEC_START	0x090
#define M178_PLL_FRAC1		0x0b4
#define M178_PLL_FRAC2		0x0b8
#define M178_PLL_FRAC3		0x0bc
#define M178_PLL_READY		0x0cc

#define M178_CBCR_CLK_OFF	BIT(31)
#define M178_GDSC_PWR_ON	BIT(31)

static void __iomem *m178_gcc;
static void __iomem *m178_intf1;
static void __iomem *m178_dsi;
static void __iomem *m178_cmn;
static void __iomem *m178_pll;

static void m178_dump(const char *tag)
{
	u32 gdscr, ahb, axi, pclk0, mdp, vsync, byte0, esc0;
	bool powered;

	gdscr = readl_relaxed(m178_gcc + M178_GDSCR);
	ahb   = readl_relaxed(m178_gcc + M178_AHB_CBCR);
	axi   = readl_relaxed(m178_gcc + M178_AXI_CBCR);
	pclk0 = readl_relaxed(m178_gcc + M178_PCLK0_CBCR);
	mdp   = readl_relaxed(m178_gcc + M178_MDP_CBCR);
	vsync = readl_relaxed(m178_gcc + M178_VSYNC_CBCR);
	byte0 = readl_relaxed(m178_gcc + M178_BYTE0_CBCR);
	esc0  = readl_relaxed(m178_gcc + M178_ESC0_CBCR);

	pr_info("TB8703N-M178[%s]: GDSCR=%08x AHB=%08x AXI=%08x MDP=%08x PCLK0=%08x BYTE0=%08x ESC0=%08x VSYNC=%08x\n",
		tag, gdscr, ahb, axi, mdp, pclk0, byte0, esc0, vsync);

	powered = (gdscr & M178_GDSC_PWR_ON) && !(ahb & M178_CBCR_CLK_OFF);
	if (!powered) {
		pr_info("TB8703N-M178[%s]: MDSS unpowered/unclocked - skipping block reads\n",
			tag);
		return;
	}

	{
		u32 en  = readl_relaxed(m178_intf1 + M178_INTF_TIMING_EN);
		u32 fc  = readl_relaxed(m178_intf1 + M178_INTF_FRAME_COUNT);
		u32 lc1 = readl_relaxed(m178_intf1 + M178_INTF_LINE_COUNT);
		u32 lc2;
		u32 ctrl, st0, fifo, glbl, pllcn, vref, dec, f1, f2, f3, rdy;

		udelay(200);
		lc2 = readl_relaxed(m178_intf1 + M178_INTF_LINE_COUNT);

		ctrl = readl_relaxed(m178_dsi + M178_DSI_CTRL);
		st0  = readl_relaxed(m178_dsi + M178_DSI_STATUS0);
		fifo = readl_relaxed(m178_dsi + M178_DSI_FIFO_STATUS);

		glbl  = readl_relaxed(m178_cmn + M178_CMN_GLBL_TEST);
		pllcn = readl_relaxed(m178_cmn + M178_CMN_PLL_CNTRL);

		vref = readl_relaxed(m178_pll + M178_PLL_VREF_CFG1);
		dec  = readl_relaxed(m178_pll + M178_PLL_DEC_START);
		f1   = readl_relaxed(m178_pll + M178_PLL_FRAC1);
		f2   = readl_relaxed(m178_pll + M178_PLL_FRAC2);
		f3   = readl_relaxed(m178_pll + M178_PLL_FRAC3);
		rdy  = readl_relaxed(m178_pll + M178_PLL_READY);

		pr_info("TB8703N-M178[%s]: INTF1_EN=%x FC=%u LC=%u/%u CTRL=%08x ST0=%08x FIFO=%08x GLBL=%02x PLLCN=%02x VREF=%02x DEC=%02x FRAC=%02x.%02x.%02x RDY=%02x\n",
			tag, en, fc, lc1, lc2, ctrl, st0, fifo,
			glbl, pllcn, vref, dec, f1, f2, f3, rdy);
	}
}

/*
 * TB8703N-M181: high-rate change detector.  The m180a boot bracketed the
 * scanout kill between t=1.465s and t=1.673s: real DSI_CTRL 0x1f3 -> 0,
 * PHY CMN + PLL registers to POR (DEC 5e -> 0, RDY 2f -> 0), all MDSS CXC
 * branches transiently CLK_OFF, while the GDSC stayed PWR_ON.  Suspects
 * logged inside that bracket: cpr4pd probe (1.471), rpm regulator
 * constraint application (1.496-1.503), gcc clk/gdsc registration
 * (1.508+), qcom_scm probe (1.537) and iommu secure ptbl init (1.5439).
 * A 2 ms sampler that prints only on change pins the kill tightly enough
 * to separate them.  Companion one-shot prints live in qcom_scm.c,
 * gdsc.c and qcom_smd-regulator.c (same M181 tag).
 */
#define M181_WIN_START_MS	500
#define M181_WIN_END_MS		2600
#define M181_PERIOD_NS		(1 * NSEC_PER_MSEC)
#define M181_MAX_PRINTS		220

static struct hrtimer m181_timer;
static u32 m181_prev[10];
static bool m181_have_prev;
static unsigned int m181_prints;

static enum hrtimer_restart m181_poll(struct hrtimer *t)
{
	s64 now_ms = ktime_to_ms(ktime_get());
	u32 cur[10];
	bool powered;

	if (now_ms > M181_WIN_END_MS)
		return HRTIMER_NORESTART;

	hrtimer_forward_now(t, ns_to_ktime(M181_PERIOD_NS));

	if (now_ms < M181_WIN_START_MS)
		return HRTIMER_RESTART;

	cur[0] = readl_relaxed(m178_gcc + M178_GDSCR);
	cur[1] = readl_relaxed(m178_gcc + M178_AHB_CBCR);
	cur[2] = readl_relaxed(m178_gcc + M178_PCLK0_CBCR);
	cur[3] = readl_relaxed(m178_gcc + M178_BYTE0_CBCR);
	cur[9] = readl_relaxed(m178_gcc + M178_MDSS_BCR);

	powered = (cur[0] & M178_GDSC_PWR_ON) && !(cur[1] & M178_CBCR_CLK_OFF) &&
		  !(cur[9] & BIT(0));
	if (powered) {
		cur[4] = readl_relaxed(m178_dsi + M178_DSI_CTRL);
		cur[5] = readl_relaxed(m178_cmn + M178_CMN_GLBL_TEST);
		cur[6] = readl_relaxed(m178_cmn + M178_CMN_PLL_CNTRL);
		cur[7] = readl_relaxed(m178_pll + M178_PLL_DEC_START);
		cur[8] = readl_relaxed(m178_pll + M178_PLL_READY);
	} else {
		/* sentinel marks the unpowered window as its own state */
		cur[4] = cur[5] = cur[6] = cur[7] = cur[8] = 0xdead0000;
	}

	if (!m181_have_prev || memcmp(cur, m181_prev, sizeof(cur))) {
		if (m181_prints < M181_MAX_PRINTS) {
			pr_info("TB8703N-M181: BCR=%08x GDSCR=%08x AHB=%08x PCLK0=%08x BYTE0=%08x CTRL=%08x GLBL=%08x PLLCN=%08x DEC=%08x RDY=%08x\n",
				cur[9], cur[0], cur[1], cur[2], cur[3], cur[4],
				cur[5], cur[6], cur[7], cur[8]);
			m181_prints++;
		}
		memcpy(m181_prev, cur, sizeof(cur));
		m181_have_prev = true;
	}

	return HRTIMER_RESTART;
}

static struct delayed_work m178_work;
static const unsigned int m178_sched_ms[] = {
	250, 250, 100, 100, 100, 100, 100, 100, 100, 100,
	100, 100, 100, 100, 100, 100, 100, 100, 100, 100,
	100, 100, 100, 100, 250, 250, 500, 1000, 2000, 4000,
	8000, 15000, 30000, 60000,
};
static unsigned int m178_step;

static void m178_worker(struct work_struct *work)
{
	char tag[24];

	scnprintf(tag, sizeof(tag), "t%lldms", ktime_to_ms(ktime_get()));
	m178_dump(tag);

	if (m178_step < ARRAY_SIZE(m178_sched_ms))
		schedule_delayed_work(&m178_work,
				msecs_to_jiffies(m178_sched_ms[m178_step++]));
}

static int __init m178_init(void)
{
	if (!strstr(saved_command_line, "lk2nd.pass-simplefb") ||
	    strstr(saved_command_line, "lk2nd.m102=1"))
		return 0;

	m178_gcc   = ioremap(M178_GCC_MDSS_PAGE, SZ_4K);
	m178_intf1 = ioremap(M178_INTF1_BASE, SZ_1K);
	m178_dsi   = ioremap(M178_DSI0_BASE, SZ_256);
	m178_cmn   = ioremap(M178_PHY_CMN_BASE, SZ_256);
	m178_pll   = ioremap(M178_PLL_BASE, SZ_256);
	if (!m178_gcc || !m178_intf1 || !m178_dsi || !m178_cmn || !m178_pll) {
		pr_warn("TB8703N-M178: ioremap failed, tracer disabled\n");
		return 0;
	}

	m178_dump("entry");

	INIT_DELAYED_WORK(&m178_work, m178_worker);
	schedule_delayed_work(&m178_work, msecs_to_jiffies(m178_sched_ms[0]));
	m178_step = 1;

	hrtimer_init(&m181_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	m181_timer.function = m181_poll;
	hrtimer_start(&m181_timer, ns_to_ktime(M181_PERIOD_NS),
		      HRTIMER_MODE_REL);
	return 0;
}
subsys_initcall(m178_init);

/*
 * TB8703N-M184: with the M183 BCR-skip the lk2nd scanout finally survives
 * mdss_probe - and then clk_disable_unused (late_initcall_sync) gates
 * gcc_mdss_{ahb,axi,mdp,vsync}, which nothing claims while TB8703N-M49
 * defers the DPU bind.  Gating the MDP core/AXI clocks mid-fetch wedges
 * the bus (m183a rebooted to fastboot right around that point, twice).
 * TB8703N-M176 already claims byte0/pclk0/esc0 from the DSI host; claim
 * the remaining scanout clocks here at late_initcall, which is guaranteed
 * to run before the late_initcall_sync clock sweep.
 */
/*
 * TB8703N-M186: fix the R<->B color swap on the preserved lk2nd scanout.
 *
 * With M183+M185 the user finally has photons (eyes-confirmed 2026-08-16),
 * but every color is R/B-swapped: LOS teal (0,105,115) renders as olive
 * (115,105,0).  Byte-level proof: Android's fb HAL writes the client
 * target into fb0 in R,G,B,X memory order (screencap RGB == fb0 bytes
 * verbatim), while lk2nd programmed the fetching SSPP for XRGB8888
 * (B,G,R,X memory order, SRC_UNPACK {C1,C0,C2,C3} = 0x03020001).
 *
 * lk2nd itself cannot be changed without flashing (banned), and the
 * vendor gralloc/fb HAL lives on eMMC.  But the SSPP unpack pattern is a
 * plain double-buffered MDP register: rewrite it to the XBGR pattern
 * {C2,C0,C1,C3} = 0x03010002 (R,G,B,X memory order - exactly what
 * Android writes) and latch with a CTL FLUSH.  SRC_FORMAT is identical
 * for XRGB/XBGR (4x BPC8, no alpha), so nothing else changes.
 * Only pipes whose SRC0_ADDR is the known simplefb PA are touched.
 */
#define M186_MDP_PA		0x01a01000
/* TB8703N-M202: window covers LM0 @ +0x44000 (was 0x40000 - reading
 * LM0 through the smaller map faulted in m195_flip_init and panicked
 * the 02:02Z/02:05Z m202a boots straight back to fastboot).  0x89000
 * is the full mdp5 block per the DT (display-controller@1a01000). */
#define M186_MDP_WIN		0x89000
#define M186_FB_PA		0x90001000
#define M186_SRC0_ADDR		0x014
#define M186_SRC_FORMAT		0x030
#define M186_SRC_UNPACK		0x034
#define M186_CTL_FLUSH		0x018
#define M186_UNPACK_XRGB	0x03020001	/* B,G,R,X in memory (lk2nd) */
#define M186_UNPACK_XBGR	0x03010002	/* R,G,B,X in memory (Android) */

static int __init m186_rbswap(void)
{
	static const struct { const char *name; u32 base; u32 flush; } pipes[] = {
		{ "VIG0", 0x04000, BIT(0)  },
		{ "RGB0", 0x14000, BIT(3)  },
		{ "RGB1", 0x16000, BIT(4)  },
		{ "DMA0", 0x24000, BIT(11) },
	};
	static const u32 ctls[] = { 0x01000, 0x01200, 0x01400 };
	void __iomem *mdp;
	u32 flush_mask = 0;
	unsigned int i;

	if (!strstr(saved_command_line, "lk2nd.pass-simplefb") ||
	    strstr(saved_command_line, "lk2nd.m102=1"))
		return 0;

	/* MDSS must be powered+clocked (M179/M183/M184 hold it that way) */
	if (!m178_gcc ||
	    !(readl_relaxed(m178_gcc + M178_GDSCR) & M178_GDSC_PWR_ON) ||
	    (readl_relaxed(m178_gcc + M178_AHB_CBCR) & M178_CBCR_CLK_OFF)) {
		pr_warn("TB8703N-M186: MDSS unpowered, rbswap skipped\n");
		return 0;
	}

	mdp = ioremap(M186_MDP_PA, M186_MDP_WIN);
	if (!mdp) {
		pr_warn("TB8703N-M186: ioremap failed\n");
		return 0;
	}

	for (i = 0; i < ARRAY_SIZE(pipes); i++) {
		u32 addr   = readl_relaxed(mdp + pipes[i].base + M186_SRC0_ADDR);
		u32 fmt    = readl_relaxed(mdp + pipes[i].base + M186_SRC_FORMAT);
		u32 unpack = readl_relaxed(mdp + pipes[i].base + M186_SRC_UNPACK);

		pr_info("TB8703N-M186: %s addr=%08x fmt=%08x unpack=%08x\n",
			pipes[i].name, addr, fmt, unpack);

		if (addr != M186_FB_PA)
			continue;
		if (unpack == M186_UNPACK_XBGR) {
			pr_info("TB8703N-M186: %s already XBGR\n", pipes[i].name);
			continue;
		}
		if (unpack != M186_UNPACK_XRGB) {
			pr_warn("TB8703N-M186: %s unexpected unpack %08x, not touching\n",
				pipes[i].name, unpack);
			continue;
		}

		writel_relaxed(M186_UNPACK_XBGR,
			       mdp + pipes[i].base + M186_SRC_UNPACK);
		flush_mask |= pipes[i].flush;
		pr_info("TB8703N-M186: %s unpack XRGB->XBGR queued\n",
			pipes[i].name);
	}

	if (flush_mask) {
		/*
		 * Latch on every CTL: FLUSH bits for pipes a CTL does not
		 * drive are no-ops, and we log LAYER0 of each CTL so the
		 * owning path is identifiable post-hoc.
		 */
		for (i = 0; i < ARRAY_SIZE(ctls); i++) {
			u32 layer0 = readl_relaxed(mdp + ctls[i] + 0x000);

			pr_info("TB8703N-M186: CTL%u layer0=%08x flush<=%08x\n",
				i, layer0, flush_mask);
			writel(flush_mask, mdp + ctls[i] + M186_CTL_FLUSH);
		}
		pr_info("TB8703N-M186: R/B swap applied to live scanout\n");
	} else {
		pr_info("TB8703N-M186: no pipe matched fb=%08x, nothing done\n",
			M186_FB_PA);
	}

	iounmap(mdp);
	return 0;
}
late_initcall_sync(m186_rbswap);

/*
 * TB8703N-M195: tear-free page flipping for the preserved lk2nd scanout.
 *
 * The copy-post composer (SPEC-COMPOSER-01) writes straight into the live
 * scanout buffer at an arbitrary phase relative to the INTF raster, and
 * the M193 4-band parallel copy paints four regions at once - the user
 * sees tear lines.  SurfaceFlinger's vsync is a free-running software
 * model ("No Last HW vsync"), so no userspace timing discipline can fix
 * this against the real panel.
 *
 * The MDP SSPP SRC0_ADDR is a double-buffered register: a write followed
 * by a CTL FLUSH latches at the next vsync boundary, atomically.  So:
 * allocate a second, Linux-owned framebuffer (the M185 IDENTITY domain
 * means the MDP fetches physical addresses directly - any DRAM page
 * works), let the composer copy into the OFFSCREEN buffer at full speed
 * and then flip.  Zero tearing by construction, no beam racing needed.
 *
 * Userspace contract (/dev/tb8703n_scanout, used by the minigbm fb HAL):
 *  - mmap                offscreen buffer, write-combined
 *  - GET_INFO            back-buffer PA/size, displayed index, INTF1
 *                        frame/line count, flush-pending state
 *  - FLIP(0|1)           show front (lk2nd fb) or back buffer; waits for
 *                        any previous flip to latch first, then queues
 *                        SRC0_ADDR + CTL FLUSH and returns (non-blocking
 *                        with respect to the new flip's own latch)
 *  - WAIT_LATCH          block (<=50 ms) until the queued flip latched,
 *                        i.e. the other buffer is truly offscreen
 *  - WAIT_VSYNC          block until INTF1 FRAME_COUNT advances
 *
 * Latch detection is belt-and-suspenders: CTL_FLUSH readback returns the
 * still-pending flush mask on MDP5 (bits clear when latched), and the
 * INTF1 frame counter advancing past the value sampled at flush-write
 * time implies a vsync boundary passed.  Either condition counts.
 *
 * The buffers live in the DTS no-map carveout tb8703n-fb2@93200000
 * (order-12 buddy allocations exceed MAX_PAGE_ORDER, CMA is off, and a
 * no-map region has no cached linear-map alias to worry about) - the
 * exact same contract as the lk2nd front buffer at 0x90001000.
 *
 * TB8703N-M197 extends this to ZERO-COPY GPU scanout: the carveout holds
 * three buffers (slot n @ +n*0x900000), each exportable as a dma-buf
 * (EXPORT_BUF) that minigbm hands to SurfaceFlinger as the HW_FB client
 * target - Freedreno renders straight into scanout memory and post()
 * only flips (LOOKUP_BUF identifies a posted dma-buf).  FLIP targets:
 * 0 = lk2nd front, 1..3 = carveout slot 0..2.  Because the GPU renders
 * with a 64-pixel-aligned stride (1216 px = 4864 B) while the lk2nd
 * front buffer scans out at 4800 B, the FLIP arg carries the stride:
 * bits [7:0] = target, bits [23:8] = stride in bytes (0 = 4800 legacy).
 *
 * TB8703N-M200 adds a second slot pool (tb8703n-fb3@a0000000, 3 more
 * 0x900000 slots) for APP render targets: when SurfaceFlinger's output
 * is a single opaque fullscreen layer, the mini-HWC flips the app
 * buffer directly and the GLES composition pass disappears.  App slots
 * are handed out by ALLOC_APP_BUF (first slot with no live dma-buf);
 * the slot returns to the pool when the last dma-buf reference dies,
 * so app buffer queues recycle naturally.  FLIP targets extend to
 * 0 = lk2nd front, 1..3 = fb2 slot 0..2, 4..6 = fb3 slot 3..5.
 *
 * TB8703N-M202 is the multi-plane extension: FLIP_MULTI stages up to
 * three MORE carveout layers above the base through the idle SSPPs
 * (RGB1, VIG0, DMA0 - msm8x53 has exactly these plus RGB0/CURSOR0)
 * into LM0 blend stages 0..2, with premultiplied per-pixel alpha or
 * opaque REPLACE per layer.  This is the same composition the stock
 * 4.9/mdss HWC runs for launcher/statusbar/navbar stacks - blending
 * moves from the GPU (SF GLES pass) to the MDP mixer, which is the
 * structural 2x-write deficit identified in perf-rootcause.  The base
 * layer stays on the lk2nd pipe (RGB0 @ STAGE_BASE); upper layers are
 * positioned 1:1 (no scaling: RGB1/DMA0 cannot scale) via OUT_XY.
 * One CTL_FLUSH latches the whole stack atomically at vsync.  A plain
 * FLIP (including the flip-front warm-reboot quiesce) tears the extra
 * stages down and restores the exact lk2nd single-pipe configuration
 * captured at init, so every safety contract (M183 quiesce, watchdog
 * reset, keepalive re-arm) is unchanged.
 *
 * TB8703N-M204 closes the home-screen gap to the stock-4.9 HWC: the
 * launcher stack's BOTTOM layer (the wallpaper) has a scaled sourceCrop
 * (e.g. 1091x1746 of a 1920x1920 surface -> 1200x1920 panel), which the
 * fixed 1:1 M202 contract could not stage, so home frames fell back to
 * full SF GLES client composition.  Two extensions fix that:
 *
 *  - FLIP_MULTI2 (struct m204_flip_multi) carries per-layer source
 *    crop + surface dims.  When the bottom layer is scaled, the stack
 *    is staged in a second arrangement: LM0 blends over BORDER_COLOR
 *    (black) at STAGE_BASE, VIG0 fetches the bottom layer through its
 *    QSEED scaler at STAGE0 (phase step = (src << 21) / dst, BIL
 *    filter for upscale / PCMN for downscale, SW pixel extension per
 *    the mainline mdp5_plane.c recipe), ONE fullscreen-identity upper
 *    may repurpose the lk2nd base pipe RGB0 (address/stride/format
 *    only - its geometry registers already describe the fullscreen)
 *    and the remaining uppers ride RGB1/DMA0 1:1.  Unscaled-bottom
 *    stacks keep the exact M202 arrangement (RGB0 base untouched).
 *    Teardown restores RGB0's captured lk2nd SRC_FORMAT/SRC_UNPACK and
 *    zeroes VIG0's scaler config, so the warm-reboot quiesce contract
 *    is unchanged.
 *
 *  - ALLOC_APP_BUF2 allocates SPANS of contiguous fb3 slots as one
 *    dma-buf: the 1920x1920 RGBA wallpaper (14.1 MB) does not fit a
 *    single 9 MB slot, so it takes two adjacent ones.  LOOKUP returns
 *    the head slot; the span is tracked for the size validation.
 */
#define M195_FB_SIZE		(4800u * 1920u)
#define M195_FRONT_STRIDE	4800u
#define M195_CARVEOUT_PA	0x93200000UL
#define M195_CARVEOUT_SIZE	0x1b00000UL
#define M195_NBUF		3
#define M195_BUF_STRIDE		0x900000UL	/* carveout slot pitch */
/* M197 dma-bufs cover whole slots; M204 spans cover 2 (see priv->size) */
/* TB8703N-M201/M201B/M203B: app pool grown 3 -> 6 -> 12 -> 18 slots
 * (see DTS).  M203B: 12 was exactly bars(6) + launcher(3) + app(3);
 * any extra full-width surface (IME, shade) overflowed to GEM and the
 * mixed BufferQueue made the M202 multi-flip flip-flop every few
 * frames (m202c live: 33 notcarveout rejects per 65 engaged). */
#define M200_APP_POOL_PA	0xa0000000UL
#define M200_APP_POOL_SIZE	0xa200000UL
#define M200_APP_SLOTS		18
#define M200_TOTAL_SLOTS	(M195_NBUF + M200_APP_SLOTS)
#define M195_LATCH_TIMEOUT_US	50000
#define M195_VSYNC_TIMEOUT_US	40000
#define M186_SRC_STRIDE_A	0x024		/* SSPP: P0 stride low 16 */

/*
 * TB8703N-M202: SSPP/LM/CTL register layout for the multi-plane path.
 * Offsets from drivers/gpu/drm/msm/registers/display/mdp5.xml (v1.16 /
 * msm8x53_config: LM0 @ 0x44000, first four LM blend stages at
 * 0x20/0x50/0x80/0xb0, CTL LAYER(0) at ctl+0x000, FLUSH at ctl+0x018).
 */
#define M202_SRC_SIZE		0x000		/* reg_wh: fetched ROI */
#define M202_SRC_IMG_SIZE	0x004		/* reg_wh: surface dims */
#define M202_SRC_XY		0x008		/* reg_xy: crop origin */
#define M202_OUT_SIZE		0x00c		/* reg_wh: LM dest size */
#define M202_OUT_XY		0x010		/* reg_xy: LM dest pos */
#define M202_SRC_FORMAT		0x030
#define M202_SRC_UNPACK		0x034
#define M202_SRC_OP_MODE	0x038
#define M202_DECIMATION		0x0b4
#define M202_VIG_OP_MODE	0x200		/* VIG only: CSC enable */
#define M202_VIG_SCALE_CONFIG	0x204		/* VIG only: scaler enable */

/* SRC_FORMAT: 8888 bpc, CPP=4, UNPACK_COUNT=4, tight, linear fetch.
 * 0x236ff is the exact value lk2nd programs for the XRGB front buffer;
 * bit 8 adds ALPHA_ENABLE for premultiplied Android RGBA_8888. */
#define M202_FMT_XBGR8888	0x000236ff
#define M202_FMT_ABGR8888	0x000237ff
#define M202_UNPACK_RGBA	M186_UNPACK_XBGR /* R,G,B,{X|A} in memory */

#define M202_LM0_BASE		0x44000
#define M202_LM_BLEND_COLOR_OUT	0x000
#define M202_LM_OUT_SIZE	0x004
#define M202_LM_BLEND_OP(s)	(0x020 + (s) * 0x30)
#define M202_LM_BLEND_FG(s)	(0x024 + (s) * 0x30)
#define M202_LM_BLEND_BG(s)	(0x028 + (s) * 0x30)

/*
 * TB8703N-M204: QSEED scaler + SW pixel extension on VIG0, border-color
 * base stage.  Offsets and semantics mirror mainline mdp5_plane.c /
 * registers/display/mdp5.xml (SW_PIX_EXT at 0x100/0x110/0x120 per
 * component, SCALE_INIT_PHASE at 0x220/0x224 - NOT adjacent to
 * SCALE_CONFIG).  msm8x53 LM0 has nb_stages=5: BASE + STAGE0..3, blend
 * registers at 0x20/0x50/0x80/0xb0 - exactly enough for border base +
 * a 4-layer home stack.
 */
#define M204_SW_PIX_EXT_LR(c)	(0x100 + (c) * 0x10)
#define M204_SW_PIX_EXT_TB(c)	(0x104 + (c) * 0x10)
#define M204_SW_PIX_EXT_REQ(c)	(0x108 + (c) * 0x10)
#define M204_OP_SW_PIX_EXT	BIT(31)		/* SRC_OP_MODE override */
#define M204_SCALE_STEP_X	0x210
#define M204_SCALE_STEP_Y	0x214
#define M204_SCALE_CR_STEP_X	0x218
#define M204_SCALE_CR_STEP_Y	0x21c
#define M204_SCALE_INIT_X	0x220
#define M204_SCALE_INIT_Y	0x224
#define M204_FILT_BIL		1u
#define M204_FILT_PCMN		2u
#define M204_PHASE_SHIFT	21
#define M204_CTL_BORDER		BIT(24)		/* CTL_LAYER border out */
#define M204_RGB0_SHIFT		9		/* CTL_LAYER RGB0 field */
#define M204_LM_BORDER_COLOR_0	0x008
#define M204_LM_BORDER_COLOR_1	0x010
#define M204_VIG0_BASE		0x04000
#define M204_VIG0_FLUSH		BIT(0)

/* LM blend ops (mdp_alpha_type FG_ALPHA[1:0] BG_ALPHA[9:8], inv bit10):
 * premult source-over: out = FG + BG*(1-FGa); opaque: out = FG. */
#define M202_BLEND_OP_PREMULT	0x600	/* FG_CONST | BG=FG_PIXEL,INV */
#define M202_BLEND_OP_OPAQUE	0x100	/* FG_CONST | BG_CONST */
/* M204C: modulate the BG (1-FGa) term by the BG_ALPHA constant so a
 * plane alpha < 1 blends exactly like GLES source-over
 * (BG_MOD_ALPHA | BG_INV_MOD_ALPHA, mainline DRM_MODE_BLEND_PREMULTI) */
#define M204_BLEND_BG_MOD	(BIT(11) | BIT(12))

#define M202_FLUSH_LM0		BIT(6)
#define M202_FLUSH_CTL		BIT(17)

#define M202_MAX_LAYERS		4
#define M202_LAYER_PREMULT	BIT(0)

/* Upper-stage pipes, in staging order (layer[1] -> RGB1 @ STAGE0...).
 * CTL_LAYER stage-id fields: VIG0 [2:0], RGB1 [14:12], DMA0 [20:18];
 * stage id = 2 + blend stage (STAGE0=2 per mdp_mixer_stage_id). */
static const struct {
	const char *name;
	u32 base;		/* SSPP register base */
	u32 flush;		/* CTL_FLUSH bit */
	u32 layer_shift;	/* CTL_LAYER field shift */
	bool is_vig;
} m202_pipes[] = {
	{ "RGB1", 0x16000, BIT(4),  12, false },
	{ "VIG0", 0x04000, BIT(0),   0, true  },
	{ "DMA0", 0x24000, BIT(11), 18, false },
};

struct m195_info {
	__u64 back_pa;
	__u32 size;
	__u32 displayed;
	__u32 frame_count;
	__u32 line_count;
	__u32 flush_pending;
};

#define M195_IOC_GET_INFO	_IOR('T', 1, struct m195_info)
/* arg: bits [7:0] target (0=front, 1..3=slot), [23:8] stride bytes (0=4800) */
#define M195_IOC_FLIP		_IOW('T', 2, __u32)
#define M195_IOC_WAIT_LATCH	_IO('T', 3)
#define M195_IOC_WAIT_VSYNC	_IO('T', 4)
/* M197: dma-buf export of carveout buffer (arg in: slot 0..5; ret: fd) */
#define M195_IOC_EXPORT_BUF	_IOW('T', 5, __u32)
/* M197: identify a dma-buf fd (arg in: fd; ret: slot 0..5 or -ENOENT) */
#define M195_IOC_LOOKUP_BUF	_IOW('T', 6, int)
/* M200: export the first FREE app-pool slot (no arg; ret: fd or -ENOSPC) */
#define M195_IOC_ALLOC_APP_BUF	_IO('T', 7)

/* M202: multi-plane flip.  layer[0] is the bottom (fullscreen opaque
 * base on the lk2nd pipe); layer[1..3] stage above it in order. */
struct m202_layer {
	__u32 slot;	/* 1..N carveout slot, same namespace as FLIP */
	__u32 stride;	/* bytes (0 = 4800 legacy) */
	__u32 dst_xy;	/* (y << 16) | x on the panel */
	__u32 dst_wh;	/* (h << 16) | w; source is 1:1, no scaling */
	__u32 flags;	/* M202_LAYER_PREMULT: per-pixel premult alpha */
};

struct m202_flip_multi {
	__u32 nlayers;	/* 1..4 (1 behaves exactly like FLIP) */
	__u32 pad;
	struct m202_layer layer[M202_MAX_LAYERS];
};

#define M195_IOC_FLIP_MULTI	_IOW('T', 8, struct m202_flip_multi)

/* M204: multi-plane flip v2 with per-layer source crop.  layer[0] is
 * the bottom; its dst must be the fullscreen at 0,0 but its source may
 * be a scaled/offset crop of a larger surface (VIG0 QSEED path).
 * Uppers must be unscaled (src_wh == dst_wh).  All-u32 layout, ABI
 * identical for 32/64-bit userspace. */
struct m204_layer {
	__u32 slot;	/* 1..N head carveout slot, FLIP namespace */
	__u32 stride;	/* bytes (0 = 4800 legacy) */
	__u32 src_xy;	/* (y << 16) | x crop origin in the surface */
	__u32 src_wh;	/* (h << 16) | w fetched ROI */
	__u32 img_wh;	/* (h << 16) | w full surface dimensions */
	__u32 dst_xy;	/* (y << 16) | x on the panel */
	__u32 dst_wh;	/* (h << 16) | w on the panel */
	__u32 flags;	/* bit0 M202_LAYER_PREMULT; bits[15:8] plane
			 * alpha (0 = opaque), scaled bottom layer only */
};

struct m204_flip_multi {
	__u32 nlayers;	/* 1..4 */
	__u32 pad;
	struct m204_layer layer[M202_MAX_LAYERS];
};

/* M204: export a span of contiguous FREE fb3 slots as one dma-buf
 * (arg in: needed size in bytes, 1..2 slots; ret: fd or -ENOSPC) */
#define M195_IOC_ALLOC_APP_BUF2	_IOW('T', 10, __u32)
#define M195_IOC_FLIP_MULTI2	_IOW('T', 11, struct m204_flip_multi)

/* M202: scanout diagnostics - what the MDP is REALLY fetching.  The
 * live-address readbacks are the only ground truth userspace has for
 * "the staged pipe is scanning", and the INTF1 underrun counter is the
 * bandwidth-overcommit canary for 4-plane fetch. */
struct m202_diag {
	__u32 cur_src[4];	/* CURRENT_SRC0_ADDR: base, RGB1, VIG0, DMA0 */
	__u32 ctl_layer;	/* live CTL LAYER(0) */
	__u32 intr_status;	/* raw MDP INTR_STATUS */
	__u32 underruns;	/* INTF1 underruns since flip init */
	__u32 nstaged;
	__u32 frame_count;
};

#define M195_IOC_DIAG		_IOR('T', 9, struct m202_diag)

#define M202_CURRENT_SRC0_ADDR	0x0a4	/* SSPP live fetch address */
#define M202_MDP_INTR_STATUS	0x014
#define M202_MDP_INTR_CLEAR	0x018
#define M202_INTR_INTF1_UNDERRUN BIT(26)

/*
 * TB8703N-M205: underrun forensics + SSPP/VBIF QoS.
 *
 * 2026-08-17 solid-blue-screen root cause: whenever LM0 starves, INTF1
 * scans out its UNDERFLOW_COLOR - which lk2nd programs to 0xff (BLUE)
 * from the stock DTB's qcom,mdss-dsi-underflow-color - so a persistent
 * starvation state paints the whole panel blue while FRAME_COUNT,
 * CURRENT_SRC and CTL_LAYER all look healthy.  On msm8953 (MDP rev
 * 1.16) lk2nd's mdss_vbif_qos_remapper_setup() and
 * mdss_qos_remapper_setup() both bail out (rev 116 missing from their
 * tables), so every display xin runs at POR AXI priority with no
 * danger/safe signaling: chronic INTF1 underruns whenever Android
 * loads the bus ("MDP clean" OPEN#1 of run-20260817-render-parity-49b).
 *
 * M205A instruments only: a 1 kHz sampler counts sticky INTF1-underrun
 * re-arms (the polled DIAG ioctl undersampled badly - one count per
 * userspace poll however many underruns occurred) and captures the
 * INTF line position (porch vs active video); DIAG2 additionally reads
 * back UNDERFLOW_COLOR, LM blend state, DSI status and the QoS
 * registers so one call gives ground truth post-incident.
 */
#define M178_INTF_UNDERFLOW_COLOR 0x048
#define M205_VBIF_PA		0x01ab0000UL	/* VBIF_RT (stock vbif_phys) */
#define M205_VBIF_QOS_REMAP(i)	(0x020 + (i) * 4) /* rev-1.16 offset (lk2nd) */
#define M205_SSPP_DANGER_LUT	0x060
#define M205_SSPP_SAFE_LUT	0x064
#define M205_SSPP_CREQ_LUT	0x068
#define M205_SSPP_QOS_CTRL	0x06c
/* M205D: VBIF outstanding-transaction limits (downstream mdss_mdp_hwio.h) */
#define M205_VBIF_RD_LIM_CONF(i) (0x0b0 + (i) * 4) /* 8 bits per xin */
#define M205_VBIF_OUT_RD_LIM	0x0d0	/* aggregate AXI port rd OT */
#define M205_VBIF_XIN_HALT_CTRL0 0x200
#define M205_VBIF_XIN_HALT_CTRL1 0x204
#define M205_OT_RD_LIMIT	0x20	/* qcom,mdss-default-ot-rd-limit */
/* INTF1 LINE_COUNT bounds of active video: vsw+vbp = 1+15, + 1920 rows */
#define M205_ACTIVE_VSTART	16
#define M205_ACTIVE_VEND	1936

struct m205_diag2 {
	struct m202_diag v1;
	__u32 sampler_polls;	/* 1 kHz sampler iterations so far */
	__u32 underrun_hits;	/* sticky underrun re-arms (all observers) */
	__u32 underrun_active_hits; /* ... with LINE_COUNT in active video */
	__u32 underrun_last_line;   /* INTF1 LINE_COUNT at last hit */
	__u32 underflow_color;	/* INTF1: what a starved line scans out */
	__u32 intf_timing_en;
	__u32 dsi_ctrl;
	__u32 dsi_status0;
	__u32 dsi_fifo_status;
	__u32 lm_bco;		/* LM0 BLEND_COLOR_OUT */
	__u32 lm_border[2];
	__u32 lm_blend_op[4];	/* LM0 stages 0..3 */
	__u32 lm_blend_fg[4];
	__u32 lm_blend_bg[4];
	__u32 sspp_danger[4];	/* RGB0, RGB1, VIG0, DMA0 (cur_src order) */
	__u32 sspp_safe[4];
	__u32 sspp_qos_ctrl[4];
	__u32 vbif_qos_remap[4];
	/* M205C forensics v2 */
	__u32 intf_config;	/* INTF1 CONFIG (bit31 = prog fetch en) */
	__u32 prog_fetch_start;	/* INTF1 PROG_FETCH_START */
	__u32 underrun_last_fc;	/* INTF1 FRAME_COUNT at last hit */
	__u32 underrun_streak_cur;  /* consecutive sampler polls with hit */
	__u32 underrun_streak_max;  /* longest such run (persistence!) */
	__u32 underrun_line_hist[16]; /* LINE_COUNT/122 buckets, 0..1951 */
	/* M205D: VBIF OT limits + SSPP CREQ LUTs (cur_src pipe order) */
	__u32 sspp_creq[4];
	__u32 vbif_rd_lim[2];	/* RD_LIM_CONF0 (xin0-3) / CONF1 (xin4-7) */
	__u32 vbif_out_rd_lim;	/* OUT_RD_LIM_CONF0 */
};

#define M195_IOC_DIAG2		_IOR('T', 12, struct m205_diag2)

/*
 * TB8703N-M221: latch fence + hardware vsync for the mini-HWC.
 *
 * Root causes of the shade-pulldown tearing / 33 ms animation beats
 * (run-20260818-blur-vsync-16p6 TEARING_16P6_ANALYSIS RC1/RC2):
 *
 *  RC1  The HWC2OnFbAdapter returns NO present/release fences, so
 *       SurfaceFlinger hands the replaced buffer back to the app while
 *       the MDP is still rasterizing it; HWUI re-renders into a buffer
 *       that is ON GLASS -> horizontal white/black split on any
 *       high-contrast animation (the direct-flip path scans out the
 *       app-owned buffer, so it is the most exposed).
 *
 *  RC2  The HWC vsync is a free-running software timer with no phase
 *       input from scanout, so SF's frame deadlines drift against the
 *       real latch points and beat at ~33 ms.
 *
 * GET_LATCH_FENCE returns a sync_file fd on a driver-global fence
 * timeline: seqno N is the Nth queued CTL flush, and it signals when
 * that flush is observed latched (flush bits cleared / FRAME_COUNT
 * advanced past the queue point) - i.e. exactly when the PREVIOUS
 * buffer left the glass and THIS frame's first scanout began.  Called
 * right after FLIP/FLIP_MULTI2, the fd is both the present fence of
 * the new frame and the release fence of every buffer it displaced.
 * With nothing in flight the ioctl returns an already-signaled stub
 * fence (uniform userspace handling).  A 1 kHz poller kthread (same
 * pattern as the M205A sampler) signals fences even when no further
 * flip comes in - the last frame of an animation must not stall.
 *
 * WAIT_VSYNC2 blocks until the poller observes the next FRAME_COUNT
 * advance and returns the CLOCK_MONOTONIC timestamp of that vsync,
 * back-computed from INTF1 LINE_COUNT (the poller catches the advance
 * within ~1 ms = <120 lines into the frame, so `now - line * 8543 ns`
 * pins the boundary to a few microseconds; nt51021 vtotal = 1951
 * lines at 60 Hz).  The HWC VsyncThread feeds these timestamps to
 * SF's scheduler, which phase-locks to real scanout.
 */
struct m221_vsync {
	__u64 timestamp_ns;	/* CLOCK_MONOTONIC of the vsync boundary */
	__u32 frame_count;	/* INTF1 FRAME_COUNT at that vsync */
	__u32 reserved;
};

#define M195_IOC_GET_LATCH_FENCE _IO('T', 13)
#define M195_IOC_WAIT_VSYNC2	_IOR('T', 14, struct m221_vsync)

#define M221_LINE_NS		8543	/* 16666667 ns / 1951 lines */
#define M221_VSYNC2_TIMEOUT_MS	100

/* per-pipe SSPP bases in DIAG cur_src order: RGB0, RGB1, VIG0, DMA0 */
static const u32 m205_diag_pipes[4] = { 0x14000, 0x16000, 0x04000, 0x24000 };

static void *m195_back_va;
static phys_addr_t m195_back_pa;
static void *m200_app_va;
static void __iomem *m195_mdp;
static u32 m195_pipe_base;
static u32 m195_pipe_flush;
static u32 m195_ctl_base;
static u32 m195_displayed;	/* 0 = front (lk2nd fb), 1 = A, 2 = B */
static u32 m195_flush_fc;	/* INTF1 FC sampled at last flush write */
static u32 m195_flush_mask;	/* bits written at last flush (latch chk) */
static bool m195_flush_queued;
static bool m200_app_pool;	/* tb8703n-fb3 present and mapped */
static struct dma_buf *m197_dmabuf[M200_TOTAL_SLOTS];
static DEFINE_MUTEX(m195_lock);

/* TB8703N-M205 underrun sampler state.  Counters are u32 and written
 * from the sampler kthread and (rarely, racily but benignly) from the
 * DIAG ioctl; plain reads elsewhere are tear-free on arm64. */
static struct task_struct *m205_thread;
static void __iomem *m205_vbif;
static u32 m205_polls, m205_hits, m205_active_hits, m205_last_line;
static u32 m205_last_fc, m205_streak_cur, m205_streak_max;
static u32 m205_line_hist[16];

/* TB8703N-M202 multi-plane state (all under m195_lock) */
static bool m202_ok;		/* base pipe is RGB0, LM0 captured */
static u32 m202_ctl_layer_orig;	/* lk2nd CTL LAYER(0): RGB0 @ STAGE_BASE */
static u32 m202_bco_orig;	/* lk2nd LM0 BLEND_COLOR_OUT */
static u32 m202_lm_out;		/* LM0 OUT_SIZE = (panel_h << 16) | w */
static u32 m202_staged_mask;	/* bit i: m202_pipes[i] currently staged */

/* TB8703N-M204 scaled-base state (all under m195_lock) */
static bool m204_rgb0_upper;	/* RGB0 repurposed as an upper layer */
static bool m204_vig0_scaled;	/* VIG0 QSEED active (scaled base) */
static u32 m204_rgb0_fmt_orig;	/* lk2nd RGB0 SRC_FORMAT (post-M186) */
static u32 m204_rgb0_unpack_orig;
static u8 m200_slot_span[M200_TOTAL_SLOTS]; /* alloc span @head, 0=1 */

/* TB8703N-M221 latch-fence + hw-vsync state.  m221_slock is also the
 * dma_fence lock of every fence on the timeline (so signaling under it
 * uses the _locked variants).  seqs only ever grow; queued > signaled
 * means exactly one CTL flush is in flight (the flip paths wait out the
 * previous latch before programming the next). */
static DEFINE_SPINLOCK(m221_slock);
static u64 m221_fence_ctx;
static u64 m221_queued_seq;	/* CTL flushes queued (under m195_lock) */
static u64 m221_signaled_seq;	/* flushes known latched */
static LIST_HEAD(m221_fences);	/* pending fences, seqno ascending */
static struct task_struct *m221_thread;
static DECLARE_WAIT_QUEUE_HEAD(m221_wq);
static u64 m221_vsync_ns;	/* CLOCK_MONOTONIC of last observed vsync */
static u32 m221_vsync_fc;	/* FRAME_COUNT at that vsync */
static u64 m221_vsync_count;	/* observed vsyncs (WAIT_VSYNC2 wakeups) */

struct m221_fence {
	struct dma_fence base;
	struct list_head node;
};

static u32 m195_nslots(void)
{
	return m200_app_pool ? M200_TOTAL_SLOTS : M195_NBUF;
}

static phys_addr_t m195_slot_pa(u32 slot)
{
	return slot < M195_NBUF ?
	       M195_CARVEOUT_PA + slot * M195_BUF_STRIDE :
	       M200_APP_POOL_PA + (slot - M195_NBUF) * M195_BUF_STRIDE;
}

static bool m195_powered(void)
{
	return m178_gcc &&
	       (readl_relaxed(m178_gcc + M178_GDSCR) & M178_GDSC_PWR_ON) &&
	       !(readl_relaxed(m178_gcc + M178_AHB_CBCR) & M178_CBCR_CLK_OFF);
}

static u32 m195_frame_count(void)
{
	return m178_intf1 ?
	       readl_relaxed(m178_intf1 + M178_INTF_FRAME_COUNT) : 0;
}

static u32 m195_flush_pending(void)
{
	return readl_relaxed(m195_mdp + m195_ctl_base + M186_CTL_FLUSH) &
	       (m195_flush_mask ?: m195_pipe_flush);
}

/* TB8703N-M205A: 1 kHz sticky-underrun sampler.  Each hit = the INTF1
 * underrun status bit re-armed since the last clear, i.e. >= 1 real
 * underrun in the last ~1 ms.  LINE_COUNT at detection classifies the
 * LAST underrun of that window as porch (benign) or active video
 * (visible: those pixels scanned out as UNDERFLOW_COLOR). */
static int m205_sampler_fn(void *arg)
{
	while (!kthread_should_stop()) {
		usleep_range(900, 1100);
		if (!m195_mdp || !m195_powered())
			continue;
		m205_polls++;
		if (readl_relaxed(m195_mdp + M202_MDP_INTR_STATUS) &
		    M202_INTR_INTF1_UNDERRUN) {
			u32 line = m178_intf1 ? readl_relaxed(m178_intf1 +
					M178_INTF_LINE_COUNT) : 0;

			m205_hits++;
			m205_last_line = line;
			m205_last_fc = m195_frame_count();
			m205_line_hist[min(line / 122, 15u)]++;
			m205_streak_cur++;
			if (m205_streak_cur > m205_streak_max)
				m205_streak_max = m205_streak_cur;
			if (line >= M205_ACTIVE_VSTART &&
			    line < M205_ACTIVE_VEND)
				m205_active_hits++;
			writel(M202_INTR_INTF1_UNDERRUN,
			       m195_mdp + M202_MDP_INTR_CLEAR);
		} else {
			m205_streak_cur = 0;
		}
	}
	return 0;
}

/* TB8703N-M221: fence timeline over the CTL flush latches. */
static const char *m221_fence_driver_name(struct dma_fence *f)
{
	return "tb8703n";
}

static const char *m221_fence_timeline_name(struct dma_fence *f)
{
	return "m221-latch";
}

static const struct dma_fence_ops m221_fence_ops = {
	.get_driver_name = m221_fence_driver_name,
	.get_timeline_name = m221_fence_timeline_name,
};

/* Vsync-boundary timestamp: every caller detects the latch/FC advance
 * within ~1 ms of the real vsync, i.e. <120 lines into the new frame,
 * so back-computing over LINE_COUNT pins the boundary to microseconds. */
static u64 m221_vsync_ts(void)
{
	u32 line = m178_intf1 ?
		   readl_relaxed(m178_intf1 + M178_INTF_LINE_COUNT) : 0;

	return ktime_get_ns() - (u64)line * M221_LINE_NS;
}

/* Signal every pending fence with seqno <= upto.  Caller holds
 * m221_slock (which is also each fence's dma_fence lock). */
static void m221_signal_upto_locked(u64 upto, ktime_t ts)
{
	struct m221_fence *mf, *tmp;

	if (upto <= m221_signaled_seq)
		return;
	m221_signaled_seq = upto;
	list_for_each_entry_safe(mf, tmp, &m221_fences, node) {
		if (mf->base.seqno > upto)
			break;
		list_del(&mf->node);
		dma_fence_signal_timestamp_locked(&mf->base, ts);
		dma_fence_put(&mf->base);	/* drop the list ref */
	}
}

/* The in-flight flush was observed latched (flip paths + poller). */
static void m221_note_latched(void)
{
	ktime_t ts = ns_to_ktime(m221_vsync_ts());
	unsigned long flags;

	spin_lock_irqsave(&m221_slock, flags);
	m221_signal_upto_locked(m221_queued_seq, ts);
	spin_unlock_irqrestore(&m221_slock, flags);
}

/* A new CTL flush was just written (caller holds m195_lock and already
 * waited out the previous latch, so seqs below the new one are done). */
static void m221_note_queued(void)
{
	ktime_t ts = ns_to_ktime(m221_vsync_ts());
	unsigned long flags;

	spin_lock_irqsave(&m221_slock, flags);
	m221_signal_upto_locked(m221_queued_seq, ts);
	m221_queued_seq++;
	spin_unlock_irqrestore(&m221_slock, flags);
}

/* 1 kHz poller: fences must signal even when no further flip comes in
 * (the LAST frame of an animation), and WAIT_VSYNC2 needs per-vsync
 * timestamps whenever the panel scans.  Same pattern as the M205A
 * underrun sampler; one FRAME_COUNT read per idle tick. */
static int m221_poller_fn(void *arg)
{
	u32 last_fc = 0;

	while (!kthread_should_stop()) {
		u32 fc;
		u64 ts;
		unsigned long flags;

		usleep_range(900, 1100);
		if (!m195_mdp || !m195_powered())
			continue;
		fc = m195_frame_count();
		if (fc == last_fc)
			continue;
		last_fc = fc;
		ts = m221_vsync_ts();

		spin_lock_irqsave(&m221_slock, flags);
		m221_vsync_ns = ts;
		m221_vsync_fc = fc;
		m221_vsync_count++;
		/* the in-flight flush latched at this (or an earlier)
		 * vsync: same criterion as m195_wait_latch_locked.  The
		 * racy m195_* reads are safe: they are stable from the
		 * flush write until the next flip, which first waits out
		 * (and signals) this latch under m195_lock. */
		if (m221_queued_seq > m221_signaled_seq &&
		    (!m195_flush_pending() ||
		     (s32)(fc - m195_flush_fc) > 0))
			m221_signal_upto_locked(m221_queued_seq,
						ns_to_ktime(ts));
		spin_unlock_irqrestore(&m221_slock, flags);
		wake_up_all(&m221_wq);
	}
	return 0;
}

/* Wait for a previously queued flip to latch.  Caller holds m195_lock. */
static int m195_wait_latch_locked(void)
{
	unsigned int waited = 0;

	if (!m195_flush_queued)
		return 0;

	while (waited < M195_LATCH_TIMEOUT_US) {
		if (!m195_flush_pending() ||
		    (s32)(m195_frame_count() - m195_flush_fc) > 0) {
			m195_flush_queued = false;
			m221_note_latched();
			return 0;
		}
		usleep_range(500, 1000);
		waited += 1000;
	}

	pr_warn_ratelimited("TB8703N-M195: flip latch timeout (fc=%u->%u pend=%x)\n",
			    m195_flush_fc, m195_frame_count(),
			    m195_flush_pending());
	m195_flush_queued = false;	/* do not wedge the composer */
	m221_note_latched();		/* fences must not wedge SF either */
	return -ETIMEDOUT;
}

static u32 m195_cur_stride = M195_FRONT_STRIDE;

/*
 * TB8703N-M202: restore the exact lk2nd single-pipe mixer state and
 * return the extra flush bits.  Caller holds m195_lock and has already
 * waited for any previous flip to latch; the returned bits must go
 * into the SAME CTL_FLUSH write as the rest of the frame so the whole
 * transition latches atomically at one vsync.
 */
static u32 m202_unstage_prep(void)
{
	u32 flush = M202_FLUSH_LM0 | M202_FLUSH_CTL;
	unsigned int i;

	if (!m202_staged_mask && !m204_rgb0_upper)
		return 0;

	writel(m202_ctl_layer_orig, m195_mdp + m195_ctl_base);
	writel(m202_bco_orig,
	       m195_mdp + M202_LM0_BASE + M202_LM_BLEND_COLOR_OUT);
	for (i = 0; i < ARRAY_SIZE(m202_pipes); i++)
		if (m202_staged_mask & BIT(i))
			flush |= m202_pipes[i].flush;
	if (m204_rgb0_upper) {
		/* base pipe back to the lk2nd raw-scanout format (the
		 * caller rewrites address + stride right after) */
		writel(m204_rgb0_fmt_orig,
		       m195_mdp + m195_pipe_base + M202_SRC_FORMAT);
		writel(m204_rgb0_unpack_orig,
		       m195_mdp + m195_pipe_base + M202_SRC_UNPACK);
		m204_rgb0_upper = false;
	}
	if (m204_vig0_scaled) {
		writel(0, m195_mdp + M204_VIG0_BASE + M202_VIG_SCALE_CONFIG);
		writel(0, m195_mdp + M204_VIG0_BASE + M202_SRC_OP_MODE);
		flush |= M204_VIG0_FLUSH;
		m204_vig0_scaled = false;
	}
	m202_staged_mask = 0;
	return flush;
}

static int m195_flip_locked(u32 arg)
{
	u32 which = arg & 0xff;
	u32 stride = (arg >> 8) & 0xffff;
	u32 pa, ystride, flush;

	if (which > m195_nslots())
		return -EINVAL;
	if (!stride)
		stride = M195_FRONT_STRIDE;
	pa = which ? (u32)m195_slot_pa(which - 1) : M186_FB_PA;

	if (which == m195_displayed && stride == m195_cur_stride &&
	    !m202_staged_mask && !m204_rgb0_upper)
		return 0;

	m195_wait_latch_locked();

	flush = m195_pipe_flush | m202_unstage_prep();
	writel(pa, m195_mdp + m195_pipe_base + M186_SRC0_ADDR);
	if (stride != m195_cur_stride) {
		ystride = readl_relaxed(m195_mdp + m195_pipe_base +
					M186_SRC_STRIDE_A);
		writel((ystride & 0xffff0000) | stride,
		       m195_mdp + m195_pipe_base + M186_SRC_STRIDE_A);
		m195_cur_stride = stride;
	}
	writel(flush, m195_mdp + m195_ctl_base + M186_CTL_FLUSH);
	m195_flush_mask = flush;
	m195_flush_fc = m195_frame_count();
	m195_flush_queued = true;
	m221_note_queued();
	m195_displayed = which;
	return 0;
}

/* Validate one M204 layer; returns the slot PA or 0 on reject. */
static u32 m204_check_layer(const struct m204_layer *l, u32 *stride_out)
{
	u32 dw = l->dst_wh & 0xffff, dh = l->dst_wh >> 16;
	u32 dx = l->dst_xy & 0xffff, dy = l->dst_xy >> 16;
	u32 sw = l->src_wh & 0xffff, sh = l->src_wh >> 16;
	u32 sx = l->src_xy & 0xffff, sy = l->src_xy >> 16;
	u32 iw = l->img_wh & 0xffff, ih = l->img_wh >> 16;
	u32 pw = m202_lm_out & 0xffff, ph = m202_lm_out >> 16;
	u32 stride = l->stride ?: M195_FRONT_STRIDE;
	u32 span;

	if (!l->slot || l->slot > m195_nslots())
		return 0;
	span = m200_slot_span[l->slot - 1] ?: 1;
	if (!dw || !dh || dx + dw > pw || dy + dh > ph)
		return 0;
	if (!sw || !sh || sx + sw > iw || sy + sh > ih)
		return 0;
	if (stride < iw * 4 || stride >= 0x10000)
		return 0;
	if ((u64)stride * ih > (u64)span * M195_BUF_STRIDE)
		return 0;
	*stride_out = stride;
	return (u32)m195_slot_pa(l->slot - 1);
}

/* Program one upper SSPP (RGB1/VIG0/DMA0) 1:1 with optional crop. */
static void m204_stage_upper(u32 pb, bool is_vig, const struct m204_layer *l,
			     u32 pa, u32 stride)
{
	bool premult = l->flags & M202_LAYER_PREMULT;
	unsigned int c;

	writel(l->src_wh, m195_mdp + pb + M202_SRC_SIZE);
	writel(l->img_wh, m195_mdp + pb + M202_SRC_IMG_SIZE);
	writel(l->src_xy, m195_mdp + pb + M202_SRC_XY);
	writel(l->dst_wh, m195_mdp + pb + M202_OUT_SIZE);
	writel(l->dst_xy, m195_mdp + pb + M202_OUT_XY);
	writel(pa, m195_mdp + pb + M186_SRC0_ADDR);
	writel(stride, m195_mdp + pb + M186_SRC_STRIDE_A);
	writel(premult ? M202_FMT_ABGR8888 : M202_FMT_XBGR8888,
	       m195_mdp + pb + M202_SRC_FORMAT);
	writel(M202_UNPACK_RGBA, m195_mdp + pb + M202_SRC_UNPACK);
	/* TB8703N-M205E: identity SW pixel extension.  rev 1.16 requires
	 * the SW pixel-ext override on EVERY pipe (lk2nd
	 * is_software_pixel_ext_config_needed() lists 1.16; mainline
	 * mdp5_plane.c programs it for every 8x53 pipe cap).  Uppers
	 * previously ran OP_MODE=0 = HW-calculated pixel ext, which on
	 * this rev hiccups the fetch once per frame: the deterministic
	 * 60/s top-of-frame INTF1 underrun isolated by m205test V1-V6
	 * (any module-programmed upper dirty, lk2nd RGB0 + SW-pix-ext
	 * VIG0 clean).  Recipe = lk2nd mdss_source_pipe_config: REQ =
	 * src dims, no repeats, unity phase steps, OP_MODE BIT(31). */
	writel(M204_OP_SW_PIX_EXT, m195_mdp + pb + M202_SRC_OP_MODE);
	writel(0, m195_mdp + pb + M202_DECIMATION);
	for (c = 0; c < 3; c++) {
		writel(0, m195_mdp + pb + M204_SW_PIX_EXT_LR(c));
		writel(0, m195_mdp + pb + M204_SW_PIX_EXT_TB(c));
		writel(l->src_wh, m195_mdp + pb + M204_SW_PIX_EXT_REQ(c));
	}
	writel(1 << M204_PHASE_SHIFT, m195_mdp + pb + M204_SCALE_STEP_X);
	writel(1 << M204_PHASE_SHIFT, m195_mdp + pb + M204_SCALE_STEP_Y);
	writel(1 << M204_PHASE_SHIFT, m195_mdp + pb + M204_SCALE_CR_STEP_X);
	writel(1 << M204_PHASE_SHIFT, m195_mdp + pb + M204_SCALE_CR_STEP_Y);
	if (is_vig) {
		writel(0, m195_mdp + pb + M202_VIG_OP_MODE);
		writel(0, m195_mdp + pb + M202_VIG_SCALE_CONFIG);
	}
}

/* Program VIG0 to fetch the scaled bottom layer through QSEED.  The
 * recipe (phase step, SW pixel extension, filter choice) mirrors
 * mainline mdp5_plane.c, which drives this exact hardware. */
static void m204_stage_scaled_base(const struct m204_layer *l, u32 pa,
				   u32 stride)
{
	u32 pb = M204_VIG0_BASE;
	u32 sw = l->src_wh & 0xffff, sh = l->src_wh >> 16;
	u32 dw = m202_lm_out & 0xffff, dh = m202_lm_out >> 16;
	u32 xen = sw != dw, yen = sh != dh;
	u32 stepx = (u32)(((u64)sw << M204_PHASE_SHIFT) / dw);
	u32 stepy = (u32)(((u64)sh << M204_PHASE_SHIFT) / dh);
	u32 cfg = 0;
	bool premult = l->flags & M202_LAYER_PREMULT;
	unsigned int c;

	writel(l->src_wh, m195_mdp + pb + M202_SRC_SIZE);
	writel(l->img_wh, m195_mdp + pb + M202_SRC_IMG_SIZE);
	writel(l->src_xy, m195_mdp + pb + M202_SRC_XY);
	writel(m202_lm_out, m195_mdp + pb + M202_OUT_SIZE);
	writel(0, m195_mdp + pb + M202_OUT_XY);
	writel(pa, m195_mdp + pb + M186_SRC0_ADDR);
	writel(stride, m195_mdp + pb + M186_SRC_STRIDE_A);
	writel(premult ? M202_FMT_ABGR8888 : M202_FMT_XBGR8888,
	       m195_mdp + pb + M202_SRC_FORMAT);
	writel(M202_UNPACK_RGBA, m195_mdp + pb + M202_SRC_UNPACK);
	writel(M204_OP_SW_PIX_EXT, m195_mdp + pb + M202_SRC_OP_MODE);
	writel(0, m195_mdp + pb + M202_DECIMATION);
	writel(0, m195_mdp + pb + M202_VIG_OP_MODE);

	/* SW pixel extension: repeat 1 px on the right/bottom edge of a
	 * scaling axis; fetch ROI grows by the same 1 px (mainline
	 * calc_pixel_ext + mdp5_write_pixel_ext for single-pipe) */
	for (c = 0; c < 3; c++) {
		writel(xen << 16, m195_mdp + pb + M204_SW_PIX_EXT_LR(c));
		writel(yen << 16, m195_mdp + pb + M204_SW_PIX_EXT_TB(c));
		writel(((sh + yen) << 16) | (sw + xen),
		       m195_mdp + pb + M204_SW_PIX_EXT_REQ(c));
	}

	writel(stepx, m195_mdp + pb + M204_SCALE_STEP_X);
	writel(stepy, m195_mdp + pb + M204_SCALE_STEP_Y);
	writel(stepx, m195_mdp + pb + M204_SCALE_CR_STEP_X);
	writel(stepy, m195_mdp + pb + M204_SCALE_CR_STEP_Y);
	writel(0, m195_mdp + pb + M204_SCALE_INIT_X);
	writel(0, m195_mdp + pb + M204_SCALE_INIT_Y);

	if (xen) {
		u32 f = sw <= dw ? M204_FILT_BIL : M204_FILT_PCMN;

		cfg |= BIT(0) | (f << 8) | (f << 16);	/* COMP_0 + COMP_3 */
	}
	if (yen) {
		u32 f = sh <= dh ? M204_FILT_BIL : M204_FILT_PCMN;

		cfg |= BIT(1) | (f << 10) | (f << 18);
	}
	writel(cfg, m195_mdp + pb + M202_VIG_SCALE_CONFIG);
}

static int m204_flip_multi_locked(const struct m204_flip_multi *mf)
{
	u32 pa[M202_MAX_LAYERS], stride[M202_MAX_LAYERS];
	u32 nupper, ctl_layer, bco, flush, prev_mask, new_mask = 0;
	const struct m204_layer *b = &mf->layer[0];
	bool base_scaled, prev_rgb0;
	int asg[3];		/* upper i -> m202_pipes idx, -2 = RGB0 */
	unsigned int i;

	if (!m202_ok)
		return -ENODEV;
	if (!mf->nlayers || mf->nlayers > M202_MAX_LAYERS)
		return -EINVAL;
	if (mf->nlayers == 1) {
		u32 s = b->stride ?: M195_FRONT_STRIDE;

		if (b->dst_xy || b->dst_wh != m202_lm_out || b->src_xy ||
		    b->src_wh != m202_lm_out || s >= 0x10000)
			return -EINVAL;
		return m195_flip_locked(b->slot | (s << 8));
	}

	/* bottom layer: always the fullscreen destination at 0,0 */
	if (b->dst_xy || b->dst_wh != m202_lm_out)
		return -EINVAL;
	base_scaled = b->src_xy || b->src_wh != b->dst_wh;
	/* an unscaled base scans out raw on the lk2nd pipe: opaque only,
	 * and no plane alpha (there is no blend stage to dim it in) */
	if (!base_scaled) {
		u32 a = (b->flags >> 8) & 0xff;

		if ((b->flags & M202_LAYER_PREMULT) || (a && a != 0xff))
			return -EINVAL;
	}
	if (base_scaled) {
		u32 sw = b->src_wh & 0xffff, sh = b->src_wh >> 16;
		u32 dw = m202_lm_out & 0xffff, dh = m202_lm_out >> 16;

		/* QSEED2 without decimation: <= 4x down, <= 8x up */
		if (sw < 16 || sh < 16 || sw > dw * 4 || sh > dh * 4 ||
		    dw > sw * 8 || dh > sh * 8)
			return -EINVAL;
	}
	for (i = 0; i < mf->nlayers; i++) {
		pa[i] = m204_check_layer(&mf->layer[i], &stride[i]);
		if (!pa[i])
			return -EINVAL;
		/* only the bottom layer may scale or carry plane alpha */
		if (i) {
			u32 a = (mf->layer[i].flags >> 8) & 0xff;

			if (mf->layer[i].src_wh != mf->layer[i].dst_wh ||
			    (a && a != 0xff))
				return -EINVAL;
		}
	}
	nupper = mf->nlayers - 1;

	/* pipe assignment */
	if (!base_scaled) {
		for (i = 0; i < nupper; i++)
			asg[i] = i;	/* RGB1, VIG0, DMA0 - M202 order */
	} else {
		static const int spare[2] = { 0, 2 };	/* RGB1, DMA0 */
		unsigned int next = 0;
		int rgb0_taken = 0;

		for (i = 0; i < nupper; i++) {
			const struct m204_layer *l = &mf->layer[i + 1];

			if (!rgb0_taken && !l->dst_xy && !l->src_xy &&
			    l->dst_wh == m202_lm_out) {
				/* fullscreen identity: the lk2nd base
				 * pipe carries it (geometry regs are
				 * already the fullscreen) */
				asg[i] = -2;
				rgb0_taken = 1;
			} else if (next < 2) {
				asg[i] = spare[next++];
			} else {
				return -EINVAL;
			}
		}
	}

	m195_wait_latch_locked();
	prev_mask = m202_staged_mask;
	prev_rgb0 = m204_rgb0_upper;

	if (!base_scaled) {
		/* M202 arrangement: base on the lk2nd pipe, raw scanout;
		 * address (+stride) only, geometry is lk2nd's */
		writel(pa[0], m195_mdp + m195_pipe_base + M186_SRC0_ADDR);
		if (stride[0] != m195_cur_stride) {
			u32 ystride = readl_relaxed(m195_mdp + m195_pipe_base +
						    M186_SRC_STRIDE_A);

			writel((ystride & 0xffff0000) | stride[0],
			       m195_mdp + m195_pipe_base + M186_SRC_STRIDE_A);
			m195_cur_stride = stride[0];
		}
		if (prev_rgb0) {
			writel(m204_rgb0_fmt_orig,
			       m195_mdp + m195_pipe_base + M202_SRC_FORMAT);
			writel(m204_rgb0_unpack_orig,
			       m195_mdp + m195_pipe_base + M202_SRC_UNPACK);
			m204_rgb0_upper = false;
		}
		ctl_layer = m202_ctl_layer_orig;
		bco = m202_bco_orig;
	} else {
		/* M204 arrangement: border black at STAGE_BASE, the
		 * scaled bottom on VIG0 at STAGE0 */
		bool premult = b->flags & M202_LAYER_PREMULT;
		/* M204C: plane alpha rides flags[15:8] (0 = opaque).  The
		 * blend already selects FG_CONST, so the constant IS the
		 * plane alpha; for premult sources the BG term needs the
		 * same constant folded into its FG_PIXEL alpha (mainline
		 * mdp5_crtc.c blend_setup recipe).  SF dims the wallpaper
		 * to 0.95 - without this the home stack can never engage. */
		u32 fga = (b->flags >> 8) & 0xff ?: 0xff;
		u32 op = premult ? M202_BLEND_OP_PREMULT : M202_BLEND_OP_OPAQUE;

		if (fga != 0xff && premult)
			op |= M204_BLEND_BG_MOD;

		m204_stage_scaled_base(b, pa[0], stride[0]);
		writel(0, m195_mdp + M202_LM0_BASE + M204_LM_BORDER_COLOR_0);
		writel(0, m195_mdp + M202_LM0_BASE + M204_LM_BORDER_COLOR_1);
		writel(op, m195_mdp + M202_LM0_BASE + M202_LM_BLEND_OP(0));
		writel(fga, m195_mdp + M202_LM0_BASE + M202_LM_BLEND_FG(0));
		writel(premult ? fga : 0x00,
		       m195_mdp + M202_LM0_BASE + M202_LM_BLEND_BG(0));
		ctl_layer = M204_CTL_BORDER | (2 << 0);	/* VIG0 @ STAGE0 */
		bco = premult ? BIT(1) : 0;
		new_mask |= BIT(1);			/* VIG0 staged */
		m204_rgb0_upper = false;		/* set below if used */
	}
	flush = m195_pipe_flush | M202_FLUSH_LM0 | M202_FLUSH_CTL;
	if (base_scaled) {
		/* the scaled base rides VIG0: its freshly written register
		 * file MUST latch in the same flush as the CTL stage
		 * change, or the mixer pulls a pipe with a stale/empty
		 * config and the fetch wedges the bus (m204a first-boot
		 * WDT drop, 09:58Z) */
		flush |= M204_VIG0_FLUSH;
	}

	for (i = 0; i < nupper; i++) {
		const struct m204_layer *l = &mf->layer[i + 1];
		unsigned int stage = (base_scaled ? 1 : 0) + i;
		bool premult = l->flags & M202_LAYER_PREMULT;

		if (asg[i] == -2) {
			/* fullscreen identity upper on the lk2nd pipe:
			 * address, stride and format only */
			writel(pa[i + 1],
			       m195_mdp + m195_pipe_base + M186_SRC0_ADDR);
			if (stride[i + 1] != m195_cur_stride) {
				u32 ystride = readl_relaxed(m195_mdp +
						m195_pipe_base +
						M186_SRC_STRIDE_A);

				writel((ystride & 0xffff0000) | stride[i + 1],
				       m195_mdp + m195_pipe_base +
				       M186_SRC_STRIDE_A);
				m195_cur_stride = stride[i + 1];
			}
			writel(premult ? M202_FMT_ABGR8888 : M202_FMT_XBGR8888,
			       m195_mdp + m195_pipe_base + M202_SRC_FORMAT);
			writel(M202_UNPACK_RGBA,
			       m195_mdp + m195_pipe_base + M202_SRC_UNPACK);
			ctl_layer |= (2 + stage) << M204_RGB0_SHIFT;
			m204_rgb0_upper = true;
		} else {
			m204_stage_upper(m202_pipes[asg[i]].base,
					 m202_pipes[asg[i]].is_vig, l,
					 pa[i + 1], stride[i + 1]);
			ctl_layer |= (2 + stage) <<
				     m202_pipes[asg[i]].layer_shift;
			flush |= m202_pipes[asg[i]].flush;
			new_mask |= BIT(asg[i]);
		}

		writel(premult ? M202_BLEND_OP_PREMULT : M202_BLEND_OP_OPAQUE,
		       m195_mdp + M202_LM0_BASE + M202_LM_BLEND_OP(stage));
		writel(0xff,
		       m195_mdp + M202_LM0_BASE + M202_LM_BLEND_FG(stage));
		writel(premult ? 0xff : 0x00,
		       m195_mdp + M202_LM0_BASE + M202_LM_BLEND_BG(stage));
		if (premult)
			bco |= BIT(1 + stage);		/* STAGEn_FG_ALPHA */
	}

	/* pipes staged before but not now unstage via the CTL write;
	 * keep their flush bits so the old config cannot latch late */
	for (i = 0; i < ARRAY_SIZE(m202_pipes); i++)
		if ((prev_mask & BIT(i)) && !(new_mask & BIT(i)))
			flush |= m202_pipes[i].flush;
	if (prev_rgb0 && !m204_rgb0_upper && base_scaled) {
		/* RGB0 dropped out entirely: restore the lk2nd format
		 * so a later plain FLIP finds the captured state */
		writel(m204_rgb0_fmt_orig,
		       m195_mdp + m195_pipe_base + M202_SRC_FORMAT);
		writel(m204_rgb0_unpack_orig,
		       m195_mdp + m195_pipe_base + M202_SRC_UNPACK);
	}
	if (m204_vig0_scaled && !base_scaled && !(new_mask & BIT(1))) {
		/* scaler off even though VIG0 is not restaged */
		writel(0, m195_mdp + M204_VIG0_BASE + M202_VIG_SCALE_CONFIG);
		writel(0, m195_mdp + M204_VIG0_BASE + M202_SRC_OP_MODE);
		flush |= M204_VIG0_FLUSH;
	}
	m204_vig0_scaled = base_scaled;

	writel(bco, m195_mdp + M202_LM0_BASE + M202_LM_BLEND_COLOR_OUT);
	writel(ctl_layer, m195_mdp + m195_ctl_base);
	writel(flush, m195_mdp + m195_ctl_base + M186_CTL_FLUSH);
	m195_flush_mask = flush;
	m195_flush_fc = m195_frame_count();
	m195_flush_queued = true;
	m221_note_queued();
	m195_displayed = mf->layer[0].slot;
	m202_staged_mask = new_mask;
	return 0;
}

/* The M202 v1 ABI (m202test, older adapters) translates 1:1 into the
 * unified engine: zero crops, surface dims = destination dims. */
static int m202_flip_multi_locked(const struct m202_flip_multi *mf)
{
	struct m204_flip_multi m4 = {};
	unsigned int i;

	if (!mf->nlayers || mf->nlayers > M202_MAX_LAYERS)
		return -EINVAL;
	m4.nlayers = mf->nlayers;
	for (i = 0; i < mf->nlayers; i++) {
		m4.layer[i].slot = mf->layer[i].slot;
		m4.layer[i].stride = mf->layer[i].stride;
		m4.layer[i].src_xy = 0;
		m4.layer[i].src_wh = mf->layer[i].dst_wh;
		m4.layer[i].img_wh = mf->layer[i].dst_wh;
		m4.layer[i].dst_xy = mf->layer[i].dst_xy;
		m4.layer[i].dst_wh = mf->layer[i].dst_wh;
		m4.layer[i].flags = mf->layer[i].flags;
	}
	return m204_flip_multi_locked(&m4);
}

/*
 * TB8703N-M197: minimal dma-buf exporter over the carveout slots so the
 * GPU (via drm prime import into msm GEM) can render directly into
 * scanout memory.  no-map regions still have valid struct pages on
 * arm64 (memblock keeps them in .memory), so a one-entry sg_table works.
 */
struct m197_buf_priv {
	phys_addr_t pa;
	size_t size;	/* M204: span may cover 2 contiguous slots */
};

static struct sg_table *m197_map_dma_buf(struct dma_buf_attachment *attach,
					 enum dma_data_direction dir)
{
	struct m197_buf_priv *priv = attach->dmabuf->priv;
	struct sg_table *sgt;
	int ret;

	pr_info("TB8703N-M197: map_dma_buf pa=%pa dev=%s dir=%d\n",
		&priv->pa, dev_name(attach->dev), dir);

	sgt = kzalloc(sizeof(*sgt), GFP_KERNEL);
	if (!sgt)
		return ERR_PTR(-ENOMEM);

	ret = sg_alloc_table(sgt, 1, GFP_KERNEL);
	if (ret) {
		kfree(sgt);
		return ERR_PTR(ret);
	}
	sg_set_page(sgt->sgl, pfn_to_page(PHYS_PFN(priv->pa)),
		    priv->size, 0);

	/* no-map memory has NO linear mapping: the default CPU cache
	 * maintenance in dma_map would clean D-cache through an unmapped
	 * VA and fault.  Every mapping of this carveout (kernel memremap,
	 * userspace remap_pfn_range, this dma-buf's mmap) is WC/uncached,
	 * so there is nothing to clean - skip the sync. */
	ret = dma_map_sgtable(attach->dev, sgt, dir, DMA_ATTR_SKIP_CPU_SYNC);
	if (ret) {
		sg_free_table(sgt);
		kfree(sgt);
		return ERR_PTR(ret);
	}
	return sgt;
}

static void m197_unmap_dma_buf(struct dma_buf_attachment *attach,
			       struct sg_table *sgt, enum dma_data_direction dir)
{
	dma_unmap_sgtable(attach->dev, sgt, dir, DMA_ATTR_SKIP_CPU_SYNC);
	sg_free_table(sgt);
	kfree(sgt);
}

static void m197_dmabuf_release(struct dma_buf *dmabuf)
{
	/* static carveout memory: only the priv wrapper goes away; the
	 * cached m197_dmabuf[] pointers (every slot of a span) are
	 * cleared under the lock */
	unsigned int i;

	mutex_lock(&m195_lock);
	for (i = 0; i < M200_TOTAL_SLOTS; i++)
		if (m197_dmabuf[i] == dmabuf) {
			m197_dmabuf[i] = NULL;
			m200_slot_span[i] = 0;
		}
	mutex_unlock(&m195_lock);
	kfree(dmabuf->priv);
}

static int m197_dmabuf_mmap(struct dma_buf *dmabuf, struct vm_area_struct *vma)
{
	struct m197_buf_priv *priv = dmabuf->priv;
	size_t len = vma->vm_end - vma->vm_start;

	if (len > PAGE_ALIGN(priv->size) || vma->vm_pgoff)
		return -EINVAL;

	vma->vm_page_prot = pgprot_writecombine(vma->vm_page_prot);
	return remap_pfn_range(vma, vma->vm_start, PHYS_PFN(priv->pa), len,
			       vma->vm_page_prot);
}

static const struct dma_buf_ops m197_dmabuf_ops = {
	.map_dma_buf = m197_map_dma_buf,
	.unmap_dma_buf = m197_unmap_dma_buf,
	.release = m197_dmabuf_release,
	.mmap = m197_dmabuf_mmap,
};

/* Caller holds m195_lock.  span > 1 exports contiguous fb3 slots as
 * one buffer (M204: oversized wallpaper surfaces). */
static int m197_export_locked(u32 slot, u32 span)
{
	DEFINE_DMA_BUF_EXPORT_INFO(exp_info);
	struct m197_buf_priv *priv;
	struct dma_buf *dmabuf = m197_dmabuf[slot];
	unsigned int k;
	int fd;

	if (!span || slot + span > m195_nslots())
		return -EINVAL;
	/* spans never straddle the fb2/fb3 pool boundary (different PAs) */
	if (span > 1 && slot < M195_NBUF)
		return -EINVAL;

	if (!dmabuf) {
		for (k = 0; k < span; k++)
			if (m197_dmabuf[slot + k])
				return -EBUSY;
		priv = kzalloc(sizeof(*priv), GFP_KERNEL);
		if (!priv)
			return -ENOMEM;
		priv->pa = m195_slot_pa(slot);
		priv->size = (size_t)span * M195_BUF_STRIDE;

		exp_info.ops = &m197_dmabuf_ops;
		exp_info.size = priv->size;
		exp_info.flags = O_RDWR | O_CLOEXEC;
		exp_info.priv = priv;
		dmabuf = dma_buf_export(&exp_info);
		if (IS_ERR(dmabuf)) {
			kfree(priv);
			return PTR_ERR(dmabuf);
		}
		for (k = 0; k < span; k++)
			m197_dmabuf[slot + k] = dmabuf;
		m200_slot_span[slot] = span;
	} else {
		get_dma_buf(dmabuf);
	}

	fd = dma_buf_fd(dmabuf, O_RDWR | O_CLOEXEC);
	if (fd < 0)
		dma_buf_put(dmabuf);
	return fd;
}

static int m197_lookup(int ufd)
{
	struct dma_buf *dmabuf;
	unsigned int i;
	int ret = -ENOENT;

	dmabuf = dma_buf_get(ufd);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);

	mutex_lock(&m195_lock);
	for (i = 0; i < M200_TOTAL_SLOTS; i++) {
		if (m197_dmabuf[i] == dmabuf) {
			ret = i;
			break;
		}
	}
	mutex_unlock(&m195_lock);
	dma_buf_put(dmabuf);
	return ret;
}

/*
 * TB8703N-M200: hand out the first app-pool slot with no live dma-buf.
 * Slot lifetime rides the dma-buf refcount (PRIME import holds it),
 * so a freed app buffer automatically returns its slot to the pool.
 * Caller holds m195_lock.
 */
static int m200_alloc_app_locked(u32 nslots)
{
	u32 slot;
	unsigned int k;

	if (!m200_app_pool)
		return -ENODEV;

	for (slot = M195_NBUF; slot + nslots <= M200_TOTAL_SLOTS; slot++) {
		bool free = true;

		for (k = 0; k < nslots; k++)
			if (m197_dmabuf[slot + k]) {
				free = false;
				break;
			}
		if (free)
			return m197_export_locked(slot, nslots);
	}

	return -ENOSPC;
}

static long m195_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	long ret = 0;

	if (!m195_powered())
		return -ENODEV;

	switch (cmd) {
	case M195_IOC_GET_INFO: {
		struct m195_info info = {};

		mutex_lock(&m195_lock);
		info.back_pa = m195_back_pa;
		info.size = M195_FB_SIZE;
		info.displayed = m195_displayed;
		info.frame_count = m195_frame_count();
		info.line_count = m178_intf1 ?
			readl_relaxed(m178_intf1 + M178_INTF_LINE_COUNT) : 0;
		info.flush_pending = m195_flush_pending();
		mutex_unlock(&m195_lock);

		if (copy_to_user((void __user *)arg, &info, sizeof(info)))
			ret = -EFAULT;
		break;
	}
	case M195_IOC_FLIP: {
		u32 which;

		if (get_user(which, (u32 __user *)arg)) {
			ret = -EFAULT;
			break;
		}
		mutex_lock(&m195_lock);
		ret = m195_flip_locked(which);
		mutex_unlock(&m195_lock);
		break;
	}
	case M195_IOC_EXPORT_BUF: {
		u32 slot;

		if (get_user(slot, (u32 __user *)arg)) {
			ret = -EFAULT;
			break;
		}
		mutex_lock(&m195_lock);
		ret = m197_export_locked(slot, 1);
		mutex_unlock(&m195_lock);
		break;
	}
	case M195_IOC_LOOKUP_BUF: {
		int ufd;

		if (get_user(ufd, (int __user *)arg)) {
			ret = -EFAULT;
			break;
		}
		ret = m197_lookup(ufd);
		break;
	}
	case M195_IOC_ALLOC_APP_BUF:
		mutex_lock(&m195_lock);
		ret = m200_alloc_app_locked(1);
		mutex_unlock(&m195_lock);
		break;
	case M195_IOC_ALLOC_APP_BUF2: {
		u32 size, nslots;

		if (get_user(size, (u32 __user *)arg)) {
			ret = -EFAULT;
			break;
		}
		nslots = DIV_ROUND_UP(size ?: 1, (u32)M195_BUF_STRIDE);
		if (nslots > 2) {	/* wallpaper-class cap: 2 slots */
			ret = -EINVAL;
			break;
		}
		mutex_lock(&m195_lock);
		ret = m200_alloc_app_locked(nslots);
		mutex_unlock(&m195_lock);
		break;
	}
	case M195_IOC_FLIP_MULTI: {
		struct m202_flip_multi mf;

		if (copy_from_user(&mf, (void __user *)arg, sizeof(mf))) {
			ret = -EFAULT;
			break;
		}
		mutex_lock(&m195_lock);
		ret = m202_flip_multi_locked(&mf);
		mutex_unlock(&m195_lock);
		break;
	}
	case M195_IOC_FLIP_MULTI2: {
		struct m204_flip_multi mf;

		if (copy_from_user(&mf, (void __user *)arg, sizeof(mf))) {
			ret = -EFAULT;
			break;
		}
		mutex_lock(&m195_lock);
		ret = m204_flip_multi_locked(&mf);
		mutex_unlock(&m195_lock);
		break;
	}
	case M195_IOC_DIAG: {
		struct m202_diag d;
		unsigned int i;

		mutex_lock(&m195_lock);
		d.cur_src[0] = readl_relaxed(m195_mdp + m195_pipe_base +
					     M202_CURRENT_SRC0_ADDR);
		for (i = 0; i < ARRAY_SIZE(m202_pipes); i++)
			d.cur_src[i + 1] = readl_relaxed(m195_mdp +
					m202_pipes[i].base +
					M202_CURRENT_SRC0_ADDR);
		d.ctl_layer = readl_relaxed(m195_mdp + m195_ctl_base);
		d.intr_status = readl_relaxed(m195_mdp +
					      M202_MDP_INTR_STATUS);
		if (d.intr_status & M202_INTR_INTF1_UNDERRUN) {
			/* M205A: shared with the 1 kHz sampler, which
			 * normally wins the race to clear the bit */
			m205_hits++;
			writel(M202_INTR_INTF1_UNDERRUN,
			       m195_mdp + M202_MDP_INTR_CLEAR);
		}
		d.underruns = m205_hits;
		d.nstaged = hweight32(m202_staged_mask) +
			    (m204_rgb0_upper ? 1 : 0);
		d.frame_count = m195_frame_count();
		mutex_unlock(&m195_lock);

		if (copy_to_user((void __user *)arg, &d, sizeof(d)))
			ret = -EFAULT;
		break;
	}
	case M195_IOC_DIAG2: {
		struct m205_diag2 d2 = {};
		unsigned int i;

		mutex_lock(&m195_lock);
		d2.v1.cur_src[0] = readl_relaxed(m195_mdp + m195_pipe_base +
						 M202_CURRENT_SRC0_ADDR);
		for (i = 0; i < ARRAY_SIZE(m202_pipes); i++)
			d2.v1.cur_src[i + 1] = readl_relaxed(m195_mdp +
					m202_pipes[i].base +
					M202_CURRENT_SRC0_ADDR);
		d2.v1.ctl_layer = readl_relaxed(m195_mdp + m195_ctl_base);
		d2.v1.intr_status = readl_relaxed(m195_mdp +
						  M202_MDP_INTR_STATUS);
		d2.v1.underruns = m205_hits;
		d2.v1.nstaged = hweight32(m202_staged_mask) +
				(m204_rgb0_upper ? 1 : 0);
		d2.v1.frame_count = m195_frame_count();

		d2.sampler_polls = m205_polls;
		d2.underrun_hits = m205_hits;
		d2.underrun_active_hits = m205_active_hits;
		d2.underrun_last_line = m205_last_line;
		if (m178_intf1) {
			d2.underflow_color = readl_relaxed(m178_intf1 +
					M178_INTF_UNDERFLOW_COLOR);
			d2.intf_timing_en = readl_relaxed(m178_intf1 +
					M178_INTF_TIMING_EN);
			d2.intf_config = readl_relaxed(m178_intf1 +
					M178_INTF_CONFIG);
			d2.prog_fetch_start = readl_relaxed(m178_intf1 +
					M178_INTF_PROG_FETCH);
		}
		d2.underrun_last_fc = m205_last_fc;
		d2.underrun_streak_cur = m205_streak_cur;
		d2.underrun_streak_max = m205_streak_max;
		for (i = 0; i < 16; i++)
			d2.underrun_line_hist[i] = m205_line_hist[i];
		if (m178_dsi) {
			d2.dsi_ctrl = readl_relaxed(m178_dsi + M178_DSI_CTRL);
			d2.dsi_status0 = readl_relaxed(m178_dsi +
					M178_DSI_STATUS0);
			d2.dsi_fifo_status = readl_relaxed(m178_dsi +
					M178_DSI_FIFO_STATUS);
		}
		d2.lm_bco = readl_relaxed(m195_mdp + M202_LM0_BASE +
					  M202_LM_BLEND_COLOR_OUT);
		d2.lm_border[0] = readl_relaxed(m195_mdp + M202_LM0_BASE +
						M204_LM_BORDER_COLOR_0);
		d2.lm_border[1] = readl_relaxed(m195_mdp + M202_LM0_BASE +
						M204_LM_BORDER_COLOR_1);
		for (i = 0; i < 4; i++) {
			d2.lm_blend_op[i] = readl_relaxed(m195_mdp +
					M202_LM0_BASE + M202_LM_BLEND_OP(i));
			d2.lm_blend_fg[i] = readl_relaxed(m195_mdp +
					M202_LM0_BASE + M202_LM_BLEND_FG(i));
			d2.lm_blend_bg[i] = readl_relaxed(m195_mdp +
					M202_LM0_BASE + M202_LM_BLEND_BG(i));
			d2.sspp_danger[i] = readl_relaxed(m195_mdp +
					m205_diag_pipes[i] +
					M205_SSPP_DANGER_LUT);
			d2.sspp_safe[i] = readl_relaxed(m195_mdp +
					m205_diag_pipes[i] +
					M205_SSPP_SAFE_LUT);
			d2.sspp_qos_ctrl[i] = readl_relaxed(m195_mdp +
					m205_diag_pipes[i] +
					M205_SSPP_QOS_CTRL);
			d2.sspp_creq[i] = readl_relaxed(m195_mdp +
					m205_diag_pipes[i] +
					M205_SSPP_CREQ_LUT);
			d2.vbif_qos_remap[i] = m205_vbif ?
				readl_relaxed(m205_vbif +
					      M205_VBIF_QOS_REMAP(i)) : 0;
		}
		if (m205_vbif) {
			d2.vbif_rd_lim[0] = readl_relaxed(m205_vbif +
					M205_VBIF_RD_LIM_CONF(0));
			d2.vbif_rd_lim[1] = readl_relaxed(m205_vbif +
					M205_VBIF_RD_LIM_CONF(1));
			d2.vbif_out_rd_lim = readl_relaxed(m205_vbif +
					M205_VBIF_OUT_RD_LIM);
		}
		mutex_unlock(&m195_lock);

		if (copy_to_user((void __user *)arg, &d2, sizeof(d2)))
			ret = -EFAULT;
		break;
	}
	case M195_IOC_WAIT_LATCH:
		mutex_lock(&m195_lock);
		ret = m195_wait_latch_locked();
		mutex_unlock(&m195_lock);
		break;
	case M195_IOC_WAIT_VSYNC: {
		u32 fc0 = m195_frame_count();
		unsigned int waited = 0;

		while ((s32)(m195_frame_count() - fc0) <= 0 &&
		       waited < M195_VSYNC_TIMEOUT_US) {
			usleep_range(500, 1000);
			waited += 1000;
		}
		if (waited >= M195_VSYNC_TIMEOUT_US)
			ret = -ETIMEDOUT;
		break;
	}
	case M195_IOC_GET_LATCH_FENCE: {
		struct m221_fence *mf;
		struct dma_fence *fence = NULL;
		struct sync_file *sf;
		unsigned long flags;
		int fd;

		if (!m221_thread) {
			ret = -ENODEV;
			break;
		}
		fd = get_unused_fd_flags(O_CLOEXEC);
		if (fd < 0) {
			ret = fd;
			break;
		}
		/* speculative alloc outside the spinlock */
		mf = kzalloc(sizeof(*mf), GFP_KERNEL);

		spin_lock_irqsave(&m221_slock, flags);
		if (mf && m221_queued_seq > m221_signaled_seq) {
			dma_fence_init(&mf->base, &m221_fence_ops,
				       &m221_slock, m221_fence_ctx,
				       m221_queued_seq);
			list_add_tail(&mf->node, &m221_fences);
			fence = &mf->base;	/* init ref = list ref */
			mf = NULL;
		}
		spin_unlock_irqrestore(&m221_slock, flags);
		kfree(mf);

		if (fence) {
			sf = sync_file_create(fence);	/* takes own ref */
		} else {
			/* nothing in flight: already on glass */
			fence = dma_fence_get_stub();
			sf = sync_file_create(fence);
			dma_fence_put(fence);
		}
		if (!sf) {
			/* a listed fence stays; the poller reaps it */
			put_unused_fd(fd);
			ret = -ENOMEM;
			break;
		}
		fd_install(fd, sf->file);
		ret = fd;
		break;
	}
	case M195_IOC_WAIT_VSYNC2: {
		struct m221_vsync v = {};
		unsigned long flags;
		u64 count0;
		long w;

		if (!m221_thread) {
			ret = -ENODEV;
			break;
		}
		count0 = m221_vsync_count;	/* u64 read atomic on arm64 */
		w = wait_event_interruptible_timeout(m221_wq,
				m221_vsync_count != count0,
				msecs_to_jiffies(M221_VSYNC2_TIMEOUT_MS));
		if (w == 0) {
			ret = -ETIMEDOUT;
			break;
		}
		if (w < 0) {
			ret = w;	/* -ERESTARTSYS */
			break;
		}
		spin_lock_irqsave(&m221_slock, flags);
		v.timestamp_ns = m221_vsync_ns;
		v.frame_count = m221_vsync_fc;
		spin_unlock_irqrestore(&m221_slock, flags);
		if (copy_to_user((void __user *)arg, &v, sizeof(v)))
			ret = -EFAULT;
		break;
	}
	default:
		ret = -ENOTTY;
	}

	return ret;
}

static int m195_mmap(struct file *file, struct vm_area_struct *vma)
{
	size_t len = vma->vm_end - vma->vm_start;

	if (len > PAGE_ALIGN(M195_FB_SIZE) || vma->vm_pgoff)
		return -EINVAL;

	vma->vm_page_prot = pgprot_writecombine(vma->vm_page_prot);
	return remap_pfn_range(vma, vma->vm_start, PHYS_PFN(m195_back_pa),
			       len, vma->vm_page_prot);
}

static const struct file_operations m195_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = m195_ioctl,
	.mmap = m195_mmap,
};

static struct miscdevice m195_miscdev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "tb8703n_scanout",
	.fops = &m195_fops,
	.mode = 0666,
};

static int __init m195_flip_init(void)
{
	static const struct { const char *name; u32 base; u32 flush; } pipes[] = {
		{ "VIG0", 0x04000, BIT(0)  },
		{ "RGB0", 0x14000, BIT(3)  },
		{ "RGB1", 0x16000, BIT(4)  },
		{ "DMA0", 0x24000, BIT(11) },
	};
	static const u32 ctls[] = { 0x01000, 0x01200, 0x01400 };
	unsigned int i;
	int ret;

	if (!strstr(saved_command_line, "lk2nd.pass-simplefb") ||
	    strstr(saved_command_line, "lk2nd.m102=1"))
		return 0;

	if (!m195_powered()) {
		pr_warn("TB8703N-M195: MDSS unpowered, flip disabled\n");
		return 0;
	}

	m195_mdp = ioremap(M186_MDP_PA, M186_MDP_WIN);
	if (!m195_mdp) {
		pr_warn("TB8703N-M195: MDP ioremap failed\n");
		return 0;
	}

	m195_pipe_base = 0;
	for (i = 0; i < ARRAY_SIZE(pipes); i++) {
		if (readl_relaxed(m195_mdp + pipes[i].base + M186_SRC0_ADDR) ==
		    M186_FB_PA) {
			m195_pipe_base = pipes[i].base;
			m195_pipe_flush = pipes[i].flush;
			pr_info("TB8703N-M195: scanout pipe %s\n",
				pipes[i].name);
			break;
		}
	}
	if (!m195_pipe_base) {
		pr_warn("TB8703N-M195: no pipe fetches %08x, flip disabled\n",
			M186_FB_PA);
		goto err_unmap;
	}

	m195_ctl_base = ctls[0];
	for (i = 0; i < ARRAY_SIZE(ctls); i++) {
		if (readl_relaxed(m195_mdp + ctls[i] + 0x000)) {
			m195_ctl_base = ctls[i];
			break;
		}
	}

	/* TB8703N-M202: capture the lk2nd single-pipe mixer state that
	 * every teardown restores.  The upper-stage pipe table assumes
	 * the base is RGB0 (it always is: lk2nd programs RGB0). */
	m202_ctl_layer_orig = readl_relaxed(m195_mdp + m195_ctl_base);
	m202_bco_orig = readl_relaxed(m195_mdp + M202_LM0_BASE +
				      M202_LM_BLEND_COLOR_OUT);
	m202_lm_out = readl_relaxed(m195_mdp + M202_LM0_BASE +
				    M202_LM_OUT_SIZE);
	m202_ok = (m195_pipe_base == 0x14000) && m202_lm_out;

	/* TB8703N-M204: capture the lk2nd base-pipe format so the
	 * scaled-base arrangement (which repurposes RGB0 as an upper)
	 * can restore raw-scanout state on teardown.  Runs after the
	 * M186 R/B swap (same initcall level, earlier in this file),
	 * so the captured unpack is the corrected XBGR pattern. */
	m204_rgb0_fmt_orig = readl_relaxed(m195_mdp + m195_pipe_base +
					   M202_SRC_FORMAT);
	m204_rgb0_unpack_orig = readl_relaxed(m195_mdp + m195_pipe_base +
					      M202_SRC_UNPACK);

	/* The buffers are the DTS no-map carveout; refuse to run on a
	 * DTB that does not reserve it (older image lineage). */
	{
		struct device_node *np;
		struct resource res;

		np = of_find_node_by_name(NULL, "tb8703n-fb2");
		if (!np || of_address_to_resource(np, 0, &res) ||
		    res.start != M195_CARVEOUT_PA ||
		    resource_size(&res) < M195_CARVEOUT_SIZE) {
			pr_warn("TB8703N-M195: no tb8703n-fb2 carveout in DT, flip disabled\n");
			of_node_put(np);
			goto err_unmap;
		}
		of_node_put(np);
	}

	m195_back_pa = M195_CARVEOUT_PA;
	m195_back_va = memremap(M195_CARVEOUT_PA, M195_CARVEOUT_SIZE,
				MEMREMAP_WC);
	if (!m195_back_va) {
		pr_warn("TB8703N-M195: back buffer memremap failed, flip disabled\n");
		goto err_unmap;
	}
	memset(m195_back_va, 0, M195_CARVEOUT_SIZE);

	/* TB8703N-M200: optional app-buffer slot pool (tb8703n-fb3). */
	{
		struct device_node *np;
		struct resource res;

		np = of_find_node_by_name(NULL, "tb8703n-fb3");
		if (np && !of_address_to_resource(np, 0, &res) &&
		    res.start == M200_APP_POOL_PA &&
		    resource_size(&res) >= M200_APP_POOL_SIZE) {
			m200_app_va = memremap(M200_APP_POOL_PA,
					       M200_APP_POOL_SIZE,
					       MEMREMAP_WC);
			if (m200_app_va) {
				memset(m200_app_va, 0, M200_APP_POOL_SIZE);
				m200_app_pool = true;
			}
		}
		of_node_put(np);
	}

	ret = misc_register(&m195_miscdev);
	if (ret) {
		pr_warn("TB8703N-M195: misc_register failed (%d)\n", ret);
		memunmap(m195_back_va);
		m195_back_va = NULL;
		goto err_unmap;
	}

	pr_info("TB8703N-M195: flip ready, back=%pa pipe@%05x ctl@%05x\n",
		&m195_back_pa, m195_pipe_base, m195_ctl_base);
	pr_info("TB8703N-M197: zero-copy export ready (%u slots x 0x%lx)\n",
		M195_NBUF, M195_BUF_STRIDE);
	if (m200_app_pool)
		pr_info("TB8703N-M200: app slot pool ready (%u slots @ %#lx)\n",
			M200_APP_SLOTS, M200_APP_POOL_PA);
	else
		pr_info("TB8703N-M200: app slot pool absent (no tb8703n-fb3), direct-flip limited to client targets\n");
	if (m202_ok)
		pr_info("TB8703N-M202: multi-plane ready (lm_out=%ux%u ctl_layer=%08x bco=%08x)\n",
			m202_lm_out & 0xffff, m202_lm_out >> 16,
			m202_ctl_layer_orig, m202_bco_orig);
	else
		pr_warn("TB8703N-M202: multi-plane DISABLED (pipe@%05x lm_out=%08x)\n",
			m195_pipe_base, m202_lm_out);
	if (m202_ok)
		pr_info("TB8703N-M204: scaled-base multi-plane ready (rgb0 fmt=%08x unpack=%08x)\n",
			m204_rgb0_fmt_orig, m204_rgb0_unpack_orig);

	/* TB8703N-M205A: VBIF window + 1 kHz underrun sampler.  The boot
	 * line records the lk2nd-inherited underflow color (0xff = the
	 * blue of the 2026-08-17 incident) and the POR VBIF QoS remap
	 * values this scanout runs with until M205B programs them. */
	m205_vbif = ioremap(M205_VBIF_PA, SZ_4K);

	/* TB8703N-M205B: stock-4.9 VBIF QoS remap for the display xins.
	 * lk2nd's rev-1.16 remapper setup bails, leaving the identity POR
	 * map (danger level i -> AXI priority i, floor 0): every
	 * non-danger display read arbitrates at the LOWEST priority and
	 * loses to CPU/GPU bursts - the chronic active-video INTF1
	 * underruns measured on m205a (~7.6% of ms under load), each of
	 * which scans out the blue UNDERFLOW_COLOR (2026-08-17 incident).
	 * Stock DT: qcom,mdss-vbif-qos-rt-setting = <1 2 2 2> for every
	 * RT xin (VIG0=0, RGB0=1, DMA0=2, RGB1=5): non-danger floor is
	 * raised to 1, danger maps to 2. */
	if (m205_vbif) {
		static const u8 rt_qos[4] = { 1, 2, 2, 2 };
		static const u8 rt_xins[] = { 0, 1, 2, 5 };
		unsigned int lvl, x;

		for (lvl = 0; lvl < 4; lvl++) {
			u32 val = readl_relaxed(m205_vbif +
					M205_VBIF_QOS_REMAP(lvl));

			for (x = 0; x < ARRAY_SIZE(rt_xins); x++) {
				u32 shift = rt_xins[x] * 2;

				val &= ~(0x3u << shift);
				val |= (u32)rt_qos[lvl] << shift;
			}
			writel(val, m205_vbif + M205_VBIF_QOS_REMAP(lvl));
		}
		pr_info("TB8703N-M205B: VBIF RT QoS remap -> %08x/%08x/%08x/%08x\n",
			readl_relaxed(m205_vbif + M205_VBIF_QOS_REMAP(0)),
			readl_relaxed(m205_vbif + M205_VBIF_QOS_REMAP(1)),
			readl_relaxed(m205_vbif + M205_VBIF_QOS_REMAP(2)),
			readl_relaxed(m205_vbif + M205_VBIF_QOS_REMAP(3)));
	}

	/* TB8703N-M205D: stock-4.9 per-xin read OT limits.  m205a-c showed
	 * the residual 4-pipe underrun is priority-independent (identical
	 * 60/s top-of-frame rate before and after M205B): the pipes cannot
	 * keep enough read requests in flight to ride out DDR latency at
	 * the frame-start/status-bar band where all 4 xins fetch at once.
	 * Downstream mdss_mdp_set_ot_limit() writes
	 * qcom,mdss-default-ot-rd-limit = <0x20> into RD_LIM_CONF for every
	 * RT display xin (dynamic reduction applies only to rot/WB), then
	 * halts + unhalts the xin so the VBIF latches the new limit.  lk2nd
	 * never programs this, leaving the POR value (logged below). */
	if (m205_vbif) {
		static const u8 rt_xins[] = { 0, 1, 2, 5 };
		unsigned int x;

		pr_info("TB8703N-M205D: POR rd_lim=%08x/%08x out_rd=%08x\n",
			readl_relaxed(m205_vbif + M205_VBIF_RD_LIM_CONF(0)),
			readl_relaxed(m205_vbif + M205_VBIF_RD_LIM_CONF(1)),
			readl_relaxed(m205_vbif + M205_VBIF_OUT_RD_LIM));

		for (x = 0; x < ARRAY_SIZE(rt_xins); x++) {
			u32 xin = rt_xins[x];
			u32 off = M205_VBIF_RD_LIM_CONF(xin / 4);
			u32 shift = (xin % 4) * 8;
			u32 val = readl_relaxed(m205_vbif + off);
			int t;

			if (((val >> shift) & 0xff) == M205_OT_RD_LIMIT)
				continue;
			val &= ~(0xffu << shift);
			val |= (u32)M205_OT_RD_LIMIT << shift;
			writel(val, m205_vbif + off);

			/* halt/unhalt latches the new OT (downstream
			 * mdss_mdp_set_ot_limit; ~us for an active xin) */
			val = readl_relaxed(m205_vbif +
					    M205_VBIF_XIN_HALT_CTRL0);
			writel(val | BIT(xin),
			       m205_vbif + M205_VBIF_XIN_HALT_CTRL0);
			for (t = 0; t < 100; t++) {
				if (readl_relaxed(m205_vbif +
				    M205_VBIF_XIN_HALT_CTRL1) & BIT(xin))
					break;
				udelay(10);
			}
			if (t == 100)
				pr_warn("TB8703N-M205D: xin%u halt timeout\n",
					xin);
			val = readl_relaxed(m205_vbif +
					    M205_VBIF_XIN_HALT_CTRL0);
			writel(val & ~BIT(xin),
			       m205_vbif + M205_VBIF_XIN_HALT_CTRL0);
		}
		pr_info("TB8703N-M205D: rd_lim -> %08x/%08x (rt xins 0/1/2/5 = 0x%02x)\n",
			readl_relaxed(m205_vbif + M205_VBIF_RD_LIM_CONF(0)),
			readl_relaxed(m205_vbif + M205_VBIF_RD_LIM_CONF(1)),
			M205_OT_RD_LIMIT);
	}

	m205_thread = kthread_run(m205_sampler_fn, NULL, "tb8703n-m205");
	if (IS_ERR(m205_thread)) {
		pr_warn("TB8703N-M205A: sampler kthread failed (%ld)\n",
			PTR_ERR(m205_thread));
		m205_thread = NULL;
	}

	/* TB8703N-M221: latch-fence timeline + hw-vsync poller. */
	m221_fence_ctx = dma_fence_context_alloc(1);
	m221_thread = kthread_run(m221_poller_fn, NULL, "tb8703n-m221");
	if (IS_ERR(m221_thread)) {
		pr_warn("TB8703N-M221: poller kthread failed (%ld), fence/vsync2 ioctls disabled\n",
			PTR_ERR(m221_thread));
		m221_thread = NULL;
	} else {
		pr_info("TB8703N-M221: latch fence + hw vsync ready (line=%u ns, ctx=%llu)\n",
			(u32)M221_LINE_NS, m221_fence_ctx);
	}
	pr_info("TB8703N-M205E: upper-pipe SW pixel ext recipe active\n");
	pr_info("TB8703N-M205C: intf_config=%08x prog_fetch_start=%u\n",
		m178_intf1 ? readl_relaxed(m178_intf1 +
				M178_INTF_CONFIG) : 0xdeadbeef,
		m178_intf1 ? readl_relaxed(m178_intf1 +
				M178_INTF_PROG_FETCH) : 0);
	pr_info("TB8703N-M205A: sampler %s underflow_color=%08x vbif_qos_remap=%08x/%08x/%08x/%08x\n",
		m205_thread ? "running" : "OFF",
		m178_intf1 ? readl_relaxed(m178_intf1 +
				M178_INTF_UNDERFLOW_COLOR) : 0xdeadbeef,
		m205_vbif ? readl_relaxed(m205_vbif +
				M205_VBIF_QOS_REMAP(0)) : 0xdeadbeef,
		m205_vbif ? readl_relaxed(m205_vbif +
				M205_VBIF_QOS_REMAP(1)) : 0xdeadbeef,
		m205_vbif ? readl_relaxed(m205_vbif +
				M205_VBIF_QOS_REMAP(2)) : 0xdeadbeef,
		m205_vbif ? readl_relaxed(m205_vbif +
				M205_VBIF_QOS_REMAP(3)) : 0xdeadbeef);
	return 0;

err_unmap:
	iounmap(m195_mdp);
	m195_mdp = NULL;
	return 0;
}
late_initcall_sync(m195_flip_init);

/*
 * TB8703N-M184 (one-shot, best-effort): claim the MDSS scanout branch
 * clocks so nothing else can wind their enable counts to zero.  The
 * clk_disable_unused race this used to guard is now closed at the
 * source: gcc-msm8953 flags all seven branches CLK_IGNORE_UNUSED for
 * the simplefb handoff (TB8703N-M201D, proven on the 01:43Z m201d
 * boot).  The M201C bounded-retry variant is reverted - it blocked
 * kernel_init for its full 2000ms budget while gcc probed 60ms after
 * it gave up (m201c/m201d dmesg), i.e. it only ever added 2s of boot
 * time.  EPROBE_DEFER here is fine now.
 */
static int __init m184_claim_mdss_core_clks(void)
{
	static const struct { unsigned int id; const char *name; } claims[] = {
		{ GCC_MDSS_AHB_CLK,   "gcc_mdss_ahb_clk"   },
		{ GCC_MDSS_AXI_CLK,   "gcc_mdss_axi_clk"   },
		{ GCC_MDSS_MDP_CLK,   "gcc_mdss_mdp_clk"   },
		{ GCC_MDSS_VSYNC_CLK, "gcc_mdss_vsync_clk" },
		{ GCC_MDSS_BYTE0_CLK, "gcc_mdss_byte0_clk" },
		{ GCC_MDSS_PCLK0_CLK, "gcc_mdss_pclk0_clk" },
		{ GCC_MDSS_ESC0_CLK,  "gcc_mdss_esc0_clk"  },
	};
	struct of_phandle_args clkspec;
	struct device_node *gcc;
	unsigned int i;

	if (!strstr(saved_command_line, "lk2nd.pass-simplefb") ||
	    strstr(saved_command_line, "lk2nd.m102=1"))
		return 0;

	/*
	 * TB8703N-D3B (SPEC-DISPLAY-03 d3-b): the imperative M184 claim is
	 * retired.  Since d3-a the /chosen framebuffer node makes simplefb
	 * itself hold all seven MDSS clocks plus the MDSS_GDSC genpd, so
	 * the enable counts these claims used to pin must now be backed by
	 * simplefb (clk_summary is the on-device judge).  M201D's
	 * CLK_IGNORE_UNUSED flags still cover the clk_disable_unused sweep
	 * at this ladder level (removed separately at d3-e).
	 */
	pr_info("TB8703N-D3B: M184 mdss clk claim disabled (declarative keepalive)\n");
	return 0;

	gcc = of_find_compatible_node(NULL, NULL, "qcom,gcc-msm8953");
	if (!gcc) {
		pr_warn("TB8703N-M184: gcc node not found\n");
		return 0;
	}

	for (i = 0; i < ARRAY_SIZE(claims); i++) {
		struct clk *clk;
		int ret;

		clkspec.np = gcc;
		clkspec.args_count = 1;
		clkspec.args[0] = claims[i].id;

		clk = of_clk_get_from_provider(&clkspec);
		if (IS_ERR(clk)) {
			pr_info("TB8703N-M184: get %s deferred/failed (%ld) - M201D flags cover the sweep\n",
				claims[i].name, PTR_ERR(clk));
			continue;
		}

		ret = clk_prepare_enable(clk);
		pr_info("TB8703N-M184: claimed %s rc=%d\n",
			claims[i].name, ret);
	}

	of_node_put(gcc);
	return 0;
}
late_initcall(m184_claim_mdss_core_clks);
