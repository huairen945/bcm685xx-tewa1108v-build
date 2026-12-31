#!/usr/bin/env python3
"""
Patch crysister/bcm685xx-packages bcm6856-pon kernel driver for TEWA-1108V (GN28L97B):
1. bcm6856_pon_bob.c: Read Semtech GN28L97B live RX_LOS status from Page 0x80[0xA6]
   (0x00=lit, 0x01=dark) instead of A2h[0x6E] bit 1, and avoid false los_dark_fiber
   lockouts on TEWA-1108V GPIO 8 when Page 0x80[0xA6]=0 and rx_power >= 0.5 uW.
   Preserve fail-safe LOS when I2C fails, Page 0x80 is unreadable, or fiber is dark.
2. bcm6856_pon_serdes.c: Align auto_probe_step() optical-present gate with bob->los
   and Page 0x80 validity.
3. bcm6856_pon_main.c: Fix inverted auto_probe_step() trigger condition
   (!serdes_pll_lock -> active_mode == OFF) for older upstream trees; newer
   upstream (>= b6fef76e) already contains this fix and is skipped.
4. bcm6856_pon_ngpon.c: Align NGPON_RX PLOAM broadcast filter registers with
   stock ngponstack.ko so 0x3FE PLOAMs (Burst_Profile in O2) are not dropped:
   - NGPON_RX_PLOAM_TRFC(0) (+0x0090) = 0x400 (ONU-ID 0x000, FILT_EN=1)
   - NGPON_RX_PLOAM_TRFC(1) (+0x0094) = 0x7FE (ONU-ID 0x3FE, FILT_EN=1)
   - NGPON_RX_PLOAM_BCST    (+0x0098) = 0x7FF (ONU-ID 0x3FF, FILT_EN=1)
   - NGPON_RX_PLP2_BCST(0..1) (+0x00a8/+0x00ac) = 0 (NG-PON2 only)
   - NGPON_RX_ASSIGN_LAST_FLOW (+0x0600) = 0xDA62 (stock ngpon_link_reset)
   - Do not write NGPON_RX_PROP_IDLE_PORTID (+0x0f28); stock leaves reset default
   - NGPON_RX_RCVRCFG (+0x0004) |= TMF_EN (BIT(5)): stock init_globals sets
     g_xgpon_db[0x100]=1 (TMF_ENABLE, bit5) so stock RCVRCFG = 0x21 instead of
     RX_EN-only 0x01; required for NGPON_RX to forward frames to BBH_RX_WAN.
5. bcm6856_pon_main.c: Expose NGPON_RX PONID/SFC/PLOAM-filter/PLP PM registers
   in /sys/kernel/debug/bcm6856_pon/regs and BBH_RX_WAN PM/DBG counters in
   /sys/kernel/debug/bcm6856_pon/xrdp_wan for PLOAM reception diagnostics.
6. bcm6856_xrdp_main.c: Align BBH_RX_WAN (channel 6) configuration with stock
   rdpa.ko bbh_rx_cfg(6) / _data_path_init:
   - EXCLQCFG = 0x00300003 (adds BIT(20) EXC_EN required for PON exception/PLOAM
     dispatch; stock enables it before PLOAM_EN / USER_PRIORITY3_EN / NO_CHECK)
   - SDMACFG = 0x00002020 (stock channel-6 SDMA table entry {0x00,0x20,0x16})
   - MINPKT0 = 0x60600e40, MAXPKT1 = 0x00000000 (stock slot2/3 values)
7. XG-PON 优先复用已核实空闲的 CFE 专用队列 13，否则保留原厂 Linux 队列 7。
   实机核对 DISPVIQ、对应队列的 bf_in、dispcong 第二项、inploam 和 rx_ploam。
8. XG-PON 先使能接收模块，再启用普通和专用队列，记录各阶段的队列与接收状态。
9. 启动服务同步配置时，若 auto 已在 XG-PON O2 同步且发射关闭，跳过重复模式写入。
10. 使用 VIQ13 时保留其已有配置，回退到 VIQ7 时沿用 build-15 的限额。
"""
import sys
from pathlib import Path

from patch_pon_diag import patch_cal_header, patch_irq_latch, patch_rogue_irq

KMOD = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("openwrt/feeds/bcm685xx/bcm6856-pon/kmod")
assert KMOD.is_dir(), f"Missing {KMOD}"

# 1. Patch bcm6856_pon_bob.c
bob_path = KMOD / "bcm6856_pon_bob.c"
bob = bob_path.read_text(encoding="utf-8")

old_poll = """	bob->soft_tx_disable = !!(bob->status_reg & GN28L97B_STATUS_SOFT_TX_DIS);
	bob->tx_fault = !!(bob->status_reg & GN28L97B_STATUS_TX_FAULT);
	bob->rx_los_i2c = !!(bob->status_reg & GN28L97B_STATUS_RX_LOS);

	/* Read page 0x80[0x80..0x8F] for rogue latch status/inhibit */
	bob->p80_valid = false;
	if (!bob_i2c_write_u8(pon, GN28L97B_REG_PAGE_SEL, 0x80) &&
	    !bob_i2c_read(pon, 0x80, p80, sizeof(p80))) {
		memcpy(bob->p80_raw, p80, sizeof(p80));
		bob->p80_ctrl_reg = p80[GN28L97B_P80_REG_CTRL - 0x80];
		bob->p80_status_reg = p80[GN28L97B_P80_REG_STATUS - 0x80];
		bob->rogue_latch_inhibit = !!(bob->p80_ctrl_reg & GN28L97B_P80_ROGUE_INHIBIT);
		bob->p80_valid = true;
	}
	(void)bob_i2c_write_u8(pon, GN28L97B_REG_PAGE_SEL, 0x00);

	/*
	 * Combined LOS: dark fiber if GPIO 8 == 1 OR rx_power == 0 OR I2C RX_LOS == 1.
	 * Rogue ONU: detect unexpected continuous laser burst / TX while unarmed,
	 * OR hardware GN28L97B Page 0x80 fault/rogue latch when armed.
	 */
	bob->los = bob->los_gpio || (bob->rx_power_0p1uw == 0) || bob->rx_los_i2c;"""

new_poll = """	bob->soft_tx_disable = !!(bob->status_reg & GN28L97B_STATUS_SOFT_TX_DIS);
	bob->tx_fault = !!(bob->status_reg & GN28L97B_STATUS_TX_FAULT);
	bob->rx_los_i2c = true;

	/* Read page 0x80[0x80..0x8F] for rogue latch and [0xA6] for live RX_LOS */
	bob->p80_valid = false;
	if (!bob_i2c_write_u8(pon, GN28L97B_REG_PAGE_SEL, 0x80) &&
	    !bob_i2c_read(pon, 0x80, p80, sizeof(p80))) {
		u8 p80_a6 = 0x01U;

		memcpy(bob->p80_raw, p80, sizeof(p80));
		bob->p80_ctrl_reg = p80[GN28L97B_P80_REG_CTRL - 0x80];
		bob->p80_status_reg = p80[GN28L97B_P80_REG_STATUS - 0x80];
		bob->rogue_latch_inhibit = !!(bob->p80_ctrl_reg & GN28L97B_P80_ROGUE_INHIBIT);
		if (!bob_i2c_read_u8(pon, 0xa6, &p80_a6)) {
			/* Semtech GN28L97B live RX_LOS: Page 0x80[0xA6] (0x00=lit, 0x01=dark) */
			bob->rx_los_i2c = !!(p80_a6 & 0x01U);
		} else {
			bob->rx_los_i2c = !!(bob->status_reg & GN28L97B_STATUS_RX_LOS);
		}
		bob->p80_valid = true;
	} else {
		bob->rx_los_i2c = !!(bob->status_reg & GN28L97B_STATUS_RX_LOS);
	}
	(void)bob_i2c_write_u8(pon, GN28L97B_REG_PAGE_SEL, 0x00);

	/*
	 * Combined LOS: trust Semtech GN28L97B Page 0x80[0xA6] live RX_LOS and
	 * DDM rx_power (LoWarn = 0.5 uW / -33 dBm). On TEWA-1108V, GPIO 8 reads
	 * HIGH (1) while actively receiving 1577 nm light with Page 0x80[0xA6]=0,
	 * so fall back to los_gpio when Page 0x80 I2C read is unavailable.
	 */
	bob->los = !bob->present || bob->rx_los_i2c ||
		   (bob->rx_power_0p1uw < 5U) ||
		   (!bob->p80_valid && bob->los_gpio);"""

old_interlock = "\tif (pon->bob.los || pon->bob.los_gpio || pon->bob.rx_power_0p1uw == 0) {"
new_interlock = "\tif (pon->bob.los || (!pon->bob.p80_valid && pon->bob.los_gpio) ||\n\t    pon->bob.rx_power_0p1uw < 5U) {"

assert old_poll in bob, "poll_ddm block not found in bcm6856_pon_bob.c"
assert old_interlock in bob, "interlock los check not found in bcm6856_pon_bob.c"
bob = bob.replace(old_poll, new_poll, 1).replace(old_interlock, new_interlock, 1)
bob = patch_cal_header(bob)
bob_path.write_text(bob, encoding="utf-8")
print("[OK] Patched bcm6856_pon_bob.c (GN28L97B Page 0x80[0xA6] RX_LOS + TEWA-1108V los_gpio guard)")

# 2. Patch bcm6856_pon_serdes.c
serdes_path = KMOD / "bcm6856_pon_serdes.c"
serdes = serdes_path.read_text(encoding="utf-8")
old_serdes = "\tif (pon->bob.los || pon->bob.los_gpio || pon->bob.rx_power_0p1uw == 0)"
new_serdes = "\tif (pon->bob.los || (!pon->bob.p80_valid && pon->bob.los_gpio) ||\n\t    pon->bob.rx_power_0p1uw < 5U)"
assert old_serdes in serdes, "los gate not found in bcm6856_pon_serdes.c"
serdes = serdes.replace(old_serdes, new_serdes, 1)
serdes_path.write_text(serdes, encoding="utf-8")
print("[OK] Patched bcm6856_pon_serdes.c (auto_probe_step optical gate)")

# 3. Patch bcm6856_pon_main.c
main_path = KMOD / "bcm6856_pon_main.c"
main = main_path.read_text(encoding="utf-8")
old_main = """	/* Optical carrier present: step AUTO passive RX probe if PLL unlocked */
	if (pon->mode == BCM6856_PON_MODE_AUTO && !pon->serdes.serdes_pll_lock)
		bcm6856_pon_serdes_auto_probe_step(pon);"""
new_main = """	/* Optical carrier present: step AUTO passive RX probe until locked */
	if (pon->mode == BCM6856_PON_MODE_AUTO &&
	    pon->active_mode == BCM6856_PON_MODE_OFF)
		bcm6856_pon_serdes_auto_probe_step(pon);"""
if old_main in main:
    main = main.replace(old_main, new_main, 1)
    print("[OK] Patched bcm6856_pon_main.c (auto_probe_step trigger condition)")
elif "bcm6856_pon_serdes_auto_probe_step(pon)" in main:
    print("[SKIP] auto_probe_step trigger already fixed upstream in bcm6856_pon_main.c")
else:
    raise AssertionError("auto_probe_step trigger not found in bcm6856_pon_main.c")

# 5. Patch bcm6856_pon_main.c: add NGPON_RX PLOAM/SFC/PONID/PLP diagnostics in debugfs regs
old_dbg_ngpon = """		} else if (pon->mac.hw_mode == BCM6856_PON_MODE_XGPON && pon->ngpon) {
			seq_printf(s, "  NGPON    (0x82db4000): %08x %08x %08x %08x\\n",
				   readl(pon->ngpon + 0x0), readl(pon->ngpon + 0x4),
				   readl(pon->ngpon + 0x8), readl(pon->ngpon + 0xc));"""
new_dbg_ngpon = """		} else if (pon->mac.hw_mode == BCM6856_PON_MODE_XGPON && pon->ngpon) {
			seq_printf(s, "  NGPON    (0x82db4000): %08x %08x %08x %08x\\n",
				   readl(pon->ngpon + 0x0), readl(pon->ngpon + 0x4),
				   readl(pon->ngpon + 0x8), readl(pon->ngpon + 0xc));
			seq_printf(s, "  NGPON_SYNC (+0x020..+0x02c): PONID_MS=%08x PONID_LS=%08x SFC_MS=%08x SFC_LS=%08x\\n",
				   readl(pon->ngpon + 0x20), readl(pon->ngpon + 0x24),
				   readl(pon->ngpon + 0x28), readl(pon->ngpon + 0x2c));
			seq_printf(s, "  NGPON_PLOAM (+0x090..+0x0ac): TRFC0=%08x TRFC1=%08x BCST=%08x GENCFG=%08x PLP2_0=%08x PLP2_1=%08x\\n",
				   readl(pon->ngpon + 0x90), readl(pon->ngpon + 0x94),
				   readl(pon->ngpon + 0x98), readl(pon->ngpon + 0x9c),
				   readl(pon->ngpon + 0xa8), readl(pon->ngpon + 0xac));
			seq_printf(s, "  NGPON_PLOAM_PM (+0x103c..+0x1040): PLP_VALID_BCST=%08x PLP_MIC_ERR=%08x\\n",
				   readl(pon->ngpon + 0x103c), readl(pon->ngpon + 0x1040));
			seq_printf(s, "  NGPON_RX_PM (+0x1000..+0x106c): LOF=%08x DEL_LCDG=%08x DEL_PASS=%08x XHP_PASS=%08x XGEM_OVR=%08x FEC_CW=%08x FEC_UC=%08x\\n",
				   readl(pon->ngpon + 0x1000), readl(pon->ngpon + 0x1010),
				   readl(pon->ngpon + 0x101c), readl(pon->ngpon + 0x1028),
				   readl(pon->ngpon + 0x1058), readl(pon->ngpon + 0x1068),
				   readl(pon->ngpon + 0x106c));
			seq_printf(s, "  NGPON_RX_ASSIGN (+0x200..+0x600): FLOW0=%08x FLOW1=%08x LAST_FLOW=%08x PROP_PLP_CFG=%08x IDLE_PORTID=%08x\\n",
				   readl(pon->ngpon + 0x200), readl(pon->ngpon + 0x204),
				   readl(pon->ngpon + 0x600), readl(pon->ngpon + 0xf14),
				   readl(pon->ngpon + 0xf28));"""
assert old_dbg_ngpon in main, "dbg_regs_show NGPON block not found in bcm6856_pon_main.c"
main = main.replace(old_dbg_ngpon, new_dbg_ngpon, 1)

# 5b. Patch bcm6856_pon_main.c: dump BBH_RX_WAN PM & DBG counters in xrdp_wan debugfs
old_dbg_xrdp = """	seq_puts(s, "\\n=== BBH_RX_WAN (0x82d95800, first 0x80 bytes) ===\\n");
	if (pon->bbh_rx_wan) {
		for (off = 0; off < 0x80; off += 0x10)
			seq_printf(s, "  +0x%03x: %08x %08x %08x %08x\\n", off,
				   readl(pon->bbh_rx_wan + off + 0x0),
				   readl(pon->bbh_rx_wan + off + 0x4),
				   readl(pon->bbh_rx_wan + off + 0x8),
				   readl(pon->bbh_rx_wan + off + 0xc));
	}"""
new_dbg_xrdp = """	seq_puts(s, "\\n=== BBH_RX_WAN (0x82d95800, first 0x80 bytes) ===\\n");
	if (pon->bbh_rx_wan) {
		for (off = 0; off < 0x80; off += 0x10)
			seq_printf(s, "  +0x%03x: %08x %08x %08x %08x\\n", off,
				   readl(pon->bbh_rx_wan + off + 0x0),
				   readl(pon->bbh_rx_wan + off + 0x4),
				   readl(pon->bbh_rx_wan + off + 0x8),
				   readl(pon->bbh_rx_wan + off + 0xc));
		seq_printf(s, "  BBH_RX_WAN PM: INPKT=%08x INPLOAM=%08x TOOSHORT=%08x TOOLONG=%08x CRC=%08x ENC=%08x\\n",
			   readl(pon->bbh_rx_wan + 0x100), readl(pon->bbh_rx_wan + 0x130),
			   readl(pon->bbh_rx_wan + 0x10c), readl(pon->bbh_rx_wan + 0x110),
			   readl(pon->bbh_rx_wan + 0x114), readl(pon->bbh_rx_wan + 0x118));
		seq_printf(s, "  BBH_RX_WAN PM2: DISPCONG=%08x DISPCONG_P=%08x NOSBPM=%08x NOSBPM_P=%08x NOSDMA=%08x NOSDMA_P=%08x\\n",
			   readl(pon->bbh_rx_wan + 0x11c), readl(pon->bbh_rx_wan + 0x138),
			   readl(pon->bbh_rx_wan + 0x124), readl(pon->bbh_rx_wan + 0x13c),
			   readl(pon->bbh_rx_wan + 0x12c), readl(pon->bbh_rx_wan + 0x140));
		seq_printf(s, "  BBH_RX_WAN DBG: CREDITCNT=%08x SDMACNT=%08x DROPSTATUS=%08x\\n",
			   readl(pon->bbh_rx_wan + 0x234), readl(pon->bbh_rx_wan + 0x238),
			   readl(pon->bbh_rx_wan + 0x2a4));
	}"""
assert old_dbg_xrdp in main, "dbg_xrdp_wan BBH_RX_WAN block not found in bcm6856_pon_main.c"
main = main.replace(old_dbg_xrdp, new_dbg_xrdp, 1)
# 主驱动与中断处理文件完成联合检查后再写入。
print("[OK] Patched bcm6856_pon_main.c (auto_probe_step trigger + NGPON_RX/BBH_RX_WAN debugfs)")

# 4. Patch bcm6856_pon_ngpon.c: align NGPON_RX PLOAM filter registers with stock ngponstack.ko
ngpon_path = KMOD / "bcm6856_pon_ngpon.c"
ngpon = ngpon_path.read_text(encoding="utf-8")
old_ploam_filt = """	/* 6. Enable broadcast PLOAM filters: 0x3FF (XG-PON1) & 0x3FE (Combo) */
	writel(0U, pon->ngpon + NGPON_RX_PLOAM_TRFC(0));
	writel(0U, pon->ngpon + NGPON_RX_PLOAM_TRFC(1));
	writel(NGPON_RX_PLOAM_FILT_EN | 0x3ffU,
	       pon->ngpon + NGPON_RX_PLOAM_BCST);
	writel(NGPON_RX_PLOAM_FILT_EN | 0x3feU,
	       pon->ngpon + NGPON_RX_PLP2_BCST(0));
	writel(0U, pon->ngpon + NGPON_RX_PLP2_BCST(1));
	writel(NGPON_RX_PLOAM_GLOBAL_EN, pon->ngpon + NGPON_RX_PLOAM_GENCFG);"""
new_ploam_filt = """	/*
	 * 6. Enable broadcast PLOAM filters matching stock ngponstack.ko
	 *    (sm_o1_1_ds_frame_sync_event / ngpon_link_activate / ngpon_link_reset):
	 *      PLOAM_TRFC(0) (+0x90) = 0x400 (ONU-ID 0x000, FILT_EN=1)
	 *      PLOAM_TRFC(1) (+0x94) = 0x7FE (ONU-ID 0x3FE, FILT_EN=1)
	 *      PLOAM_BCST    (+0x98) = 0x7FF (ONU-ID 0x3FF, FILT_EN=1)
	 *      PLOAM_GENCFG  (+0x9c) = 1 (PLOAM_FILT_EN)
	 *    PLP2_BCST(0..1) (+0xa8/+0xac) are NG-PON2-only; keep cleared.
	 */
	writel(NGPON_RX_PLOAM_FILT_EN, pon->ngpon + NGPON_RX_PLOAM_TRFC(0));
	writel(NGPON_RX_PLOAM_FILT_EN | 0x3feU, pon->ngpon + NGPON_RX_PLOAM_TRFC(1));
	writel(NGPON_RX_PLOAM_FILT_EN | 0x3ffU, pon->ngpon + NGPON_RX_PLOAM_BCST);
	writel(0U, pon->ngpon + NGPON_RX_PLP2_BCST(0));
	writel(0U, pon->ngpon + NGPON_RX_PLP2_BCST(1));
	writel(NGPON_RX_PLOAM_GLOBAL_EN, pon->ngpon + NGPON_RX_PLOAM_GENCFG);"""
assert old_ploam_filt in ngpon, "PLOAM filter block not found in bcm6856_pon_ngpon.c"
ngpon = ngpon.replace(old_ploam_filt, new_ploam_filt, 1)

# 4b. Match stock ngpon_link_reset(): LAST_FLOW=0xDA62; do not write IDLE_PORTID
old_idle = "\twritel(0x0000ffffU, pon->ngpon + NGPON_RX_PROP_IDLE_PORTID);\n"
new_idle = "\t/* Stock ngponstack.ko leaves PROP_IDLE_PORTID at hardware reset default */\n"
assert old_idle in ngpon, "PROP_IDLE_PORTID write not found in bcm6856_pon_ngpon.c"
ngpon = ngpon.replace(old_idle, new_idle, 1)

old_lastflow = "\twritel(0xffffU, pon->ngpon + NGPON_RX_LAST_FLOW);\n"
new_lastflow = "\t/* Stock ngpon_link_reset() writes NGPON_RX_ASSIGN_LAST_FLOW = 0xDA62 */\n\twritel(0xda62U, pon->ngpon + NGPON_RX_LAST_FLOW);\n"
assert old_lastflow in ngpon, "LAST_FLOW write not found in bcm6856_pon_ngpon.c"
ngpon = ngpon.replace(old_lastflow, new_lastflow, 1)

# 4c. Newer upstream (audit+perf b6fef76e) also re-arms PLOAM filters in
#     bcm6856_pon_ngpon_enter_o7_locked()->; keep those aligned too.
#     Note: after step 4 replaced the ngpon_init() block, the remaining
#     two-line TRFC(0)/TRFC(1)=0 sequence belongs to enter_o7_locked().
old_o7_trfc = (
    "\t\twritel(0U, pon->ngpon + NGPON_RX_PLOAM_TRFC(0));\n"
    "\t\twritel(0U, pon->ngpon + NGPON_RX_PLOAM_TRFC(1));\n"
)
new_o7_trfc = (
    "\t\twritel(NGPON_RX_PLOAM_FILT_EN, pon->ngpon + NGPON_RX_PLOAM_TRFC(0));\n"
    "\t\twritel(NGPON_RX_PLOAM_FILT_EN | 0x3feU, pon->ngpon + NGPON_RX_PLOAM_TRFC(1));\n"
)
if old_o7_trfc in ngpon:
    ngpon = ngpon.replace(old_o7_trfc, new_o7_trfc, 1)

old_o7_plp2 = (
    "\t\twritel(NGPON_RX_PLOAM_FILT_EN | 0x3feU,\n"
    "\t\t       pon->ngpon + NGPON_RX_PLP2_BCST(0));\n"
)
new_o7_plp2 = "\t\twritel(0U, pon->ngpon + NGPON_RX_PLP2_BCST(0));\n"
if old_o7_plp2 in ngpon:
    ngpon = ngpon.replace(old_o7_plp2, new_o7_plp2, 1)

# 4d. Enable RCVRCFG.TMF_ENABLE (BIT(5)) to match stock init_globals()/activate()
old_rcvr_init = "\twritel(NGPON_RX_RCVRCFG_MODE_XGPON, pon->ngpon + NGPON_RX_RCVRCFG);"
new_rcvr_init = "\twritel(NGPON_RX_RCVRCFG_MODE_XGPON | NGPON_RX_RCVRCFG_TMF_EN, pon->ngpon + NGPON_RX_RCVRCFG);"
assert old_rcvr_init in ngpon, "RCVRCFG init write not found in bcm6856_pon_ngpon.c"
ngpon = ngpon.replace(old_rcvr_init, new_rcvr_init, 1)

old_rcvr_en = "NGPON_RX_RCVRCFG_MODE_XGPON | NGPON_RX_RCVRCFG_RX_EN"
new_rcvr_en = "NGPON_RX_RCVRCFG_MODE_XGPON | NGPON_RX_RCVRCFG_TMF_EN | NGPON_RX_RCVRCFG_RX_EN"
assert old_rcvr_en in ngpon, "RCVRCFG RX_EN expression not found in bcm6856_pon_ngpon.c"
ngpon = ngpon.replace(old_rcvr_en, new_rcvr_en)

ngpon = patch_rogue_irq(ngpon)
header_path = KMOD / "bcm6856_pon.h"
ngpon, main, header = patch_irq_latch(ngpon, main, header_path.read_text(encoding="utf-8"))
header_path.write_text(header, encoding="utf-8")
main_path.write_text(main, encoding="utf-8")
ngpon_path.write_text(ngpon, encoding="utf-8")
print("[OK] Patched bcm6856_pon_ngpon.c (PLOAM_TRFC(1)=0x7FE, LAST_FLOW=0xDA62, RCVRCFG.TMF_EN=1, O7 filters)")

# 6. Patch bcm6856_xrdp_main.c: align BBH_RX_WAN (ch6) with stock rdpa.ko bbh_rx_cfg(6)
xrdp_path = (KMOD.parents[3] / "target/linux/bcmbca/files-6.18/drivers/net/ethernet/"
             "broadcom/bcm6856_xrdp/bcm6856_xrdp_main.c")
assert xrdp_path.is_file(), f"Missing xrdp driver source: {xrdp_path}"
xrdp = xrdp_path.read_text(encoding="utf-8")

old_excl = (
    "\twritel_relaxed(is_epon ? 0x00010100U : 0x00200003U,\n"
    "\t\t       rxw + BCM6856_BBH_RX_EXCLQCFG);"
)
new_excl = (
    "\t/*\n"
    "\t * Stock rdpa.ko bbh_rx_cfg(6) sets EXC_EN (BIT(20)) on WAN channel 6\n"
    "\t * before data_path_init_fiber enables PLOAM_EN (BIT0),\n"
    "\t * USER_PRIORITY3_EN (BIT1) and DISABLE_NORMAL_CHECK (BIT21).\n"
    "\t */\n"
    "\twritel_relaxed(is_epon ? 0x00010100U : 0x00300003U,\n"
    "\t\t       rxw + BCM6856_BBH_RX_EXCLQCFG);"
)
assert old_excl in xrdp, "EXCLQCFG write not found in bcm6856_xrdp_main.c"
xrdp = xrdp.replace(old_excl, new_excl, 1)

old_sdma = "\twritel_relaxed(0x00001f20U, rxw + BCM6856_BBH_RX_SDMACFG);"
new_sdma = (
    "\t/* Stock _data_path_init ch6 SDMA entry {0x00,0x20,0x16} -> SDMACFG=0x2020 */\n"
    "\twritel_relaxed(0x00002020U, rxw + BCM6856_BBH_RX_SDMACFG);"
)
assert old_sdma in xrdp, "SDMACFG write not found in bcm6856_xrdp_main.c"
xrdp = xrdp.replace(old_sdma, new_sdma, 1)

old_minsize = "\twritel_relaxed(0x40400e40U, rxw + BCM6856_BBH_RX_MINPKT0);"
new_minsize = "\twritel_relaxed(0x60600e40U, rxw + BCM6856_BBH_RX_MINPKT0);"
assert old_minsize in xrdp, "MINPKT0 write not found in bcm6856_xrdp_main.c"
xrdp = xrdp.replace(old_minsize, new_minsize, 1)

old_max1 = "\twritel_relaxed(0x07d007d0U, rxw + BCM6856_BBH_RX_MAXPKT1);"
new_max1 = "\twritel_relaxed(0x00000000U, rxw + BCM6856_BBH_RX_MAXPKT1);"
assert old_max1 in xrdp, "MAXPKT1 write not found in bcm6856_xrdp_main.c"
xrdp = xrdp.replace(old_max1, new_max1, 1)

# 只有走原来的 VIQ7 时才改写其映射，避免两个队列都指向 PON 专用目标。
old_crdt7 = (
    "\twritel_relaxed((crdt0 & 0xffff0000U) | 0x2dU,\n"
    "\t\t       disp + BCM6856_DSPTCHR_CRDT_CFG(7));"
)
new_crdt7 = r'''\tif (excl_q == 7U)
\t\twritel_relaxed(xgpon ? 0x0003002dU : ((crdt0 & 0xffff0000U) | 0x2dU),
\t\t\t       disp + BCM6856_DSPTCHR_CRDT_CFG(7));'''
if xrdp.count(old_crdt7) != 1 or xrdp.count("BCM6856_DSPTCHR_CRDT_CFG(7)") != 1:
    raise RuntimeError("VIQ7 写入位置发生变化，请复核上游 XRDP 驱动")
xrdp = xrdp.replace(old_crdt7, new_crdt7, 1)

# 只读采样。避免再次读取 BBH 的读清统计，由 wan_status 原有逻辑统一累计。
def insert_before(source, anchor, block):
    if source.count(anchor) != 1:
        raise RuntimeError(f"诊断插入点缺失或不唯一：{anchor!r}")
    return source.replace(anchor, block + anchor, 1)


# 记录每次 XG-PON 接管前的值，不在自旋锁内输出日志。
entry = "\tpon_port = priv->ports[BCM6856_PORT_PON];\n"
pre = r'''\tif (enable && mode == BCM6856_XRDP_PON_XGPON) {
\t\tdev_info(priv->dev,
\t\t\t "PON pre-config VQ=%08x DLY=%08x NDL=%08x LIM6=%08x LIM7=%08x LIM13=%08x CRDT7=%08x CRDT13=%08x\n",
\t\t\t readl_relaxed(disp + BCM6856_DSPTCHR_VQ_EN),
\t\t\t readl_relaxed(disp + BCM6856_DSPTCHR_MASK_DLY_Q),
\t\t\t readl_relaxed(disp + BCM6856_DSPTCHR_MASK_NON_DLY_Q),
\t\t\t readl_relaxed(disp + BCM6856_DSPTCHR_Q_LIMITS(6)),
\t\t\t readl_relaxed(disp + BCM6856_DSPTCHR_Q_LIMITS(7)),
\t\t\t readl_relaxed(disp + BCM6856_DSPTCHR_Q_LIMITS(13)),
\t\t\t readl_relaxed(disp + BCM6856_DSPTCHR_CRDT_CFG(7)),
\t\t\t readl_relaxed(disp + BCM6856_DSPTCHR_CRDT_CFG(13)));
\t}
'''

# XG-PON 按原厂 data_path_init_fiber 顺序启动。仅在上游仍为先开队列时应用。
def patch_xgpon_start(source):
    signature = "int bcm6856_xrdp_pon_configure(enum bcm6856_xrdp_pon_mode mode, bool enable)\n{\n"
    end = "\nEXPORT_SYMBOL_GPL(bcm6856_xrdp_pon_configure);"
    if source.count(signature) != 1 or source.count(end) != 1:
        raise RuntimeError("上游 PON 配置入口已变化，请复核启动顺序")
    prefix, body = source.split(signature)
    body, suffix = body.split(end)
    reset = "\twritel_relaxed(0x000000ffU, rxw + BCM6856_BBH_RX_RXRSTRST);\n"
    released = "\twritel_relaxed(0U, sdma1 + BCM6856_DMA_PTRRST);\n\twmb();\n"
    limits = (
        "\twritel_relaxed((128U << 10) | 16U, disp + BCM6856_DSPTCHR_Q_LIMITS(6));\n"
        "\twritel_relaxed((32U << 10) | 8U, disp + BCM6856_DSPTCHR_Q_LIMITS(7));\n"
    )
    queues = (
        "\tv = readl_relaxed(disp + BCM6856_DSPTCHR_VQ_EN);\n"
        "\twritel_relaxed(v | BIT(6) | BIT(7), disp + BCM6856_DSPTCHR_VQ_EN);\n"
    )
    rx = "\twritel_relaxed(0x3U, rxw + BCM6856_BBH_RX_ENABLE);\n\twmb();\n"
    unlock = "\n\tspin_unlock(&priv->tx_lock);\n\tspin_unlock_bh(&priv->hw_lock);\n"
    steps = (reset, released, limits, queues, rx, unlock)
    positions = [body.find(step) for step in steps]
    if (any(body.count(step) != 1 for step in steps)
            or positions != sorted(positions)
            or body.count("BCM6856_DSPTCHR_Q_LIMITS(") != 2
            or body.count("BCM6856_DSPTCHR_VQ_EN") != 7
            or body.count("BCM6856_BBH_RX_ENABLE") != 3):
        raise RuntimeError("上游已调整队列、复位或接收使能，停止套用旧顺序")

    helper = r'''/* BCM6856 XRDP_CFE2 的专用队列为 BBH_ID_PON + BBH_ID_NUM。
 * 仅接管已有映射和独立空描述符的 VIQ13，不重建空闲链表或改写共享池。
 */
static bool tewa_cfe_viq13_idle(void __iomem *disp)
{
\tu32 i, head;

\tif ((readl(disp + BCM6856_DSPTCHR_VQ_EN) & BIT(13)) ||
\t    readl(disp + BCM6856_DSPTCHR_CRDT_CFG(13)) != 0x0003002dU ||
\t    readl(disp + BCM6856_DSPTCHR_CRDT_CFG(7)) != 0x0003001fU ||
\t    readl(disp + BCM6856_DSPTCHR_Q_LIMITS(13)) != 0x000013a1U ||
\t    readl(disp + BCM6856_DSPTCHR_Q_COHRENCY(13)) != 0x400U ||
\t    (readl(disp + BCM6856_DSPTCHR_Q_DEST) & BIT(13)) ||
\t    !(readl(disp + BCM6856_DSPTCHR_MASK_DLY_Q) & BIT(13)) ||
\t    (readl(disp + BCM6856_DSPTCHR_MASK_NON_DLY_Q) & BIT(13)))
\t\treturn false;
\thead = readl(disp + BCM6856_DSPTCHR_QDES_HEAD(13));
\tif (head != 13U || readl(disp + BCM6856_DSPTCHR_QDES_TAIL(13)) != head ||
\t    readl(disp + BCM6856_DSPTCHR_QDES_HEAD(13) + 4) !=
\t    readl(disp + BCM6856_DSPTCHR_QDES_HEAD(13) + 8))
\t\treturn false;
\tfor (i = 0; i < 8; i++)
\t\tif (readl(disp + BCM6856_DSPTCHR_MASK_MSK_Q(i)) & BIT(13))
\t\t\treturn false;
\treturn (readl(disp + BCM6856_DSPTCHR_MASK_MSK_Q(1)) & 0x3fU) == 0x3fU;
}

/* 只读限额和 Credit，避免触碰 BBH 的读清统计。 */
struct tewa_rx_sample {
\tu32 lim6, lim7, lim13, bbh_credit, rx_en, vq_en;
};

static void tewa_rx_sample_read(struct tewa_rx_sample *s,
\t\t\t\tvoid __iomem *disp, void __iomem *rxw)
{
\ts->rx_en = readl(rxw + BCM6856_BBH_RX_ENABLE);
\ts->vq_en = readl(disp + BCM6856_DSPTCHR_VQ_EN);
\ts->lim6 = readl(disp + BCM6856_DSPTCHR_Q_LIMITS(6));
\ts->lim7 = readl(disp + BCM6856_DSPTCHR_Q_LIMITS(7));
\ts->lim13 = readl(disp + BCM6856_DSPTCHR_Q_LIMITS(13));
\ts->bbh_credit = readl(rxw + BCM6856_BBH_RX_DBG_CREDITCNT);
}

'''
    decl = r'''\tconst bool xgpon = mode == BCM6856_XRDP_PON_XGPON;
\tu32 excl_q = 7U, wan_mask = BIT(6) | BIT(7);
\tstruct tewa_rx_sample samples[5] = {};
'''
    # 先撤销上次由本驱动接管的 VIQ13。禁用路径可能传入 NONE，不能用新模式判断。
    lock = "\tspin_lock(&priv->tx_lock);\n"
    route = "\twritel_relaxed(0x00000706U, rxw + BCM6856_BBH_RX_DISPVIQ);"
    if (body.count(lock) != 1 or body.count(route) != 1
            or body.count("BCM6856_BBH_RX_DISPVIQ") != 1
            or body.count("v | BIT(6) | BIT(7)") != 4
            or body.count("BCM6856_DSPTCHR_Q_COHRENCY(7)") != 1):
        raise RuntimeError("上游 PON 队列路由已变化，请复核专用队列布局")
    body = body.replace(lock, lock + r'''
\tif (priv->pon_configured && priv->pon_mode == BCM6856_XRDP_PON_XGPON &&
\t    readl(rxw + BCM6856_BBH_RX_DISPVIQ) == 0x0d06U) {
\t\twritel(0U, rxw + BCM6856_BBH_RX_ENABLE);
\t\tv = readl(disp + BCM6856_DSPTCHR_VQ_EN);
\t\twritel(v & ~(BIT(6) | BIT(13)), disp + BCM6856_DSPTCHR_VQ_EN);
\t\tv = readl(disp + BCM6856_DSPTCHR_MASK_MSK_Q(1));
\t\twritel(v & ~BIT(13), disp + BCM6856_DSPTCHR_MASK_MSK_Q(1));
\t}
''', 1)
    body = body.replace(route, r'''\tif (xgpon && tewa_cfe_viq13_idle(disp)) {
\t\texcl_q = 13U;
\t\twan_mask = BIT(6) | BIT(13);
\t}
\twritel_relaxed((excl_q << 8) | 6U, rxw + BCM6856_BBH_RX_DISPVIQ);''', 1)
    # 复用 VIQ13 时不分配或改写 VIQ7 的描述符、限额、Credit 及 coherency。
    def edit(old, new, count=1):
        nonlocal body
        if body.count(old) != count:
            raise RuntimeError(f"上游队列初始化位置变化：{old!r}")
        body = body.replace(old, new)

    edit("BCM6856_DSPTCHR_QDES_HEAD(7)", "BCM6856_DSPTCHR_QDES_HEAD(excl_q)", 2)
    edit("BCM6856_DSPTCHR_QDES_TAIL(7)", "BCM6856_DSPTCHR_QDES_TAIL(excl_q)")
    edit("i = 6U; i <= 7U; i++", "i = 6U; i <= (excl_q == 7U ? 7U : 6U); i++")
    edit("\twritel_relaxed(cohr0, disp + BCM6856_DSPTCHR_Q_COHRENCY(7));",
         "\tif (excl_q == 7U)\n\t\twritel_relaxed(cohr0, disp + BCM6856_DSPTCHR_Q_COHRENCY(7));")
    edit("v & ~(BIT(6) | BIT(7)), disp + BCM6856_DSPTCHR_Q_DEST", "v & ~wan_mask, disp + BCM6856_DSPTCHR_Q_DEST")
    edit("if (v & 0x3fU)\n\t\t\twritel_relaxed(v | BIT(6) | BIT(7),",
         "if (v & 0x3fU)\n\t\t\twritel_relaxed(v | BIT(6) | ((excl_q == 7U || i == 1U) ? BIT(excl_q) : 0U),")
    edit("if (v & 0x3fU)\n\t\twritel_relaxed(v | BIT(6) | BIT(7),",
         "if (v & 0x3fU)\n\t\twritel_relaxed(v | BIT(6) | (excl_q == 7U ? BIT(7) : 0U),", 2)
    edit("qdes7", "qdes_excl", 5)
    edit("VIQ 6/7 FLL head empty", "WAN VIQ FLL head empty")
    edit("VIQ 6 & 7 delta ONLY", "WAN VIQ delta ONLY")
    edit("DSPTCHR VIQ6/7 active", "DSPTCHR VIQ6/%u active")
    edit("\t\t mode);\n\treturn 0;", "\t\t mode, excl_q);\n\treturn 0;")
    # 重配时可能有遗留的使能位。仅在必要时关闭 WAN 两个队列。
    before = r'''\tif (xgpon || is_epon) {
\t\tv = readl(disp + BCM6856_DSPTCHR_VQ_EN);
\t\tif (v & wan_mask)
\t\t\twritel(v & ~wan_mask, disp + BCM6856_DSPTCHR_VQ_EN);
\t\ttewa_rx_sample_read(&samples[0], disp, rxw);
\t}
'''
    body = body.replace(reset, before + reset)
    body = body.replace(released, released + "\tif (xgpon || is_epon)\n\t\ttewa_rx_sample_read(&samples[1], disp, rxw);\n")

    # rdpa.ko 的 dispatcher_reorder_init 使用 (cmn_max, gurntd_max)
    # (1023, 8) 和 (1023, 16)。队列仍关闭时读改写，不改全局池或其他队列。
    new_limits = r'''\tif (xgpon || is_epon) {
\t\t/* [31:20] Credit 计数，[19:10] 保障上限，[9:0] 公共上限。 */
\t\tv = readl(disp + BCM6856_DSPTCHR_Q_LIMITS(6));
\t\twritel((v & 0xfff00000U) | (8U << 10) | 0x3ffU,
\t\t       disp + BCM6856_DSPTCHR_Q_LIMITS(6));
\t\tif (excl_q == 7U) {
\t\t\tv = readl(disp + BCM6856_DSPTCHR_Q_LIMITS(7));
\t\t\twritel((v & 0xfff00000U) | (16U << 10) | 0x3ffU,
\t\t\t       disp + BCM6856_DSPTCHR_Q_LIMITS(7));
\t\t}
\t\ttewa_rx_sample_read(&samples[2], disp, rxw);
\t} else {
''' + limits.replace("\t", "\t\t") + "\t}\n"
    body = body.replace(limits, new_limits, 1)
    body = body.replace(queues, "\tif (!xgpon && !is_epon) {\n" + queues.replace("\t", "\t\t") + "\t}\n")
    body = body.replace("/* 8. Enable BBH_RX_WAN last */", "/* 8. XG-PON/EPON 按原厂 rdpa.ko 先启用 BBH_RX_WAN，再开 WAN 队列。 */")
    body = body.replace(rx, rx + r'''\tif (xgpon || is_epon) {
\t\t/* 回读同一设备，确保写入到达后再向分发器请求使能。 */
\t\ttewa_rx_sample_read(&samples[3], disp, rxw);
\t\tv = readl(disp + BCM6856_DSPTCHR_VQ_EN);
\t\twritel((v & ~BIT(7)) | wan_mask, disp + BCM6856_DSPTCHR_VQ_EN);
\t\ttewa_rx_sample_read(&samples[4], disp, rxw);
\t}
''')
    body = body.replace(unlock, unlock + r'''
\tif (xgpon || is_epon) {
\t\tstatic const char * const phase[] = {
\t\t\t"pre-reset", "post-reset", "post-limits", "rx-on", "viq-on"
\t\t};

\t\tfor (i = 0; i < ARRAY_SIZE(samples); i++)
\t\t\tdev_info(priv->dev, "PON RX %s RX_EN=%08x VQ_EN=%08x "
\t\t\t\t "LIM6=%08x LIM7=%08x LIM13=%08x BBH_CREDIT=%08x EXCL=%u\n",
\t\t\t\t phase[i], samples[i].rx_en, samples[i].vq_en,
\t\t\t\t samples[i].lim6, samples[i].lim7, samples[i].lim13,
\t\t\t\t samples[i].bbh_credit, excl_q);
\t}
''')
    return prefix + helper + signature + decl + body + end + suffix


xrdp = patch_xgpon_start(xrdp)
xrdp = insert_before(xrdp, entry, pre)
print("[OK] XG-PON 普通队列 6，按启动布局选择专用队列 13 或 7，五阶段采样")

# 偏移、队列步长和字段宽度核对自原厂 rdpa.ko 的 DSPTCHR 寄存器表及 getter。
debug_path = xrdp_path.with_name("bcm6856_debug.c")
debug = debug_path.read_text(encoding="utf-8")
anchor = '\tseq_puts(s, "\\n=== Core 0 PON_TX_CFG (0x1a40) & Active T-CONT Seq ===\\n");'
diag = r'''\tseq_printf(s, "PON_CONG status=%08x in_lo=%08x in_hi=%08x out_lo=%08x out_hi=%08x\n",
\t\t   readl_relaxed(disp + 0x188), readl_relaxed(disp + 0x18c),
\t\t   readl_relaxed(disp + 0x190), readl_relaxed(disp + 0x194),
\t\t   readl_relaxed(disp + 0x198));
\tseq_printf(s, "PON_DISP dly=%08x non_dly=%08x valid_crdt=%08x head_valid=%08x cohr_valid=%08x\n",
\t\t   readl_relaxed(disp + BCM6856_DSPTCHR_MASK_DLY_Q),
\t\t   readl_relaxed(disp + BCM6856_DSPTCHR_MASK_NON_DLY_Q),
\t\t   readl_relaxed(disp + 0x800), readl_relaxed(disp + 0x2680),
\t\t   readl_relaxed(disp + 0x2684));
\tseq_printf(s, "PON_POOL common_limit=%08x common_size=%08x guaranteed_limit=%08x guaranteed_size=%08x\n",
\t\t   readl_relaxed(disp + 0x4d0), readl_relaxed(disp + 0x4d4),
\t\t   readl_relaxed(disp + 0x4d8), readl_relaxed(disp + 0x4dc));
\tfor (q = 0; q <= 13; q++) {
\t\tu32 lim;

\t\t/* 对照工作中的 LAN 队列 0、WAN 队列 6/7 及引导阶段的队列 13。 */
\t\tif (q != 0 && q != 6 && q != 7 && q != 13)
\t\t\tcontinue;
\t\tlim = readl_relaxed(disp + BCM6856_DSPTCHR_Q_LIMITS(q));
\t\tseq_printf(s, "PON_VIQ q=%u in_cfg=%08x out_cfg=%08x in_size=%08x out_size=%08x "
\t\t\t   "limit_lo=%u limit_hi=%u credit_cnt=%u mapping=%08x cohr=%08x "
\t\t\t   "head=%08x tail=%08x bf_in=%08x bf_out=%08x\n",
\t\t\t   q, readl_relaxed(disp + 0x080 + 4 * q),
\t\t\t   readl_relaxed(disp + 0x100 + 4 * q),
\t\t\t   readl_relaxed(disp + 0x280 + 4 * q),
\t\t\t   readl_relaxed(disp + 0x680 + 4 * q),
\t\t\t   lim & 0x3ffU, (lim >> 10) & 0x3ffU, lim >> 20,
\t\t\t   readl_relaxed(disp + BCM6856_DSPTCHR_CRDT_CFG(q)),
\t\t\t   readl_relaxed(disp + BCM6856_DSPTCHR_Q_COHRENCY(q)),
\t\t\t   readl_relaxed(disp + BCM6856_DSPTCHR_QDES_HEAD(q)),
\t\t\t   readl_relaxed(disp + BCM6856_DSPTCHR_QDES_TAIL(q)),
\t\t\t   readl_relaxed(disp + BCM6856_DSPTCHR_QDES_HEAD(q) + 8),
\t\t\t   readl_relaxed(disp + BCM6856_DSPTCHR_QDES_HEAD(q) + 4));
\t}

'''
from patch_runner import DIAG, patch_driver, patch_runner

patch_runner(KMOD.parents[1] / "bcm6856-rnr-offload/runner")
xrdp = patch_driver(xrdp)
debug = insert_before(debug, anchor, diag + DIAG)
debug_path.write_text(debug, encoding="utf-8")
print("[OK] XRDP 启动前状态和只读队列诊断已加入")

xrdp_path.write_text(xrdp, encoding="utf-8")
print("[OK] XG-PON 专用队列目标 0x0003002d")
print("[OK] Patched bcm6856_xrdp_main.c (BBH_RX_WAN EXCLQCFG=0x00300003, SDMACFG=0x2020)")


# 启动服务显式传入标志，普通 apply、手动重载和显式模式切换保留原行为。
def replace_once(text, old, new, label):
    if text.count(old) != 1:
        raise RuntimeError(f"{label} 已变更，请复核上游是否已修复重复初始化")
    return text.replace(old, new, 1)


def patch_startup(files):
    init_path = files / "etc/init.d/bcm6856-pon"
    ctl_path = files / "usr/sbin/bcm6856-pon-ctl"
    uc_path = files / "usr/share/ucode/bcm6856/pon.uc"
    init = replace_once(
        init_path.read_text(encoding="utf-8"),
        '"$PON_CTL" apply --no-laser ',
        '"$PON_CTL" apply --no-laser --boot-sync ',
        "PON start_service",
    )
    ctl = replace_once(
        ctl_path.read_text(encoding="utf-8"),
        "pon.apply_config({ no_laser: has_flag('--no-laser') })",
        "pon.apply_config({ no_laser: has_flag('--no-laser'), boot_sync: has_flag('--boot-sync') })",
        "PON apply",
    )
    uc = uc_path.read_text(encoding="utf-8")
    # 所有条件均需明确成立。判断时只读状态，绝不替代原有的关光和配置同步。
    helper = """function keep_synced_auto(opts, cfg, target_mode) {
\tif (opts.boot_sync !== true || opts.no_laser !== true ||
\t    cfg.enabled !== '1' || cfg.laser_tx_enable !== '0' ||
\t    cfg.mode !== 'auto' || target_mode !== 'auto')
\t\treturn false;

\tlet st = parse_kv(read_str(SYS_PON + '/status'));
\tif (st.enabled !== 1 || st.mode !== 'auto' || st.active_mode !== 'xgpon' ||
\t    st.state !== 'O2' || st.registered !== 0 || st.o7_emergency_stop !== 0 ||
\t    st.laser_tx_allow !== 0 || st.laser_tx_enabled !== 0 ||
\t    st.los !== 0 || st.lof !== 0 || st.mac_clocked !== 1 ||
\t    st.serdes_pll_lock !== 1)
\t\treturn false;

\tlet mac = parse_kv(read_str(SYS_PON + '/mac_status'));
\treturn mac.hw_active === 1 && mac.hw_mode === 'xgpon' &&
\t       mac.mac_regs_safe === 1 && mac.rx_frame_sync === 1;
}

"""
    uc = insert_before(uc, "export function apply_config(opts) {", helper)
    uc = replace_once(
        uc,
        "\t\tif (write_sysfs_if_present('mode', target_mode) === true)\n",
        """	\tif (keep_synced_auto(opts, cfg, target_mode)) {
\t\t\tapplied.mode = target_mode;
\t\t\tapplied.mode_preserved = true;
\t\t\tlog_event('mode_preserved', 'auto xgpon O2 sync retained', 'info', 'pon-ctl');
\t\t} else if (write_sysfs_if_present('mode', target_mode) === true)
""",
        "PON mode 写入",
    )
    for path, text in ((init_path, init), (ctl_path, ctl), (uc_path, uc)):
        path.write_text(text, encoding="utf-8")
    print("[OK] 启动时保留已同步、激光关闭的 XG-PON 自动模式")


patch_startup(KMOD.parent / "files")
