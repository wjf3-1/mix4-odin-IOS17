/*
 * Xiaomi MIX 4 (odin, Qualcomm SM8350) Tier 1 Platform Runtime:
 *   1. PMK8350 RTC hardware clock (SPMI SID=0 PPID=0x061, regs 0x48..0x4B) + boot wall-clock sync
 *   2. PM8350B / PMK8350 real battery voltage/SoC/charging (IOPMPowerSource + VADC7 + SPMI)
 *   3. MIPI DSI0 v2.5.0 DCS backlight (0x51 16-bit BE) & true display off/on (0x28/0x29)
 *   4. MIX 4 linear haptics motor (AW8697/AW86927 over QUPv3 SE6 I2C 0x00998000 @ 0x5A)
 */

#include <IOKit/IOLib.h>
#include "OdinAw8697RamFw.h"
#include <IOKit/IOLocks.h>
#include <IOKit/IOService.h>
#include <IOKit/IOPlatformExpert.h>
#include <kern/clock.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/pwr_mgt/IOPMPowerSource.h>
#include "../OdinAdsp/OdinAdspCharger.h"
#include "../OdinAdsp/OdinAdspAudio.h"
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSymbol.h>
#include <libkern/c++/OSString.h>
#include <mach/kern_return.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>

#include "OdinSpmiKeys.h"

extern "C" {
vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
int polaris_usb_is_host_configured(void);
int polaris_cpufreq_get_temp_deci_c(void);

int sweet_rtc_seconds(uint32_t *secs);
int sweet_backlight_set_pct(uint32_t pct);
void polaris_wled_set_power(bool on);
void polaris_wled_set_brightness(uint32_t level_0_4095);
int polaris_haptics_buzz(int ms);
int polaris_haptics_get(void);
void odin_tier1_start(void);
void odin_tier1_dump_status(void);
}

/* =========================================================================
 * Shared SM8350 SPMI v5 Arbiter (EE=0)
 * ========================================================================= */
#define ODIN_SPMI_CORE_PA   0x0C440000UL
#define ODIN_SPMI_CNFG_PA   0x0C40A000UL
#define ODIN_SPMI_OBSRVR_PA 0x0E600000UL
#define ODIN_SPMI_CHNLS_PA  0x0C600000UL

static IOLock *gSpmiLock = nullptr;
static struct zk_arbiter gArb = {};
static bool gArbReady = false;

static bool odin_spmi_init(void)
{
    if (gArbReady) return true;
    if (!gSpmiLock) gSpmiLock = IOLockAlloc();
    if (!gSpmiLock) return false;
    IOLockLock(gSpmiLock);
    if (!gArbReady) {
        vm_offset_t core = ml_io_map(ODIN_SPMI_CORE_PA, 0x2000UL);
        vm_offset_t cnfg = ml_io_map(ODIN_SPMI_CNFG_PA, 0x2000UL);
        vm_offset_t obs  = ml_io_map(ODIN_SPMI_OBSRVR_PA, 0x10000UL);
        if (core && cnfg && obs) {
            gArb.core  = (volatile uint32_t *)core;
            gArb.cnfg  = (volatile uint32_t *)cnfg;
            gArb.obs   = (volatile uint32_t *)obs;
            gArb.chnls = nullptr;
            gArb.ee    = 0;
            gArbReady  = true;
        }
    }
    IOLockUnlock(gSpmiLock);
    return gArbReady;
}

static int odin_spmi_read8_apid(int apid, uint8_t reg, uint8_t *val)
{
    if (apid < 0 || !odin_spmi_init()) return -1;
    IOLockLock(gSpmiLock);
    int rc = zk_read8(&gArb, apid, reg, val);
    IOLockUnlock(gSpmiLock);
    return rc;
}

/* Map a single owned APID write channel page safely on demand */
static int odin_spmi_write8_ch(volatile uint32_t *ch, int apid, uint8_t reg, uint8_t value)
{
    if (!ch || apid < 0 || !odin_spmi_init()) return -1;
    IOLockLock(gSpmiLock);
    uint32_t owner = gArb.cnfg[(ZK_OWNERSHIP + 4u * (uint32_t)apid) / 4u] & ZK_OWNER_MASK;
    if (owner != gArb.ee) {
        IOLockUnlock(gSpmiLock);
        return 3;
    }
    ch[ZK_WDATA0 / 4u] = (uint32_t)value;
    __asm__ volatile("dsb sy" ::: "memory");
    ch[ZK_CMD / 4u] = ((uint32_t)ZK_OP_EXT_WRITEL << 27) | ((uint32_t)reg << 4);
    __asm__ volatile("dsb sy" ::: "memory");
    int rc = 1;
    for (unsigned n = 0; n < ZK_POLLS; ++n) {
        uint32_t s = ch[ZK_STATUS / 4u];
        if (s & ZK_STATUS_DONE) {
            rc = (s & ZK_STATUS_ERRORS) ? 2 : 0;
            break;
        }
    }
    IOLockUnlock(gSpmiLock);
    return rc;
}

/* =========================================================================
 * 1. PMK8350 RTC Hardware Clock (SID=0, PPID=0x061, rtc@6100)
 * ========================================================================= */
#define ODIN_PPID_RTC       0x061u
#define ODIN_RTC_READ_BASE  0x48u  /* PMK8350 RTC_READ_DATA0..3: 0x48..0x4B */

static int gRtcApid = -1;
static bool gRtcProbed = false;
static uint32_t gRtcBootSecs = 0;
static bool gRtcSynced = false;

static bool odin_rtc_probe(void)
{
    if (gRtcProbed) return gRtcApid >= 0;
    gRtcProbed = true;
    if (!odin_spmi_init()) return false;
    IOLockLock(gSpmiLock);
    int apid = -1;
    int rc = zk_find_apid(&gArb, ODIN_PPID_RTC, &apid);
    IOLockUnlock(gSpmiLock);
    if (rc == 0 && apid >= 0) {
        gRtcApid = apid;
        return true;
    }
    return false;
}

extern "C" int sweet_rtc_seconds(uint32_t *secs)
{
    if (!secs || !odin_rtc_probe()) return -1;
    uint32_t prev = 0;
    for (int attempt = 0; attempt < 4; ++attempt) {
        uint8_t b[4] = {0, 0, 0, 0};
        for (int i = 0; i < 4; ++i) {
            if (odin_spmi_read8_apid(gRtcApid, (uint8_t)(ODIN_RTC_READ_BASE + i), &b[i]) != 0) {
                return -2;
            }
        }
        uint32_t cur = (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
        if (attempt > 0 && cur == prev) {
            *secs = cur;
            return 0;
        }
        prev = cur;
    }
    *secs = prev;
    return 0;
}

static void odin_rtc_init_boot(void)
{
    uint32_t secs = 0;
    if (sweet_rtc_seconds(&secs) == 0) {
        gRtcBootSecs = secs;
        /* Sync calendar clock automatically if PMIC RTC holds Unix epoch (>= 2023-11-14) */
        uint64_t wall = (secs >= 1700000000u && secs <= 2200000000u)
            ? (uint64_t)secs
            : (1795866165ULL + (uint64_t)secs);
        clock_set_calendar_microtime((clock_sec_t)wall, (clock_usec_t)0);
        gRtcSynced = true;
        IOLog("ODIN_RTC: PMK8350 apid=%d secs=%u wall_synced=%d\n",
              gRtcApid, secs, gRtcSynced ? 1 : 0);
    } else {
        IOLog("ODIN_RTC: PMK8350 rtc@6100 unavailable (apid=%d)\n", gRtcApid);
    }
}

/* =========================================================================
 * 2. MIX 4 MIPI DSI0 v2.5.0 DCS Backlight (0x51) & True Display Off/On (0x28/0x29)
 * ========================================================================= */
#define ODIN_MDSS_INTF1_PA  0x0AE36000UL
#define ODIN_DSI0_PA        0x0AE94000UL
/* Tail 16 KiB scratch page inside MIX 4 cont_splash [0xEA600000, 0xEC900000), >25 MiB past FB */
#define ODIN_DSI_CMD_PA     0xEC8F0000UL

static IOLock *gDsiLock = nullptr;
static vm_offset_t gIntf1 = 0;
static vm_offset_t gDsi0 = 0;
static vm_offset_t gDsiCmdVa = 0;
static bool gDsiReady = false;
static bool gDsiInited = false;
static bool gPanelOn = true;
static uint32_t gLastBlLevel = 2048u;
static uint32_t gDsiTxOk = 0, gDsiTxErr = 0, gDsiFailStep = 0, gDsiFailSt0 = 0, gDsiFailIntr = 0;

/* MIX 4 SM8350 DPU 7.0 (MDSS @ 0x0AE00000) 120Hz & Zero-Copy Page-Flip state */
#define ODIN_MDSS_PA        0x0AE00000UL
#define ODIN_MDSS_SIZE      0x00040000UL
#define ODIN_MDP_OFF        0x00001000UL
#define ODIN_VIG0_OFF       0x00005000UL
#define ODIN_VIG1_OFF       0x00007000UL
#define ODIN_CTL0_OFF       0x00016000UL
#define ODIN_INTF1_OFF      0x00036000UL

static IOLock *gDpuLock = nullptr;
static vm_offset_t gMdss = 0;
static volatile uint32_t gDpuZcReady = 0;
static uint32_t gDpuPipeMask = 0;      /* 0x1 = VIG0 only, 0x3 = VIG0+VIG1 */
static uint32_t gDpuLastPhys = 0;
static uint32_t gDpuLastStride = 0;
static uint32_t gDpuFlipCount = 0;
static volatile uint64_t gDpuLastTeAbs = 0;
static uint32_t gDpuOrigVsync60 = 0;   /* Saved INTF_1 TEAR1 VSYNC_COUNT @ 60Hz */
static uint32_t gDispTargetHz = 120u;  /* Default 120Hz (overridable via sweetfb_hz) */
static uint32_t gDispMeasuredHz = 0;
static uint32_t gDispOrigVig0Addr = 0, gDispOrigVig0Stride = 0;

static inline uint32_t dsi_rd(vm_offset_t base, uint32_t off)
{
    uint32_t v = *(volatile uint32_t *)(base + off);
    __asm__ volatile("dmb oshld" ::: "memory");
    return v;
}

static inline void dsi_wr(vm_offset_t base, uint32_t off, uint32_t val)
{
    __asm__ volatile("dmb oshst" ::: "memory");
    *(volatile uint32_t *)(base + off) = val;
    __asm__ volatile("dsb sy" ::: "memory");
}

static bool odin_dsi_init_locked(void)
{
    if (gDsiInited) return gDsiReady;
    gDsiInited = true;
    gIntf1    = ml_io_map(ODIN_MDSS_INTF1_PA, 0x1000UL);
    gDsi0     = ml_io_map(ODIN_DSI0_PA, 0x1000UL);
    gDsiCmdVa = ml_io_map(ODIN_DSI_CMD_PA, 0x4000UL);
    if (!gIntf1 || !gDsi0 || !gDsiCmdVa) {
        IOLog("ODIN_BL: DSI0 map failed (intf1=%p dsi0=%p cmd=%p)\n",
              (void *)gIntf1, (void *)gDsi0, (void *)gDsiCmdVa);
        return false;
    }
    uint32_t ver = dsi_rd(gDsi0, 0x000u);
    uint32_t ctrl = dsi_rd(gDsi0, 0x004u);
    if (ver == 0u || (ctrl & 1u) == 0u) {
        IOLog("ODIN_BL: DSI0 not active (ver=0x%x ctrl=0x%x)\n", ver, ctrl);
        return false;
    }
    gDsiReady = true;
    IOLog("ODIN_BL: SM8350 DSI0 v2.5 ready (ver=0x%x ctrl=0x%x aref=0x%x)\n",
          ver, ctrl, dsi_rd(gIntf1, 0x2b4u));
    return true;
}

static bool odin_dsi_send_dma_locked(const uint8_t *pkt, uint32_t len, bool lp_mode)
{
    if (!odin_dsi_init_locked() || !pkt || len == 0 || (len & 3u) != 0 || len > 64u) {
        return false;
    }
    const uint32_t *w = (const uint32_t *)pkt;
    for (uint32_t i = 0; i < len / 4u; ++i) {
        dsi_wr(gDsiCmdVa, i * 4u, w[i]);
    }
    if (dsi_rd(gDsiCmdVa, 0u) != w[0]) {
        gDsiTxErr++;
        return false;
    }

    uint32_t orig_aref = dsi_rd(gIntf1, 0x2b4u);
    uint32_t orig_trig = dsi_rd(gDsi0, 0x084u);
    uint32_t orig_dma  = dsi_rd(gDsi0, 0x03cu);
    uint32_t orig_intr = dsi_rd(gDsi0, 0x110u);

    /* Pause hardware autorefresh so DSI0 finishes any active frame cleanly */
    dsi_wr(gIntf1, 0x2b4u, 0u);
    uint32_t st0 = 0;
    for (uint32_t us = 0; us < 30000u; us += 50u) {
        st0 = dsi_rd(gDsi0, 0x008u);
        if ((st0 & 0x17u) == 0u) break;
        IODelay(50);
    }
    if ((st0 & 0x17u) != 0u) {
        dsi_wr(gIntf1, 0x2b4u, orig_aref);
        gDsiFailStep = 1; gDsiFailSt0 = st0; gDsiFailIntr = orig_intr;
        gDsiTxErr++;
        return false;
    }

    /* Trigger embedded Command DMA (TRIGGER_SW = 4) */
    dsi_wr(gDsi0, 0x084u, (orig_trig & ~0x7u) | 0x4u);
    dsi_wr(gDsi0, 0x03cu, lp_mode ? 0x14000000u : 0x10000000u); /* EMBEDDED_MODE [| LOW_POWER] */
    dsi_wr(gDsi0, 0x110u, (orig_intr & 0xaaaaaaaaU) | 0x1u);    /* clear CMD_DMA_DONE */
    dsi_wr(gDsi0, 0x048u, (uint32_t)ODIN_DSI_CMD_PA);
    dsi_wr(gDsi0, 0x04cu, len);
    dsi_wr(gDsi0, 0x090u, 0x1u);                                 /* TRIG_DMA */

    bool done = false;
    for (uint32_t us = 0; us < 30000u; us += 10u) {
        if (dsi_rd(gDsi0, 0x110u) & 0x1u) {
            done = true;
            break;
        }
        IODelay(10);
    }
    dsi_wr(gDsi0, 0x110u, (orig_intr & 0xaaaaaaaaU) | 0x1u);
    dsi_wr(gDsi0, 0x084u, orig_trig);
    dsi_wr(gDsi0, 0x03cu, orig_dma);
    if (!done) {
        gDsiFailStep = 2;
        gDsiFailSt0 = dsi_rd(gDsi0, 0x008u);
        gDsiFailIntr = dsi_rd(gDsi0, 0x110u);
        /* Recover CMD DMA engine cleanly if it ever stalls */
        dsi_wr(gDsi0, 0x118u, 1u);
        IODelay(20);
        dsi_wr(gDsi0, 0x118u, 0u);
        gDsiTxErr++;
    } else {
        gDsiTxOk++;
    }
    dsi_wr(gIntf1, 0x2b4u, orig_aref);
    return done;
}

static bool odin_dsi_send_brightness_locked(uint32_t level)
{
    if (level < 1u) level = 1u;
    if (level > 4095u) level = 4095u;
    /* MIX 4 K8 CUP (under-display camera) AMOLED:
     * live-fdt.dtb: mi,panel-hbm-backlight-threshold = 2047 (0x7ff).
     * Above 2047 enters outdoor HBM overdrive without CUP gamma compensation,
     * making the under-display front camera circle visible. Map iOS 1..4095
     * slider cleanly into 2..2047 SDR range so CUP stays 100% invisible! */
    uint32_t dcs = 2u + ((level * 2045u) / 4095u);
    if (dcs < 2u) dcs = 2u;
    if (dcs > 2047u) dcs = 2047u;
    /* DCS 0x51 16-bit big-endian (qcom,mdss-dsi-bl-inverted-dbv), HS mode */
    const uint8_t pkt[8] = {
        0x03u, 0x00u, 0x39u, 0xC0u,
        0x51u, (uint8_t)((dcs >> 8) & 0xffu), (uint8_t)(dcs & 0xffu), 0xffu
    };
    return odin_dsi_send_dma_locked(pkt, sizeof(pkt), false);
}

static bool odin_dsi_send_short0_locked(uint8_t dcs_cmd)
{
    /* Embedded DMA header byte 3 = 0x80 (BIT7=LAST, BIT6=0 for 4-byte 0x05 SHORT write!).
     * Setting 0xC0 here tells DSI DMA to fetch a LONG packet payload and wedges st0=0x10007. */
    const uint8_t pkt[4] = { dcs_cmd, 0x00u, 0x05u, 0x80u };
    return odin_dsi_send_dma_locked(pkt, sizeof(pkt), false);
}

/*
 * Send a raw HS/LP embedded DMA packet assuming gDsiLock is held AND caller already paused AUTOREFRESH.
 */
static bool odin_dsi_tx_paused_locked(const uint8_t *pkt, uint32_t len, bool lp_mode)
{
    if (!gDsiReady || !pkt || len == 0 || (len & 3u) != 0 || len > 64u) return false;
    const uint32_t *w = (const uint32_t *)pkt;
    for (uint32_t i = 0; i < len / 4u; ++i) {
        dsi_wr(gDsiCmdVa, i * 4u, w[i]);
    }
    if (dsi_rd(gDsiCmdVa, 0u) != w[0]) {
        gDsiTxErr++;
        return false;
    }
    uint32_t orig_trig = dsi_rd(gDsi0, 0x084u);
    uint32_t orig_dma  = dsi_rd(gDsi0, 0x03cu);
    uint32_t orig_intr = dsi_rd(gDsi0, 0x110u);

    dsi_wr(gDsi0, 0x084u, (orig_trig & ~0x7u) | 0x4u);
    dsi_wr(gDsi0, 0x03cu, lp_mode ? 0x14000000u : 0x10000000u);
    dsi_wr(gDsi0, 0x110u, (orig_intr & 0xaaaaaaaaU) | 0x1u);
    dsi_wr(gDsi0, 0x048u, (uint32_t)ODIN_DSI_CMD_PA);
    dsi_wr(gDsi0, 0x04cu, len);
    dsi_wr(gDsi0, 0x090u, 0x1u);

    bool done = false;
    for (uint32_t us = 0; us < 30000u; us += 10u) {
        if (dsi_rd(gDsi0, 0x110u) & 0x1u) {
            done = true;
            break;
        }
        IODelay(10);
    }
    dsi_wr(gDsi0, 0x110u, (orig_intr & 0xaaaaaaaaU) | 0x1u);
    dsi_wr(gDsi0, 0x084u, orig_trig);
    dsi_wr(gDsi0, 0x03cu, orig_dma);
    if (!done) {
        gDsiFailStep = 3;
        gDsiFailSt0 = dsi_rd(gDsi0, 0x008u);
        gDsiFailIntr = dsi_rd(gDsi0, 0x110u);
        dsi_wr(gDsi0, 0x118u, 1u);
        IODelay(20);
        dsi_wr(gDsi0, 0x118u, 0u);
        gDsiTxErr++;
        return false;
    }
    gDsiTxOk++;
    return true;
}

/*
 * MIX 4 K8 AMOLED (qcom,mdss_dsi_k8_42_02_0a_dsc_cmd) 60Hz / 120Hz HS-mode DCS switch.
 * Exact live-fdt.dtb timing@0 (60Hz) and timing@2 (120Hz) sequences (same 1.1GHz DSI clock):
 *   Cmd 1 (LAST=1): 39  f0 55 aa 52 08 02
 *   Cmd 2 (LAST=0): 39  6f 03
 *   Cmd 3 (LAST=0): 39  bf <03=120Hz | 02=60Hz>
 *   Cmd 4 (LAST=1): 39  2f <03=120Hz | 01=60Hz>  (wait 17 ms)
 */
static bool odin_disp_apply_hz_locked(uint32_t target_hz, bool measure)
{
    if (!odin_dsi_init_locked()) return false;
    bool to120 = (target_hz >= 90u);

    uint32_t fpre0 = 0, fpre1 = 0;
    if (measure) {
        fpre0 = dsi_rd(gIntf1, 0x0acu);
        IODelay(100000);
        fpre1 = dsi_rd(gIntf1, 0x0acu);
    }

    uint32_t cur_vsync = dsi_rd(gIntf1, 0x288u);
    if (gDpuOrigVsync60 == 0u && cur_vsync != 0u) {
        gDpuOrigVsync60 = cur_vsync;
    }

    uint32_t orig_aref = dsi_rd(gIntf1, 0x2b4u);
    dsi_wr(gIntf1, 0x2b4u, 0u);
    uint32_t st0 = 0;
    for (uint32_t us = 0; us < 30000u; us += 50u) {
        st0 = dsi_rd(gDsi0, 0x008u);
        if ((st0 & 0x17u) == 0u) break;
        IODelay(50);
    }
    if ((st0 & 0x17u) != 0u) {
        dsi_wr(gIntf1, 0x2b4u, orig_aref);
        gDsiFailStep = 4; gDsiFailSt0 = st0;
        gDsiTxErr++;
        return false;
    }

    /* Transfer 1: Page 2 unlock (f0 55 aa 52 08 02, LAST|LONG = 0xC0) */
    const uint8_t pkt1[12] = {
        0x06u, 0x00u, 0x39u, 0xC0u,
        0xF0u, 0x55u, 0xAAu, 0x52u,
        0x08u, 0x02u, 0xFFu, 0xFFu
    };
    /* Transfer 2: 3-cmd HS burst (6f 03, bf 03/02, 2f 03/01) */
    const uint8_t pkt2[24] = {
        0x02u, 0x00u, 0x39u, 0x40u,  0x6Fu, 0x03u, 0xFFu, 0xFFu,
        0x02u, 0x00u, 0x39u, 0x40u,  0xBFu, (uint8_t)(to120 ? 0x03u : 0x02u), 0xFFu, 0xFFu,
        0x02u, 0x00u, 0x39u, 0xC0u,  0x2Fu, (uint8_t)(to120 ? 0x03u : 0x01u), 0xFFu, 0xFFu,
    };

    bool ok = odin_dsi_tx_paused_locked(pkt1, sizeof(pkt1), false);
    if (ok) {
        IODelay(100);
        ok = odin_dsi_tx_paused_locked(pkt2, sizeof(pkt2), false);
    }

    if (ok) {
        /* DT timing-switch wait = 0x11 (17 ms) */
        IODelay(17000);
        /* Update INTF_1 TEAR1 VSYNC_COUNT for 120Hz (half the 60Hz line-period ticks) or restore 60Hz */
        if (gDpuOrigVsync60 != 0u) {
            uint32_t hi  = gDpuOrigVsync60 & ~0x7ffffu;
            uint32_t cnt = gDpuOrigVsync60 & 0x7ffffu;
            uint32_t target_vsync = to120 ? (hi | ((cnt + 1u) / 2u)) : gDpuOrigVsync60;
            dsi_wr(gIntf1, 0x284u, 0u);
            dsi_wr(gIntf1, 0x288u, target_vsync);
            dsi_wr(gIntf1, 0x284u, 1u);
        }
    }
    dsi_wr(gIntf1, 0x2b4u, orig_aref);

    if (ok && measure) {
        IODelay(40000);
        uint32_t fpost0 = dsi_rd(gIntf1, 0x0acu);
        IODelay(100000);
        uint32_t fpost1 = dsi_rd(gIntf1, 0x0acu);
        gDispMeasuredHz = (fpost1 - fpost0) * 10u;
        IOLog("ODIN_DISP: K8 %uHz switch OK! pre=+%u(~%uHz) -> post=+%u(~%uHz) vsync=0x%x->0x%x aref=0x%x\n",
              to120 ? 120u : 60u,
              fpre1 - fpre0, (fpre1 - fpre0) * 10u,
              fpost1 - fpost0, gDispMeasuredHz,
              gDpuOrigVsync60, dsi_rd(gIntf1, 0x288u), orig_aref);
    } else if (!ok) {
        IOLog("ODIN_DISP: K8 %uHz switch FAILED (step=%u st0=0x%x intr=0x%x)\n",
              to120 ? 120u : 60u, gDsiFailStep, gDsiFailSt0, gDsiFailIntr);
    }
    return ok;
}

extern "C" int odin_disp_set_hz(uint32_t hz)
{
    uint32_t target = (hz >= 90u) ? 120u : 60u;
    gDispTargetHz = target;
    if (!gDsiLock) gDsiLock = IOLockAlloc();
    if (!gDsiLock) return -1;
    IOLockLock(gDsiLock);
    bool ok = odin_disp_apply_hz_locked(target, true);
    IOLockUnlock(gDsiLock);
    return ok ? 0 : -1;
}

extern "C" bool odin_disp_flip(uint32_t phys, uint32_t stride)
{
    if (!__atomic_load_n(&gDpuZcReady, __ATOMIC_ACQUIRE) ||
        gMdss == 0 || gDpuPipeMask == 0u || phys == 0u || (phys & 0xfu) != 0u ||
        stride < 4320u || (stride & 0x1fu) != 0u) {
        return false;
    }
    if (phys == gDpuLastPhys && stride == gDpuLastStride) {
        return true;
    }
    if (gDpuLock) IOLockLock(gDpuLock);
    vm_offset_t mdss = gMdss;
    uint32_t cc0 = dsi_rd(mdss, ODIN_MDP_OFF + 0x2acu);
    uint32_t cc1 = (gDpuPipeMask & 2u) ? dsi_rd(mdss, ODIN_MDP_OFF + 0x2b4u) : 0u;
    dsi_wr(mdss, ODIN_MDP_OFF + 0x2acu, cc0 | 1u);
    if (gDpuPipeMask & 2u) {
        dsi_wr(mdss, ODIN_MDP_OFF + 0x2b4u, cc1 | 1u);
    }

    bool clocked = false;
    for (unsigned t = 0; t < 100u; t++) {
        bool c0 = (dsi_rd(mdss, ODIN_MDP_OFF + 0x2b0u) & 1u) != 0u;
        bool c1 = !(gDpuPipeMask & 2u) || ((dsi_rd(mdss, ODIN_MDP_OFF + 0x2b8u) & 1u) != 0u);
        if (c0 && c1) {
            clocked = true;
            break;
        }
        IODelay(5);
    }
    if (!clocked) {
        dsi_wr(mdss, ODIN_MDP_OFF + 0x2acu, cc0);
        if (gDpuPipeMask & 2u) dsi_wr(mdss, ODIN_MDP_OFF + 0x2b4u, cc1);
        if (gDpuLock) IOLockUnlock(gDpuLock);
        return false;
    }

    if (gPanelOn && (dsi_rd(mdss, ODIN_CTL0_OFF + 0x18u) & gDpuPipeMask) != 0u) {
        for (unsigned t = 0; t < 40u; t++) {
            if ((dsi_rd(mdss, ODIN_CTL0_OFF + 0x18u) & gDpuPipeMask) == 0u) break;
            IODelay(200);
        }
    }
    dsi_wr(mdss, ODIN_VIG0_OFF + 0x14u, phys);
    dsi_wr(mdss, ODIN_VIG0_OFF + 0x24u, stride);
    if (gDpuPipeMask & 2u) {
        dsi_wr(mdss, ODIN_VIG1_OFF + 0x14u, phys);
        dsi_wr(mdss, ODIN_VIG1_OFF + 0x24u, stride);
    }
    /* Non-blocking flip: DPU 7.0 double-buffered shadow registers hold VIG0 until
     * the next 120Hz hardware TE edge automatically. Never stall backboardd here! */
    dsi_wr(mdss, ODIN_CTL0_OFF + 0x18u, gDpuPipeMask);

    dsi_wr(mdss, ODIN_MDP_OFF + 0x2acu, cc0);
    if (gDpuPipeMask & 2u) dsi_wr(mdss, ODIN_MDP_OFF + 0x2b4u, cc1);

    gDpuLastPhys = phys;
    gDpuLastStride = stride;
    uint32_t n = ++gDpuFlipCount;
    if (gDpuLock) IOLockUnlock(gDpuLock);

    if (n <= 4u || (n % 600u) == 0u) {
        IOLog("ODIN_DISP ZC: flip #%u phys=0x%x stride=%u pipes=0x%x\n",
              n, phys, stride, gDpuPipeMask);
    }
    return true;
}

extern "C" int odin_disp_flush_pending(void)
{
    if (!__atomic_load_n(&gDpuZcReady, __ATOMIC_ACQUIRE) || gMdss == 0) return 0;
    return (dsi_rd(gMdss, ODIN_CTL0_OFF + 0x18u) & gDpuPipeMask) != 0u ? 1 : 0;
}

extern "C" bool odin_disp_zc_ready(void)
{
    return __atomic_load_n(&gDpuZcReady, __ATOMIC_ACQUIRE) != 0u;
}

extern "C" bool odin_disp_wait_flush_done(void)
{
    if (!__atomic_load_n(&gDpuZcReady, __ATOMIC_ACQUIRE) || gMdss == 0 || !gPanelOn) return false;
    if ((dsi_rd(gMdss, ODIN_CTL0_OFF + 0x18u) & gDpuPipeMask) == 0u) return false;
    /* Wait up to 20ms (covers both 120Hz=8.33ms and 60Hz=16.67ms TE periods)
     * so DPU 7.0 ALWAYS latches the new buffer before the old buffer is released! */
    for (unsigned t = 0; t < 400u; t++) {
        IODelay(50);
        if ((dsi_rd(gMdss, ODIN_CTL0_OFF + 0x18u) & gDpuPipeMask) == 0u) return true;
    }
    return false;
}

extern "C" unsigned int odin_disp_vsync_rem_us(void)
{
    return (gDispTargetHz >= 90u) ? 8333u : 16667u;
}

static void odin_disp_init(void)
{
    uint32_t disp_en = 1u;
    PE_parse_boot_argn("odindisp", &disp_en, sizeof(disp_en));
    if (disp_en == 0u) {
        IOLog("ODIN_DISP: disabled by boot-arg odindisp=0\n");
        return;
    }
    uint32_t req_hz = 120u;
    PE_parse_boot_argn("sweetfb_hz", &req_hz, sizeof(req_hz));
    gDispTargetHz = (req_hz >= 90u) ? 120u : 60u;

    if (!gDpuLock) gDpuLock = IOLockAlloc();
    gMdss = ml_io_map(ODIN_MDSS_PA, ODIN_MDSS_SIZE);
    if (!gMdss) {
        IOLog("ODIN_DISP: failed to map MDSS 0x%lx\n", ODIN_MDSS_PA);
        return;
    }

    uint32_t mdss_ver = dsi_rd(gMdss, 0x0000u);
    uint32_t mdp_ver  = dsi_rd(gMdss, ODIN_MDP_OFF + 0x0000u);
    uint32_t cc0 = dsi_rd(gMdss, ODIN_MDP_OFF + 0x2acu);
    uint32_t cc1 = dsi_rd(gMdss, ODIN_MDP_OFF + 0x2b4u);
    dsi_wr(gMdss, ODIN_MDP_OFF + 0x2acu, cc0 | 1u);
    dsi_wr(gMdss, ODIN_MDP_OFF + 0x2b4u, cc1 | 1u);
    for (unsigned t = 0; t < 100u; t++) {
        if ((dsi_rd(gMdss, ODIN_MDP_OFF + 0x2b0u) & 1u) &&
            (dsi_rd(gMdss, ODIN_MDP_OFF + 0x2b8u) & 1u)) break;
        IODelay(5);
    }

    uint32_t v0_src = dsi_rd(gMdss, ODIN_VIG0_OFF + 0x00u);
    uint32_t v0_out = dsi_rd(gMdss, ODIN_VIG0_OFF + 0x08u);
    uint32_t v0_adr = dsi_rd(gMdss, ODIN_VIG0_OFF + 0x14u);
    uint32_t v0_str = dsi_rd(gMdss, ODIN_VIG0_OFF + 0x24u);
    uint32_t v0_fmt = dsi_rd(gMdss, ODIN_VIG0_OFF + 0x30u);

    uint32_t v1_src = dsi_rd(gMdss, ODIN_VIG1_OFF + 0x00u);
    uint32_t v1_out = dsi_rd(gMdss, ODIN_VIG1_OFF + 0x08u);
    uint32_t v1_adr = dsi_rd(gMdss, ODIN_VIG1_OFF + 0x14u);
    uint32_t v1_str = dsi_rd(gMdss, ODIN_VIG1_OFF + 0x24u);

    dsi_wr(gMdss, ODIN_MDP_OFF + 0x2acu, cc0);
    dsi_wr(gMdss, ODIN_MDP_OFF + 0x2b4u, cc1);

    uint32_t ctl_top  = dsi_rd(gMdss, ODIN_CTL0_OFF + 0x00u);
    uint32_t ctl_l0   = dsi_rd(gMdss, ODIN_CTL0_OFF + 0x04u);
    uint32_t ctl_l1   = dsi_rd(gMdss, ODIN_CTL0_OFF + 0x08u);
    uint32_t ctl_fl   = dsi_rd(gMdss, ODIN_CTL0_OFF + 0x18u);
    uint32_t tear_en  = dsi_rd(gMdss, ODIN_INTF1_OFF + 0x284u);
    uint32_t tear_vs  = dsi_rd(gMdss, ODIN_INTF1_OFF + 0x288u);
    uint32_t tear_ar  = dsi_rd(gMdss, ODIN_INTF1_OFF + 0x2b4u);

    IOLog("ODIN_DISP: DPU mdss=0x%x mdp=0x%x VIG0(src=0x%x out=0x%x addr=0x%x str=%u fmt=0x%x) VIG1(src=0x%x out=0x%x addr=0x%x str=%u)\n",
          mdss_ver, mdp_ver, v0_src, v0_out, v0_adr, v0_str, v0_fmt, v1_src, v1_out, v1_adr, v1_str);
    IOLog("ODIN_DISP: CTL0(top=0x%x l0=0x%x l1=0x%x fl=0x%x) TEAR1(en=0x%x vs=0x%x aref=0x%x)\n",
          ctl_top, ctl_l0, ctl_l1, ctl_fl, tear_en, tear_vs, tear_ar);

    if (v0_adr != 0u && v0_str >= 4320u) {
        gDispOrigVig0Addr = v0_adr;
        gDispOrigVig0Stride = v0_str;
        gDpuLastPhys = v0_adr;
        gDpuLastStride = v0_str;
        gDpuPipeMask = (v1_adr == v0_adr && v1_src != 0u) ? 0x3u : 0x1u;
        __atomic_store_n(&gDpuZcReady, 1u, __ATOMIC_RELEASE);
        IOLog("ODIN_DISP ZC: ARMED (pipes=0x%x init_pa=0x%x stride=%u)\n",
              gDpuPipeMask, v0_adr, v0_str);
    }

    if (gDispTargetHz >= 90u && gDsiLock) {
        IOLockLock(gDsiLock);
        (void)odin_disp_apply_hz_locked(120u, true);
        IOLockUnlock(gDsiLock);
    }
}

extern "C" void odin_disp_dump_status(void)
{
    uint32_t hz_meas = 0, vs = 0, aref = 0, fl = 0;
    if (gIntf1) {
        uint32_t f0 = dsi_rd(gIntf1, 0x0acu);
        IODelay(100000);
        uint32_t f1 = dsi_rd(gIntf1, 0x0acu);
        hz_meas = (f1 - f0) * 10u;
        vs = dsi_rd(gIntf1, 0x288u);
        aref = dsi_rd(gIntf1, 0x2b4u);
    }
    if (gMdss) fl = dsi_rd(gMdss, ODIN_CTL0_OFF + 0x18u);
    IOLog("ODIN_DISP: target=%uHz live=%uHz zc=%u pipes=0x%x flips=%u last=(0x%x,%u) orig=(0x%x,%u) vs=0x%x aref=0x%x fl=0x%x\n",
          gDispTargetHz, hz_meas, gDpuZcReady, gDpuPipeMask, gDpuFlipCount,
          gDpuLastPhys, gDpuLastStride, gDispOrigVig0Addr, gDispOrigVig0Stride, vs, aref, fl);
}

extern "C" void polaris_wled_set_brightness(uint32_t level_0_4095)
{
    if (!gDsiLock) gDsiLock = IOLockAlloc();
    if (!gDsiLock) return;
    IOLockLock(gDsiLock);
    uint32_t lvl = level_0_4095 > 4095u ? 4095u : level_0_4095;
    if (lvl == 0u) {
        if (gPanelOn) {
            gPanelOn = false;
            (void)odin_dsi_send_short0_locked(0x28u); /* DCS DISPLAY_OFF */
        }
    } else {
        if (lvl < 2u) lvl = 2u;
        gLastBlLevel = lvl;
        if (!gPanelOn) {
            gPanelOn = true;
            (void)odin_dsi_send_short0_locked(0x29u); /* DCS DISPLAY_ON */
            IODelay(2000);
        }
        (void)odin_dsi_send_brightness_locked(lvl);
    }
    IOLockUnlock(gDsiLock);
}

extern "C" void polaris_wled_set_power(bool on)
{
    if (!gDsiLock) gDsiLock = IOLockAlloc();
    if (!gDsiLock) return;
    IOLockLock(gDsiLock);
    if (on != gPanelOn) {
        gPanelOn = on;
        if (!on) {
            (void)odin_dsi_send_short0_locked(0x28u); /* DCS DISPLAY_OFF */
            IOLog("ODIN_BL: panel DISPLAY_OFF (ok=%u err=%u)\n", gDsiTxOk, gDsiTxErr);
        } else {
            (void)odin_dsi_send_short0_locked(0x29u); /* DCS DISPLAY_ON */
            IODelay(2000);
            if (gDispTargetHz >= 90u) {
                (void)odin_disp_apply_hz_locked(120u, false);
            }
            (void)odin_dsi_send_brightness_locked(gLastBlLevel);
            IOLog("ODIN_BL: panel DISPLAY_ON bl=%u (ok=%u err=%u)\n", gLastBlLevel, gDsiTxOk, gDsiTxErr);
        }
    }
    IOLockUnlock(gDsiLock);
}

extern "C" int sweet_backlight_set_pct(uint32_t pct)
{
    if (pct > 100u) pct = 100u;
    if (pct == 0u) {
        polaris_wled_set_power(false);
        return 0;
    }
    uint32_t lvl = 2u + ((pct * 4093u) / 100u);
    polaris_wled_set_power(true);
    polaris_wled_set_brightness(lvl);
    return (gDsiTxOk > 0u) ? 0 : -1;
}

/* =========================================================================
 * 3. MIX 4 Linear Haptics Motor: AW8697/AW86927 over QUPv3 SE6 I2C (0x00998000 @ 0x5A)
 * ========================================================================= */
#define ODIN_GCC_PA             0x00100000UL
#define ODIN_TLMM_PA            0x0F100000UL
#define ODIN_QUP0_SE6_PA        0x00998000UL
#define ODIN_AW8697_ADDR        0x5Au
#define ODIN_HAPTIC_RST_GPIO    155u
#define ODIN_I2C6_SDA_GPIO      28u
#define ODIN_I2C6_SCL_GPIO      29u

/* QUPv3 GENI I2C offsets (SM8350 / proven Qualcomm GENI FIFO sequence) */
#define SE_GENI_FORCE_DEFAULT   0x020u
#define SE_GENI_OUTPUT_CTRL     0x024u
#define SE_GENI_CGC_CTRL        0x028u
#define SE_GENI_STATUS          0x040u
#define SE_GENI_SER_M_CLK_CFG   0x048u
#define SE_GENI_FIFO_DISABLE    0x064u
#define SE_GENI_FW_REVISION     0x068u
#define SE_GENI_CLK_SEL         0x07Cu
#define SE_GENI_BYTE_GRAN       0x254u
#define SE_GENI_DMA_MODE_EN     0x258u
#define SE_GENI_TX_PACKING_CFG0 0x260u
#define SE_GENI_TX_PACKING_CFG1 0x264u
#define SE_GENI_RX_PACKING_CFG0 0x284u
#define SE_GENI_RX_PACKING_CFG1 0x288u
#define SE_I2C_TX_TRANS_LEN     0x26Cu
#define SE_I2C_RX_TRANS_LEN     0x270u
#define SE_I2C_SCL_COUNTERS     0x278u
#define SE_GENI_M_CMD0          0x600u
#define SE_GENI_M_CMD_CTRL_REG  0x604u
#define SE_GENI_M_IRQ_STATUS    0x610u
#define SE_GENI_M_IRQ_EN        0x614u
#define SE_GENI_M_IRQ_CLEAR     0x618u
#define SE_GENI_S_IRQ_EN        0x644u
#define SE_GENI_S_IRQ_CLEAR     0x648u
#define SE_GENI_TX_FIFOn        0x700u
#define SE_GENI_RX_FIFOn        0x780u
#define SE_GENI_TX_FIFO_STATUS  0x800u
#define SE_GENI_RX_FIFO_STATUS  0x804u
#define SE_GENI_TX_WM           0x80Cu
#define SE_GENI_RX_WM           0x810u
#define SE_GENI_RX_RFR_WM       0x814u
#define SE_GENI_GSI_EVENT_EN    0xE18u
#define SE_GENI_IRQ_EN          0xE1Cu
#define SE_GENI_HW_TX           0xE24u
#define SE_GENI_HW_RX           0xE28u
#define SE_GENI_DMA_GENERAL     0xE30u

#define GENI_SE_DONE            (1u << 0)
#define GENI_SE_NACK            (1u << 10)
#define GENI_SE_ERRORS          (0x0eu | (1u << 9) | (1u << 10) | (1u << 12) | \
                                 (1u << 13) | (3u << 24) | (3u << 28))
#define GENI_SE_EVENTS          (GENI_SE_DONE | GENI_SE_ERRORS | (1u << 5) | \
                                 (1u << 26) | (1u << 27) | (1u << 30))

static IOLock *gHapticLock = nullptr;
static vm_offset_t gSe6 = 0;
static bool gHapticProbed = false;
static bool gHapticReady = false;
static uint8_t gHapticChipId = 0;
static int gHapticLastMs = 0;
static uint32_t gHapticBuzzCnt = 0;
static uint32_t gHapStage = 0, gHapClkM = 0, gHapClkS = 0, gHapClk6 = 0, gHapIrq = 0, gHapFw = 0;
static int gHvHapApid = -1;

static inline uint32_t hap_rd(vm_offset_t b, uint32_t off)
{
    uint32_t v = *(volatile uint32_t *)(b + off);
    __asm__ volatile("dmb oshld" ::: "memory");
    return v;
}

static inline void hap_wr(vm_offset_t b, uint32_t off, uint32_t val)
{
    __asm__ volatile("dmb oshst" ::: "memory");
    *(volatile uint32_t *)(b + off) = val;
    __asm__ volatile("dsb sy" ::: "memory");
}

static void geni_i2c_abort(vm_offset_t se)
{
    hap_wr(se, SE_GENI_M_CMD_CTRL_REG, 2u); /* M_GENI_CMD_ABORT */
    for (unsigned i = 0; i < 5000u; ++i) {
        if (hap_rd(se, SE_GENI_M_IRQ_STATUS) & (1u << 5)) break;
        IODelay(1);
    }
    for (unsigned i = 0; i < 64u && (hap_rd(se, SE_GENI_RX_FIFO_STATUS) & 0x1ffffffu); ++i) {
        (void)hap_rd(se, SE_GENI_RX_FIFOn);
    }
    hap_wr(se, SE_GENI_M_IRQ_CLEAR, 0xFFFFFFFFu);
}

static bool geni_i2c_msg(uint8_t addr7, const uint8_t *tx, unsigned nt,
                         uint8_t *rx, unsigned nr, bool stretch)
{
    if (!gSe6 || nt > 512u || nr > 16u || (nt && nr) || (!nt && !nr)) return false;
    for (unsigned i = 0; i < 5000u; ++i) {
        if (!(hap_rd(gSe6, SE_GENI_STATUS) & 1u)) break;
        IODelay(1);
    }
    if (hap_rd(gSe6, SE_GENI_STATUS) & 1u) {
        gHapIrq = hap_rd(gSe6, SE_GENI_M_IRQ_STATUS);
        return false;
    }
    hap_wr(gSe6, SE_GENI_M_IRQ_CLEAR, 0xFFFFFFFFu);
    hap_wr(gSe6, nr ? SE_I2C_RX_TRANS_LEN : SE_I2C_TX_TRANS_LEN, nr ? nr : nt);
    hap_wr(gSe6, SE_GENI_M_CMD0,
           ((nr ? 2u : 1u) << 27) | ((uint32_t)addr7 << 9) | (stretch ? 4u : 0u));

    unsigned sent = 0, got = 0;
    for (unsigned i = 0; i < 80000u; ++i) {
        uint32_t irq = hap_rd(gSe6, SE_GENI_M_IRQ_STATUS);
        gHapIrq = irq;
        if (irq & GENI_SE_ERRORS) {
            for (unsigned j = 0; j < 5000u && !(irq & GENI_SE_DONE); ++j) {
                IODelay(1);
                irq = hap_rd(gSe6, SE_GENI_M_IRQ_STATUS);
            }
            if ((irq & GENI_SE_DONE) && !(hap_rd(gSe6, SE_GENI_STATUS) & 1u)) {
                hap_wr(gSe6, SE_GENI_M_IRQ_CLEAR, irq);
                return false;
            }
            geni_i2c_abort(gSe6);
            return false;
        }
        /* Multi-word TX FIFO streaming (up to 512 bytes for 24kHz RTP waveform bursts) */
        while (nt && sent < nt) {
            uint32_t tx_used = hap_rd(gSe6, SE_GENI_TX_FIFO_STATUS) & 0x0fffffffu;
            if (tx_used >= 12u) break;
            uint32_t word = 0;
            for (unsigned j = 0; j < 4u && sent < nt; ++j) {
                word |= (uint32_t)tx[sent++] << (8u * j);
            }
            hap_wr(gSe6, SE_GENI_TX_FIFOn, word);
        }
        uint32_t count = hap_rd(gSe6, SE_GENI_RX_FIFO_STATUS) & 0x1ffffffu;
        if (count > 16u) {
            geni_i2c_abort(gSe6);
            return false;
        }
        while (count--) {
            uint32_t word = hap_rd(gSe6, SE_GENI_RX_FIFOn);
            for (unsigned j = 0; j < 4u && got < nr; ++j) {
                rx[got++] = (uint8_t)(word >> (8u * j));
            }
        }
        if (irq & GENI_SE_DONE) {
            hap_wr(gSe6, SE_GENI_M_IRQ_CLEAR, irq);
            return (got == nr && sent == nt);
        }
        hap_wr(gSe6, SE_GENI_M_IRQ_CLEAR, irq & ((1u << 26) | (1u << 27) | (1u << 30)));
        IODelay(1);
    }
    geni_i2c_abort(gSe6);
    return false;
}

static bool geni_i2c_write_reg(uint8_t addr7, uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return geni_i2c_msg(addr7, buf, 2u, nullptr, 0u, false);
}

static bool geni_i2c_write_burst(uint8_t addr7, uint8_t reg, const uint8_t *data, unsigned len)
{
    if (!data || len == 0) return true;
    uint8_t chunk[129];
    unsigned off = 0;
    while (off < len) {
        unsigned n = len - off;
        if (n > 128u) n = 128u;
        chunk[0] = reg;
        for (unsigned i = 0; i < n; ++i) chunk[1u + i] = data[off + i];
        if (!geni_i2c_msg(addr7, chunk, 1u + n, nullptr, 0u, false)) return false;
        off += n;
    }
    return true;
}

static bool geni_i2c_read_reg(uint8_t addr7, uint8_t reg, uint8_t *val)
{
    if (!val) return false;
    if (!geni_i2c_msg(addr7, &reg, 1u, nullptr, 0u, true)) return false;
    return geni_i2c_msg(addr7, nullptr, 0u, val, 1u, false);
}

static bool geni_i2c_write_bits(uint8_t addr7, uint8_t reg, uint8_t mask, uint8_t val)
{
    uint8_t cur = 0;
    if (!geni_i2c_read_reg(addr7, reg, &cur)) return false;
    uint8_t next = (uint8_t)((cur & mask) | (val & (uint8_t)~mask));
    return geni_i2c_write_reg(addr7, reg, next);
}

/* 64-entry integer sine LUT (-127..+127) for zero-FP kernel 24kHz RTP Taptic synthesis */
static const int8_t kSin64[64] = {
      0,  12,  25,  37,  49,  60,  71,  81,  90,  98, 106, 112, 117, 122, 125, 126,
    127, 126, 125, 122, 117, 112, 106,  98,  90,  81,  71,  60,  49,  37,  25,  12,
      0, -12, -25, -37, -49, -60, -71, -81, -90, -98,-106,-112,-117,-122,-125,-126,
   -127,-126,-125,-122,-117,-112,-106, -98, -90, -81, -71, -60, -49, -37, -25, -12
};

static inline int32_t odin_sin_q16(uint32_t phase_q16)
{
    /* phase_q16 in [0, 65536) represents [0, 2*pi). Linear interpolation on 64-entry LUT. */
    uint32_t idx = (phase_q16 >> 10) & 63u;
    uint32_t frac = phase_q16 & 1023u;
    int32_t a = kSin64[idx];
    int32_t b = kSin64[(idx + 1u) & 63u];
    return a + (((b - a) * (int32_t)frac) >> 10);
}

static bool odin_haptics_init_locked(void)
{
    if (gHapticProbed) return gHapticReady;
    gHapticProbed = true;

    /* 1. Safely enable GCC QUPv3 Wrapper 0 AHB + Core + SE6 clocks (verified SM8350 layout) */
    vm_offset_t gcc = ml_io_map(ODIN_GCC_PA, 0x60000UL);
    if (!gcc) return false;

    const uint32_t cbcr_m_ahb = 0x17004u;
    const uint32_t cbcr_s_ahb = 0x17008u;
    const uint32_t cbcr_s6    = 0x1700cu + 0x130u * 6u; /* 0x1772c */
    const uint32_t rcg_s6     = 0x17010u + 0x130u * 6u; /* 0x17730 */

    /* Configure SE6 RCG to 19.2 MHz XO if not in DFS mode */
    if ((hap_rd(gcc, rcg_s6 + 0x14u) & 1u) == 0u) {
        uint32_t cfg = (hap_rd(gcc, rcg_s6 + 0x4u) & ~(0x371fu | (1u << 20))) | 1u;
        hap_wr(gcc, rcg_s6 + 0x4u, cfg);
        hap_wr(gcc, rcg_s6 + 0x0u, hap_rd(gcc, rcg_s6 + 0x0u) | 1u);
        for (int i = 0; i < 500 && (hap_rd(gcc, rcg_s6 + 0x0u) & 1u); ++i) IODelay(1);
    }

    if (odin_spmi_init()) {
        IOLockLock(gSpmiLock);
        (void)zk_find_apid(&gArb, 0x3F0u, &gHvHapApid);
        IOLockUnlock(gSpmiLock);
    }

    /* Vote Wrapper 0 M_AHB, S_AHB, CORE, CORE_2X, S6 */
    hap_wr(gcc, 0x52008u, hap_rd(gcc, 0x52008u) | (1u << 0) | (1u << 1) | (1u << 6) | (1u << 7) | (1u << 16));
    hap_wr(gcc, cbcr_m_ahb, hap_rd(gcc, cbcr_m_ahb) | 1u);
    hap_wr(gcc, cbcr_s_ahb, hap_rd(gcc, cbcr_s_ahb) | 1u);
    hap_wr(gcc, cbcr_s6,    hap_rd(gcc, cbcr_s6)    | 1u);

    const uint32_t brs[3] = { cbcr_m_ahb, cbcr_s_ahb, cbcr_s6 };
    bool clk_ok = true;
    for (unsigned b = 0; b < 3u; ++b) {
        uint32_t v = hap_rd(gcc, brs[b]);
        if (v & 2u) continue;
        for (int i = 0; i < 5000 && (v & (1u << 31)); ++i) {
            IODelay(1);
            v = hap_rd(gcc, brs[b]);
            if (v & 2u) break;
        }
        if ((v & (1u << 31)) && !(v & 2u)) clk_ok = false;
    }
    gHapClkM = hap_rd(gcc, cbcr_m_ahb);
    gHapClkS = hap_rd(gcc, cbcr_s_ahb);
    gHapClk6 = hap_rd(gcc, cbcr_s6);
    if (!clk_ok) {
        gHapStage = 1;
        IOLog("ODIN_HAPTIC: QUP0 SE6 clocks halted (m=0x%x s=0x%x s6=0x%x hv=%d)\n",
              gHapClkM, gHapClkS, gHapClk6, gHvHapApid);
        return false;
    }

    /* 2. Configure TLMM GPIO 28/29 (func 1 = qup6, pull-up, 2mA) and GPIO 155 (AW8697 reset high) */
    vm_offset_t tlmm_i2c = ml_io_map(ODIN_TLMM_PA + ODIN_I2C6_SDA_GPIO * 0x1000UL, 0x2000UL);
    vm_offset_t tlmm_rst = ml_io_map(ODIN_TLMM_PA + ODIN_HAPTIC_RST_GPIO * 0x1000UL, 0x1000UL);
    if (tlmm_i2c) {
        uint32_t c0 = (hap_rd(tlmm_i2c + 0x0000u, 0x0u) & ~0x3ffu) | (1u << 2) | 3u;
        uint32_t c1 = (hap_rd(tlmm_i2c + 0x1000u, 0x0u) & ~0x3ffu) | (1u << 2) | 3u;
        hap_wr(tlmm_i2c + 0x0000u, 0x0u, c0);
        hap_wr(tlmm_i2c + 0x1000u, 0x0u, c1);
    }
    if (tlmm_rst) {
        hap_wr(tlmm_rst, 0x4u, 0u);
        hap_wr(tlmm_rst, 0x0u, (1u << 9) | 3u);
        IODelay(2000);
        hap_wr(tlmm_rst, 0x4u, (1u << 1));
        IODelay(5000);
    }

    /* 3. Map SE6 (0x00998000) and run proven Qualcomm GENI I2C FIFO init at 400 kHz Fast Mode */
    gSe6 = ml_io_map(ODIN_QUP0_SE6_PA, 0x4000UL);
    if (!gSe6) return false;

    gHapFw = hap_rd(gSe6, SE_GENI_FW_REVISION);
    uint32_t rx_hw = hap_rd(gSe6, SE_GENI_HW_RX);
    uint32_t proto = (gHapFw >> 8) & 0xffu;
    if (proto != 3u || (hap_rd(gSe6, SE_GENI_FIFO_DISABLE) & 1u)) {
        gHapStage = 2;
        IOLog("ODIN_HAPTIC: SE6 fw=0x%x proto=%u fifo_dis=0x%x (expected I2C proto=3)\n",
              gHapFw, proto, hap_rd(gSe6, SE_GENI_FIFO_DISABLE));
        return false;
    }

    hap_wr(gSe6, SE_GENI_GSI_EVENT_EN, 0u);
    hap_wr(gSe6, SE_GENI_IRQ_EN, 0u);
    hap_wr(gSe6, SE_GENI_S_IRQ_EN, 0u);
    hap_wr(gSe6, SE_GENI_M_IRQ_CLEAR, 0xFFFFFFFFu);
    hap_wr(gSe6, SE_GENI_S_IRQ_CLEAR, 0xFFFFFFFFu);
    hap_wr(gSe6, SE_GENI_DMA_MODE_EN, 0u);
    hap_wr(gSe6, SE_GENI_CGC_CTRL, hap_rd(gSe6, SE_GENI_CGC_CTRL) | 0x7fu);
    hap_wr(gSe6, SE_GENI_DMA_GENERAL, hap_rd(gSe6, SE_GENI_DMA_GENERAL) | 0x0fu);
    hap_wr(gSe6, SE_GENI_OUTPUT_CTRL, 0x7fu);
    hap_wr(gSe6, SE_GENI_FORCE_DEFAULT, 1u);
    hap_wr(gSe6, SE_GENI_CLK_SEL, 0u);
    /* Try 400 kHz Fast Mode first (19.2 MHz / 2 = 9.6 MHz; t_high=5, t_low=12, t_cycle=24 -> 400 kHz) */
    hap_wr(gSe6, SE_GENI_SER_M_CLK_CFG, (2u << 4) | 1u);
    hap_wr(gSe6, SE_I2C_SCL_COUNTERS, (5u << 20) | (12u << 10) | 24u);
    /* Proven SM8350 MSB-first bit order per byte */
    hap_wr(gSe6, SE_GENI_BYTE_GRAN, 0u);
    hap_wr(gSe6, SE_GENI_TX_PACKING_CFG0, 0x0007f8feu);
    hap_wr(gSe6, SE_GENI_TX_PACKING_CFG1, 0x000ffefeu);
    hap_wr(gSe6, SE_GENI_RX_PACKING_CFG0, 0x0007f8feu);
    hap_wr(gSe6, SE_GENI_RX_PACKING_CFG1, 0x000ffefeu);
    hap_wr(gSe6, SE_GENI_TX_WM, 1u);
    hap_wr(gSe6, SE_GENI_RX_WM, 0u);
    uint32_t rx_depth = (rx_hw >> 16) & 0x3fu;
    hap_wr(gSe6, SE_GENI_RX_RFR_WM, rx_depth > 1u ? (rx_depth - 1u) : 1u);
    hap_wr(gSe6, SE_GENI_M_IRQ_EN, GENI_SE_EVENTS);

    uint8_t id = 0;
    bool ok0 = geni_i2c_read_reg(ODIN_AW8697_ADDR, 0x00u, &id);
    uint32_t i2c_khz = 400u;
    if (!ok0 || id != 0x97u) {
        /* Fallback to 100 kHz safe timing */
        hap_wr(gSe6, SE_GENI_SER_M_CLK_CFG, (7u << 4) | 1u);
        hap_wr(gSe6, SE_I2C_SCL_COUNTERS, (10u << 20) | (11u << 10) | 26u);
        ok0 = geni_i2c_read_reg(ODIN_AW8697_ADDR, 0x00u, &id);
        i2c_khz = 100u;
    }
    if (ok0 && id != 0x00u && id != 0xffu) {
        gHapticChipId = id;
        gHapticReady = true;
        gHapStage = 3;
        /* Exact Xiaomi MIX 4 HyperOS/MIUI factory aw8697_haptic_init() from kernel_xiaomi_odin + live-fdt.dtb:
         * 1. Standby + CRITICAL: PWMDBG (0x2E) bits[6:5] = 2 (AW8697_PWM_24K -> true 24kHz RTP!
         *    Power-on default is 48kHz, which played 24kHz waveforms 2x too fast at 340Hz!) */
        geni_i2c_write_bits(ODIN_AW8697_ADDR, 0x04u, (uint8_t)~0x01u, 0x01u); /* STANDBY */
        geni_i2c_write_bits(ODIN_AW8697_ADDR, 0x2Eu, (uint8_t)~(3u << 5), (2u << 5)); /* PWM_24K! */
        /* 2. MIX 4 factory live-fdt.dtb boost & analog trim registers */
        geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x31u, 0x30u); /* BSTDBG1 = vib_bstdbg[0] */
        geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x32u, 0xEBu); /* BSTDBG2 = vib_bstdbg[1] */
        geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x33u, 0xD4u); /* BSTDBG3 = vib_bstdbg[2] */
        geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x4Du, 0x12u); /* TSET    = vib_tset */
        geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x5Du, 0x68u); /* R_SPARE = vib_r_spare */
        geni_i2c_write_bits(ODIN_AW8697_ADDR, 0x35u, (uint8_t)~(3u << 2), (3u << 2)); /* ANADBG IOC 4.65A */
        geni_i2c_write_bits(ODIN_AW8697_ADDR, 0x34u, (uint8_t)~0x07u, 0x05u); /* BSTCFG PEAKCUR 3.5A factory safe */
        geni_i2c_write_bits(ODIN_AW8697_ADDR, 0x3Au, (uint8_t)~(0x1Fu << 1), (0x10u << 1)); /* BST_VOL = 0x10 (8.2V MIX4 DT) */
        /* 3. Motor protect & manual boost (exact aw8697_haptic_init) */
        geni_i2c_write_bits(ODIN_AW8697_ADDR, 0x5Fu, (uint8_t)~(1u << 5), (1u << 5)); /* DETCTRL PROTECT_NO_ACTION */
        geni_i2c_write_bits(ODIN_AW8697_ADDR, 0x2Du, (uint8_t)~(1u << 7), 0u);        /* PWMPRC disable */
        geni_i2c_write_bits(ODIN_AW8697_ADDR, 0x3Eu, (uint8_t)~(1u << 7), 0u);        /* PRLVL disable */
        geni_i2c_write_bits(ODIN_AW8697_ADDR, 0x47u, (uint8_t)~(1u << 2), 0u);        /* BST_AUTO manual */
        /* 4. AW8697 internal offset calibration */
        geni_i2c_write_bits(ODIN_AW8697_ADDR, 0x04u, (uint8_t)~(1u << 5), (1u << 5)); /* RAMINIT_EN */
        geni_i2c_write_bits(ODIN_AW8697_ADDR, 0x5Fu, (uint8_t)~0x01u, 0x01u);         /* DIAG_GO */
        for (int c = 0; c < 500; ++c) {
            uint8_t dv = 0;
            if (geni_i2c_read_reg(ODIN_AW8697_ADDR, 0x5Fu, &dv) && (dv & 1u) == 0u) break;
            IODelay(100);
        }
        /* 5. Load official Xiaomi MIX 4 (odin) aw8697_haptic.bin (3533 bytes) into AW8697 SRAM!
         * Exact Xiaomi aw8697_ram_loaded() sequence: BASE_ADDR=0x0800, FIFO_AE/AF, RAMADDR=0x0800, burst -> RAMDATA(0x42) */
        geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x21u, (uint8_t)(kOdinAw8697BaseAddr >> 8));
        geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x22u, (uint8_t)(kOdinAw8697BaseAddr & 0xffu));
        geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x23u, (uint8_t)((kOdinAw8697BaseAddr >> 2) >> 8));
        geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x24u, (uint8_t)((kOdinAw8697BaseAddr >> 2) & 0xffu));
        uint16_t af = (uint16_t)(kOdinAw8697BaseAddr - (kOdinAw8697BaseAddr >> 2));
        geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x25u, (uint8_t)(af >> 8));
        geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x26u, (uint8_t)(af & 0xffu));
        geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x40u, (uint8_t)(kOdinAw8697BaseAddr >> 8)); /* RAMADDRH */
        geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x41u, (uint8_t)(kOdinAw8697BaseAddr & 0xffu)); /* RAMADDRL */
        bool ram_ok = geni_i2c_write_burst(ODIN_AW8697_ADDR, 0x42u, kOdinAw8697RamData, kOdinAw8697RamLen);
        /* Verify first byte of SRAM readback (expected 0x85) */
        uint8_t rb0 = 0;
        geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x40u, (uint8_t)(kOdinAw8697BaseAddr >> 8));
        geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x41u, (uint8_t)(kOdinAw8697BaseAddr & 0xffu));
        (void)geni_i2c_read_reg(ODIN_AW8697_ADDR, 0x42u, &rb0);
        geni_i2c_write_bits(ODIN_AW8697_ADDR, 0x04u, (uint8_t)~(1u << 5), 0u);        /* RAMINIT_OFF */
        IOLog("ODIN_HAPTIC: MIX4 official SRAM ROM loaded (%uB ok=%d rb0=0x%02x exp=0x85)\n",
              kOdinAw8697RamLen, ram_ok ? 1 : 0, rb0);
        /* 6. BEMF & CONT factory config from MIX 4 live-fdt.dtb */
        geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x74u, 0x00u);
        geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x75u, 0x08u);
        geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x76u, 0x03u);
        geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x77u, 0xF8u);
        geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x48u, 0x01u);
        geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x49u, 0x08u); /* F_PRE = 0x08D6 (170.0 Hz) */
        geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x4Au, 0xD6u);
        geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x4Bu, 0xF0u);
        geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x4Cu, 0x6Cu);
        geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x39u, 0x80u); /* DATDBG GAIN = 1.0x factory */
        geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x04u, 0x41u); /* WAVDAT_1X (24kHz) | STANDBY */
        IOLog("ODIN_HAPTIC: AW8697 HyperOS MIX4 factory 24kHz ready on SE6@0x5A (id=0x%02x fw=0x%x i2c=%ukHz)\n",
              id, gHapFw, i2c_khz);
        return true;
    }
    gHapStage = 2;
    IOLog("ODIN_HAPTIC: AW8697 probe no ACK on SE6@0x5A (fw=0x%x ok0=%d id=0x%02x irq=0x%x hv=%d)\n",
          gHapFw, ok0 ? 1 : 0, id, gHapIrq, gHvHapApid);
    return false;
}

/* Synthesize & play a single crisp Apple Taptic Engine transient waveform at 24 kHz RTP:
 * - freq_hz:   LRA drive frequency (MIX 4 f0 = 170 Hz; 175-185 Hz gives extra dry crispness)
 * - drv_x10:   drive cycles * 10 (e.g. 10 = 1.0 cycle = 5.88ms, 12 = 1.2 cycles)
 * - brk_x10:   active 180-deg inverted brake cycles * 10 (e.g. 5 = 0.5 cycle hard stop!)
 * - brk_pct:   brake peak amplitude % (e.g. 85 = 85% reverse kick to kill tail instantly)
 * - gain:      AW8697 DATDBG (0x39) global gain (0x30..0xFF; 0x80 = 1.0x)
 */
static bool odin_haptics_play_rtp_locked(uint32_t freq_hz, uint32_t drv_x10,
                                         uint32_t brk_x10, uint32_t brk_pct,
                                         uint32_t gain, uint32_t vout_code,
                                         uint8_t *sysst_out, uint8_t *dbgstat_out)
{
    if (freq_hz < 100u) freq_hz = 100u;
    if (freq_hz > 300u) freq_hz = 300u;
    if (drv_x10 < 5u) drv_x10 = 5u;
    if (drv_x10 > 40u) drv_x10 = 40u;
    if (brk_x10 > 15u) brk_x10 = 15u;
    if (brk_pct > 100u) brk_pct = 100u;
    if (gain < 0x10u) gain = 0x10u;
    if (gain > 0xB0u) gain = 0xB0u; /* factory-safe gain cap (0x80 = 1.0x nominal) */
    if (vout_code < 12u) vout_code = 16u; /* MIX 4 factory vib_bst_vol_rtp = 0x10 (8.2V) */
    if (vout_code > 22u) vout_code = 22u; /* hard safety cap <= 9.1V (zero OVP) */

    /* Exact 24,000 Hz sample rate (PWMDBG=PWM_24K + SYSCTRL=WAVDAT_1X) */
    uint32_t n_drv = (24000u * drv_x10) / (freq_hz * 10u);
    uint32_t n_brk = (24000u * brk_x10) / (freq_hz * 10u);
    const uint32_t n_pad = 24u;
    if (n_drv + n_brk + n_pad > 768u) {
        n_drv = 512u;
        n_brk = 128u;
    }
    uint32_t total = n_drv + n_brk + n_pad;
    uint8_t wave[768];

    uint32_t dphase = (65536u * freq_hz) / 24000u;
    uint32_t phase = 0;

    /* 1. HyperOS / RichTap Pure Resonant Sine Drive (ZERO harsh clipping, silky tight thump) */
    for (uint32_t i = 0; i < n_drv; ++i) {
        int32_t v = odin_sin_q16(phase);
        if (v > 127) v = 127;
        if (v < -127) v = -127;
        wave[i] = (uint8_t)(int8_t)v;
        phase += dphase;
    }

    /* 2. Active 180-deg Reverse-Phase Electromagnetic Brake (smooth taper to 0 -> zero tail!) */
    uint32_t bphase = phase + 32768u;
    for (uint32_t i = 0; i < n_brk; ++i) {
        int32_t s = odin_sin_q16(bphase);
        int32_t frac = (int32_t)brk_pct - (int32_t)((brk_pct * 3u * i) / (4u * (n_brk ? n_brk : 1u)));
        int32_t v = (s * frac) / 100;
        if (v > 127) v = 127;
        if (v < -127) v = -127;
        wave[n_drv + i] = (uint8_t)(int8_t)v;
        bphase += dphase;
    }

    /* 3. Clean 1ms settle */
    for (uint32_t i = 0; i < n_pad; ++i) wave[n_drv + n_brk + i] = 0u;

    /* Exact Xiaomi MIX 4 factory-safe RTP playback sequence */
    geni_i2c_write_bits(ODIN_AW8697_ADDR, 0x2Eu, (uint8_t)~(3u << 5), (2u << 5)); /* ensure PWM_24K */
    geni_i2c_write_bits(ODIN_AW8697_ADDR, 0x34u, (uint8_t)~0x07u, 0x05u);          /* 3.5A factory safe */
    geni_i2c_write_bits(ODIN_AW8697_ADDR, 0x3Au, (uint8_t)~(0x1Fu << 1), (uint8_t)((vout_code & 0x1Fu) << 1));
    if (!geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x39u, (uint8_t)gain)) return false;
    if (!geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x04u, 0x46u)) return false; /* WAVDAT_1X(24kHz) | RTP | BOOST | ACTIVE */
    if (!geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x05u, 0x01u)) return false; /* GO = 1 */

    bool tx_ok = geni_i2c_write_burst(ODIN_AW8697_ADDR, 0x06u, wave, total);
    uint8_t st = 0, dbg = 0;
    (void)geni_i2c_read_reg(ODIN_AW8697_ADDR, 0x01u, &st);
    (void)geni_i2c_read_reg(ODIN_AW8697_ADDR, 0x30u, &dbg);
    if (sysst_out) *sysst_out = st;
    if (dbgstat_out) *dbgstat_out = dbg;

    uint32_t play_us = (total * 1000u) / 24u + 4000u;
    if (play_us <= 25000u) {
        IODelay(play_us);
    } else {
        IOLockUnlock(gHapticLock);
        IOSleep(play_us / 1000u);
        IOLockLock(gHapticLock);
    }
    geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x05u, 0x00u);
    geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x04u, 0x41u);
    return tx_ok;
}

extern "C" int polaris_haptics_rtp(int freq_hz, int drv_x10, int brk_x10, int brk_pct, int gain, int vout)
{
    if (!gHapticLock) gHapticLock = IOLockAlloc();
    if (!gHapticLock) return -1;
    IOLockLock(gHapticLock);
    bool ok = odin_haptics_init_locked();
    uint8_t st = 0, dbg = 0;
    if (ok) {
        ok = odin_haptics_play_rtp_locked((uint32_t)freq_hz, (uint32_t)drv_x10,
                                          (uint32_t)brk_x10, (uint32_t)brk_pct,
                                          (uint32_t)gain, (uint32_t)vout, &st, &dbg);
        if (ok) {
            gHapticLastMs = (int)((drv_x10 + brk_x10) * 100u / (freq_hz > 0 ? (uint32_t)freq_hz : 170u));
            gHapticBuzzCnt++;
        }
    }
    IOLockUnlock(gHapticLock);
    IOLog("ODIN_HAPTIC: rtp f=%dHz drv=%d.%d brk=%d.%d(%d%%) g=0x%02x vo=%d st=0x%02x dbg=0x%02x -> %d\n",
          freq_hz, drv_x10 / 10, drv_x10 % 10, brk_x10 / 10, brk_x10 % 10, brk_pct, gain, vout, st, dbg, ok ? 0 : -1);
    return ok ? 0 : -1;
}

/* Exact Xiaomi MIX 4 HyperOS/MIUI aw8697_haptic_play_effect_seq() RAM playback:
 * Hardware auto-ramps 8.2V Boost FIRST, then plays factory-tuned SRAM waveform #1..#11 at 24kHz! */
static bool odin_haptics_play_ram_locked(uint8_t wave_id, uint8_t gain, uint8_t vout_code, uint8_t *glb_out)
{
    if (wave_id < 1u || wave_id > 11u) wave_id = 6u;
    if (gain < 0x10u) gain = 0x80u;
    if (gain > 0x80u) gain = 0x80u; /* 0x80 = 1.00x max unclipped linear gain (prevents digital clipping!) */
    if (vout_code < 14u) vout_code = 21u; /* default ~9.0V clean analog boost */
    if (vout_code > 25u) vout_code = 25u; /* hard safety ceiling <= 9.55V (well below 10.5V OVP) */
    geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x05u, 0x00u);
    geni_i2c_write_bits(ODIN_AW8697_ADDR, 0x2Eu, (uint8_t)~(3u << 5), (2u << 5)); /* PWM_24K */
    geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x07u, wave_id); /* WAVSEQ1 = wave_id (1..11) */
    geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x08u, 0x00u);   /* WAVSEQ2 = 0 (end) */
    geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x0Fu, 0x00u);   /* WAVLOOP1 = 0 (play once) */
    geni_i2c_write_bits(ODIN_AW8697_ADDR, 0x34u, (uint8_t)~0x07u, 0x05u); /* PEAKCUR 3.5A factory safe */
    geni_i2c_write_bits(ODIN_AW8697_ADDR, 0x3Au, (uint8_t)~(0x1Fu << 1), (uint8_t)((vout_code & 0x1Fu) << 1));
    geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x39u, gain);    /* 0x80 = 1.00x pure unclipped crispness */
    geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x04u, 0x42u);   /* WAVDAT_1X | RAM | BOOST | ACTIVE */
    uint8_t dummy = 0;
    (void)geni_i2c_read_reg(ODIN_AW8697_ADDR, 0x02u, &dummy);
    bool ok = geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x05u, 0x01u); /* GO = 1 */
    uint8_t glb = 0;
    IODelay(2000);
    (void)geni_i2c_read_reg(ODIN_AW8697_ADDR, 0x46u, &glb);
    if (glb_out) *glb_out = glb;
    for (int i = 0; i < 40; ++i) {
        uint8_t st = 0;
        if (geni_i2c_read_reg(ODIN_AW8697_ADDR, 0x46u, &st) && (st & 0x0Fu) == 0u) break;
        IODelay(1000);
    }
    geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x04u, 0x41u);
    return ok;
}

extern "C" int polaris_haptics_ram(int wave_id, int gain, int vout)
{
    if (!gHapticLock) gHapticLock = IOLockAlloc();
    if (!gHapticLock) return -1;
    IOLockLock(gHapticLock);
    bool ok = odin_haptics_init_locked();
    uint8_t glb = 0;
    uint8_t g = (uint8_t)(gain > 0 ? (gain > 0x80 ? 0x80 : gain) : 0x80);
    uint8_t vo = (uint8_t)(vout > 0 ? vout : 21);
    if (ok) {
        ok = odin_haptics_play_ram_locked((uint8_t)wave_id, g, vo, &glb);
        if (ok) {
            gHapticLastMs = wave_id;
            gHapticBuzzCnt++;
        }
    }
    IOLockUnlock(gHapticLock);
    IOLog("ODIN_HAPTIC: ram wave=%d gain=0x%02x vo=%u glb=0x%02x -> %d\n",
          wave_id, g, vo, glb, ok ? 0 : -1);
    return ok ? 0 : -1;
}

extern "C" int polaris_haptics_buzz_ex(int ms, int drv_lvl, int boost)
{
    if (ms <= 0) return 0;
    if (ms > 250) ms = 250;
    /* Route normal iOS haptics (drv_lvl==0) straight through 24kHz RTP Apple Taptic Engine! */
    if (drv_lvl <= 0 && boost == 0) {
        if (!gHapticLock) gHapticLock = IOLockAlloc();
        if (!gHapticLock) return -1;
        IOLockLock(gHapticLock);
        bool ok = odin_haptics_init_locked();
        if (ok) {
            /* Official Xiaomi MIX 4 HyperOS/MIUI SRAM waveforms (100% factory safe, 8.2V, 3.5A):
             * Wave #8 (6.7ms, pk=101): ultra-crisp light tick (keyboard/slider)
             * Wave #6 (10.7ms, pk=113): signature HyperOS crisp tap/back click
             * Wave #3 (12.5ms, pk=114): solid medium click (3D Touch/confirm)
             * Wave #4 (13.8ms, pk=114): heavy crisp double-tap notification */
            if (ms <= 14) {
                ok = odin_haptics_play_ram_locked(8u, 0x80u, 21u, nullptr);
            } else if (ms <= 28) {
                ok = odin_haptics_play_ram_locked(6u, 0x80u, 21u, nullptr);
            } else if (ms <= 55) {
                ok = odin_haptics_play_ram_locked(3u, 0x80u, 23u, nullptr);
            } else {
                ok = odin_haptics_play_ram_locked(4u, 0x80u, 23u, nullptr);
                if (ok) {
                    IOLockUnlock(gHapticLock);
                    IOSleep(45);
                    IOLockLock(gHapticLock);
                    ok = odin_haptics_play_ram_locked(4u, 0x80u, 23u, nullptr);
                }
            }
            if (ok) {
                gHapticLastMs = ms;
                gHapticBuzzCnt++;
            }
        }
        IOLockUnlock(gHapticLock);
        return ok ? 0 : -1;
    }

    /* Manual CONT mode diagnostic path when explicit drv_lvl/boost passed */
    if (!gHapticLock) gHapticLock = IOLockAlloc();
    if (!gHapticLock) return -1;
    IOLockLock(gHapticLock);
    bool ok = odin_haptics_init_locked();
    if (ok) {
        uint8_t lvl = (uint8_t)(drv_lvl > 0x60 ? 0x60 : (drv_lvl > 0 ? drv_lvl : 0x30));
        uint8_t ov = (uint8_t)((lvl + 8u) > 0x68u ? 0x68u : (lvl + 8u));
        geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x04u, boost ? 0x4Au : 0x48u);
        geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x48u, 0x01u);
        geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x7Bu, lvl);
        geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x7Cu, ov);
        geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x05u, 0x01u);
        IOLockUnlock(gHapticLock);
        if (ms <= 20) IODelay((uint32_t)ms * 1000u); else IOSleep((uint32_t)ms);
        IOLockLock(gHapticLock);
        geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x05u, 0x00u);
        IODelay(1500);
        geni_i2c_write_reg(ODIN_AW8697_ADDR, 0x04u, 0x41u);
        gHapticLastMs = ms;
        gHapticBuzzCnt++;
    }
    IOLockUnlock(gHapticLock);
    return ok ? 0 : -1;
}

extern "C" int polaris_haptics_buzz(int ms)
{
    return polaris_haptics_buzz_ex(ms, 0, 0);
}

extern "C" int polaris_haptics_get(void)
{
    return gHapticLastMs;
}

/* =========================================================================
 * 4. PM8350B / PMK8350 Real Battery & Charging (IOPMPowerSource)
 * ========================================================================= */
#define ODIN_PPID_VADC      0x031u /* PMK8350 VADC@3100 (ADC7) */
#define ODIN_PPID_USBIN     0x313u /* PM8350B SCHG USBIN */
#define ODIN_PPID_CHGR      0x310u /* PM8350B SCHG CHGR */
#define ODIN_BATT_DESIGN_MAH 4500u /* Xiaomi MIX 4: 4500 mAh */

static uint32_t odin_mv_to_pct(uint32_t mv)
{
    /* 10-point Li-Ion 4.45V OCV curve */
    static const struct { uint32_t mv; uint32_t pct; } tbl[] = {
        { 3400u,   0u }, { 3550u,   5u }, { 3660u,  12u }, { 3730u,  22u },
        { 3790u,  35u }, { 3860u,  50u }, { 3950u,  65u }, { 4060u,  78u },
        { 4180u,  88u }, { 4300u,  96u }, { 4380u, 100u },
    };
    if (mv <= tbl[0].mv) return 0u;
    const unsigned n = (unsigned)(sizeof(tbl) / sizeof(tbl[0]));
    if (mv >= tbl[n - 1].mv) return 100u;
    for (unsigned i = 1; i < n; ++i) {
        if (mv <= tbl[i].mv) {
            uint32_t dm = tbl[i].mv - tbl[i - 1].mv;
            uint32_t dp = tbl[i].pct - tbl[i - 1].pct;
            return tbl[i - 1].pct + ((mv - tbl[i - 1].mv) * dp + dm / 2u) / dm;
        }
    }
    return 100u;
}

class OdinBatteryRuntime : public IOPMPowerSource {
    OSDeclareDefaultStructors(OdinBatteryRuntime);

private:
    IOWorkLoop *loop_ = nullptr;
    IOTimerEventSource *timer_ = nullptr;
    bool running_ = false;
    int vadcApid_ = -1;
    volatile uint32_t *vadcCh_ = nullptr;
    int usbinApid_ = -1;
    int chgrApid_ = -1;
    uint32_t lastMv_ = 4000u;
    uint32_t lastPct_ = 75u;
    uint32_t pollCnt_ = 0u;
    uint16_t lastRawVbat_ = 0u;
    bool vadcOk_ = false;
    uint8_t lastUsbin_ = 0u;
    uint8_t lastChgr_ = 0u;

    void putNum(const char *key, uint64_t val)
    {
        if (OSNumber *n = OSNumber::withNumber(val, 32)) {
            setProperty(key, n);
            n->release();
        }
    }

    bool readVbatMv(uint32_t *mvOut, uint16_t *rawOut)
    {
        if (vadcApid_ < 0 || !vadcCh_) return false;
        /* PMK8350 ADC7 single conversion on PM8350B_ADC7_VBAT_SNS (SID=3, CH=0x8f) */
        if (odin_spmi_write8_ch(vadcCh_, vadcApid_, 0x40u, 0x03u) != 0) return false; /* USR_SID = 3 (PM8350B) */
        if (odin_spmi_write8_ch(vadcCh_, vadcApid_, 0x42u, 0x00u) != 0) return false; /* DIG_PARAM */
        if (odin_spmi_write8_ch(vadcCh_, vadcApid_, 0x43u, 0x00u) != 0) return false; /* FAST_AVG */
        if (odin_spmi_write8_ch(vadcCh_, vadcApid_, 0x44u, 0x8fu) != 0) return false; /* CH_SEL = VBAT_SNS */
        if (odin_spmi_write8_ch(vadcCh_, vadcApid_, 0x46u, 0x80u) != 0) return false; /* EN_CTL1 = ADC_EN */
        if (odin_spmi_write8_ch(vadcCh_, vadcApid_, 0x47u, 0x80u) != 0) return false; /* CONV_REQ */
        IODelay(3000);
        uint8_t d0 = 0, d1 = 0;
        if (odin_spmi_read8_apid(vadcApid_, 0x50u, &d0) != 0 ||
            odin_spmi_read8_apid(vadcApid_, 0x51u, &d1) != 0) {
            return false;
        }
        uint16_t raw = (uint16_t)d0 | ((uint16_t)d1 << 8);
        if (rawOut) *rawOut = raw;
        /* PMIC7 full-scale = 1.875V at 0x4000 (15-bit signed max 0x7fff? Check: PMIC7 16-bit unsigned full scale = 0x4000 or 0x7fff!)
         * In qcom-spmi-adc5.c: ADC7 full_scale_code_volt = 0x70e4 (28900) for 1.875V -> VBAT_SNS prescale 1/3 -> 5625 mV * raw / 28900 */
        uint32_t mv = (uint32_t)(((uint64_t)raw * 5625ULL) / 28900ULL);
        if (mv < 2800u || mv > 4700u) return false;
        if (mvOut) *mvOut = mv;
        return true;
    }

    void putSigned(const char *key, int64_t val)
    {
        if (OSNumber *n = OSNumber::withNumber((uint64_t)val, 64)) {
            setProperty(key, n);
            n->release();
        }
    }

    void poll(void)
    {
        OdinAdspBatterySnapshot adsp = {};
        odin_adsp_get_battery(&adsp);

        putSigned("OdinAdspStage", adsp.stage);
        putSigned("OdinAdspErr", adsp.error);
        putSigned("OdinAdspSlave", adsp.slave_bits);
        putNum("OdinAdspReadyMs", adsp.ready_ms);
        putNum("OdinAdspKib", adsp.adsp_kib);
        putNum("OdinAdspGlinkUp", adsp.glink_up);
        putNum("OdinAdspPmicUp", adsp.pmic_up);
        putNum("OdinAdspRx", adsp.glink_rx);
        putNum("OdinAdspTx", adsp.glink_tx);
        putNum("OdinAdspCycles", adsp.poll_cycles);
        putNum("OdinAdspNotif", adsp.notifications);
        if (adsp.info[0]) setProperty("OdinAdspInfo", adsp.info);

        {
            OdinAudioSnapshot au = {};
            odin_audio_get_snapshot(&au);
            putSigned("OdinAudioStage", au.stage);
            putSigned("OdinAudioErr", au.error);
            putNum("OdinAudioAprUp", au.apr_up);
            putNum("OdinAudioQ6Core", au.q6core_ready);
            putNum("OdinAudioAfeUp", au.afe_up);
            putNum("OdinAudioAdmUp", au.adm_up);
            putSigned("OdinAudioCopp", au.copp_id);
            putNum("OdinAudioAsmUp", au.asm_up);
            putNum("OdinAudioAmpL", au.amp_l_ok);
            putNum("OdinAudioAmpR", au.amp_r_ok);
            putNum("OdinAudioAmpLId", au.amp_l_devid);
            putNum("OdinAudioAmpRId", au.amp_r_devid);
            putNum("OdinAudioAmpPwr", au.amp_powered);
            putNum("OdinAudioSmmu", au.smmu_ok);
            putSigned("OdinAudioSmmuCb", au.smmu_cb);
            putNum("OdinAudioPeriods", (uint32_t)au.periods_written);
            putNum("OdinAudioFrames", (uint32_t)au.frames_played);
            putNum("OdinAudioRingWr", (uint32_t)au.ring_writes);
            if (au.apr_ch_name[0]) setProperty("OdinAudioAprCh", au.apr_ch_name);
            if (au.glink_unknown[0]) setProperty("OdinGlinkUnknown", au.glink_unknown);
            if (au.info[0]) setProperty("OdinAudioInfo", au.info);
        }

        bool usbIn = false;
        bool chgActive = false;
        uint32_t pct = lastPct_;
        uint32_t reportMv = lastMv_;
        int ma = -450;
        int tempC100 = 3000;
        uint32_t cycles = 12u;
        uint32_t designMah = ODIN_BATT_DESIGN_MAH;
        uint32_t fullMah = ODIN_BATT_DESIGN_MAH;
        int timeRem = 120;

        if (adsp.batt_valid) {
            setProperty("OdinBatteryBackend", "SM8350 ADSP charger_pd (PM8350B + Dual SMB1396 120W)");
            int32_t cap100 = adsp.capacity_x100;
            if (cap100 < 0) cap100 = 0;
            if (cap100 > 10000) cap100 = 10000;
            pct = (cap100 == 0) ? 0u : (uint32_t)((cap100 + 50) / 100);
            if (pct > 100u) pct = 100u;
            lastPct_ = pct;

            uint32_t packMv = (adsp.batt_uv > 0) ? (uint32_t)(adsp.batt_uv / 1000) : lastMv_;
            reportMv = (packMv > 5500u) ? (packMv / 2u) : packMv;
            lastMv_ = reportMv;

            /* QTI current_now: negative=charging, positive=discharging -> iOS: positive=charging */
            ma = -(adsp.batt_ua / 1000);
            usbIn = (adsp.usb_online != 0);
            chgActive = (adsp.batt_status == 1) || (usbIn && ma > 50);
            if (adsp.batt_temp_c100 > -2000 && adsp.batt_temp_c100 < 9000) {
                tempC100 = adsp.batt_temp_c100;
            }
            if (adsp.cycle_count > 0) cycles = (uint32_t)adsp.cycle_count;
            if (adsp.full_design_uah > 500000) designMah = (uint32_t)(adsp.full_design_uah / 1000);
            if (adsp.full_uah > 500000) fullMah = (uint32_t)(adsp.full_uah / 1000);
            if (chgActive && adsp.ttf_sec > 0 && adsp.ttf_sec < 86400) {
                timeRem = adsp.ttf_sec / 60;
            } else if (!chgActive && adsp.tte_sec > 0 && adsp.tte_sec < 604800) {
                timeRem = adsp.tte_sec / 60;
            } else {
                timeRem = chgActive ? (int)((100u - pct) * 2u) : (int)(pct * 4u);
            }

            uint32_t usbMv = (adsp.usb_uv > 0) ? (uint32_t)(adsp.usb_uv / 1000) : 0u;
            uint32_t usbMa = (adsp.usb_ua > 0) ? (uint32_t)(adsp.usb_ua / 1000) : 0u;
            uint32_t usbMw = (usbMv > 0u && usbMa > 0u) ? (uint32_t)(((uint64_t)usbMv * usbMa) / 1000ULL) : 0u;
            uint32_t battMw = (ma > 0 && packMv > 0u) ? (uint32_t)(((uint64_t)packMv * (uint32_t)ma) / 1000ULL) : 0u;
            int32_t smbSum = (adsp.smb_master_iin_ma > 0 ? adsp.smb_master_iin_ma : 0) +
                             (adsp.smb_slave_iin_ma > 0 ? adsp.smb_slave_iin_ma : 0);
            uint32_t smbMw = (usbMv > 0u && smbSum > 0) ? (uint32_t)(((uint64_t)usbMv * (uint32_t)smbSum) / 1000ULL) : 0u;
            uint32_t chargeMw = usbMw;
            if (battMw > chargeMw) chargeMw = battMw;
            if (smbMw > chargeMw) chargeMw = smbMw;
            int32_t bqSum = (adsp.bq_bus_ma > 0 ? adsp.bq_bus_ma : 0) +
                            (adsp.bq_slave_bus_ma > 0 ? adsp.bq_slave_bus_ma : 0);
            uint32_t bqMv = (adsp.bq_bus_mv > 0) ? (uint32_t)adsp.bq_bus_mv : usbMv;
            uint32_t bqMw = (bqMv > 0 && bqSum > 0)
                ? (uint32_t)(((uint64_t)bqMv * (uint32_t)bqSum) / 1000ULL) : 0u;
            if (bqMw > chargeMw) chargeMw = bqMw;

            putNum("OdinBattPackMv", packMv);
            putSigned("OdinBattMa", ma);
            putSigned("OdinBattStatus", adsp.batt_status);
            putSigned("OdinBattTempC100", tempC100);
            putSigned("OdinFccMa", adsp.batt_fcc_ua / 1000);
            putSigned("OdinFccMaxMa", adsp.batt_fcc_max_ua / 1000);
            putNum("OdinUsbOnline", usbIn ? 1u : 0u);
            putNum("OdinUsbMv", usbMv);
            putNum("OdinUsbMa", usbMa);
            putSigned("OdinUsbIclMa", adsp.usb_icl_ua / 1000);
            putSigned("OdinUsbRealType", adsp.usb_real_type);
            putNum("OdinChargeMw", chargeMw);
            putNum("OdinBattRawPct", pct);
            putNum("OdinXmLayoutOk", adsp.xm_layout_ok);
            putNum("OdinXmRealTypeProp", adsp.xm_real_type_prop);
            putNum("OdinXmScanOk", adsp.xm_scan_ok_count);
            if (adsp.xm_scan_str[0]) setProperty("OdinXmScan", adsp.xm_scan_str);
            putSigned("OdinXmAuth", adsp.xm_authentic);
            putSigned("OdinXmCurState", adsp.xm_current_state);
            putNum("OdinXmSvid", (uint32_t)adsp.xm_adapter_svid);
            putNum("OdinXmAdapId", (uint32_t)adsp.xm_adapter_id);
            putSigned("OdinXmPdVerified", adsp.xm_pd_verified);
            putSigned("OdinXmFastChg", adsp.xm_fastchg_mode);
            putSigned("OdinXmApdoMax", adsp.xm_apdo_max);
            putSigned("OdinSmbMasterOn", adsp.smb_master_on);
            putSigned("OdinSmbMasterMa", adsp.smb_master_iin_ma);
            putSigned("OdinSmbSlaveOn", adsp.smb_slave_on);
            putSigned("OdinSmbSlaveMa", adsp.smb_slave_iin_ma);
            putNum("OdinPeakChargeMw", adsp.peak_charge_mw);
            putNum("OdinPeakUsbMv", adsp.peak_usb_mv);
            putNum("OdinPeakUsbMa", adsp.peak_usb_ma);
            putSigned("OdinPeakBattMa", adsp.peak_batt_ma);
            putSigned("OdinPeakRealType", adsp.peak_real_type);
            putNum("OdinPeakSvid", (uint32_t)adsp.peak_svid);
            putSigned("OdinPeakApdoMax", adsp.peak_apdo_max);
            putSigned("OdinPeakPdVerified", adsp.peak_pd_verified);
            putSigned("OdinPeakFastChg", adsp.peak_fastchg);
            if (adsp.peak_scan_str[0]) setProperty("OdinPeakScan", adsp.peak_scan_str);
            putNum("OdinUcsiVer", adsp.ucsi_version);
            putNum("OdinUcsiReady", adsp.ucsi_ready);
            putNum("OdinUcsiUorDone", adsp.ucsi_uor_done);
            putSigned("OdinUcsiUorRc", adsp.ucsi_uor_rc);
            putNum("OdinUcsiFlags", adsp.ucsi_conn_flags);
            putNum("OdinUcsiRdo", adsp.ucsi_rdo);
            putNum("OdinPeakRdo", adsp.peak_rdo);
            if (adsp.peak_pdo_count > 0u) {
                char pdobuf[128];
                size_t ppos = 0;
                pdobuf[0] = 0;
                for (unsigned pi = 0; pi < adsp.peak_pdo_count && pi < 7u; ++pi) {
                    int n = snprintf(pdobuf + ppos, sizeof(pdobuf) - ppos, "%s%08x",
                                     pi ? " " : "", adsp.peak_pdos[pi]);
                    if (n > 0) ppos += (size_t)n;
                }
                setProperty("OdinPeakPdos", pdobuf);
            }
            putNum("OdinMippsAuthOk", adsp.mipps_auth_ok);
            putNum("OdinMippsUvdmState", adsp.mipps_uvdm_state);
            putSigned("OdinBqBusMv", adsp.bq_bus_mv);
            putSigned("OdinBqBusMa", adsp.bq_bus_ma);
            putSigned("OdinBqSlaveMa", adsp.bq_slave_bus_ma);
            if (adsp.wall_log[0]) setProperty("OdinWallLog", adsp.wall_log);

            if (usbIn) {
                uint32_t watts = (adsp.xm_apdo_max > 0) ? (uint32_t)adsp.xm_apdo_max
                               : ((chargeMw >= 1000u) ? ((chargeMw + 500u) / 1000u) : 5u);
                if (OSDictionary *ad = OSDictionary::withCapacity(4)) {
                    if (OSNumber *n = OSNumber::withNumber(watts, 32)) { ad->setObject("Watts", n); n->release(); }
                    if (OSNumber *n = OSNumber::withNumber(usbMv ? usbMv : 5000u, 32)) { ad->setObject("AdapterVoltage", n); n->release(); }
                    if (OSNumber *n = OSNumber::withNumber(usbMa ? usbMa : 1000u, 32)) { ad->setObject("Current", n); n->release(); }
                    ad->setObject("IsWireless", kOSBooleanFalse);
                    setProperty("AdapterDetails", ad);
                    ad->release();
                }
            }
        } else {
            uint32_t mv = lastMv_;
            uint16_t raw = 0;
            bool v_ok = readVbatMv(&mv, &raw);
            vadcOk_ = v_ok;
            lastRawVbat_ = raw;
            if (v_ok) {
                lastMv_ = (pollCnt_ == 0u) ? mv : ((lastMv_ * 3u + mv + 2u) / 4u);
            }
            reportMv = lastMv_;

            uint8_t usbin_rt = 0, chgr_st = 0;
            bool u_ok = (usbinApid_ >= 0 && odin_spmi_read8_apid(usbinApid_, 0x10u, &usbin_rt) == 0);
            (void)(chgrApid_ >= 0 && odin_spmi_read8_apid(chgrApid_, 0x06u, &chgr_st) == 0);
            lastUsbin_ = usbin_rt;
            lastChgr_  = chgr_st;

            usbIn = (u_ok && (usbin_rt & 0x01u) != 0u) || (polaris_usb_is_host_configured() != 0);
            pct = v_ok ? odin_mv_to_pct(lastMv_) : lastPct_;
            lastPct_ = pct;
            chgActive = usbIn && (pct < 100u);
            ma = chgActive ? 1200 : -450;
            int tempDeci = polaris_cpufreq_get_temp_deci_c();
            if (tempDeci <= 0) tempDeci = 320;
            int battDeci = tempDeci > 280 ? (tempDeci - 80) : tempDeci;
            if (battDeci < 200) battDeci = 200;
            if (battDeci > 450) battDeci = 450;
            tempC100 = battDeci * 10;
            timeRem = chgActive ? (int)((100u - pct) * 2u) : (int)(pct * 4u);
        }

        /* Prevent iOS powerd from issuing RB_HALT (which panics Halt/Restart Timed Out
         * on SM8350) when booting/charging from 1% battery. Real percentage and net current
         * remain visible in OdinBattRawPct / OdinBattMa. */
        uint32_t uiPct = (pct < 2u) ? 2u : pct;
        uint32_t uiMv = (usbIn && reportMv < 3600u) ? 3600u : reportMv;
        int uiMa = ma;
        if (usbIn && uiMa <= 0) {
            int usbMaNow = (adsp.usb_ua > 0) ? (adsp.usb_ua / 1000) : 500;
            uiMa = (usbMaNow >= 500) ? usbMaNow : 500;
        }

        setBatteryInstalled(true);
        setExternalConnected(usbIn);
        setProperty("AppleRawExternalConnected", usbIn ? kOSBooleanTrue : kOSBooleanFalse);
        setProperty("FullyCharged", (pct >= 100u) ? kOSBooleanTrue : kOSBooleanFalse);
        setExternalChargeCapable(usbIn);
        setIsCharging(chgActive);
        setAtWarnLevel(!usbIn && pct <= 20u);
        setAtCriticalLevel(false);
        setCurrentCapacity(uiPct);
        setMaxCapacity(100u);
        setVoltage(uiMv);
        setAmperage(uiMa);
        setCycleCount(cycles);
        setTimeRemaining(timeRem);

        uint32_t capMah = (fullMah * uiPct + 50u) / 100u;
        putNum("DesignCapacity", designMah);
        putNum("NominalChargeCapacity", fullMah);
        putNum("AppleRawCurrentCapacity", capMah);
        putNum("AppleRawMaxCapacity", fullMah);
        putNum("InstantAmperage", (uint32_t)uiMa);
        putNum("Temperature", (uint64_t)(tempC100 > 0 ? tempC100 : 2500));

        if (OSDictionary *legacy = OSDictionary::withCapacity(6)) {
            const char *lkeys[] = {
                kIOBatteryCurrentChargeKey, kIOBatteryCapacityKey,
                kIOBatteryVoltageKey, kIOBatteryAmperageKey,
                kIOBatteryCycleCountKey, kIOBatteryFlagsKey
            };
            const uint32_t lvals[] = {
                capMah, fullMah, uiMv, (uint32_t)uiMa, cycles,
                (uint32_t)(kIOBatteryInstalled |
                           (usbIn ? kIOBatteryChargerConnect : 0u) |
                           (chgActive ? kIOBatteryCharge : 0u))
            };
            for (unsigned i = 0; i < 6u; ++i) {
                if (OSNumber *num = OSNumber::withNumber(lvals[i], 32)) {
                    legacy->setObject(lkeys[i], num);
                    num->release();
                }
            }
            setLegacyIOBatteryInfo(legacy);
            legacy->release();
        }
        updateStatus();

        if (pollCnt_ < 5u || (pollCnt_ % 12u) == 0u) {
            IOLog("ODIN_BATT: backend=%s soc=%u%% mv=%u ma=%d usb=%d chg=%d T=%d.%02dC adsp(st=%d err=%d pmic=%u)\n",
                  adsp.batt_valid ? "ADSP" : "VADC", pct, reportMv, ma,
                  usbIn ? 1 : 0, chgActive ? 1 : 0,
                  tempC100 / 100, (tempC100 >= 0 ? tempC100 : -tempC100) % 100,
                  adsp.stage, adsp.error, adsp.pmic_up);
        }
        pollCnt_++;
    }

    static void timerFired(OSObject *owner, IOTimerEventSource *sender)
    {
        auto *self = OSDynamicCast(OdinBatteryRuntime, owner);
        if (self && self->running_) {
            self->poll();
            if (self->running_) sender->setTimeoutMS(2500);
        }
    }

public:
    void dumpStatus(void)
    {
        IOLog("ODIN_BATT STAT: soc=%u%% mv=%u vadc_ok=%d raw=0x%04x apids(vadc=%d usbin=%d chgr=%d) usbin=0x%02x chgr=0x%02x polls=%u\n",
              lastPct_, lastMv_, vadcOk_ ? 1 : 0, lastRawVbat_, vadcApid_, usbinApid_, chgrApid_,
              lastUsbin_, lastChgr_, pollCnt_);
    }

    bool startBattery(void)
    {
        if (!IOPMPowerSource::init()) return false;
        IOService *plat = IOService::getPlatform();
        if (!plat || !attach(plat)) return false;
        if (!IOPMPowerSource::start(plat)) return false;

        if (odin_spmi_init()) {
            IOLockLock(gSpmiLock);
            (void)zk_find_apid(&gArb, ODIN_PPID_VADC, &vadcApid_);
            (void)zk_find_apid(&gArb, ODIN_PPID_USBIN, &usbinApid_);
            (void)zk_find_apid(&gArb, ODIN_PPID_CHGR, &chgrApid_);
            IOLockUnlock(gSpmiLock);
            if (vadcApid_ >= 0) {
                vadcCh_ = (volatile uint32_t *)ml_io_map(
                    ODIN_SPMI_CHNLS_PA + (vm_offset_t)vadcApid_ * 0x10000UL, 0x10000UL);
            }
        }
        setName("AppleSmartBattery");
        setProperty("OdinBatteryBackend", "SM8350 PMK8350-ADC7 + PM8350B");

        loop_ = IOWorkLoop::workLoop();
        timer_ = loop_ ? IOTimerEventSource::timerEventSource(this, &timerFired) : nullptr;
        if (!loop_ || !timer_ || loop_->addEventSource(timer_) != kIOReturnSuccess) {
            OSSafeReleaseNULL(timer_);
            OSSafeReleaseNULL(loop_);
            return false;
        }
        running_ = true;
        poll();
        timer_->setTimeoutMS(2500);
        registerService();
        IOLog("ODIN_BATT: registered IOPMPowerSource (vadc_apid=%d usbin_apid=%d chgr_apid=%d)\n",
              vadcApid_, usbinApid_, chgrApid_);
        return true;
    }
};

OSDefineMetaClassAndStructors(OdinBatteryRuntime, IOPMPowerSource);

static OdinBatteryRuntime *gOdinBatt = nullptr;
static bool gTier1Started = false;

extern "C" void odin_tier1_start(void)
{
    if (gTier1Started) return;
    gTier1Started = true;

    /* 1. PMK8350 RTC read + boot calendar sync */
    odin_rtc_init_boot();

    /* 2. SM8350 DSI0 backlight probe + DPU 7.0 zero-copy & 120Hz switch */
    if (!gDsiLock) gDsiLock = IOLockAlloc();
    if (gDsiLock) {
        IOLockLock(gDsiLock);
        (void)odin_dsi_init_locked();
        IOLockUnlock(gDsiLock);
    }
    odin_disp_init();

    /* 3. MIX 4 AW8697 haptics probe (deferred safe probe) */
    if (!gHapticLock) gHapticLock = IOLockAlloc();
    if (gHapticLock) {
        IOLockLock(gHapticLock);
        (void)odin_haptics_init_locked();
        IOLockUnlock(gHapticLock);
    }

    /* 4. PM8350B / PMK8350 real battery IOPMPowerSource */
    gOdinBatt = new OdinBatteryRuntime;
    if (gOdinBatt && !gOdinBatt->startBattery()) {
        gOdinBatt->release();
        gOdinBatt = nullptr;
    }

    /* 5. SM8350 ADSP PIL + PMIC GLINK (PMIC_RTR_ADSP_APPS) + Xiaomi 120W charger_pd */
    odin_adsp_charger_start();
}

extern "C" void odin_tier1_dump_status(void)
{
    uint32_t rtc = 0;
    int rtc_rc = sweet_rtc_seconds(&rtc);
    IOLog("ODIN_TIER1: rtc=%u(rc=%d,sync=%d) bl(ready=%d,on=%d,lvl=%u,ok=%u,err=%u,f=%u/%x/%x) haptic(ready=%d,st=%u,id=0x%02x,fw=0x%x,clk=%x/%x/%x,hv=%d,cnt=%u)\n",
          rtc, rtc_rc, gRtcSynced ? 1 : 0,
          gDsiReady ? 1 : 0, gPanelOn ? 1 : 0, gLastBlLevel, gDsiTxOk, gDsiTxErr, gDsiFailStep, gDsiFailSt0, gDsiFailIntr,
          gHapticReady ? 1 : 0, gHapStage, gHapticChipId, gHapFw, gHapClkM, gHapClkS, gHapClk6, gHvHapApid, gHapticBuzzCnt);
    if (gOdinBatt) gOdinBatt->dumpStatus();
}
