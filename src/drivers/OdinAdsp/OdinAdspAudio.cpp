/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Xiaomi MIX 4 (SM8350 / odin) Stereo Speaker Audio Driver:
 *   - Dual Cirrus Logic CS35L41 smart amplifiers on QUPv3 SE8 I2C (0x00A80000 @ 0x40 & 0x42)
 *   - SM8350 TLMM Tertiary MI2S (mi2s2: GPIO 120/121/122 func 1, GPIO 124 func 3)
 *   - SM8350 apps-smmu@15000000 Stage-1 3-level mapping for msm-audio-ion (SID 0x1801)
 *   - Qualcomm ADSP APR v2 (Q6Core + Q6AFE Tertiary MI2S + Q6ADM + Q6ASM 48 kHz stereo PCM)
 *     sharing OdinAdspCharger's live APPS<->ADSP GLINK transport
 *   - Lockless 65536-frame kernel PCM ring fed by /dev/hakios-audio (iOS mediaserverd)
 *     + integer Q15 stereo C5/E5 startup/test chime
 *
 * Boot arguments:
 *   odin-audio=0      Disable MIX 4 audio bring-up
 *   odin-chime=0      Disable 450 ms startup test chime
 *   odin-i2s-sd=1     Override Tertiary MI2S SD line mode (1=SD0, 2=SD1 default)
 */

#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/clock.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <stdarg.h>
#include <string.h>

extern "C" {
#include "OdinAdspAudio.h"
}

namespace {

/* ---- SM8350 / MIX 4 Hardware Addresses (verified from live-fdt.dtb & Linux mainline) ---- */
constexpr uint64_t kGccPa             = 0x00100000ULL;
constexpr uint64_t kTlmmPa            = 0x0F100000ULL;
constexpr uint64_t kQup1Se0Pa         = 0x00A80000ULL; /* i2c@a80000 = QUPv3 Wrap 1 SE0 (qup8) */
constexpr uint64_t kAppsSmmuPa        = 0x15000000ULL;
constexpr uint64_t kAppsSmmuSize      = 0x00100000ULL;

constexpr uint32_t kGpioSpkSw         = 35u;  /* spksw-gpios (active high) */
constexpr uint32_t kGpioI2c8Sda       = 36u;  /* func 1 = qup8 */
constexpr uint32_t kGpioI2c8Scl       = 37u;  /* func 1 = qup8 */
constexpr uint32_t kGpioCsReset       = 78u;  /* CS35L41 shared reset-gpios (active low) */
constexpr uint32_t kGpioMi2s2Sck      = 120u; /* func 1 = mi2s2_sck */
constexpr uint32_t kGpioMi2s2Data0    = 121u; /* func 1 = mi2s2_data0 */
constexpr uint32_t kGpioMi2s2Ws       = 122u; /* func 1 = mi2s2_ws */
constexpr uint32_t kGpioMi2s2Data1    = 124u; /* func 3 = mi2s2_data1 */

constexpr uint8_t  kCsAddrLeft        = 0x40u; /* Top / Left / RCV */
constexpr uint8_t  kCsAddrRight       = 0x42u; /* Bottom / Right / SPK */

/* QUPv3 GENI I2C register offsets (proven in OdinTier1Runtime.cpp) */
constexpr uint32_t kSeForceDefault    = 0x020u;
constexpr uint32_t kSeOutputCtrl      = 0x024u;
constexpr uint32_t kSeCgcCtrl         = 0x028u;
constexpr uint32_t kSeStatus          = 0x040u;
constexpr uint32_t kSeSerMClkCfg      = 0x048u;
constexpr uint32_t kSeFifoDisable     = 0x064u;
constexpr uint32_t kSeFwRevision      = 0x068u;
constexpr uint32_t kSeClkSel          = 0x07Cu;
constexpr uint32_t kSeByteGran        = 0x254u;
constexpr uint32_t kSeDmaModeEn       = 0x258u;
constexpr uint32_t kSeTxPackCfg0      = 0x260u;
constexpr uint32_t kSeTxPackCfg1      = 0x264u;
constexpr uint32_t kSeI2cTxLen        = 0x26Cu;
constexpr uint32_t kSeI2cRxLen        = 0x270u;
constexpr uint32_t kSeI2cSclCnt       = 0x278u;
constexpr uint32_t kSeRxPackCfg0      = 0x284u;
constexpr uint32_t kSeRxPackCfg1      = 0x288u;
constexpr uint32_t kSeMCmd0           = 0x600u;
constexpr uint32_t kSeMCmdCtrl        = 0x604u;
constexpr uint32_t kSeMIrqStatus      = 0x610u;
constexpr uint32_t kSeMIrqEn          = 0x614u;
constexpr uint32_t kSeMIrqClear       = 0x618u;
constexpr uint32_t kSeSIrqEn          = 0x644u;
constexpr uint32_t kSeSIrqClear       = 0x648u;
constexpr uint32_t kSeTxFifo          = 0x700u;
constexpr uint32_t kSeRxFifo          = 0x780u;
constexpr uint32_t kSeTxFifoStat      = 0x800u;
constexpr uint32_t kSeRxFifoStat      = 0x804u;
constexpr uint32_t kSeTxWm            = 0x80Cu;
constexpr uint32_t kSeRxWm            = 0x810u;
constexpr uint32_t kSeRxRfrWm         = 0x814u;
constexpr uint32_t kSeGsiEventEn      = 0xE18u;
constexpr uint32_t kSeIrqEn           = 0xE1Cu;
constexpr uint32_t kSeHwRx            = 0xE28u;
constexpr uint32_t kSeDmaGeneral      = 0xE30u;

constexpr uint32_t kGeniDone          = (1u << 0);
constexpr uint32_t kGeniErrors        = (0x0eu | (1u << 9) | (1u << 10) | (1u << 12) |
                                         (1u << 13) | (3u << 24) | (3u << 28));
constexpr uint32_t kGeniEvents        = (kGeniDone | kGeniErrors | (1u << 5) |
                                         (1u << 26) | (1u << 27) | (1u << 30));

/* Cirrus Logic CS35L41 registers (verified from mainline include/sound/cs35l41.h) */
constexpr uint32_t kCsDevId           = 0x00000000u;
constexpr uint32_t kCsRevId           = 0x00000004u;
constexpr uint32_t kCsSftReset        = 0x00000020u;
constexpr uint32_t kCsTestKeyCtl      = 0x00000040u;
constexpr uint32_t kCsPwrCtrl1        = 0x00002014u;
constexpr uint32_t kCsPwrCtrl2        = 0x00002018u;
constexpr uint32_t kCsPwrCtrl3        = 0x0000201Cu;
constexpr uint32_t kCsPllClkCtrl      = 0x00002C04u;
constexpr uint32_t kCsGlobalClkCtrl   = 0x00002C0Cu;
constexpr uint32_t kCsTstFsMon0       = 0x00002D10u;
constexpr uint32_t kCsBstPeakCur      = 0x00003808u;
constexpr uint32_t kCsBstCoeff        = 0x00003810u;
constexpr uint32_t kCsBstSlopeLbst    = 0x00003814u;
constexpr uint32_t kCsBstDcmCtrl      = 0x0000381Cu;
constexpr uint32_t kCsVimonResync     = 0x00004100u;
constexpr uint32_t kCsVpvbstFsSel     = 0x00004400u;
constexpr uint32_t kCsSpEnables       = 0x00004800u;
constexpr uint32_t kCsSpFormat        = 0x00004808u;
constexpr uint32_t kCsSpHizCtrl       = 0x0000480Cu;
constexpr uint32_t kCsSpFrameRxSlot   = 0x00004820u;
constexpr uint32_t kCsSpRxWl          = 0x00004840u;
constexpr uint32_t kCsDacPcm1Src      = 0x00004C00u;
constexpr uint32_t kCsAspTx3Src       = 0x00004C28u;
constexpr uint32_t kCsAspTx4Src       = 0x00004C2Cu;
constexpr uint32_t kCsAmpDigVolCtrl   = 0x00006000u;
constexpr uint32_t kCsAmpGainCtrl     = 0x00006C04u;
constexpr uint32_t kCsIrq1Status1     = 0x00010010u;
constexpr uint32_t kCsIrq1Status4     = 0x0001001Cu;
constexpr uint32_t kCsDsp1CcmCtrl     = 0x02BC1000u;
constexpr uint32_t kCsDsp1XmAccel     = 0x02BC2020u;
constexpr uint32_t kCsDsp1YmAccel     = 0x02BC20E0u;

/* Audio PCM & DMA geometry (48 kHz stereo S16_LE, 8 x 10 ms periods = 80 ms HW ring) */
constexpr uint32_t kAudioRate         = 48000u;
constexpr uint32_t kAudioChannels     = 2u;
constexpr uint32_t kAudioFrameBytes   = 4u;
constexpr uint32_t kDmaPeriods        = 8u;
constexpr uint32_t kDmaPeriodAlloc    = 4096u;
constexpr uint32_t kDmaTotalBytes     = kDmaPeriods * kDmaPeriodAlloc; /* 32768 B */
constexpr uint32_t kPeriodFrames      = 480u;                          /* 10 ms @ 48 kHz (matches HotAudio 512f cadence) */
constexpr uint32_t kPeriodBytes       = kPeriodFrames * kAudioFrameBytes; /* 1920 B */
constexpr uint32_t kPrimeFrames       = 2880u;                         /* 60 ms jitter cushion */
constexpr uint32_t kAudioIova         = 0x10000000u;
constexpr uint32_t kAudioIovaHigh     = 0x00000001u; /* SID 0x1801 */
constexpr uint32_t kAudioSmmuSid      = 0x1801u;

/* Kernel PCM ring fed by /dev/hakios-audio */
constexpr uint32_t kRingFrames        = 65536u; /* ~1.36 s @ 48 kHz (power of 2) */
constexpr uint32_t kRingMask          = kRingFrames - 1u;

/* APR v2 protocol constants (verified from adsp_q6.c & mainline Linux q6afe.h) */
constexpr uint32_t kAprHdrSize        = 20u;
constexpr uint16_t kAprHdrFieldCmd    = 0x0250u;
constexpr uint8_t  kAprDomainAdsp     = 4u;
constexpr uint8_t  kAprDomainApps     = 5u;

constexpr uint8_t  kAprSvcCore        = 0x03u;
constexpr uint8_t  kAprSvcAfe         = 0x04u;
constexpr uint8_t  kAprSvcAsm         = 0x07u;
constexpr uint8_t  kAprSvcAdm         = 0x08u;

constexpr uint32_t kAprBasicRsp       = 0x000110E8u;
constexpr uint32_t kAvcsGetState      = 0x0001290Cu;
constexpr uint32_t kAvcsGetStateRsp   = 0x0001290Du;

constexpr uint16_t kAfePortTertMi2sRx = 0x1004u; /* AFE_PORT_ID_TERTIARY_MI2S_RX */
constexpr uint32_t kAfeClkTerMi2sIbit = 0x0104u; /* Q6AFE_LPASS_CLK_ID_TER_MI2S_IBIT */
constexpr uint32_t kAfeCmdDevStart    = 0x000100E5u;
constexpr uint32_t kAfeCmdDevStop     = 0x000100E6u;
constexpr uint32_t kAfeCmdSetParamV2  = 0x000100EFu;
constexpr uint32_t kAfeSvcSetParam    = 0x000100F3u;
constexpr uint32_t kAfeModAudioDev    = 0x0001020Cu;
constexpr uint32_t kAfeParamI2sCfg    = 0x0001020Du;
constexpr uint32_t kAfeParamClkLegacy = 0x00010238u;
constexpr uint32_t kAfeModClkSet      = 0x0001028Fu;
constexpr uint32_t kAfeParamClkSet    = 0x00010290u;

constexpr uint32_t kAdmCmdMapRoutings = 0x00010325u;
constexpr uint32_t kAdmCmdDevOpenV5   = 0x00010326u;
constexpr uint32_t kAdmRspDevOpenV5   = 0x00010329u;
constexpr uint32_t kAdmTopoNone       = 0x00010312u;
constexpr uint32_t kAdmTopoDefault    = 0x00010314u;

constexpr uint16_t kAsmSessionId      = 1u;
constexpr uint16_t kAsmStreamId       = 1u;
constexpr uint16_t kAsmPortId         = (kAsmSessionId << 8) | kAsmStreamId;
constexpr uint32_t kAsmCmdMapMem      = 0x00010D92u;
constexpr uint32_t kAsmRspMapMem      = 0x00010D93u;
constexpr uint32_t kAsmCmdFmtUpdateV2 = 0x00010D98u;
constexpr uint32_t kAsmEvtWriteDoneV2 = 0x00010D99u;
constexpr uint32_t kAsmCmdRunV2       = 0x00010DAAu;
constexpr uint32_t kAsmCmdWriteV2     = 0x00010DABu;
constexpr uint32_t kAsmCmdOpenWriteV3 = 0x00010DB3u;
constexpr uint32_t kAsmTopoDefault    = 0x00010BE4u;
constexpr uint32_t kAsmFmtPcmV2       = 0x00010DA5u;
constexpr uint32_t kAsmFmtPcmV4       = 0x0001320Cu;
constexpr uint32_t kWriteTokenFlag    = 0x80000000u;

struct __attribute__((packed)) AprHdr {
    uint16_t hdr_field;
    uint16_t pkt_size;
    uint8_t  src_svc;
    uint8_t  src_domain;
    uint16_t src_port;
    uint8_t  dest_svc;
    uint8_t  dest_domain;
    uint16_t dest_port;
    uint32_t token;
    uint32_t opcode;
};

/* Stages */
enum AudioStage {
    kAuIdle         = 0,
    kAuWaitApr      = 1,
    kAuHwInit       = 2,
    kAuWaitQ6Core   = 3,
    kAuAfeClk       = 4,
    kAuAfeStop      = 5,
    kAuAfeCfg       = 6,
    kAuAfeStart     = 7,
    kAuAmpPowerOn   = 8,
    kAuAsmMap       = 9,
    kAuAsmOpen      = 10,
    kAuAdmOpen      = 11,
    kAuAdmRoute     = 12,
    kAuAsmFmt       = 13,
    kAuAsmRun       = 14,
    kAuStreaming    = 15,
    kAuError        = -1,
};

struct Window {
    IOMemoryMap *map;
    volatile uint8_t *va;
};

static bool mapWindow(Window &w, uint64_t base, uint64_t size, IOOptionBits cache = kIOMapInhibitCache) {
    if (w.va) return true;
    IODeviceMemory *mem = IODeviceMemory::withRange(base, size);
    w.map = mem ? mem->map(kIOMapAnywhere | cache) : nullptr;
    if (mem) mem->release();
    w.va = w.map ? reinterpret_cast<volatile uint8_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}

static inline uint32_t rd32(const Window &w, uint64_t off) {
    uint32_t v = *reinterpret_cast<volatile uint32_t *>(w.va + off);
    __asm__ volatile("dmb oshld" ::: "memory");
    return v;
}

static inline void wr32(const Window &w, uint64_t off, uint32_t v) {
    __asm__ volatile("dmb oshst" ::: "memory");
    *reinterpret_cast<volatile uint32_t *>(w.va + off) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

static uint64_t nowMs() {
    uint64_t abs = 0, ns = 0;
    clock_get_uptime(&abs);
    absolutetime_to_nanoseconds(abs, &ns);
    return ns / 1000000ULL;
}

/* ---- Global State ---- */
static IOLock *gAudioLock = nullptr;
static OdinAudioSnapshot gAuSnap = {};
static uint32_t gEnableAudio = 1u;
static uint32_t gEnableChime = 1u;
static uint32_t gI2sSdMode   = 2u; /* 2 = SD1 (mi2s2_data1 = GPIO 124 = tert_tdm_dout) */

static QcomGlink        *gGlink = nullptr;
static QcomGlinkChannel *gAprAudioCh = nullptr;
static QcomGlinkChannel *gAprApps2Ch = nullptr;
static QcomGlinkChannel *gActiveAprCh = nullptr;
static uint8_t          *gAprAudioStore = nullptr;
static uint8_t          *gAprApps2Store = nullptr;

static Window gWinGcc = {};
static Window gWinSe8 = {};
static Window gWinSmmu = {};

static IOBufferMemoryDescriptor *gDmaDesc = nullptr;
static uint8_t *gDmaVa = nullptr;
static uint64_t gDmaPa = 0;

static int16_t *gRingPcm = nullptr;
static volatile uint32_t gRingWrite = 0;
static volatile uint32_t gRingRead  = 0;
static volatile uint32_t gVolQ16    = 65536u;
static volatile uint32_t gVolBelow8 = 48u; /* -6 dB comfortable default */
static volatile uint32_t gMuted     = 0u;
static volatile uint32_t gVolDirty  = 0u;

static volatile uint32_t gChimeFramesLeft  = 0;
static volatile uint32_t gChimeFramesTotal = 0;
static uint32_t gChimePhaseL = 0;
static uint32_t gChimePhaseR = 0;

static int32_t  gStage = kAuIdle;
static uint64_t gStageDeadlineMs = 0;
static uint32_t gNextToken = 1u;
static bool     gCmdInFlight = false;
static uint32_t gCmdWantToken = 0;
static uint32_t gCmdExpectOp = 0;
static bool     gCmdDone = false;
static uint32_t gCmdRspOp = 0;
static uint32_t gCmdBasicStatus = 0;
static uint32_t gCmdWords[8] = {};
static bool     gUsePcmV4 = true;
static bool     gUseAdmDefault = true;
static bool     gUseLegacyClk = false;
static uint8_t  gPeriodReady[kDmaPeriods] = {};
static uint32_t gNextSubmitIdx = 0u;
static bool     gHwDone = false;
static bool     gAmpLFound = false;
static bool     gAmpRFound = false;
static bool     gAmpPowered = false;
static uint32_t gQ6CoreRetries = 0;

/* Quarter-wave Q15 sine lookup table (64 entries for 0..90 deg -> 256-entry full wave) */
static const int16_t kSinQ15[65] = {
        0,   804,  1608,  2410,  3212,  4011,  4808,  5602,
     6393,  7179,  7962,  8739,  9512, 10278, 11039, 11793,
    12539, 13279, 14010, 14732, 15446, 16151, 16846, 17530,
    18204, 18868, 19519, 20159, 20787, 21403, 22005, 22594,
    23170, 23731, 24279, 24811, 25329, 25832, 26319, 26790,
    27245, 27683, 28105, 28510, 28898, 29268, 29621, 29956,
    30273, 30571, 30852, 31113, 31356, 31580, 31785, 31971,
    32137, 32285, 32412, 32521, 32609, 32678, 32728, 32757,
    32767
};

static int16_t fastSinQ15(uint32_t phase24) {
    uint32_t idx = (phase24 >> 16) & 0xFFu;
    if (idx < 64u)  return  kSinQ15[idx];
    if (idx < 128u) return  kSinQ15[128u - idx];
    if (idx < 192u) return -kSinQ15[idx - 128u];
    return -kSinQ15[256u - idx];
}

/* Linear gain Q16 table for 0..48 dB attenuation (1 dB per step) */
static const uint32_t kDbAttenQ16[49] = {
    65536, 58409, 52057, 46396, 41350, 36854, 32846, 29274,
    26090, 23253, 20724, 18471, 16462, 14672, 13076, 11654,
    10387,  9257,  8250,  7353,  6554,  5841,  5206,  4640,
     4135,  3685,  3285,  2927,  2609,  2325,  2072,  1847,
     1646,  1467,  1308,  1165,  1039,   926,   825,   735,
      655,   584,   521,   464,   414,   369,   328,   293,
      261
};

static void setAuInfo(const char *fmt, ...) {
    char tmp[96];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(tmp, sizeof(tmp), fmt, ap);
    va_end(ap);
    if (gAudioLock) IOLockLock(gAudioLock);
    strlcpy(gAuSnap.info, tmp, sizeof(gAuSnap.info));
    if (gAudioLock) IOLockUnlock(gAudioLock);
    IOLog("ODIN_AUDIO: %s\n", tmp);
}

static void setAuStage(int32_t st, int32_t err = 0) {
    gStage = st;
    if (gAudioLock) IOLockLock(gAudioLock);
    gAuSnap.stage = st;
    if (err != 0) gAuSnap.error = err;
    if (gAudioLock) IOLockUnlock(gAudioLock);
}

/* ============================================================================
 * 1. SM8350 QUPv3 SE8 GENI I2C (0x00A80000) + Dual Cirrus Logic CS35L41
 * ============================================================================ */

static void se8Abort() {
    wr32(gWinSe8, kSeMCmdCtrl, 2u); /* ABORT */
    for (unsigned i = 0; i < 5000u; ++i) {
        uint32_t st = rd32(gWinSe8, kSeMIrqStatus);
        if (st & (1u << 5)) { wr32(gWinSe8, kSeMIrqClear, st); break; }
        IODelay(1);
    }
    wr32(gWinSe8, kSeMIrqClear, 0xFFFFFFFFu);
}

static bool se8I2cMsg(uint8_t addr7, const uint8_t *tx, unsigned nt,
                      uint8_t *rx, unsigned nr, bool stretch) {
    if (!gWinSe8.va) return false;
    bool isRd = (nr > 0u);
    wr32(gWinSe8, kSeMIrqClear, 0xFFFFFFFFu);
    if (isRd) {
        wr32(gWinSe8, kSeI2cRxLen, nr);
    } else {
        wr32(gWinSe8, kSeI2cTxLen, nt);
    }
    uint32_t cmd = ((isRd ? 2u : 1u) << 27) | ((uint32_t)(addr7 & 0x7Fu) << 9) |
                   (stretch ? (1u << 2) : 0u);
    wr32(gWinSe8, kSeMCmd0, cmd);

    unsigned sent = 0u, got = 0u;
    if (!isRd) {
        while (sent < nt) {
            uint32_t w = 0;
            for (unsigned b = 0; b < 4u && sent < nt; ++b)
                w |= (uint32_t)tx[sent++] << (8u * b);
            wr32(gWinSe8, kSeTxFifo, w);
        }
    }

    for (unsigned t = 0; t < 25000u; ++t) {
        uint32_t st = rd32(gWinSe8, kSeMIrqStatus);
        if (st == 0u) { IODelay(1); continue; }
        if (isRd && (st & ((1u << 26) | (1u << 27)))) {
            uint32_t cnt = rd32(gWinSe8, kSeRxFifoStat) & 0xFFFFFFu;
            while (cnt-- > 0u && got < nr) {
                uint32_t w = rd32(gWinSe8, kSeRxFifo);
                for (unsigned b = 0; b < 4u && got < nr; ++b)
                    rx[got++] = (uint8_t)((w >> (8u * b)) & 0xFFu);
            }
        }
        wr32(gWinSe8, kSeMIrqClear, st);
        if (st & kGeniErrors) {
            se8Abort();
            return false;
        }
        if (st & kGeniDone) {
            if (isRd && got < nr) {
                uint32_t cnt = rd32(gWinSe8, kSeRxFifoStat) & 0xFFFFFFu;
                while (cnt-- > 0u && got < nr) {
                    uint32_t w = rd32(gWinSe8, kSeRxFifo);
                    for (unsigned b = 0; b < 4u && got < nr; ++b)
                        rx[got++] = (uint8_t)((w >> (8u * b)) & 0xFFu);
                }
            }
            return isRd ? (got == nr) : true;
        }
    }
    se8Abort();
    return false;
}

static bool csWr32(uint8_t addr7, uint32_t reg, uint32_t val) {
    uint8_t buf[8] = {
        (uint8_t)(reg >> 24), (uint8_t)(reg >> 16), (uint8_t)(reg >> 8), (uint8_t)reg,
        (uint8_t)(val >> 24), (uint8_t)(val >> 16), (uint8_t)(val >> 8), (uint8_t)val
    };
    return se8I2cMsg(addr7, buf, 8u, nullptr, 0u, false);
}

static bool csRd32(uint8_t addr7, uint32_t reg, uint32_t *val) {
    uint8_t tx[4] = {
        (uint8_t)(reg >> 24), (uint8_t)(reg >> 16), (uint8_t)(reg >> 8), (uint8_t)reg
    };
    uint8_t rx[4] = {};
    if (!se8I2cMsg(addr7, tx, 4u, nullptr, 0u, true)) return false;
    if (!se8I2cMsg(addr7, nullptr, 0u, rx, 4u, false)) return false;
    *val = ((uint32_t)rx[0] << 24) | ((uint32_t)rx[1] << 16) |
           ((uint32_t)rx[2] << 8) | (uint32_t)rx[3];
    return true;
}

static bool csRmw32(uint8_t addr7, uint32_t reg, uint32_t mask, uint32_t val) {
    uint32_t cur = 0;
    if (!csRd32(addr7, reg, &cur)) return false;
    return csWr32(addr7, reg, (cur & ~mask) | (val & mask));
}

static void tlmmCfg(uint32_t gpio, uint32_t cfgVal) {
    Window w = {};
    if (mapWindow(w, kTlmmPa + (uint64_t)gpio * 0x1000ULL, 0x1000ULL)) {
        wr32(w, 0x0u, cfgVal);
        w.map->release();
    }
}

static void tlmmDrive(uint32_t gpio, bool high) {
    Window w = {};
    if (mapWindow(w, kTlmmPa + (uint64_t)gpio * 0x1000ULL, 0x1000ULL)) {
        wr32(w, 0x4u, high ? (1u << 1) : 0u);
        wr32(w, 0x0u, (1u << 9) | 3u); /* OE=1, pull-up, func 0 */
        wr32(w, 0x4u, high ? (1u << 1) : 0u);
        w.map->release();
    }
}

static bool se8InitClocksAndBus() {
    if (!mapWindow(gWinGcc, kGccPa, 0x100000ULL)) return false;

    /* 1. Enable GCC QUPv3 Wrap 1 SE0 clocks (gcc-sm8350.c verified):
     *    RCGR = 0x18010 (19.2 MHz XO default), enable_reg = 0x52008 bits 18..22 */
    constexpr uint32_t kRcgS0   = 0x18010u;
    constexpr uint32_t kCbcrMAh = 0x18004u;
    constexpr uint32_t kCbcrSAh = 0x18008u;
    constexpr uint32_t kCbcrS0  = 0x1800Cu;

    if ((rd32(gWinGcc, kRcgS0 + 0x14u) & 1u) == 0u) {
        uint32_t cfg = (rd32(gWinGcc, kRcgS0 + 0x4u) & ~(0x371Fu | (1u << 20))) | 1u;
        wr32(gWinGcc, kRcgS0 + 0x4u, cfg);
        wr32(gWinGcc, kRcgS0 + 0x0u, rd32(gWinGcc, kRcgS0 + 0x0u) | 1u);
        for (int i = 0; i < 500 && (rd32(gWinGcc, kRcgS0 + 0x0u) & 1u); ++i) IODelay(1);
    }

    wr32(gWinGcc, 0x52008u, rd32(gWinGcc, 0x52008u) |
         (1u << 18) | (1u << 19) | (1u << 20) | (1u << 21) | (1u << 22));
    wr32(gWinGcc, kCbcrMAh, rd32(gWinGcc, kCbcrMAh) | 1u);
    wr32(gWinGcc, kCbcrSAh, rd32(gWinGcc, kCbcrSAh) | 1u);
    wr32(gWinGcc, kCbcrS0,  rd32(gWinGcc, kCbcrS0)  | 1u);

    const uint32_t brs[3] = { kCbcrMAh, kCbcrSAh, kCbcrS0 };
    for (unsigned b = 0; b < 3u; ++b) {
        uint32_t v = rd32(gWinGcc, brs[b]);
        for (int i = 0; i < 5000 && (v & (1u << 31)) && !(v & 2u); ++i) {
            IODelay(1);
            v = rd32(gWinGcc, brs[b]);
        }
        if ((v & (1u << 31)) && !(v & 2u)) {
            IOLog("ODIN_AUDIO: QUP1 SE0 clock halted br[%u]=0x%x\n", b, v);
            return false;
        }
    }

    /* 2. Configure TLMM GPIO 36/37 (func 1 = qup8, pull-up, 2mA),
     *    GPIO 35 (spksw-gpios HIGH), GPIO 78 (CS35L41 shared reset LOW->HIGH) */
    tlmmCfg(kGpioI2c8Sda, (1u << 2) | 3u);
    tlmmCfg(kGpioI2c8Scl, (1u << 2) | 3u);
    tlmmDrive(kGpioSpkSw, true);
    tlmmDrive(kGpioCsReset, false);
    IOSleep(4);
    tlmmDrive(kGpioCsReset, true);
    IOSleep(12);

    /* 3. Map QUP1 SE0 (0x00A80000) & init GENI I2C FIFO at 400 kHz */
    if (!mapWindow(gWinSe8, kQup1Se0Pa, 0x4000ULL)) return false;
    uint32_t fw = rd32(gWinSe8, kSeFwRevision);
    uint32_t proto = (fw >> 8) & 0xFFu;
    if (proto != 3u || (rd32(gWinSe8, kSeFifoDisable) & 1u)) {
        IOLog("ODIN_AUDIO: SE8 fw=0x%x proto=%u fifo_dis=0x%x\n",
              fw, proto, rd32(gWinSe8, kSeFifoDisable));
        return false;
    }

    wr32(gWinSe8, kSeGsiEventEn, 0u);
    wr32(gWinSe8, kSeIrqEn, 0u);
    wr32(gWinSe8, kSeSIrqEn, 0u);
    wr32(gWinSe8, kSeMIrqClear, 0xFFFFFFFFu);
    wr32(gWinSe8, kSeSIrqClear, 0xFFFFFFFFu);
    wr32(gWinSe8, kSeDmaModeEn, 0u);
    wr32(gWinSe8, kSeCgcCtrl, rd32(gWinSe8, kSeCgcCtrl) | 0x7Fu);
    wr32(gWinSe8, kSeDmaGeneral, rd32(gWinSe8, kSeDmaGeneral) | 0x0Fu);
    wr32(gWinSe8, kSeOutputCtrl, 0x7Fu);
    wr32(gWinSe8, kSeForceDefault, 1u);
    wr32(gWinSe8, kSeClkSel, 0u);
    /* 400 kHz Fast Mode (19.2 MHz / 2 = 9.6 MHz; t_high=5, t_low=12, t_cycle=24) */
    wr32(gWinSe8, kSeSerMClkCfg, (2u << 4) | 1u);
    wr32(gWinSe8, kSeI2cSclCnt, (5u << 20) | (12u << 10) | 24u);
    wr32(gWinSe8, kSeByteGran, 0u);
    wr32(gWinSe8, kSeTxPackCfg0, 0x0007F8FEu);
    wr32(gWinSe8, kSeTxPackCfg1, 0x000FFEFEu);
    wr32(gWinSe8, kSeRxPackCfg0, 0x0007F8FEu);
    wr32(gWinSe8, kSeRxPackCfg1, 0x000FFEFEu);
    wr32(gWinSe8, kSeTxWm, 1u);
    wr32(gWinSe8, kSeRxWm, 0u);
    uint32_t rxDepth = (rd32(gWinSe8, kSeHwRx) >> 16) & 0x3Fu;
    wr32(gWinSe8, kSeRxRfrWm, rxDepth > 1u ? (rxDepth - 1u) : 1u);
    wr32(gWinSe8, kSeMIrqEn, kGeniEvents);
    return true;
}

static bool cs35l41InitOne(uint8_t addr7, bool isRight, uint32_t *outDevId, uint32_t *outRevId) {
    uint32_t devid = 0, revid = 0;

    /* Probe DEVID first (retry at 100 kHz if 400 kHz NACKs) */
    if (!csRd32(addr7, kCsDevId, &devid)) {
        /* Fallback to 100 kHz Standard Mode (19.2 MHz / 7; t_high=10, t_low=12, t_cycle=26) */
        wr32(gWinSe8, kSeSerMClkCfg, (7u << 4) | 1u);
        wr32(gWinSe8, kSeI2cSclCnt, (10u << 20) | (12u << 10) | 26u);
        if (!csRd32(addr7, kCsDevId, &devid)) {
            return false;
        }
    }

    /* Software reset + wait OTP_BOOT_DONE (IRQ1_STATUS4 bit 1) */
    (void)csWr32(addr7, kCsSftReset, 0x5A000000u);
    IOSleep(3);
    for (int i = 0; i < 50; ++i) {
        uint32_t st4 = 0;
        if (csRd32(addr7, kCsIrq1Status4, &st4) && (st4 & 0x02u)) {
            (void)csWr32(addr7, kCsIrq1Status4, 0x02u);
            break;
        }
        IOSleep(2);
    }

    if (!csRd32(addr7, kCsDevId, &devid) || !csRd32(addr7, kCsRevId, &revid)) {
        return false;
    }
    *outDevId = devid;
    *outRevId = revid;
    IOLog("ODIN_AUDIO: CS35L41@0x%02x (%s) DEVID=0x%05x REVID=0x%02x\n",
          addr7, isRight ? "R" : "L", devid, revid);

    /* Test key unlock -> rev errata patch + halt DSP1 CCM -> lock */
    (void)csWr32(addr7, kCsTestKeyCtl, 0x00000055u);
    (void)csWr32(addr7, kCsTestKeyCtl, 0x000000AAu);
    if ((revid & 0xFFu) == 0xA0u) {
        (void)csWr32(addr7, 0x00003854u, 0x05180240u);
        (void)csWr32(addr7, 0x00007418u, 0x9091A1C8u);
        (void)csWr32(addr7, 0x00003014u, 0x0200EE0Eu);
        (void)csWr32(addr7, 0x00000054u, 0x00000004u);
    }
    (void)csWr32(addr7, kCsVimonResync, 0x00000000u);
    (void)csWr32(addr7, 0x00004310u,    0x00000000u);
    (void)csWr32(addr7, kCsVpvbstFsSel, 0x00000000u);
    (void)csWr32(addr7, kCsBstDcmCtrl,  0x00000051u);
    (void)csWr32(addr7, kCsDsp1YmAccel, 0x00000000u);
    (void)csWr32(addr7, kCsDsp1XmAccel, 0x00000000u);
    (void)csWr32(addr7, kCsPwrCtrl2,    0x00000000u);
    (void)csWr32(addr7, kCsAmpGainCtrl, 0x00000000u);
    (void)csWr32(addr7, kCsAspTx3Src,   0x00000000u);
    (void)csWr32(addr7, kCsAspTx4Src,   0x00000000u);
    (void)csWr32(addr7, kCsDsp1CcmCtrl, 0x00000000u);
    (void)csWr32(addr7, kCsTestKeyCtl,  0x000000CCu);
    (void)csWr32(addr7, kCsTestKeyCtl,  0x00000033u);

    /* Internal boost config for MIX 4 DT: ind=1000nH, cap=15uF, ipk=4000mA */
    (void)csRmw32(addr7, kCsBstCoeff,     0x0000FFFFu, 0x00002424u);
    (void)csRmw32(addr7, kCsBstSlopeLbst, 0x0000FF03u, 0x00007500u);
    (void)csRmw32(addr7, kCsBstPeakCur,   0x0000007Fu, 0x00000040u);

    /* ASP I2S 48 kHz 16-bit stereo slave mode, direct ASP->DAC (bypassing DSP1) */
    (void)csWr32(addr7, kCsSpHizCtrl, 0x00000003u); /* cirrus,asp-sdout-hiz = 3 */
    (void)csWr32(addr7, kCsSpFormat, (16u << 24) | (16u << 16) | (2u << 8)); /* I2S, 16-bit, slave */
    (void)csWr32(addr7, kCsSpRxWl, 16u);
    (void)csWr32(addr7, kCsSpEnables, (1u << 16) | (1u << 17)); /* ASPRX1_EN | ASPRX2_EN */
    /* Left (0x40): ASPRX1 = slot 0; Right (0x42): ASPRX1 = slot 1 */
    (void)csWr32(addr7, kCsSpFrameRxSlot, isRight ? 0x00000001u : 0x00000100u);
    (void)csWr32(addr7, kCsDacPcm1Src, 0x00000008u); /* CS35L41_INPUT_SRC_ASPRX1 */

    /* Global sample rate = 48 kHz (0x03) + PLL from SCLK 1.536 MHz (extclk_cfg = 0x1B) */
    (void)csRmw32(addr7, kCsGlobalClkCtrl, 0x0000001Fu, 0x00000003u);
    (void)csRmw32(addr7, kCsPllClkCtrl, 0x0800u, 0x0800u);             /* openloop=1 */
    (void)csRmw32(addr7, kCsPllClkCtrl, 0x07E0u, (0x1Bu << 5));        /* 1.536 MHz */
    (void)csRmw32(addr7, kCsPllClkCtrl, 0x0010u, 0x0000u);             /* PLL_EN=0 */
    (void)csRmw32(addr7, kCsPllClkCtrl, 0x0007u, 0x0000u);             /* PLLSRC_SCLK=0 */
    (void)csRmw32(addr7, kCsPllClkCtrl, 0x0800u, 0x0000u);             /* openloop=0 */
    (void)csRmw32(addr7, kCsPllClkCtrl, 0x0010u, 0x0010u);             /* PLL_EN=1 */
    (void)csWr32(addr7, kCsTstFsMon0, (84u << 12) | 52u);              /* 1.536 MHz fs_mon */

    /* Comfortable analog gain (+8.5 dB) + digital volume (-6 dB) + BST/AMP enable (standby until GLOBAL_EN) */
    (void)csRmw32(addr7, kCsAmpGainCtrl, 0x03E0u, (8u << 5));
    (void)csWr32(addr7, kCsAmpDigVolCtrl, 0x8000u | (((uint32_t)(-48) & 0x7FFu) << 3));
    (void)csWr32(addr7, kCsPwrCtrl3, 0x01000010u); /* Class H enabled */
    (void)csWr32(addr7, kCsPwrCtrl2, (2u << 4) | 1u); /* BST_EN=2, AMP_EN=1 */
    return true;
}

static uint32_t cs35l41PowerOne(uint8_t addr7, bool enable) {
    uint32_t st1 = 0;
    if (enable) {
        (void)csWr32(addr7, kCsIrq1Status1, 0xFFFFFFFFu);
        /* cs35l41_pup_patch */
        (void)csWr32(addr7, kCsTestKeyCtl, 0x00000055u);
        (void)csWr32(addr7, kCsTestKeyCtl, 0x000000AAu);
        (void)csWr32(addr7, 0x00002084u,   0x002F1AA0u);
        (void)csWr32(addr7, kCsTestKeyCtl, 0x000000CCu);
        (void)csWr32(addr7, kCsTestKeyCtl, 0x00000033u);
        (void)csRmw32(addr7, kCsPwrCtrl1, 0x1u, 0x1u); /* GLOBAL_EN = 1 */
        for (int i = 0; i < 40; ++i) {
            if (csRd32(addr7, kCsIrq1Status1, &st1) && (st1 & (1u << 24))) {
                (void)csWr32(addr7, kCsIrq1Status1, (1u << 24));
                break;
            }
            IOSleep(2);
        }
    } else {
        (void)csRmw32(addr7, kCsPwrCtrl1, 0x1u, 0x0u);
        for (int i = 0; i < 30; ++i) {
            if (csRd32(addr7, kCsIrq1Status1, &st1) && (st1 & (1u << 23))) {
                (void)csWr32(addr7, kCsIrq1Status1, (1u << 23));
                break;
            }
            IOSleep(2);
        }
        /* cs35l41_pdn_patch */
        (void)csWr32(addr7, kCsTestKeyCtl, 0x00000055u);
        (void)csWr32(addr7, kCsTestKeyCtl, 0x000000AAu);
        (void)csWr32(addr7, 0x00002084u,   0x002F1AA3u);
        (void)csWr32(addr7, kCsTestKeyCtl, 0x000000CCu);
        (void)csWr32(addr7, kCsTestKeyCtl, 0x00000033u);
    }
    return st1;
}

static void cs35l41ApplyVolume(uint32_t below8, bool muted) {
    uint32_t regVal;
    if (muted || below8 >= 768u) {
        regVal = 0x8000u | (0x4CFu << 3); /* -102 dB / mute */
    } else {
        /* 0 dB = 0, -N/8 dB = two's complement (-N) in 11 bits */
        int32_t steps = -(int32_t)below8;
        if (steps < -816) steps = -816;
        regVal = 0x8000u | (((uint32_t)steps & 0x7FFu) << 3);
    }
    if (gAmpLFound) (void)csWr32(kCsAddrLeft,  kCsAmpDigVolCtrl, regVal);
    if (gAmpRFound) (void)csWr32(kCsAddrRight, kCsAmpDigVolCtrl, regVal);
}

/* ============================================================================
 * 2. SM8350 TLMM mi2s2 Pins + apps-smmu@15000000 Stage-1 (SID 0x1801)
 * ============================================================================ */

static void setupTlmmMi2s2() {
    /* 8mA drive (3<<6), no bias (0), func in [5:2]:
     * GPIO 120: func 1 (mi2s2_sck)
     * GPIO 121: func 1 (mi2s2_data0)
     * GPIO 122: func 1 (mi2s2_ws)
     * GPIO 124: func 3 (mi2s2_data1) */
    tlmmCfg(kGpioMi2s2Sck,   (3u << 6) | (1u << 2));
    tlmmCfg(kGpioMi2s2Data0, (3u << 6) | (1u << 2));
    tlmmCfg(kGpioMi2s2Ws,    (3u << 6) | (1u << 2));
    tlmmCfg(kGpioMi2s2Data1, (3u << 6) | (3u << 2));
}

static void flushDcacheRange(const void *va, size_t len) {
    uintptr_t p = reinterpret_cast<uintptr_t>(va) & ~(uintptr_t)63u;
    uintptr_t end = reinterpret_cast<uintptr_t>(va) + len;
    __asm__ volatile("dsb ish" ::: "memory");
    for (; p < end; p += 64u) {
        __asm__ volatile("dc civac, %0" :: "r"(p) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

static bool setupAudioDmaAndSmmu() {
    /* Allocate 64 KiB contiguous < 4 GiB pool:
     *   0x0000..0x7FFF: 8 x 4 KiB Q6ASM PCM periods
     *   0x8000..0x8FFF: SMMU L1 table
     *   0x9000..0x9FFF: SMMU L2 table
     *   0xA000..0xAFFF: SMMU L3 table */
    if (!gDmaDesc) {
        gDmaDesc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
            kernel_task,
            (IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryPhysicallyContiguous,
            65536u,
            0xFFFFFFFFFFFFF000ULL);
        if (!gDmaDesc || gDmaDesc->prepare() != kIOReturnSuccess) {
            IOLog("ODIN_AUDIO: DMA buffer alloc/prepare failed\n");
            if (gDmaDesc) { gDmaDesc->release(); gDmaDesc = nullptr; }
            return false;
        }
        gDmaVa = static_cast<uint8_t *>(gDmaDesc->getBytesNoCopy());
        gDmaPa = gDmaDesc->getPhysicalSegment(0, nullptr, kIOMemoryMapperNone);
        if (!gDmaVa || !gDmaPa || (gDmaPa & 0xFFFULL)) {
            IOLog("ODIN_AUDIO: bad DMA VA=%p PA=0x%llx\n", gDmaVa, (unsigned long long)gDmaPa);
            gDmaVa = nullptr;
            gDmaPa = 0;
            return false;
        }
        memset(gDmaVa, 0, 65536u);
        flushDcacheRange(gDmaVa, 65536u);
    }

    const uint64_t l1Pa = gDmaPa + 0x8000ULL;
    const uint64_t l2Pa = gDmaPa + 0x9000ULL;
    const uint64_t l3Pa = gDmaPa + 0xA000ULL;
    uint64_t *l1 = reinterpret_cast<uint64_t *>(gDmaVa + 0x8000u);
    uint64_t *l2 = reinterpret_cast<uint64_t *>(gDmaVa + 0x9000u);
    uint64_t *l3 = reinterpret_cast<uint64_t *>(gDmaVa + 0xA000u);

    /* 3-level VMSAv8-64 Stage-1 tables (39-bit IA, T0SZ=25, 4 KiB pages):
     * Map BOTH 0x0_10000000 and 0x1_10000000 (all c=0..127) -> audio DMA PA */
    for (unsigned c = 0; c < 128u; ++c) {
        l1[(c << 2) | ((kAudioIova >> 30) & 3u)] = l2Pa | 3ULL;
    }
    l2[(kAudioIova >> 21) & 0x1FFu] = l3Pa | 3ULL;
    for (unsigned p = 0; p < kDmaPeriods; ++p) {
        uint64_t pa = gDmaPa + (uint64_t)p * 4096ULL;
        /* nG=1(bit11) | AF=1(bit10) | OSH(2<<8) | AP=RW(1<<6) | Attr0=NC | Page(3) */
        l3[p] = pa | (1ULL << 11) | (1ULL << 10) | (2ULL << 8) | (1ULL << 6) | 3ULL;
    }
    flushDcacheRange(gDmaVa + 0x8000u, 0x3000u);

    if (!mapWindow(gWinSmmu, kAppsSmmuPa, kAppsSmmuSize)) {
        IOLog("ODIN_AUDIO: apps-smmu map failed\n");
        return false;
    }

    uint32_t id0 = rd32(gWinSmmu, 0x20u);
    uint32_t id1 = rd32(gWinSmmu, 0x24u);
    uint32_t id2 = rd32(gWinSmmu, 0x28u);
    uint32_t nsmr = id0 & 0xFFu;
    uint32_t ncb  = id1 & 0xFFu;
    uint32_t psize = (id1 >> 31) ? 0x10000u : 0x1000u;
    uint32_t npage = 1u << (((id1 >> 28) & 7u) + 1u);
    if (nsmr > 128u) nsmr = 128u;
    if (ncb > 128u)  ncb = 128u;

    uint64_t usedCb[2] = { 0, 0 };
    int freeSmr = -1, freeCb = -1;
    for (uint32_t i = 0; i < nsmr; ++i) {
        uint32_t smr  = rd32(gWinSmmu, 0x800u + 4u * i);
        uint32_t s2cr = rd32(gWinSmmu, 0xC00u + 4u * i);
        if (!(smr >> 31)) {
            if (freeSmr < 0) freeSmr = (int)i;
            continue;
        }
        if (((s2cr >> 16) & 3u) == 0u) {
            uint32_t c = s2cr & 0xFFu;
            if (c < 128u) usedCb[c / 64u] |= (1ULL << (c % 64u));
        }
        uint32_t sid  = smr & 0x7FFFu;
        uint32_t mask = (smr >> 16) & 0x7FFFu;
        if ((((sid ^ kAudioSmmuSid) & ~mask) & 0x7FFFu) == 0u) {
            freeSmr = (int)i;
            if (((s2cr >> 16) & 3u) == 0u && mask == 0u) {
                freeCb = (int)(s2cr & 0xFFu);
            }
        }
    }

    if (freeCb < 0) {
        for (uint32_t c = 0; c < ncb; ++c) {
            uint64_t cbp = (uint64_t)npage * psize + (uint64_t)c * psize;
            if (cbp + 0x1000ULL > kAppsSmmuSize) break;
            if (!(usedCb[c / 64u] & (1ULL << (c % 64u))) &&
                !(rd32(gWinSmmu, cbp) & 1u) &&
                rd32(gWinSmmu, psize + 4u * c) == 0u) {
                freeCb = (int)c;
                break;
            }
        }
    }
    if (freeSmr < 0 || freeCb < 0) {
        IOLog("ODIN_AUDIO: SMMU no free SMR/CB (smr=%d cb=%d nsmr=%u ncb=%u)\n",
              freeSmr, freeCb, nsmr, ncb);
        return false;
    }

    const uint64_t gr1 = psize;
    const uint64_t cbp = (uint64_t)npage * psize + (uint64_t)freeCb * psize;
    const uint32_t tcr2 = ((id2 >> 4) & 7u) | 0x00038010u; /* OAS | SEP_UPSTREAM | AS */

    wr32(gWinSmmu, cbp + 0x00u, 0u);          /* SCTLR=0 while configuring */
    wr32(gWinSmmu, cbp + 0x58u, 0xFFFFFFFFu); /* Clear FSR */
    wr32(gWinSmmu, gr1 + 0x800u + 4u * (uint64_t)freeCb, 0x00000001u); /* CBA2R: VA64 */
    wr32(gWinSmmu, gr1 + 4u * (uint64_t)freeCb,          0x0001F300u); /* CBAR: S1 + WBWA */
    wr32(gWinSmmu, cbp + 0x10u, tcr2);
    wr32(gWinSmmu, cbp + 0x30u, 25u | (1u << 23));                     /* TCR: T0SZ=25, EPD1=1 */
    wr32(gWinSmmu, cbp + 0x20u, (uint32_t)(l1Pa & 0xFFFFFFFFULL));
    wr32(gWinSmmu, cbp + 0x24u, ((uint32_t)(l1Pa >> 32) & 0xFFFFu) | ((uint32_t)freeCb << 16));
    wr32(gWinSmmu, cbp + 0x28u, 0u);
    wr32(gWinSmmu, cbp + 0x2Cu, (uint32_t)freeCb << 16);
    wr32(gWinSmmu, cbp + 0x38u, 0x0000FF44u); /* MAIR0: Attr0=NC, Attr1=WBWA */
    wr32(gWinSmmu, cbp + 0x3Cu, 0u);
    wr32(gWinSmmu, cbp + 0x610u, (uint32_t)freeCb); /* CBn_TLBIASID */
    wr32(gWinSmmu, cbp + 0x7F0u, 0u);               /* CBn_TLBSYNC */
    for (int i = 0; i < 50 && (rd32(gWinSmmu, cbp + 0x7F4u) & 1u); ++i) IODelay(100);
    wr32(gWinSmmu, cbp + 0x00u, 0x00C00127u); /* SCTLR_S1 */
    wr32(gWinSmmu, 0x68u, 0u);                /* sTLBIALLNSNH */
    wr32(gWinSmmu, 0x70u, 0u);                /* sTLBGSYNC */
    for (int i = 0; i < 50 && (rd32(gWinSmmu, 0x74u) & 1u); ++i) IODelay(100);
    wr32(gWinSmmu, 0xC00u + 4u * (uint64_t)freeSmr, (uint32_t)freeCb);
    wr32(gWinSmmu, 0x800u + 4u * (uint64_t)freeSmr, (1u << 31) | kAudioSmmuSid);
    wr32(gWinSmmu, 0x70u, 0u);
    for (int i = 0; i < 50 && (rd32(gWinSmmu, 0x74u) & 1u); ++i) IODelay(100);

    if (gAudioLock) IOLockLock(gAudioLock);
    gAuSnap.smmu_ok = 1u;
    gAuSnap.smmu_cb = freeCb;
    if (gAudioLock) IOLockUnlock(gAudioLock);

    IOLog("ODIN_AUDIO: SMMU SID 0x%x -> SMR%d/CB%d IOVA 0x%x -> PA 0x%llx\n",
          kAudioSmmuSid, freeSmr, freeCb, kAudioIova, (unsigned long long)gDmaPa);
    return true;
}

/* ============================================================================
 * 3. APR v2 Packet Engine + PCM Ring & Chime Feeder
 * ============================================================================ */

static bool aprSendRaw(uint8_t svc, uint16_t srcPort, uint16_t dstPort,
                       uint32_t token, uint32_t opcode,
                       const void *payload, uint16_t payloadSize) {
    if (!gGlink || !gActiveAprCh || !gActiveAprCh->up) return false;
    uint8_t pkt[kAprHdrSize + 256u];
    if (payloadSize > sizeof(pkt) - kAprHdrSize) return false;

    AprHdr h = {};
    h.hdr_field   = kAprHdrFieldCmd;
    h.pkt_size    = (uint16_t)(kAprHdrSize + payloadSize);
    h.src_svc     = svc;
    h.src_domain  = kAprDomainApps;
    h.src_port    = srcPort;
    h.dest_svc    = svc;
    h.dest_domain = kAprDomainAdsp;
    h.dest_port   = dstPort;
    h.token       = token;
    h.opcode      = opcode;

    memcpy(pkt, &h, kAprHdrSize);
    if (payloadSize > 0u && payload) {
        memcpy(pkt + kAprHdrSize, payload, payloadSize);
    }
    return qcom_glink_send(gGlink, gActiveAprCh, pkt, (uint32_t)(kAprHdrSize + payloadSize)) == QcomGlinkOk;
}

static bool aprStartCmd(uint8_t svc, uint16_t port, uint32_t opcode,
                        const void *payload, uint16_t payloadSize,
                        uint32_t expectOp, uint32_t timeoutMs = 1500u) {
    uint32_t seq = gNextToken++;
    if (gNextToken >= 0x7000u) gNextToken = 1u;
    uint32_t tok = (svc == kAprSvcAsm)
        ? (((seq & 0x7FFFu) << 16) | ((port & 0xFF00u) ? (port & 0xFF00u) : (kAsmSessionId << 8)))
        : seq;

    gCmdInFlight    = true;
    gCmdWantToken   = tok;
    gCmdExpectOp    = expectOp;
    gCmdDone        = false;
    gCmdRspOp       = 0u;
    gCmdBasicStatus = 0u;
    memset(gCmdWords, 0, sizeof(gCmdWords));

    if (!aprSendRaw(svc, port, port, tok, opcode, payload, payloadSize)) {
        gCmdInFlight = false;
        return false;
    }
    gStageDeadlineMs = nowMs() + timeoutMs;
    return true;
}

static void fillPeriodPcm(int16_t *dst, uint32_t frames) {
    static bool     sWasPlaying   = false;
    static bool     sPrimed       = false;
    static uint32_t sEmptyPeriods = 0u;

    uint32_t chimeLeft = __atomic_load_n(&gChimeFramesLeft, __ATOMIC_ACQUIRE);
    if (chimeLeft > 0u) {
        uint32_t total = gChimeFramesTotal;
        /* Phase increment in 24-bit fixed point (freq / 48000 * 2^24):
         * C5 (523.25 Hz): 182891; E5 (659.25 Hz): 230428 */
        for (uint32_t i = 0; i < frames; ++i) {
            if (chimeLeft > 0u) {
                uint32_t done = (total > chimeLeft) ? (total - chimeLeft) : 0u;
                int32_t env = 256;
                if (done < 960u)       env = (int32_t)((done * 256u) / 960u);
                else if (chimeLeft < 2400u) env = (int32_t)((chimeLeft * 256u) / 2400u);
                int32_t sl = ((int32_t)fastSinQ15(gChimePhaseL) * env) >> 12; /* ~2048 peak (-24 dBFS gentle chime) */
                int32_t sr = ((int32_t)fastSinQ15(gChimePhaseR) * env) >> 12;
                gChimePhaseL = (gChimePhaseL + 182891u) & 0xFFFFFFu;
                gChimePhaseR = (gChimePhaseR + 230428u) & 0xFFFFFFu;
                dst[i * 2u]     = (int16_t)sl;
                dst[i * 2u + 1u] = (int16_t)sr;
                chimeLeft--;
            } else {
                dst[i * 2u] = 0;
                dst[i * 2u + 1u] = 0;
            }
        }
        __atomic_store_n(&gChimeFramesLeft, chimeLeft, __ATOMIC_RELEASE);
        if (gAudioLock) {
            IOLockLock(gAudioLock);
            gAuSnap.frames_played += frames;
            IOLockUnlock(gAudioLock);
        }
        return;
    }

    if (!gRingPcm) {
        memset(dst, 0, frames * kAudioFrameBytes);
        return;
    }

    uint32_t w = __atomic_load_n(&gRingWrite, __ATOMIC_ACQUIRE);
    uint32_t r = __atomic_load_n(&gRingRead,  __ATOMIC_RELAXED);
    uint32_t avail = w - r;
    if (avail > kRingFrames) {
        r = w;
        __atomic_store_n(&gRingRead, r, __ATOMIC_RELEASE);
        avail = 0u;
    } else if (avail > 16384u) {
        /* Cap maximum ring latency to ~60 ms if producer surged during sleep/pause */
        r = w - kPrimeFrames;
        __atomic_store_n(&gRingRead, r, __ATOMIC_RELEASE);
        avail = kPrimeFrames;
    }

    if (!sPrimed) {
        if (avail >= kPrimeFrames) {
            sPrimed = true;
            sEmptyPeriods = 0u;
        } else if (avail > 0u) {
            /* Short one-shot UI sound (e.g. keyboard click < 60ms): flush after 2 empty checks */
            static uint32_t sShortWait = 0u;
            static uint32_t sLastAvail = 0u;
            if (avail == sLastAvail && ++sShortWait >= 2u) {
                sPrimed = true;
                sShortWait = 0u;
                sEmptyPeriods = 0u;
            } else {
                if (avail != sLastAvail) { sLastAvail = avail; sShortWait = 0u; }
                memset(dst, 0, frames * kAudioFrameBytes);
                sWasPlaying = false;
                return;
            }
        } else {
            memset(dst, 0, frames * kAudioFrameBytes);
            sWasPlaying = false;
            return;
        }
    }

    if (avail == 0u) {
        if (++sEmptyPeriods >= 4u) {
            sPrimed = false;
        }
        memset(dst, 0, frames * kAudioFrameBytes);
        sWasPlaying = false;
        return;
    }
    sEmptyPeriods = 0u;

    uint32_t take = (avail < frames) ? avail : frames;
    if (take < frames) {
        if (gAudioLock) {
            IOLockLock(gAudioLock);
            gAuSnap.underruns++;
            IOLockUnlock(gAudioLock);
        }
        /* Re-prime a fresh 60 ms cushion instead of oscillating at avail=0..512 */
        sPrimed = false;
    }

    uint32_t vol = __atomic_load_n(&gMuted, __ATOMIC_ACQUIRE) ? 0u :
                   __atomic_load_n(&gVolQ16, __ATOMIC_ACQUIRE);
    int64_t gain = (int64_t)vol; /* Unity 1.0x gain: clean dynamic range without clipping */

    for (uint32_t i = 0; i < take; ++i) {
        uint32_t idx = ((r + i) & kRingMask) * 2u;
        int64_t sl = ((int64_t)gRingPcm[idx] * gain) >> 16;
        int64_t sr = ((int64_t)gRingPcm[idx + 1u] * gain) >> 16;
        if (sl >  32767) sl =  32767;
        if (sl < -32768) sl = -32768;
        if (sr >  32767) sr =  32767;
        if (sr < -32768) sr = -32768;
        dst[i * 2u]      = (int16_t)sl;
        dst[i * 2u + 1u] = (int16_t)sr;
    }
    if (!sWasPlaying && take > 0u) {
        uint32_t ramp = take < 32u ? take : 32u;
        for (uint32_t i = 0; i < ramp; ++i) {
            dst[i * 2u]      = (int16_t)(((int32_t)dst[i * 2u]      * (int32_t)i) / (int32_t)ramp);
            dst[i * 2u + 1u] = (int16_t)(((int32_t)dst[i * 2u + 1u] * (int32_t)i) / (int32_t)ramp);
        }
    }
    if (take < frames) {
        if (take > 0u) {
            uint32_t ramp = take < 32u ? take : 32u;
            for (uint32_t i = 0; i < ramp; ++i) {
                uint32_t pos = take - ramp + i;
                int32_t sc = (int32_t)(ramp - 1u - i);
                dst[pos * 2u]      = (int16_t)(((int32_t)dst[pos * 2u]      * sc) / (int32_t)ramp);
                dst[pos * 2u + 1u] = (int16_t)(((int32_t)dst[pos * 2u + 1u] * sc) / (int32_t)ramp);
            }
        }
        memset(&dst[take * 2u], 0, (frames - take) * kAudioFrameBytes);
        sWasPlaying = false;
    } else {
        sWasPlaying = true;
    }
    if (take > 0u) {
        __atomic_store_n(&gRingRead, r + take, __ATOMIC_RELEASE);
        if (gAudioLock) {
            IOLockLock(gAudioLock);
            gAuSnap.frames_played += take;
            IOLockUnlock(gAudioLock);
        }
    }
}

static bool q6SendPeriodWrite(uint32_t idx) {
    if (!gDmaVa || idx >= kDmaPeriods) return false;
    int16_t *dst = reinterpret_cast<int16_t *>(gDmaVa + idx * kDmaPeriodAlloc);
    fillPeriodPcm(dst, kPeriodFrames);
    flushDcacheRange(dst, kPeriodBytes);

    struct __attribute__((packed)) {
        uint32_t buf_addr_lsw;
        uint32_t buf_addr_msw;
        uint32_t mem_map_handle;
        uint32_t avail_bytes;
        uint32_t uid;
        uint32_t timestamp_lsw;
        uint32_t timestamp_msw;
        uint32_t flags;
    } wr = {
        kAudioIova + idx * kDmaPeriodAlloc,
        kAudioIovaHigh,
        gAuSnap.asm_map_handle,
        kPeriodBytes,
        idx,
        0u, 0u, 0u
    };

    gPeriodReady[idx] = 0u;
    if (!aprSendRaw(kAprSvcAsm, kAsmPortId, kAsmPortId,
                    kWriteTokenFlag | idx, kAsmCmdWriteV2, &wr, sizeof(wr))) {
        gPeriodReady[idx] = 1u;
        return false;
    }
    if (gAudioLock) {
        IOLockLock(gAudioLock);
        gAuSnap.periods_written++;
        IOLockUnlock(gAudioLock);
    }
    return true;
}

static void onAprState(void *, QcomGlinkChannel *ch, int up) {
    IOLog("ODIN_AUDIO: GLINK channel '%s' %s\n", ch->name, up ? "UP" : "DOWN");
    if (up && !gActiveAprCh) {
        gActiveAprCh = ch;
        if (gAudioLock) IOLockLock(gAudioLock);
        gAuSnap.apr_up = 1u;
        strlcpy(gAuSnap.apr_ch_name, ch->name, sizeof(gAuSnap.apr_ch_name));
        if (gAudioLock) IOLockUnlock(gAudioLock);
        setAuInfo("APR channel '%s' UP", ch->name);
    } else if (!up && gActiveAprCh == ch) {
        gActiveAprCh = nullptr;
        if (gAudioLock) IOLockLock(gAudioLock);
        gAuSnap.apr_up = 0u;
        if (gAudioLock) IOLockUnlock(gAudioLock);
    }
}

static void onAprReceive(void *, QcomGlinkChannel *, const uint8_t *data, uint32_t len) {
    if (len < kAprHdrSize) return;
    AprHdr h = {};
    memcpy(&h, data, kAprHdrSize);
    uint32_t hdrBytes = ((h.hdr_field >> 4) & 0x0Fu) * 4u;
    if (hdrBytes < kAprHdrSize || hdrBytes > len) return;
    const uint8_t *body = data + hdrBytes;
    uint32_t bodyBytes = len - hdrBytes;

    if (h.opcode == kAsmEvtWriteDoneV2) {
        uint32_t idx = h.token & ~kWriteTokenFlag;
        if (idx < kDmaPeriods) gPeriodReady[idx] = 1u;
        static uint32_t sWrLog = 0;
        if (sWrLog < 3u) {
            uint32_t st = 0;
            if (bodyBytes >= 16u) memcpy(&st, body + 12u, 4u);
            uint32_t sgfsr = gWinSmmu.va ? rd32(gWinSmmu, 0x48u) : 0u;
            IOLog("ODIN_AUDIO: ASM WRITE_DONE idx=%u status=0x%x sGFSR=0x%x\n", idx, st, sgfsr);
            sWrLog++;
        }
        return;
    }

    if (gCmdInFlight && h.token == gCmdWantToken) {
        if (h.opcode == kAprBasicRsp && bodyBytes >= 8u) {
            uint32_t bstat = 0;
            memcpy(&bstat, body + 4u, 4u);
            if (bstat == 0u && gCmdExpectOp != 0u && gCmdExpectOp != kAprBasicRsp) {
                return; /* Intermediate ACK; wait for actual CMDRSP */
            }
            gCmdBasicStatus = bstat;
        }
        gCmdRspOp = h.opcode;
        memset(gCmdWords, 0, sizeof(gCmdWords));
        if (bodyBytes > 0u) {
            uint32_t cp = bodyBytes < sizeof(gCmdWords) ? bodyBytes : (uint32_t)sizeof(gCmdWords);
            memcpy(gCmdWords, body, cp);
        }
        gCmdDone = true;
    }
}

static bool gHwOk = false;

static bool hwInitOnce() {
    if (gHwDone) return gHwOk;
    gHwDone = true;

    setupTlmmMi2s2();
    bool smmuOk = setupAudioDmaAndSmmu();
    bool i2cOk  = se8InitClocksAndBus();

    uint32_t lDev = 0, lRev = 0, rDev = 0, rRev = 0;
    if (i2cOk) {
        gAmpLFound = cs35l41InitOne(kCsAddrLeft,  false, &lDev, &lRev);
        gAmpRFound = cs35l41InitOne(kCsAddrRight, true,  &rDev, &rRev);
    }

    if (gAudioLock) IOLockLock(gAudioLock);
    gAuSnap.amp_l_ok    = gAmpLFound ? 1u : 0u;
    gAuSnap.amp_r_ok    = gAmpRFound ? 1u : 0u;
    gAuSnap.amp_l_devid = lDev;
    gAuSnap.amp_l_revid = lRev;
    gAuSnap.amp_r_devid = rDev;
    gAuSnap.amp_r_revid = rRev;
    if (gAudioLock) IOLockUnlock(gAudioLock);

    setAuInfo("HW init: smmu=%d(pa=0x%llx) i2c=%d ampL=%d(0x%x/%x) ampR=%d(0x%x/%x)",
              smmuOk ? 1 : 0, (unsigned long long)gDmaPa, i2cOk ? 1 : 0,
              gAmpLFound ? 1 : 0, lDev, lRev,
              gAmpRFound ? 1 : 0, rDev, rRev);
    gHwOk = smmuOk;
    return gHwOk;
}

static void stepAudioStateMachine() {
    if (!gEnableAudio || !gGlink) return;

    /* Sync latest GLINK unknown channel names for diagnostics */
    if (gAudioLock && gGlink->unknown_names[0]) {
        IOLockLock(gAudioLock);
        strlcpy(gAuSnap.glink_unknown, gGlink->unknown_names, sizeof(gAuSnap.glink_unknown));
        IOLockUnlock(gAudioLock);
    }

    /* Even while waiting for APR, run CS35L41 + SMMU hardware probe once so IORegistry shows chip IDs */
    if (!gHwDone && gGlink->version_agreed) {
        (void)hwInitOnce();
    }

    if (gStage == kAuWaitApr) {
        if (!gActiveAprCh || !gActiveAprCh->up) return;
        if (!hwInitOnce()) {
            setAuStage(kAuError, -12);
            return;
        }
        setAuStage(kAuWaitQ6Core);
        gQ6CoreRetries = 0u;
        gCmdInFlight = false;
        return;
    }

    if (gStage == kAuStreaming) {
        static uint64_t sLastTickMs = 0;
        uint64_t curMs = nowMs();
        if (sLastTickMs != 0 && curMs > sLastTickMs) {
            uint32_t dt = (uint32_t)(curMs - sLastTickMs);
            if (dt > gAuSnap.max_tick_ms && gAudioLock) {
                IOLockLock(gAudioLock);
                if (dt > gAuSnap.max_tick_ms) gAuSnap.max_tick_ms = dt;
                IOLockUnlock(gAudioLock);
            }
        }
        sLastTickMs = curMs;
        /* Apply any pending hardware volume update to CS35L41 */
        if (__atomic_exchange_n(&gVolDirty, 0u, __ATOMIC_ACQ_REL)) {
            cs35l41ApplyVolume(gVolBelow8, gMuted != 0u);
        }
        /* Submit ready periods in strict FIFO order to prevent out-of-order glitches */
        for (uint32_t n = 0; n < kDmaPeriods; ++n) {
            uint32_t p = gNextSubmitIdx % kDmaPeriods;
            if (!gPeriodReady[p]) break;
            if (!q6SendPeriodWrite(p)) break;
            gNextSubmitIdx = (p + 1u) % kDmaPeriods;
        }
        return;
    }

    if (gStage == kAuError || gStage == kAuIdle) return;

    /* Check in-flight APR response / timeout */
    if (gCmdInFlight) {
        if (!gCmdDone) {
            if (nowMs() < gStageDeadlineMs) return;
            gCmdInFlight = false;
            if (gStage == kAuWaitQ6Core && gQ6CoreRetries < 25u) {
                gQ6CoreRetries++;
                return; /* Retry AVCS_GET_STATE */
            }
            setAuInfo("APR timeout at stage=%d", gStage);
            setAuStage(kAuError, -60);
            return;
        }
        gCmdInFlight = false;

        bool ok = true;
        if (gCmdRspOp == kAprBasicRsp && gCmdBasicStatus != 0u) ok = false;
        if (ok && gCmdExpectOp != 0u && gCmdExpectOp != kAprBasicRsp && gCmdRspOp != gCmdExpectOp) ok = false;

        switch (gStage) {
        case kAuWaitQ6Core:
            if (ok && gCmdWords[0] == 1u) {
                if (gAudioLock) { IOLockLock(gAudioLock); gAuSnap.q6core_ready = 1u; IOLockUnlock(gAudioLock); }
                setAuInfo("Q6Core AVCS ready");
                setAuStage(kAuAfeClk);
            } else if (gQ6CoreRetries < 25u) {
                gQ6CoreRetries++;
            } else {
                setAuInfo("Q6Core not ready (w0=0x%x)", gCmdWords[0]);
                setAuStage(kAuError, -5);
            }
            return;

        case kAuAfeClk:
            if (ok) {
                setAuStage(kAuAfeStop);
            } else if (!gUseLegacyClk) {
                gUseLegacyClk = true;
            } else {
                setAuInfo("Q6AFE TER_MI2S clk failed (st=0x%x)", gCmdBasicStatus);
                setAuStage(kAuError, -(int32_t)(gCmdBasicStatus ? gCmdBasicStatus : 5u));
            }
            return;

        case kAuAfeStop:
            setAuStage(kAuAfeCfg);
            return;

        case kAuAfeCfg:
            if (!ok) {
                setAuInfo("Q6AFE I2S_CONFIG failed (st=0x%x)", gCmdBasicStatus);
                setAuStage(kAuError, -(int32_t)(gCmdBasicStatus ? gCmdBasicStatus : 5u));
                return;
            }
            setAuStage(kAuAfeStart);
            return;

        case kAuAfeStart:
            if (!ok) {
                setAuInfo("Q6AFE START 0x1004 failed (st=0x%x)", gCmdBasicStatus);
                setAuStage(kAuError, -(int32_t)(gCmdBasicStatus ? gCmdBasicStatus : 5u));
                return;
            }
            if (gAudioLock) { IOLockLock(gAudioLock); gAuSnap.afe_up = 1u; IOLockUnlock(gAudioLock); }
            setAuStage(kAuAmpPowerOn);
            return;

        case kAuAsmMap:
            if (!ok || gCmdWords[0] == 0u) {
                setAuInfo("Q6ASM MAP_REGIONS failed (st=0x%x)", gCmdBasicStatus);
                setAuStage(kAuError, -12);
                return;
            }
            if (gAudioLock) { IOLockLock(gAudioLock); gAuSnap.asm_map_handle = gCmdWords[0]; IOLockUnlock(gAudioLock); }
            setAuStage(kAuAsmOpen);
            return;

        case kAuAsmOpen:
            if (ok) {
                setAuStage(kAuAdmOpen);
            } else if (gUsePcmV4) {
                gUsePcmV4 = false;
            } else {
                setAuInfo("Q6ASM OPEN_WRITE_V3 failed (st=0x%x)", gCmdBasicStatus);
                setAuStage(kAuError, -5);
            }
            return;

        case kAuAdmOpen:
            if (ok && gCmdWords[0] == 0u) {
                int32_t copp = (int32_t)(gCmdWords[1] & 0xFFFFu);
                if (gAudioLock) { IOLockLock(gAudioLock); gAuSnap.adm_up = 1u; gAuSnap.copp_id = copp; IOLockUnlock(gAudioLock); }
                setAuStage(kAuAdmRoute);
            } else if (gUseAdmDefault) {
                gUseAdmDefault = false;
            } else {
                setAuInfo("Q6ADM OPEN_V5 failed (st=0x%x w0=0x%x)", gCmdBasicStatus, gCmdWords[0]);
                setAuStage(kAuError, -5);
            }
            return;

        case kAuAdmRoute:
            if (!ok) {
                setAuInfo("Q6ADM MATRIX_MAP failed (st=0x%x)", gCmdBasicStatus);
                setAuStage(kAuError, -5);
                return;
            }
            setAuStage(kAuAsmFmt);
            return;

        case kAuAsmFmt:
            if (!ok) {
                setAuInfo("Q6ASM MEDIA_FMT failed (st=0x%x)", gCmdBasicStatus);
                setAuStage(kAuError, -5);
                return;
            }
            setAuStage(kAuAsmRun);
            return;

        case kAuAsmRun:
            if (!ok) {
                setAuInfo("Q6ASM RUN_V2 failed (st=0x%x)", gCmdBasicStatus);
                setAuStage(kAuError, -5);
                return;
            }
            if (gAudioLock) { IOLockLock(gAudioLock); gAuSnap.asm_up = 1u; IOLockUnlock(gAudioLock); }
            if (gEnableChime) {
                odin_audio_trigger_chime(450u);
            }
            gNextSubmitIdx = 0u;
            for (uint32_t p = 0; p < kDmaPeriods; ++p) {
                gPeriodReady[p] = 1u;
                if (q6SendPeriodWrite(p)) {
                    gNextSubmitIdx = (p + 1u) % kDmaPeriods;
                }
            }
            setAuInfo("STREAMING 48kHz stereo (copp=%d map=0x%x amp=%d/%d)",
                      gAuSnap.copp_id, gAuSnap.asm_map_handle,
                      gAmpLFound ? 1 : 0, gAmpRFound ? 1 : 0);
            setAuStage(kAuStreaming);
            return;
        }
        return;
    }

    /* Issue the next stage's APR command (or synchronous CS35L41 power-on once BCLK is live) */
    switch (gStage) {
    case kAuWaitQ6Core:
        (void)aprStartCmd(kAprSvcCore, 0u, kAvcsGetState, nullptr, 0u, kAvcsGetStateRsp, 400u);
        break;

    case kAuAfeClk:
        if (!gUseLegacyClk) {
            struct __attribute__((packed)) {
                uint32_t payload_size, addr_lsw, addr_msw, mem_handle;
                uint32_t module_id, param_id;
                uint16_t param_size, reserved;
                uint32_t minor_ver, clk_id, clk_freq_hz;
                uint16_t clk_attri, clk_root;
                uint32_t enable;
            } pkt = {
                32u, 0u, 0u, 0u,
                kAfeModClkSet, kAfeParamClkSet,
                20u, 0u,
                1u, kAfeClkTerMi2sIbit, 1536000u,
                1u, 0u, 1u
            };
            (void)aprStartCmd(kAprSvcAfe, 0u, kAfeSvcSetParam, &pkt, sizeof(pkt), 0u);
        } else {
            struct __attribute__((packed)) {
                uint16_t port_id, payload_size;
                uint32_t addr_lsw, addr_msw, mem_handle;
                uint32_t module_id, param_id;
                uint16_t param_size, r0;
                uint32_t minor_ver, clk_val1, clk_val2;
                uint16_t clk_src, clk_root, clk_mode, r1;
            } leg = {
                kAfePortTertMi2sRx, 32u, 0u, 0u, 0u,
                kAfeModAudioDev, kAfeParamClkLegacy,
                20u, 0u, 1u, 1536000u, 0u, 1u, 0u, 1u, 0u
            };
            (void)aprStartCmd(kAprSvcAfe, 0u, kAfeCmdSetParamV2, &leg, sizeof(leg), 0u);
        }
        break;

    case kAuAfeStop: {
        struct __attribute__((packed)) { uint16_t port_id, reserved; } st = { kAfePortTertMi2sRx, 0u };
        (void)aprStartCmd(kAprSvcAfe, 0u, kAfeCmdDevStop, &st, sizeof(st), 0u, 500u);
        break;
    }

    case kAuAfeCfg: {
        struct __attribute__((packed)) {
            uint16_t port_id, payload_size;
            uint32_t addr_lsw, addr_msw, mem_handle;
            uint32_t module_id, param_id;
            uint16_t param_size, pad;
            uint32_t minor_ver;
            uint16_t bit_width, channel_mode, mono_stereo, ws_src;
            uint32_t sample_rate;
            uint16_t data_format, reserved;
            uint8_t  union_pad[108];
        } cfg = {};
        cfg.port_id      = kAfePortTertMi2sRx;
        cfg.payload_size = 12u + 128u;
        cfg.module_id    = kAfeModAudioDev;
        cfg.param_id     = kAfeParamI2sCfg;
        cfg.param_size   = 128u;
        cfg.minor_ver    = 1u;
        cfg.bit_width    = 16u;
        cfg.channel_mode = (uint16_t)gI2sSdMode; /* 2=SD1 default */
        cfg.mono_stereo  = 1u; /* stereo */
        cfg.ws_src       = 1u; /* internal master WS */
        cfg.sample_rate  = kAudioRate;
        cfg.data_format  = 0u; /* linear PCM */
        (void)aprStartCmd(kAprSvcAfe, 0u, kAfeCmdSetParamV2, &cfg, sizeof(cfg), 0u);
        break;
    }

    case kAuAfeStart: {
        struct __attribute__((packed)) { uint16_t port_id, reserved; } st = { kAfePortTertMi2sRx, 0u };
        (void)aprStartCmd(kAprSvcAfe, 0u, kAfeCmdDevStart, &st, sizeof(st), 0u);
        break;
    }

    case kAuAmpPowerOn: {
        /* BCLK (1.536 MHz) & LRCLK (48 kHz) are now live on mi2s2 -> power up both CS35L41 amps! */
        uint32_t stL = gAmpLFound ? cs35l41PowerOne(kCsAddrLeft,  true) : 0u;
        uint32_t stR = gAmpRFound ? cs35l41PowerOne(kCsAddrRight, true) : 0u;
        gAmpPowered = (gAmpLFound || gAmpRFound);
        if (gAudioLock) {
            IOLockLock(gAudioLock);
            gAuSnap.amp_powered = gAmpPowered ? 1u : 0u;
            gAuSnap.amp_l_irq1  = stL;
            gAuSnap.amp_r_irq1  = stR;
            IOLockUnlock(gAudioLock);
        }
        IOLog("ODIN_AUDIO: CS35L41 GLOBAL_EN ON (L_irq1=0x%x R_irq1=0x%x)\n", stL, stR);
        setAuStage(kAuAsmMap);
        break;
    }

    case kAuAsmMap: {
        struct __attribute__((packed)) {
            uint16_t mem_pool_id, num_regions;
            uint32_t property_flag, addr_lsw, addr_msw, mem_size_bytes;
        } m = { 3u, 1u, 0u, kAudioIova, kAudioIovaHigh, kDmaTotalBytes };
        (void)aprStartCmd(kAprSvcAsm, 0u, kAsmCmdMapMem, &m, sizeof(m), kAsmRspMapMem);
        break;
    }

    case kAuAsmOpen: {
        struct __attribute__((packed)) {
            uint32_t mode_flags;
            uint16_t sink_endpoint_type, bits_per_sample;
            uint32_t postproc_topo_id, dec_fmt_id;
        } op = { 0u, 0u, 16u, kAsmTopoDefault, gUsePcmV4 ? kAsmFmtPcmV4 : kAsmFmtPcmV2 };
        (void)aprStartCmd(kAprSvcAsm, kAsmPortId, kAsmCmdOpenWriteV3, &op, sizeof(op), 0u);
        break;
    }

    case kAuAdmOpen: {
        struct __attribute__((packed)) {
            uint16_t flags, mode_of_op, ep1, ep2;
            uint32_t topo_id;
            uint16_t num_ch, bit_width;
            uint32_t sample_rate;
            uint8_t  ch_map[8];
        } adm = {
            0x0000u, 1u, kAfePortTertMi2sRx, 0xFFFFu,
            gUseAdmDefault ? kAdmTopoDefault : kAdmTopoNone,
            kAudioChannels, 16u, kAudioRate,
            { 1, 2, 0, 0, 0, 0, 0, 0 }
        };
        (void)aprStartCmd(kAprSvcAdm, kAfePortTertMi2sRx, kAdmCmdDevOpenV5,
                          &adm, sizeof(adm), kAdmRspDevOpenV5);
        break;
    }

    case kAuAdmRoute: {
        struct __attribute__((packed)) {
            uint32_t matrix_id, num_sessions;
            uint16_t session_id, num_copps, copp_id, reserved;
        } rt = { 0u, 1u, kAsmSessionId, 1u, (uint16_t)gAuSnap.copp_id, 0u };
        (void)aprStartCmd(kAprSvcAdm, 0u, kAdmCmdMapRoutings, &rt, sizeof(rt), 0u);
        break;
    }

    case kAuAsmFmt:
        if (gUsePcmV4) {
            struct __attribute__((packed)) {
                uint32_t blk_size;
                uint16_t num_ch, bps;
                uint32_t rate;
                uint16_t is_signed, word_size;
                uint8_t  ch_map[8];
                uint16_t endian, mode;
            } f = { 24u, kAudioChannels, 16u, kAudioRate, 1u, 16u, { 1, 2, 0, 0, 0, 0, 0, 0 }, 0u, 0u };
            (void)aprStartCmd(kAprSvcAsm, kAsmPortId, kAsmCmdFmtUpdateV2, &f, sizeof(f), 0u);
        } else {
            struct __attribute__((packed)) {
                uint32_t blk_size;
                uint16_t num_ch, bps;
                uint32_t rate;
                uint16_t is_signed, word_size;
                uint8_t  ch_map[8];
            } f = { 20u, kAudioChannels, 16u, kAudioRate, 1u, 16u, { 1, 2, 0, 0, 0, 0, 0, 0 } };
            (void)aprStartCmd(kAprSvcAsm, kAsmPortId, kAsmCmdFmtUpdateV2, &f, sizeof(f), 0u);
        }
        break;

    case kAuAsmRun: {
        struct __attribute__((packed)) { uint32_t flags, t_lsw, t_msw; } run = { 0u, 0u, 0u };
        (void)aprStartCmd(kAprSvcAsm, kAsmPortId, kAsmCmdRunV2, &run, sizeof(run), 0u);
        break;
    }
    }
}

} // namespace

/* ============================================================================
 * 4. Exported C Interface (OdinAdspCharger, bsd/dev/odin_audio.c, OdinTier1Runtime)
 * ============================================================================ */

extern "C" void odin_audio_attach_glink(QcomGlink *glink) {
    if (!gAudioLock) gAudioLock = IOLockAlloc();
    PE_parse_boot_argn("odin-audio",  &gEnableAudio, sizeof(gEnableAudio));
    PE_parse_boot_argn("odin-chime",  &gEnableChime, sizeof(gEnableChime));
    PE_parse_boot_argn("odin-i2s-sd", &gI2sSdMode,   sizeof(gI2sSdMode));
    if (gI2sSdMode != 1u && gI2sSdMode != 2u) gI2sSdMode = 2u;

    if (gAudioLock) {
        IOLockLock(gAudioLock);
        gAuSnap.enabled  = gEnableAudio ? 1u : 0u;
        gAuSnap.smmu_cb  = -1;
        gAuSnap.copp_id  = -1;
        gAuSnap.vol_q16  = gVolQ16;
        gAuSnap.vol_below_8db = gVolBelow8;
        IOLockUnlock(gAudioLock);
    }
    if (!gEnableAudio || !glink) return;

    if (!gRingPcm) {
        gRingPcm = static_cast<int16_t *>(IOMallocData(kRingFrames * kAudioFrameBytes));
        if (gRingPcm) memset(gRingPcm, 0, kRingFrames * kAudioFrameBytes);
    }

    gGlink = glink;
    constexpr uint32_t kIntentSize  = 2048u;
    constexpr uint32_t kIntentCount = 8u;
    const QcomGlinkClient client = { onAprState, onAprReceive };

    gAprAudioStore = static_cast<uint8_t *>(IOMallocData(kIntentSize * kIntentCount));
    if (gAprAudioStore) {
        gAprAudioCh = qcom_glink_channel(glink, "apr_audio_svc",
                                         kIntentSize, kIntentCount, gAprAudioStore,
                                         &client, nullptr, 1 /* AP initiates */);
    }
    gAprApps2Store = static_cast<uint8_t *>(IOMallocData(kIntentSize * kIntentCount));
    if (gAprApps2Store) {
        gAprApps2Ch = qcom_glink_channel(glink, "apr_apps2",
                                         kIntentSize, kIntentCount, gAprApps2Store,
                                         &client, nullptr, 0 /* ADSP initiates */);
    }

    setAuStage(kAuWaitApr);
    setAuInfo("waiting for APR GLINK (apr_audio_svc / apr_apps2)");
}

extern "C" void odin_audio_tick(void) {
    stepAudioStateMachine();
}

extern "C" int odin_audio_is_busy(void) {
    if (!gEnableAudio) return 0;
    if (gStage == kAuStreaming) return 1; /* Keep 2 ms GLINK poll cadence for smooth 10 ms periods */
    return (gStage >= kAuWaitQ6Core && gStage < kAuStreaming) ? 1 : 0;
}

extern "C" int odin_audio_write_pcm(const void *data, uint32_t bytes) {
    if (!gRingPcm || !data || bytes < kAudioFrameBytes) return 0;
    uint32_t frames = bytes / kAudioFrameBytes;
    const int16_t *src = static_cast<const int16_t *>(data);

    uint32_t w = __atomic_load_n(&gRingWrite, __ATOMIC_RELAXED);
    uint32_t r = __atomic_load_n(&gRingRead,  __ATOMIC_ACQUIRE);
    if (w - r > kRingFrames) w = r;
    if (frames > kRingFrames) {
        src += (frames - kRingFrames) * 2u;
        frames = kRingFrames;
    }
    uint32_t peak = 0u;
    for (uint32_t i = 0; i < frames; ++i) {
        uint32_t idx = ((w + i) & kRingMask) * 2u;
        int16_t sl = src[i * 2u];
        int16_t sr = src[i * 2u + 1u];
        gRingPcm[idx]      = sl;
        gRingPcm[idx + 1u] = sr;
        uint32_t al = (uint32_t)(sl < 0 ? -(int32_t)sl : (int32_t)sl);
        uint32_t ar = (uint32_t)(sr < 0 ? -(int32_t)sr : (int32_t)sr);
        if (al > peak) peak = al;
        if (ar > peak) peak = ar;
    }
    __atomic_store_n(&gRingWrite, w + frames, __ATOMIC_RELEASE);

    static uint64_t sLastWrMs = 0;
    static uint64_t sWinStartMs = 0;
    static uint64_t sWinFrames = 0;
    uint64_t curMs = nowMs();
    uint32_t gapMs = 0u;
    if (sLastWrMs != 0 && curMs > sLastWrMs) {
        uint64_t d = curMs - sLastWrMs;
        if (d < 500ULL) { /* Within an active stream */
            gapMs = (uint32_t)d;
            sWinFrames += frames;
            if (sWinStartMs == 0) sWinStartMs = sLastWrMs;
        } else {
            sWinStartMs = curMs;
            sWinFrames = frames;
        }
    } else if (sWinStartMs == 0) {
        sWinStartMs = curMs;
        sWinFrames = frames;
    }
    sLastWrMs = curMs;

    uint32_t measuredHz = 0u;
    if (sWinStartMs != 0 && curMs > sWinStartMs + 500ULL) {
        measuredHz = (uint32_t)((sWinFrames * 1000ULL) / (curMs - sWinStartMs));
        if (curMs - sWinStartMs >= 2000ULL) {
            sWinStartMs = curMs;
            sWinFrames = 0u;
        }
    }

    if (gAudioLock) {
        IOLockLock(gAudioLock);
        gAuSnap.ring_writes += frames;
        if (peak > 4u) gAuSnap.ring_nz_writes += frames;
        if (peak > gAuSnap.ring_peak) gAuSnap.ring_peak = peak;
        gAuSnap.wr_calls++;
        gAuSnap.wr_last_frames = frames;
        if (gapMs > gAuSnap.wr_max_gap_ms) gAuSnap.wr_max_gap_ms = gapMs;
        if (measuredHz > 0u) gAuSnap.wr_hz = measuredHz;
        IOLockUnlock(gAudioLock);
    }
    return (int)(frames * kAudioFrameBytes);
}

extern "C" void odin_audio_set_volume(uint32_t below_eighths_db, uint32_t muted) {
    uint32_t db = below_eighths_db / 8u;
    uint32_t q16 = (muted || db >= 48u) ? 0u : kDbAttenQ16[db];
    __atomic_store_n(&gVolBelow8, below_eighths_db, __ATOMIC_RELEASE);
    __atomic_store_n(&gMuted,     muted ? 1u : 0u,  __ATOMIC_RELEASE);
    __atomic_store_n(&gVolQ16,    q16,              __ATOMIC_RELEASE);
    __atomic_store_n(&gVolDirty,  1u,               __ATOMIC_RELEASE);

    if (gAudioLock) {
        IOLockLock(gAudioLock);
        gAuSnap.vol_q16       = q16;
        gAuSnap.vol_below_8db = below_eighths_db;
        gAuSnap.muted         = muted ? 1u : 0u;
        gAuSnap.vol_ioctls++;
        IOLockUnlock(gAudioLock);
    }
}

extern "C" void odin_audio_trigger_chime(uint32_t duration_ms) {
    if (duration_ms < 50u) duration_ms = 50u;
    if (duration_ms > 5000u) duration_ms = 5000u;
    uint32_t frames = (duration_ms * kAudioRate) / 1000u;
    gChimePhaseL = 0u;
    gChimePhaseR = 0u;
    gChimeFramesTotal = frames;
    __atomic_store_n(&gChimeFramesLeft, frames, __ATOMIC_RELEASE);
}

extern "C" void odin_audio_get_snapshot(OdinAudioSnapshot *out) {
    if (!out) return;
    if (!gAudioLock) {
        memset(out, 0, sizeof(*out));
        return;
    }
    IOLockLock(gAudioLock);
    *out = gAuSnap;
    IOLockUnlock(gAudioLock);
}

