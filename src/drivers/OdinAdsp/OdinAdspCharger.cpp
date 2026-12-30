/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Xiaomi MIX 4 (SM8350 / odin) ADSP PIL + PMIC GLINK (PMIC_RTR_ADSP_APPS)
 * + Xiaomi 120W 2S Fast Charging Runtime.
 *
 * Boots MIX 4's stock signed adsp.mdt (PAS_ID=1) from UFS LUN 4 modem_a (or modem_b)
 * into the reserved pil_adsp_region@86100000 (57 MiB, outside XNU RAM) via TrustZone
 * PAS SCM, brings up SMEM/SMP2P/IPCC/GLINK, and talks to ADSP charger_pd on
 * PMIC_RTR_ADSP_APPS (PM8350B + dual parallel SMB1396 2S charge pumps).
 *
 * Boot arguments:
 *   odin-adsp=0        Disable ADSP PIL & charger completely
 *   odin-adsp-delay=S  Seconds to wait before starting ADSP PIL (default: 4)
 *   odin-120w=0        Disable Xiaomi XM_PROP_PD_VERIFED=1 fast-charge unlock
 */

#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <stdarg.h>

extern "C" {
boolean_t pmap_valid_address(uint64_t addr);
bool polaris_ufs_read_lun4(uint64_t lba, uint32_t blocks, void *dst);
int sweet_rpmh_write(const char *res, unsigned n, const uint32_t *offsets, const uint32_t *values);
kern_return_t kernel_thread_start_priority(thread_continue_t continuation, void *parameter, integer_t priority, thread_t *new_thread);
extern volatile uint32_t polaris_fb_power_off;

#include "FatVolume.h"
#include "QcomMdt.h"
#include "QcomSmem.h"
#include "QcomSmp2p.h"
#include "QcomQmp.h"
#include "QcomGlink.h"
#include "QcomRpmh.h"
#include "OdinAdspCharger.h"
#include "OdinAdspAudio.h"
}

namespace {

/* ---- SM8350 / MIX 4 (odin) hardware facts from live-fdt.dtb ---- */
constexpr uint64_t kSmemBase        = 0x80900000ULL;
constexpr uint64_t kSmemSize        = 0x00200000ULL;
constexpr uint64_t kCmdDbBase       = 0x80860000ULL;
constexpr uint64_t kCmdDbSize       = 0x00020000ULL;
constexpr uint64_t kMutexBase       = 0x01f43000ULL; /* TCSR hwlock@1f40000 + 3*0x1000 */
constexpr uint64_t kIpccBase        = 0x00408000ULL;
constexpr uint64_t kAossQmpBase     = 0x0c300000ULL;
constexpr uint64_t kAdspBase        = 0x86100000ULL; /* pil_adsp_region@86100000 */
constexpr uint64_t kAdspSize        = 0x03900000ULL; /* 57 MiB */

constexpr uint32_t kPasAdsp         = 1u;
constexpr uint16_t kRemotePid       = 2u;            /* ADSP */
constexpr uint16_t kItemSmp2pIn     = 443u;          /* 0x1bb */
constexpr uint16_t kItemSmp2pOut    = 429u;          /* 0x1ad */
constexpr uint16_t kItemCrash       = 423u;          /* 0x1a7 */
constexpr uint16_t kItemGlinkDesc   = 478u;
constexpr uint16_t kItemGlinkTx     = 479u;
constexpr uint16_t kItemGlinkRx     = 480u;
constexpr uint32_t kGlinkFifoBytes  = 0x4000u;

constexpr uint32_t kSmp2pFatal      = 1u << 0;
constexpr uint32_t kSmp2pReady      = 1u << 1;
constexpr uint32_t kSmp2pHandover   = 1u << 2;

/* IPCC registers (qcom-ipcc.c) */
constexpr uint32_t kIpccConfig      = 0x08u;
constexpr uint32_t kIpccClearOnRd   = 1u << 0;
constexpr uint32_t kIpccSend        = 0x0cu;
constexpr uint32_t kIpccRecvId      = 0x10u;
constexpr uint32_t kIpccRecvEnable  = 0x14u;
constexpr uint32_t kIpccRecvDisable = 0x18u;
constexpr uint32_t kIpccRecvClear   = 0x1cu;
constexpr uint32_t kIpccNone        = 0xffffffffu;

constexpr uint32_t kClientAop       = 0u;
constexpr uint32_t kClientLpass     = 3u;
constexpr uint32_t kSigGlinkQmp     = 0u;
constexpr uint32_t kSigSmp2p        = 2u;

static inline uint32_t ipccId(uint32_t client, uint32_t sig) {
    return (client << 16) | (sig & 0xffffu);
}

/* SM8350 TrustZone PAS SMC (verified in OdinAdrenoCore.c) */
constexpr uint64_t kScm64           = 1ULL << 30;
constexpr uint64_t kScmSip          = 2ULL << 24;
constexpr uint64_t kScmSvcPil       = 2ULL;
constexpr uint64_t kScmPasInit      = kScm64 | kScmSip | (kScmSvcPil << 8) | 1ULL;
constexpr uint64_t kScmPasMemSetup  = kScm64 | kScmSip | (kScmSvcPil << 8) | 2ULL;
constexpr uint64_t kScmPasAuthReset = kScm64 | kScmSip | (kScmSvcPil << 8) | 5ULL;
constexpr uint64_t kScmPasShutdown  = kScm64 | kScmSip | (kScmSvcPil << 8) | 6ULL;

/* PMIC GLINK charger_pd & UCSI protocol (from stock odin-r-oss) */
constexpr uint32_t kMsgOwnerBc      = 32778u;
constexpr uint32_t kMsgOwnerUc      = 32779u; /* 0x800b: UCSI PPM */
constexpr uint32_t kMsgTypeReqResp  = 1u;
constexpr uint32_t kMsgTypeNotify   = 2u;
constexpr uint32_t kOpSetNotify     = 0x04u;
constexpr uint32_t kOpNotifyInd     = 0x07u;
constexpr uint32_t kOpBattGet       = 0x30u;
constexpr uint32_t kOpBattSet       = 0x31u;
constexpr uint32_t kOpUsbGet        = 0x32u;
constexpr uint32_t kOpUsbSet        = 0x33u;
constexpr uint32_t kOpXmGet         = 0x50u;
constexpr uint32_t kOpXmSet         = 0x51u;
constexpr uint32_t kOpUcsiRead      = 0x11u;
constexpr uint32_t kOpUcsiWrite     = 0x12u;
constexpr uint32_t kOpUcsiNotify    = 0x13u;

/* Standard QTI battery_property_id on odin */
constexpr uint32_t kBattStatus      = 0u;
constexpr uint32_t kBattHealth      = 1u;
constexpr uint32_t kBattPresent     = 2u;
constexpr uint32_t kBattChgType     = 3u;
constexpr uint32_t kBattCapacity    = 4u;
constexpr uint32_t kBattVoltNow     = 7u;
constexpr uint32_t kBattCurrNow     = 9u;
constexpr uint32_t kBattFccLim      = 10u;
constexpr uint32_t kBattFccLimMax   = 11u;
constexpr uint32_t kBattTemp        = 13u;
constexpr uint32_t kBattCycleCount  = 16u;
constexpr uint32_t kBattFullDesign  = 17u;
constexpr uint32_t kBattFull        = 18u;
constexpr uint32_t kBattTtfAvg      = 20u;
constexpr uint32_t kBattTteAvg      = 21u;

/* Standard QTI usb_property_id on odin */
constexpr uint32_t kUsbOnline       = 0u;
constexpr uint32_t kUsbVoltNow      = 1u;
constexpr uint32_t kUsbCurrNow      = 3u;
constexpr uint32_t kUsbCurrMax      = 4u;
constexpr uint32_t kUsbIcl          = 5u;
constexpr uint32_t kUsbType         = 6u;
constexpr uint32_t kUsbAdapType     = 7u;
constexpr uint32_t kUsbRealType     = 11u;

/* Xiaomi MIX 4 (odin) xm_property_id:
 * AUTH=3 and CHIP_OK=4 are before all #ifdefs; higher indices have constant
 * relative offsets from R = XM_PROP_REAL_TYPE (no #ifdefs from SMB1396..SPORT):
 *   R - 22: MASTER_SMB1396_ONLINE, R - 21: MASTER_SMB1396_IIN
 *   R - 20: SLAVE_SMB1396_ONLINE,  R - 19: SLAVE_SMB1396_IIN
 *   R +  0: REAL_TYPE              R +  1: VERIFY_PROCESS
 *   R +  2: VDM_CHARGER_VERSION    R +  3: VDM_CHARGER_VOLTAGE
 *   R +  4: VDM_CHARGER_TEMP       R +  5: VDM_SESSION_SEED
 *   R +  6: VDM_AUTHENTICATION     R +  7: VDM_VERIFIED
 *   R +  8: VDM_REMOVE_COMP        R + 10: CURRENT_STATE (31=SNK_Ready)
 *   R + 11: ADAPTER_ID             R + 12: ADAPTER_SVID (0x2717=Xiaomi)
 *   R + 13: PD_VERIFED             R + 14: PDO2
 *   R + 15: UVDM_STATE             R + 17: FASTCHGMODE
 *   R + 18: APDO_MAX               R + 28: FB_BLANK_STATE
 */
constexpr uint32_t kXmAuthentic     = 3u;
constexpr uint32_t kXmChipOk        = 4u;
constexpr uint32_t kXmScanMax       = 116u;
constexpr int32_t  kXiaomiSvid      = 0x2717;

/* Logical tags for dynamic XM properties in kReads[] */
constexpr uint32_t kXmTagRealType   = 0x1000u;
constexpr uint32_t kXmTagCurState   = 0x1001u;
constexpr uint32_t kXmTagAdapId     = 0x1002u;
constexpr uint32_t kXmTagAdapSvid   = 0x1003u;
constexpr uint32_t kXmTagPdVerified = 0x1010u;
constexpr uint32_t kXmTagPdo2       = 0x1011u;
constexpr uint32_t kXmTagFastChg    = 0x1012u;
constexpr uint32_t kXmTagApdoMax    = 0x1013u;
constexpr uint32_t kXmTagSmbMOn     = 0x1014u;
constexpr uint32_t kXmTagSmbMIin    = 0x1015u;
constexpr uint32_t kXmTagSmbSOn     = 0x1016u;
constexpr uint32_t kXmTagSmbSIin    = 0x1017u;
constexpr uint32_t kXmTagBqBusCurr  = 0x1018u;
constexpr uint32_t kXmTagBqSlvCurr  = 0x1019u;
constexpr uint32_t kXmTagBqBusVolt  = 0x101au;

/* Linux 5.4 power_supply_usb_type */
constexpr int32_t kUsbTypePd        = 6;
constexpr int32_t kUsbTypePdPps     = 8;

/* Stages */
enum OdinAdspStage {
    kStageNone       = 0,
    kStageMapped     = 1,
    kStageSurveyed   = 2,
    kStageFirmware   = 3,
    kStageSmp2p      = 4,
    kStageDoorbells  = 5,
    kStageQmp        = 6,
    kStageRails      = 7,
    kStageMeta       = 8,
    kStageInitImg    = 9,
    kStageMemSetup   = 10,
    kStageSegments   = 11,
    kStageAuthReset  = 12,
    kStageReady      = 13,
    kStageGlink      = 14,
    kStagePmicUp     = 15,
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

static void unmapWindow(Window &w) {
    if (w.map) w.map->release();
    w.map = nullptr;
    w.va = nullptr;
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

static inline uint32_t le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline uint64_t le64(const uint8_t *p) {
    return (uint64_t)le32(p) | ((uint64_t)le32(p + 4) << 32);
}

static inline void putLe32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)((v >> 8) & 0xffu);
    p[2] = (uint8_t)((v >> 16) & 0xffu);
    p[3] = (uint8_t)((v >> 24) & 0xffu);
}

static uint64_t nowMs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000ULL;
}

static void cleanToPoc(const void *start, size_t len) {
    uint64_t ctr = 0;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const uintptr_t line = (uintptr_t)4u << ((ctr >> 16) & 15u);
    const uintptr_t beg = reinterpret_cast<uintptr_t>(start) & ~(line - 1u);
    const uintptr_t end = reinterpret_cast<uintptr_t>(start) + len;
    for (uintptr_t a = beg; a < end; a += line) {
        __asm__ volatile("dc civac, %0" :: "r"(a) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

static void copyOutVolatile(volatile uint8_t *to, const uint8_t *from, uint64_t n) {
    while (n && (reinterpret_cast<uintptr_t>(to) & 7u)) {
        *to++ = *from++;
        --n;
    }
    for (; n >= 8u; n -= 8u, to += 8u, from += 8u) {
        uint64_t v = 0;
        memcpy(&v, from, 8u);
        *reinterpret_cast<volatile uint64_t *>(to) = v;
    }
    while (n--) *to++ = *from++;
}

static void zeroOutVolatile(volatile uint8_t *to, uint64_t n) {
    while (n && (reinterpret_cast<uintptr_t>(to) & 7u)) {
        *to++ = 0;
        --n;
    }
    for (; n >= 8u; n -= 8u, to += 8u) {
        *reinterpret_cast<volatile uint64_t *>(to) = 0;
    }
    while (n--) *to++ = 0;
}

/* ---- Global state ---- */
static IOLock *gSnapLock = nullptr;
static OdinAdspBatterySnapshot gSnap = {};
static bool gStarted = false;
static uint32_t gEnableAdsp = 1u;
static uint32_t gEnable120W = 1u;
static uint32_t gStartDelaySec = 4u;

static Window gSmemW = {}, gMutexW = {}, gIpccW = {}, gAossW = {};
static QcomSmem gSmem = {};
static QcomSmemPartition gPart = {};
static bool gHavePart = false;
static QcomSmp2p gSmp2p = {};
static QcomQmp gQmp = {};
static QcomGlink gGlink = {};
static bool gGlinkStarted = false;
static bool gVotedRails = false;
static bool gHandedOver = false;
static uint32_t gSlaveBits = 0;

static void setInfo(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void setInfo(const char *fmt, ...) {
    char buf[96];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    IOLog("ODIN_ADSP: %s\n", buf);
    if (gSnapLock) {
        IOLockLock(gSnapLock);
        strlcpy(gSnap.info, buf, sizeof(gSnap.info));
        IOLockUnlock(gSnapLock);
    }
}

static void setStage(int32_t st, int32_t err = 0) {
    if (gSnapLock) {
        IOLockLock(gSnapLock);
        gSnap.stage = st;
        if (err) gSnap.error = err;
        IOLockUnlock(gSnapLock);
    }
}

/* ---- LUN 4 GPT + FAT32 modem_a/modem_b reader ---- */
struct Lun4Partition {
    uint64_t first_lba;
    uint64_t blocks;
    uint64_t cached_lba;
    uint8_t block[4096];
};

static bool gptNameMatches(const uint8_t *utf16, const char *ascii) {
    for (unsigned i = 0; i < 36; ++i) {
        uint16_t ch = (uint16_t)utf16[i * 2] | ((uint16_t)utf16[i * 2 + 1] << 8);
        char want = ascii[i];
        if (ch == 0 && want == '\0') return true;
        if (ch == 0 || want == '\0') return false;
        char c = (ch < 128) ? (char)ch : '?';
        if (c >= 'A' && c <= 'Z') c = (char)(c - 'A' + 'a');
        char w = want;
        if (w >= 'A' && w <= 'Z') w = (char)(w - 'A' + 'a');
        if (c != w) return false;
    }
    return false;
}

static bool findLun4Partition(const char *name, uint64_t *firstOut, uint64_t *blocksOut) {
    uint8_t *blk = static_cast<uint8_t *>(IOMallocData(4096));
    if (!blk) return false;

    bool found = false;
    if (polaris_ufs_read_lun4(1ULL, 1u, blk) && memcmp(blk, "EFI PART", 8) == 0) {
        const uint64_t entriesLba = le64(blk + 72);
        uint32_t numEntries = le32(blk + 80);
        const uint32_t entrySize = le32(blk + 84);
        if (numEntries > 256u) numEntries = 256u;
        if (entrySize >= 128u && entrySize <= 512u && (4096u % entrySize) == 0u) {
            const uint32_t perBlk = 4096u / entrySize;
            const uint32_t totalBlks = (numEntries + perBlk - 1u) / perBlk;
            for (uint32_t b = 0; b < totalBlks && !found; ++b) {
                if (!polaris_ufs_read_lun4(entriesLba + b, 1u, blk)) break;
                for (uint32_t e = 0; e < perBlk && (b * perBlk + e) < numEntries; ++e) {
                    const uint8_t *ent = blk + e * entrySize;
                    bool zeroGuid = true;
                    for (unsigned k = 0; k < 16; ++k) {
                        if (ent[k] != 0) { zeroGuid = false; break; }
                    }
                    if (zeroGuid) continue;
                    if (gptNameMatches(ent + 56, name)) {
                        uint64_t first = le64(ent + 32);
                        uint64_t last  = le64(ent + 40);
                        if (last >= first) {
                            *firstOut = first;
                            *blocksOut = last - first + 1ULL;
                            found = true;
                            break;
                        }
                    }
                }
            }
        }
    }
    IOFreeData(blk, 4096);
    return found;
}

static int lun4PartRead(void *ctx, uint64_t offset, void *to, size_t length) {
    Lun4Partition *p = static_cast<Lun4Partition *>(ctx);
    uint8_t *out = static_cast<uint8_t *>(to);
    while (length) {
        const uint64_t lba = offset / 4096ULL;
        const size_t within = (size_t)(offset % 4096ULL);
        if (lba >= p->blocks) return -1;
        if (within == 0 && length >= 4096u) {
            uint32_t n = (uint32_t)(length / 4096u);
            if (n > 32u) n = 32u; /* polaris_ufs_read_lun4 cap */
            if (lba + n > p->blocks) n = (uint32_t)(p->blocks - lba);
            if (!polaris_ufs_read_lun4(p->first_lba + lba, n, out)) return -1;
            const size_t bytes = (size_t)n * 4096u;
            out += bytes;
            offset += bytes;
            length -= bytes;
            continue;
        }
        if (p->cached_lba != lba) {
            p->cached_lba = UINT64_MAX;
            if (!polaris_ufs_read_lun4(p->first_lba + lba, 1u, p->block)) return -1;
            p->cached_lba = lba;
        }
        size_t take = 4096u - within;
        if (take > length) take = length;
        memcpy(out, p->block + within, take);
        out += take;
        offset += take;
        length -= take;
    }
    return 0;
}

struct ModemAdspImage {
    Lun4Partition *part;
    FatVolume *vol;
    QcomMdtSplit split;
    FatFile piece[QCOM_MDT_MAX_SEGMENTS];
    bool joined;
    uint64_t size;
    QcomMdtImage mdt;
    IOBufferMemoryDescriptor *meta;
};

static int mdtPieceRead(void *ctx, unsigned piece, uint64_t offset, void *to, size_t length) {
    ModemAdspImage *img = static_cast<ModemAdspImage *>(ctx);
    return fat_read(img->vol, &img->piece[piece], offset, to, length);
}

static int mdtImageRead(void *ctx, uint64_t offset, void *to, size_t length) {
    ModemAdspImage *img = static_cast<ModemAdspImage *>(ctx);
    if (img->joined) {
        if (offset > img->piece[0].size || length > img->piece[0].size - offset) return -1;
        return fat_read(img->vol, &img->piece[0], offset, to, length) ? -1 : 0;
    }
    return qcom_mdt_split_read(&img->split, mdtPieceRead, img, offset, to, length) ? -1 : 0;
}

static void releaseAdspImage(ModemAdspImage &img) {
    if (img.meta) { img.meta->release(); img.meta = nullptr; }
    if (img.vol)  { IOFreeData(img.vol, sizeof(FatVolume)); img.vol = nullptr; }
    if (img.part) { IOFreeData(img.part, sizeof(Lun4Partition)); img.part = nullptr; }
}

static int openAdspFromModem(ModemAdspImage &img) {
    memset(&img, 0, sizeof(img));
    img.part = static_cast<Lun4Partition *>(IOMallocData(sizeof(Lun4Partition)));
    img.vol  = static_cast<FatVolume *>(IOMallocData(sizeof(FatVolume)));
    if (!img.part || !img.vol) { releaseAdspImage(img); return -12; }

    static const char *const kNames[2] = { "modem_a", "modem_b" };
    bool mounted = false;
    const char *usedName = nullptr;
    for (unsigned attempt = 0; attempt < 25 && !mounted; ++attempt) {
        for (unsigned i = 0; i < 2 && !mounted; ++i) {
            uint64_t first = 0, blocks = 0;
            if (!findLun4Partition(kNames[i], &first, &blocks)) continue;
            img.part->first_lba = first;
            img.part->blocks = blocks;
            img.part->cached_lba = UINT64_MAX;
            if (fat_mount(img.vol, blocks * 4096ULL, lun4PartRead, img.part) == FatOk) {
                mounted = true;
                usedName = kNames[i];
                break;
            }
        }
        if (!mounted) IOSleep(1000);
    }
    if (!mounted) { releaseAdspImage(img); return -2; }

    FatFile hdr = {};
    int rc = fat_open(img.vol, "image/adsp.b00", &hdr);
    if (rc == FatNotFound) rc = fat_open(img.vol, "image/adsp.mdt", &hdr);
    if (rc == FatNotFound) {
        rc = fat_open(img.vol, "image/adsp.mbn", &hdr);
        if (rc == FatOk && hdr.size >= 52u) {
            img.joined = true;
            img.piece[0] = hdr;
            img.size = hdr.size;
        }
    }
    if (rc != FatOk) { releaseAdspImage(img); return -3; }

    if (!img.joined) {
        if (hdr.size < 52u || hdr.size > 1024u * 1024u) { releaseAdspImage(img); return -4; }
        const uint32_t hdrBytes = hdr.size > 65536u ? 65536u : hdr.size;
        uint8_t *copy = static_cast<uint8_t *>(IOMallocData(hdrBytes));
        if (!copy) { releaseAdspImage(img); return -12; }
        int rdRc = fat_read(img.vol, &hdr, 0, copy, hdrBytes);
        int spRc = (rdRc == FatOk) ? qcom_mdt_split(&img.split, copy, hdrBytes) : -1;
        IOFreeData(copy, hdrBytes);
        if (rdRc != FatOk || spRc != QcomMdtOk) { releaseAdspImage(img); return -5; }

        char path[48];
        for (unsigned i = 0; i < img.split.count; ++i) {
            if (!img.split.piece[i].size) continue;
            if (i == 0) { img.piece[0] = hdr; continue; }
            snprintf(path, sizeof(path), "image/adsp.b%02u", i);
            if (fat_open(img.vol, path, &img.piece[i]) != FatOk ||
                img.piece[i].size < img.split.piece[i].size) {
                releaseAdspImage(img);
                return -6;
            }
        }
        img.size = img.split.size;
    }

    if (qcom_mdt_parse(&img.mdt, img.size, mdtImageRead, &img) != QcomMdtOk) {
        releaseAdspImage(img);
        return -7;
    }

    setInfo("opened %s/image/adsp (%u KiB, %u segs, reloc=%u)",
            usedName, (unsigned)(img.size >> 10), img.mdt.count, img.mdt.relocatable);
    if (gSnapLock) {
        IOLockLock(gSnapLock);
        gSnap.adsp_kib = (uint32_t)(img.size >> 10);
        IOLockUnlock(gSnapLock);
    }
    return 0;
}

/* ---- SMEM + TCSR Mutex 3 ---- */
static bool lockSmem() {
    for (unsigned i = 0; i < 2000; ++i) {
        wr32(gMutexW, 0, 1u);
        if (rd32(gMutexW, 0) == 1u) return true;
        IODelay(10);
    }
    return false;
}

static void unlockSmem() {
    wr32(gMutexW, 0, 0u);
}

static int allocSmemItem(uint16_t item, uint32_t size) {
    if (!gHavePart) return -2;
    if (!lockSmem()) return -16;
    const int rc = qcom_smem_alloc(&gSmem, &gPart, item, size);
    unlockSmem();
    return (rc == QcomSmemExists) ? 0 : rc;
}

static volatile uint8_t *findSmemItem(uint16_t id, uint32_t *sizeOut) {
    if (!gHavePart) return nullptr;
    uint32_t at = 0, bytes = 0;
    if (qcom_smem_find(&gSmem, &gPart, id, &at, &bytes) != QcomSmemOk) return nullptr;
    if (sizeOut) *sizeOut = bytes;
    return gSmemW.va + at;
}

static void readCrashReason(char *out, size_t cap) {
    out[0] = '\0';
    QcomSmemPartition glob = {};
    uint32_t at = 0, bytes = 0;
    if (qcom_smem_partition(&gSmem, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &glob) != QcomSmemOk ||
        qcom_smem_find(&gSmem, &glob, kItemCrash, &at, &bytes) != QcomSmemOk || !bytes) {
        return;
    }
    size_t n = 0;
    for (; n < cap - 1 && n < bytes; ++n) {
        char c = (char)gSmemW.va[at + n];
        if (!c) break;
        out[n] = (c >= 32 && c < 127) ? c : '.';
    }
    out[n] = '\0';
}

/* ---- IPCC doorbells (polled cleanly from ADSP thread) ---- */
static void ringIpcc(uint32_t client, uint32_t sig) {
    wr32(gIpccW, kIpccSend, ipccId(client, sig));
}

static void kickAop(void *) { ringIpcc(kClientAop, kSigGlinkQmp); }
static void kickGlink(void *) { ringIpcc(kClientLpass, kSigGlinkQmp); }
static void kickSmp2p() { ringIpcc(kClientLpass, kSigSmp2p); }

static void initDoorbells() {
    const uint32_t sigs[3] = {
        ipccId(kClientLpass, kSigSmp2p),
        ipccId(kClientLpass, kSigGlinkQmp),
        ipccId(kClientAop,   kSigGlinkQmp),
    };
    uint32_t cfg = rd32(gIpccW, kIpccConfig);
    if (cfg & kIpccClearOnRd) wr32(gIpccW, kIpccConfig, cfg & ~kIpccClearOnRd);
    for (unsigned i = 0; i < 3; ++i) wr32(gIpccW, kIpccRecvDisable, sigs[i]);
    for (unsigned n = 0; n < 32; ++n) {
        uint32_t id = rd32(gIpccW, kIpccRecvId);
        if (id == kIpccNone) break;
        wr32(gIpccW, kIpccRecvClear, id);
    }
    for (unsigned i = 0; i < 3; ++i) wr32(gIpccW, kIpccRecvEnable, sigs[i]);
}

static uint32_t drainDoorbells() {
    uint32_t bits = 0;
    for (unsigned n = 0; n < 32; ++n) {
        uint32_t id = rd32(gIpccW, kIpccRecvId);
        if (id == kIpccNone) break;
        wr32(gIpccW, kIpccRecvClear, id);
        if (id == ipccId(kClientLpass, kSigSmp2p)) bits |= 1u;
        else if (id == ipccId(kClientLpass, kSigGlinkQmp)) bits |= 2u;
        else if (id == ipccId(kClientAop, kSigGlinkQmp)) bits |= 4u;
    }
    return bits;
}

/* ---- RPMh proxy votes via XNU's sweet_rpmh_write ---- */
static void voteProxyRails(bool on) {
    if (!on) {
        if (!gVotedRails) return;
        uint32_t off = 0, val = 0;
        (void)sweet_rpmh_write("lcx.lvl", 1, &off, &val);
        (void)sweet_rpmh_write("lmx.lvl", 1, &off, &val);
        gVotedRails = false;
        IOLog("ODIN_ADSP: lcx/lmx proxy votes cleared\n");
        return;
    }
    Window dbW = {};
    uint8_t *copy = static_cast<uint8_t *>(IOMallocData(kCmdDbSize));
    uint32_t lcxIdx = 0, lmxIdx = 0;
    bool ok = false;
    if (copy && mapWindow(dbW, kCmdDbBase, kCmdDbSize)) {
        for (uint64_t i = 0; i < kCmdDbSize; i += 4) {
            uint32_t w = rd32(dbW, i);
            memcpy(copy + i, &w, 4);
        }
        unmapWindow(dbW);
        QcomRpmhResource lcx = {}, lmx = {};
        if (qcom_cmd_db_find(copy, kCmdDbSize, "lcx.lvl", &lcx) == QcomRpmhOk &&
            qcom_cmd_db_find(copy, kCmdDbSize, "lmx.lvl", &lmx) == QcomRpmhOk &&
            qcom_rpmh_level_index(&lcx, 0xffffffffu, &lcxIdx) == QcomRpmhOk &&
            qcom_rpmh_level_index(&lmx, 0xffffffffu, &lmxIdx) == QcomRpmhOk) {
            ok = true;
        }
    }
    if (copy) IOFreeData(copy, kCmdDbSize);
    if (!ok) {
        IOLog("ODIN_ADSP: cmd-db lcx/lmx lookup failed (continuing with boot rail state)\n");
        return;
    }
    uint32_t off = 0;
    int rc1 = sweet_rpmh_write("lcx.lvl", 1, &off, &lcxIdx);
    int rc2 = sweet_rpmh_write("lmx.lvl", 1, &off, &lmxIdx);
    gVotedRails = (rc1 == 0 || rc2 == 0);
    IOLog("ODIN_ADSP: proxy rails lcx.lvl=%u(rc=%d) lmx.lvl=%u(rc=%d)\n", lcxIdx, rc1, lmxIdx, rc2);
}

/* ---- TrustZone PAS SMC ---- */
static int64_t scmCall(const char *what, uint64_t fid, uint64_t argDesc,
                       uint64_t a0, uint64_t a1, uint64_t a2, uint64_t *ansOut) {
    IOLog("ODIN_ADSP: smc %s fid=%#llx a0=%#llx a1=%#llx a2=%#llx\n",
          what, (unsigned long long)fid, (unsigned long long)a0,
          (unsigned long long)a1, (unsigned long long)a2);
    for (unsigned retry = 0; retry < 50; ++retry) {
        uint64_t session = 0;
        bool busy = false;
        for (unsigned iter = 0; iter < 200000; ++iter) {
            register uint64_t x0 __asm__("x0") = (iter == 0) ? fid : 1ULL; /* 1 = SCM_INTERRUPTED */
            register uint64_t x1 __asm__("x1") = argDesc;
            register uint64_t x2 __asm__("x2") = a0;
            register uint64_t x3 __asm__("x3") = a1;
            register uint64_t x4 __asm__("x4") = a2;
            register uint64_t x5 __asm__("x5") = 0;
            register uint64_t x6 __asm__("x6") = session;
            register uint64_t x7 __asm__("x7") = 0;

            __asm__ volatile("smc #0"
                             : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3),
                               "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
                             :
                             : "x8", "x9", "x10", "x11", "x12", "x13",
                               "x14", "x15", "x16", "x17", "memory");
            session = x6;
            const int64_t rc = (int64_t)x0;
            if (rc == 1) {
                if ((iter & 1023u) == 1023u) IODelay(10);
                continue;
            }
            if (rc == -18 || rc == -13) { /* QCOM_SCM_V2_EBUSY */
                busy = true;
                break;
            }
            if (ansOut) *ansOut = x1;
            IOLog("ODIN_ADSP: smc %s -> rc=%lld x1=%#llx (iters=%u retries=%u)\n",
                  what, (long long)rc, (unsigned long long)x1, iter + 1u, retry);
            return rc;
        }
        if (!busy) {
            IOLog("ODIN_ADSP: smc %s timed out in interrupted loop\n", what);
            return -60;
        }
        IOSleep(10);
    }
    return -16;
}

/* ---- SMP2P service ---- */
static void serviceSmp2p() {
    if (!gSmp2p.in) {
        volatile uint8_t *in = findSmemItem(kItemSmp2pIn, nullptr);
        if (!in) return;
        gSmp2p.in = reinterpret_cast<volatile uint32_t *>(in);
    }
    uint32_t val = 0, chg = 0;
    if (qcom_smp2p_service(&gSmp2p, "slave-kernel", &val, &chg)) {
        kickSmp2p();
    }
    if (val != gSlaveBits) {
        IOLog("ODIN_ADSP: smp2p slave-kernel %#x -> %#x\n", gSlaveBits, val);
        gSlaveBits = val;
        if (gSnapLock) {
            IOLockLock(gSnapLock);
            gSnap.slave_bits = (int32_t)val;
            IOLockUnlock(gSnapLock);
        }
    }
    if ((val & kSmp2pHandover) && !gHandedOver) {
        gHandedOver = true;
        IOLog("ODIN_ADSP: handover received, dropping proxy rails\n");
        voteProxyRails(false);
    }
    if (chg & val & kSmp2pFatal) {
        char crash[80];
        readCrashReason(crash, sizeof(crash));
        setInfo("ADSP FATAL: %s", crash[0] ? crash : "(no reason)");
    }
}

/* ---- PMIC_RTR_ADSP_APPS Battmgr & Xiaomi 120W State Machine ---- */
struct ReadSpec {
    uint32_t opcode;
    uint32_t prop;
    bool slow;
    bool needXmLayout;
};

static const ReadSpec kReads[] = {
    /* Fast battery reads */
    { kOpBattGet, kBattStatus,      false, false },
    { kOpBattGet, kBattPresent,     false, false },
    { kOpBattGet, kBattChgType,     false, false },
    { kOpBattGet, kBattCapacity,    false, false },
    { kOpBattGet, kBattVoltNow,     false, false },
    { kOpBattGet, kBattCurrNow,     false, false },
    { kOpBattGet, kBattFccLim,      false, false },
    { kOpBattGet, kBattFccLimMax,   true,  false },
    { kOpBattGet, kBattTemp,        false, false },
    /* Fast USB reads */
    { kOpUsbGet,  kUsbOnline,       false, false },
    { kOpUsbGet,  kUsbVoltNow,      false, false },
    { kOpUsbGet,  kUsbCurrNow,      false, false },
    { kOpUsbGet,  kUsbCurrMax,      false, false },
    { kOpUsbGet,  kUsbIcl,          false, false },
    { kOpUsbGet,  kUsbType,         false, false },
    { kOpUsbGet,  kUsbAdapType,     false, false },
    { kOpUsbGet,  kUsbRealType,     false, false },
    /* Always-safe Xiaomi reads (indices 3 and 4) */
    { kOpXmGet,   kXmAuthentic,     false, false },
    { kOpXmGet,   kXmChipOk,        true,  false },
    /* Dynamic Xiaomi MIX 4 120W dual-SMB1396 & MiPPS reads (active once R discovered) */
    { kOpXmGet,   kXmTagRealType,   false, true  },
    { kOpXmGet,   kXmTagCurState,   false, true  },
    { kOpXmGet,   kXmTagAdapId,     false, true  },
    { kOpXmGet,   kXmTagAdapSvid,   false, true  },
    { kOpXmGet,   kXmTagPdVerified, false, true  },
    { kOpXmGet,   kXmTagPdo2,       false, true  },
    { kOpXmGet,   kXmTagFastChg,    false, true  },
    { kOpXmGet,   kXmTagApdoMax,    false, true  },
    { kOpXmGet,   kXmTagSmbMOn,     false, true  },
    { kOpXmGet,   kXmTagSmbMIin,    false, true  },
    { kOpXmGet,   kXmTagSmbSOn,     false, true  },
    { kOpXmGet,   kXmTagSmbSIin,    false, true  },
    { kOpXmGet,   kXmTagBqBusCurr,  false, true  },
    { kOpXmGet,   kXmTagBqSlvCurr,  false, true  },
    { kOpXmGet,   kXmTagBqBusVolt,  false, true  },
    /* Slow battery reads */
    { kOpBattGet, kBattHealth,      true,  false },
    { kOpBattGet, kBattCycleCount,  true,  false },
    { kOpBattGet, kBattFullDesign,  true,  false },
    { kOpBattGet, kBattFull,        true,  false },
    { kOpBattGet, kBattTtfAvg,      true,  false },
    { kOpBattGet, kBattTteAvg,      true,  false },
};
constexpr unsigned kReadCount = (unsigned)(sizeof(kReads) / sizeof(kReads[0]));

struct PendingWrite {
    uint32_t opcode;
    uint32_t prop;
    uint32_t value;
    uint8_t  is_ss_auth;    /* 1: send 32-byte xm_ss_auth_resp_msg with data[4] */
    uint32_t ss_data[4];
    uint32_t settle_ms;
};

static QcomGlinkChannel *gPmicCh = nullptr;
static uint8_t *gPmicStorage = nullptr;
static bool gPmicUp = false;
static bool gNotifySent = false;
static bool gInFlight = false;
static bool gWriteInFlight = false;
static uint32_t gFlightOp = 0;
static uint32_t gFlightProp = 0;
static uint64_t gFlightStartMs = 0;
static uint64_t gNextWriteAllowedMs = 0;
static unsigned gReadCursor = kReadCount;
static bool gSlowCycle = true;
static uint64_t gLastCycleMs = 0;
static uint32_t gCycleCount = 0;

constexpr unsigned kWriteQCap = 16u;
static PendingWrite gWriteQ[kWriteQCap];
static unsigned gWriteHead = 0;
static unsigned gWriteCount = 0;

/* Full read-only XM_PROP 0..115 scanner */
static bool gScanRequested = true;
static bool gScanning = false;
static uint32_t gScanProp = 0;
static uint8_t gScanOk[kXmScanMax];
static int32_t gScanVal[kXmScanMax];

static bool gHaveUsbRealType = false;
static int32_t gLastUsbRealType = -1;
static int32_t gLastUsbOnline = -1;
static bool gXmLayoutVerified = false;
static uint32_t gXmBaseR = 0; /* discovered XM_PROP_REAL_TYPE */
static uint32_t gFlightTag = 0;
static bool gFlightIsSsAuthRead = false;
static bool gAuthWriteSent = false;
static int32_t gLastBlankSent = -1;

/* ---- Persistent wall-charger event log (survives unplug -> PC reconnect) ---- */
static bool gWallSessionActive = false;
static uint64_t gWallAttachMs = 0;

static void wallLogResetLocked(uint64_t now) {
    gWallSessionActive = true;
    gWallAttachMs = now;
    gSnap.wall_log[0] = '\0';
}

static void wallLogAppendLocked(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void wallLogAppendLocked(const char *fmt, ...) {
    size_t cur = strlen(gSnap.wall_log);
    if (cur + 24u >= sizeof(gSnap.wall_log)) return;
    uint64_t dt = (gWallAttachMs && nowMs() >= gWallAttachMs) ? (nowMs() - gWallAttachMs) : 0ULL;
    int p = snprintf(gSnap.wall_log + cur, sizeof(gSnap.wall_log) - cur, "%s%llu:",
                     cur ? " | " : "", (unsigned long long)(dt / 100ULL));
    if (p > 0) cur += (size_t)p;
    if (cur + 8u >= sizeof(gSnap.wall_log)) return;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(gSnap.wall_log + cur, sizeof(gSnap.wall_log) - cur, fmt, ap);
    va_end(ap);
}

static void wallLogAppend(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void wallLogAppend(const char *fmt, ...) {
    if (!gSnapLock) return;
    char tmp[128];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(tmp, sizeof(tmp), fmt, ap);
    va_end(ap);
    IOLockLock(gSnapLock);
    if (gWallSessionActive) wallLogAppendLocked("%s", tmp);
    IOLockUnlock(gSnapLock);
}

/* ---- Freestanding SHA-256 + HMAC-SHA256 for genuine Xiaomi MiPPS auth ---- */
static inline uint32_t rotr32(uint32_t x, unsigned n) { return (x >> n) | (x << (32u - n)); }

static void sha256Block(uint32_t st[8], const uint8_t blk[64]) {
    static const uint32_t K[64] = {
        0x428a2f98u,0x71374491u,0xb5c0fbcfu,0xe9b5dba5u,0x3956c25bu,0x59f111f1u,0x923f82a4u,0xab1c5ed5u,
        0xd807aa98u,0x12835b01u,0x243185beu,0x550c7dc3u,0x72be5d74u,0x80deb1feu,0x9bdc06a7u,0xc19bf174u,
        0xe49b69c1u,0xefbe4786u,0x0fc19dc6u,0x240ca1ccu,0x2de92c6fu,0x4a7484aau,0x5cb0a9dcu,0x76f988dau,
        0x983e5152u,0xa831c66du,0xb00327c8u,0xbf597fc7u,0xc6e00bf3u,0xd5a79147u,0x06ca6351u,0x14292967u,
        0x27b70a85u,0x2e1b2138u,0x4d2c6dfcu,0x53380d13u,0x650a7354u,0x766a0abbu,0x81c2c92eu,0x92722c85u,
        0xa2bfe8a1u,0xa81a664bu,0xc24b8b70u,0xc76c51a3u,0xd192e819u,0xd6990624u,0xf40e3585u,0x106aa070u,
        0x19a4c116u,0x1e376c08u,0x2748774cu,0x34b0bcb5u,0x391c0cb3u,0x4ed8aa4au,0x5b9cca4fu,0x682e6ff3u,
        0x748f82eeu,0x78a5636fu,0x84c87814u,0x8cc70208u,0x90befffau,0xa4506cebu,0xbef9a3f7u,0xc67178f2u,
    };
    uint32_t w[64];
    for (unsigned i = 0; i < 16u; ++i) {
        w[i] = ((uint32_t)blk[i*4] << 24) | ((uint32_t)blk[i*4+1] << 16) |
               ((uint32_t)blk[i*4+2] << 8) | (uint32_t)blk[i*4+3];
    }
    for (unsigned i = 16u; i < 64u; ++i) {
        uint32_t s0 = rotr32(w[i-15], 7) ^ rotr32(w[i-15], 18) ^ (w[i-15] >> 3);
        uint32_t s1 = rotr32(w[i-2], 17) ^ rotr32(w[i-2], 19) ^ (w[i-2] >> 10);
        w[i] = w[i-16] + s0 + w[i-7] + s1;
    }
    uint32_t a=st[0], b=st[1], c=st[2], d=st[3], e=st[4], f=st[5], g=st[6], h=st[7];
    for (unsigned i = 0; i < 64u; ++i) {
        uint32_t S1 = rotr32(e, 6) ^ rotr32(e, 11) ^ rotr32(e, 25);
        uint32_t ch = (e & f) ^ ((~e) & g);
        uint32_t t1 = h + S1 + ch + K[i] + w[i];
        uint32_t S0 = rotr32(a, 2) ^ rotr32(a, 13) ^ rotr32(a, 22);
        uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
        uint32_t t2 = S0 + maj;
        h=g; g=f; f=e; e=d+t1; d=c; c=b; b=a; a=t1+t2;
    }
    st[0]+=a; st[1]+=b; st[2]+=c; st[3]+=d; st[4]+=e; st[5]+=f; st[6]+=g; st[7]+=h;
}

static void sha256(const uint8_t *msg, size_t len, uint8_t out[32]) {
    uint32_t st[8] = {
        0x6a09e667u,0xbb67ae85u,0x3c6ef372u,0xa54ff53au,
        0x510e527fu,0x9b05688cu,0x1f83d9abu,0x5be0cd19u
    };
    size_t off = 0;
    while (len - off >= 64u) { sha256Block(st, msg + off); off += 64u; }
    uint8_t pad[128];
    memset(pad, 0, sizeof(pad));
    size_t rem = len - off;
    if (rem) memcpy(pad, msg + off, rem);
    pad[rem] = 0x80u;
    size_t total = (rem < 56u) ? 64u : 128u;
    uint64_t bits = (uint64_t)len * 8ULL;
    for (unsigned i = 0; i < 8u; ++i) pad[total - 1u - i] = (uint8_t)(bits >> (i * 8u));
    sha256Block(st, pad);
    if (total == 128u) sha256Block(st, pad + 64u);
    for (unsigned i = 0; i < 8u; ++i) {
        out[i*4+0] = (uint8_t)(st[i] >> 24);
        out[i*4+1] = (uint8_t)(st[i] >> 16);
        out[i*4+2] = (uint8_t)(st[i] >> 8);
        out[i*4+3] = (uint8_t)(st[i]);
    }
}

static void hmacSha256(const uint8_t key[32], const uint8_t *msg, size_t msgLen, uint8_t out[32]) {
    uint8_t buf[64 + 64];
    uint8_t inner[32];
    for (unsigned i = 0; i < 64u; ++i) buf[i] = (i < 32u ? key[i] : 0u) ^ 0x36u;
    memcpy(buf + 64u, msg, msgLen);
    sha256(buf, 64u + msgLen, inner);
    for (unsigned i = 0; i < 64u; ++i) buf[i] = (i < 32u ? key[i] : 0u) ^ 0x5cu;
    memcpy(buf + 64u, inner, 32u);
    sha256(buf, 96u, out);
}

/* Verified Xiaomi MiPPS seed/key pairs #0 and #1 (from liuqin-mipps-auth / xiaomi-mipps-auth) */
static const uint32_t kMippsSeeds[2][4] = {
    { 0xd6e97705u, 0x06c7f5f4u, 0xdf7a4000u, 0x8c7467b8u },
    { 0x09604eb9u, 0xad37e17bu, 0xd6b2a4f2u, 0xa3515984u },
};
static const uint8_t kMippsKeys[2][32] = {
    { 0x5c,0x4d,0x41,0x79,0xda,0x15,0x01,0xed,0x11,0x74,0x74,0x92,0xe2,0x60,0x83,0xd9,
      0x6b,0x8f,0xbc,0x73,0xc8,0x2e,0x7b,0xdf,0x5d,0x32,0x55,0xc2,0xa0,0x36,0xa1,0xdc },
    { 0x45,0x54,0xea,0x90,0x7f,0xc3,0x25,0x0d,0x20,0x78,0xbd,0x62,0x77,0xd6,0xcf,0x0c,
      0xb8,0x23,0xe6,0x22,0x58,0xd0,0x87,0x37,0x8a,0xf2,0x9c,0x46,0x6b,0x10,0x10,0x26 },
};
static const uint32_t kMippsChal[4] = {
    0x11223344u, 0x55667788u, 0x99aabbcdu, 0xef012345u
};

/* ---- Xiaomi MiPPS UVDM step-by-step state machine ---- */
enum MippsStage {
    kMippsIdle = 0,
    kMippsClear,
    kMippsVdm1Send, kMippsVdm1Wait, kMippsVdm1Val,
    kMippsVdm2Send, kMippsVdm2Wait, kMippsVdm2Val,
    kMippsVdm3Send, kMippsVdm3Wait, kMippsVdm3Val,
    kMippsSeedSend, kMippsSeedWait,
    kMippsAuthSend, kMippsAuthWait, kMippsAuthRead,
    kMippsVerified,
    kMippsRevAuthSend, kMippsRevAuthWait,
    kMippsRemComp,
    kMippsPdGate,
    kMippsDone,
};

static MippsStage gMippsStage = kMippsIdle;
static uint8_t    gMippsAttempt = 0;
static bool       gMippsAuthOk = false;
static int32_t    gMippsDoneRealType = 0;
static uint64_t   gMippsWaitUntilMs = 0;
static uint64_t   gMippsStepDeadlineMs = 0;
static uint32_t   gMippsLastAuthResp[4] = {};
static uint32_t   gMippsRevAuthWords[4] = {};
static uint64_t   gUcsiPostRefreshMs = 0;
static uint64_t   gUcsiPostRefresh2Ms = 0;

static void mippsResetOnUnplug() {
    gMippsStage = kMippsIdle;
    gMippsAttempt = 0;
    gMippsAuthOk = false;
    gMippsDoneRealType = 0;
    gMippsWaitUntilMs = 0;
    gMippsStepDeadlineMs = 0;
    gUcsiPostRefreshMs = 0;
    gUcsiPostRefresh2Ms = 0;
    gWallSessionActive = false;
    gSnap.mipps_auth_ok = 0;
    gSnap.mipps_uvdm_state = 0;
}

/* ---- UCSI (owner 0x800b) lightweight state machine ---- */
enum UcsiStage {
    kUcsiOff = 0,
    kUcsiInitRead,
    kUcsiReset,
    kUcsiEnable,
    kUcsiIdle,
    kUcsiConnStat,
    kUcsiPdos0,
    kUcsiPdo4,
    kUcsiPdo5,
    kUcsiPdo6,
    kUcsiSetUor,
    kUcsiPostUorStat,
    kUcsiAck,
};

static UcsiStage gUcsiStage = kUcsiOff;
static UcsiStage gUcsiAfterAck = kUcsiIdle;
static uint8_t gUcsiSub = 0;        /* 0: send write, 1: wait write resp, 2: poll read */
static bool gUcsiInFlight = false;
static uint32_t gUcsiFlightOp = 0;
static uint64_t gUcsiStartMs = 0;
static uint64_t gUcsiNextPollMs = 0;
static uint32_t gUcsiStagePdos[7] = {};
static uint8_t gUcsiStagePdoCount = 0;
static bool gUcsiWallRequested = false;
static bool gUcsiWallDone = false;
static bool gUcsiRefreshOnly = false;
static bool gUcsiAckConnChange = false;
static uint64_t gUcsiDelayUntilMs = 0;

static void ucsiResetOnUnplug() {
    gUcsiWallRequested = false;
    gUcsiWallDone = false;
    gUcsiRefreshOnly = false;
    gUcsiAckConnChange = false;
    gUcsiDelayUntilMs = 0;
    if (gUcsiStage >= kUcsiConnStat) {
        gUcsiStage = kUcsiIdle;
        gUcsiSub = 0;
    }
    /* Caller (applyReadValue) already holds gSnapLock */
    gSnap.ucsi_uor_done = 0;
}

static bool ucsiSendWrite(uint64_t ctrl) {
    uint8_t msg[64];
    memset(msg, 0, sizeof(msg));
    putLe32(msg + 0, kMsgOwnerUc);
    putLe32(msg + 4, kMsgTypeReqResp);
    putLe32(msg + 8, kOpUcsiWrite);
    /* buf[8..15] = CONTROL (offset 12 + 8 = 20) */
    putLe32(msg + 20, (uint32_t)(ctrl & 0xffffffffULL));
    putLe32(msg + 24, (uint32_t)(ctrl >> 32));
    if (qcom_glink_send(&gGlink, gPmicCh, msg, sizeof(msg)) != QcomGlinkOk) return false;
    gUcsiInFlight = true;
    gUcsiFlightOp = kOpUcsiWrite;
    gUcsiStartMs = nowMs();
    return true;
}

static bool ucsiSendRead() {
    uint8_t msg[12];
    putLe32(msg + 0, kMsgOwnerUc);
    putLe32(msg + 4, kMsgTypeReqResp);
    putLe32(msg + 8, kOpUcsiRead);
    if (qcom_glink_send(&gGlink, gPmicCh, msg, sizeof(msg)) != QcomGlinkOk) return false;
    gUcsiInFlight = true;
    gUcsiFlightOp = kOpUcsiRead;
    gUcsiStartMs = nowMs();
    return true;
}

static uint64_t ucsiCtrlForStage(UcsiStage st) {
    switch (st) {
    case kUcsiReset:       return 0x01ULL;                                                 /* PPM_RESET */
    case kUcsiEnable:      return 0x05ULL | (0xd805ULL << 16);                             /* SET_NOTIFICATION_ENABLE */
    case kUcsiConnStat:
    case kUcsiPostUorStat: return 0x12ULL | (1ULL << 16);                                  /* GET_CONNECTOR_STATUS con=1 */
    case kUcsiPdos0:       return 0x10ULL | (1ULL << 16) | (1ULL << 23) | (3ULL << 32) | (1ULL << 34); /* GET_PDOS 0..3 */
    case kUcsiPdo4:        return 0x10ULL | (1ULL << 16) | (1ULL << 23) | (4ULL << 24) | (0ULL << 32) | (1ULL << 34); /* PDO 4 */
    case kUcsiPdo5:        return 0x10ULL | (1ULL << 16) | (1ULL << 23) | (5ULL << 24) | (0ULL << 32) | (1ULL << 34); /* PDO 5 */
    case kUcsiPdo6:        return 0x10ULL | (1ULL << 16) | (1ULL << 23) | (6ULL << 24) | (0ULL << 32) | (1ULL << 34); /* PDO 6 */
    case kUcsiSetUor:      return 0x09ULL | (1ULL << 16) | (1ULL << 23) | (1ULL << 25);    /* SET_UOR DFP/Host + Accept */
    case kUcsiAck:         return 0x04ULL | (gUcsiAckConnChange ? (1ULL << 16) : 0ULL) | (1ULL << 17); /* ACK_CC_CI */
    default:               return 0ULL;
    }
}

static void saveUcsiPdos() {
    if (gSnapLock && gUcsiStagePdoCount > 0u) {
        IOLockLock(gSnapLock);
        gSnap.peak_pdo_count = gUcsiStagePdoCount;
        for (unsigned i = 0; i < 7u; ++i) gSnap.peak_pdos[i] = gUcsiStagePdos[i];
        IOLockUnlock(gSnapLock);
    }
    IOLog("ODIN_ADSP: UCSI PDOs(%u): %08x %08x %08x %08x %08x %08x %08x\n",
          gUcsiStagePdoCount, gUcsiStagePdos[0], gUcsiStagePdos[1], gUcsiStagePdos[2],
          gUcsiStagePdos[3], gUcsiStagePdos[4], gUcsiStagePdos[5], gUcsiStagePdos[6]);
    wallLogAppend("pdos=%u(%x,%x,%x,%x)", gUcsiStagePdoCount,
                  gUcsiStagePdos[0], gUcsiStagePdos[3], gUcsiStagePdos[4], gUcsiStagePdos[5]);
}

static void onUcsiReceive(uint32_t op, const uint8_t *data, uint32_t len) {
    if (op == kOpUcsiNotify) {
        gUcsiNextPollMs = 0;
        return;
    }
    if (!gUcsiInFlight || op != gUcsiFlightOp) return;
    gUcsiInFlight = false;
    const uint64_t now = nowMs();

    if (op == kOpUcsiWrite) {
        const int32_t rc = (len >= 16u) ? (int32_t)le32(data + 12) : -1;
        if (rc != 0) {
            IOLog("ODIN_ADSP: UCSI write st=%d rc=%d\n", (int)gUcsiStage, rc);
            wallLogAppend("ucsiW%d=%d", (int)gUcsiStage, rc);
            gUcsiStage = (gUcsiStage <= kUcsiEnable) ? kUcsiOff : kUcsiIdle;
            gUcsiSub = 0;
            return;
        }
        gUcsiSub = 2; /* poll READ for CCI completion */
        gUcsiStartMs = now;
        gUcsiNextPollMs = now + 20ULL;
        return;
    }

    if (op == kOpUcsiRead && len >= 60u) {
        const uint8_t *buf = data + 12;
        const uint16_t ver = (uint16_t)buf[0] | ((uint16_t)buf[1] << 8);
        const uint32_t cci = le32(buf + 4);
        const uint32_t msgLen = (cci >> 8) & 0xffu;
        const bool connChg   = ((cci >> 1) & 0x7fu) != 0u;
        const bool resetDone = (cci & (1u << 27)) != 0;
        const bool ackDone   = (cci & (1u << 29)) != 0;
        const bool errBit    = (cci & (1u << 30)) != 0;
        const bool cmdDone   = (cci & (1u << 31)) != 0;

        if (gUcsiStage == kUcsiInitRead) {
            if (gSnapLock) {
                IOLockLock(gSnapLock);
                gSnap.ucsi_version = ver;
                IOLockUnlock(gSnapLock);
            }
            IOLog("ODIN_ADSP: UCSI version=%#x cci=%#x\n", ver, cci);
            if (ver == 0u || ver == 0xffffu) {
                gUcsiStage = kUcsiOff;
                return;
            }
            gUcsiStage = kUcsiReset;
            gUcsiSub = 0;
            return;
        }

        if (gUcsiStage == kUcsiReset) {
            if (resetDone) {
                IOLog("ODIN_ADSP: UCSI PPM_RESET complete (cci=%#x)\n", cci);
                gUcsiStage = kUcsiEnable;
                gUcsiSub = 0;
            } else if (now - gUcsiStartMs >= 2000ULL) {
                IOLog("ODIN_ADSP: UCSI PPM_RESET timeout (cci=%#x), continuing\n", cci);
                gUcsiStage = kUcsiEnable;
                gUcsiSub = 0;
            } else {
                gUcsiNextPollMs = now + 50ULL;
            }
            return;
        }

        if (gUcsiStage == kUcsiAck) {
            if (ackDone || cmdDone || (now - gUcsiStartMs >= 1500ULL)) {
                gUcsiAckConnChange = false;
                gUcsiStage = gUcsiAfterAck;
                gUcsiSub = 0;
                if (gUcsiStage == kUcsiPostUorStat) {
                    /* Give PD policy engine 250ms to finish DR_SWAP + Discover SVIDs/ID */
                    gUcsiDelayUntilMs = now + 250ULL;
                } else if (gUcsiStage == kUcsiIdle && gUcsiWallDone) {
                    gScanRequested = true;
                }
            } else {
                gUcsiNextPollMs = now + 30ULL;
            }
            return;
        }

        if (!cmdDone && !errBit) {
            if (now - gUcsiStartMs >= 3000ULL) {
                IOLog("ODIN_ADSP: UCSI cmd st=%d timeout (cci=%#x)\n", (int)gUcsiStage, cci);
                wallLogAppend("ucsiT%d", (int)gUcsiStage);
                gUcsiStage = (gUcsiStage <= kUcsiEnable) ? kUcsiOff : kUcsiIdle;
                gUcsiSub = 0;
            } else {
                gUcsiNextPollMs = now + 40ULL;
            }
            return;
        }

        /* Command completed */
        gUcsiAckConnChange = false;
        if (gUcsiStage == kUcsiEnable) {
            IOLog("ODIN_ADSP: UCSI enabled (cci=%#x err=%d)\n", cci, errBit ? 1 : 0);
            if (gSnapLock) {
                IOLockLock(gSnapLock);
                gSnap.ucsi_ready = 1u;
                IOLockUnlock(gSnapLock);
            }
            gUcsiAfterAck = kUcsiIdle;
        } else if (gUcsiStage == kUcsiConnStat) {
            const uint32_t flags = le32(buf + 16);
            const uint32_t rdo   = le32(buf + 20);
            IOLog("ODIN_ADSP: UCSI CONN_STATUS flags=%#x rdo=%#x err=%d chg=%d\n",
                  flags, rdo, errBit ? 1 : 0, connChg ? 1 : 0);
            wallLogAppend("%scs fl=%x rdo=%x", gUcsiRefreshOnly ? "post" : "", flags, rdo);
            if (gSnapLock) {
                IOLockLock(gSnapLock);
                gSnap.ucsi_conn_flags = flags;
                gSnap.ucsi_rdo = rdo;
                if (rdo) gSnap.peak_rdo = rdo;
                IOLockUnlock(gSnapLock);
            }
            gUcsiAckConnChange = connChg || ((flags & 0xffffu) != 0u);
            memset(gUcsiStagePdos, 0, sizeof(gUcsiStagePdos));
            gUcsiStagePdoCount = 0;
            gUcsiAfterAck = kUcsiPdos0;
        } else if (gUcsiStage == kUcsiPdos0) {
            if (!errBit && msgLen >= 4u) {
                unsigned cnt = msgLen / 4u;
                if (cnt > 4u) cnt = 4u;
                for (unsigned i = 0; i < cnt; ++i) gUcsiStagePdos[i] = le32(buf + 16 + i * 4u);
                gUcsiStagePdoCount = (uint8_t)cnt;
            }
            if (gUcsiStagePdoCount == 4u) {
                gUcsiAfterAck = kUcsiPdo4;
            } else {
                saveUcsiPdos();
                gUcsiAfterAck = gUcsiRefreshOnly ? kUcsiIdle : kUcsiSetUor;
            }
        } else if (gUcsiStage == kUcsiPdo4) {
            if (!errBit && msgLen >= 4u) {
                gUcsiStagePdos[4] = le32(buf + 16);
                gUcsiStagePdoCount = 5u;
                gUcsiAfterAck = kUcsiPdo5;
            } else {
                saveUcsiPdos();
                gUcsiAfterAck = gUcsiRefreshOnly ? kUcsiIdle : kUcsiSetUor;
            }
        } else if (gUcsiStage == kUcsiPdo5) {
            if (!errBit && msgLen >= 4u) {
                gUcsiStagePdos[5] = le32(buf + 16);
                gUcsiStagePdoCount = 6u;
                gUcsiAfterAck = kUcsiPdo6;
            } else {
                saveUcsiPdos();
                gUcsiAfterAck = gUcsiRefreshOnly ? kUcsiIdle : kUcsiSetUor;
            }
        } else if (gUcsiStage == kUcsiPdo6) {
            if (!errBit && msgLen >= 4u) {
                gUcsiStagePdos[6] = le32(buf + 16);
                gUcsiStagePdoCount = 7u;
            }
            saveUcsiPdos();
            gUcsiAfterAck = gUcsiRefreshOnly ? kUcsiIdle : kUcsiSetUor;
        } else if (gUcsiStage == kUcsiSetUor) {
            const int32_t uorRc = errBit ? -1 : 0;
            IOLog("ODIN_ADSP: UCSI SET_UOR(Host) done cci=%#x rc=%d\n", cci, uorRc);
            wallLogAppend("uor=%d", uorRc);
            if (gSnapLock) {
                IOLockLock(gSnapLock);
                gSnap.ucsi_uor_done = 1u;
                gSnap.ucsi_uor_rc = uorRc;
                IOLockUnlock(gSnapLock);
            }
            gUcsiAfterAck = kUcsiPostUorStat;
        } else if (gUcsiStage == kUcsiPostUorStat) {
            const uint32_t flags = le32(buf + 16);
            const uint32_t rdo   = le32(buf + 20);
            const uint32_t ptype = (flags >> 29) & 7u; /* 2 = UFP -> phone is Host/DFP! */
            IOLog("ODIN_ADSP: UCSI post-UOR flags=%#x ptype=%u rdo=%#x\n", flags, ptype, rdo);
            wallLogAppend("uorFl=%x pt=%u rdo=%x", flags, ptype, rdo);
            if (gSnapLock) {
                IOLockLock(gSnapLock);
                gSnap.ucsi_conn_flags = flags;
                gSnap.ucsi_rdo = rdo;
                if (rdo) gSnap.peak_rdo = rdo;
                IOLockUnlock(gSnapLock);
            }
            gUcsiAckConnChange = connChg || ((flags & 0xffffu) != 0u);
            gUcsiWallDone = true;
            gUcsiAfterAck = kUcsiIdle;
        } else {
            gUcsiAfterAck = kUcsiIdle;
        }

        gUcsiStage = kUcsiAck;
        gUcsiSub = 0;
    }
}

static bool pumpUcsi(uint64_t now) {
    if (gUcsiStage == kUcsiOff) return false;
    if (gUcsiInFlight) {
        if (now - gUcsiStartMs >= 2000ULL) {
            IOLog("ODIN_ADSP: UCSI transport timeout st=%d op=%#x\n", (int)gUcsiStage, gUcsiFlightOp);
            gUcsiInFlight = false;
            gUcsiStage = (gUcsiStage <= kUcsiEnable) ? kUcsiOff : kUcsiIdle;
            gUcsiSub = 0;
        }
        return true;
    }
    if (gUcsiStage == kUcsiIdle) {
        if (gUcsiWallRequested && !gUcsiWallDone) {
            gUcsiWallRequested = false;
            gUcsiRefreshOnly = false;
            gUcsiStage = kUcsiConnStat;
            gUcsiSub = 0;
        } else if (gUcsiPostRefreshMs != 0ULL && now >= gUcsiPostRefreshMs) {
            gUcsiPostRefreshMs = 0ULL;
            gUcsiRefreshOnly = true;
            gUcsiStage = kUcsiConnStat;
            gUcsiSub = 0;
        } else if (gUcsiPostRefresh2Ms != 0ULL && now >= gUcsiPostRefresh2Ms) {
            gUcsiPostRefresh2Ms = 0ULL;
            gUcsiRefreshOnly = true;
            gUcsiStage = kUcsiConnStat;
            gUcsiSub = 0;
            if (gSnapLock) {
                IOLockLock(gSnapLock);
                wallLogAppendLocked("stat rt=%d v=%d i=%d bq=%d/%d+%d smb=%d+%d",
                                    gSnap.usb_real_type, gSnap.usb_uv / 1000, gSnap.usb_ua / 1000,
                                    gSnap.bq_bus_mv, gSnap.bq_bus_ma, gSnap.bq_slave_bus_ma,
                                    gSnap.smb_master_iin_ma, gSnap.smb_slave_iin_ma);
                IOLockUnlock(gSnapLock);
            }
        } else {
            return false;
        }
    }
    if (gUcsiDelayUntilMs != 0ULL && now < gUcsiDelayUntilMs) {
        return false;
    }
    gUcsiDelayUntilMs = 0ULL;
    if (gUcsiStage == kUcsiInitRead) {
        return ucsiSendRead();
    }
    if (gUcsiSub == 0) {
        uint64_t ctrl = ucsiCtrlForStage(gUcsiStage);
        if (ctrl && ucsiSendWrite(ctrl)) {
            gUcsiSub = 1;
            return true;
        }
        return false;
    }
    if (gUcsiSub == 2) {
        if (now < gUcsiNextPollMs) return false;
        return ucsiSendRead();
    }
    return false;
}

static uint32_t resolveXmProp(uint32_t tag) {
    const uint32_t R = gXmBaseR;
    switch (tag) {
    case kXmTagRealType:   return R;
    case kXmTagCurState:   return R + 10u;
    case kXmTagAdapId:     return R + 11u;
    case kXmTagAdapSvid:   return R + 12u;
    case kXmTagPdVerified: return R + 13u;
    case kXmTagPdo2:       return R + 14u;
    case kXmTagFastChg:    return R + 17u;
    case kXmTagApdoMax:    return R + 18u;
    case kXmTagSmbMOn:     return (R >= 22u) ? (R - 22u) : R;
    case kXmTagSmbMIin:    return (R >= 21u) ? (R - 21u) : R;
    case kXmTagSmbSOn:     return (R >= 20u) ? (R - 20u) : R;
    case kXmTagSmbSIin:    return (R >= 19u) ? (R - 19u) : R;
    case kXmTagBqBusCurr:  return 13u;
    case kXmTagBqSlvCurr:  return 14u;
    case kXmTagBqBusVolt:  return 16u;
    default:               return tag;
    }
}

static void queueWrite(uint32_t opcode, uint32_t prop, uint32_t value, uint32_t settleMs = 0u) {
    if (gWriteCount >= kWriteQCap) return;
    for (unsigned i = 0; i < gWriteCount; ++i) {
        const PendingWrite &w = gWriteQ[(gWriteHead + i) % kWriteQCap];
        if (!w.is_ss_auth && w.opcode == opcode && w.prop == prop && w.value == value) return;
    }
    PendingWrite &slot = gWriteQ[(gWriteHead + gWriteCount) % kWriteQCap];
    memset(&slot, 0, sizeof(slot));
    slot.opcode = opcode;
    slot.prop = prop;
    slot.value = value;
    slot.settle_ms = settleMs;
    gWriteCount++;
}

static void queueSsAuthWrite(uint32_t prop, const uint32_t data[4], uint32_t settleMs) {
    if (gWriteCount >= kWriteQCap) return;
    PendingWrite &slot = gWriteQ[(gWriteHead + gWriteCount) % kWriteQCap];
    memset(&slot, 0, sizeof(slot));
    slot.opcode = kOpXmSet;
    slot.prop = prop;
    slot.is_ss_auth = 1u;
    for (unsigned i = 0; i < 4; ++i) slot.ss_data[i] = data[i];
    slot.settle_ms = settleMs;
    gWriteCount++;
}

static void finishXmScan() {
    char sbuf[256];
    size_t pos = 0;
    sbuf[0] = '\0';
    uint16_t okCount = 0;
    for (uint32_t p = 0; p < kXmScanMax; ++p) {
        if (!gScanOk[p]) continue;
        okCount++;
        if (gScanVal[p] != 0 && pos < sizeof(sbuf) - 18u) {
            int n = snprintf(sbuf + pos, sizeof(sbuf) - pos, "%s%u=%d",
                             pos ? " " : "", p, gScanVal[p]);
            if (n > 0) pos += (size_t)n;
        }
    }

    /* Auto-discover R = XM_PROP_REAL_TYPE (never overwrite once verified!) */
    uint32_t foundR = gXmLayoutVerified ? gXmBaseR : 0u;
    /* Priority 1: Xiaomi USB-IF SVID 0x2717 at R + 12 AND matching real_type at R (prevents false hit on VDM echo at 48!) */
    if (!foundR) {
        for (uint32_t p = 25u; p + 28u < kXmScanMax; ++p) {
            if (gScanOk[p + 12u] && gScanVal[p + 12u] == kXiaomiSvid &&
                gScanOk[p] && gScanVal[p] > 0 && (!gHaveUsbRealType || gScanVal[p] == gLastUsbRealType)) {
                foundR = p;
                break;
            }
        }
    }
    /* Priority 2: PD / PD_PPS + SNK_Ready (31 at R+10) or APDO_MAX >= 25 (at R+18) */
    if (!foundR && gHaveUsbRealType && gLastUsbRealType >= 6) {
        for (uint32_t p = 25u; p + 28u < kXmScanMax; ++p) {
            if (gScanOk[p] && gScanVal[p] == gLastUsbRealType &&
                ((gScanOk[p + 10u] && gScanVal[p + 10u] == 31) ||
                 (gScanOk[p + 18u] && gScanVal[p + 18u] >= 25 && gScanVal[p + 18u] <= 240))) {
                foundR = p;
                break;
            }
        }
    }
    /* Priority 3: Unique match for real_type > 0 with PD_VERIFED(R+13) in {0,1} and INPUT_SUSPEND(R-1) in {0,1} */
    if (!foundR && gHaveUsbRealType && gLastUsbRealType > 0) {
        uint32_t matches = 0, cand = 0;
        for (uint32_t p = 25u; p + 28u < kXmScanMax; ++p) {
            if (gScanOk[p] && gScanVal[p] == gLastUsbRealType &&
                gScanOk[p - 1u] && (gScanVal[p - 1u] == 0 || gScanVal[p - 1u] == 1) &&
                gScanOk[p + 13u] && (gScanVal[p + 13u] == 0 || gScanVal[p + 13u] == 1)) {
                matches++;
                cand = p;
            }
        }
        if (matches == 1u) foundR = cand;
    }

    if (foundR >= 25u) {
        gXmLayoutVerified = true;
        gXmBaseR = foundR;
        /* Always ensure XM_PROP_INPUT_SUSPEND (R - 1) is 0! */
        if (gScanOk[foundR - 1u] && gScanVal[foundR - 1u] != 0) {
            IOLog("ODIN_ADSP: clearing stuck XM_PROP_INPUT_SUSPEND(%u)=0\n", foundR - 1u);
            queueWrite(kOpXmSet, foundR - 1u, 0u, 20u);
        }
        IOLog("ODIN_ADSP: locked XM_PROP_REAL_TYPE R=%u (PD_VERIFED=%u APDO_MAX=%u SVID=%#x)\n",
              foundR, foundR + 13u, foundR + 18u, (unsigned)gScanVal[foundR + 12u]);
    }

    if (gSnapLock) {
        IOLockLock(gSnapLock);
        gSnap.xm_scan_done = 1u;
        gSnap.xm_scan_ok_count = okCount;
        strlcpy(gSnap.xm_scan_str, sbuf, sizeof(gSnap.xm_scan_str));
        if (foundR >= 20u) {
            gSnap.xm_layout_ok = 1u;
            gSnap.xm_real_type_prop = (uint8_t)foundR;
            if (gScanOk[foundR + 11u] && gScanVal[foundR + 11u] != 0)
                gSnap.xm_adapter_id = gScanVal[foundR + 11u];
            if (gScanOk[foundR + 12u] && gScanVal[foundR + 12u] != 0)
                gSnap.xm_adapter_svid = gScanVal[foundR + 12u];
        }
        /* Persist fast/HV charger scan so it survives unplug -> PC reconnect.
         * NEVER overwrite on PC USB (real_type <= 3) even if ADSP caches SVID 0x2717! */
        if (gSnap.usb_uv >= 6000000 || gSnap.usb_real_type >= 6) {
            strlcpy(gSnap.peak_scan_str, sbuf, sizeof(gSnap.peak_scan_str));
        }
        IOLockUnlock(gSnapLock);
    }
    IOLog("ODIN_ADSP: XM scan done (ok=%u R=%u): %s\n", okCount, foundR, sbuf);
}

static void startPollCycle(bool slow) {
    if (gReadCursor < kReadCount) return;
    gSlowCycle = slow || (gCycleCount == 0u) || ((gCycleCount % 12u) == 0u);
    gReadCursor = 0;
}

static void onPmicState(void *, QcomGlinkChannel *, int up) {
    gPmicUp = (up != 0);
    gNotifySent = false;
    gInFlight = false;
    gWriteInFlight = false;
    gFlightIsSsAuthRead = false;
    gReadCursor = kReadCount;
    IOLog("ODIN_ADSP: channel PMIC_RTR_ADSP_APPS %s\n", up ? "UP" : "DOWN");
    if (gSnapLock) {
        IOLockLock(gSnapLock);
        gSnap.pmic_up = gPmicUp ? 1u : 0u;
        if (gPmicUp && gSnap.stage < kStagePmicUp) gSnap.stage = kStagePmicUp;
        IOLockUnlock(gSnapLock);
    }
    if (gPmicUp) {
        setInfo("PMIC_RTR_ADSP_APPS UP");
        gUcsiStage = kUcsiInitRead;
        gUcsiSub = 0;
        gUcsiInFlight = false;
        startPollCycle(true);
    }
}

static void applyReadValue(uint32_t op, uint32_t prop, int32_t val) {
    if (!gSnapLock) return;
    IOLockLock(gSnapLock);
    if (op == kOpBattGet) {
        switch (prop) {
        case kBattStatus:     gSnap.batt_status = val; break;
        case kBattHealth:     gSnap.batt_health = val; break;
        case kBattPresent:    gSnap.batt_present = val; break;
        case kBattChgType:    gSnap.batt_chg_type = val; break;
        case kBattCapacity:   gSnap.capacity_x100 = val; gSnap.batt_valid = 1u; break;
        case kBattVoltNow:    gSnap.batt_uv = val; break;
        case kBattCurrNow:    gSnap.batt_ua = val; break;
        case kBattFccLim:     gSnap.batt_fcc_ua = val; break;
        case kBattFccLimMax:  gSnap.batt_fcc_max_ua = val; break;
        case kBattTemp:       gSnap.batt_temp_c100 = val; break;
        case kBattCycleCount: gSnap.cycle_count = val; break;
        case kBattFullDesign: gSnap.full_design_uah = val; break;
        case kBattFull:       gSnap.full_uah = val; break;
        case kBattTtfAvg:     gSnap.ttf_sec = val; break;
        case kBattTteAvg:     gSnap.tte_sec = val; break;
        default: break;
        }
    } else if (op == kOpUsbGet) {
        switch (prop) {
        case kUsbOnline:
            gSnap.usb_online = val;
            if (gLastUsbOnline != val) {
                gLastUsbOnline = val;
                if (!val) {
                    if (gXmLayoutVerified && gMippsStage != kMippsIdle) {
                        queueWrite(kOpXmSet, gXmBaseR + 13u, 0u);
                    }
                    mippsResetOnUnplug();
                    ucsiResetOnUnplug();
                } else {
                    gScanRequested = true;
                }
            }
            break;
        case kUsbVoltNow:     gSnap.usb_uv = val; break;
        case kUsbCurrNow:     gSnap.usb_ua = val; break;
        case kUsbCurrMax:     gSnap.usb_curr_max_ua = val; break;
        case kUsbIcl:         gSnap.usb_icl_ua = val; break;
        case kUsbType:        gSnap.usb_type = val; break;
        case kUsbAdapType:    gSnap.usb_adap_type = val; break;
        case kUsbRealType:
            gSnap.usb_real_type = val;
            if (gLastUsbRealType != val && val > 0) {
                gScanRequested = true;
                if (gWallSessionActive) {
                    wallLogAppendLocked("rt=%d", val);
                }
            }
            gHaveUsbRealType = true;
            gLastUsbRealType = val;
            break;
        default: break;
        }
    } else if (op == kOpXmGet) {
        switch (gFlightTag) {
        case kXmAuthentic:     gSnap.xm_authentic = val; break;
        case kXmChipOk:        gSnap.xm_chip_ok = val; break;
        case kXmTagRealType:   gSnap.xm_real_type = val; break;
        case kXmTagCurState:   gSnap.xm_current_state = val; break;
        case kXmTagAdapId:     gSnap.xm_adapter_id = val; break;
        case kXmTagAdapSvid:   gSnap.xm_adapter_svid = val; break;
        case kXmTagPdVerified: gSnap.xm_pd_verified = val; break;
        case kXmTagPdo2:       gSnap.xm_pdo2 = val; break;
        case kXmTagFastChg:    gSnap.xm_fastchg_mode = val; break;
        case kXmTagApdoMax:    gSnap.xm_apdo_max = val; break;
        case kXmTagSmbMOn:     gSnap.smb_master_on = val; break;
        case kXmTagSmbMIin:    gSnap.smb_master_iin_ma = val; break;
        case kXmTagSmbSOn:     gSnap.smb_slave_on = val; break;
        case kXmTagSmbSIin:    gSnap.smb_slave_iin_ma = val; break;
        case kXmTagBqBusCurr:  gSnap.bq_bus_ma = val; break;
        case kXmTagBqSlvCurr:  gSnap.bq_slave_bus_ma = val; break;
        case kXmTagBqBusVolt:  gSnap.bq_bus_mv = val; break;
        default: break;
        }
    }

    /* Update peak fast-charger telemetry snapshot */
    {
        if (gSnap.xm_adapter_svid == kXiaomiSvid) gSnap.peak_svid = gSnap.xm_adapter_svid;
        if (gSnap.xm_apdo_max > gSnap.peak_apdo_max) gSnap.peak_apdo_max = gSnap.xm_apdo_max;
        if (gSnap.xm_pd_verified > 0) gSnap.peak_pd_verified = gSnap.xm_pd_verified;
        if (gSnap.xm_fastchg_mode > 0) gSnap.peak_fastchg = gSnap.xm_fastchg_mode;
        if (gSnap.usb_real_type > gSnap.peak_real_type) gSnap.peak_real_type = gSnap.usb_real_type;

        uint32_t usbMv = (gSnap.usb_uv > 0) ? (uint32_t)(gSnap.usb_uv / 1000) : 0u;
        uint32_t usbMa = (gSnap.usb_ua > 0) ? (uint32_t)(gSnap.usb_ua / 1000) : 0u;
        uint32_t packMv = (gSnap.batt_uv > 0) ? (uint32_t)(gSnap.batt_uv / 1000) : 0u;
        int32_t battMa = -(gSnap.batt_ua / 1000);
        uint32_t usbMw = (usbMv > 0 && usbMa > 0) ? (uint32_t)(((uint64_t)usbMv * usbMa) / 1000ULL) : 0u;
        uint32_t battMw = (packMv > 0 && battMa > 0) ? (uint32_t)(((uint64_t)packMv * (uint32_t)battMa) / 1000ULL) : 0u;
        int32_t smbSum = (gSnap.smb_master_iin_ma > 0 ? gSnap.smb_master_iin_ma : 0) +
                         (gSnap.smb_slave_iin_ma > 0 ? gSnap.smb_slave_iin_ma : 0);
        uint32_t smbMw = (usbMv > 0 && smbSum > 0) ? (uint32_t)(((uint64_t)usbMv * (uint32_t)smbSum) / 1000ULL) : 0u;
        int32_t bqSum = (gSnap.bq_bus_ma > 0 ? gSnap.bq_bus_ma : 0) +
                        (gSnap.bq_slave_bus_ma > 0 ? gSnap.bq_slave_bus_ma : 0);
        uint32_t bqMv = (gSnap.bq_bus_mv > 0) ? (uint32_t)gSnap.bq_bus_mv : usbMv;
        uint32_t bqMw = (bqMv > 0 && bqSum > 0) ? (uint32_t)(((uint64_t)bqMv * (uint32_t)bqSum) / 1000ULL) : 0u;
        uint32_t bestMw = usbMw;
        if (battMw > bestMw) bestMw = battMw;
        if (smbMw > bestMw) bestMw = smbMw;
        if (bqMw > bestMw) bestMw = bqMw;
        if (bestMw > gSnap.peak_charge_mw) {
            gSnap.peak_charge_mw = bestMw;
            gSnap.peak_usb_mv = (bqMv > usbMv) ? bqMv : usbMv;
            gSnap.peak_usb_ma = (bqSum > (int32_t)usbMa) ? (uint32_t)bqSum : usbMa;
            gSnap.peak_batt_ma = battMa;
        }
    }
    IOLockUnlock(gSnapLock);
}

/* ---- Step-by-step Xiaomi MiPPS UVDM + HMAC-SHA256 engine ---- */
static bool gMippsInFlight = false;

static bool mippsSendGet(uint32_t prop, bool ssAuth) {
    int sendRc;
    if (ssAuth) {
        uint8_t msg[32];
        memset(msg, 0, sizeof(msg));
        putLe32(msg + 0,  kMsgOwnerBc);
        putLe32(msg + 4,  kMsgTypeReqResp);
        putLe32(msg + 8,  kOpXmGet);
        putLe32(msg + 12, prop);
        sendRc = qcom_glink_send(&gGlink, gPmicCh, msg, sizeof(msg));
    } else {
        uint8_t msg[24];
        putLe32(msg + 0,  kMsgOwnerBc);
        putLe32(msg + 4,  kMsgTypeReqResp);
        putLe32(msg + 8,  kOpXmGet);
        putLe32(msg + 12, 0u);
        putLe32(msg + 16, prop);
        putLe32(msg + 20, 0u);
        sendRc = qcom_glink_send(&gGlink, gPmicCh, msg, sizeof(msg));
    }
    if (sendRc != QcomGlinkOk) return false;
    gInFlight = true;
    gWriteInFlight = false;
    gMippsInFlight = true;
    gFlightIsSsAuthRead = ssAuth;
    gFlightOp = kOpXmGet;
    gFlightProp = prop;
    gFlightStartMs = nowMs();
    return true;
}

static bool mippsSendSet(uint32_t prop, uint32_t val, const uint32_t *ssData) {
    int sendRc;
    if (ssData) {
        uint8_t msg[32];
        putLe32(msg + 0,  kMsgOwnerBc);
        putLe32(msg + 4,  kMsgTypeReqResp);
        putLe32(msg + 8,  kOpXmSet);
        putLe32(msg + 12, prop);
        putLe32(msg + 16, ssData[0]);
        putLe32(msg + 20, ssData[1]);
        putLe32(msg + 24, ssData[2]);
        putLe32(msg + 28, ssData[3]);
        sendRc = qcom_glink_send(&gGlink, gPmicCh, msg, sizeof(msg));
    } else {
        uint8_t msg[24];
        putLe32(msg + 0,  kMsgOwnerBc);
        putLe32(msg + 4,  kMsgTypeReqResp);
        putLe32(msg + 8,  kOpXmSet);
        putLe32(msg + 12, 0u);
        putLe32(msg + 16, prop);
        putLe32(msg + 20, val);
        sendRc = qcom_glink_send(&gGlink, gPmicCh, msg, sizeof(msg));
    }
    if (sendRc != QcomGlinkOk) return false;
    gInFlight = true;
    gWriteInFlight = true;
    gMippsInFlight = true;
    gFlightIsSsAuthRead = false;
    gFlightOp = kOpXmSet;
    gFlightProp = prop;
    gFlightStartMs = nowMs();
    return true;
}

static void mippsVerifyHmac() {
    uint32_t adapId = 0;
    if (gSnapLock) {
        IOLockLock(gSnapLock);
        adapId = (uint32_t)gSnap.xm_adapter_id;
        IOLockUnlock(gSnapLock);
    }
    uint8_t msg[20];
    for (unsigned i = 0; i < 4u; ++i) {
        msg[i*4 + 0] = (uint8_t)(kMippsChal[i] >> 24);
        msg[i*4 + 1] = (uint8_t)(kMippsChal[i] >> 16);
        msg[i*4 + 2] = (uint8_t)(kMippsChal[i] >> 8);
        msg[i*4 + 3] = (uint8_t)(kMippsChal[i]);
    }
    msg[16] = (uint8_t)(adapId >> 24);
    msg[17] = (uint8_t)(adapId >> 16);
    msg[18] = (uint8_t)(adapId >> 8);
    msg[19] = (uint8_t)(adapId);

    uint8_t digest[32];
    hmacSha256(kMippsKeys[gMippsAttempt & 1u], msg, sizeof(msg), digest);
    uint32_t exp[4];
    for (unsigned i = 0; i < 4u; ++i) {
        exp[i] = ((uint32_t)digest[i*4] << 24) | ((uint32_t)digest[i*4+1] << 16) |
                 ((uint32_t)digest[i*4+2] << 8) | (uint32_t)digest[i*4+3];
        /* Second 16 bytes of HMAC-SHA256 for REVERSE_AUTHEN (cmd 8, required by 120W MDY-12-ED!) */
        gMippsRevAuthWords[i] = ((uint32_t)digest[16u + i*4] << 24) | ((uint32_t)digest[16u + i*4+1] << 16) |
                                ((uint32_t)digest[16u + i*4+2] << 8) | (uint32_t)digest[16u + i*4+3];
    }
    bool match = (adapId != 0u) &&
                 (gMippsLastAuthResp[0] == exp[0]) && (gMippsLastAuthResp[1] == exp[1]) &&
                 (gMippsLastAuthResp[2] == exp[2]) && (gMippsLastAuthResp[3] == exp[3]);
    gMippsAuthOk = match;
    if (gSnapLock) {
        IOLockLock(gSnapLock);
        gSnap.mipps_auth_ok = match ? 1u : 0u;
        IOLockUnlock(gSnapLock);
    }
    IOLog("ODIN_ADSP: MiPPS auth id=%08x resp=%08x%08x exp=%08x%08x match=%d\n",
          adapId, gMippsLastAuthResp[0], gMippsLastAuthResp[1], exp[0], exp[1], match ? 1 : 0);
    wallLogAppend("id=%x a=%08x e=%08x ok=%d", adapId, gMippsLastAuthResp[0], exp[0], match ? 1 : 0);
}

static void onMippsResponse(uint32_t op, const uint8_t *data, uint32_t len) {
    const uint64_t now = nowMs();
    gInFlight = false;
    gWriteInFlight = false;
    gMippsInFlight = false;
    const bool wasSsRead = gFlightIsSsAuthRead;
    gFlightIsSsAuthRead = false;

    if (op == kOpXmSet) {
        const int32_t rc = (len >= 24u) ? (int32_t)le32(data + 20) : 0;
        switch (gMippsStage) {
        case kMippsClear:
            gMippsStage = kMippsVdm1Send;
            gMippsWaitUntilMs = now + 60ULL;
            break;
        case kMippsVdm1Send:
            gMippsStage = kMippsVdm1Wait;
            gMippsWaitUntilMs = now + 40ULL;
            gMippsStepDeadlineMs = now + 1200ULL;
            break;
        case kMippsVdm2Send:
            gMippsStage = kMippsVdm2Wait;
            gMippsWaitUntilMs = now + 40ULL;
            gMippsStepDeadlineMs = now + 1200ULL;
            break;
        case kMippsVdm3Send:
            gMippsStage = kMippsVdm3Wait;
            gMippsWaitUntilMs = now + 40ULL;
            gMippsStepDeadlineMs = now + 1200ULL;
            break;
        case kMippsSeedSend:
            wallLogAppend("s%u=%d", gMippsAttempt, rc);
            gMippsStage = kMippsSeedWait;
            gMippsWaitUntilMs = now + 60ULL;
            gMippsStepDeadlineMs = now + 2000ULL;
            break;
        case kMippsAuthSend:
            wallLogAppend("c%u=%d", gMippsAttempt, rc);
            gMippsStage = kMippsAuthWait;
            gMippsWaitUntilMs = now + 60ULL;
            gMippsStepDeadlineMs = now + 2000ULL;
            break;
        case kMippsVerified:
            wallLogAppend("v6=%d", rc);
            if (gMippsAuthOk) {
                gMippsStage = kMippsRevAuthSend;
                gMippsWaitUntilMs = now + 100ULL;
            } else {
                gMippsStage = kMippsRemComp;
                gMippsWaitUntilMs = now + 100ULL;
            }
            break;
        case kMippsRevAuthSend:
            wallLogAppend("v8=%d", rc);
            gMippsStage = kMippsRevAuthWait;
            gMippsWaitUntilMs = now + 60ULL;
            gMippsStepDeadlineMs = now + 1500ULL;
            break;
        case kMippsRemComp:
            wallLogAppend("v7=%d", rc);
            gMippsStage = kMippsPdGate;
            /* Give 120W MDY-12-ED 400ms to advertise 20V/6A PPS APDOs after v6+v8+v7! */
            gMippsWaitUntilMs = now + 400ULL;
            break;
        case kMippsPdGate:
            wallLogAppend("pdv=%d", rc);
            gMippsStage = kMippsDone;
            if (gSnapLock) {
                IOLockLock(gSnapLock);
                gMippsDoneRealType = gSnap.usb_real_type;
                IOLockUnlock(gSnapLock);
            }
            /* Re-read UCSI CONN_STATUS + PDOs + XM scan at +1.5s and +5.0s! */
            gUcsiPostRefreshMs = now + 1500ULL;
            gUcsiPostRefresh2Ms = now + 5000ULL;
            gScanRequested = true;
            startPollCycle(false);
            break;
        default:
            break;
        }
        return;
    }

    /* kOpXmGet response for MiPPS state machine */
    if (wasSsRead && gMippsStage == kMippsAuthRead) {
        if (len >= 32u) {
            gMippsLastAuthResp[0] = le32(data + 16);
            gMippsLastAuthResp[1] = le32(data + 20);
            gMippsLastAuthResp[2] = le32(data + 24);
            gMippsLastAuthResp[3] = le32(data + 28);
        } else {
            memset(gMippsLastAuthResp, 0, sizeof(gMippsLastAuthResp));
            wallLogAppend("aLen=%u", len);
        }
        mippsVerifyHmac();
        if (!gMippsAuthOk && gMippsAttempt == 0u) {
            /* Retry once with SEEDS[1] / KEYS[1] after 1s settle */
            gMippsAttempt = 1u;
            gMippsStage = kMippsVdm1Send;
            gMippsWaitUntilMs = now + 1000ULL;
            return;
        }
        gMippsStage = kMippsVerified;
        gMippsWaitUntilMs = now + 20ULL;
        return;
    }

    const int32_t val = (len >= 24u) ? (int32_t)le32(data + 16) : 0;
    const uint32_t rc = (len >= 24u) ? le32(data + 20) : 1u;
    switch (gMippsStage) {
    case kMippsVdm1Wait:
        if (rc == 0u && val == 1) {
            gSnap.mipps_uvdm_state = 1u;
            gMippsStage = kMippsVdm1Val;
            gMippsWaitUntilMs = now + 10ULL;
        } else if (now >= gMippsStepDeadlineMs) {
            wallLogAppend("v1T=%d", val);
            gMippsStage = kMippsVdm2Send;
        } else {
            gMippsWaitUntilMs = now + 50ULL;
        }
        break;
    case kMippsVdm1Val:
        wallLogAppend("v1=%x", (unsigned)val);
        gMippsStage = kMippsVdm2Send;
        gMippsWaitUntilMs = now + 10ULL;
        break;
    case kMippsVdm2Wait:
        if (rc == 0u && val == 2) {
            gSnap.mipps_uvdm_state = 2u;
            gMippsStage = kMippsVdm2Val;
            gMippsWaitUntilMs = now + 10ULL;
        } else if (now >= gMippsStepDeadlineMs) {
            wallLogAppend("v2T=%d", val);
            gMippsStage = kMippsVdm3Send;
        } else {
            gMippsWaitUntilMs = now + 50ULL;
        }
        break;
    case kMippsVdm2Val:
        wallLogAppend("v2=%d", val);
        gMippsStage = kMippsVdm3Send;
        gMippsWaitUntilMs = now + 10ULL;
        break;
    case kMippsVdm3Wait:
        if (rc == 0u && val == 3) {
            gSnap.mipps_uvdm_state = 3u;
            gMippsStage = kMippsVdm3Val;
            gMippsWaitUntilMs = now + 10ULL;
        } else if (now >= gMippsStepDeadlineMs) {
            wallLogAppend("v3T=%d", val);
            gMippsStage = kMippsSeedSend;
        } else {
            gMippsWaitUntilMs = now + 50ULL;
        }
        break;
    case kMippsVdm3Val:
        wallLogAppend("v3=%d", val);
        gMippsStage = kMippsSeedSend;
        gMippsWaitUntilMs = now + 10ULL;
        break;
    case kMippsSeedWait:
        if (rc == 0u && val == 4) {
            gSnap.mipps_uvdm_state = 4u;
            gMippsStage = kMippsAuthSend;
            gMippsWaitUntilMs = now + 500ULL; /* Android ANDROID_CMD_SETTLE[4] = 500ms */
        } else if (now >= gMippsStepDeadlineMs) {
            wallLogAppend("v4T=%d", val);
            gMippsStage = kMippsAuthSend;
            gMippsWaitUntilMs = now + 500ULL;
        } else {
            gMippsWaitUntilMs = now + 50ULL;
        }
        break;
    case kMippsAuthWait:
        if (rc == 0u && val == 5) {
            gSnap.mipps_uvdm_state = 5u;
            gMippsStage = kMippsAuthRead;
            gMippsWaitUntilMs = now + 500ULL; /* Android ANDROID_CMD_SETTLE[5] = 500ms */
        } else if (now >= gMippsStepDeadlineMs) {
            wallLogAppend("v5T=%d", val);
            gMippsStage = kMippsAuthRead;
            gMippsWaitUntilMs = now + 500ULL;
        } else {
            gMippsWaitUntilMs = now + 50ULL;
        }
        break;
    case kMippsRevAuthWait:
        if (rc == 0u && val == 8) {
            gSnap.mipps_uvdm_state = 8u;
            wallLogAppend("v8ok");
            gMippsStage = kMippsRemComp;
            gMippsWaitUntilMs = now + 100ULL;
        } else if (now >= gMippsStepDeadlineMs) {
            wallLogAppend("v8T=%d", val);
            gMippsStage = kMippsRemComp;
            gMippsWaitUntilMs = now + 100ULL;
        } else {
            gMippsWaitUntilMs = now + 50ULL;
        }
        break;
    default:
        break;
    }
}

static bool pumpMipps(uint64_t now) {
    if (gMippsStage == kMippsIdle || gMippsStage == kMippsDone) return false;
    if (!gXmLayoutVerified) return false;
    if (now < gMippsWaitUntilMs) return false;

    const uint32_t R = gXmBaseR;
    switch (gMippsStage) {
    case kMippsClear:
        /* Ensure INPUT_SUSPEND=0 and VERIFY_PROCESS=0 (NEVER set VERIFY_PROCESS=1!), clear stale PD_VERIFED */
        queueWrite(kOpXmSet, R - 1u, 0u, 10u);
        queueWrite(kOpXmSet, R + 1u, 0u, 10u);
        return mippsSendSet(R + 13u, 0u, nullptr);
    case kMippsVdm1Send:
        return mippsSendSet(R + 2u, 0u, nullptr);
    case kMippsVdm1Wait:
    case kMippsVdm2Wait:
    case kMippsVdm3Wait:
    case kMippsSeedWait:
    case kMippsAuthWait:
    case kMippsRevAuthWait:
        return mippsSendGet(R + 15u, false); /* XM_PROP_UVDM_STATE */
    case kMippsVdm1Val:
        return mippsSendGet(R + 2u, false);
    case kMippsVdm2Send:
        return mippsSendSet(R + 3u, 0u, nullptr);
    case kMippsVdm2Val:
        return mippsSendGet(R + 3u, false);
    case kMippsVdm3Send:
        return mippsSendSet(R + 4u, 0u, nullptr);
    case kMippsVdm3Val:
        return mippsSendGet(R + 4u, false);
    case kMippsSeedSend:
        return mippsSendSet(R + 5u, 0u, kMippsSeeds[gMippsAttempt & 1u]);
    case kMippsAuthSend:
        return mippsSendSet(R + 6u, 0u, kMippsChal);
    case kMippsAuthRead:
        return mippsSendGet(R + 6u, true); /* 32-byte xm_ss_auth_resp_msg GET */
    case kMippsVerified:
        /* 120W MDY-12-ED sequence (ianchb/xiaomi-mipps-auth): 6=VERIFIED -> 8=REVERSE_AUTHEN -> 7=REMOVE_COMP */
        return mippsSendSet(R + 7u, gMippsAuthOk ? 1u : 0u, nullptr);
    case kMippsRevAuthSend:
        return mippsSendSet(R + 9u, 0u, gMippsRevAuthWords);
    case kMippsRemComp:
        return mippsSendSet(R + 8u, gMippsAuthOk ? 1u : 0u, nullptr);
    case kMippsPdGate:
        /* Always assert PD_VERIFED=1 for genuine Xiaomi / standard PPS fast-charge path */
        return mippsSendSet(R + 13u, 1u, nullptr);
    default:
        return false;
    }
}

static void evaluateXiaomi120W() {
    if (!gEnable120W || !gPmicUp || !gSnapLock) return;

    IOLockLock(gSnapLock);
    const OdinAdspBatterySnapshot s = gSnap;
    IOLockUnlock(gSnapLock);

    /* 1. Authenticate genuine MIX 4 battery pack so ADSP doesn't throttle FCC */
    if (!gAuthWriteSent && s.batt_valid && s.xm_authentic == 0) {
        gAuthWriteSent = true;
        IOLog("ODIN_ADSP: setting XM_PROP_AUTHENTIC=1\n");
        queueWrite(kOpXmSet, kXmAuthentic, 1u);
    }

    if (!gXmLayoutVerified) return;
    const uint32_t R = gXmBaseR;

    /* 2. Sync display blank state so ADSP uses stock MIUI/HyperOS screen-on/off thermal tables */
    const int32_t blank = (polaris_fb_power_off != 0u) ? 1 : 0;
    if (blank != gLastBlankSent) {
        gLastBlankSent = blank;
        queueWrite(kOpXmSet, R + 28u, (uint32_t)blank);
    }

    /* 3. Unlock Xiaomi MiPPS 120W / Standard PPS dual-SMB1396 fast charging.
     * ONLY trigger on actual PD (6) / PD_PPS (8) wall chargers (NEVER PC USB-SDP/CDP 1/2/3!). */
    if (s.usb_online) {
        const bool isWallPd = (s.usb_real_type == kUsbTypePdPps) ||
                              (s.usb_real_type == kUsbTypePd);
        if (isWallPd) {
            if (!gWallSessionActive) {
                IOLockLock(gSnapLock);
                wallLogResetLocked(nowMs());
                wallLogAppendLocked("plug rt=%d st=%d sv=%x id=%x v=%d i=%d",
                                    s.usb_real_type, s.xm_current_state,
                                    (unsigned)s.xm_adapter_svid, (unsigned)s.xm_adapter_id,
                                    s.usb_uv / 1000, s.usb_ua / 1000);
                IOLockUnlock(gSnapLock);
            }
            /* Step 3a: On wall PD/PPS attach, wait for SNK_Ready (31) if available, then run UCSI GET_PDOS + SET_UOR(Host) */
            if (gUcsiStage == kUcsiIdle && !gUcsiWallDone && !gUcsiWallRequested) {
                gUcsiWallRequested = true;
                IOLog("ODIN_ADSP: wall PD/PPS detected (rt=%d st=%d), requesting UCSI PDOs + Host DR_SWAP\n",
                      s.usb_real_type, s.xm_current_state);
                return;
            }
            if (gUcsiStage != kUcsiOff && !gUcsiWallDone) {
                return;
            }

            /* Step 3b: Start step-by-step MiPPS UVDM + HMAC-SHA256 handshake */
            if (gMippsStage == kMippsIdle) {
                gMippsStage = kMippsClear;
                gMippsAttempt = 0;
                gMippsAuthOk = false;
                gMippsWaitUntilMs = nowMs() + 100ULL;
                IOLog("ODIN_ADSP: starting MiPPS UVDM state machine (R=%u rt=%d svid=%#x id=%#x)\n",
                      R, s.usb_real_type, (unsigned)s.xm_adapter_svid, (unsigned)s.xm_adapter_id);
            } else if (gMippsStage == kMippsDone &&
                       s.usb_real_type == kUsbTypePdPps &&
                       gMippsDoneRealType != kUsbTypePdPps) {
                /* Fixed PD transitioned to PD_PPS! Refresh UCSI PDOs and re-run MiPPS if not yet authed */
                gMippsDoneRealType = kUsbTypePdPps;
                gUcsiPostRefreshMs = nowMs() + 200ULL;
                if (!gMippsAuthOk) {
                    wallLogAppend("ppsRetry");
                    gMippsStage = kMippsClear;
                    gMippsAttempt = 0;
                    gMippsWaitUntilMs = nowMs() + 400ULL;
                } else {
                    queueWrite(kOpXmSet, R + 13u, 1u, 50u);
                }
            }
        }
    }
}

static void onPmicReceive(void *, QcomGlinkChannel *, const uint8_t *data, uint32_t len) {
    if (!data || len < 12u) return;
    const uint32_t owner = le32(data + 0);
    const uint32_t op    = le32(data + 8);
    if (owner == kMsgOwnerUc) {
        onUcsiReceive(op, data, len);
        return;
    }
    if (owner != kMsgOwnerBc) return;

    if (op == kOpNotifyInd) {
        if (gSnapLock) {
            IOLockLock(gSnapLock);
            gSnap.notifications++;
            IOLockUnlock(gSnapLock);
        }
        startPollCycle(false);
        return;
    }

    if (op == kOpSetNotify) {
        return;
    }

    /* Route MiPPS state-machine replies first */
    if (gInFlight && gMippsInFlight && op == gFlightOp) {
        onMippsResponse(op, data, len);
        return;
    }

    if (op == kOpBattSet || op == kOpUsbSet || op == kOpXmSet) {
        if (gInFlight && gWriteInFlight && op == gFlightOp) {
            const int32_t rc = (len >= 24u) ? (int32_t)le32(data + 20) : 0;
            IOLog("ODIN_ADSP: write op=%#x prop=%u -> rc=%d\n", op, gFlightProp, rc);
            gInFlight = false;
            gWriteInFlight = false;
            startPollCycle(false);
        }
        return;
    }

    if (gInFlight && !gWriteInFlight && len >= 24u && op == gFlightOp) {
        const uint32_t prop = le32(data + 12);
        const int32_t val   = (int32_t)le32(data + 16);
        const uint32_t rc   = le32(data + 20);
        if (prop == gFlightProp) {
            gInFlight = false;
            if (gScanning) {
                if (prop < kXmScanMax) {
                    gScanOk[prop] = (rc == 0u) ? 1u : 0u;
                    gScanVal[prop] = (rc == 0u) ? val : 0;
                }
                gScanProp++;
                if (gScanProp >= kXmScanMax) {
                    gScanning = false;
                    finishXmScan();
                    evaluateXiaomi120W();
                }
                return;
            }
            if (rc == 0u) {
                applyReadValue(op, prop, val);
            }
            if (gReadCursor < kReadCount) gReadCursor++;
            if (gReadCursor >= kReadCount) {
                gCycleCount++;
                gLastCycleMs = nowMs();
                if (gSnapLock) {
                    IOLockLock(gSnapLock);
                    gSnap.poll_cycles = gCycleCount;
                    IOLockUnlock(gSnapLock);
                }
                evaluateXiaomi120W();
            }
        }
    }
}

static void pumpPmicProtocol() {
    if (!gPmicUp || !gPmicCh || !gPmicCh->up) return;
    const uint64_t now = nowMs();

    /* Send notification subscription once */
    if (!gNotifySent) {
        uint8_t msg[28];
        memset(msg, 0, sizeof(msg));
        putLe32(msg + 0, kMsgOwnerBc);
        putLe32(msg + 4, kMsgTypeNotify);
        putLe32(msg + 8, kOpSetNotify);
        if (qcom_glink_send(&gGlink, gPmicCh, msg, sizeof(msg)) == QcomGlinkOk) {
            gNotifySent = true;
            IOLog("ODIN_ADSP: BC_SET_NOTIFY_REQ sent\n");
        }
        return;
    }

    /* Check in-flight timeout (1000 ms) */
    if (gInFlight) {
        if (now - gFlightStartMs >= 1000ULL) {
            IOLog("ODIN_ADSP: pmic req timeout op=%#x prop=%u\n", gFlightOp, gFlightProp);
            gInFlight = false;
            gFlightIsSsAuthRead = false;
            if (gMippsInFlight) {
                gMippsInFlight = false;
                wallLogAppend("mTo=%d", (int)gMippsStage);
                if (gMippsStage < kMippsPdGate) {
                    gMippsStage = kMippsPdGate;
                    gMippsWaitUntilMs = now + 50ULL;
                } else {
                    gMippsStage = kMippsDone;
                }
            } else if (gScanning) {
                gScanProp++;
                if (gScanProp >= kXmScanMax) {
                    gScanning = false;
                    finishXmScan();
                }
            } else if (!gWriteInFlight && gReadCursor < kReadCount) {
                gReadCursor++;
            }
            gWriteInFlight = false;
        }
        return;
    }

    /* Priority 0: UCSI (0x800b) init, GET_PDOS, and Host DR_SWAP */
    if (pumpUcsi(now)) return;

    /* Priority 1: queued writes (respecting optional settle delay) */
    if (gWriteCount > 0u) {
        if (now < gNextWriteAllowedMs) return;
        PendingWrite w = gWriteQ[gWriteHead];
        int sendRc;
        if (w.is_ss_auth) {
            uint8_t msg[32];
            putLe32(msg + 0,  kMsgOwnerBc);
            putLe32(msg + 4,  kMsgTypeReqResp);
            putLe32(msg + 8,  w.opcode);
            putLe32(msg + 12, w.prop);
            putLe32(msg + 16, w.ss_data[0]);
            putLe32(msg + 20, w.ss_data[1]);
            putLe32(msg + 24, w.ss_data[2]);
            putLe32(msg + 28, w.ss_data[3]);
            sendRc = qcom_glink_send(&gGlink, gPmicCh, msg, sizeof(msg));
        } else {
            uint8_t msg[24];
            putLe32(msg + 0,  kMsgOwnerBc);
            putLe32(msg + 4,  kMsgTypeReqResp);
            putLe32(msg + 8,  w.opcode);
            putLe32(msg + 12, 0u);
            putLe32(msg + 16, w.prop);
            putLe32(msg + 20, w.value);
            sendRc = qcom_glink_send(&gGlink, gPmicCh, msg, sizeof(msg));
        }
        if (sendRc == QcomGlinkOk) {
            gWriteHead = (gWriteHead + 1u) % kWriteQCap;
            gWriteCount--;
            gInFlight = true;
            gWriteInFlight = true;
            gFlightOp = w.opcode;
            gFlightProp = w.prop;
            gFlightStartMs = now;
            gNextWriteAllowedMs = now + (uint64_t)w.settle_ms;
        }
        return;
    }

    /* Priority 1.2: Step-by-step Xiaomi MiPPS UVDM + HMAC-SHA256 engine */
    if (pumpMipps(now)) return;

    /* Priority 1.5: read-only XM_PROP 0..115 discovery scan (after initial USB read) */
    if (!gScanning && gScanRequested && gHaveUsbRealType && gReadCursor >= kReadCount) {
        gScanRequested = false;
        gScanning = true;
        gScanProp = 0;
        memset(gScanOk, 0, sizeof(gScanOk));
        memset(gScanVal, 0, sizeof(gScanVal));
    }
    if (gScanning) {
        while (gScanProp < kXmScanMax && gScanProp == 1u) gScanProp++; /* skip VERIFY_DIGEST (36-byte blob) */
        if (gScanProp >= kXmScanMax) {
            gScanning = false;
            finishXmScan();
            evaluateXiaomi120W();
            return;
        }
        uint8_t msg[24];
        putLe32(msg + 0,  kMsgOwnerBc);
        putLe32(msg + 4,  kMsgTypeReqResp);
        putLe32(msg + 8,  kOpXmGet);
        putLe32(msg + 12, 0u);
        putLe32(msg + 16, gScanProp);
        putLe32(msg + 20, 0u);
        if (qcom_glink_send(&gGlink, gPmicCh, msg, sizeof(msg)) == QcomGlinkOk) {
            gInFlight = true;
            gWriteInFlight = false;
            gFlightOp = kOpXmGet;
            gFlightProp = gScanProp;
            gFlightTag = 0;
            gFlightStartMs = now;
        }
        return;
    }

    /* Priority 2: periodic poll cycle every 2000 ms */
    if (gReadCursor >= kReadCount) {
        if (now - gLastCycleMs >= 2000ULL) {
            startPollCycle(false);
        } else {
            return;
        }
    }

    while (gReadCursor < kReadCount) {
        const ReadSpec &r = kReads[gReadCursor];
        if ((r.slow && !gSlowCycle) || (r.needXmLayout && !gXmLayoutVerified)) {
            gReadCursor++;
            continue;
        }
        const uint32_t wireProp = (r.opcode == kOpXmGet) ? resolveXmProp(r.prop) : r.prop;
        uint8_t msg[24];
        putLe32(msg + 0,  kMsgOwnerBc);
        putLe32(msg + 4,  kMsgTypeReqResp);
        putLe32(msg + 8,  r.opcode);
        putLe32(msg + 12, 0u);
        putLe32(msg + 16, wireProp);
        putLe32(msg + 20, 0u);
        if (qcom_glink_send(&gGlink, gPmicCh, msg, sizeof(msg)) == QcomGlinkOk) {
            gInFlight = true;
            gWriteInFlight = false;
            gFlightOp = r.opcode;
            gFlightProp = wireProp;
            gFlightTag = r.prop;
            gFlightStartMs = now;
        }
        return;
    }

    /* Finished all skipped tail entries */
    gCycleCount++;
    gLastCycleMs = now;
    if (gSnapLock) {
        IOLockLock(gSnapLock);
        gSnap.poll_cycles = gCycleCount;
        IOLockUnlock(gSnapLock);
    }
    evaluateXiaomi120W();
}

static uint8_t *allocIntent(uint32_t size) {
    return static_cast<uint8_t *>(IOMallocData(size));
}

static void freeIntent(uint8_t *data, uint32_t size) {
    if (data) IOFreeData(data, size);
}

static void serviceGlink() {
    if (!gGlinkStarted) return;
    if (!gGlink.rx.data) {
        uint32_t rxSize = 0;
        volatile uint8_t *rx = findSmemItem(kItemGlinkRx, &rxSize);
        if (rx && rxSize) {
            qcom_glink_set_rx(&gGlink, rx, rxSize);
            IOLog("ODIN_ADSP: GLINK RX FIFO ready (%u bytes)\n", rxSize);
        }
    }
    const bool wasAgreed = (gGlink.version_agreed != 0);
    qcom_glink_poll(&gGlink);
    if (!wasAgreed && gGlink.version_agreed) {
        IOLog("ODIN_ADSP: GLINK version agreed (features=%#x)\n", gGlink.features);
        setStage(kStageGlink);
    }
    if (gSnapLock) {
        IOLockLock(gSnapLock);
        gSnap.glink_up = gGlink.version_agreed ? 1u : 0u;
        gSnap.glink_rx = gGlink.rx_messages;
        gSnap.glink_tx = gGlink.tx_messages;
        IOLockUnlock(gSnapLock);
    }
    pumpPmicProtocol();
}

/* ---- Main ADSP bring-up & service thread ---- */
static bool bootAdsp() {
    /* 1. Map SMEM, TCSR mutex, IPCC, AOSS QMP */
    if (!mapWindow(gSmemW,  kSmemBase,    kSmemSize) ||
        !mapWindow(gMutexW, kMutexBase,   0x1000ULL) ||
        !mapWindow(gIpccW,  kIpccBase,    0x1000ULL) ||
        !mapWindow(gAossW,  kAossQmpBase, 0x1000ULL)) {
        setStage(-kStageMapped, -12);
        setInfo("MMIO window map failed");
        return false;
    }
    gSmem = { gSmemW.va, (uint32_t)kSmemSize };
    setStage(kStageMapped);

    /* 2. Locate SMEM partition (APPS=0, ADSP=2) */
    int rc = qcom_smem_partition(&gSmem, QCOM_SMEM_HOST_APPS, kRemotePid, &gPart);
    if (rc != QcomSmemOk) {
        setStage(-kStageSurveyed, rc);
        setInfo("SMEM APPS-ADSP partition missing (rc=%d)", rc);
        return false;
    }
    gHavePart = true;
    setStage(kStageSurveyed);

    /* Check if ADSP is already running (e.g. from bootloader) */
    if (volatile uint8_t *in = findSmemItem(kItemSmp2pIn, nullptr)) {
        QcomSmp2p view = {};
        view.in = reinterpret_cast<volatile uint32_t *>(in);
        view.local_pid = 0;
        view.remote_pid = kRemotePid;
        int idx = (qcom_smp2p_check_in(view.in, 0, kRemotePid) == 0)
                  ? qcom_smp2p_find_in(&view, "slave-kernel") : -1;
        if (idx >= 0) {
            uint32_t bits = qcom_smp2p_in_value(&view, idx);
            if ((bits & kSmp2pReady) && !(bits & kSmp2pFatal)) {
                gSlaveBits = bits;
                initDoorbells();
                setInfo("ADSP already ready (slave=%#x), attaching GLINK", bits);
                setStage(kStageReady);
                return true;
            }
        }
    }

    /* 3. Open stock signed image/adsp from modem_a (fallback modem_b) */
    ModemAdspImage img = {};
    rc = openAdspFromModem(img);
    if (rc != 0) {
        setStage(-kStageFirmware, rc);
        setInfo("failed to open adsp firmware from modem_a/b (rc=%d)", rc);
        return false;
    }
    setStage(kStageFirmware);

    /* 4. Allocate SMP2P outbound item 429 & init master-kernel */
    rc = allocSmemItem(kItemSmp2pOut, QCOM_SMP2P_ITEM_BYTES);
    volatile uint8_t *outItem = findSmemItem(kItemSmp2pOut, nullptr);
    if (rc != 0 || !outItem) {
        setStage(-kStageSmp2p, rc ? rc : -2);
        setInfo("SMEM item 429 alloc failed (rc=%d)", rc);
        releaseAdspImage(img);
        return false;
    }
    qcom_smp2p_init_out(&gSmp2p, reinterpret_cast<volatile uint32_t *>(outItem), 0, kRemotePid);
    (void)qcom_smp2p_add_entry(&gSmp2p, "master-kernel");
    setStage(kStageSmp2p);

    /* 5. Configure IPCC doorbells */
    initDoorbells();
    kickSmp2p();
    setStage(kStageDoorbells);

    /* 6. AOSS QMP load_state "adsp" on */
    qcom_qmp_init(&gQmp, reinterpret_cast<volatile uint32_t *>(gAossW.va), 0x400u, kickAop, nullptr);
    uint64_t qmpEnd = nowMs() + 1500ULL;
    while (nowMs() < qmpEnd) {
        int st = qcom_qmp_step(&gQmp);
        if (st == QcomQmpOpen || st < 0) break;
        drainDoorbells();
        IOSleep(5);
    }
    if (gQmp.state == QcomQmpOpen) {
        qcom_qmp_send(&gQmp, "{class: image, res: load_state, name: adsp, val: on}");
        uint64_t sendEnd = nowMs() + 1000ULL;
        while (nowMs() < sendEnd) {
            if (qcom_qmp_step(&gQmp) == QcomQmpOpen) break;
            drainDoorbells();
            IOSleep(5);
        }
        if (gQmp.state != QcomQmpOpen) {
            qcom_qmp_abandon(&gQmp);
            IOLog("ODIN_ADSP: QMP load_state timed out (continuing)\n");
        } else {
            IOLog("ODIN_ADSP: QMP load_state adsp=on accepted\n");
        }
    } else {
        IOLog("ODIN_ADSP: QMP handshake state=%d (continuing)\n", gQmp.state);
    }
    setStage(kStageQmp);

    /* 7. Proxy power rails (lcx.lvl + lmx.lvl) */
    voteProxyRails(true);
    setStage(kStageRails);

    /* 8. Safety guard: verify pil_adsp_region@86100000 is outside XNU RAM */
    const uint64_t span = img.mdt.relocatable ? qcom_mdt_span(&img.mdt) : kAdspSize;
    if (span == 0 || span > kAdspSize) {
        setStage(-kStageMeta, -22);
        setInfo("invalid ADSP span %#llx > %#llx", (unsigned long long)span, (unsigned long long)kAdspSize);
        voteProxyRails(false);
        releaseAdspImage(img);
        return false;
    }
    for (uint64_t off = 0; off < kAdspSize; off += 4096ULL) {
        if (pmap_valid_address(kAdspBase + off)) {
            setStage(-kStageMeta, -14);
            setInfo("REFUSED: ADSP carveout %#llx overlaps XNU RAM", (unsigned long long)(kAdspBase + off));
            voteProxyRails(false);
            releaseAdspImage(img);
            return false;
        }
    }

    /* Prepare physically contiguous metadata blob */
    const uint64_t metaBytes = qcom_mdt_metadata_size(&img.mdt);
    img.meta = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task,
        (IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryPhysicallyContiguous,
        metaBytes,
        0xfffffffffffff000ULL);
    if (!img.meta || img.meta->prepare() != kIOReturnSuccess) {
        setStage(-kStageMeta, -12);
        setInfo("metadata alloc failed (%llu bytes)", (unsigned long long)metaBytes);
        voteProxyRails(false);
        releaseAdspImage(img);
        return false;
    }
    uint8_t *metaVa = static_cast<uint8_t *>(img.meta->getBytesNoCopy());
    if (qcom_mdt_metadata(&img.mdt, mdtImageRead, &img, metaVa, metaBytes) != QcomMdtOk) {
        setStage(-kStageMeta, -5);
        setInfo("metadata read failed");
        voteProxyRails(false);
        releaseAdspImage(img);
        return false;
    }
    cleanToPoc(metaVa, metaBytes);
    const uint64_t metaPa = img.meta->getPhysicalSegment(0, nullptr, kIOMemoryMapperNone);
    if (!metaPa || (metaPa & 0xfffULL)) {
        setStage(-kStageMeta, -14);
        setInfo("bad metadata PA %#llx", (unsigned long long)metaPa);
        voteProxyRails(false);
        releaseAdspImage(img);
        return false;
    }
    setStage(kStageMeta);

    /* 9. PAS_INIT_IMAGE(1, metaPa) */
    uint64_t ans = 0;
    int64_t scmRc = scmCall("PAS_INIT_IMAGE", kScmPasInit, 2ULL | (2ULL << 6), kPasAdsp, metaPa, 0, &ans);
    if (scmRc != 0) {
        setStage(-kStageInitImg, (int32_t)scmRc);
        setInfo("PAS_INIT_IMAGE failed rc=%lld", (long long)scmRc);
        voteProxyRails(false);
        releaseAdspImage(img);
        return false;
    }
    setStage(kStageInitImg);

    /* 10. PAS_MEM_SETUP(1, 0x86100000, span) */
    if (img.mdt.relocatable) {
        scmRc = scmCall("PAS_MEM_SETUP", kScmPasMemSetup, 3ULL, kPasAdsp, kAdspBase, span, &ans);
        if (scmRc != 0) {
            setStage(-kStageMemSetup, (int32_t)scmRc);
            setInfo("PAS_MEM_SETUP failed rc=%lld", (long long)scmRc);
            scmCall("PAS_SHUTDOWN", kScmPasShutdown, 1ULL, kPasAdsp, 0, 0, &ans);
            voteProxyRails(false);
            releaseAdspImage(img);
            return false;
        }
    }
    setStage(kStageMemSetup);

    /* 11. Load ELF segments into pil_adsp_region@86100000 (write-combined) */
    Window carve = {};
    if (!mapWindow(carve, kAdspBase, span, kIOMapWriteCombineCache)) {
        setStage(-kStageSegments, -12);
        setInfo("carveout map failed");
        scmCall("PAS_SHUTDOWN", kScmPasShutdown, 1ULL, kPasAdsp, 0, 0, &ans);
        voteProxyRails(false);
        releaseAdspImage(img);
        return false;
    }
    constexpr size_t kChunk = 128u * 1024u;
    uint8_t *bounce = static_cast<uint8_t *>(IOMallocData(kChunk));
    int loadRc = bounce ? 0 : -12;
    unsigned loadedSegs = 0;
    for (unsigned i = 0; loadRc == 0 && i < img.mdt.count; ++i) {
        const QcomMdtSegment &s = img.mdt.segment[i];
        if (!s.load) continue;
        uint64_t at = 0;
        if (qcom_mdt_place(&img.mdt, i, kAdspBase, span, &at) != QcomMdtOk) {
            loadRc = -7;
            break;
        }
        volatile uint8_t *dst = carve.va + at;
        for (uint64_t done = 0; done < s.file_size;) {
            size_t n = (s.file_size - done < kChunk) ? (size_t)(s.file_size - done) : kChunk;
            if (mdtImageRead(&img, s.file_offset + done, bounce, n) != 0) {
                loadRc = -5;
                break;
            }
            copyOutVolatile(dst + done, bounce, n);
            done += n;
        }
        if (loadRc == 0 && s.memory_size > s.file_size) {
            zeroOutVolatile(dst + s.file_size, s.memory_size - s.file_size);
        }
        loadedSegs++;
    }
    __asm__ volatile("dsb sy" ::: "memory");
    if (bounce) IOFreeData(bounce, kChunk);
    unmapWindow(carve);
    if (loadRc != 0) {
        setStage(-kStageSegments, loadRc);
        setInfo("segment load failed rc=%d (loaded=%u)", loadRc, loadedSegs);
        scmCall("PAS_SHUTDOWN", kScmPasShutdown, 1ULL, kPasAdsp, 0, 0, &ans);
        voteProxyRails(false);
        releaseAdspImage(img);
        return false;
    }
    IOLog("ODIN_ADSP: loaded %u ELF segments into %#llx (+%#llx)\n",
          loadedSegs, (unsigned long long)kAdspBase, (unsigned long long)span);
    setStage(kStageSegments);

    /* 12. PAS_AUTH_AND_RESET(1) */
    const uint64_t tBoot0 = nowMs();
    scmRc = scmCall("PAS_AUTH_AND_RESET", kScmPasAuthReset, 1ULL, kPasAdsp, 0, 0, &ans);
    if (scmRc != 0) {
        setStage(-kStageAuthReset, (int32_t)scmRc);
        setInfo("PAS_AUTH_AND_RESET failed rc=%lld", (long long)scmRc);
        scmCall("PAS_SHUTDOWN", kScmPasShutdown, 1ULL, kPasAdsp, 0, 0, &ans);
        voteProxyRails(false);
        releaseAdspImage(img);
        return false;
    }
    setStage(kStageAuthReset);

    /* 13. Wait up to 8s for SMP2P slave-kernel ready (bit 1) */
    const uint64_t waitEnd = nowMs() + 8000ULL;
    while (nowMs() < waitEnd) {
        (void)drainDoorbells();
        serviceSmp2p();
        if (gSlaveBits & (kSmp2pReady | kSmp2pFatal)) break;
        IOSleep(10);
    }
    const uint32_t readyMs = (uint32_t)(nowMs() - tBoot0);
    releaseAdspImage(img); /* metadata no longer needed after auth */

    if (!(gSlaveBits & kSmp2pReady) || (gSlaveBits & kSmp2pFatal)) {
        char crash[80];
        readCrashReason(crash, sizeof(crash));
        setStage(-kStageReady, (gSlaveBits & kSmp2pFatal) ? -5 : -60);
        setInfo("ADSP boot failed slave=%#x crash=%s", gSlaveBits, crash[0] ? crash : "timeout");
        scmCall("PAS_SHUTDOWN", kScmPasShutdown, 1ULL, kPasAdsp, 0, 0, &ans);
        voteProxyRails(false);
        return false;
    }

    if (gSnapLock) {
        IOLockLock(gSnapLock);
        gSnap.ready_ms = readyMs;
        IOLockUnlock(gSnapLock);
    }
    setInfo("ADSP ready in %u ms (slave=%#x)", readyMs, gSlaveBits);
    setStage(kStageReady);
    return true;
}

static bool startGlink() {
    int rc = allocSmemItem(kItemGlinkDesc, 32u);
    if (rc == 0) rc = allocSmemItem(kItemGlinkTx, kGlinkFifoBytes);
    uint32_t txSize = 0;
    volatile uint8_t *desc = findSmemItem(kItemGlinkDesc, nullptr);
    volatile uint8_t *txf  = findSmemItem(kItemGlinkTx, &txSize);
    if (rc != 0 || !desc || !txf) {
        setStage(-kStageGlink, rc ? rc : -2);
        setInfo("GLINK SMEM alloc failed rc=%d", rc);
        return false;
    }
    volatile uint32_t *d = reinterpret_cast<volatile uint32_t *>(desc);
    /* Descriptor words: tx_tail=d[0], tx_head=d[1], rx_tail=d[2], rx_head=d[3] */
    const QcomGlinkFifo tx = { &d[1], &d[0], txf, txSize };
    const QcomGlinkFifo rx = { &d[3], &d[2], nullptr, 0 };
    qcom_glink_init(&gGlink, tx, rx, kickGlink, nullptr);
    gGlink.dynamic_intents = 1;
    gGlink.intent_alloc = allocIntent;
    gGlink.intent_free  = freeIntent;

    constexpr uint32_t kIntentSize  = 1024u;
    constexpr uint32_t kIntentCount = 8u;
    gPmicStorage = static_cast<uint8_t *>(IOMallocData(kIntentSize * kIntentCount));
    if (!gPmicStorage) {
        setStage(-kStageGlink, -12);
        return false;
    }
    const QcomGlinkClient client = { onPmicState, onPmicReceive };
    gPmicCh = qcom_glink_channel(&gGlink, "PMIC_RTR_ADSP_APPS",
                                 kIntentSize, kIntentCount, gPmicStorage,
                                 &client, nullptr, 0 /* ADSP initiates */);
    if (!gPmicCh) {
        setStage(-kStageGlink, -4);
        return false;
    }
    odin_audio_attach_glink(&gGlink);
    gGlinkStarted = true;
    IOLog("ODIN_ADSP: GLINK started (tx=%u bytes), waiting for PMIC_RTR_ADSP_APPS\n", txSize);
    serviceGlink();
    return true;
}

static void adspThreadMain(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "odin-adsp");
    if (gStartDelaySec > 0u) {
        IOLog("ODIN_ADSP: waiting %u s before ADSP PIL start\n", gStartDelaySec);
        IOSleep(gStartDelaySec * 1000u);
    }

    if (!bootAdsp() || !startGlink()) {
        return;
    }

    uint32_t lastUnknown = 0;
    for (;;) {
        uint32_t bits = drainDoorbells();
        serviceSmp2p();
        serviceGlink();
        odin_audio_tick();

        if (gGlink.unknown_opens != lastUnknown) {
            lastUnknown = gGlink.unknown_opens;
            IOLog("ODIN_ADSP: GLINK remote channels seen: %s\n", gGlink.unknown_names);
        }

        /* Fast poll (1 ms) while audio streaming or handshake in flight, calm 20 ms when idle */
        const bool ucsiBusy = (gUcsiStage != kUcsiOff && gUcsiStage != kUcsiIdle) || gUcsiInFlight || gUcsiWallRequested;
        const bool auBusy   = (odin_audio_is_busy() != 0);
        const bool busy = !gPmicUp || gInFlight || ucsiBusy || gScanning || gScanRequested || (gWriteCount > 0u) ||
                          (gReadCursor < kReadCount) || (gGlink.retry_pending != 0) || (bits != 0) || auBusy;
        IOSleep(auBusy ? 1u : (busy ? 2u : 20u));
    }
}

} // namespace

extern "C" void odin_adsp_charger_start(void) {
    if (gStarted) return;
    gStarted = true;

    PE_parse_boot_argn("odin-adsp", &gEnableAdsp, sizeof(gEnableAdsp));
    PE_parse_boot_argn("odin-adsp-delay", &gStartDelaySec, sizeof(gStartDelaySec));
    PE_parse_boot_argn("odin-120w", &gEnable120W, sizeof(gEnable120W));

    gSnapLock = IOLockAlloc();
    if (!gSnapLock) return;

    if (!gEnableAdsp) {
        setInfo("disabled by boot-arg odin-adsp=0");
        return;
    }

    thread_t th = nullptr;
    if (kernel_thread_start_priority(adspThreadMain, nullptr, 92 /* BASEPRI_PREEMPT */, &th) == KERN_SUCCESS) {
        thread_deallocate(th);
    } else if (kernel_thread_start(adspThreadMain, nullptr, &th) == KERN_SUCCESS) {
        thread_deallocate(th);
    } else {
        setInfo("kernel_thread_start failed");
    }
}

extern "C" void odin_adsp_get_battery(OdinAdspBatterySnapshot *out) {
    if (!out) return;
    if (!gSnapLock) {
        memset(out, 0, sizeof(*out));
        return;
    }
    IOLockLock(gSnapLock);
    *out = gSnap;
    IOLockUnlock(gSnapLock);
}
