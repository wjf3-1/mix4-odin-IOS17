extern "C" void odin_turnip_wait_backboardd(void);
extern "C" int printf(const char *, ...);
// SPDX-License-Identifier: MIT
// Xiaomi MIX 4 (odin, SM8350, Adreno 660) AGXAccelerator / NativeAdreno KMD
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <libkern/c++/OSKext.h>
#include <libkern/c++/OSMetaClass.h>
#include <mach/kmod.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include "OdinA660FirmwareData.h"
#include "NativeAdrenoABI.h"
#include "NativeAdrenoGpuContext.h"
#include "NativeAdrenoRing.h"
#include "NativeAdrenoSubmit.h"
#include "NativeAdrenoTimer.h"
#include "NativeAdrenoVm.h"
#include "NativeAdrenoSmmuMemory.h"
#include "NativeAdrenoSmmuContext.h"
#include "ArmSmmu4K.h"
#include "ArmSmmu4KMmio.h"
#include "ArmSmmu4KStreams.h"
#include "../GopFramebuffer/NativeGOPWire.h"

extern kmod_info_t g_kernel_kmod_info;

extern "C" {
extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void proc_name(int pid, void *buf, int size);
extern int proc_selfpid(void);
extern bool odin_a660_bringup_for_agx(vm_offset_t *gpu_out, vm_offset_t *gmu_out,
    vm_offset_t *gpucc_out, vm_offset_t *smmu_out, uint32_t *cb0_off_out);
extern void odin_epss_boost_cpu0(void);

IOService *native_adreno_accelerator_allocate(void);
IOReturn native_adreno_publish(NativeAdrenoVm *vm, NativeAdrenoSubmit *submit,
                               NativeAdrenoRing *ring, const NativeAdrenoRingClock *clock,
                               const NativeAdrenoTimer *timer,
                               const NativeAdrenoAbiDeviceInfo *info,
                               uint32_t input_bits, uint32_t output_bits);

volatile uint32_t native_adreno_table_switches[8] = {};
volatile uint32_t native_gpu_dcvs[8] = {};
volatile uint32_t native_pmap_user_mappings[8] = {};
extern volatile uint32_t native_adreno_walk_coherent[8];
extern uint32_t native_adreno_io_coherent;
extern volatile uint32_t native_adreno_wc_enabled;
extern uint32_t native_adreno_owned_coherent;
extern int (*native_adreno_dram_read32)(uint64_t, uint32_t *);
extern int (*native_adreno_dram_write32)(uint64_t, uint32_t);

int (*polaris_gop_gpu_offer_hook)(uint64_t va, uint64_t bytes, uint32_t stride, uint32_t w, uint32_t h, uint32_t sid) = nullptr;
int (*polaris_dpu_scanout_hook)(const IOAddressRange *ranges, uint32_t nr, uint32_t sid, uint32_t bpr, uint32_t w, uint32_t h) = nullptr;
int (*polaris_dpu_has_sid_hook)(uint32_t sid, uint64_t tag) = nullptr;
void (*polaris_gpu_wait_idle_hook)(void) = nullptr;

IOMemoryDescriptor *native_gop_handoff_memory(void) { return nullptr; }
IOReturn native_gop_handoff_call(uint32_t, task_t, const void *, size_t, void *, size_t) { return kIOReturnUnsupported; }
}

extern "C" IOService *gOdinAccelService;

namespace odin_a660_kmd {
static char gStatusLine[160] = "not started";

static vm_offset_t gGpu = 0;
static vm_offset_t gGmu = 0;
static vm_offset_t gGpucc = 0;
static vm_offset_t gSmmu = 0;
static uint32_t gCb0Off = 0x10000u;

static inline uint32_t rd32(vm_offset_t base, uint32_t off) {
  uint32_t v = *reinterpret_cast<const volatile uint32_t *>(base + off);
  __asm__ volatile("dsb ld" ::: "memory");
  return v;
}
static inline void wr32(vm_offset_t base, uint32_t off, uint32_t val) {
  *reinterpret_cast<volatile uint32_t *>(base + off) = val;
  __asm__ volatile("dsb st" ::: "memory");
}
static inline void cleanDcache(const void *ptr, size_t bytes) {
  uintptr_t p = reinterpret_cast<uintptr_t>(ptr) & ~63ull;
  uintptr_t end = reinterpret_cast<uintptr_t>(ptr) + bytes;
  for (; p < end; p += 64) {
    __asm__ volatile("dc civac, %0" :: "r"(p) : "memory");
  }
  __asm__ volatile("dsb sy" ::: "memory");
}
static inline uint32_t pkt7(uint32_t op, uint32_t count) {
  uint32_t op_p = 1u ^ (__builtin_parity(op) & 1u);
  uint32_t cnt_p = 1u ^ (__builtin_parity(count) & 1u);
  return (7u << 28) | ((op & 0x7fu) << 16) | (op_p << 23) | (count & 0x7fffu) | (cnt_p << 15);
}

static int ringWr32(void *, uint32_t reg, uint32_t val) { wr32(gGpu, reg * 4u, val); return 0; }
static int ringRd32(void *, uint32_t reg, uint32_t *val) { *val = rd32(gGpu, reg * 4u); return 0; }
static int ringBarrier(void *) { __asm__ volatile("dsb sy" ::: "memory"); return 0; }
static int cachePublish(void *, const volatile uint32_t *words, size_t bytes) {
  cleanDcache(const_cast<const uint32_t *>(words), bytes);
  return 0;
}
static int cacheAcquire(void *, volatile uint32_t *words, size_t bytes) {
  cleanDcache(const_cast<const uint32_t *>(words), bytes);
  return 0;
}
static uint64_t clockNowUs(void *) {
  uint64_t ns = 0;
  absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
  return ns / 1000ull;
}
static int clockIdle(void *) { delay(10); return 0; }
static int gmuTimeRd32(void *, uint32_t off, uint32_t *val) {
  *val = rd32(gGmu, 0x14220u + off);
  return 0;
}

static int dramWrite32(uint64_t pa, uint32_t val) {
  IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress(pa & ~0xfffull, 4096, kIODirectionOut);
  if (!md) return -1;
  IOMemoryMap *m = md->map(kIOMapInhibitCache);
  if (!m) { md->release(); return -1; }
  *reinterpret_cast<volatile uint32_t *>(m->getVirtualAddress() + (pa & 0xfffu)) = val;
  __asm__ volatile("dsb sy" ::: "memory");
  m->release();
  md->release();
  return 0;
}
static int dramRead32(uint64_t pa, uint32_t *out) {
  IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress(pa & ~0xfffull, 4096, kIODirectionIn);
  if (!md) return -1;
  IOMemoryMap *m = md->map(kIOMapInhibitCache);
  if (!m) { md->release(); return -1; }
  *out = *reinterpret_cast<const volatile uint32_t *>(m->getVirtualAddress() + (pa & 0xfffu));
  m->release();
  md->release();
  return 0;
}
static void *mapNcPhys(uint64_t pa, size_t bytes) {
  IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress(pa, bytes, kIODirectionInOut);
  if (!md) return nullptr;
  IOMemoryMap *m = md->map(kIOMapInhibitCache);
  return m ? reinterpret_cast<void *>(m->getVirtualAddress()) : nullptr;
}

static NativeAdrenoRing gRing;
static NativeAdrenoSubmit gSubmit;
static NativeAdrenoTimer gTimer;
static NativeAdrenoAbiDeviceInfo gInfo{};

extern "C" volatile struct {
  uint32_t opens, busy, bad, closes, reports, property_reads, foreign_opens, foreign_type, name_reads, calls, last_selector, last_status, ext_entries, ext_selector, ext_status, ext_in, ext_out, tunnel_calls, probes, sel_bits[8], mb_maps, mb_calls, marks_total, marks[16], chk_macf, chk_res, chk_type, type_pass_lo, type_pass_hi, attach_status, inflight, inflight_since_calls, forced_unmaps;
  char opener[3][17];
  char reader[3][17];
  char name_reader[17];
  char starter[3][17];
  char report[64];
  char report2[64];
  uint32_t grants;
} native_adreno_metal_diag;
extern "C" int nprocs;
extern "C" void odin_dump_stuck_procs(void);

extern "C" volatile unsigned int polaris_fb_first_swap_done;
extern "C" volatile uint64_t polaris_fb_swap_total;
extern "C" volatile uint32_t polaris_fb_power_off;
static volatile uint32_t *gRingCpu = nullptr;
static volatile uint32_t *gScratchCpu = nullptr;
static uint32_t gRingWords = 0;
static void odinGpuDiagThread(void *, wait_result_t) {
  for (int k = 0; ; ++k) {
    IOSleep(6000);
    if (!gGpu || !gSmmu) continue;
    uint32_t rptr = rd32(gGpu, 0x0806u * 4u);
    uint32_t wptr = rd32(gGpu, 0x0807u * 4u);
    uint32_t rbbm = rd32(gGpu, 0x0210u * 4u);
    uint32_t hwf  = rd32(gGpu, 0x0821u * 4u);
    uint32_t fsr  = rd32(gSmmu + gCb0Off, 0x058u);
    char r1[65], r2[65], op0[18], st0[18];
    for (int i = 0; i < 64; ++i) { r1[i] = native_adreno_metal_diag.report[i]; r2[i] = native_adreno_metal_diag.report2[i]; }
    for (int i = 0; i < 17; ++i) { op0[i] = native_adreno_metal_diag.opener[0][i]; st0[i] = native_adreno_metal_diag.starter[0][i]; }
    r1[64] = 0; r2[64] = 0; op0[17] = 0; st0[17] = 0;
    printf("ODIN_GPU[%d]: np=%d sw=%llu/p%u r=%u w=%u sub=%u rbbm=0x%x hwf=0x%x fsr=0x%x op=%u(%s) st=%s mk=%u call=%u sel=%u/0x%x inf=%u r1=\"%s\" r2=\"%s\"\n",
          k, nprocs, (unsigned long long)polaris_fb_swap_total, polaris_fb_power_off, rptr, wptr, gRing.lastSubmitted(), rbbm, hwf, fsr,
          native_adreno_metal_diag.opens, op0, st0, native_adreno_metal_diag.marks_total,
          native_adreno_metal_diag.calls, native_adreno_metal_diag.last_selector,
          native_adreno_metal_diag.last_status, native_adreno_metal_diag.inflight, r1, r2);
    static uint32_t last_hang_rptr = 0xffffffffu;
    if (rptr != wptr && gRing.lastSubmitted() > 0) {
      bool dump_ring = (last_hang_rptr != rptr);
      last_hang_rptr = rptr;
      uint32_t rbbm_int = rd32(gGpu, 0x0201u * 4u);
      uint32_t cp_int   = rd32(gGpu, 0x0823u * 4u);
      uint32_t cp_prot  = rd32(gGpu, 0x0824u * 4u);
      uint32_t cp_st1   = rd32(gGpu, 0x0825u * 4u);
      uint32_t scr2     = rd32(gGpu, 0x0882u * 4u);
      uint64_t ib1      = (uint64_t)rd32(gGpu, 0x0929u * 4u) << 32 | rd32(gGpu, 0x0928u * 4u);
      uint32_t ib1_rem  = rd32(gGpu, 0x092au * 4u);
      uint64_t ib2      = (uint64_t)rd32(gGpu, 0x092cu * 4u) << 32 | rd32(gGpu, 0x092bu * 4u);
      uint32_t ib2_rem  = rd32(gGpu, 0x092du * 4u);
      uint64_t far      = (uint64_t)rd32(gSmmu + gCb0Off, 0x064u) << 32 | rd32(gSmmu + gCb0Off, 0x060u);
      uint32_t fsynr0   = rd32(gSmmu + gCb0Off, 0x068u);
      uint32_t rbbm3    = rd32(gGpu, 0x0213u * 4u);
      uint32_t sqe[32] = {};
      for (uint32_t si = 0; si < 32; ++si) {
        wr32(gGpu, 0x0908u * 4u, si);
        sqe[si] = rd32(gGpu, 0x0909u * 4u);
      }
      printf("ODIN_HANG: rbbm_int=0x%x rbbm3=0x%x cp_int=0x%x cp_prot=0x%x cp_st1=0x%x sqe=[%x,%x,%x,%x] far=0x%llx\n",
             rbbm_int, rbbm3, cp_int, cp_prot, cp_st1, sqe[0], sqe[1], sqe[2], sqe[3], far);
      if (dump_ring) {
        for (int g = 0; g < 32; g += 8) {
          printf("ODIN_SQE[%02d]: %08x %08x %08x %08x %08x %08x %08x %08x\n",
                 g, sqe[g], sqe[g+1], sqe[g+2], sqe[g+3], sqe[g+4], sqe[g+5], sqe[g+6], sqe[g+7]);
        }
      }
      if (0) printf("ODIN_HANG_OLD: rbbm_int=0x%x rbbm3=0x%x cp_int=0x%x cp_prot=0x%x cp_st1=0x%x scr2=%u far=0x%llx fsynr0=0x%x\n",
             rbbm_int, rbbm3, cp_int, cp_prot, cp_st1, scr2, far, fsynr0);
      printf("ODIN_HANG_IB: ib1=0x%llx rem=%u ib2=0x%llx rem=%u f0=%u f4=%u f8=%u\n",
             ib1, ib1_rem, ib2, ib2_rem,
             gScratchCpu ? gScratchCpu[0] : 0u, gScratchCpu ? gScratchCpu[1] : 0u, gScratchCpu ? gScratchCpu[2] : 0u);
      if (gRingCpu && gRingWords) {
        uint32_t mask = gRingWords - 1;
        uint32_t ib1_orig = 0;
        for (int back = 4; back <= 24; ++back) {
          uint32_t idx = (rptr - (uint32_t)back) & mask;
          uint32_t hdr = gRingCpu[idx];
          if ((hdr >> 28) == 7u && ((hdr >> 16) & 0x7fu) == 0x3fu) {
            uint64_t a = (uint64_t)gRingCpu[(idx + 2) & mask] << 32 | gRingCpu[(idx + 1) & mask];
            if (a == ib1) { ib1_orig = gRingCpu[(idx + 3) & mask] & 0xfffffu; break; }
          }
        }
        uint32_t off_dw = (ib1_orig >= ib1_rem) ? (ib1_orig - ib1_rem) : 0;
        uint32_t pm4[24] = {};
        uint32_t start_dw = (off_dw >= 12) ? (off_dw - 12) : 0;
        uint32_t fdone = gScratchCpu ? gScratchCpu[1] : 0u;
        bool ok = ib1 ? gSubmit.readJobWords(fdone + 1u, ib1 + (uint64_t)start_dw * 4ull, pm4, 24) : false;
        printf("ODIN_HANG_PM4[%d]: orig=%u off=%u @%u: %08x %08x %08x %08x %08x %08x %08x %08x\n",
               ok ? 1 : 0, ib1_orig, off_dw, start_dw,
               pm4[0], pm4[1], pm4[2], pm4[3], pm4[4], pm4[5], pm4[6], pm4[7]);
        printf("ODIN_HANG_PM4_2[@%u]: %08x %08x %08x %08x | %08x %08x %08x %08x | %08x %08x %08x %08x\n",
               start_dw + 8,
               pm4[8], pm4[9], pm4[10], pm4[11], pm4[12], pm4[13], pm4[14], pm4[15],
               pm4[16], pm4[17], pm4[18], pm4[19]);
      }
      if (dump_ring && ib1) {
        uint32_t mask = gRingWords - 1;
        uint32_t rbase = (rptr >= 16) ? (rptr - 16) : 0;
        printf("ODIN_RING[%u]: %08x %08x %08x %08x %08x %08x %08x %08x\n", rbase,
               gRingCpu[(rbase+0)&mask], gRingCpu[(rbase+1)&mask], gRingCpu[(rbase+2)&mask], gRingCpu[(rbase+3)&mask],
               gRingCpu[(rbase+4)&mask], gRingCpu[(rbase+5)&mask], gRingCpu[(rbase+6)&mask], gRingCpu[(rbase+7)&mask]);
        printf("ODIN_RING[%u]: %08x %08x %08x %08x %08x %08x %08x %08x | %08x %08x\n", rbase + 8,
               gRingCpu[(rbase+8)&mask], gRingCpu[(rbase+9)&mask], gRingCpu[(rbase+10)&mask], gRingCpu[(rbase+11)&mask],
               gRingCpu[(rbase+12)&mask], gRingCpu[(rbase+13)&mask], gRingCpu[(rbase+14)&mask], gRingCpu[(rbase+15)&mask],
               gRingCpu[(rbase+16)&mask], gRingCpu[(rbase+17)&mask]);
        uint32_t full[160] = {};
        uint32_t fdone2 = gScratchCpu ? gScratchCpu[1] : 0u;
        uint64_t cb_ttbr0 = (uint64_t)rd32(gSmmu + gCb0Off, 0x24u) << 32 | rd32(gSmmu + gCb0Off, 0x20u);
        uint32_t cb_sctlr = rd32(gSmmu + gCb0Off, 0x00u);
        uint32_t cb_tcr   = rd32(gSmmu + gCb0Off, 0x30u);
        uint32_t cb_mair0 = rd32(gSmmu + gCb0Off, 0x38u);
        printf("ODIN_CB0: ttbr0=0x%llx sctlr=0x%x tcr=0x%x mair0=0x%x\n", cb_ttbr0, cb_sctlr, cb_tcr, cb_mair0);
        gSubmit.auditJobDram(fdone2 + 1u, ib1, 160u);
        if (gSubmit.readJobWords(fdone2 + 1u, ib1, full, 160)) {
          for (uint32_t o = 0; o < 144; o += 8) {
            printf("ODIN_IB1[%03u]: %08x %08x %08x %08x %08x %08x %08x %08x\n", o,
                   full[o], full[o+1], full[o+2], full[o+3], full[o+4], full[o+5], full[o+6], full[o+7]);
          }
        }
      }
    }
    if (k == 6 && gRing.lastSubmitted() == 0) odin_dump_stuck_procs();
  }
}

static void start() {
  /* Boost SM8350 CPU0 cluster to 1.80 GHz first so boot flies! */
  odin_epss_boost_cpu0();

  uint32_t disableGpu = 0;
  PE_parse_boot_argn("odin-no-gpu", &disableGpu, sizeof(disableGpu));
  if (disableGpu) {
    IOLog("ODIN_A660_KMD: disabled by odin-no-gpu=1\n");
    return;
  }

  snprintf(gStatusLine, sizeof(gStatusLine), "running hw bringup");
  if (!odin_a660_bringup_for_agx(&gGpu, &gGmu, &gGpucc, &gSmmu, &gCb0Off)) {
    snprintf(gStatusLine, sizeof(gStatusLine), "FAIL hw bringup");
    IOLog("ODIN_A660_KMD: hardware bringup failed, skipping publish\n");
    return;
  }

  uint32_t id0 = rd32(gSmmu, 0x20u);
  uint32_t id2 = rd32(gSmmu, 0x28u);
  unsigned inputBits = NativeAdrenoSmmuInputBits(id2);
  if (!inputBits) inputBits = 36;
  static const unsigned kPaWidths[6] = {32, 36, 40, 42, 44, 48};
  unsigned oasCode = (id2 >> 4) & 0xfu;
  unsigned outputBits = (oasCode < 6) ? kPaWidths[oasCode] : 36;
  IOLog("ODIN_A660_KMD: smmu id0=0x%x id2=0x%x inputBits=%u outputBits=%u cb0=0x%x\n",
        id0, id2, inputBits, outputBits, gCb0Off);

  NativeAdrenoGmuContextReport ctxRep{};
  IOSleep(100);
  IOLog("ODIN_A660_KMD: calling NativeAdrenoGpuContextBringup\n");
  auto progCb = [](uint32_t st) { IOLog("ODIN_A660_KMD: bringup step %u\n", st); };
  IOReturn rc = NativeAdrenoGpuContextBringup(reinterpret_cast<volatile uint8_t *>(gSmmu),
                                              0x20000u, 0, 1, 0, 0, 2, 1,
                                              progCb, &ctxRep);
  if (rc != kIOReturnSuccess) {
    snprintf(gStatusLine, sizeof(gStatusLine), "FAIL GpuCtx rc=0x%x step=%u prog=%u route=%u ph=%u", rc, ctxRep.step, ctxRep.program_status, ctxRep.route_status, ctxRep.program_phase);
    IOLog("ODIN_A660_KMD: %s\n", gStatusLine);
    return;
  }

  NativeAdrenoGpuBuffer bufs[GpuBufferCount]{};
  if (NativeAdrenoGpuContextBuffers(bufs) != kIOReturnSuccess) {
    IOLog("ODIN_A660_KMD: GpuContextBuffers failed\n");
    return;
  }
  void *sqeCpu = mapNcPhys(bufs[0].physical, bufs[0].bytes);
  void *ringCpu = mapNcPhys(bufs[1].physical, bufs[1].bytes);
  void *scratchCpu = mapNcPhys(bufs[4].physical, bufs[4].bytes);
  if (!sqeCpu || !ringCpu || !scratchCpu) {
    IOLog("ODIN_A660_KMD: mapNcPhys failed\n");
    return;
  }

  /* Copy a660_sqe.fw (skip 4-byte header) into SQE buffer */
  volatile uint32_t *sqeDst = static_cast<volatile uint32_t *>(sqeCpu);
  size_t sqeWords = (sizeof(kOdinA660SqeFw) - 4) / 4;
  for (size_t i = 0; i < sqeWords; ++i) {
    const uint8_t *p = kOdinA660SqeFw + 4 + i * 4;
    sqeDst[i] = static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
                (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
  }
  volatile uint32_t *ringDst = static_cast<volatile uint32_t *>(ringCpu);
  gRingCpu = ringDst;
  gRingWords = static_cast<uint32_t>(bufs[1].bytes / 4);
  for (size_t i = 0; i < bufs[1].bytes / 4; ++i) ringDst[i] = 0u;
  volatile uint32_t *scratchDst = static_cast<volatile uint32_t *>(scratchCpu);
  gScratchCpu = scratchDst;
  for (size_t i = 0; i < bufs[4].bytes / 4; ++i) scratchDst[i] = 0u;
  cachePublish(nullptr, sqeDst, bufs[0].bytes);
  cachePublish(nullptr, ringDst, bufs[1].bytes);
  cachePublish(nullptr, scratchDst, bufs[4].bytes);

  /* Re-point CP SQE + Ring Buffer + RPTR_ADDR to NativeAdrenoGpuContext IOVAs */
  wr32(gGpu, 0x0808u * 4u, 0u); /* CP_SQE_CNTL = 0 */
  wr32(gGpu, 0x0830u * 4u, static_cast<uint32_t>(bufs[0].iova));
  wr32(gGpu, 0x0831u * 4u, static_cast<uint32_t>(bufs[0].iova >> 32));
  wr32(gGpu, 0x0800u * 4u, static_cast<uint32_t>(bufs[1].iova));
  wr32(gGpu, 0x0801u * 4u, static_cast<uint32_t>(bufs[1].iova >> 32));
  uint32_t log2_qw = 0;
  for (size_t q = bufs[1].bytes >> 3; q > 1; q >>= 1) ++log2_qw;
  wr32(gGpu, 0x0802u * 4u, (3u << 8) | (log2_qw & 0x3fu));
  wr32(gGpu, 0x0804u * 4u, static_cast<uint32_t>(bufs[4].iova));
  wr32(gGpu, 0x0805u * 4u, static_cast<uint32_t>(bufs[4].iova >> 32));
  wr32(gGpu, 0x0806u * 4u, 0u);
  wr32(gGpu, 0x0807u * 4u, 0u);
  wr32(gSmmu + gCb0Off, 0x058u, rd32(gSmmu + gCb0Off, 0x058u));
  __asm__ volatile("dsb sy" ::: "memory");

  /* CP_ME_INIT */
  ringDst[0] = pkt7(72u, 8u);
  ringDst[1] = 0x0000002fu;
  ringDst[2] = 0x00000003u;
  ringDst[3] = 0x20000000u;
  for (int i = 4; i <= 8; ++i) ringDst[i] = 0u;
  cachePublish(nullptr, ringDst, 64u);
  __asm__ volatile("dsb sy" ::: "memory");

  wr32(gGpu, 0x0808u * 4u, 1u);
  wr32(gGpu, 0x0807u * 4u, 9u);
  __asm__ volatile("dsb sy" ::: "memory");
  for (int i = 0; i < 500; ++i) {
    if (rd32(gGpu, 0x0806u * 4u) == 9u) break;
    delay(1000);
  }
  uint32_t meRptr = rd32(gGpu, 0x0806u * 4u);
  IOLog("ODIN_A660_KMD: ME_INIT rptr=%u wptr=%u rbbm=0x%x cb0_fsr=0x%x\n",
        meRptr, rd32(gGpu, 0x0807u * 4u),
        rd32(gGpu, 0x0210u * 4u), rd32(gSmmu + gCb0Off, 0x058u));

  /* CP_SET_SECURE_MODE(0) + CP_WAIT_FOR_IDLE */
  ringDst[9] = pkt7(0x66u, 1u);
  ringDst[10] = 0u;
  ringDst[11] = pkt7(0x26u, 0u);
  cachePublish(nullptr, &ringDst[9], 16u);
  __asm__ volatile("dsb sy" ::: "memory");
  wr32(gGpu, 0x0807u * 4u, 12u);
  for (int i = 0; i < 500; ++i) {
    if (rd32(gGpu, 0x0806u * 4u) == 12u) break;
    delay(1000);
  }
  uint32_t secRptr = rd32(gGpu, 0x0806u * 4u);

  NativeAdrenoRingIo rio{nullptr, ringWr32, ringRd32, ringBarrier, nullptr, nullptr};
  NativeAdrenoRingCache rcache{nullptr, cachePublish, cacheAcquire};
  NativeAdrenoRingClock rclk{nullptr, clockNowUs, clockIdle};

  rc = gRing.attach(&rio, &rcache, ringCpu, bufs[1].bytes, bufs[1].iova,
                    scratchCpu, bufs[4].bytes, bufs[4].iova);
  if (rc != kIOReturnSuccess) {
    snprintf(gStatusLine, sizeof(gStatusLine), "FAIL ring attach rc=0x%x", rc);
    IOLog("ODIN_A660_KMD: %s\n", gStatusLine);
    return;
  }
  NativeAdrenoVm *gpuVm = NativeAdrenoGpuContextVm();
  rc = gSubmit.attach(gpuVm, &gRing);
  if (rc != kIOReturnSuccess) {
    snprintf(gStatusLine, sizeof(gStatusLine), "FAIL submit attach rc=0x%x", rc);
    IOLog("ODIN_A660_KMD: %s\n", gStatusLine);
    return;
  }
  NativeAdrenoTimeIo tio{nullptr, gmuTimeRd32};
  (void)gTimer.attach(&tio, NativeAdrenoTimeGmu);

  gInfo.chip_id = 0x06060001u;         /* Adreno 660v2 (SM8350 / MIX 4) */
  gInfo.gmem_bytes = 1536u * 1024u;    /* 1.5 MiB GMEM */
  gInfo.gmem_base = 0ull;              /* Adreno 650/660 family: GMEM VA base is 0 */
  gInfo.uche_trap_base = 0x0001fffffffff000ull;
  gInfo.va_start = GpuClientVaStart;
  gInfo.va_size = (1ull << inputBits) - GpuClientVaStart;
  gInfo.highest_bank_bit = 16;
  gInfo.ubwc_swizzle = 0x6u;
  gInfo.macrotile_mode = 1;
  gInfo.ubwc_version = 4;              /* UBWC 4.0 on SM8350 A660 */
  gInfo.flags = NativeAdrenoDeviceClientIova;

  native_adreno_dram_read32 = dramRead32;
  native_adreno_dram_write32 = dramWrite32;
  native_adreno_walk_coherent[0] = 0u;
  native_adreno_io_coherent = 0u;
  native_adreno_wc_enabled = 0u;
  native_adreno_owned_coherent = 0u;

  rc = native_adreno_publish(gpuVm, &gSubmit, &gRing, &rclk, &gTimer, &gInfo, inputBits, outputBits);
  IOLog("ODIN_A660_KMD: native_adreno_publish -> 0x%x (rptr=%u wptr=%u rbbm=0x%x tmode=%u)\n",
        rc, rd32(gGpu, 0x0806u * 4u), rd32(gGpu, 0x0807u * 4u),
        rd32(gGpu, 0x0210u * 4u), gSubmit.tableMode());

  if (rc == kIOReturnSuccess) {
    IOService *accel = native_adreno_accelerator_allocate();
    if (accel && accel->init()) {
      ::gOdinAccelService = accel;
      accel->attach(IOService::getPlatform());
      uint32_t use_turnip = 0;
      PE_parse_boot_argn("odin-turnip", &use_turnip, sizeof(use_turnip));
      if (use_turnip) {
        accel->setProperty("MetalPluginName", "TurnipMetal");
        accel->setProperty("MetalPluginClassName", "TurnipMetalDevice");
      } else {
        accel->setProperty("MetalPluginName", "NativeAdrenoMetal");
      }
      accel->setProperty("IOGLESDefaultUseMetal", kOSBooleanTrue);
      accel->setProperty("IOGLESMetalBundleName", "AppleMetalGLRenderer");
      accel->setProperty("IOGLESBundleName", "AppleMetalGLRenderer");
      accel->setProperty("IOGLBundleName", "AppleMetalGLRenderer");
      accel->setProperty("IOClass", "AGXAccelerator");
      accel->setProperty("NativeSandboxGrantProcess", "backboardd,SpringBoard,SBRendererService,iconservicesagent,Preferences,Spotlight,PosterBoard,chronod,CollectionsPoste,MobileNotes,mediaserverd,mediaplaybackd,WidgetRenderer_D,MobileSlideShow,RecentsAvocado,com.apple.WebKi");
      accel->setProperty("NativeSandboxGrantEntitlement", "com.apple.security.ts.opengl-or-metal,com.apple.posterkit.provider");
      polaris_gpu_wait_idle_hook = []() {
        odin_turnip_wait_backboardd();
        vm_offset_t gpu = gGpu;
        if (!gpu) return;
        uint32_t want = gRing.lastSubmitted();
        for (int i = 0; i < 250; ++i) {
          uint32_t sc2 = rd32(gpu, 0x0885u * 4u);
          uint32_t f1 = want;
          if (gScratchCpu) {
            uintptr_t a = reinterpret_cast<uintptr_t>(&gScratchCpu[1]) & ~63UL;
            __asm__ volatile("dc ivac, %0; dsb sy" :: "r"(a) : "memory");
            f1 = gScratchCpu[1];
          }
          if ((int32_t)(sc2 - want) >= 0 && (int32_t)(f1 - want) >= 0) break;
          if (i < 100) delay(20);
          else IOSleep(1);
        }
        __asm__ volatile("dsb sy" ::: "memory");
      };
      accel->registerService();
      snprintf(gStatusLine, sizeof(gStatusLine), "OK AGX (me=%u sec=%u r=%u w=%u rbbm=0x%x fsr=0x%x)", meRptr, secRptr, rd32(gGpu, 0x0806u*4u), rd32(gGpu, 0x0807u*4u), rd32(gGpu, 0x0210u*4u), rd32(gSmmu + gCb0Off, 0x058u));
      IOLog("ODIN_A660_KMD: AGXAccelerator registered (Adreno 660v2)!\n");
      thread_t dt = nullptr;
      if (kernel_thread_start(odinGpuDiagThread, nullptr, &dt) == KERN_SUCCESS) thread_deallocate(dt);
    } else {
      IOLog("ODIN_A660_KMD: AGXAccelerator alloc/init failed (%p)\n", accel);
    }
  }
}

} // namespace odin_a660_kmd

extern "C" const char *odin_a660_status(void) { return odin_a660_kmd::gStatusLine; }
extern "C" void polaris_a630_kmd_start(void) {
  odin_a660_kmd::start();
}

extern "C" IOService *gOdinAccelService = nullptr;
extern "C" int odin_metal_set_driver(const char *mode) {
  if (!gOdinAccelService || !mode) return -1;
  if (strcmp(mode, "turnip") == 0) {
    gOdinAccelService->setProperty("MetalPluginName", "TurnipMetal");
    gOdinAccelService->setProperty("MetalPluginClassName", "TurnipMetalDevice");
    IOLog("ODIN_METAL: switched active Metal plugin -> TurnipMetal (TurnipMetalDevice)\n");
    return 0;
  }
  if (strcmp(mode, "native") == 0) {
    gOdinAccelService->setProperty("MetalPluginName", "NativeAdrenoMetal");
    gOdinAccelService->removeProperty("MetalPluginClassName");
    IOLog("ODIN_METAL: switched active Metal plugin -> NativeAdrenoMetal\n");
    return 0;
  }
  return -2;
}
