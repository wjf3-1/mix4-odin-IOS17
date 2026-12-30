/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#ifndef ODIN_TURNIP_BRIDGE_H
#define ODIN_TURNIP_BRIDGE_H

#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOUserClient.h>
#include <stdint.h>

class NativeAdrenoVm;
class NativeAdrenoSubmit;
class NativeAdrenoRing;
class NativeAdrenoGpuContext;
class NativeAdrenoTimer;
struct NativeAdrenoRingClock;
struct NativeAdrenoAbiDeviceInfo;

/* Exact TurnipMetal kernel ABI (gpu_abi.h) */
enum { ODIN_GPU_OPEN_TYPE = 0x4133u, ODIN_GPU_WINDOW_OPEN_TYPE = 0x20u };

enum OdinGpuMethod {
    OdinGpuMethodInfo = 0,
    OdinGpuMethodBoCreate = 1,
    OdinGpuMethodBoState = 2,
    OdinGpuMethodQueueCreate = 3,
    OdinGpuMethodEventCreate = 4,
    OdinGpuMethodEventExport = 5,
    OdinGpuMethodEventSignal = 6,
    OdinGpuMethodSubmit = 7,
    OdinGpuMethodWait = 8,
    OdinGpuMethodClose = 9,
    OdinGpuMethodWindow = 10,
    OdinGpuMethodWindowImage = 11,
    OdinGpuMethodCount = 12
};

enum { ODIN_GPU_MAX_INPUT = 4096 };

struct OdinGpuHandle { uint64_t handle; };
struct OdinGpuPort { uint32_t name, zero; };
struct OdinGpuPoint { uint64_t handle, value; };

enum { ODIN_GPU_PAGE_BYTES = 16384, ODIN_GPU_PAGE_SLOTS = (ODIN_GPU_PAGE_BYTES - 64) / 8 };
struct OdinGpuPage {
    uint32_t lost;
    uint32_t zero;
    uint64_t clock_zero;
    uint64_t reserved[6];
    uint64_t slots[ODIN_GPU_PAGE_SLOTS];
};

struct OdinGpuInfo {
    uint32_t chip_id, flags;
    uint64_t page;
    uint64_t gmem_base, uche_trap_base;
    uint32_t gmem_bytes, highest_bank_bit;
    uint32_t ubwc_swizzle, ubwc_version, macrotile_mode, zero;
    uint64_t max_bo_bytes, budget_bytes;
};
enum { ODIN_GPU_INFO_CACHED = 1 };

enum OdinGpuBoSource { ODIN_GPU_BO_NEW = 0, ODIN_GPU_BO_SURFACE = 1, ODIN_GPU_BO_PAGES = 2 };
enum {
    ODIN_GPU_BO_CACHED = 1,
    ODIN_GPU_BO_NO_CPU = 2,
    ODIN_GPU_BO_GPU_RO = 4,
    ODIN_GPU_BO_UNBACKED = 8
};
struct OdinGpuBoCreate { uint64_t object, bytes; uint32_t source, flags; };
struct OdinGpuBoCreated { uint64_t handle, iova, cpu, bytes; };

enum OdinGpuBoStateValue { ODIN_GPU_BO_KEEP = 0, ODIN_GPU_BO_VOLATILE = 1, ODIN_GPU_BO_EMPTY = 2 };
struct OdinGpuBoState { uint64_t handle; uint32_t state, zero; };

struct OdinGpuQueueCreated { uint64_t handle; uint32_t value_slot, fault_slot; };
struct OdinGpuEventCreate { uint64_t initial; uint32_t port, zero; };
struct OdinGpuEventCreated { uint64_t handle; uint32_t value_slot, zero; };

struct OdinGpuSubmit { uint64_t queue; uint16_t ibs, surfaces, waits, signals; };
struct OdinGpuIb { uint64_t iova; uint32_t dwords, flags; };
enum { ODIN_GPU_SURFACE_READ = 1, ODIN_GPU_SURFACE_WRITE = 2 };
struct OdinGpuSurfaceUse { uint64_t bo; uint32_t access, zero; };
struct OdinGpuSubmitted { uint64_t value; };

enum { ODIN_GPU_WAIT_ANY = 1 };
struct OdinGpuWait { uint64_t deadline; uint32_t count, flags; };

static_assert(sizeof(OdinGpuPage) == ODIN_GPU_PAGE_BYTES, "OdinGpuPage");
static_assert(sizeof(OdinGpuInfo) == 72 && sizeof(OdinGpuBoCreate) == 24 &&
              sizeof(OdinGpuBoCreated) == 32 && sizeof(OdinGpuBoState) == 16 &&
              sizeof(OdinGpuQueueCreated) == 16 && sizeof(OdinGpuEventCreate) == 16 &&
              sizeof(OdinGpuEventCreated) == 16 && sizeof(OdinGpuSubmit) == 16 &&
              sizeof(OdinGpuIb) == 16 && sizeof(OdinGpuSurfaceUse) == 16 &&
              sizeof(OdinGpuWait) == 16, "OdinGpu ABI sizes");

struct OdinTurnipRuntime {
    IOLock *lock;
    NativeAdrenoSubmit *submit;
    NativeAdrenoRing *ring;
    NativeAdrenoGpuContext *context;
    const NativeAdrenoRingClock *clock;
    const NativeAdrenoTimer *timer;
    const NativeAdrenoAbiDeviceInfo *info;
    uint32_t input_bits;
    uint32_t output_bits;
};

class OdinTurnipClient;

OdinTurnipClient *odin_turnip_client_create(IOUserClient *owner, task_t task, const OdinTurnipRuntime *rt);
IOReturn odin_turnip_client_call(OdinTurnipClient *c, uint32_t selector, IOExternalMethodArguments *args);
void odin_turnip_client_close(OdinTurnipClient *c);
void odin_turnip_client_destroy(OdinTurnipClient *c);

#endif
