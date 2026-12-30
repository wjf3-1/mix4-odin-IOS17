/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * OdinTurnipBridge.cpp — TurnipMetal 12-method kernel ABI (GpuOpenType = 0x4133)
 * bridged cleanly onto MIX 4's OdinA660Kmd (Adreno 660v2, NativeAdrenoGpuContext,
 * NativeAdrenoSubmit, NativeAdrenoRing, SweetSurface).
 */
#include "OdinTurnipBridge.h"
#include "NativeAdrenoABI.h"
#include "NativeAdrenoGpuContext.h"
#include "NativeAdrenoMemory.h"
#include "NativeAdrenoRing.h"
#include "NativeAdrenoSubmit.h"
#include "NativeAdrenoTimer.h"
#include "NativeAdrenoVm.h"

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <kern/clock.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <string.h>

/* SweetSurface kernel API (from SweetSurface.h / SweetSurface.cpp) */
class SweetSurface : public OSObject {
public:
    uint32_t id;
    uint32_t width, height, bytesPerRow, offset, pixelFormat, allocSize;
    uint32_t physContig;
    uint16_t bytesPerElement;
    uint8_t  elementWidth, elementHeight;
    uint32_t cacheMode, planeCount, parentID;
    struct { uint32_t w, h, bpr, off, sz; uint16_t bpe; uint8_t ew, eh; uint32_t l, r, t, b; } planes[20];
    IOMemoryDescriptor *memory;
    IOOptionBits mapCache;
    uint64_t lastUserAddr;
    IOBufferMemoryDescriptor *state;
    bool dpuInUse;
    IOMemoryMap *kernelMap;
};
extern SweetSurface *sweet_surface_copy(uint32_t id);

extern "C" {
void proc_selfname(void *buf, int size);
int proc_selfpid(void);
void delay(int usec);
}

namespace {

static constexpr uint64_t kBoMaxBytes    = 256ULL << 20;
static constexpr uint64_t kBoBudgetBytes = 768ULL << 20;
static constexpr uint64_t kIovaAlign     = 65536ULL;
static constexpr uint64_t kIovaStart     = 0x000100000000ULL; /* 4 GiB */
static constexpr uint32_t kMaxMirrors    = 32;
static constexpr uint32_t kMaxInFlight   = 64;
static constexpr uint32_t kMaxSurfTrack  = 128;

struct OdinTurnipTimeline;
struct OdinTurnipJob;

static IOLock *gTurnipLock = nullptr;
static int gTurnipWaitChan = 0;
static int gTurnipSchedChan = 0;
static bool gSchedStarted = false;
static OdinTurnipRuntime gRt = {};
static uint32_t gNextQueueHwId = 0x10000u;

/* Pending & in-flight job queues (protected by gTurnipLock) */
static OdinTurnipJob *gPendingHead = nullptr;
static OdinTurnipJob *gPendingTail = nullptr;
static OdinTurnipJob *gInFlightHead = nullptr;
static OdinTurnipJob *gInFlightTail = nullptr;

/* Per-surface last writer tracking (cross-process ordering) */
struct SurfWriter {
    uint32_t surface_id;
    uint32_t hw_fence;
    bool     pending_submit;
    OdinTurnipTimeline *done_tl;
    uint64_t done_val;
};
static SurfWriter gSurfWriters[kMaxSurfTrack] = {};

struct TimelineMirror {
    OdinGpuPage *page;
    uint32_t slot;
};

struct OdinTurnipTimeline {
    int32_t  refcnt;
    uint64_t value;
    uint32_t mirror_count;
    TimelineMirror mirrors[kMaxMirrors];

    static OdinTurnipTimeline *create(uint64_t initial) {
        auto *t = IONewData(OdinTurnipTimeline, 1);
        if (!t) return nullptr;
        memset(t, 0, sizeof(*t));
        t->refcnt = 1;
        t->value = initial;
        return t;
    }
    void retain() { __atomic_fetch_add(&refcnt, 1, __ATOMIC_ACQ_REL); }
    void release() {
        if (__atomic_sub_fetch(&refcnt, 1, __ATOMIC_ACQ_REL) == 0) {
            auto *self = this; IODeleteData(self, OdinTurnipTimeline, 1);
        }
    }
    /* Caller holds gTurnipLock */
    void attachLocked(OdinGpuPage *page, uint32_t slot) {
        if (!page || slot >= ODIN_GPU_PAGE_SLOTS) return;
        __atomic_store_n(&page->slots[slot], value, __ATOMIC_RELEASE);
        for (uint32_t i = 0; i < mirror_count; ++i) {
            if (mirrors[i].page == page && mirrors[i].slot == slot) return;
        }
        if (mirror_count < kMaxMirrors) {
            mirrors[mirror_count++] = {page, slot};
        }
    }
    void detachPageLocked(OdinGpuPage *page) {
        uint32_t w = 0;
        for (uint32_t i = 0; i < mirror_count; ++i) {
            if (mirrors[i].page != page) mirrors[w++] = mirrors[i];
        }
        mirror_count = w;
    }
    void signalLocked(uint64_t v) {
        if (v <= value) return;
        value = v;
        for (uint32_t i = 0; i < mirror_count; ++i) {
            __atomic_store_n(&mirrors[i].page->slots[mirrors[i].slot], v, __ATOMIC_RELEASE);
        }
        thread_wakeup(&gTurnipWaitChan);
        thread_wakeup(&gTurnipSchedChan);
    }
};

class OdinTurnipEventPort final : public OSObject {
    OSDeclareFinalStructors(OdinTurnipEventPort)
public:
    OdinTurnipTimeline *timeline = nullptr;
    static OdinTurnipEventPort *with(OdinTurnipTimeline *tl) {
        auto *p = new OdinTurnipEventPort;
        if (!p || !p->init()) {
            if (tl) tl->release();
            OSSafeReleaseNULL(p);
            return nullptr;
        }
        p->timeline = tl;
        return p;
    }
    void free() APPLE_KEXT_OVERRIDE {
        if (timeline) {
            timeline->release();
            timeline = nullptr;
        }
        OSObject::free();
    }
};
OSDefineMetaClassAndFinalStructors(OdinTurnipEventPort, OSObject)

enum ObjKind : uint8_t { ObjNone = 0, ObjBo = 1, ObjQueue = 2, ObjEvent = 3 };

struct BoObj {
    NativeAdrenoMemory mem;
    uint64_t vm_handle;
    uint64_t iova_base;    /* 64 KiB aligned */
    uint64_t iova_user;    /* + (offset & 0xfff) for surfaces */
    uint64_t aligned_bytes;
    uint64_t user_bytes;
    uint32_t flags;
    uint32_t state;        /* OdinGpuBoStateValue */
    uint32_t surface_id;
    SweetSurface *surface; /* retained for GpuBoSurface */
    IOMemoryMap *cpu_map;  /* retained for CPU-mapped GpuBoNew */
    bool     backed;
    bool     pending_free;
    BoObj   *deferred_next;
};

struct QueueObj {
    OdinTurnipTimeline *timeline;
    uint32_t value_slot;
    uint32_t fault_slot;
    uint32_t hw_queue_id;
    uint64_t submitted;
};

struct EventObj {
    OdinTurnipTimeline *timeline;
    uint32_t value_slot;
};

struct HandleEntry {
    uint64_t handle;
    ObjKind  kind;
    union {
        BoObj    *bo;
        QueueObj *queue;
        EventObj *event;
    };
};

struct OdinTurnipJob {
    OdinTurnipJob *next;
    OdinTurnipClient *client;
    OdinTurnipTimeline *queue_tl;
    uint64_t queue_val;
    uint32_t fault_slot;
    uint32_t hw_queue_id;
    uint32_t hw_fence;
    uint16_t ib_count;
    uint16_t surf_count;
    uint16_t wait_count;
    uint16_t sig_count;
    NativeAdrenoSubmitBuffer ibs[NativeAdrenoSubmitMaxBuffers];
    struct { uint32_t sid; uint32_t access; } surfs[64];
    struct { OdinTurnipTimeline *tl; uint64_t val; } waits[16];
    struct { OdinTurnipTimeline *tl; uint64_t val; } sigs[16];
};

} // namespace

class OdinTurnipClient {
public:
    IOUserClient *owner_ = nullptr;
    task_t task_ = nullptr;
    OdinTurnipRuntime rt_ = {};
    NativeAdrenoProcessVm *space_ = nullptr;
    IOBufferMemoryDescriptor *page_md_ = nullptr;
    IOMemoryMap *page_map_ = nullptr;
    OdinGpuPage *page_ = nullptr;
    IOLock *lock_ = nullptr;
    uint64_t next_handle_ = 1;
    uint64_t next_iova_ = kIovaStart;
    uint32_t next_slot_ = 0;
    uint32_t inflight_jobs_ = 0;
    bool closed_ = false;
    char proc_name_[24] = {};

    HandleEntry *entries_ = nullptr;
    uint32_t entry_cap_ = 0;
    BoObj *deferred_head_ = nullptr;

    bool allocSlots(uint32_t n, uint32_t *out) {
        if (next_slot_ + n > ODIN_GPU_PAGE_SLOTS) return false;
        *out = next_slot_;
        next_slot_ += n;
        return true;
    }

    uint64_t allocIova(uint64_t aligned_bytes) {
        uint64_t aligned = (aligned_bytes + kIovaAlign - 1ULL) & ~(kIovaAlign - 1ULL);
        if (!aligned) aligned = kIovaAlign;
        uint64_t base = (next_iova_ + kIovaAlign - 1ULL) & ~(kIovaAlign - 1ULL);
        /* gpu_abi.h: no object crosses a 4 GiB line */
        if (((base + aligned - 1ULL) >> 32) != (base >> 32)) {
            base = (base + 0x100000000ULL) & ~0xFFFFFFFFULL;
        }
        uint64_t limit = 1ULL << rt_.input_bits;
        if (base >= limit || aligned > limit - base) return 0;
        next_iova_ = base + aligned;
        return base;
    }

    HandleEntry *allocEntry(ObjKind kind, void *ptr) {
        for (uint32_t i = 0; i < entry_cap_; ++i) {
            if (entries_[i].kind == ObjNone) {
                entries_[i].handle = next_handle_++;
                entries_[i].kind = kind;
                entries_[i].bo = static_cast<BoObj *>(ptr);
                return &entries_[i];
            }
        }
        uint32_t new_cap = entry_cap_ ? entry_cap_ * 2 : 128;
        auto *n = IONewData(HandleEntry, new_cap);
        if (!n) return nullptr;
        memset(n, 0, sizeof(HandleEntry) * new_cap);
        if (entries_) {
            memcpy(n, entries_, sizeof(HandleEntry) * entry_cap_);
            IODeleteData(entries_, HandleEntry, entry_cap_);
        }
        entries_ = n;
        uint32_t idx = entry_cap_;
        entry_cap_ = new_cap;
        entries_[idx].handle = next_handle_++;
        entries_[idx].kind = kind;
        entries_[idx].bo = static_cast<BoObj *>(ptr);
        return &entries_[idx];
    }

    HandleEntry *findEntry(uint64_t h) {
        if (!h) return nullptr;
        for (uint32_t i = 0; i < entry_cap_; ++i) {
            if (entries_[i].kind != ObjNone && entries_[i].handle == h) return &entries_[i];
        }
        return nullptr;
    }

    BoObj *findBoContaining(uint64_t iova, uint64_t bytes) {
        for (uint32_t i = 0; i < entry_cap_; ++i) {
            if (entries_[i].kind == ObjBo && entries_[i].bo && entries_[i].bo->backed) {
                BoObj *b = entries_[i].bo;
                if (iova >= b->iova_base && iova - b->iova_base <= b->aligned_bytes &&
                    bytes <= b->aligned_bytes - (iova - b->iova_base)) {
                    return b;
                }
            }
        }
        return nullptr;
    }

    bool tryFreeBo(BoObj *b) {
        if (!b) return true;
        if (b->vm_handle && space_ && space_->vm()) {
            IOLockLock(rt_.lock);
            IOReturn urc = space_->vm()->unmap(b->vm_handle);
            IOLockUnlock(rt_.lock);
            if (urc == kIOReturnBusy) {
                return false;
            }
            b->vm_handle = 0;
        }
        if (b->cpu_map) {
            b->cpu_map->release();
            b->cpu_map = nullptr;
        }
        if (b->mem.backed()) {
            (void)b->mem.release();
        }
        if (b->surface) {
            b->surface->release();
            b->surface = nullptr;
        }
        b->~BoObj();
        IOFreeData(b, sizeof(BoObj));
        return true;
    }

    void freeBoImmediate(BoObj *b) {
        if (!b) return;
        if (!tryFreeBo(b)) {
            b->deferred_next = deferred_head_;
            deferred_head_ = b;
        }
    }

    void drainDeferredBos() {
        if (!deferred_head_) return;
        IOLockLock(gTurnipLock);
        bool busy = (inflight_jobs_ != 0);
        IOLockUnlock(gTurnipLock);
        if (busy) return;
        BoObj *kept = nullptr;
        BoObj *cur = deferred_head_;
        deferred_head_ = nullptr;
        while (cur) {
            BoObj *next = cur->deferred_next;
            cur->deferred_next = nullptr;
            if (!tryFreeBo(cur)) {
                cur->deferred_next = kept;
                kept = cur;
            }
            cur = next;
        }
        deferred_head_ = kept;
    }

    IOReturn backNewBo(BoObj *b) {
        if (b->backed) return kIOReturnSuccess;
        IOReturn rc = b->mem.allocateSystem(b->aligned_bytes, rt_.output_bits, kBoBudgetBytes, false);
        if (rc != kIOReturnSuccess) return rc;
        if (b->flags & ODIN_GPU_BO_NO_CPU) {
            /* CPU never maps this BO; allocateSystem already cleaned initial zero-fill. */
            b->mem.clearCpuDirtyIfUnleased();
        }
        uint32_t perms = (b->flags & ODIN_GPU_BO_GPU_RO) ? 1u : 3u;
        IOLockLock(rt_.lock);
        rc = space_->vm()->map(&b->mem, 0, b->iova_base, perms, 0u, 2u, &b->vm_handle);
        IOLockUnlock(rt_.lock);
        if (rc != kIOReturnSuccess) {
            (void)b->mem.release();
            return rc;
        }
        b->backed = true;
        b->state = ODIN_GPU_BO_KEEP;
        return kIOReturnSuccess;
    }

    IOReturn mount(IOUserClient *owner, task_t task, const OdinTurnipRuntime *rt);
    IOReturn handleMethod(uint32_t method, const void *in, uint32_t in_bytes, void *out, uint32_t out_bytes);
    void closeClient();
    void destroyClient();
};

/* Global async scheduler & completion worker */
static void finishJobLocked(OdinTurnipJob *job, bool faulted) {
    if (faulted && job->client && job->client->page_ && job->fault_slot < ODIN_GPU_PAGE_SLOTS) {
        __atomic_store_n(&job->client->page_->slots[job->fault_slot], job->queue_val, __ATOMIC_RELEASE);
    }
    if (job->queue_tl) {
        job->queue_tl->signalLocked(job->queue_val);
        job->queue_tl->release();
    }
    for (uint16_t i = 0; i < job->sig_count; ++i) {
        if (job->sigs[i].tl) {
            job->sigs[i].tl->signalLocked(job->sigs[i].val);
            job->sigs[i].tl->release();
        }
    }
    for (uint16_t i = 0; i < job->wait_count; ++i) {
        if (job->waits[i].tl) job->waits[i].tl->release();
    }
    if (job->client) {
        if (job->client->inflight_jobs_ > 0) job->client->inflight_jobs_--;
    }
    IODeleteData(job, OdinTurnipJob, 1);
}

static bool jobWaitsReadyLocked(const OdinTurnipJob *job) {
    for (uint16_t i = 0; i < job->wait_count; ++i) {
        if (job->waits[i].tl && job->waits[i].tl->value < job->waits[i].val) return false;
    }
    /* Cross-process surface write serialization */
    for (uint16_t i = 0; i < job->surf_count; ++i) {
        uint32_t sid = job->surfs[i].sid;
        if (!sid) continue;
        for (uint32_t k = 0; k < kMaxSurfTrack; ++k) {
            if (gSurfWriters[k].surface_id == sid && gSurfWriters[k].done_tl) {
                if (gSurfWriters[k].done_tl != job->queue_tl &&
                    gSurfWriters[k].done_tl->value < gSurfWriters[k].done_val) {
                    return false;
                }
            }
        }
    }
    return true;
}

static void recordSurfaceWritesLocked(const OdinTurnipJob *job) {
    for (uint16_t i = 0; i < job->surf_count; ++i) {
        if (!(job->surfs[i].access & ODIN_GPU_SURFACE_WRITE) || !job->surfs[i].sid) continue;
        uint32_t sid = job->surfs[i].sid;
        int slot = -1;
        for (uint32_t k = 0; k < kMaxSurfTrack; ++k) {
            if (gSurfWriters[k].surface_id == sid) { slot = (int)k; break; }
            if (slot < 0 && gSurfWriters[k].surface_id == 0) slot = (int)k;
        }
        if (slot < 0) slot = (int)(sid % kMaxSurfTrack);
        if (gSurfWriters[slot].done_tl) gSurfWriters[slot].done_tl->release();
        gSurfWriters[slot].surface_id = sid;
        gSurfWriters[slot].done_tl = job->queue_tl;
        if (job->queue_tl) job->queue_tl->retain();
        gSurfWriters[slot].done_val = job->queue_val;
    }
}

static void odinTurnipSchedThread(void *, wait_result_t) {
    for (;;) {
        bool did_work = false;

        /* 1. Retire completed in-flight hardware jobs */
        IOLockLock(gTurnipLock);
        if (gInFlightHead && gRt.submit && gRt.ring) {
            IOLockUnlock(gTurnipLock);
            IOLockLock(gRt.lock);
            uint32_t done_fence = 0;
            if (gRt.ring->fenceValue(&done_fence) != kIOReturnSuccess) {
                done_fence = gRt.ring->completedFence();
            }
            (void)gRt.submit->retireCompleted();
            bool poisoned = gRt.submit->poisoned();
            IOLockUnlock(gRt.lock);

            IOLockLock(gTurnipLock);
            static bool s_logged_poison = false;
            if (poisoned && !s_logged_poison) {
                s_logged_poison = true;
                IOLog("ODIN_TURNIP: submit poisoned! done_fence=%u\n", done_fence);
            }
            while (gInFlightHead) {
                OdinTurnipJob *j = gInFlightHead;
                if (poisoned || j->hw_fence == 0 || (int32_t)(done_fence - j->hw_fence) >= 0) {
                    gInFlightHead = j->next;
                    if (!gInFlightHead) gInFlightTail = nullptr;
                    finishJobLocked(j, poisoned);
                    did_work = true;
                } else {
                    break;
                }
            }
        }

        /* 2. Dispatch ready pending jobs */
        OdinTurnipJob **pp = &gPendingHead;
        OdinTurnipJob *prev = nullptr;
        while (*pp) {
            OdinTurnipJob *j = *pp;
            bool aborted = !j->client || j->client->closed_ || (gRt.submit && gRt.submit->poisoned());
            if (!aborted && !jobWaitsReadyLocked(j)) {
                prev = j;
                pp = &j->next;
                continue;
            }
            /* Dequeue j */
            *pp = j->next;
            if (gPendingTail == j) gPendingTail = prev;
            j->next = nullptr;
            did_work = true;

            if (aborted || j->ib_count == 0) {
                finishJobLocked(j, aborted);
                continue;
            }

            NativeAdrenoVm *vm = j->client->space_ ? j->client->space_->vm() : nullptr;
            uint32_t hw_fence = 0;
            IOLockUnlock(gTurnipLock);

            IOReturn rc = kIOReturnNotReady;
            if (vm && gRt.submit) {
                IOLockLock(gRt.lock);
                rc = gRt.submit->submit(vm, j->ibs, j->ib_count, j->hw_queue_id, &hw_fence, gRt.clock);
                IOLockUnlock(gRt.lock);
            }

            IOLockLock(gTurnipLock);
            if (rc != kIOReturnSuccess) {
                IOLog("ODIN_TURNIP: submit failed rc=0x%x ibs=%u q=0x%x\n", rc, j->ib_count, j->hw_queue_id);
                finishJobLocked(j, true);
            } else {
                j->hw_fence = hw_fence;
                if (gInFlightTail) gInFlightTail->next = j;
                else gInFlightHead = j;
                gInFlightTail = j;
            }
            /* Restart walk since we unlocked */
            pp = &gPendingHead;
            prev = nullptr;
        }

        bool has_inflight = (gInFlightHead != nullptr);
        bool has_pending = (gPendingHead != nullptr);
        if (did_work) {
            IOLockUnlock(gTurnipLock);
            continue;
        }
        if (has_inflight) {
            IOLockUnlock(gTurnipLock);
            delay(40); /* 40 us fast poll while GPU is actively rendering */
        } else if (has_pending) {
            uint64_t dl = 0;
            clock_interval_to_deadline(1, kMillisecondScale, &dl);
            wait_result_t wr = assert_wait_deadline(&gTurnipSchedChan, THREAD_UNINT, dl);
            IOLockUnlock(gTurnipLock);
            if (wr == THREAD_WAITING) thread_block(THREAD_CONTINUE_NULL);
        } else {
            wait_result_t wr = assert_wait(&gTurnipSchedChan, THREAD_UNINT);
            IOLockUnlock(gTurnipLock);
            if (wr == THREAD_WAITING) thread_block(THREAD_CONTINUE_NULL);
        }
    }
}

IOReturn OdinTurnipClient::mount(IOUserClient *owner, task_t task, const OdinTurnipRuntime *rt) {
    owner_ = owner;
    task_ = task;
    rt_ = *rt;
    proc_selfname(proc_name_, sizeof(proc_name_));

    if (!gTurnipLock) gTurnipLock = IOLockAlloc();
    lock_ = IOLockAlloc();
    if (!gTurnipLock || !lock_) return kIOReturnNoMemory;

    IOLockLock(gTurnipLock);
    gRt = *rt;
    if (!gSchedStarted) {
        gSchedStarted = true;
        thread_t th = nullptr;
        if (kernel_thread_start(odinTurnipSchedThread, nullptr, &th) == KERN_SUCCESS) {
            thread_deallocate(th);
        }
    }
    IOLockUnlock(gTurnipLock);

    page_md_ = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, kIODirectionInOut, ODIN_GPU_PAGE_BYTES, 4096);
    if (!page_md_) return kIOReturnNoMemory;
    page_ = static_cast<OdinGpuPage *>(page_md_->getBytesNoCopy());
    memset(page_, 0, ODIN_GPU_PAGE_BYTES);

    /* Calibrate clock_zero: mach_absolute_time when GPU 19.2 MHz counter was 0 */
    uint64_t now_abs = mach_absolute_time();
    uint64_t gpu_ticks = 0;
    if (rt_.timer && rt_.timer->read(&gpu_ticks) == kIOReturnSuccess) {
        uint64_t gpu_ns = (gpu_ticks * 625ULL) / 12ULL;
        uint64_t gpu_abs = 0;
        nanoseconds_to_absolutetime(gpu_ns, &gpu_abs);
        page_->clock_zero = (now_abs >= gpu_abs) ? (now_abs - gpu_abs) : 0ULL;
    } else {
        page_->clock_zero = now_abs;
    }

    IOLockLock(rt_.lock);
    IOReturn rc = rt_.context->createVm(&space_);
    IOLockUnlock(rt_.lock);
    if (rc != kIOReturnSuccess || !space_) {
        IOLog("ODIN_TURNIP: createVm failed 0x%x for %s\n", rc, proc_name_);
        return rc ? rc : kIOReturnNoMemory;
    }

    page_map_ = page_md_->createMappingInTask(task_, 0, kIOMapAnywhere | kIOMapReadOnly);
    if (!page_map_) return kIOReturnNoMemory;

    IOLog("ODIN_TURNIP: mounted client '%s' (pid=%d, page=0x%llx)\n",
          proc_name_, proc_selfpid(), (unsigned long long)page_map_->getAddress());
    return kIOReturnSuccess;
}

IOReturn OdinTurnipClient::handleMethod(uint32_t method, const void *in, uint32_t in_bytes, void *out, uint32_t out_bytes) {
    enum : uint16_t { Arrays = UINT16_MAX };
    static const struct { uint16_t in_sz, out_sz; } sizes[OdinGpuMethodCount] = {
        {0, sizeof(OdinGpuInfo)},
        {sizeof(OdinGpuBoCreate), sizeof(OdinGpuBoCreated)},
        {sizeof(OdinGpuBoState), sizeof(OdinGpuBoState)},
        {0, sizeof(OdinGpuQueueCreated)},
        {sizeof(OdinGpuEventCreate), sizeof(OdinGpuEventCreated)},
        {sizeof(OdinGpuHandle), sizeof(OdinGpuPort)},
        {sizeof(OdinGpuPoint), 0},
        {Arrays, sizeof(OdinGpuSubmitted)},
        {Arrays, 0},
        {sizeof(OdinGpuHandle), 0},
        {16, 16},
        {24, 24},
    };
    if (method >= OdinGpuMethodCount) return kIOReturnUnsupported;
    if ((sizes[method].in_sz != Arrays && in_bytes != sizes[method].in_sz) || out_bytes != sizes[method].out_sz) {
        return kIOReturnBadArgument;
    }
    if (closed_) return kIOReturnAborted;

    switch (method) {
    case OdinGpuMethodInfo: {
        OdinGpuInfo info = {};
        info.chip_id = rt_.info->chip_id;          /* 0x06060001 Adreno 660v2 */
        info.flags = 0u;                           /* non-coherent WC on MIX 4 */
        info.page = page_map_->getAddress();
        info.gmem_base = rt_.info->gmem_base;
        info.uche_trap_base = rt_.info->uche_trap_base;
        info.gmem_bytes = rt_.info->gmem_bytes;
        info.highest_bank_bit = rt_.info->highest_bank_bit;
        info.ubwc_swizzle = rt_.info->ubwc_swizzle;
        info.ubwc_version = rt_.info->ubwc_version;
        info.macrotile_mode = rt_.info->macrotile_mode;
        info.max_bo_bytes = kBoMaxBytes;
        info.budget_bytes = kBoBudgetBytes;
        memcpy(out, &info, sizeof(info));
        return kIOReturnSuccess;
    }

    case OdinGpuMethodBoCreate: {
        OdinGpuBoCreate req = {};
        memcpy(&req, in, sizeof(req));
        IOLockLock(lock_);
        drainDeferredBos();

        auto *bo = static_cast<BoObj *>(IOMallocZeroData(sizeof(BoObj)));
        if (!bo) { IOLockUnlock(lock_); return kIOReturnNoMemory; }
        new (bo) BoObj();
        bo->flags = req.flags;
        bo->state = ODIN_GPU_BO_KEEP;

        IOReturn rc = kIOReturnSuccess;
        uint64_t cpu_va = 0;

        if (req.source == ODIN_GPU_BO_NEW) {
            if (req.object != 0 || req.bytes == 0 || req.bytes > kBoMaxBytes) {
                rc = kIOReturnBadArgument;
            } else {
                uint64_t aligned = (req.bytes + 4095ULL) & ~4095ULL;
                uint64_t base = allocIova(aligned);
                if (!base) {
                    rc = kIOReturnNoSpace;
                } else {
                    bo->iova_base = base;
                    bo->iova_user = base;
                    bo->aligned_bytes = aligned;
                    bo->user_bytes = aligned;
                    if (req.flags & ODIN_GPU_BO_UNBACKED) {
                        bo->backed = false;
                        bo->state = ODIN_GPU_BO_EMPTY;
                    } else {
                        rc = backNewBo(bo);
                        if (rc == kIOReturnSuccess && !(req.flags & ODIN_GPU_BO_NO_CPU)) {
                            IOBufferMemoryDescriptor *md = bo->mem.descriptor();
                            if (!md) {
                                rc = kIOReturnNoMemory;
                            } else {
                                bo->cpu_map = md->createMappingInTask(task_, 0, kIOMapAnywhere);
                                if (!bo->cpu_map) rc = kIOReturnNoMemory;
                                else {
                                    cpu_va = bo->cpu_map->getAddress();
                                    bo->mem.setCpuLeased(true);
                                }
                            }
                        }
                    }
                }
            }
        } else if (req.source == ODIN_GPU_BO_SURFACE) {
            if (req.bytes != 0 || req.flags != 0) {
                rc = kIOReturnBadArgument;
            } else {
                SweetSurface *surf = sweet_surface_copy((uint32_t)req.object);
                if (!surf || !surf->memory || !surf->allocSize) {
                    OSSafeReleaseNULL(surf);
                    rc = kIOReturnNotFound;
                } else {
                    uint64_t page_off = surf->offset & ~4095ULL;
                    uint64_t in_page = surf->offset & 4095ULL;
                    uint64_t map_len = ((surf->allocSize - page_off) + 4095ULL) & ~4095ULL;
                    uint64_t base = allocIova(map_len);
                    if (!base) {
                        surf->release();
                        rc = kIOReturnNoSpace;
                    } else {
                        bool uncached = (surf->mapCache == kIOMapWriteCombineCache);
                        rc = bo->mem.importDescriptor(surf->memory, page_off, map_len, rt_.output_bits, uncached);
                        if (rc == kIOReturnSuccess) {
                            IOLockLock(rt_.lock);
                            rc = space_->vm()->map(&bo->mem, 0, base, 3u, 0u, 2u, &bo->vm_handle);
                            IOLockUnlock(rt_.lock);
                        }
                        if (rc == kIOReturnSuccess) {
                            bo->iova_base = base;
                            bo->iova_user = base + in_page;
                            bo->aligned_bytes = map_len;
                            bo->user_bytes = surf->allocSize - surf->offset;
                            bo->surface_id = surf->id;
                            bo->surface = surf;
                            bo->backed = true;
                        } else {
                            surf->release();
                        }
                    }
                }
            }
        } else if (req.source == ODIN_GPU_BO_PAGES) {
            if (!req.object || (req.object & 4095ULL) || !req.bytes || (req.bytes & 4095ULL) || req.bytes > kBoMaxBytes) {
                rc = kIOReturnBadArgument;
            } else {
                uint64_t base = allocIova(req.bytes);
                if (!base) {
                    rc = kIOReturnNoSpace;
                } else {
                    rc = bo->mem.importTask(task_, req.object, req.bytes, rt_.output_bits, kBoBudgetBytes);
                    if (rc == kIOReturnSuccess) {
                        uint32_t perms = ((req.flags & ODIN_GPU_BO_GPU_RO) || bo->mem.readOnly()) ? 1u : 3u;
                        IOLockLock(rt_.lock);
                        rc = space_->vm()->map(&bo->mem, 0, base, perms, 0u, 2u, &bo->vm_handle);
                        IOLockUnlock(rt_.lock);
                    }
                    if (rc == kIOReturnSuccess) {
                        bo->iova_base = base;
                        bo->iova_user = base;
                        bo->aligned_bytes = req.bytes;
                        bo->user_bytes = req.bytes;
                        bo->backed = true;
                    }
                }
            }
        } else {
            rc = kIOReturnBadArgument;
        }

        if (rc != kIOReturnSuccess) {
            IOLog("ODIN_TURNIP: BoCreate fail src=%u obj=0x%llx bytes=0x%llx flags=0x%x rc=0x%x\n",
                  req.source, (unsigned long long)req.object, (unsigned long long)req.bytes, req.flags, rc);
            freeBoImmediate(bo);
            IOLockUnlock(lock_);
            return rc;
        }

        HandleEntry *e = allocEntry(ObjBo, bo);
        if (!e) {
            freeBoImmediate(bo);
            IOLockUnlock(lock_);
            return kIOReturnNoMemory;
        }
        OdinGpuBoCreated reply = {e->handle, bo->iova_user, cpu_va, bo->user_bytes};
        IOLockUnlock(lock_);
        memcpy(out, &reply, sizeof(reply));
        return kIOReturnSuccess;
    }

    case OdinGpuMethodBoState: {
        OdinGpuBoState req = {};
        memcpy(&req, in, sizeof(req));
        if (req.zero || req.state > ODIN_GPU_BO_EMPTY) return kIOReturnBadArgument;
        IOLockLock(lock_);
        HandleEntry *e = findEntry(req.handle);
        if (!e || e->kind != ObjBo || !e->bo) {
            IOLockUnlock(lock_);
            return kIOReturnBadArgument;
        }
        BoObj *b = e->bo;
        uint32_t prev = b->state;
        IOReturn rc = kIOReturnSuccess;
        if (req.state == ODIN_GPU_BO_KEEP && !b->backed) {
            rc = backNewBo(b);
        } else if (rc == kIOReturnSuccess) {
            b->state = req.state;
        }
        IOLockUnlock(lock_);
        if (rc != kIOReturnSuccess) return rc;
        OdinGpuBoState reply = {req.handle, prev, 0};
        memcpy(out, &reply, sizeof(reply));
        return kIOReturnSuccess;
    }

    case OdinGpuMethodQueueCreate: {
        IOLockLock(lock_);
        uint32_t slot = 0;
        if (!allocSlots(2, &slot)) { IOLockUnlock(lock_); return kIOReturnNoResources; }
        auto *q = IONewData(QueueObj, 1);
        auto *tl = OdinTurnipTimeline::create(0);
        if (!q || !tl) {
            if (q) IODeleteData(q, QueueObj, 1);
            if (tl) tl->release();
            IOLockUnlock(lock_);
            return kIOReturnNoMemory;
        }
        memset(q, 0, sizeof(*q));
        q->timeline = tl;
        q->value_slot = slot;
        q->fault_slot = slot + 1;
        q->hw_queue_id = __atomic_fetch_add(&gNextQueueHwId, 1u, __ATOMIC_RELAXED);
        IOLockLock(gTurnipLock);
        tl->attachLocked(page_, q->value_slot);
        IOLockUnlock(gTurnipLock);
        __atomic_store_n(&page_->slots[q->fault_slot], 0ULL, __ATOMIC_RELEASE);
        HandleEntry *e = allocEntry(ObjQueue, q);
        if (!e) {
            IOLockLock(gTurnipLock);
            tl->detachPageLocked(page_);
            IOLockUnlock(gTurnipLock);
            tl->release();
            IODeleteData(q, QueueObj, 1);
            IOLockUnlock(lock_);
            return kIOReturnNoMemory;
        }
        OdinGpuQueueCreated reply = {e->handle, q->value_slot, q->fault_slot};
        IOLockUnlock(lock_);
        memcpy(out, &reply, sizeof(reply));
        return kIOReturnSuccess;
    }

    case OdinGpuMethodEventCreate: {
        OdinGpuEventCreate req = {};
        memcpy(&req, in, sizeof(req));
        if (req.zero || (req.port && req.initial)) return kIOReturnBadArgument;
        OdinTurnipTimeline *tl = nullptr;
        if (req.port) {
            OSObject *named = nullptr;
            if (owner_->copyObjectForPortNameInTask(task_, req.port, &named) != kIOReturnSuccess || !named) {
                return kIOReturnBadArgument;
            }
            auto *ep = OSDynamicCast(OdinTurnipEventPort, named);
            if (!ep || !ep->timeline) {
                named->release();
                return kIOReturnBadArgument;
            }
            tl = ep->timeline;
            tl->retain();
            named->release();
        } else {
            tl = OdinTurnipTimeline::create(req.initial);
            if (!tl) return kIOReturnNoMemory;
        }

        IOLockLock(lock_);
        uint32_t slot = 0;
        if (!allocSlots(1, &slot)) {
            IOLockUnlock(lock_);
            tl->release();
            return kIOReturnNoResources;
        }
        auto *ev = IONewData(EventObj, 1);
        if (!ev) {
            IOLockUnlock(lock_);
            tl->release();
            return kIOReturnNoMemory;
        }
        ev->timeline = tl;
        ev->value_slot = slot;
        IOLockLock(gTurnipLock);
        tl->attachLocked(page_, ev->value_slot);
        IOLockUnlock(gTurnipLock);
        HandleEntry *e = allocEntry(ObjEvent, ev);
        if (!e) {
            IOLockLock(gTurnipLock);
            tl->detachPageLocked(page_);
            IOLockUnlock(gTurnipLock);
            tl->release();
            IODeleteData(ev, EventObj, 1);
            IOLockUnlock(lock_);
            return kIOReturnNoMemory;
        }
        OdinGpuEventCreated reply = {e->handle, ev->value_slot, 0};
        IOLockUnlock(lock_);
        memcpy(out, &reply, sizeof(reply));
        return kIOReturnSuccess;
    }

    case OdinGpuMethodEventExport: {
        OdinGpuHandle req = {};
        memcpy(&req, in, sizeof(req));
        IOLockLock(lock_);
        HandleEntry *e = findEntry(req.handle);
        OdinTurnipTimeline *tl = (e && e->kind == ObjEvent && e->event) ? e->event->timeline : nullptr;
        if (tl) tl->retain();
        IOLockUnlock(lock_);
        if (!tl) return kIOReturnBadArgument;
        auto *ep = OdinTurnipEventPort::with(tl);
        if (!ep) return kIOReturnNoMemory;
        OdinGpuPort reply = {};
        IOReturn rc = owner_->copyPortNameForObjectInTask(task_, ep, &reply.name);
        ep->release();
        if (rc != kIOReturnSuccess) return rc;
        memcpy(out, &reply, sizeof(reply));
        return kIOReturnSuccess;
    }

    case OdinGpuMethodEventSignal: {
        OdinGpuPoint req = {};
        memcpy(&req, in, sizeof(req));
        IOLockLock(lock_);
        HandleEntry *e = findEntry(req.handle);
        OdinTurnipTimeline *tl = (e && e->kind == ObjEvent && e->event) ? e->event->timeline : nullptr;
        if (tl) tl->retain();
        IOLockUnlock(lock_);
        if (!tl) return kIOReturnBadArgument;
        IOLockLock(gTurnipLock);
        tl->signalLocked(req.value);
        IOLockUnlock(gTurnipLock);
        tl->release();
        return kIOReturnSuccess;
    }

    case OdinGpuMethodSubmit: {
        if (in_bytes < sizeof(OdinGpuSubmit)) return kIOReturnBadArgument;
        OdinGpuSubmit hdr = {};
        memcpy(&hdr, in, sizeof(hdr));
        size_t need = sizeof(hdr) +
            (size_t)hdr.ibs * sizeof(OdinGpuIb) +
            (size_t)hdr.surfaces * sizeof(OdinGpuSurfaceUse) +
            (size_t)hdr.waits * sizeof(OdinGpuPoint) +
            (size_t)hdr.signals * sizeof(OdinGpuPoint);
        if (need != in_bytes || hdr.ibs > NativeAdrenoSubmitMaxBuffers ||
            hdr.surfaces > 32 || hdr.waits > 16 || hdr.signals > 16) {
            return kIOReturnBadArgument;
        }
        const uint8_t *p = static_cast<const uint8_t *>(in) + sizeof(hdr);
        const auto *in_ibs = reinterpret_cast<const OdinGpuIb *>(p);
        p += (size_t)hdr.ibs * sizeof(OdinGpuIb);
        const auto *in_surfs = reinterpret_cast<const OdinGpuSurfaceUse *>(p);
        p += (size_t)hdr.surfaces * sizeof(OdinGpuSurfaceUse);
        const auto *in_waits = reinterpret_cast<const OdinGpuPoint *>(p);
        p += (size_t)hdr.waits * sizeof(OdinGpuPoint);
        const auto *in_sigs = reinterpret_cast<const OdinGpuPoint *>(p);

        auto *job = IONewData(OdinTurnipJob, 1);
        if (!job) return kIOReturnNoMemory;
        memset(job, 0, sizeof(*job));

        IOLockLock(lock_);
        HandleEntry *qe = findEntry(hdr.queue);
        if (!qe || qe->kind != ObjQueue || !qe->queue) {
            IOLockUnlock(lock_);
            IODeleteData(job, OdinTurnipJob, 1);
            return kIOReturnBadArgument;
        }
        QueueObj *q = qe->queue;
        job->client = this;
        job->queue_tl = q->timeline;
        job->queue_tl->retain();
        job->fault_slot = q->fault_slot;
        job->hw_queue_id = q->hw_queue_id;

        bool ok = true;
        for (uint16_t i = 0; i < hdr.ibs && ok; ++i) {
            uint64_t bytes = (uint64_t)in_ibs[i].dwords * 4ULL;
            BoObj *b = findBoContaining(in_ibs[i].iova, bytes);
            if (!b || !bytes) { ok = false; break; }
            job->ibs[job->ib_count++] = {b->vm_handle, in_ibs[i].iova, (size_t)bytes};
        }
        for (uint16_t i = 0; i < hdr.surfaces && ok; ++i) {
            HandleEntry *se = findEntry(in_surfs[i].bo);
            if (!se || se->kind != ObjBo || !se->bo) { ok = false; break; }
            job->surfs[job->surf_count++] = {se->bo->surface_id, in_surfs[i].access};
        }
        for (uint16_t i = 0; i < hdr.waits && ok; ++i) {
            HandleEntry *we = findEntry(in_waits[i].handle);
            OdinTurnipTimeline *wtl = (we && we->kind == ObjQueue) ? we->queue->timeline :
                                      (we && we->kind == ObjEvent) ? we->event->timeline : nullptr;
            if (!wtl) { ok = false; break; }
            wtl->retain();
            job->waits[job->wait_count++] = {wtl, in_waits[i].value};
        }
        for (uint16_t i = 0; i < hdr.signals && ok; ++i) {
            HandleEntry *se = findEntry(in_sigs[i].handle);
            OdinTurnipTimeline *stl = (se && se->kind == ObjEvent) ? se->event->timeline : nullptr;
            if (!stl) { ok = false; break; }
            stl->retain();
            job->sigs[job->sig_count++] = {stl, in_sigs[i].value};
        }
        if (!ok) {
            IOLockUnlock(lock_);
            for (uint16_t i = 0; i < job->wait_count; ++i) job->waits[i].tl->release();
            for (uint16_t i = 0; i < job->sig_count; ++i) job->sigs[i].tl->release();
            job->queue_tl->release();
            IODeleteData(job, OdinTurnipJob, 1);
            return kIOReturnBadArgument;
        }

        uint64_t val = ++q->submitted;
        job->queue_val = val;
        if (job->ib_count > 0 && space_ && space_->vm()) {
            (void)space_->vm()->publishMapped();
        }
        IOLockUnlock(lock_);

        IOLockLock(gTurnipLock);
        inflight_jobs_++;
        recordSurfaceWritesLocked(job);
        if (gPendingTail) gPendingTail->next = job;
        else gPendingHead = job;
        gPendingTail = job;
        thread_wakeup(&gTurnipSchedChan);
        IOLockUnlock(gTurnipLock);

        OdinGpuSubmitted reply = {val};
        memcpy(out, &reply, sizeof(reply));
        return kIOReturnSuccess;
    }

    case OdinGpuMethodWait: {
        if (in_bytes < sizeof(OdinGpuWait)) return kIOReturnBadArgument;
        OdinGpuWait hdr = {};
        memcpy(&hdr, in, sizeof(hdr));
        if (hdr.count > 64 || sizeof(hdr) + (size_t)hdr.count * sizeof(OdinGpuPoint) != in_bytes) {
            return kIOReturnBadArgument;
        }
        if (hdr.count == 0) return kIOReturnSuccess;
        const auto *pts = reinterpret_cast<const OdinGpuPoint *>(static_cast<const uint8_t *>(in) + sizeof(hdr));
        OdinTurnipTimeline *tls[64] = {};
        uint64_t vals[64] = {};

        IOLockLock(lock_);
        for (uint32_t i = 0; i < hdr.count; ++i) {
            HandleEntry *e = findEntry(pts[i].handle);
            OdinTurnipTimeline *tl = (e && e->kind == ObjQueue) ? e->queue->timeline :
                                     (e && e->kind == ObjEvent) ? e->event->timeline : nullptr;
            if (!tl) {
                for (uint32_t j = 0; j < i; ++j) tls[j]->release();
                IOLockUnlock(lock_);
                return kIOReturnBadArgument;
            }
            tl->retain();
            tls[i] = tl;
            vals[i] = pts[i].value;
        }
        IOLockUnlock(lock_);

        IOReturn rc = kIOReturnSuccess;
        bool any = (hdr.flags & ODIN_GPU_WAIT_ANY) != 0;
        for (;;) {
            IOLockLock(gTurnipLock);
            bool lost = closed_ || (rt_.submit && rt_.submit->poisoned());
            bool ready = !any;
            for (uint32_t i = 0; i < hdr.count; ++i) {
                bool r = (tls[i]->value >= vals[i]);
                if (any && r) { ready = true; break; }
                if (!any && !r) { ready = false; break; }
            }
            if (ready) {
                IOLockUnlock(gTurnipLock);
                rc = kIOReturnSuccess;
                break;
            }
            if (lost) {
                IOLockUnlock(gTurnipLock);
                rc = kIOReturnAborted;
                break;
            }
            if (hdr.deadline != UINT64_MAX && mach_absolute_time() >= hdr.deadline) {
                IOLockUnlock(gTurnipLock);
                rc = kIOReturnTimeout;
                break;
            }
            wait_result_t wr;
            if (hdr.deadline == UINT64_MAX) {
                wr = assert_wait(&gTurnipWaitChan, THREAD_ABORTSAFE);
            } else {
                wr = assert_wait_deadline(&gTurnipWaitChan, THREAD_ABORTSAFE, hdr.deadline);
            }
            IOLockUnlock(gTurnipLock);
            if (wr == THREAD_WAITING) {
                wr = thread_block(THREAD_CONTINUE_NULL);
            }
            if (wr == THREAD_INTERRUPTED) { rc = kIOReturnTimeout; break; }
            if (wr == THREAD_TIMED_OUT) { rc = kIOReturnTimeout; break; }
        }
        for (uint32_t i = 0; i < hdr.count; ++i) tls[i]->release();
        return rc;
    }

    case OdinGpuMethodClose: {
        OdinGpuHandle req = {};
        memcpy(&req, in, sizeof(req));
        IOLockLock(lock_);
        HandleEntry *e = findEntry(req.handle);
        if (!e) { IOLockUnlock(lock_); return kIOReturnBadArgument; }
        ObjKind k = e->kind;
        void *ptr = e->bo;
        e->kind = ObjNone;
        e->handle = 0;
        e->bo = nullptr;

        if (k == ObjBo) {
            auto *b = static_cast<BoObj *>(ptr);
            IOLockLock(gTurnipLock);
            bool busy = (inflight_jobs_ != 0);
            IOLockUnlock(gTurnipLock);
            if (!busy && tryFreeBo(b)) {
                /* freed immediately */
            } else {
                b->deferred_next = deferred_head_;
                deferred_head_ = b;
            }
        } else if (k == ObjQueue) {
            auto *q = static_cast<QueueObj *>(ptr);
            IOLockLock(gTurnipLock);
            q->timeline->detachPageLocked(page_);
            IOLockUnlock(gTurnipLock);
            q->timeline->release();
            IODeleteData(q, QueueObj, 1);
        } else if (k == ObjEvent) {
            auto *ev = static_cast<EventObj *>(ptr);
            IOLockLock(gTurnipLock);
            ev->timeline->detachPageLocked(page_);
            IOLockUnlock(gTurnipLock);
            ev->timeline->release();
            IODeleteData(ev, EventObj, 1);
        }
        IOLockUnlock(lock_);
        return kIOReturnSuccess;
    }

    case OdinGpuMethodWindow:
    case OdinGpuMethodWindowImage:
        return kIOReturnNotFound;

    default:
        return kIOReturnUnsupported;
    }
}

void OdinTurnipClient::closeClient() {
    if (__atomic_exchange_n(&closed_, true, __ATOMIC_ACQ_REL)) return;
    if (gTurnipLock) {
        IOLockLock(gTurnipLock);
        thread_wakeup(&gTurnipWaitChan);
        thread_wakeup(&gTurnipSchedChan);
        /* Wait briefly (max 2s) for in-flight jobs of this client to retire */
        for (int t = 0; t < 2000 && inflight_jobs_ > 0; ++t) {
            IOLockUnlock(gTurnipLock);
            IOSleep(1);
            IOLockLock(gTurnipLock);
        }
        IOLockUnlock(gTurnipLock);
    }
}

void OdinTurnipClient::destroyClient() {
    closeClient();
    if (space_ && rt_.submit && rt_.context) {
        IOLockLock(rt_.lock);
        (void)rt_.submit->retireCompleted();
        (void)rt_.submit->forgetVm(space_->vm(), rt_.clock, 2000000);
        (void)rt_.submit->retireCompleted();
        IOLockUnlock(rt_.lock);
    }
    if (lock_) IOLockLock(lock_);
    for (uint32_t i = 0; i < entry_cap_; ++i) {
        if (entries_[i].kind == ObjBo) {
            freeBoImmediate(entries_[i].bo);
        } else if (entries_[i].kind == ObjQueue) {
            auto *q = entries_[i].queue;
            IOLockLock(gTurnipLock);
            q->timeline->detachPageLocked(page_);
            IOLockUnlock(gTurnipLock);
            q->timeline->release();
            IODeleteData(q, QueueObj, 1);
        } else if (entries_[i].kind == ObjEvent) {
            auto *ev = entries_[i].event;
            IOLockLock(gTurnipLock);
            ev->timeline->detachPageLocked(page_);
            IOLockUnlock(gTurnipLock);
            ev->timeline->release();
            IODeleteData(ev, EventObj, 1);
        }
        entries_[i].kind = ObjNone;
    }
    IOLockLock(gTurnipLock);
    inflight_jobs_ = 0;
    IOLockUnlock(gTurnipLock);
    drainDeferredBos();
    if (entries_) { IODeleteData(entries_, HandleEntry, entry_cap_); entries_ = nullptr; entry_cap_ = 0; }
    if (lock_) { IOLockUnlock(lock_); IOLockFree(lock_); lock_ = nullptr; }

    if (space_ && rt_.submit && rt_.context) {
        IOLockLock(rt_.lock);
        (void)rt_.context->destroyVm(space_);
        IOLockUnlock(rt_.lock);
        space_ = nullptr;
    }
    OSSafeReleaseNULL(page_map_);
    OSSafeReleaseNULL(page_md_);
    page_ = nullptr;
}

OdinTurnipClient *odin_turnip_client_create(IOUserClient *owner, task_t task, const OdinTurnipRuntime *rt) {
    auto *c = static_cast<OdinTurnipClient *>(IOMallocZeroData(sizeof(OdinTurnipClient)));
    if (!c) return nullptr;
    new (c) OdinTurnipClient();
    if (c->mount(owner, task, rt) != kIOReturnSuccess) {
        c->destroyClient();
        c->~OdinTurnipClient();
        IOFreeData(c, sizeof(OdinTurnipClient));
        return nullptr;
    }
    return c;
}

IOReturn odin_turnip_client_call(OdinTurnipClient *c, uint32_t selector, IOExternalMethodArguments *a) {
    if (!c || !a || a->scalarInputCount || a->scalarOutputCount ||
        a->structureInputDescriptor || a->structureOutputDescriptor) {
        return kIOReturnBadArgument;
    }
    return c->handleMethod(selector, a->structureInput, a->structureInputSize,
                           a->structureOutput, a->structureOutputSize);
}

void odin_turnip_client_close(OdinTurnipClient *c) {
    if (c) c->closeClient();
}

void odin_turnip_client_destroy(OdinTurnipClient *c) {
    if (!c) return;
    c->destroyClient();
    c->~OdinTurnipClient();
    IOFreeData(c, sizeof(OdinTurnipClient));
}

extern "C" void odin_turnip_wait_backboardd(void) {
    if (!gTurnipLock) return;
    for (int i = 0; i < 4000; ++i) {
        IOLockLock(gTurnipLock);
        bool busy = false;
        for (OdinTurnipJob *j = gPendingHead; j; j = j->next) {
            if (j->client && strcmp(j->client->proc_name_, "backboardd") == 0) { busy = true; break; }
        }
        if (!busy) {
            for (OdinTurnipJob *j = gInFlightHead; j; j = j->next) {
                if (j->client && strcmp(j->client->proc_name_, "backboardd") == 0) { busy = true; break; }
            }
        }
        IOLockUnlock(gTurnipLock);
        if (!busy) return;
        if (i < 400) delay(30);
        else IOSleep(1);
    }
}
