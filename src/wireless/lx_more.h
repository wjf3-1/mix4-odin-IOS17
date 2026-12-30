/*
 * What ath11k uses of Linux and LinuxKPI's headers (FreeBSD 15.1) do not declare. Small things
 * each; where one needs a function, it is in src/.
 */
#ifndef _LX_MORE_H_
#define _LX_MORE_H_

#include <linux/types.h>
#include <linux/interrupt.h>
#include <linux/dma-mapping.h>
#include <linux/module.h>
#include <linux/ieee80211.h>
#include <net/cfg80211.h>

/* --- interrupts: how the line is triggered is the kernel's knowledge, not the driver's */
#define IRQF_TRIGGER_RISING	0x0001
#define IRQ_NOAUTOEN		(1 << 12)	/* request_irq() leaves the interrupt disabled */
#define IRQ_DISABLE_UNLAZY	(1 << 19)	/* disable_irq() masks at once: it always does here */
int enable_irq_wake(unsigned int irq);
int disable_irq_wake(unsigned int irq);

/* the phone is not woken by its radio: nothing here suspends */
static inline bool device_may_wakeup(struct device *dev) { return (false); }

/* --- DMA: memory for the device that need not be coherent, and the barriers around ring indices */
void *dma_alloc_noncoherent(struct device *dev, size_t size, dma_addr_t *handle,
    enum dma_data_direction dir, gfp_t gfp);
void dma_free_noncoherent(struct device *dev, size_t size, void *vaddr, dma_addr_t handle,
    enum dma_data_direction dir);
#define dma_rmb()	rmb()
#define dma_wmb()	wmb()
#define dma_mb()	mb()

/* --- a table of device ids is found through the driver (of_match_table), not through a section */
#undef MODULE_DEVICE_TABLE
#define MODULE_DEVICE_TABLE(bus, table)

/* --- 802.11: radio measurement action frames (IEEE 802.11-2020, 9.6.6) */
#define WLAN_CATEGORY_RADIO_MEASUREMENT			5
#define WLAN_RM_ACTION_LINK_MEASUREMENT_REQUEST		2
#define WLAN_RM_ACTION_LINK_MEASUREMENT_REPORT		3
/* the driver wants to hear of every change of regulatory domain it brought about itself */
#define WIPHY_FLAG_NOTIFY_REGDOM_BY_DRIVER		BIT(24)

#endif

/* FreeBSD 15.0.0 -> Linux 7.0.9 compat shims */
#ifndef _LX_FBSD150_COMPAT
#define _LX_FBSD150_COMPAT
#include <linux/uuid.h>
#ifndef kzalloc_obj
#define kzalloc_obj(P, ...) ((typeof(P) *)kzalloc(sizeof(P), GFP_KERNEL))
#endif
#ifndef kzalloc_objs
#define kzalloc_objs(P, COUNT, ...) ((typeof(P) *)kcalloc((COUNT), sizeof(P), GFP_KERNEL))
#endif
#ifndef kzalloc_flex
#define kzalloc_flex(P, FAM, COUNT, ...) ((typeof(P) *)kzalloc(struct_size(&(P), FAM, (COUNT)), GFP_KERNEL))
#endif
#ifndef PM_SUSPEND_PREPARE
#define PM_SUSPEND_PREPARE 0x0003
#define PM_HIBERNATION_PREPARE 0x0001
#define PM_POST_HIBERNATION 0x0002
#define PM_POST_SUSPEND 0x0004
#define PM_RESTORE_PREPARE 0x0005
#define PM_POST_RESTORE 0x0006
#endif
static inline int register_pm_notifier(struct notifier_block *nb __unused) { return 0; }
static inline int unregister_pm_notifier(struct notifier_block *nb __unused) { return 0; }
#ifndef ieee80211_iterate_stations_mtx
#define ieee80211_iterate_stations_mtx(hw, iter, data) ieee80211_iterate_stations_atomic((hw), (iter), (data))
#endif
#endif
