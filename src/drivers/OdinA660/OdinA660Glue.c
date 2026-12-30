#include <stdint.h>
#include <stdbool.h>
#include <stdarg.h>
#include <string.h>
#include <sys/systm.h>
#include <mach/vm_types.h>
#include "OdinA660FirmwareData.h"

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);

volatile uint32_t odin_gpu_stats[16];

const uint8_t *
odin_adreno_firmware(const char *dir, const char *name, uint64_t *size, int *disk_out)
{
	(void)dir;
	if (disk_out) *disk_out = 0;
	if (strcmp(name, "a660_gmu.bin") == 0) {
		*size = sizeof(kOdinA660GmuFw);
		return kOdinA660GmuFw;
	}
	if (strcmp(name, "a660_sqe.fw") == 0) {
		*size = sizeof(kOdinA660SqeFw);
		return kOdinA660SqeFw;
	}
	if (strcmp(name, "a660_zap.mdt") == 0) {
		*size = sizeof(kOdinA660ZapMdt);
		return kOdinA660ZapMdt;
	}
	if (strcmp(name, "a660_zap.b02") == 0) {
		*size = sizeof(kOdinA660ZapB02);
		return kOdinA660ZapB02;
	}
	*size = 0;
	return NULL;
}

void odin_gpu_log_append(const char *s) { (void)s; }
void odin_adreno_publish(void) {}
void odin_adreno_service_stop(void) {}
void odin_adreno_test_frame(const uint8_t *p, uint32_t w, uint32_t h, uint32_t r) { (void)p; (void)w; (void)h; (void)r; }
void redwood_tl(const char *fmt, ...) { (void)fmt; }

/* SM8350 EPSS CPUfreq boost across all 3 clusters: A55 (0-3), A78 (4-6), X1 (7) */
static void
odin_epss_boost_domain(const char *name, uint64_t pa, uint32_t cap_khz)
{
	vm_offset_t d = ml_io_map(pa, 0x1000);
	if (!d) return;
	uint32_t max_idx = 0, max_khz = 0, prev = 0;
	for (uint32_t i = 0; i < 40; i++) {
		uint32_t raw = *(volatile uint32_t *)(d + 0x100u + i * 4u);
		if (raw == 0 || (i > 0 && raw == prev)) break;
		prev = raw;
		uint32_t src = raw >> 30;
		uint32_t mult = raw & 0xffu;
		if (src != 0 && mult > 0) {
			uint32_t khz = mult * 19200u;
			if (khz >= max_khz && khz <= cap_khz) {
				max_khz = khz;
				max_idx = i;
			}
		}
	}
	if (max_khz > 0) {
		*(volatile uint32_t *)(d + 0x320u) = max_idx;
		__asm__ volatile("dsb sy" ::: "memory");
		printf("ODIN_CPUFREQ: SM8350 EPSS %s boosted to idx=%u (%u kHz)\n", name, max_idx, max_khz);
	}
}

void
odin_epss_boost_cpu0(void)
{
	odin_epss_boost_domain("domain0-A55", 0x18591000ULL, 1900000u);
	odin_epss_boost_domain("domain1-A78", 0x18592000ULL, 2500000u);
	odin_epss_boost_domain("domain2-X1",  0x18593000ULL, 3000000u);
}
