/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Xiaomi MIX 4 (odin / SM8350) XNU kernel input runtimes:
 *   1. OdinKeysRuntime  - PMK8350 PON + PM8350 GPIO6 via SPMI v5 arbiter (Power, VolUp, VolDown)
 *                         plus IMEM + SDAM1 fastboot-reason reboot helper.
 *   2. OdinTouchRuntime - STMicro FTS (st,fts) multitouch over QUPv3 SE11 SPI (0x00a8c000).
 */
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

typedef unsigned long vm_offset_t;
typedef unsigned long vm_size_t;

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern int printf(const char *, ...);
extern void IOSleep(unsigned int ms);
extern void IODelay(unsigned int us);
extern int kernel_thread_start(void (*)(void *, int), void *, void **);
extern void thread_deallocate(void *);
extern void sweet_hid_key(int key, int down);
extern void sweet_hid_touch(int finger, int down, int x, int y);
extern int sweet_rpmh_vreg_enable(const char *res, unsigned mv);
extern uint64_t mach_absolute_time(void);
extern void absolutetime_to_nanoseconds(uint64_t abstime, uint64_t *result);
extern volatile uint32_t polaris_fb_power_off;

static uint64_t
odin_now_ms(void)
{
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000000ULL;
}

#include "OdinSpmiKeys.h"
#include "OdinClocks.h"
#include "OdinTouchBoard.h"
#include "OdinTouchBus.h"
#include "FtsProtocol.h"
#include "OdinTouchPipeline.h"

/* ======================== 1. MIX 4 Hardware Keys (SPMI v5) ======================== */
#define ODIN_SPMI_CORE_PA    0x0C440000UL
#define ODIN_SPMI_CNFG_PA    0x0C40A000UL
#define ODIN_SPMI_OBSRVR_PA  0x0E600000UL
#define ODIN_SPMI_CHNLS_PA   0x0C600000UL
#define ODIN_IMEM_RESTART_PA 0x146BF000UL

static struct zk_arbiter g_spmi;
static struct zk_keys    g_keys;
static volatile uint32_t *g_imem_page = NULL;
static bool              g_keys_ready = false;
static bool              g_keys_started = false;
static volatile uint32_t g_keys_polls = 0;
static volatile uint32_t g_keys_events = 0;
static volatile uint8_t  g_keys_last = 0;

int
odin_arm_fastboot_reboot(void)
{
	if (!g_keys_ready) return -1;
	if (!g_imem_page) {
		vm_offset_t va = ml_io_map(ODIN_IMEM_RESTART_PA, 0x1000UL);
		if (va) g_imem_page = (volatile uint32_t *)va;
	}
	if (g_imem_page) {
		g_imem_page[0x65C / 4] = 0x77665500u;
		__asm__ volatile("dsb sy" ::: "memory");
	}
	int apid = -1;
	if (zk_find_apid(&g_spmi, ZK_PPID_SDAM1, &apid) == 0 && apid >= 0) {
		uint8_t old = 0, after = 0;
		if (zk_read8(&g_spmi, apid, ZK_REG_SDAM_RESTART, &old) == 0) {
			uint8_t want = (uint8_t)((old & 1u) | (2u << 1));
			vm_offset_t ch_va = ml_io_map(ODIN_SPMI_CHNLS_PA + (uint64_t)(uint32_t)apid * 0x10000UL, 0x1000UL);
			int wrc = -9;
			if (ch_va) {
				volatile uint32_t *ch = (volatile uint32_t *)ch_va;
				ch[ZK_WDATA0 / 4] = (uint32_t)want;
				ch[ZK_CMD / 4] = ((uint32_t)ZK_OP_EXT_WRITEL << 27) | ((uint32_t)ZK_REG_SDAM_RESTART << 4);
				__asm__ volatile("dsb sy" ::: "memory");
				wrc = 1;
				for (unsigned n = 0; n < ZK_POLLS; ++n) {
					uint32_t s = ch[ZK_STATUS / 4];
					if (s & ZK_STATUS_DONE) {
						wrc = (s & ZK_STATUS_ERRORS) ? 2 : 0;
						break;
					}
				}
			}
			(void)zk_read8(&g_spmi, apid, ZK_REG_SDAM_RESTART, &after);
			printf("ODIN_KEYS: fastboot arm sdam_apid=%d old=0x%x want=0x%x after=0x%x wrc=%d\n",
			       apid, old, want, after, wrc);
			return (wrc == 0 && after == want) ? 0 : wrc;
		}
	}
	return -2;
}

static void
odin_keys_thread(void *arg, int wr)
{
	(void)arg;
	(void)wr;
	vm_offset_t va_core  = ml_io_map(ODIN_SPMI_CORE_PA,   0x2000UL);
	vm_offset_t va_cnfg  = ml_io_map(ODIN_SPMI_CNFG_PA,   0x1000UL);
	vm_offset_t va_obs   = ml_io_map(ODIN_SPMI_OBSRVR_PA, 0x10000UL);
	vm_offset_t va_chnls = ml_io_map(ODIN_SPMI_CHNLS_PA,  0x200000UL);
	if (!va_core || !va_cnfg || !va_obs) {
		printf("ODIN_KEYS: ml_io_map failed\n");
		return;
	}
	g_spmi.core  = (volatile uint32_t *)va_core;
	g_spmi.cnfg  = (volatile uint32_t *)va_cnfg;
	g_spmi.obs   = (volatile uint32_t *)va_obs;
	g_spmi.chnls = (volatile uint32_t *)va_chnls;
	g_spmi.ee    = 0;

	int rc = zk_open(&g_spmi, &g_keys);
	if (rc != 0) {
		printf("ODIN_KEYS: zk_open failed rc=%d ver=0x%x\n", rc, g_spmi.core[0]);
		return;
	}
	g_keys_ready = true;
	printf("ODIN_KEYS: ready ver=0x%x pon_apid=%d volup_apid=%d\n",
	       g_spmi.core[0], g_keys.pon, g_keys.gpio);

	uint8_t prev_raw = 0;
	uint8_t stable = 0;
	unsigned fails = 0;

	for (;;) {
		uint8_t sample = 0;
		if (zk_sample(&g_spmi, &g_keys, &sample) != 0) {
			if (++fails == 50) {
				printf("ODIN_KEYS: 50 consecutive sample failures\n");
			}
			IOSleep(50);
			continue;
		}
		fails = 0;
		g_keys_polls++;
		if (sample == prev_raw && sample != stable) {
			uint8_t diff = (uint8_t)(sample ^ stable);
			stable = sample;
			g_keys_last = stable;
			if (diff & ZK_KEY_POWER) {
				int down = (stable & ZK_KEY_POWER) ? 1 : 0;
				printf("ODIN_KEYS: POWER %s\n", down ? "DOWN" : "UP");
				sweet_hid_key(0, down);
				g_keys_events++;
			}
			if (diff & ZK_KEY_VOLUP) {
				int down = (stable & ZK_KEY_VOLUP) ? 1 : 0;
				printf("ODIN_KEYS: VOLUP %s\n", down ? "DOWN" : "UP");
				sweet_hid_key(1, down);
				g_keys_events++;
			}
			if (diff & ZK_KEY_VOLDOWN) {
				int down = (stable & ZK_KEY_VOLDOWN) ? 1 : 0;
				printf("ODIN_KEYS: VOLDOWN %s\n", down ? "DOWN" : "UP");
				sweet_hid_key(2, down);
				g_keys_events++;
			}
		}
		prev_raw = sample;
		if ((g_keys_polls % 150u) == 0u && g_keys_polls <= 1500u) {
			extern volatile uint32_t polaris_smp_ncpus;
			extern volatile uint32_t polaris_smp_online_mask;
			extern volatile uint32_t polaris_timer_cnt[8];
			extern volatile uint32_t polaris_ipi_cnt[8];
			extern volatile uint32_t polaris_fb_first_swap_done;
			if (polaris_smp_ncpus > 1u && !polaris_fb_first_swap_done) {
				printf("POLARIS_SMP_TICK: n=%u on=0x%x t=[%u,%u,%u,%u,%u,%u,%u,%u] ipi=[%u,%u,%u,%u,%u,%u,%u,%u]\n",
				       polaris_smp_ncpus, polaris_smp_online_mask,
				       polaris_timer_cnt[0], polaris_timer_cnt[1], polaris_timer_cnt[2], polaris_timer_cnt[3],
				       polaris_timer_cnt[4], polaris_timer_cnt[5], polaris_timer_cnt[6], polaris_timer_cnt[7],
				       polaris_ipi_cnt[0], polaris_ipi_cnt[1], polaris_ipi_cnt[2], polaris_ipi_cnt[3],
				       polaris_ipi_cnt[4], polaris_ipi_cnt[5], polaris_ipi_cnt[6], polaris_ipi_cnt[7]);
			}
		}
		IOSleep(20);
	}
}

void
odin_keys_runtime_start(void)
{
	if (g_keys_started) return;
	g_keys_started = true;
	void *th = NULL;
	if (kernel_thread_start(odin_keys_thread, NULL, &th) == 0 && th) {
		thread_deallocate(th);
	}
}

/* ======================== 2. MIX 4 Touch (STMicro FTS over SE11 SPI) ======================== */
static bool g_touch_started = false;
static volatile int g_touch_state_code = 0;
static volatile uint32_t g_touch_polls = 0;
static volatile uint32_t g_touch_points = 0;
static volatile uint32_t g_touch_irq_low = 0;
static volatile uint8_t  g_touch_chip0 = 0;
static volatile uint8_t  g_touch_chip1 = 0;
static volatile bool     g_touch_gpio_cs = false;
static const char *      g_touch_fail_msg = "init";

static volatile uint32_t *g_gcc_base = NULL;
static volatile uint32_t *g_tlmm_pins = NULL;

static uint32_t
ts_gcc_rd(void *ctx, uint32_t off)
{
	volatile uint32_t *b = (volatile uint32_t *)ctx;
	return b[off / 4u];
}

static void
ts_gcc_wr(void *ctx, uint32_t off, uint32_t val)
{
	volatile uint32_t *b = (volatile uint32_t *)ctx;
	b[off / 4u] = val;
	__asm__ volatile("dsb sy" ::: "memory");
}

static void
ts_delay_us(void *ctx, unsigned us)
{
	(void)ctx;
	if (us >= 2000u) {
		IOSleep((us + 999u) / 1000u);
	} else if (us > 0u) {
		IODelay(us);
	}
}

static void
ts_delay_ms(void *ctx, unsigned ms)
{
	(void)ctx;
	if (ms > 0u) IOSleep(ms);
}

static void
ts_tlmm_write_pin(unsigned gpio, unsigned mux, unsigned bias, uint32_t ma, bool oe, bool out_hi)
{
	if (!g_tlmm_pins || gpio >= TB_TLMM_NGPINS) return;
	uint32_t base_w = (gpio * TB_PIN_REG_SIZE) / 4u;
	uint32_t ctl = tb_ctl_value(mux, bias, ma, oe ? 1 : 0);
	if (ctl == 0xFFFFFFFFu) return;
	if (oe) {
		g_tlmm_pins[base_w + TB_PIN_IO_OFF / 4u] = out_hi ? (1u << TB_IO_OUT_SHIFT) : 0u;
	}
	g_tlmm_pins[base_w + TB_PIN_CTL_OFF / 4u] = ctl;
	__asm__ volatile("dsb sy" ::: "memory");
}

static inline void
ts_tlmm_set_out(unsigned gpio, bool high)
{
	if (!g_tlmm_pins || gpio >= TB_TLMM_NGPINS) return;
	uint32_t base_w = (gpio * TB_PIN_REG_SIZE) / 4u;
	g_tlmm_pins[base_w + TB_PIN_IO_OFF / 4u] = high ? (1u << TB_IO_OUT_SHIFT) : 0u;
	__asm__ volatile("dsb sy" ::: "memory");
}

static inline uint32_t
ts_tlmm_read_in(unsigned gpio)
{
	if (!g_tlmm_pins || gpio >= TB_TLMM_NGPINS) return 1u;
	uint32_t base_w = (gpio * TB_PIN_REG_SIZE) / 4u;
	return (g_tlmm_pins[base_w + TB_PIN_IO_OFF / 4u] >> TB_IO_IN_SHIFT) & 1u;
}

static int
ts_fts_xfer(void *ctx, const uint8_t *tx, uint8_t *rx, size_t len, int keep_cs)
{
	struct odin_ts_bus *bus = (struct odin_ts_bus *)ctx;
	if (g_touch_gpio_cs) {
		ts_tlmm_set_out(TB_GPIO_SPI_CS, false);
		IODelay(2);
		int rc = geni_spi_transfer(&bus->spi, tx, rx, len, 0);
		if (!keep_cs) {
			IODelay(2);
			ts_tlmm_set_out(TB_GPIO_SPI_CS, true);
		}
		return rc;
	}
	return geni_spi_transfer(&bus->spi, tx, rx, len, keep_cs);
}

static void
ts_reset_pulse(void *ctx)
{
	(void)ctx;
	ts_tlmm_write_pin(TB_GPIO_RESET, TB_FUNC_GPIO_MUX, TB_TS_BIAS_ACTIVE, TB_TS_DRIVE_ACTIVE_MA, true, false);
	IOSleep(10);
	ts_tlmm_write_pin(TB_GPIO_RESET, TB_FUNC_GPIO_MUX, TB_TS_BIAS_ACTIVE, TB_TS_DRIVE_ACTIVE_MA, true, true);
	IOSleep(30);
}

static void
odin_touch_thread(void *arg, int wr)
{
	(void)arg;
	(void)wr;

	/* Let SweetHID + early boot finish registering before SPI probing */
	IOSleep(1500);

	vm_offset_t va_gcc  = ml_io_map((vm_offset_t)OG_GCC_BASE, 0x60000UL);
	vm_offset_t va_tlmm = ml_io_map((vm_offset_t)(TB_TLMM_BASE + TB_PIN_REG_BASE), 0x100000UL);
	vm_offset_t va_se   = ml_io_map((vm_offset_t)TB_SE_BASE, (vm_size_t)TB_SE_SIZE);
	vm_offset_t va_wrap = ml_io_map((vm_offset_t)TB_WRAPPER_BASE, (vm_size_t)TB_WRAPPER_SIZE);

	if (!va_gcc || !va_tlmm || !va_se || !va_wrap) {
		printf("ODIN_TOUCH: ml_io_map failed\n");
		g_touch_state_code = -1;
		g_touch_fail_msg = "ml_io_map";
		return;
	}
	g_gcc_base  = (volatile uint32_t *)va_gcc;
	g_tlmm_pins = (volatile uint32_t *)va_tlmm;

	/* 1. Enable Wrapper 1 + SE11 clocks via OdinClocks */
	struct og_io gcc_io = {
		.ctx = (void *)g_gcc_base,
		.rd = ts_gcc_rd,
		.wr = ts_gcc_wr,
		.delay_us = ts_delay_us,
	};
	uint32_t se_clk_hz = 7372800u;
	int rc_clk = og_se11_enable(&gcc_io, TB_DEV_SPI_HZ, 0);
	if (rc_clk != OG_OK) {
		printf("ODIN_TOUCH: og_se11_enable(7MHz) rc=%d, trying XO 19.2MHz fallback\n", rc_clk);
		uint32_t vote = g_gcc_base[OG_VOTE_52008 / 4u];
		vote |= (1u << OG_QUP1_CORE_2X_VOTE_BIT)
		      | (1u << OG_QUP1_CORE_VOTE_BIT)
		      | (1u << OG_M_AHB_VOTE_BIT)
		      | (1u << OG_S_AHB_VOTE_BIT)
		      | (1u << OG_SE11_VOTE_BIT);
		g_gcc_base[OG_VOTE_52008 / 4u] = vote;
		__asm__ volatile("dsb sy" ::: "memory");
		IODelay(200);
		const struct og_rate *xo = NULL;
		if (og_rate_lookup(og_ser_rates, sizeof(og_ser_rates) / sizeof(og_ser_rates[0]), OG_RATE_XO_HZ, &xo) == OG_OK) {
			(void)og_rcg_set_rate(&gcc_io, OG_SE11_RCG, xo, 1);
		}
		se_clk_hz = OG_RATE_XO_HZ;
		IODelay(200);
	}
	uint32_t s3_cfg = g_gcc_base[OG_SE11_CFG / 4u];
	if (s3_cfg & OG_BRANCH_CLK_OFF) {
		printf("ODIN_TOUCH: SE11 clock still halted (s3=0x%x vote=0x%x rc_clk=%d)\n",
		       s3_cfg, g_gcc_base[OG_VOTE_52008 / 4u], rc_clk);
		g_touch_state_code = -2;
		g_touch_fail_msg = "se11_clk_off";
		return;
	}

	/* 2. Power VDD (PM8350C L2C = 1.8V via RPMh VRM) + AVDD (GPIO 132 = 3.0V) + SPI11 pins + IRQ */
	uint32_t irq_pre = ts_tlmm_read_in(TB_GPIO_IRQ);
	int rc_vdd = sweet_rpmh_vreg_enable("ldoc2", 1800);
	IOSleep(15);
	ts_tlmm_write_pin(TB_AVDD_GPIO, TB_FUNC_GPIO_MUX, TB_TS_BIAS_ACTIVE, TB_TS_DRIVE_ACTIVE_MA, true, true);
	IOSleep(15);
	ts_tlmm_write_pin(TB_GPIO_SPI_A, TB_FUNC_QUP11_MUX, TB_SPI_BIAS_ODIN, TB_SPI_DRIVE_MA, false, false);
	ts_tlmm_write_pin(TB_GPIO_SPI_B, TB_FUNC_QUP11_MUX, TB_SPI_BIAS_ODIN, TB_SPI_DRIVE_MA, false, false);
	ts_tlmm_write_pin(TB_GPIO_SPI_C, TB_FUNC_QUP11_MUX, TB_SPI_BIAS_ODIN, TB_SPI_DRIVE_MA, false, false);
	ts_tlmm_write_pin(TB_GPIO_SPI_CS, TB_FUNC_QUP11_MUX, TB_SPI_BIAS_ODIN, TB_SPI_DRIVE_MA, false, false);
	ts_tlmm_write_pin(TB_GPIO_IRQ, TB_FUNC_GPIO_MUX, TB_TS_BIAS_ACTIVE, TB_TS_DRIVE_ACTIVE_MA, false, false);
	printf("ODIN_TOUCH: L2C(1800mV) rc=%d irq_pre=%u irq_post=%u\n",
	       rc_vdd, irq_pre, ts_tlmm_read_in(TB_GPIO_IRQ));

	/* 3. Prepare GENI SPI SE11 */
	static struct odin_ts_bus ts_bus;
	struct odin_ts_io ts_io = {
		.se_ctx = (void *)va_se,
		.wrapper_ctx = (void *)va_wrap,
		.delay_ctx = NULL,
		.delay_us = ts_delay_us,
	};
	int rc_prep = odin_ts_prepare(&ts_bus, &ts_io);
	int rc_info = (rc_prep == 0) ? odin_ts_read_info(&ts_bus) : rc_prep;
	int rc_cfg  = (rc_info == 0) ? odin_ts_configure(&ts_bus, se_clk_hz) : rc_info;
	if (rc_cfg != 0) {
		printf("ODIN_TOUCH: SE11 init failed prep=%d info=%d cfg=%d (proto=%u fifo=%d se_hz=%u)\n",
		       rc_prep, rc_info, rc_cfg, ts_bus.spi.info.protocol, ts_bus.fifo_mode, se_clk_hz);
		g_touch_state_code = -3;
		g_touch_fail_msg = "se11_init";
		return;
	}

	static struct fts_bus fts_bus;
	fts_bus.ctx      = &ts_bus;
	fts_bus.xfer     = ts_fts_xfer;
	fts_bus.delay_us = ts_delay_us;
	fts_bus.delay_ms = ts_delay_ms;

	/* 4. Bring up STMicro FTS: try HW CS first, fall back to GPIO51 CS if bringup fails */
	static struct otp_state otp;
	memset(&otp, 0, sizeof(otp));
	otp.io.bus         = &fts_bus;
	otp.io.reset_ctx   = NULL;
	otp.io.reset_pulse = ts_reset_pulse;
	otp.io.irq_disable = NULL;
	otp.type_mask      = OTR_TYPE_DEFAULT;
	otr_init(&otp.report);

	g_touch_gpio_cs = false;
	int rc_up = otp_bringup(&otp);
	if (rc_up != OTP_OK) {
		printf("ODIN_TOUCH: HW-CS bringup rc=%d (%s) chip=%02x:%02x, retrying with GPIO51 CS\n",
		       rc_up, otp.failure ? otp.failure : "?", otp.chip_id[0], otp.chip_id[1]);
		g_touch_gpio_cs = true;
		ts_tlmm_write_pin(TB_GPIO_SPI_CS, TB_FUNC_GPIO_MUX, TB_TS_BIAS_ACTIVE, TB_SPI_DRIVE_MA, true, true);
		IOSleep(5);
		rc_up = otp_bringup(&otp);
	}

	uint8_t id0 = otp.chip_id[0], id1 = otp.chip_id[1];
	if (id0 == 0 && id1 == 0) {
		(void)fts_read_chip_id(&fts_bus, &id0, &id1);
	}
	g_touch_chip0 = id0;
	g_touch_chip1 = id1;

	if (rc_up != OTP_OK) {
		printf("ODIN_TOUCH: bringup FAILED rc=%d (%s) chip=%02x:%02x gpio_cs=%d irq=%u\n",
		       rc_up, otp.failure ? otp.failure : "?", id0, id1,
		       g_touch_gpio_cs ? 1 : 0, ts_tlmm_read_in(TB_GPIO_IRQ));
		g_touch_state_code = rc_up;
		g_touch_fail_msg = otp.failure ? otp.failure : "bringup_fail";
		return;
	}

	int rc_start = otp_start(&otp);
	if (rc_start != OTP_OK) {
		printf("ODIN_TOUCH: otp_start failed rc=%d (%s)\n", rc_start, otp.failure ? otp.failure : "?");
		g_touch_state_code = rc_start;
		g_touch_fail_msg = otp.failure ? otp.failure : "start_fail";
		return;
	}

	g_touch_state_code = 1;
	g_touch_fail_msg = "ACTIVE";
	printf("ODIN_TOUCH: ACTIVE chip=%02x:%02x gpio_cs=%d se_hz=%u sysinfo=%u\n",
	       id0, id1, g_touch_gpio_cs ? 1 : 0, se_clk_hz, otp.sys_info_read);

	bool prev_down[OTR_MAX_CONTACTS];
	uint32_t prev_x[OTR_MAX_CONTACTS];
	uint32_t prev_y[OTR_MAX_CONTACTS];
	memset(prev_down, 0, sizeof(prev_down));
	memset(prev_x, 0, sizeof(prev_x));
	memset(prev_y, 0, sizeof(prev_y));

	/* Double-Tap-to-Wake (DT2W) state while display is blanked (polaris_fb_power_off != 0) */
	bool was_blanked = false;
	uint64_t blank_guard_until_ms = 0;
	uint64_t wake_cooldown_until_ms = 0;
	bool dt_in_tap = false;
	bool dt_invalid = false;
	uint64_t dt_down_ms = 0;
	int dt_down_x = 0, dt_down_y = 0;
	bool dt_have_tap1 = false;
	uint64_t dt_tap1_up_ms = 0;
	int dt_tap1_x = 0, dt_tap1_y = 0;
	bool dt_prev_any = false;

	unsigned idle_ticks = 0;
	for (;;) {
		bool blanked = (polaris_fb_power_off != 0u);
		uint64_t now_ms = odin_now_ms();
		if (blanked && !was_blanked) {
			/* Screen just turned off: release any active fingers and arm 350ms guard */
			for (unsigned i = 0; i < OTR_MAX_CONTACTS; i++) {
				if (prev_down[i]) {
					prev_down[i] = false;
					sweet_hid_touch((int)i, 0, (int)prev_x[i], (int)prev_y[i]);
				}
			}
			blank_guard_until_ms = now_ms + 350ULL;
			dt_in_tap = false;
			dt_invalid = false;
			dt_have_tap1 = false;
			dt_prev_any = false;
		} else if (!blanked && was_blanked) {
			/* Screen just woke up: reset DT2W state */
			dt_in_tap = false;
			dt_invalid = false;
			dt_have_tap1 = false;
			dt_prev_any = false;
		}
		was_blanked = blanked;

		uint32_t irq_in = ts_tlmm_read_in(TB_GPIO_IRQ);
		bool do_poll = (irq_in == 0u);
		if (do_poll) {
			g_touch_irq_low++;
			idle_ticks = 0;
		} else {
			if (++idle_ticks >= 3u) {
				do_poll = true;
				idle_ticks = 0;
			}
		}

		bool got_touch = false;
		if (do_poll) {
			g_touch_polls++;
			int prc = otp_poll(&otp);
			if (prc == OTP_OK) {
				got_touch = true;
				if (!blanked) {
					for (unsigned i = 0; i < OTR_MAX_CONTACTS; i++) {
						const struct otr_slot *sl = &otp.report.slots[i];
						bool d = (sl->down != 0);
						if (d != prev_down[i] || (d && (sl->x != prev_x[i] || sl->y != prev_y[i]))) {
							prev_down[i] = d;
							prev_x[i] = sl->x;
							prev_y[i] = sl->y;
							sweet_hid_touch((int)i, d ? 1 : 0, (int)sl->x, (int)sl->y);
							g_touch_points++;
						}
					}
				} else if (now_ms >= blank_guard_until_ms && now_ms >= wake_cooldown_until_ms) {
					unsigned active_cnt = 0;
					int cur_x = 0, cur_y = 0;
					for (unsigned i = 0; i < OTR_MAX_CONTACTS; i++) {
						if (otp.report.slots[i].down != 0) {
							if (active_cnt == 0u) {
								cur_x = (int)otp.report.slots[i].x;
								cur_y = (int)otp.report.slots[i].y;
							}
							active_cnt++;
						}
					}
					bool any_down = (active_cnt > 0u);
					if (any_down && !dt_prev_any) {
						if (active_cnt == 1u) {
							dt_in_tap = true;
							dt_invalid = false;
							dt_down_ms = now_ms;
							dt_down_x = cur_x;
							dt_down_y = cur_y;
						} else {
							dt_in_tap = false;
							dt_invalid = true;
							dt_have_tap1 = false;
						}
					} else if (any_down && dt_in_tap) {
						int dx = cur_x - dt_down_x; if (dx < 0) dx = -dx;
						int dy = cur_y - dt_down_y; if (dy < 0) dy = -dy;
						if (active_cnt > 1u || dx > 120 || dy > 120) {
							dt_invalid = true;
						}
					} else if (!any_down && dt_prev_any) {
						uint64_t hold_ms = (now_ms >= dt_down_ms) ? (now_ms - dt_down_ms) : 0ULL;
						if (dt_in_tap && !dt_invalid && hold_ms <= 320ULL) {
							if (dt_have_tap1) {
								uint64_t gap_ms = (dt_down_ms >= dt_tap1_up_ms) ? (dt_down_ms - dt_tap1_up_ms) : 0ULL;
								int dx = dt_down_x - dt_tap1_x; if (dx < 0) dx = -dx;
								int dy = dt_down_y - dt_tap1_y; if (dy < 0) dy = -dy;
								if (gap_ms >= 15ULL && gap_ms <= 480ULL && dx <= 220 && dy <= 220) {
									dt_have_tap1 = false;
									wake_cooldown_until_ms = now_ms + 800ULL;
									if (polaris_fb_power_off != 0u) {
										printf("ODIN_TOUCH: double-tap wake at (%d,%d) gap=%llu ms\n",
										       dt_down_x, dt_down_y, (unsigned long long)gap_ms);
										sweet_hid_key(0, 1);
										IOSleep(45);
										sweet_hid_key(0, 0);
									}
								} else {
									/* Too slow or too far: treat this tap as new Tap 1 */
									dt_tap1_up_ms = now_ms;
									dt_tap1_x = dt_down_x;
									dt_tap1_y = dt_down_y;
								}
							} else {
								dt_have_tap1 = true;
								dt_tap1_up_ms = now_ms;
								dt_tap1_x = dt_down_x;
								dt_tap1_y = dt_down_y;
							}
						} else {
							dt_have_tap1 = false;
						}
						dt_in_tap = false;
						dt_invalid = false;
					}
					dt_prev_any = any_down;
				}
			} else if (prc == OTP_ERR_REINIT) {
				printf("ODIN_TOUCH: IC self-reset, re-bringing up...\n");
				for (unsigned i = 0; i < OTR_MAX_CONTACTS; i++) {
					if (prev_down[i]) {
						prev_down[i] = false;
						sweet_hid_touch((int)i, 0, (int)prev_x[i], (int)prev_y[i]);
					}
				}
				dt_in_tap = false;
				dt_have_tap1 = false;
				dt_prev_any = false;
				otr_init(&otp.report);
				if (otp_bringup(&otp) == OTP_OK) {
					(void)otp_start(&otp);
				}
			}
		}
		IOSleep(blanked ? 12u : (got_touch ? 4u : 8u));
	}
}

void
odin_touch_runtime_start(void)
{
	if (g_touch_started) return;
	g_touch_started = true;
	void *th = NULL;
	if (kernel_thread_start(odin_touch_thread, NULL, &th) == 0 && th) {
		thread_deallocate(th);
	}
}

void
odin_input_dump_status(void)
{
	printf("ODIN_INPUT: keys(ready=%d polls=%u ev=%u mask=0x%x) touch(state=%d msg=%s chip=%02x:%02x gcs=%d polls=%u irq0=%u pts=%u irq_now=%u)\n",
	       g_keys_ready ? 1 : 0, (unsigned)g_keys_polls, (unsigned)g_keys_events, (unsigned)g_keys_last,
	       (int)g_touch_state_code, g_touch_fail_msg ? g_touch_fail_msg : "?",
	       (unsigned)g_touch_chip0, (unsigned)g_touch_chip1, g_touch_gpio_cs ? 1 : 0,
	       (unsigned)g_touch_polls, (unsigned)g_touch_irq_low, (unsigned)g_touch_points,
	       (unsigned)ts_tlmm_read_in(TB_GPIO_IRQ));
}
