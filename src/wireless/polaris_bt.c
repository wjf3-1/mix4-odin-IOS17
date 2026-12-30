/*
 * polaris_bt.c -- Xiaomi MIX 2S (polaris / SDM845) WCN3990 (Cherokee) Bluetooth Driver
 *
 * Stage 1 (verified on Polaris):
 *   - GENI UART QUPv3_0 SE6 @ 0x00898000 (Wrapper 0x008c0000, qup=0x10010000, os=32)
 *   - TLMM EAST (0x03500000): GPIO 45 (CTS), 46 (RTS), 47 (TX), 48 (RX), func=1, 2mA
 *   - GCC (0x00100000): vote 0x5200c bits 6|7|16, RCG 0x17754 (7.3728 MHz / 102.4 MHz)
 *   - WCN3990 v2.1 (soc=0x40010214, rom=0x0201 -> CRBTFW21.TLV + CRNV21.BIN)
 *   - Zero RPMh shared-rail writes (Wi-Fi rails untouched)
 *
 * Stage 2/3 (iOS 26.5 bluetoothd integration):
 *   - IOKit "bluetooth" nub (RedwoodBT.cpp) with non-zero local-mac-address
 *   - Skywalk kpipe nexus (hakios_dada_btsk.c) + PF_SYSTEM kctl com.apple.uart.sk.bluetooth
 *   - /dev/uart.bluetooth cdev node
 *   - H4 TX dispatcher with Broadcom/Apple OGF 0x3f + 7-opcode VSC shim
 *   - Background RX pump thread + 32 KiB H4 ring + 0x1002 octet 18 |= 0x0c patch
 */

#if defined(ARM64_BOARD_CONFIG_BCM2837)

#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <miscfs/devfs/devfs.h>
#include <sys/conf.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/kauth.h>
#include <sys/kern_control.h>
#include <sys/kpi_mbuf.h>
#include <sys/proc.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <sys/ttycom.h>
#include <sys/uio.h>
#include <sys/vnode.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void RedwoodBTStart(const char *bsdname, const uint8_t *address);
extern void RedwoodBTSetAddress(const uint8_t *address);
extern void hakios_btsk_start(void);
extern bool hakios_btsk_uuid(uint8_t uuid[16]);
extern void hakios_btsk_kick(void);
extern bool hakios_btsk_is_up(void);

bool redwood_bt_sk_active(void);
void redwood_bt_sk_put(const uint8_t *p, uint32_t n);
uint32_t redwood_bt_sk_take(uint8_t *p, uint32_t most);
void polaris_bt_plumbing_init(void);

extern int odin_rpmh_qca6490_power(bool with_pcie);
extern char odin_rpmh_diag[96];

/* ---- Hardware addresses (SM8350 Odin / MIX 4, QUPv3 Wrap2 SE2 = qup18, QCA6490) ---- */
#define POLARIS_GCC_PA              0x00100000UL
#define POLARIS_GCC_SIZE            0x00090000UL
#define GCC_QUP0_VOTE_OFF           0x00052010UL
#define GCC_QUP0_VOTE_BITS          ((1u << 0) | (1u << 1) | (1u << 2) | (1u << 3) | (1u << 8))
#define GCC_QUP0_M_AHB_CBCR         0x0001e004UL
#define GCC_QUP0_S_AHB_CBCR         0x0001e008UL
#define GCC_QUP0_S6_CBCR            0x0001e4ccUL
#define GCC_QUP2_CORE_CBCR          0x00023270UL
#define GCC_QUP2_CORE_2X_CBCR       0x00023278UL
#define GCC_QUP0_S6_RCG             0x0001e4d0UL

#define POLARIS_TLMM_PA             0x0f100000UL
#define POLARIS_TLMM_SIZE           0x00100000UL
#define ODIN_BT_GPIO_EN             65u
#define ODIN_BT_GPIO_CTS            68u
#define ODIN_BT_GPIO_RTS            69u
#define ODIN_BT_GPIO_TX             70u
#define ODIN_BT_GPIO_RX             71u
#define ODIN_BT_GPIO_SW_CTRL        153u
#define POLARIS_SE6_PA              0x00890000UL
#define POLARIS_SE6_SIZE            0x00004000UL
#define POLARIS_QUP0_WRAP_PA        0x008c0000UL
#define POLARIS_QUP0_WRAP_SIZE      0x00002000UL

/* ---- GENI UART registers ---- */
#define SE_GENI_FORCE_DEFAULT       0x020UL
#define SE_GENI_OUTPUT_CTRL         0x024UL
#define SE_GENI_CGC_CTRL            0x028UL
#define SE_GENI_STATUS              0x040UL
#define SE_GENI_M_CLK_CFG           0x048UL
#define SE_GENI_S_CLK_CFG           0x04cUL
#define SE_GENI_FIFO_DISABLE        0x064UL
#define SE_GENI_FW_REVISION_RO      0x068UL
#define SE_GENI_CLK_SEL             0x07cUL
#define SE_UART_LOOPBACK_CFG        0x22cUL
#define SE_GENI_BYTE_GRAN           0x254UL
#define SE_GENI_DMA_MODE_EN         0x258UL
#define SE_UART_TX_TRANS_CFG        0x25cUL
#define SE_GENI_TX_PACKING_CFG0     0x260UL
#define SE_GENI_TX_PACKING_CFG1     0x264UL
#define SE_UART_TX_WORD_LEN         0x268UL
#define SE_UART_TX_STOP_BIT_LEN     0x26cUL
#define SE_UART_TX_TRANS_LEN        0x270UL
#define SE_UART_RX_TRANS_CFG        0x280UL
#define SE_GENI_RX_PACKING_CFG0     0x284UL
#define SE_GENI_RX_PACKING_CFG1     0x288UL
#define SE_UART_RX_WORD_LEN         0x28cUL
#define SE_UART_RX_STALE_CNT        0x294UL
#define SE_UART_TX_PARITY_CFG       0x2a4UL
#define SE_UART_RX_PARITY_CFG       0x2a8UL
#define SE_UART_MANUAL_RFR          0x2acUL
#define SE_GENI_M_CMD0              0x600UL
#define SE_GENI_M_CMD_CTRL          0x604UL
#define SE_GENI_M_IRQ_STATUS        0x610UL
#define SE_GENI_M_IRQ_EN            0x614UL
#define SE_GENI_M_IRQ_CLEAR         0x618UL
#define SE_GENI_S_CMD0              0x630UL
#define SE_GENI_S_CMD_CTRL          0x634UL
#define SE_GENI_S_IRQ_STATUS        0x640UL
#define SE_GENI_S_IRQ_EN            0x644UL
#define SE_GENI_S_IRQ_CLEAR         0x648UL
#define SE_GENI_TX_FIFO             0x700UL
#define SE_GENI_RX_FIFO             0x780UL
#define SE_GENI_TX_FIFO_STATUS      0x800UL
#define SE_GENI_RX_FIFO_STATUS      0x804UL
#define SE_GENI_RX_WATERMARK        0x810UL
#define SE_GENI_RX_RFR_WM           0x814UL
#define SE_GSI_EVENT_EN             0xe18UL
#define SE_IRQ_EN                   0xe1cUL
#define SE_HW_PARAM_0               0xe24UL
#define SE_HW_PARAM_1               0xe28UL
#define SE_DMA_GENERAL_CFG          0xe30UL

#define GENI_M_CMD_ACTIVE           (1u << 0)
#define GENI_S_CMD_ACTIVE           (1u << 12)
#define GENI_CMD_CANCEL             (1u << 2)
#define GENI_CMD_ABORT              (1u << 1)
#define GENI_IRQ_CMD_DONE           (1u << 0)
#define GENI_IRQ_CMD_CANCEL         (1u << 2)
#define GENI_IRQ_CMD_ABORT          (1u << 5)

#define UART_CTS_MASK               (1u << 1)
#define UART_MANUAL_RFR_EN          (1u << 31)
#define UART_RFR_NOT_READY          (1u << 1)
#define UART_PARAM_RFR_OPEN         (1u << 7)
#define UART_START_TX_CMD           (1u << 27)
#define UART_START_READ_CMD         (1u << 27)

#define QCA_MAX_TLV_SEG             245u
#define QCA_SKIP_EVT_NONE           0x00u
#define QCA_SKIP_EVT_VSE            0x01u

/* ---- H4 ring & locks ---- */
#define BT_H4_RING_CAP              32768u
#define BT_H4_MAX_FRAME             2060u

static LCK_GRP_DECLARE(g_bt_lck_grp, "polaris_bt");
static LCK_MTX_DECLARE(g_bt_hw_lock, &g_bt_lck_grp);
static LCK_MTX_DECLARE(g_h4_lock, &g_bt_lck_grp);

static inline uint32_t bt_rd32(vm_offset_t a) { return *(volatile uint32_t *)a; }
static inline void bt_wr32(vm_offset_t a, uint32_t v) { *(volatile uint32_t *)a = v; __asm__ volatile("dsb sy" ::: "memory"); }
static inline void bt_sleep_ms(uint32_t ms) { delay((int)(ms * 1000u)); }
static inline void bt_sleep_us(uint32_t us) { delay((int)us); }
static uint16_t bt_le16(const uint8_t *p) { return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8)); }
static uint32_t bt_le32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }

static const uint8_t g_default_bd_display[6] = { 0x50, 0x83, 0x50, 0x64, 0x90, 0x01 };

static vm_offset_t g_gcc_va = 0;
static vm_offset_t g_tlmm_va = 0;
static vm_offset_t g_se6_va = 0;
static vm_offset_t g_wrap_va = 0;
static volatile uint32_t g_bt_busy = 0;
static volatile uint32_t g_bt_serving = 0;
static volatile uint32_t g_bt_kctl_up = 0;
static volatile uint32_t g_bt_pump_running = 0;
static bool g_plumbing_done = false;
static kern_ctl_ref g_bt_kctl_ref = NULL;
static uint32_t g_bt_kctl_unit = 0;
static int g_bt_cdev_major = -1;

/* Stage 1/2 RX scratch buffer */
static uint8_t  g_rx_buf[2048];
static uint32_t g_rx_len = 0;

/* Stage 3 H4 RX ring + frame assembler */
static uint8_t  g_h4_ring[BT_H4_RING_CAP];
static uint32_t g_h4_in = 0;
static uint32_t g_h4_out = 0;
static uint8_t  g_rx_frame[BT_H4_MAX_FRAME];
static uint32_t g_rx_frame_len = 0;
static uint32_t g_rx_frame_want = 0;
static volatile bool g_ibs_need_ack = false;
static volatile bool g_ibs_got_ack = false;
static volatile bool g_ibs_peer_asleep = false;

/* Stage 3 H4 TX command reassembler (for split HCI CMD writes) */
static uint8_t  g_tx_cmd[264];
static uint32_t g_tx_cmd_len = 0;
static uint32_t g_tx_cmd_want = 0;

/* Saved termios for kctl TIOCGETA/TIOCSETA */
struct bt_termios64 {
	uint64_t c_iflag, c_oflag, c_cflag, c_lflag;
	uint8_t  c_cc[20];
	uint32_t _pad;
	uint64_t c_ispeed, c_ospeed;
};
static struct bt_termios64 g_bt_termios;
static bool g_bt_termios_set = false;

static struct {
	char     state[24];
	int      err;
	uint32_t qup_ver;
	uint32_t se_fw;
	uint32_t se_proto;
	uint32_t tx_depth;
	uint32_t rx_depth;
	uint32_t oversamp;
	uint32_t baud;
	uint32_t product_id;
	uint32_t soc_id;
	uint16_t patch_ver;
	uint16_t rom_ver;
	uint8_t  rom_byte;
	uint16_t board_id;
	uint32_t sw_ctrl;
	char     fw_file[32];
	uint32_t fw_segs;
	char     nvm_file[32];
	uint32_t nvm_segs;
	uint8_t  hci_ver;
	uint16_t hci_rev;
	uint8_t  lmp_ver;
	uint16_t mfg;
	uint16_t lmp_sub;
	uint8_t  bd_addr[6]; /* wire/LSB order */
	uint32_t tx_bytes;
	uint32_t rx_bytes;
	uint32_t s3_kctl_conns;
	uint32_t s3_sk_tx;
	uint32_t s3_sk_rx;
	uint32_t s3_kctl_rx;
	uint32_t s3_vsc_fake;
	uint32_t s3_h4_drop;
	uint32_t s3_1002_patch;
	uint32_t s3_rx_ovf;
	uint32_t s3_h4_ok;
	uint32_t s3_ff_drop;
	uint32_t s3_inq_tx;
	uint32_t s3_inq_rx;
	uint32_t s3_inq_ic;
	uint32_t s3_lsc_tx;
	uint32_t s3_vsc_scan;
	uint32_t s3_adv_rx;
	uint32_t vsc_log[12]; /* rolling last VSCs: (op<<16)|(p0<<8)|p1 */
	uint32_t vsc_log_n;
	uint16_t tx_log[10];  /* rolling last std HCI opcodes */
	uint32_t tx_log_n;
	uint32_t err_log[8];  /* unique (op<<8)|status */
	uint32_t err_log_n;
	uint8_t  dbg_tx[16];
	uint32_t dbg_tx_n;
	uint8_t  dbg_rx[24];
	uint32_t dbg_rx_n;
	char     last_msg[128];
} g_st = { .state = "idle" };

static void bt_set_msg(const char *fmt, ...) __printflike(1, 2);
static void
bt_set_msg(const char *fmt, ...)
{
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(g_st.last_msg, sizeof(g_st.last_msg), fmt, ap);
	va_end(ap);
	printf("polaris_bt: %s\n", g_st.last_msg);
}

/* ---- H4 Ring helpers (caller holds g_h4_lock) ---- */
static void
h4_ring_push_locked(const uint8_t *data, uint32_t len)
{
	uint32_t used = g_h4_in - g_h4_out;
	if (len == 0 || (BT_H4_RING_CAP - used) < len) {
		g_st.s3_h4_drop += len;
		return;
	}
	uint32_t pos = g_h4_in & (BT_H4_RING_CAP - 1u);
	uint32_t first = BT_H4_RING_CAP - pos;
	if (first >= len) {
		memcpy(g_h4_ring + pos, data, len);
	} else {
		memcpy(g_h4_ring + pos, data, first);
		memcpy(g_h4_ring, data + first, len - first);
	}
	g_h4_in += len;
}

static inline uint8_t
h4_ring_peek_locked(uint32_t off)
{
	return g_h4_ring[(g_h4_out + off) & (BT_H4_RING_CAP - 1u)];
}

static uint32_t
h4_ring_take_locked(uint8_t *dst, uint32_t most)
{
	uint32_t used = g_h4_in - g_h4_out;
	if (used == 0 || most == 0) return 0;
	/* Compute exact length of one or more complete H4 frames fitting in most */
	uint32_t take = 0;
	while (take < used) {
		uint8_t t = h4_ring_peek_locked(take);
		uint32_t flen = 0;
		if (t == 0x04u && (used - take) >= 3u) {
			flen = 3u + (uint32_t)h4_ring_peek_locked(take + 2u);
		} else if (t == 0x03u && (used - take) >= 4u) {
			flen = 4u + (uint32_t)h4_ring_peek_locked(take + 3u);
		} else if ((t == 0x02u || t == 0x05u) && (used - take) >= 5u) {
			uint32_t plen = (uint32_t)h4_ring_peek_locked(take + 3u) |
			                ((uint32_t)h4_ring_peek_locked(take + 4u) << 8);
			if (t == 0x05u) plen &= 0x3fffu;
			flen = 5u + plen;
		} else {
			break;
		}
		if (flen == 0 || (used - take) < flen) break;
		if (take + flen > most) {
			if (take == 0) take = most; /* oversize single frame fallback */
			break;
		}
		take += flen;
		break; /* One complete H4 frame per Skywalk slot for cleanest bluetoothd parsing */
	}
	if (take == 0) take = used < most ? used : most;
	uint32_t pos = g_h4_out & (BT_H4_RING_CAP - 1u);
	uint32_t first = BT_H4_RING_CAP - pos;
	if (first >= take) {
		memcpy(dst, g_h4_ring + pos, take);
	} else {
		memcpy(dst, g_h4_ring + pos, first);
		memcpy(dst + first, g_h4_ring, take - first);
	}
	g_h4_out += take;
	return take;
}

/* ErhaiBtHciShim-style BLE/SRS scan translation & HCI sanitization state */
static bool     g_bt_has_rand_addr;
static bool     g_bt_has_le_feat;
static uint8_t  g_bt_le_feat[8];
static bool     g_bt_le_scan_active;
static bool     g_bt_ext_mode;       /* true once any BT 5.0 Extended Adv/Scan cmd (0x2035..0x2046) sent */
static uint8_t  g_scan_trans;        /* 0=Idle, 1=WaitDis, 2=WaitParams, 3=WaitFinalEn, 4=WaitParamsOnly */
static uint16_t g_scan_reply_op;
static uint8_t  g_scan_reply_sub2;
static uint8_t  g_scan_target_en;
static uint8_t  g_scan_target_fdup;
static uint8_t  g_scan_params_cmd[12];
static uint8_t  g_scan_synth_cmd[16];
static uint32_t g_scan_synth_len;

static void
bt_log_vsc(uint16_t op, uint8_t p0, uint8_t p1)
{
	uint32_t key = ((uint32_t)op << 16) | ((uint32_t)p0 << 8) | (uint32_t)p1;
	/* Rolling recent unique window so Settings-time VSCs are always visible */
	uint32_t n = g_st.vsc_log_n < 12u ? g_st.vsc_log_n : 12u;
	if (n > 0u && g_st.vsc_log[n - 1u] == key) return;
	if (g_st.vsc_log_n < 12u) {
		g_st.vsc_log[g_st.vsc_log_n++] = key;
	} else {
		memmove(g_st.vsc_log, g_st.vsc_log + 1, 11u * sizeof(uint32_t));
		g_st.vsc_log[11] = key;
	}
}

static void
bt_log_tx(uint16_t op)
{
	uint32_t n = g_st.tx_log_n < 10u ? g_st.tx_log_n : 10u;
	if (n > 0u && g_st.tx_log[n - 1u] == op) return;
	if (g_st.tx_log_n < 10u) {
		g_st.tx_log[g_st.tx_log_n++] = op;
	} else {
		memmove(g_st.tx_log, g_st.tx_log + 1, 9u * sizeof(uint16_t));
		g_st.tx_log[9] = op;
	}
}

static void
bt_log_err(uint16_t op, uint8_t st)
{
	uint32_t key = ((uint32_t)op << 8) | (uint32_t)st;
	for (uint32_t i = 0; i < g_st.err_log_n && i < 8u; i++) {
		if (g_st.err_log[i] == key) return;
	}
	if (g_st.err_log_n < 8u) g_st.err_log[g_st.err_log_n++] = key;
}

static void
bt_build_ext_scan_enable(uint8_t out[10], uint8_t enable, uint8_t fdup)
{
	out[0] = 0x01u; out[1] = 0x42u; out[2] = 0x20u; out[3] = 0x06u;
	out[4] = enable ? 0x01u : 0x00u;
	out[5] = enable ? (fdup > 2u ? 1u : fdup) : 0x00u;
	out[6] = 0x00u; out[7] = 0x00u; out[8] = 0x00u; out[9] = 0x00u;
}

static void
bt_shim_reset_state(void)
{
	g_bt_has_rand_addr = false;
	g_bt_has_le_feat = false;
	memset(g_bt_le_feat, 0, sizeof(g_bt_le_feat));
	g_bt_le_scan_active = false;
	g_bt_ext_mode = false;
	g_scan_trans = 0;
	g_scan_synth_len = 0;
}

static void
h4_ring_reset_locked(void)
{
	g_h4_in = 0;
	g_h4_out = 0;
	g_rx_frame_len = 0;
	g_rx_frame_want = 0;
	g_tx_cmd_len = 0;
	g_tx_cmd_want = 0;
	g_scan_trans = 0;
	g_scan_synth_len = 0;
}

/* Feed one RX byte into H4 frame assembler (caller holds g_h4_lock). Returns true if complete frame pushed. */
static bool
h4_rx_feed_locked(uint8_t b)
{
	if (g_rx_frame_len == 0) {
		/* Handle Qualcomm HCI-IBS in-band sleep bytes (0xFE=SLEEP, 0xFD=WAKE_IND, 0xFC=WAKE_ACK) */
		if (b == 0xfdu) {
			g_ibs_peer_asleep = false;
			g_ibs_need_ack = true;
			return false;
		} else if (b == 0xfcu) {
			g_ibs_peer_asleep = false;
			g_ibs_got_ack = true;
			return false;
		} else if (b == 0xfeu) {
			g_ibs_peer_asleep = true;
			return false;
		}
		if (b != 0x04u && b != 0x02u && b != 0x03u && b != 0x05u) {
			return false;
		}
		g_rx_frame[0] = b;
		g_rx_frame_len = 1u;
		g_rx_frame_want = (b == 0x04u) ? 3u : (b == 0x03u ? 4u : 5u);
		return false;
	}
	if (g_rx_frame_len < BT_H4_MAX_FRAME) {
		g_rx_frame[g_rx_frame_len++] = b;
	} else {
		g_rx_frame_len = 0;
		g_rx_frame_want = 0;
		return false;
	}
	/* Compute total frame length once header is complete */
	uint8_t t = g_rx_frame[0];
	if (t == 0x04u && g_rx_frame_len == 3u) {
		g_rx_frame_want = 3u + (uint32_t)g_rx_frame[2];
	} else if (t == 0x03u && g_rx_frame_len == 4u) {
		g_rx_frame_want = 4u + (uint32_t)g_rx_frame[3];
	} else if ((t == 0x02u || t == 0x05u) && g_rx_frame_len == 5u) {
		uint32_t plen = (uint32_t)bt_le16(g_rx_frame + 3u);
		if (t == 0x05u) plen &= 0x3fffu;
		g_rx_frame_want = 5u + plen;
	}
	if (g_rx_frame_want > BT_H4_MAX_FRAME) {
		g_rx_frame_len = 0;
		g_rx_frame_want = 0;
		return false;
	}
	if (g_rx_frame_len >= g_rx_frame_want) {
		/* Drop Qualcomm SoC vendor log/debug events (0x04 0xFF) in Stage 3 */
		if (t == 0x04u && g_rx_frame[1] == 0xffu) {
			g_st.s3_ff_drop++;
			g_rx_frame_len = 0;
			g_rx_frame_want = 0;
			return false;
		}
		if (t == 0x04u && g_rx_frame_len >= 3u) {
			uint8_t evc = g_rx_frame[1];
			/* Track Classic Inquiry Results, Inquiry Complete & LE Adv Reports */
			if (evc == 0x01u) {
				g_st.s3_inq_ic++;
			} else if (evc == 0x02u || evc == 0x22u || evc == 0x2fu) {
				g_st.s3_inq_rx++;
			} else if (evc == 0x3eu && g_rx_frame_len >= 4u &&
			    (g_rx_frame[3] == 0x02u || g_rx_frame[3] == 0x0du)) {
				g_st.s3_adv_rx++;
			}
			/* Intercept 0x2041/0x2042 CC/CS during active scan translation */
			if (g_scan_trans != 0u && g_rx_frame_len == 7u && (evc == 0x0eu || evc == 0x0fu)) {
				uint16_t exp_op = (g_scan_trans == 2u || g_scan_trans == 4u) ? 0x2041u : 0x2042u;
				uint16_t got_op = (evc == 0x0eu) ? bt_le16(g_rx_frame + 4u) : bt_le16(g_rx_frame + 5u);
				if (got_op == exp_op) {
					uint8_t ncmd = (evc == 0x0eu) ? g_rx_frame[3] : g_rx_frame[4];
					uint8_t st = (evc == 0x0eu) ? g_rx_frame[6] : (g_rx_frame[3] ? g_rx_frame[3] : 0x01u);
					bool reply_now = false;
					if (g_scan_trans == 1u) {
						g_bt_le_scan_active = false;
						g_scan_trans = (g_scan_reply_op == 0x200bu) ? 4u : 2u;
						memcpy(g_scan_synth_cmd, g_scan_params_cmd, 12u);
						g_scan_synth_len = 12u;
					} else if (g_scan_trans == 4u) {
						reply_now = true;
					} else if (g_scan_trans == 2u) {
						if (st != 0x00u) {
							g_bt_le_scan_active = false;
							reply_now = true;
						} else {
							bt_build_ext_scan_enable(g_scan_synth_cmd, 1u, g_scan_target_fdup);
							g_scan_synth_len = 10u;
							g_scan_trans = 3u;
						}
					} else {
						g_bt_le_scan_active = (g_scan_target_en != 0u) && (st == 0x00u);
						reply_now = true;
					}
					g_rx_frame_len = 0;
					g_rx_frame_want = 0;
					if (reply_now) {
						bool is_srs = (g_scan_reply_op == 0xfdd0u);
						uint8_t ev[9] = {
							0x04u, 0x0eu, is_srs ? 0x06u : 0x04u, ncmd,
							(uint8_t)(g_scan_reply_op & 0xffu),
							(uint8_t)(g_scan_reply_op >> 8),
							st, 0x04u, g_scan_reply_sub2
						};
						g_scan_trans = 0u;
						h4_ring_push_locked(ev, is_srs ? 9u : 7u);
						g_st.s3_h4_ok++;
						return true;
					}
					return false;
				}
			}
			/* Log non-zero HCI command errors from controller */
			if (evc == 0x0eu && g_rx_frame_len >= 7u && g_rx_frame[6] != 0x00u) {
				bt_log_err(bt_le16(g_rx_frame + 4u), g_rx_frame[6]);
			} else if (evc == 0x0fu && g_rx_frame_len >= 7u && g_rx_frame[3] != 0x00u) {
				bt_log_err(bt_le16(g_rx_frame + 5u), g_rx_frame[3]);
			}
			/* Capture & patch 0x2003 LE_Read_Local_Supported_Features (clear Connection Subrating bit 37) */
			if (evc == 0x0eu && g_rx_frame_len == 15u &&
			    g_rx_frame[4] == 0x03u && g_rx_frame[5] == 0x20u && g_rx_frame[6] == 0x00u) {
				g_rx_frame[7u + 4u] &= (uint8_t)~0x20u;
				memcpy(g_bt_le_feat, g_rx_frame + 7u, 8u);
				g_bt_has_le_feat = true;
			}
			/* Patch 0x1002 Read_Local_Supported_Commands octet 18 |= 0x0c for iOS bluetoothd */
			if (g_rx_frame_len >= 26u &&
			    evc == 0x0eu && g_rx_frame[4] == 0x02u &&
			    g_rx_frame[5] == 0x10u && g_rx_frame[6] == 0x00u) {
				g_rx_frame[7u + 18u] |= 0x0cu;
				g_st.s3_1002_patch++;
			}
		}
		h4_ring_push_locked(g_rx_frame, g_rx_frame_len);
		g_st.s3_h4_ok++;
		g_rx_frame_len = 0;
		g_rx_frame_want = 0;
		return true;
	}
	return false;
}

/* ---- MMIO / GCC / TLMM / GENI ---- */
static int
bt_map_mmio(void)
{
	if (!g_gcc_va)  g_gcc_va  = ml_io_map(POLARIS_GCC_PA, POLARIS_GCC_SIZE);
	if (!g_tlmm_va) g_tlmm_va = ml_io_map(POLARIS_TLMM_PA, POLARIS_TLMM_SIZE);
	if (!g_se6_va)  g_se6_va  = ml_io_map(POLARIS_SE6_PA, POLARIS_SE6_SIZE);
	if (!g_wrap_va) g_wrap_va = ml_io_map(POLARIS_QUP0_WRAP_PA, POLARIS_QUP0_WRAP_SIZE);
	return (g_gcc_va && g_tlmm_va && g_se6_va && g_wrap_va) ? 0 : ENOMEM;
}

static int bt_gcc_set_rcg(uint32_t m, uint32_t n);

static inline bool
bt_cbcr_ready(uint32_t v, bool allow_hwcg)
{
	if (v == 0xffffffffu) return false;
	return ((v & (1u << 31)) == 0) || (allow_hwcg && ((v & (1u << 1)) != 0));
}

static int
bt_gcc_enable_clks(void)
{
	/* Match OdinAdspAudio / venus_touch proven SM8350 QUPv3 sequence:
	 * Never touch 0x52018 or clear AHB HWCG bit; accept HWCG BIT(1) on m_ahb/s_ahb. */
	uint32_t v = bt_rd32(g_gcc_va + GCC_QUP0_VOTE_OFF);
	bt_wr32(g_gcc_va + GCC_QUP0_VOTE_OFF, v | GCC_QUP0_VOTE_BITS);
	bt_sleep_us(200);
	uint32_t dfs = bt_rd32(g_gcc_va + GCC_QUP0_S6_RCG + 0x14UL);
	if ((dfs & 1u) == 0u) {
		(void)bt_gcc_set_rcg(384u, 15625u);
	}
	uint32_t m = 0, s = 0, c = 0, w = 0, x = 0;
	for (unsigned i = 0; i < 400; i++) {
		m = bt_rd32(g_gcc_va + GCC_QUP0_M_AHB_CBCR);
		s = bt_rd32(g_gcc_va + GCC_QUP0_S_AHB_CBCR);
		c = bt_rd32(g_gcc_va + GCC_QUP0_S6_CBCR);
		w = bt_rd32(g_gcc_va + GCC_QUP2_CORE_CBCR);
		x = bt_rd32(g_gcc_va + GCC_QUP2_CORE_2X_CBCR);
		if (bt_cbcr_ready(m, true) && bt_cbcr_ready(s, true) &&
		    bt_cbcr_ready(c, false) && bt_cbcr_ready(w, true) && bt_cbcr_ready(x, true)) {
			printf("polaris_bt: GCC wrap2 ready m=%#x s=%#x c=%#x w=%#x x=%#x\n", m, s, c, w, x);
			return 0;
		}
		bt_sleep_us(20);
	}
	bt_set_msg("GCC wrap2 gated m=%#x s=%#x c=%#x w=%#x x=%#x", m, s, c, w, x);
	return EIO;
}

static int
bt_gcc_set_rcg(uint32_t m, uint32_t n)
{
	vm_offset_t r = g_gcc_va + GCC_QUP0_S6_RCG;
	bt_wr32(r + 0x08UL, m & 0xffffu);
	bt_wr32(r + 0x0cUL, (~(n - m)) & 0xffffu);
	bt_wr32(r + 0x10UL, (~n) & 0xffffu);
	uint32_t old_cfg = bt_rd32(r + 0x04UL);
	bt_wr32(r + 0x04UL, (old_cfg & (1u << 20)) | 1u | (6u << 8) | (2u << 12));
	bt_wr32(r + 0x00UL, bt_rd32(r + 0x00UL) | 1u);
	for (unsigned i = 0; i < 1000; i++) {
		if ((bt_rd32(r + 0x00UL) & 1u) == 0) return 0;
		bt_sleep_us(2);
	}
	return ETIMEDOUT;
}

static void
bt_tlmm_config(void)
{
	/* SM8350 QUPv3 Wrap2 SE2 (qup18): GPIO 68..71 func 1, 2mA */
	bt_wr32(g_tlmm_va + ODIN_BT_GPIO_CTS * 0x1000UL, (1u << 2) | 0u); /* GPIO 68 CTS: no pull */
	bt_wr32(g_tlmm_va + ODIN_BT_GPIO_RTS * 0x1000UL, (1u << 2) | 1u); /* GPIO 69 RTS: pull-down */
	bt_wr32(g_tlmm_va + ODIN_BT_GPIO_TX  * 0x1000UL, (1u << 2) | 3u); /* GPIO 70 TX:  pull-up */
	bt_wr32(g_tlmm_va + ODIN_BT_GPIO_RX  * 0x1000UL, (1u << 2) | 0u); /* GPIO 71 RX:  no pull */
	/* SW_CTRL input (GPIO 153) */
	bt_wr32(g_tlmm_va + ODIN_BT_GPIO_SW_CTRL * 0x1000UL, 1u); /* func 0, input, pull-down */
}

static void
bt_qca6490_toggle_bt_en(void)
{
	vm_offset_t en = g_tlmm_va + ODIN_BT_GPIO_EN * 0x1000UL;
	bt_wr32(en + 0x00UL, (1u << 9) | 0u); /* func 0, output, 2mA, no pull */
	bt_wr32(en + 0x04UL, 0u);             /* BT_EN = LOW */
	bt_sleep_ms(50);
	bt_wr32(en + 0x04UL, (1u << 1));      /* BT_EN = HIGH */
	bt_sleep_ms(150);
	g_st.sw_ctrl = bt_rd32(g_tlmm_va + ODIN_BT_GPIO_SW_CTRL * 0x1000UL + 0x04UL) & 1u;
	printf("polaris_bt: QCA6490 BT_EN(gpio%u) toggled HIGH, SW_CTRL(gpio%u)=%u\n",
	    ODIN_BT_GPIO_EN, ODIN_BT_GPIO_SW_CTRL, g_st.sw_ctrl);
}

static void
bt_geni_stop_m(void)
{
	if ((bt_rd32(g_se6_va + SE_GENI_STATUS) & GENI_M_CMD_ACTIVE) == 0) return;
	bt_wr32(g_se6_va + SE_GENI_M_CMD_CTRL, GENI_CMD_CANCEL);
	for (unsigned i = 0; i < 200; i++) {
		if (bt_rd32(g_se6_va + SE_GENI_M_IRQ_STATUS) & (GENI_IRQ_CMD_CANCEL | GENI_IRQ_CMD_DONE)) break;
		bt_sleep_us(10);
	}
	if (bt_rd32(g_se6_va + SE_GENI_STATUS) & GENI_M_CMD_ACTIVE) {
		bt_wr32(g_se6_va + SE_GENI_M_CMD_CTRL, GENI_CMD_ABORT);
		for (unsigned i = 0; i < 200; i++) {
			if (bt_rd32(g_se6_va + SE_GENI_M_IRQ_STATUS) & GENI_IRQ_CMD_ABORT) break;
			bt_sleep_us(10);
		}
	}
	bt_wr32(g_se6_va + SE_GENI_M_IRQ_CLEAR, 0xffffffffu);
}

static void
bt_geni_stop_s(void)
{
	if ((bt_rd32(g_se6_va + SE_GENI_STATUS) & GENI_S_CMD_ACTIVE) == 0) return;
	bt_wr32(g_se6_va + SE_GENI_S_CMD_CTRL, GENI_CMD_CANCEL);
	for (unsigned i = 0; i < 200; i++) {
		if (bt_rd32(g_se6_va + SE_GENI_S_IRQ_STATUS) & (GENI_IRQ_CMD_CANCEL | GENI_IRQ_CMD_DONE)) break;
		bt_sleep_us(10);
	}
	if (bt_rd32(g_se6_va + SE_GENI_STATUS) & GENI_S_CMD_ACTIVE) {
		bt_wr32(g_se6_va + SE_GENI_S_CMD_CTRL, GENI_CMD_ABORT);
		for (unsigned i = 0; i < 200; i++) {
			if (bt_rd32(g_se6_va + SE_GENI_S_IRQ_STATUS) & GENI_IRQ_CMD_ABORT) break;
			bt_sleep_us(10);
		}
	}
	uint32_t words = bt_rd32(g_se6_va + SE_GENI_RX_FIFO_STATUS) & 0x1ffffffu;
	for (uint32_t i = 0; i < words && i < 128u; i++) (void)bt_rd32(g_se6_va + SE_GENI_RX_FIFO);
	bt_wr32(g_se6_va + SE_GENI_S_IRQ_CLEAR, 0xffffffffu);
}

static void
bt_geni_set_flow(bool disable_flow)
{
	uint32_t tx_cfg = bt_rd32(g_se6_va + SE_UART_TX_TRANS_CFG);
	if (disable_flow) {
		bt_wr32(g_se6_va + SE_UART_TX_TRANS_CFG, tx_cfg | UART_CTS_MASK);
		bt_wr32(g_se6_va + SE_UART_MANUAL_RFR, UART_MANUAL_RFR_EN | UART_RFR_NOT_READY);
	} else {
		bt_wr32(g_se6_va + SE_UART_TX_TRANS_CFG, tx_cfg & ~UART_CTS_MASK);
		bt_wr32(g_se6_va + SE_UART_MANUAL_RFR, 0u);
	}
}

static int
bt_geni_set_baud(uint32_t baud)
{
	uint32_t m, n, clk_hz;
	if (baud == 115200u) { m = 384u; n = 15625u; clk_hz = 7372800u; }
	else if (baud == 3200000u) { m = 64u; n = 375u; clk_hz = 51200000u; }
	else if (baud == 3000000u) { m = 4u; n = 25u; clk_hz = 48000000u; }
	else return EINVAL;

	bt_geni_stop_m();
	bt_geni_stop_s();
	int err = bt_gcc_set_rcg(m, n);
	if (err) return err;

	uint32_t div = clk_hz / (g_st.oversamp * baud);
	if (div == 0) div = 1;
	bt_wr32(g_se6_va + SE_GENI_CLK_SEL, 0u);
	bt_wr32(g_se6_va + SE_GENI_M_CLK_CFG, (div << 4) | 1u);
	bt_wr32(g_se6_va + SE_GENI_S_CLK_CFG, (div << 4) | 1u);
	g_st.baud = baud;
	g_rx_len = 0;

	bt_wr32(g_se6_va + SE_GENI_M_IRQ_CLEAR, 0xffffffffu);
	bt_wr32(g_se6_va + SE_GENI_S_IRQ_CLEAR, 0xffffffffu);
	bt_wr32(g_se6_va + SE_GENI_S_CMD0, UART_START_READ_CMD);
	return 0;
}

static int
bt_geni_init(void)
{
	g_st.qup_ver = bt_rd32(g_wrap_va + 0x04UL);
	g_st.oversamp = (g_st.qup_ver >= 0x20050000u) ? 16u : 32u;
	g_st.se_fw = bt_rd32(g_se6_va + SE_GENI_FW_REVISION_RO);
	g_st.se_proto = (g_st.se_fw >> 8) & 0xffu;
	if (g_st.se_proto != 2u) return ENXIO;

	bt_geni_stop_m();
	bt_geni_stop_s();

	uint32_t p0 = bt_rd32(g_se6_va + SE_HW_PARAM_0);
	uint32_t p1 = bt_rd32(g_se6_va + SE_HW_PARAM_1);
	g_st.tx_depth = ((p0 >> 16) & 0x3fu) ?: 16u;
	g_st.rx_depth = ((p1 >> 16) & 0x3fu) ?: 16u;

	bt_wr32(g_se6_va + SE_GSI_EVENT_EN, 0u);
	bt_wr32(g_se6_va + SE_IRQ_EN, 0u);
	bt_wr32(g_se6_va + SE_GENI_M_IRQ_EN, 0u);
	bt_wr32(g_se6_va + SE_GENI_S_IRQ_EN, 0u);
	bt_wr32(g_se6_va + SE_GENI_M_IRQ_CLEAR, 0xffffffffu);
	bt_wr32(g_se6_va + SE_GENI_S_IRQ_CLEAR, 0xffffffffu);
	bt_wr32(g_se6_va + SE_GENI_DMA_MODE_EN, 0u);
	/* SM8350 SE18 already has cgc=0x7f, out=0x7f, dgc=0xf; writing 0x020 (FORCE_DEFAULT) freezes SE18! */
	bt_wr32(g_se6_va + SE_DMA_GENERAL_CFG, bt_rd32(g_se6_va + SE_DMA_GENERAL_CFG) | 0xfu);

	uint32_t cfg[4];
	for (unsigned i = 0; i < 4u; i++) cfg[i] = ((8u * i) << 5) | (7u << 1);
	cfg[3] |= 1u;
	bt_wr32(g_se6_va + SE_GENI_TX_PACKING_CFG0, cfg[0] | (cfg[1] << 10));
	bt_wr32(g_se6_va + SE_GENI_TX_PACKING_CFG1, cfg[2] | (cfg[3] << 10));
	bt_wr32(g_se6_va + SE_GENI_RX_PACKING_CFG0, cfg[0] | (cfg[1] << 10));
	bt_wr32(g_se6_va + SE_GENI_RX_PACKING_CFG1, cfg[2] | (cfg[3] << 10));
	bt_wr32(g_se6_va + SE_GENI_BYTE_GRAN, 0u);

	uint32_t rfr_wm = g_st.rx_depth > 4u ? (g_st.rx_depth - 2u) : 14u;
	bt_wr32(g_se6_va + SE_GENI_RX_WATERMARK, 2u);
	bt_wr32(g_se6_va + SE_GENI_RX_RFR_WM, rfr_wm);

	bt_wr32(g_se6_va + SE_UART_LOOPBACK_CFG, 0u);
	bt_wr32(g_se6_va + SE_UART_TX_TRANS_CFG, 0u);
	bt_wr32(g_se6_va + SE_UART_TX_PARITY_CFG, 0u);
	bt_wr32(g_se6_va + SE_UART_RX_TRANS_CFG, 0u);
	bt_wr32(g_se6_va + SE_UART_RX_PARITY_CFG, 0u);
	bt_wr32(g_se6_va + SE_UART_TX_WORD_LEN, 8u);
	bt_wr32(g_se6_va + SE_UART_RX_WORD_LEN, 8u);
	bt_wr32(g_se6_va + SE_UART_TX_STOP_BIT_LEN, 0u);
	bt_wr32(g_se6_va + SE_UART_RX_STALE_CNT, 10u * g_st.oversamp);
	bt_wr32(g_se6_va + SE_UART_MANUAL_RFR, 0u);

	return bt_geni_set_baud(115200u);
}

/* Pull RX FIFO. Caller holds g_bt_hw_lock. Returns number of complete H4 frames committed (Stage 3) or bytes (Stage 1). */
static uint32_t
bt_uart_pull_locked(bool *kicked_out)
{
	uint32_t got = 0;
	bool to_h4 = __atomic_load_n(&g_bt_serving, __ATOMIC_ACQUIRE) != 0;
	bool committed = false;

	uint32_t st = bt_rd32(g_se6_va + SE_GENI_RX_FIFO_STATUS);
	uint32_t words = st & 0x1ffffffu;
	bool last_valid = (st & (1u << 31)) != 0;
	uint32_t last_bytes = (st >> 28) & 7u;

	if (words != 0 && to_h4) lck_mtx_lock(&g_h4_lock);
	for (uint32_t i = 0; i < words; i++) {
		uint32_t w = bt_rd32(g_se6_va + SE_GENI_RX_FIFO);
		uint32_t nb = (last_valid && i + 1u == words && last_bytes != 0) ? last_bytes : 4u;
		for (uint32_t k = 0; k < nb; k++) {
			uint8_t b = (uint8_t)(w >> (8u * k));
			if (to_h4) {
				if (b != 0xfcu && b != 0xfdu && b != 0xfeu && g_st.dbg_rx_n < sizeof(g_st.dbg_rx)) g_st.dbg_rx[g_st.dbg_rx_n++] = b;
				if (h4_rx_feed_locked(b)) committed = true;
			} else if (g_rx_len < sizeof(g_rx_buf)) {
				g_rx_buf[g_rx_len++] = b;
			}
			got++;
			g_st.rx_bytes++;
		}
	}
	if (words != 0 && to_h4) lck_mtx_unlock(&g_h4_lock);

	uint32_t sirq = bt_rd32(g_se6_va + SE_GENI_S_IRQ_STATUS);
	if (sirq & (1u << 25)) g_st.s3_rx_ovf++;
	if (sirq) bt_wr32(g_se6_va + SE_GENI_S_IRQ_CLEAR, sirq);
	if ((bt_rd32(g_se6_va + SE_GENI_STATUS) & GENI_S_CMD_ACTIVE) == 0) {
		bt_wr32(g_se6_va + SE_GENI_S_CMD0, UART_START_READ_CMD);
	}
	if (kicked_out) *kicked_out = committed;
	return got;
}

static void
bt_uart_drain_locked(void)
{
	for (int i = 0; i < 5; i++) {
		if (bt_uart_pull_locked(NULL) == 0) break;
		bt_sleep_us(200);
	}
	g_rx_len = 0;
}

/* Caller holds g_bt_hw_lock. */
static int
bt_uart_send_locked(const uint8_t *pkt, uint32_t len, bool *kicked_out)
{
	uint64_t span, deadline;
	nanoseconds_to_absolutetime(500ULL * NSEC_PER_MSEC, &span);
	deadline = mach_absolute_time() + span;

	bt_wr32(g_se6_va + SE_GENI_M_IRQ_CLEAR, 0xffffffffu);
	bt_wr32(g_se6_va + SE_UART_TX_TRANS_LEN, len);
	bt_wr32(g_se6_va + SE_GENI_M_CMD0, UART_START_TX_CMD);

	uint32_t depth = g_st.tx_depth ?: 16u;
	bool any_k = false;
	for (uint32_t i = 0; i < len; ) {
		uint32_t wc = bt_rd32(g_se6_va + SE_GENI_TX_FIFO_STATUS) & 0x0fffffffu;
		while (wc + 1u >= depth) {
			if (mach_absolute_time() > deadline) {
				bt_geni_stop_m();
				return ETIMEDOUT;
			}
			bool k = false;
			bt_uart_pull_locked(&k);
			if (k) any_k = true;
			bt_sleep_us(50);
			wc = bt_rd32(g_se6_va + SE_GENI_TX_FIFO_STATUS) & 0x0fffffffu;
		}
		uint32_t avail = depth - 1u - wc;
		while (avail > 0 && i < len) {
			uint32_t w = 0;
			for (uint32_t k = 0; k < 4u && i + k < len; k++) {
				w |= (uint32_t)pkt[i + k] << (8u * k);
			}
			bt_wr32(g_se6_va + SE_GENI_TX_FIFO, w);
			i += 4u;
			avail--;
		}
	}
	while (mach_absolute_time() <= deadline) {
		if (bt_rd32(g_se6_va + SE_GENI_M_IRQ_STATUS) & GENI_IRQ_CMD_DONE) {
			bt_wr32(g_se6_va + SE_GENI_M_IRQ_CLEAR, GENI_IRQ_CMD_DONE);
			g_st.tx_bytes += len;
			if (kicked_out) *kicked_out = any_k;
			return 0;
		}
		bool k = false;
		bt_uart_pull_locked(&k);
		if (k) any_k = true;
		bt_sleep_us(25);
	}
	bt_geni_stop_m();
	if (kicked_out) *kicked_out = any_k;
	return ETIMEDOUT;
}

/* ---- Background RX pump thread for Stage 3 ---- */
static void bt_stage3_tx_locked(const uint8_t *pkt, uint32_t len, bool *kicked_out);

static void
bt_notify_rx(void)
{
	if (hakios_btsk_is_up()) {
		hakios_btsk_kick();
		return;
	}
	if (__atomic_load_n(&g_bt_kctl_up, __ATOMIC_ACQUIRE) == 0u || !g_bt_kctl_ref) {
		return;
	}
	uint8_t frame[BT_H4_MAX_FRAME];
	for (int n = 0; n < 32; n++) {
		uint32_t flen = 0;
		uint32_t unit = 0;
		lck_mtx_lock(&g_h4_lock);
		if (__atomic_load_n(&g_bt_kctl_up, __ATOMIC_ACQUIRE) != 0u && g_bt_kctl_unit != 0u) {
			unit = g_bt_kctl_unit;
			flen = h4_ring_take_locked(frame, sizeof(frame));
		}
		lck_mtx_unlock(&g_h4_lock);
		if (flen == 0 || unit == 0) break;
		if (ctl_enqueuedata(g_bt_kctl_ref, unit, frame, flen, CTL_DATA_EOR) == 0) {
			g_st.s3_kctl_rx += flen;
		} else {
			break;
		}
	}
}

static void
bt_rx_pump_thread(void *param __unused, wait_result_t wr __unused)
{
	while (__atomic_load_n(&g_bt_serving, __ATOMIC_ACQUIRE) != 0) {
		bool kicked = false;
		uint32_t got = 0;
		lck_mtx_lock(&g_bt_hw_lock);
		if (g_se6_va) {
			got = bt_uart_pull_locked(&kicked);
			if (g_ibs_need_ack) {
				g_ibs_need_ack = false;
				static const uint8_t wake_ack = 0xfcu;
				bool k2 = false;
				(void)bt_uart_send_locked(&wake_ack, 1u, &k2);
				if (k2) kicked = true;
				got++;
			}
			uint8_t scmd[16];
			uint32_t slen = 0;
			lck_mtx_lock(&g_h4_lock);
			if (g_scan_synth_len > 0u && g_scan_synth_len <= sizeof(scmd)) {
				slen = g_scan_synth_len;
				memcpy(scmd, g_scan_synth_cmd, slen);
				g_scan_synth_len = 0u;
			}
			lck_mtx_unlock(&g_h4_lock);
			if (slen > 0u) {
				bool k3 = false;
				bt_stage3_tx_locked(scmd, slen, &k3);
				if (k3) kicked = true;
				got++;
			}
		}
		lck_mtx_unlock(&g_bt_hw_lock);
		if (kicked) {
			bt_notify_rx();
		}
		if (got > 0) {
			/* Active burst: re-poll immediately after 50us so 128B FIFO never overruns at 3.2 Mbps */
			delay_for_interval(50u, NSEC_PER_USEC);
		} else {
			uint32_t sleep_us = (__atomic_load_n(&g_bt_kctl_up, __ATOMIC_ACQUIRE) != 0) ? 200u : 20000u;
			delay_for_interval(sleep_us, NSEC_PER_USEC);
		}
	}
	__atomic_store_n(&g_bt_pump_running, 0u, __ATOMIC_RELEASE);
}

static void
bt_start_pump_if_needed(void)
{
	if (__atomic_exchange_n(&g_bt_pump_running, 1u, __ATOMIC_ACQ_REL) == 0u) {
		thread_t th = NULL;
		if (kernel_thread_start(bt_rx_pump_thread, NULL, &th) == KERN_SUCCESS && th) {
			thread_deallocate(th);
		} else {
			__atomic_store_n(&g_bt_pump_running, 0u, __ATOMIC_RELEASE);
		}
	}
}

/* ---- Stage 3 Broadcom/Apple/SRS VSC shim & Skywalk H4 bridge (ErhaiBtHciShim-aligned) ---- */
static void
bt_strip_rand_oat(uint8_t *oat)
{
	if (!g_bt_has_rand_addr && (*oat == 0x01u || *oat == 0x03u)) {
		*oat &= (uint8_t)~0x01u;
	}
}

static bool
bt_start_srs_scan_trans(uint8_t sub2, uint8_t enable, uint8_t fdup, uint8_t scan_type,
    uint8_t oat, uint8_t filter_pol, uint16_t interval, uint16_t window)
{
	enable = enable ? 1u : 0u;
	fdup = (fdup > 2u) ? 1u : fdup;
	scan_type = scan_type ? 1u : 0u;
	bt_strip_rand_oat(&oat);
	filter_pol &= 0x03u;
	if (interval < 0x0004u) interval = 0x0010u;
	if (window < 0x0004u) window = 0x0010u;
	if (window > interval) window = interval;

	uint8_t first_cmd[12];
	uint32_t first_len = 0;

	lck_mtx_lock(&g_h4_lock);
	g_scan_reply_op = 0xfdd0u;
	g_scan_reply_sub2 = sub2;
	g_scan_target_en = enable;
	g_scan_target_fdup = fdup;
	g_st.s3_vsc_scan++;
	g_st.s3_vsc_fake++;
	if (!enable) {
		bt_build_ext_scan_enable(first_cmd, 0u, 0u);
		first_len = 10u;
		g_scan_trans = 3u;
	} else {
		g_scan_params_cmd[0] = 0x01u; g_scan_params_cmd[1] = 0x41u;
		g_scan_params_cmd[2] = 0x20u; g_scan_params_cmd[3] = 0x08u;
		g_scan_params_cmd[4] = oat;   g_scan_params_cmd[5] = filter_pol;
		g_scan_params_cmd[6] = 0x01u; g_scan_params_cmd[7] = scan_type;
		g_scan_params_cmd[8] = (uint8_t)(interval & 0xffu);
		g_scan_params_cmd[9] = (uint8_t)(interval >> 8);
		g_scan_params_cmd[10] = (uint8_t)(window & 0xffu);
		g_scan_params_cmd[11] = (uint8_t)(window >> 8);
		if (g_bt_le_scan_active) {
			bt_build_ext_scan_enable(first_cmd, 0u, 0u);
			first_len = 10u;
			g_scan_trans = 1u;
		} else {
			memcpy(first_cmd, g_scan_params_cmd, 12u);
			first_len = 12u;
			g_scan_trans = 2u;
		}
	}
	lck_mtx_unlock(&g_h4_lock);

	bool k = false;
	lck_mtx_lock(&g_bt_hw_lock);
	bt_stage3_tx_locked(first_cmd, first_len, &k);
	lck_mtx_unlock(&g_bt_hw_lock);
	if (k) bt_notify_rx();
	return true;
}

static bool
bt_vsc_try_answer(uint8_t *pkt, uint32_t len)
{
	if (len < 4u || pkt[0] != 0x01u) return false;
	uint16_t op = bt_le16(pkt + 1u);
	uint8_t plen = pkt[3];
	uint8_t *params = pkt + 4u;
	bool is_vendor = (pkt[2] & 0xfcu) == 0xfcu;

	if (!is_vendor) {
		bt_log_tx(op);
		if (op == 0x0401u) g_st.s3_inq_tx++;
		if (op == 0x200cu || op == 0x2042u) g_st.s3_lsc_tx++;
		if (op >= 0x2035u && op <= 0x2046u) g_bt_ext_mode = true;
		if (op == 0x0c03u) {
			lck_mtx_lock(&g_h4_lock);
			bt_shim_reset_state();
			lck_mtx_unlock(&g_h4_lock);
			return false;
		}
		if (op == 0x0c6du && plen == 2u) {
			/* BT Core Spec 4.1+: Simultaneous_LE_Host must be 0 or QCA6490 returns 0x11 */
			params[1] = 0x00u;
			return false;
		}
		if (op == 0x2005u && plen == 6u) {
			g_bt_has_rand_addr = true;
			return false;
		}
		if (op == 0x2001u && plen == 8u) {
			if (!g_bt_has_le_feat || (g_bt_le_feat[5] & 0x18u) == 0u) {
				params[5] &= (uint8_t)~0x01u;
			}
			return false;
		}
		if (op == 0x2007u && g_bt_ext_mode) {
			/* Legacy Read Adv TX Power disallowed after Extended Adv cmds: answer 0 dBm */
			uint8_t ev7[8] = { 0x04u, 0x0eu, 0x05u, 0x01u, 0x07u, 0x20u, 0x00u, 0x00u };
			lck_mtx_lock(&g_h4_lock);
			h4_ring_push_locked(ev7, 8u);
			lck_mtx_unlock(&g_h4_lock);
			bt_notify_rx();
			return true;
		}
		if (op == 0x2006u && plen == 15u) { bt_strip_rand_oat(&params[5]); return false; }
		if (op == 0x200bu && plen == 7u) {
			bt_strip_rand_oat(&params[5]);
			if (g_bt_ext_mode) {
				/* Translate Legacy 0x200B -> Extended 0x2041 (disabling active scan first if needed) */
				uint8_t scan_type = params[0] ? 1u : 0u;
				uint16_t interval = bt_le16(params + 1u);
				uint16_t window = bt_le16(params + 3u);
				uint8_t oat = params[5];
				uint8_t fpol = params[6] & 0x03u;
				if (interval < 0x0004u) interval = 0x0010u;
				if (window < 0x0004u) window = 0x0010u;
				if (window > interval) window = interval;
				uint8_t first_cmd[12];
				uint32_t first_len;
				lck_mtx_lock(&g_h4_lock);
				g_bt_ext_mode = true;
				g_scan_reply_op = 0x200bu;
				g_scan_reply_sub2 = 0u;
				g_scan_params_cmd[0] = 0x01u; g_scan_params_cmd[1] = 0x41u;
				g_scan_params_cmd[2] = 0x20u; g_scan_params_cmd[3] = 0x08u;
				g_scan_params_cmd[4] = oat;   g_scan_params_cmd[5] = fpol;
				g_scan_params_cmd[6] = 0x01u; g_scan_params_cmd[7] = scan_type;
				g_scan_params_cmd[8] = (uint8_t)(interval & 0xffu);
				g_scan_params_cmd[9] = (uint8_t)(interval >> 8);
				g_scan_params_cmd[10] = (uint8_t)(window & 0xffu);
				g_scan_params_cmd[11] = (uint8_t)(window >> 8);
				if (g_bt_le_scan_active) {
					bt_build_ext_scan_enable(first_cmd, 0u, 0u);
					first_len = 10u;
					g_scan_trans = 1u;
				} else {
					memcpy(first_cmd, g_scan_params_cmd, 12u);
					first_len = 12u;
					g_scan_trans = 4u;
				}
				g_st.s3_vsc_scan++;
				lck_mtx_unlock(&g_h4_lock);
				bool k = false;
				lck_mtx_lock(&g_bt_hw_lock);
				bt_stage3_tx_locked(first_cmd, first_len, &k);
				lck_mtx_unlock(&g_bt_hw_lock);
				if (k) bt_notify_rx();
				return true;
			}
			return false;
		}
		if (op == 0x200cu && plen == 2u) {
			if (params[0] > 1u) params[0] = 1u;
			if (params[1] > 1u) params[1] = 1u;
			if (g_bt_ext_mode) {
				uint8_t cmd[10];
				bt_build_ext_scan_enable(cmd, params[0], params[1]);
				lck_mtx_lock(&g_h4_lock);
				g_scan_reply_op = 0x200cu;
				g_scan_reply_sub2 = 0u;
				g_scan_target_en = params[0];
				g_scan_target_fdup = params[1];
				g_scan_trans = 3u;
				g_st.s3_vsc_scan++;
				lck_mtx_unlock(&g_h4_lock);
				bool k = false;
				lck_mtx_lock(&g_bt_hw_lock);
				bt_stage3_tx_locked(cmd, 10u, &k);
				lck_mtx_unlock(&g_bt_hw_lock);
				if (k) bt_notify_rx();
				return true;
			}
			g_bt_le_scan_active = (params[0] != 0u);
			return false;
		}
		if (op == 0x200du && plen == 25u) { bt_strip_rand_oat(&params[12]); return false; }
		if ((op == 0x2036u && plen == 25u) || (op == 0x207fu && plen == 27u)) { bt_strip_rand_oat(&params[10]); return false; }
		if (op == 0x2041u && plen >= 3u)  { bt_strip_rand_oat(&params[0]); return false; }
		if (op == 0x2043u && plen >= 10u) { bt_strip_rand_oat(&params[1]); return false; }
		if (op == 0x2042u && plen == 6u) {
			if (params[0] > 1u) params[0] = 1u;
			if (params[1] > 2u) params[1] = 1u;
			g_bt_le_scan_active = (params[0] != 0u);
			return false;
		}
		if (op != 0x0c5au && op != 0x0c5bu && op != 0x2074u && op != 0x207du &&
		    op != 0x2031u && op != 0x2024u && op != 0x204au) return false;
	} else {
		bt_log_vsc(op, plen > 0u ? params[0] : 0u, plen > 1u ? params[1] : 0u);
		if (op == 0xfdd0u && plen == 11u && params[0] == 0x04u && params[1] == 0x01u) {
			return bt_start_srs_scan_trans(0x01u, params[2], params[3], params[4],
			    params[5], params[6], bt_le16(params + 7u), bt_le16(params + 9u));
		}
		if (op == 0xfdd0u && plen >= 20u && params[0] == 0x04u && params[1] == 0x39u) {
			bool core0_on = (params[9] != 0u) && (params[18] != 0u) && (plen >= 26u);
			if (!core0_on) {
				return bt_start_srs_scan_trans(0x39u, 0u, 0u, 0u, 0u, 0u, 0u, 0u);
			}
			return bt_start_srs_scan_trans(0x39u, 1u, params[13], params[20],
			    params[16], params[17], bt_le16(params + 21u), bt_le16(params + 23u));
		}
		if (op == 0xfe29u && plen == 9u) {
			uint8_t cmd[10];
			uint8_t en = params[0] ? 1u : 0u;
			bt_build_ext_scan_enable(cmd, en, params[2]);
			lck_mtx_lock(&g_h4_lock);
			g_scan_reply_op = 0xfe29u;
			g_scan_reply_sub2 = 0u;
			g_scan_target_en = en;
			g_scan_target_fdup = params[2];
			g_scan_trans = 3u;
			g_st.s3_vsc_scan++;
			g_st.s3_vsc_fake++;
			lck_mtx_unlock(&g_h4_lock);
			bool k = false;
			lck_mtx_lock(&g_bt_hw_lock);
			bt_stage3_tx_locked(cmd, 10u, &k);
			lck_mtx_unlock(&g_bt_hw_lock);
			if (k) bt_notify_rx();
			return true;
		}
	}

	uint8_t ev[16];
	memset(ev, 0, sizeof(ev));
	ev[0] = 0x04u;
	ev[1] = 0x0eu;
	ev[3] = 0x01u;
	ev[4] = pkt[1];
	ev[5] = pkt[2];
	ev[6] = 0x00u;
	uint32_t ev_len;
	if (is_vendor) {
		ev[7] = (plen > 0u) ? params[0] : 0x00u;
		ev_len = 16u;
	} else if (op == 0x0c5au || op == 0x204au) {
		ev[7] = 0x00u;
		ev_len = 8u;
	} else {
		ev_len = 7u;
	}
	ev[2] = (uint8_t)(ev_len - 3u);

	lck_mtx_lock(&g_h4_lock);
	h4_ring_push_locked(ev, ev_len);
	g_st.s3_vsc_fake++;
	lck_mtx_unlock(&g_h4_lock);
	bt_notify_rx();
	return true;
}

static void
bt_stage3_tx_locked(const uint8_t *pkt, uint32_t len, bool *kicked_out)
{
	bool any_k = false;
	if (g_ibs_need_ack) {
		g_ibs_need_ack = false;
		static const uint8_t wake_ack = 0xfcu;
		bool k0 = false;
		(void)bt_uart_send_locked(&wake_ack, 1u, &k0);
		if (k0) any_k = true;
	}
	if (g_ibs_peer_asleep) {
		g_ibs_got_ack = false;
		static const uint8_t wake_ind = 0xfdu;
		bool k1 = false;
		(void)bt_uart_send_locked(&wake_ind, 1u, &k1);
		if (k1) any_k = true;
		for (int w = 0; w < 40 && !g_ibs_got_ack; w++) {
			bool kw = false;
			bt_uart_pull_locked(&kw);
			if (kw) any_k = true;
			if (g_ibs_got_ack) break;
			bt_sleep_us(500);
		}
		g_ibs_peer_asleep = false;
	}
	bool k2 = false;
	(void)bt_uart_send_locked(pkt, len, &k2);
	if (k2) any_k = true;
	if (g_ibs_need_ack) {
		g_ibs_need_ack = false;
		static const uint8_t wake_ack = 0xfcu;
		bool k3 = false;
		(void)bt_uart_send_locked(&wake_ack, 1u, &k3);
		if (k3) any_k = true;
	}
	if (kicked_out) *kicked_out = any_k;
}

bool
redwood_bt_sk_active(void)
{
	return __atomic_load_n(&g_bt_serving, __ATOMIC_ACQUIRE) != 0;
}

void
redwood_bt_sk_put(const uint8_t *p, uint32_t n)
{
	if (!p || n == 0 || !redwood_bt_sk_active()) return;
	for (uint32_t di = 0; di < n && g_st.dbg_tx_n < sizeof(g_st.dbg_tx); di++) g_st.dbg_tx[g_st.dbg_tx_n++] = p[di];
	g_st.s3_sk_tx += n;

	/* Reassemble HCI CMD (0x01) if split; pass ACL/SCO/ISO straight through */
	uint32_t off = 0;
	while (off < n) {
		if (g_tx_cmd_len == 0 && p[off] == 0x01u) {
			uint32_t rem = n - off;
			if (rem >= 4u && rem >= 4u + (uint32_t)p[off + 3u]) {
				uint32_t clen = 4u + (uint32_t)p[off + 3u];
				uint8_t cbuf[264];
				uint32_t mlen = clen < sizeof(cbuf) ? clen : (uint32_t)sizeof(cbuf);
				memcpy(cbuf, p + off, mlen);
				if (!bt_vsc_try_answer(cbuf, mlen)) {
					bool k = false;
					lck_mtx_lock(&g_bt_hw_lock);
					bt_stage3_tx_locked(cbuf, mlen, &k);
					lck_mtx_unlock(&g_bt_hw_lock);
					if (k) bt_notify_rx();
				}
				off += clen;
				continue;
			}
			/* Start buffering split command */
			uint32_t take = rem < sizeof(g_tx_cmd) ? rem : (uint32_t)sizeof(g_tx_cmd);
			memcpy(g_tx_cmd, p + off, take);
			g_tx_cmd_len = take;
			g_tx_cmd_want = (take >= 4u) ? (4u + (uint32_t)g_tx_cmd[3]) : 4u;
			off += take;
			continue;
		}
		if (g_tx_cmd_len > 0) {
			while (off < n && g_tx_cmd_len < g_tx_cmd_want && g_tx_cmd_len < sizeof(g_tx_cmd)) {
				g_tx_cmd[g_tx_cmd_len++] = p[off++];
				if (g_tx_cmd_len == 4u) g_tx_cmd_want = 4u + (uint32_t)g_tx_cmd[3];
			}
			if (g_tx_cmd_len >= g_tx_cmd_want) {
				uint32_t clen = g_tx_cmd_len;
				g_tx_cmd_len = 0;
				g_tx_cmd_want = 0;
				if (!bt_vsc_try_answer(g_tx_cmd, clen)) {
					bool k = false;
					lck_mtx_lock(&g_bt_hw_lock);
					bt_stage3_tx_locked(g_tx_cmd, clen, &k);
					lck_mtx_unlock(&g_bt_hw_lock);
					if (k) bt_notify_rx();
				}
			}
			continue;
		}
		/* Non-CMD (ACL 0x02 / SCO 0x03 / ISO 0x05): send remainder directly */
		bool k = false;
		lck_mtx_lock(&g_bt_hw_lock);
		bt_stage3_tx_locked(p + off, n - off, &k);
		lck_mtx_unlock(&g_bt_hw_lock);
		if (k) bt_notify_rx();
		break;
	}
}

uint32_t
redwood_bt_sk_take(uint8_t *p, uint32_t most)
{
	if (!p || most == 0) return 0;
	lck_mtx_lock(&g_h4_lock);
	uint32_t got = h4_ring_take_locked(p, most);
	g_st.s3_sk_rx += got;
	lck_mtx_unlock(&g_h4_lock);
	return got;
}

/* ---- Stage 1/2 Bringup helpers ---- */
static int
bt_wait_hci_event_locked(uint8_t *ev_out, uint32_t cap, uint32_t *len_out, uint32_t timeout_ms)
{
	uint64_t span, deadline;
	nanoseconds_to_absolutetime((uint64_t)timeout_ms * NSEC_PER_MSEC, &span);
	deadline = mach_absolute_time() + span;

	while (mach_absolute_time() <= deadline) {
		bt_uart_pull_locked(NULL);
		uint32_t skip = 0;
		while (skip < g_rx_len && g_rx_buf[skip] != 0x04u) skip++;
		if (skip > 0) {
			memmove(g_rx_buf, g_rx_buf + skip, g_rx_len - skip);
			g_rx_len -= skip;
		}
		if (g_rx_len >= 3u) {
			uint32_t flen = 3u + (uint32_t)g_rx_buf[2];
			if (g_rx_len >= flen) {
				uint32_t copy = flen < cap ? flen : cap;
				memcpy(ev_out, g_rx_buf, copy);
				*len_out = copy;
				memmove(g_rx_buf, g_rx_buf + flen, g_rx_len - flen);
				g_rx_len -= flen;
				return 0;
			}
		}
		bt_sleep_us(500);
	}
	return ETIMEDOUT;
}

static int
bt_hci_cmd_locked(const uint8_t *cmd, uint32_t cmd_len, uint16_t expect_op,
                  uint8_t *ev_out, uint32_t cap, uint32_t *len_out, uint32_t timeout_ms)
{
	int err = bt_uart_send_locked(cmd, cmd_len, NULL);
	if (err) return err;
	uint64_t span, deadline;
	nanoseconds_to_absolutetime((uint64_t)timeout_ms * NSEC_PER_MSEC, &span);
	deadline = mach_absolute_time() + span;
	while (mach_absolute_time() <= deadline) {
		uint32_t elen = 0;
		err = bt_wait_hci_event_locked(ev_out, cap, &elen, 200u);
		if (err == ETIMEDOUT) continue;
		if (err) return err;
		if (elen >= 6u && ev_out[1] == 0x0eu && bt_le16(ev_out + 4) == expect_op) {
			*len_out = elen;
			return 0;
		}
	}
	return ETIMEDOUT;
}

static int
bt_read_file(const char *path, uint8_t **buf_out, uint32_t *size_out, uint32_t max_sz)
{
	vfs_context_t ctx = vfs_context_current();
	vnode_t vp = NULL;
	int err = vnode_open(path, FREAD, 0, 0, &vp, ctx);
	if (err) return err;
	struct vnode_attr va;
	VATTR_INIT(&va);
	VATTR_WANTED(&va, va_data_size);
	err = vnode_getattr(vp, &va, ctx);
	if (err || !VATTR_IS_SUPPORTED(&va, va_data_size) || va.va_data_size == 0 || va.va_data_size > max_sz) {
		vnode_close(vp, FREAD, ctx);
		return err ? err : EINVAL;
	}
	uint32_t sz = (uint32_t)va.va_data_size;
	uint8_t *buf = kalloc_data(sz, Z_WAITOK);
	if (!buf) { vnode_close(vp, FREAD, ctx); return ENOMEM; }
	int resid = 0;
	err = vn_rdwr(UIO_READ, vp, (caddr_t)buf, (int)sz, 0, UIO_SYSSPACE, 0,
	    vfs_context_ucred(ctx), &resid, vfs_context_proc(ctx));
	vnode_close(vp, FREAD, ctx);
	if (err || resid != 0) { kfree_data(buf, sz); return err ? err : EIO; }
	*buf_out = buf;
	*size_out = sz;
	return 0;
}

static int
bt_download_tlv_locked(const char *path, bool is_patch, uint32_t *segs_out)
{
	uint8_t *fw = NULL;
	uint32_t fw_sz = 0;
	int err = bt_read_file(path, &fw, &fw_sz, 512u * 1024u);
	if (err) { bt_set_msg("read %s failed err=%d", path, err); return err; }
	if (fw_sz < 16u) { kfree_data(fw, fw_sz); return EINVAL; }

	uint8_t dnld_mode = is_patch ? fw[14] : QCA_SKIP_EVT_NONE;
	if (!is_patch && fw_sz > 20u) {
		uint32_t pos = (fw[0] == 0x04u && fw[4] == 0x02u) ? 8u : 4u;
		uint32_t sub_end = fw_sz;
		if (fw[0] == 0x04u && fw[4] == 0x02u) {
			uint32_t slen = (uint32_t)fw[5] | ((uint32_t)fw[6] << 8) | ((uint32_t)fw[7] << 16);
			if (8u + slen <= fw_sz) sub_end = 8u + slen;
		}
		while (pos + 12u <= sub_end) {
			uint16_t tid = bt_le16(fw + pos);
			uint16_t tlen = bt_le16(fw + pos + 2u);
			if (pos + 12u + tlen > sub_end) break;
			uint8_t *td = fw + pos + 12u;
			if (tid == 2u && tlen == 6u) {
				/* Set non-zero BD_ADDR in wire (LSB-first) order */
				for (int i = 0; i < 6; i++) td[i] = g_default_bd_display[5 - i];
			} else if (tid == 17u && tlen >= 3u) {
				td[0] &= (uint8_t)~0x80u; /* disable IBS */
				/* QCA6490/WCN6855 (soc_type >= WCN3991): UART baudrate is at td[1] */
				td[1] = (g_st.baud == 3200000u) ? 0x11u : ((g_st.baud == 3000000u) ? 0x0eu : 0x00u);
			} else if (tid == 27u && tlen >= 1u) {
				td[0] = 0x00u; if (tlen >= 2u) td[1] = 0x00u; /* disable deep sleep */
			}
			pos += 12u + tlen;
		}
	}

	uint8_t pkt[6u + QCA_MAX_TLV_SEG];
	uint8_t ev[64];
	uint32_t sent = 0, segs = 0;
	while (sent < fw_sz) {
		uint32_t piece = fw_sz - sent;
		if (piece > QCA_MAX_TLV_SEG) piece = QCA_MAX_TLV_SEG;
		bool is_last = (sent + piece == fw_sz) || (piece < QCA_MAX_TLV_SEG);

		pkt[0] = 0x01u; pkt[1] = 0x00u; pkt[2] = 0xfcu;
		pkt[3] = (uint8_t)(2u + piece);
		pkt[4] = 0x1eu;
		pkt[5] = (uint8_t)piece;
		memcpy(pkt + 6u, fw + sent, piece);

		err = bt_uart_send_locked(pkt, 6u + piece, NULL);
		if (err) { bt_set_msg("send %s seg %u err=%d", path, segs, err); break; }
		if (dnld_mode == QCA_SKIP_EVT_NONE || is_last) {
			uint32_t elen = 0;
			uint64_t span, deadline;
			nanoseconds_to_absolutetime(4000ULL * NSEC_PER_MSEC, &span);
			deadline = mach_absolute_time() + span;
			bool got_ack = false;
			while (mach_absolute_time() <= deadline) {
				int r = bt_wait_hci_event_locked(ev, sizeof(ev), &elen, 300u);
				if (r == ETIMEDOUT) continue;
				if (r) { err = r; break; }
				if (elen >= 4u && (ev[1] == 0xffu || (ev[1] == 0x0eu && bt_le16(ev + 4) == 0xfc00u))) {
					got_ack = true;
					if (ev[1] == 0xffu && (dnld_mode == QCA_SKIP_EVT_NONE || dnld_mode == QCA_SKIP_EVT_VSE)) {
						(void)bt_wait_hci_event_locked(ev, sizeof(ev), &elen, 50u);
					}
					break;
				}
			}
			if (!got_ack) { err = ETIMEDOUT; bt_set_msg("ack timeout %s seg %u", path, segs); break; }
		}
		sent += piece;
		segs++;
	}
	kfree_data(fw, fw_sz);
	*segs_out = segs;
	return err;
}

static int
bt_bringup(int mode)
{
	/* Stop Stage 3 pump during bringup */
	__atomic_store_n(&g_bt_serving, 0u, __ATOMIC_RELEASE);
	for (int i = 0; i < 40 && __atomic_load_n(&g_bt_pump_running, __ATOMIC_ACQUIRE) != 0; i++) {
		bt_sleep_ms(5);
	}

	lck_mtx_lock(&g_bt_hw_lock);
	strlcpy(g_st.state, "probing", sizeof(g_st.state));
	g_st.err = 0;
	g_st.tx_bytes = 0;
	g_st.rx_bytes = 0;
	g_st.fw_segs = 0;
	g_st.nvm_segs = 0;

	int err = odin_rpmh_qca6490_power(false);
	if (err) {
		bt_set_msg("RPMh failed err=%d (%s)", err, odin_rpmh_diag);
		goto fail;
	}
	err = bt_map_mmio();
	if (err) goto fail;
	bt_tlmm_config();
	err = bt_gcc_enable_clks();
	if (err) goto fail;
	err = bt_geni_init();
	if (err) goto fail;

	/* QCA6490 power-on via BT_EN GPIO 65 (no WCN3990 0x00 pulse) */
	bt_geni_set_flow(true);
	bt_qca6490_toggle_bt_en();
	bt_geni_set_flow(false);
	bt_sleep_ms(30);
	bt_uart_drain_locked();

	/* EDL_PATCH_VER_REQ (0xFC00 / 0x19) */
	static const uint8_t ver_cmd[5] = { 0x01, 0x00, 0xfc, 0x01, 0x19 };
	uint8_t ev[64];
	uint32_t elen = 0;
	bool got_ver = false;
	for (int attempt = 0; attempt < 5 && !got_ver; attempt++) {
		err = bt_uart_send_locked(ver_cmd, sizeof(ver_cmd), NULL);
		if (err) break;
		for (int e = 0; e < 6; e++) {
			int r = bt_wait_hci_event_locked(ev, sizeof(ev), &elen, 500u);
			if (r) break;
			if (ev[1] == 0x0eu && elen >= 21u && bt_le16(ev + 4) == 0xfc00u && ev[6] == 0x00u && ev[7] == 0x19u) {
				/* QCA6490 / WCN6855 (soc_type >= WCN3991): Command Complete 0x0E payload */
				g_st.product_id = bt_le32(ev + 9);
				g_st.patch_ver  = bt_le16(ev + 13);
				g_st.rom_ver    = bt_le16(ev + 15);
				g_st.soc_id     = bt_le32(ev + 17);
				got_ver = true;
				break;
			} else if (ev[1] == 0xffu && elen >= 13u && ev[3] == 0x00u && (ev[4] == 0x02u || ev[4] == 0x19u)) {
				g_st.product_id = bt_le32(ev + 5);
				g_st.patch_ver  = bt_le16(ev + 9);
				g_st.rom_ver    = bt_le16(ev + 11);
				g_st.soc_id     = (elen >= 17u) ? bt_le32(ev + 13) : g_st.product_id;
				got_ver = true;
				(void)bt_wait_hci_event_locked(ev, sizeof(ev), &elen, 50u);
				break;
			}
		}
		if (!got_ver) { bt_sleep_ms(100); bt_uart_drain_locked(); }
	}
	if (!got_ver) {
		bt_set_msg("EDL_PATCH_VER_REQ failed rx=%u sw_ctrl=%u", g_st.rx_bytes, g_st.sw_ctrl);
		err = EPROTO;
		goto fail;
	}
	uint32_t soc_ver = (g_st.soc_id << 16) | (uint32_t)g_st.rom_ver;
	g_st.rom_byte = (uint8_t)(((soc_ver & 0x00000f00u) >> 4) | (soc_ver & 0x0000000fu));
	if (mode == 2) {
		strlcpy(g_st.state, "probed", sizeof(g_st.state));
		lck_mtx_unlock(&g_bt_hw_lock);
		return 0;
	}

	/* Switch to 3.2 Mbps (mode==3); mode==1 stays at 115200 for diagnostic fallback */
	if (mode == 3) {
		static const uint8_t baud_cmd[5] = { 0x01, 0x48, 0xfc, 0x01, 0x11 };
		bt_geni_set_flow(true);
		if (bt_uart_send_locked(baud_cmd, sizeof(baud_cmd), NULL) == 0) {
			bt_sleep_ms(20);
			(void)bt_geni_set_baud(3200000u);
		}
		bt_geni_set_flow(false);
		bt_sleep_ms(20);
		bt_uart_drain_locked();
	}

	strlcpy(g_st.state, "loading_fw", sizeof(g_st.state));
	char fw_path[96], nvm_path[96];
	snprintf(g_st.fw_file, sizeof(g_st.fw_file), "hpbtfw%02x.tlv", g_st.rom_byte);
	snprintf(fw_path, sizeof(fw_path), "/private/var/local/fw/bt/%s", g_st.fw_file);
	err = bt_download_tlv_locked(fw_path, true, &g_st.fw_segs);
	if (err) goto fail;
	bt_sleep_ms(20);

	/* Query QCA6490 Board ID (EDL_GET_BID_REQ_CMD 0xFC00 / 0x23 -> Command Complete 0x0E) */
	g_st.board_id = 0;
	static const uint8_t bid_cmd[5] = { 0x01, 0x00, 0xfc, 0x01, 0x23 };
	if (bt_uart_send_locked(bid_cmd, sizeof(bid_cmd), NULL) == 0) {
		for (int e = 0; e < 4; e++) {
			if (bt_wait_hci_event_locked(ev, sizeof(ev), &elen, 400u) != 0) break;
			if (ev[1] == 0x0eu && elen >= 11u && bt_le16(ev + 4) == 0xfc00u && ev[6] == 0x00u && ev[7] == 0x23u) {
				g_st.board_id = (uint16_t)(((uint16_t)ev[9] << 8) | ev[10]);
				break;
			} else if (ev[1] == 0xffu && elen >= 8u && ev[3] == 0x00u && ev[4] == 0x23u) {
				g_st.board_id = (uint16_t)(((uint16_t)ev[6] << 8) | ev[7]);
				(void)bt_wait_hci_event_locked(ev, sizeof(ev), &elen, 50u);
				break;
			}
		}
	}
	const char *gf_var = ((g_st.soc_id & 0x0000ff00u) == 0x00001200u) ? "g" : "";
	char nvm_cands[4][32];
	unsigned ncands = 0;
	if (g_st.board_id != 0u && g_st.board_id != 0xffffu) {
		snprintf(nvm_cands[ncands++], 32, "hpnv%02x%s.b%02x", g_st.rom_byte, gf_var, g_st.board_id);
		snprintf(nvm_cands[ncands++], 32, "hpnv%02x%s.%02x", g_st.rom_byte, gf_var, g_st.board_id);
	}
	snprintf(nvm_cands[ncands++], 32, "hpnv%02x%s.bin", g_st.rom_byte, gf_var);
	if (gf_var[0] != 0) {
		snprintf(nvm_cands[ncands++], 32, "hpnv%02x.bin", g_st.rom_byte);
	}
	err = ENOENT;
	for (unsigned ci = 0; ci < ncands; ci++) {
		strlcpy(g_st.nvm_file, nvm_cands[ci], sizeof(g_st.nvm_file));
		snprintf(nvm_path, sizeof(nvm_path), "/private/var/local/fw/bt/%s", g_st.nvm_file);
		err = bt_download_tlv_locked(nvm_path, false, &g_st.nvm_segs);
		if (err == 0 || err != ENOENT) break;
	}
	if (err) goto fail;

	strlcpy(g_st.state, "hci_reset", sizeof(g_st.state));
	bt_sleep_ms(50);
	bt_uart_drain_locked();

	static const uint8_t reset_cmd[4] = { 0x01, 0x03, 0x0c, 0x00 };
	err = ETIMEDOUT;
	for (int attempt = 0; attempt < 3; attempt++) {
		err = bt_hci_cmd_locked(reset_cmd, sizeof(reset_cmd), 0x0c03u, ev, sizeof(ev), &elen, 1000u);
		if (err == 0 && elen >= 7u && ev[6] == 0x00u) break;
		bt_sleep_ms(100);
	}
	if (err) { bt_set_msg("HCI_RESET failed err=%d", err); goto fail; }

	/* Disable Qualcomm SoC UART diagnostic logging spam (QCA_DISABLE_LOGGING 0xFC17 / 0x14 0x00) */
	static const uint8_t nolog_cmd[6] = { 0x01, 0x17, 0xfc, 0x02, 0x14, 0x00 };
	(void)bt_hci_cmd_locked(nolog_cmd, sizeof(nolog_cmd), 0xfc17u, ev, sizeof(ev), &elen, 500u);

	static const uint8_t lver_cmd[4] = { 0x01, 0x01, 0x10, 0x00 };
	if (bt_hci_cmd_locked(lver_cmd, sizeof(lver_cmd), 0x1001u, ev, sizeof(ev), &elen, 1000u) == 0 && elen >= 15u) {
		g_st.hci_ver = ev[7];
		g_st.hci_rev = bt_le16(ev + 8);
		g_st.lmp_ver = ev[10];
		g_st.mfg     = bt_le16(ev + 11);
		g_st.lmp_sub = bt_le16(ev + 13);
	}

	/* Set deterministic non-zero BD_ADDR via QCA_SET_BDADDR (0xFC14) */
	uint8_t set_bda[10] = { 0x01, 0x14, 0xfc, 0x06,
	    g_default_bd_display[5], g_default_bd_display[4], g_default_bd_display[3],
	    g_default_bd_display[2], g_default_bd_display[1], g_default_bd_display[0] };
	(void)bt_hci_cmd_locked(set_bda, sizeof(set_bda), 0xfc14u, ev, sizeof(ev), &elen, 500u);

	static const uint8_t bda_cmd[4] = { 0x01, 0x09, 0x10, 0x00 };
	if (bt_hci_cmd_locked(bda_cmd, sizeof(bda_cmd), 0x1009u, ev, sizeof(ev), &elen, 1000u) == 0 && elen >= 13u && ev[6] == 0x00u) {
		memcpy(g_st.bd_addr, ev + 7, 6u);
		uint8_t disp[6];
		for (int i = 0; i < 6; i++) disp[i] = g_st.bd_addr[5 - i];
		if (disp[0] | disp[1] | disp[2] | disp[3] | disp[4] | disp[5]) {
			RedwoodBTSetAddress(disp);
		}
	}

	lck_mtx_lock(&g_h4_lock);
	h4_ring_reset_locked();
	lck_mtx_unlock(&g_h4_lock);

	__atomic_store_n(&g_bt_serving, 1u, __ATOMIC_RELEASE);
	strlcpy(g_st.state, "ready", sizeof(g_st.state));
	bt_set_msg("READY! baud=%u fw=%s(%u) nvm=%s(%u) hci=%u mfg=%u bd=%02x:%02x:%02x:%02x:%02x:%02x",
	    g_st.baud, g_st.fw_file, g_st.fw_segs, g_st.nvm_file, g_st.nvm_segs,
	    g_st.hci_ver, g_st.mfg,
	    g_st.bd_addr[5], g_st.bd_addr[4], g_st.bd_addr[3],
	    g_st.bd_addr[2], g_st.bd_addr[1], g_st.bd_addr[0]);
	lck_mtx_unlock(&g_bt_hw_lock);

	bt_start_pump_if_needed();
	return 0;

fail:
	g_st.err = err;
	strlcpy(g_st.state, "error", sizeof(g_st.state));
	lck_mtx_unlock(&g_bt_hw_lock);
	return err;
}

/* ---- PF_SYSTEM kctl com.apple.uart.sk.bluetooth & /dev/uart.bluetooth ---- */
static errno_t
bt_kctl_connect(__unused kern_ctl_ref ref, struct sockaddr_ctl *sac, void **unitinfo)
{
	lck_mtx_lock(&g_h4_lock);
	g_bt_kctl_unit = sac->sc_unit;
	h4_ring_reset_locked();
	__atomic_store_n(&g_bt_kctl_up, 1u, __ATOMIC_RELEASE);
	g_st.s3_kctl_conns++;
	lck_mtx_unlock(&g_h4_lock);
	*unitinfo = NULL;
	printf("polaris_bt: bluetoothd connected to com.apple.uart.sk.bluetooth (conn #%u)\n", g_st.s3_kctl_conns);
	return 0;
}

static errno_t
bt_kctl_disconnect(__unused kern_ctl_ref ref, u_int32_t unit, __unused void *unitinfo)
{
	lck_mtx_lock(&g_h4_lock);
	if (unit == g_bt_kctl_unit) {
		g_bt_kctl_unit = 0;
		__atomic_store_n(&g_bt_kctl_up, 0u, __ATOMIC_RELEASE);
		h4_ring_reset_locked();
	}
	lck_mtx_unlock(&g_h4_lock);
	return 0;
}

static errno_t
bt_kctl_send(__unused kern_ctl_ref ref, __unused u_int32_t unit, __unused void *unitinfo, mbuf_t m, __unused int flags)
{
	uint8_t buf[512];
	size_t mlen = mbuf_pkthdr_len(m), off = 0;
	while (off < mlen) {
		size_t chunk = (mlen - off > sizeof(buf)) ? sizeof(buf) : (mlen - off);
		if (mbuf_copydata(m, off, chunk, buf) != 0) break;
		redwood_bt_sk_put(buf, (uint32_t)chunk);
		off += chunk;
	}
	mbuf_freem(m);
	return 0;
}

static errno_t
bt_kctl_setopt(__unused kern_ctl_ref ref, __unused u_int32_t unit, __unused void *unitinfo, int opt, void *data, size_t len)
{
	if (data && len >= sizeof(g_bt_termios) &&
	    ((uint32_t)opt == (uint32_t)TIOCSETA || (uint32_t)opt == (uint32_t)TIOCSETAW || (uint32_t)opt == (uint32_t)TIOCSETAF)) {
		memcpy(&g_bt_termios, data, sizeof(g_bt_termios));
		g_bt_termios_set = true;
	}
	return 0;
}

static errno_t
bt_kctl_getopt(__unused kern_ctl_ref ref, __unused u_int32_t unit, __unused void *unitinfo, int opt, void *data, size_t *len)
{
	if (data && len) {
		bzero(data, *len);
		if ((opt & 0xffff) == 0x5412 && *len >= 16u) {
			(void)hakios_btsk_uuid(data);
		} else if ((uint32_t)opt == (uint32_t)TIOCGETA && *len >= sizeof(g_bt_termios)) {
			if (!g_bt_termios_set) {
				bzero(&g_bt_termios, sizeof(g_bt_termios));
				g_bt_termios.c_cflag = 0x0003cb00ULL;
				g_bt_termios.c_ispeed = 115200ULL;
				g_bt_termios.c_ospeed = 115200ULL;
			}
			memcpy(data, &g_bt_termios, sizeof(g_bt_termios));
		}
	}
	return 0;
}

static int bt_cdev_open(dev_t dev __unused, int flags __unused, int devtype __unused, struct proc *p __unused) { return 0; }
static int bt_cdev_close(dev_t dev __unused, int flags __unused, int devtype __unused, struct proc *p __unused) { return 0; }
static int bt_cdev_ioctl(dev_t dev __unused, u_long cmd __unused, caddr_t data __unused, int flag __unused, struct proc *p __unused) { return 0; }

static struct cdevsw g_bt_cdevsw = {
	.d_open     = bt_cdev_open,
	.d_close    = bt_cdev_close,
	.d_read     = eno_rdwrt,
	.d_write    = eno_rdwrt,
	.d_ioctl    = bt_cdev_ioctl,
	.d_stop     = eno_stop,
	.d_reset    = eno_reset,
	.d_ttys     = NULL,
	.d_select   = eno_select,
	.d_mmap     = eno_mmap,
	.d_strategy = eno_strat,
	.d_reserved_1 = eno_getc,
	.d_reserved_2 = eno_putc,
	.d_type     = 0,
};

static void
odin_bt_autostart_thread(void *param __unused, wait_result_t wr __unused)
{
	delay_for_interval(8u, NSEC_PER_SEC);
	if (__atomic_exchange_n(&g_bt_busy, 1u, __ATOMIC_ACQUIRE) == 0u) {
		if (strcmp(g_st.state, "idle") == 0) {
			printf("polaris_bt: auto-bringup QCA6490 (3.2 Mbps)...\n");
			(void)bt_bringup(3);
		}
		__atomic_store_n(&g_bt_busy, 0u, __ATOMIC_RELEASE);
	}
}

void
polaris_bt_plumbing_init(void)
{
	if (g_plumbing_done) return;
	g_plumbing_done = true;

	/* Zero hardware writes at boot: only publish /dev/uart.bluetooth, kctl, Skywalk kpipe, and IOKit nub */
	g_bt_cdev_major = cdevsw_add(-1, &g_bt_cdevsw);
	if (g_bt_cdev_major >= 0) {
		devfs_make_node(makedev(g_bt_cdev_major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "uart.bluetooth");
	}
	hakios_btsk_start();

	struct kern_ctl_reg reg;
	bzero(&reg, sizeof(reg));
	strlcpy(reg.ctl_name, "com.apple.uart.sk.bluetooth", sizeof(reg.ctl_name));
	reg.ctl_flags      = CTL_FLAG_REG_SOCK_STREAM;
	reg.ctl_sendsize   = 64u * 1024u;
	reg.ctl_recvsize   = 64u * 1024u;
	reg.ctl_connect    = bt_kctl_connect;
	reg.ctl_disconnect = bt_kctl_disconnect;
	reg.ctl_send       = bt_kctl_send;
	reg.ctl_setopt     = bt_kctl_setopt;
	reg.ctl_getopt     = bt_kctl_getopt;
	(void)ctl_register(&reg, &g_bt_kctl_ref);

	RedwoodBTStart("uart.bluetooth", g_default_bd_display);
	printf("polaris_bt: plumbing ready (/dev/uart.bluetooth + com.apple.uart.sk.bluetooth + IOKit bluetooth)\n");

	thread_t ath = NULL;
	if (kernel_thread_start(odin_bt_autostart_thread, NULL, &ath) == KERN_SUCCESS && ath) {
		thread_deallocate(ath);
	}
}

/* ---- Sysctls ---- */
static bool g_bt_armed = true;

static int
bt_diag_step(int step)
{
	lck_mtx_lock(&g_bt_hw_lock);
	int err = 0;
	if (step == 10) {
		/* Safe read-only probe: RPMh + map + read GCC/DFS/TLMM */
		err = odin_rpmh_qca6490_power(false);
		if (!err) err = bt_map_mmio();
		if (!err) {
			uint32_t vote = bt_rd32(g_gcc_va + GCC_QUP0_VOTE_OFF);
			uint32_t m = bt_rd32(g_gcc_va + GCC_QUP0_M_AHB_CBCR);
			uint32_t sb = bt_rd32(g_gcc_va + GCC_QUP0_S_AHB_CBCR);
			uint32_t c = bt_rd32(g_gcc_va + GCC_QUP0_S6_CBCR);
			uint32_t w = bt_rd32(g_gcc_va + GCC_QUP2_CORE_CBCR);
			uint32_t x = bt_rd32(g_gcc_va + GCC_QUP2_CORE_2X_CBCR);
			uint32_t rcg = bt_rd32(g_gcc_va + GCC_QUP0_S6_RCG);
			uint32_t cfg = bt_rd32(g_gcc_va + GCC_QUP0_S6_RCG + 4UL);
			uint32_t dfs = bt_rd32(g_gcc_va + GCC_QUP0_S6_RCG + 0x14UL);
			strlcpy(g_st.state, "diag10", sizeof(g_st.state));
			bt_set_msg("v=%#x m=%#x s=%#x c=%#x w=%#x x=%#x rcg=%#x/%#x dfs=%#x",
			    vote, m, sb, c, w, x, rcg, cfg, dfs);
		} else {
			bt_set_msg("diag10 err=%d (%s)", err, odin_rpmh_diag);
		}
	} else if (step == 11) {
		/* Vote GCC Wrap2 clocks + read CBCRs + configure TLMM pins */
		err = bt_map_mmio();
		if (!err) {
			bt_tlmm_config();
			uint32_t v = bt_rd32(g_gcc_va + GCC_QUP0_VOTE_OFF);
			bt_wr32(g_gcc_va + GCC_QUP0_VOTE_OFF, v | GCC_QUP0_VOTE_BITS);
			bt_sleep_us(500);
			uint32_t m = bt_rd32(g_gcc_va + GCC_QUP0_M_AHB_CBCR);
			uint32_t sb = bt_rd32(g_gcc_va + GCC_QUP0_S_AHB_CBCR);
			uint32_t c = bt_rd32(g_gcc_va + GCC_QUP0_S6_CBCR);
			uint32_t w = bt_rd32(g_gcc_va + GCC_QUP2_CORE_CBCR);
			uint32_t x = bt_rd32(g_gcc_va + GCC_QUP2_CORE_2X_CBCR);
			strlcpy(g_st.state, "diag11", sizeof(g_st.state));
			bt_set_msg("post-vote v=%#x m=%#x s=%#x c=%#x w=%#x x=%#x",
			    bt_rd32(g_gcc_va + GCC_QUP0_VOTE_OFF), m, sb, c, w, x);
		}
	} else if (step == 12) {
		/* Set SE2 RCG (7.3728MHz) if DFS==0, or dump DFS table if DFS==1 */
		err = bt_map_mmio();
		if (!err) {
			uint32_t dfs = bt_rd32(g_gcc_va + GCC_QUP0_S6_RCG + 0x14UL);
			if ((dfs & 1u) == 0u) {
				err = bt_gcc_set_rcg(384u, 15625u);
				uint32_t c = bt_rd32(g_gcc_va + GCC_QUP0_S6_CBCR);
				strlcpy(g_st.state, "diag12", sizeof(g_st.state));
				bt_set_msg("rcg err=%d c=%#x rcg=%#x cfg=%#x",
				    err, c, bt_rd32(g_gcc_va + GCC_QUP0_S6_RCG), bt_rd32(g_gcc_va + GCC_QUP0_S6_RCG + 4UL));
			} else {
				uint32_t d0 = bt_rd32(g_gcc_va + GCC_QUP0_S6_RCG + 0x1cUL);
				uint32_t d1 = bt_rd32(g_gcc_va + GCC_QUP0_S6_RCG + 0x20UL);
				uint32_t d2 = bt_rd32(g_gcc_va + GCC_QUP0_S6_RCG + 0x24UL);
				uint32_t d3 = bt_rd32(g_gcc_va + GCC_QUP0_S6_RCG + 0x28UL);
				strlcpy(g_st.state, "diag12", sizeof(g_st.state));
				bt_set_msg("DFS=1 d0=%#x d1=%#x d2=%#x d3=%#x", d0, d1, d2, d3);
			}
		}
	} else if (step == 13) {
		err = bt_map_mmio();
		if (!err) {
			g_st.se_fw = bt_rd32(g_se6_va + SE_GENI_FW_REVISION_RO);
			g_st.se_proto = (g_st.se_fw >> 8) & 0xffu;
			g_st.qup_ver = bt_rd32(g_wrap_va + 0x04UL);
			uint32_t fdis = bt_rd32(g_se6_va + SE_GENI_FIFO_DISABLE);
			uint32_t st = bt_rd32(g_se6_va + SE_GENI_STATUS);
			uint32_t dma = bt_rd32(g_se6_va + SE_GENI_DMA_MODE_EN);
			uint32_t irq = bt_rd32(g_se6_va + SE_IRQ_EN);
			uint32_t miq = bt_rd32(g_se6_va + SE_GENI_M_IRQ_EN);
			uint32_t siq = bt_rd32(g_se6_va + SE_GENI_S_IRQ_EN);
			strlcpy(g_st.state, "diag13", sizeof(g_st.state));
			bt_set_msg("fw=%#x w=%#x fdis=%#x st=%#x dma=%#x irq=%#x/%#x/%#x",
			    g_st.se_fw, g_st.qup_ver, fdis, st, dma, irq, miq, siq);
		}
	} else if (step == 14) {
		err = bt_geni_init();
		strlcpy(g_st.state, err ? "diag14_err" : "diag14", sizeof(g_st.state));
		bt_set_msg("geni_init err=%d baud=%u tx=%u rx=%u os=%u",
		    err, g_st.baud, g_st.tx_depth, g_st.rx_depth, g_st.oversamp);
	} else if (step == 15) {
		bt_geni_set_flow(true);
		bt_qca6490_toggle_bt_en();
		bt_geni_set_flow(false);
		bt_sleep_ms(30);
		bt_uart_drain_locked();
		strlcpy(g_st.state, "diag15", sizeof(g_st.state));
		bt_set_msg("BT_EN toggled sw_ctrl=%u rx_drained=%u", g_st.sw_ctrl, g_st.rx_bytes);
	} else if (step == 16) {
		static const uint8_t ver_cmd[5] = { 0x01, 0x00, 0xfc, 0x01, 0x19 };
		uint8_t ev[64];
		uint32_t elen = 0;
		bool got = false;
		for (int a = 0; a < 3 && !got; a++) {
			err = bt_uart_send_locked(ver_cmd, sizeof(ver_cmd), NULL);
			if (err) break;
			for (int e = 0; e < 4; e++) {
				int r = bt_wait_hci_event_locked(ev, sizeof(ev), &elen, 500u);
				if (r) break;
				if (ev[1] == 0x0eu && elen >= 21u && bt_le16(ev + 4) == 0xfc00u && ev[6] == 0x00u && ev[7] == 0x19u) {
					g_st.product_id = bt_le32(ev + 9);
					g_st.patch_ver = bt_le16(ev + 13);
					g_st.rom_ver = bt_le16(ev + 15);
					g_st.soc_id = bt_le32(ev + 17);
					uint32_t sv = (g_st.soc_id << 16) | (uint32_t)g_st.rom_ver;
					g_st.rom_byte = (uint8_t)(((sv & 0x0f00u) >> 4) | (sv & 0x0fu));
					got = true;
					break;
				}
			}
		}
		strlcpy(g_st.state, got ? "diag16_ok" : "diag16_fail", sizeof(g_st.state));
		bt_set_msg("ver got=%u err=%d soc=%#x rom=%#x tx=%u rx=%u",
		    got, err, g_st.soc_id, g_st.rom_ver, g_st.tx_bytes, g_st.rx_bytes);
	} else if (step == 20) {
		uint32_t p0 = bt_rd32(g_se6_va + SE_HW_PARAM_0);
		uint32_t p1 = bt_rd32(g_se6_va + SE_HW_PARAM_1);
		uint32_t cgc = bt_rd32(g_se6_va + SE_GENI_CGC_CTRL);
		uint32_t dgc = bt_rd32(g_se6_va + SE_DMA_GENERAL_CFG);
		uint32_t out = bt_rd32(g_se6_va + SE_GENI_OUTPUT_CTRL);
		uint32_t gsi = bt_rd32(g_se6_va + SE_GSI_EVENT_EN);
		g_st.oversamp = (g_st.qup_ver >= 0x20050000u) ? 16u : 32u;
		g_st.tx_depth = ((p0 >> 16) & 0x3fu) ?: 16u;
		g_st.rx_depth = ((p1 >> 16) & 0x3fu) ?: 16u;
		strlcpy(g_st.state, "diag20", sizeof(g_st.state));
		bt_set_msg("p0=%#x p1=%#x cgc=%#x dgc=%#x out=%#x gsi=%#x", p0, p1, cgc, dgc, out, gsi);
	} else if (step == 21) {
		bt_wr32(g_se6_va + SE_GENI_M_IRQ_EN, 0u);
		bt_wr32(g_se6_va + SE_GENI_S_IRQ_EN, 0u);
		bt_wr32(g_se6_va + SE_GENI_M_IRQ_CLEAR, 0xffffffffu);
		bt_wr32(g_se6_va + SE_GENI_S_IRQ_CLEAR, 0xffffffffu);
		bt_wr32(g_se6_va + SE_GENI_DMA_MODE_EN, 0u);
		strlcpy(g_st.state, "diag21", sizeof(g_st.state));
		bt_set_msg("wr m/s_irq+dma OK miq=%#x siq=%#x",
		    bt_rd32(g_se6_va + SE_GENI_M_IRQ_EN), bt_rd32(g_se6_va + SE_GENI_S_IRQ_EN));
	} else if (step == 22) {
		bt_wr32(g_se6_va + SE_GSI_EVENT_EN, 0u);
		bt_wr32(g_se6_va + SE_IRQ_EN, 0u);
		bt_wr32(g_se6_va + SE_DMA_GENERAL_CFG, bt_rd32(g_se6_va + SE_DMA_GENERAL_CFG) | 0xfu);
		strlcpy(g_st.state, "diag22", sizeof(g_st.state));
		bt_set_msg("wr 0xe18/e1c/e30 OK irq=%#x dgc=%#x",
		    bt_rd32(g_se6_va + SE_IRQ_EN), bt_rd32(g_se6_va + SE_DMA_GENERAL_CFG));
	} else if (step == 23) {
		bt_wr32(g_se6_va + SE_GENI_CGC_CTRL, bt_rd32(g_se6_va + SE_GENI_CGC_CTRL) | 0x7fu);
		bt_wr32(g_se6_va + SE_GENI_OUTPUT_CTRL, 0x7fu);
		bt_wr32(g_se6_va + SE_GENI_FORCE_DEFAULT, 1u);
		strlcpy(g_st.state, "diag23", sizeof(g_st.state));
		bt_set_msg("wr cgc/out/fdef OK cgc=%#x out=%#x",
		    bt_rd32(g_se6_va + SE_GENI_CGC_CTRL), bt_rd32(g_se6_va + SE_GENI_OUTPUT_CTRL));
	} else if (step == 24) {
		uint32_t cfg[4];
		for (unsigned i = 0; i < 4u; i++) cfg[i] = ((8u * i) << 5) | (7u << 1);
		cfg[3] |= 1u;
		bt_wr32(g_se6_va + SE_GENI_TX_PACKING_CFG0, cfg[0] | (cfg[1] << 10));
		bt_wr32(g_se6_va + SE_GENI_TX_PACKING_CFG1, cfg[2] | (cfg[3] << 10));
		bt_wr32(g_se6_va + SE_GENI_RX_PACKING_CFG0, cfg[0] | (cfg[1] << 10));
		bt_wr32(g_se6_va + SE_GENI_RX_PACKING_CFG1, cfg[2] | (cfg[3] << 10));
		bt_wr32(g_se6_va + SE_GENI_BYTE_GRAN, 0u);
		uint32_t rfr_wm = g_st.rx_depth > 4u ? (g_st.rx_depth - 2u) : 14u;
		bt_wr32(g_se6_va + SE_GENI_RX_WATERMARK, 2u);
		bt_wr32(g_se6_va + SE_GENI_RX_RFR_WM, rfr_wm);
		bt_wr32(g_se6_va + SE_UART_LOOPBACK_CFG, 0u);
		bt_wr32(g_se6_va + SE_UART_TX_TRANS_CFG, 0u);
		bt_wr32(g_se6_va + SE_UART_TX_PARITY_CFG, 0u);
		bt_wr32(g_se6_va + SE_UART_RX_TRANS_CFG, 0u);
		bt_wr32(g_se6_va + SE_UART_RX_PARITY_CFG, 0u);
		bt_wr32(g_se6_va + SE_UART_TX_WORD_LEN, 8u);
		bt_wr32(g_se6_va + SE_UART_RX_WORD_LEN, 8u);
		bt_wr32(g_se6_va + SE_UART_TX_STOP_BIT_LEN, 0u);
		bt_wr32(g_se6_va + SE_UART_RX_STALE_CNT, 10u * g_st.oversamp);
		bt_wr32(g_se6_va + SE_UART_MANUAL_RFR, 0u);
		bt_wr32(g_se6_va + SE_GENI_CLK_SEL, 0u);
		bt_wr32(g_se6_va + SE_GENI_M_CLK_CFG, (4u << 4) | 1u);
		bt_wr32(g_se6_va + SE_GENI_S_CLK_CFG, (4u << 4) | 1u);
		g_st.baud = 115200u;
		strlcpy(g_st.state, "diag24", sizeof(g_st.state));
		bt_set_msg("wr uart+clk OK mclk=%#x sclk=%#x",
		    bt_rd32(g_se6_va + SE_GENI_M_CLK_CFG), bt_rd32(g_se6_va + SE_GENI_S_CLK_CFG));
	} else if (step == 25) {
		bt_wr32(g_se6_va + SE_GENI_M_IRQ_CLEAR, 0xffffffffu);
		bt_wr32(g_se6_va + SE_GENI_S_IRQ_CLEAR, 0xffffffffu);
		bt_wr32(g_se6_va + SE_GENI_S_CMD0, (1u << 27));
		strlcpy(g_st.state, "diag25", sizeof(g_st.state));
		bt_set_msg("S_CMD0 OK st=%#x", bt_rd32(g_se6_va + SE_GENI_STATUS));
	}
	g_st.err = err;
	lck_mtx_unlock(&g_bt_hw_lock);
	return err;
}

static int
sysctl_polaris_bt_ctl SYSCTL_HANDLER_ARGS
{
	#pragma unused(oidp, arg1, arg2)
	int val = 0;
	int err = sysctl_handle_int(oidp, &val, 0, req);
	if (err || !req->newptr) return err;

	if (__atomic_exchange_n(&g_bt_busy, 1u, __ATOMIC_ACQUIRE)) return EBUSY;
	if (val == 0) {
		__atomic_store_n(&g_bt_serving, 0u, __ATOMIC_RELEASE);
		lck_mtx_lock(&g_bt_hw_lock);
		if (g_se6_va) { bt_geni_stop_m(); bt_geni_stop_s(); }
		lck_mtx_unlock(&g_bt_hw_lock);
		strlcpy(g_st.state, "stopped", sizeof(g_st.state));
		bt_set_msg("stopped (shared rails untouched)");
	} else if ((val >= 10 && val <= 16) || (val >= 20 && val <= 25)) {
		(void)bt_diag_step(val);
	} else if (val == 18) {
		g_bt_armed = true;
		(void)bt_bringup(3);
	} else if (val == 19) {
		g_bt_armed = true;
		(void)bt_bringup(1);
	} else if (val == 1 || val == 2 || val == 3) {
		if (g_bt_armed) {
			(void)bt_bringup(val);
		} else {
			bt_set_msg("ignored ctl=%d (not armed; use 10..15)", val);
		}
	}
	__atomic_store_n(&g_bt_busy, 0u, __ATOMIC_RELEASE);
	return 0;
}

static int
sysctl_polaris_bt_stats SYSCTL_HANDLER_ARGS
{
	#pragma unused(oidp, arg1, arg2)
	char out[1024], vscs[144] = "-", txs[64] = "-", errs[96] = "-";
	if (g_st.vsc_log_n > 0u) {
		size_t vp = 0;
		for (uint32_t i = 0; i < g_st.vsc_log_n && i < 12u && vp + 12u < sizeof(vscs); i++) {
			uint32_t k = g_st.vsc_log[i];
			vp += (size_t)snprintf(vscs + vp, sizeof(vscs) - vp, "%s%04x:%02x%02x",
			    i ? "," : "", (k >> 16) & 0xffffu, (k >> 8) & 0xffu, k & 0xffu);
		}
	}
	if (g_st.tx_log_n > 0u) {
		size_t tp = 0;
		for (uint32_t i = 0; i < g_st.tx_log_n && i < 10u && tp + 6u < sizeof(txs); i++) {
			tp += (size_t)snprintf(txs + tp, sizeof(txs) - tp, "%s%04x", i ? "," : "", g_st.tx_log[i]);
		}
	}
	if (g_st.err_log_n > 0u) {
		size_t ep = 0;
		for (uint32_t i = 0; i < g_st.err_log_n && i < 8u && ep + 10u < sizeof(errs); i++) {
			uint32_t k = g_st.err_log[i];
			ep += (size_t)snprintf(errs + ep, sizeof(errs) - ep, "%s%04x=%02x",
			    i ? "," : "", (k >> 8) & 0xffffu, k & 0xffu);
		}
	}
	snprintf(out, sizeof(out),
	    "state=%s err=%d baud=%u hci=%u bd=%02x:%02x:%02x:%02x:%02x:%02x "
	    "tx=%u rx=%u s3(serv=%u kctl=%u btsk=%u sk=%u/%u ok=%u vsc=%u p1002=%u ovf=%u) "
	    "disc(inq=%u/%u/%u lsc=%u/%u/%u ext=%u tr=%u) txs=[%s] vscs=[%s] errs=[%s]",
	    g_st.state, g_st.err, g_st.baud, g_st.hci_ver,
	    g_st.bd_addr[5], g_st.bd_addr[4], g_st.bd_addr[3],
	    g_st.bd_addr[2], g_st.bd_addr[1], g_st.bd_addr[0],
	    g_st.tx_bytes, g_st.rx_bytes,
	    __atomic_load_n(&g_bt_serving, __ATOMIC_RELAXED),
	    g_st.s3_kctl_conns, (uint32_t)hakios_btsk_is_up(), g_st.s3_sk_tx, g_st.s3_sk_rx,
	    g_st.s3_h4_ok, g_st.s3_vsc_fake, g_st.s3_1002_patch, g_st.s3_rx_ovf,
	    g_st.s3_inq_tx, g_st.s3_inq_rx, g_st.s3_inq_ic, g_st.s3_lsc_tx, g_st.s3_vsc_scan, g_st.s3_adv_rx,
	    (uint32_t)g_bt_ext_mode, (uint32_t)g_scan_trans, txs, vscs, errs);
	return SYSCTL_OUT(req, out, strlen(out) + 1);
}

SYSCTL_PROC(_hw, OID_AUTO, polaris_bt_ctl,
    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY,
    0, 0, sysctl_polaris_bt_ctl, "I", "Polaris WCN3990 BT control (0=stop 1=115200 2=probe 3=3.2M)");

SYSCTL_PROC(_hw, OID_AUTO, polaris_bt_stats,
    CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_ANYBODY,
    0, 0, sysctl_polaris_bt_stats, "A", "Polaris WCN3990 BT status");

/* ---- Hands-free reboot to Recovery (1) / Fastboot (2) via SDM845 IMEM ---- */
extern int (*PE_halt_restart)(unsigned int type);
extern int reboot_kernel(int howto, char *message);
static uint32_t g_reboot_imem_magic = 0x77665502u;

static int
polaris_imem_psci_reset(unsigned int type __unused)
{
	vm_offset_t imem = ml_io_map(0x146bf000UL, 0x1000UL);
	if (imem) {
		*(volatile uint32_t *)(imem + 0x65cUL) = g_reboot_imem_magic;
		__asm__ volatile("dsb sy" ::: "memory");
	}
	delay(50000);
	register uint64_t x0 __asm__("x0") = 0x84000009ULL;
	__asm__ volatile("smc #0" : "+r"(x0) :: "x1", "x2", "x3", "memory");
	for (;;) delay(1000000);
}

static void
polaris_reboot_thread(void *param __unused, wait_result_t wr __unused)
{
	delay(200000);
	PE_halt_restart = polaris_imem_psci_reset;
	/* Skip reboot_kernel(0, NULL) which can deadlock on busy daemons; go straight to PSCI reset */
	polaris_imem_psci_reset(0);
}

static int
sysctl_polaris_reboot_mode SYSCTL_HANDLER_ARGS
{
	#pragma unused(oidp, arg1, arg2)
	int val = 0;
	int err = sysctl_handle_int(oidp, &val, 0, req);
	if (err || !req->newptr) return err;
	if (val == 1) g_reboot_imem_magic = 0x77665502u;
	else if (val == 2) g_reboot_imem_magic = 0x77665500u;
	else return EINVAL;
	thread_t th = NULL;
	if (kernel_thread_start(polaris_reboot_thread, NULL, &th) == KERN_SUCCESS && th) {
		thread_deallocate(th);
		return 0;
	}
	return ENOMEM;
}

SYSCTL_PROC(_hw, OID_AUTO, polaris_reboot_mode,
    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY,
    0, 0, sysctl_polaris_reboot_mode, "I", "Polaris safe reboot (1=recovery, 2=fastboot)");

#endif /* ARM64_BOARD_CONFIG_BCM2837 */
