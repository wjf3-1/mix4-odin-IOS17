/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * /dev/hakios-audio: Xiaomi MIX 4 (SM8350 / odin) CoreAudio HAL PCM sink
 *
 * Bridges iOS mediaserverd (HotAudio.driver / VirtualAudio.plugin) directly
 * into OdinAdspAudio's lockless 48 kHz stereo S16_LE kernel ring buffer and
 * dual CS35L41 digital volume control.
 *
 *   write()                    - stereo 48 kHz S16_LE PCM frames
 *   read()                     - live human-readable audio telemetry snapshot
 *   ioctl(HAKIOS_AUDIO_SET_VOLUME) - { below_eighths_db, muted }
 *   ioctl(ODIN_AUDIO_TEST_CHIME)   - uint32_t duration_ms (stereo C5+E5 chime)
 */
#if defined(ARM64_BOARD_CONFIG_BCM2837)

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/conf.h>
#include <sys/errno.h>
#include <sys/ioccom.h>
#include <sys/proc.h>
#include <sys/uio.h>
#include <miscfs/devfs/devfs.h>
#include <libkern/libkern.h>

struct hakios_audio_volume {
	uint32_t below;   /* eighths of a dB below max */
	uint32_t muted;
};

#define HAKIOS_AUDIO_SET_VOLUME _IOW('r', 1, struct hakios_audio_volume)
#define ODIN_AUDIO_TEST_CHIME   _IOW('r', 2, uint32_t)

typedef struct OdinAudioSnapshot {
	int32_t  stage;
	int32_t  error;
	uint8_t  enabled;
	uint8_t  apr_up;
	uint8_t  q6core_ready;
	uint8_t  afe_up;
	uint8_t  adm_up;
	uint8_t  asm_up;
	uint8_t  amp_l_ok;
	uint8_t  amp_r_ok;
	uint8_t  amp_powered;
	uint8_t  smmu_ok;
	int32_t  smmu_cb;
	int32_t  copp_id;
	uint32_t asm_map_handle;
	uint32_t amp_l_devid;
	uint32_t amp_l_revid;
	uint32_t amp_r_devid;
	uint32_t amp_r_revid;
	uint32_t amp_l_irq1;
	uint32_t amp_r_irq1;
	uint32_t vol_q16;
	uint32_t vol_below_8db;
	uint8_t  muted;
	uint64_t periods_written;
	uint64_t frames_played;
	uint64_t underruns;
	uint64_t ring_writes;
	uint64_t ring_nz_writes;
	uint32_t ring_peak;
	uint32_t vol_ioctls;
	uint32_t max_tick_ms;
	uint32_t wr_calls;
	uint32_t wr_hz;
	uint32_t wr_max_gap_ms;
	uint32_t wr_last_frames;
	char     apr_ch_name[32];
	char     glink_unknown[96];
	char     info[96];
} OdinAudioSnapshot;

extern int  odin_audio_write_pcm(const void *data, uint32_t bytes);
extern void odin_audio_set_volume(uint32_t below_eighths_db, uint32_t muted);
extern void odin_audio_trigger_chime(uint32_t duration_ms);
extern void odin_audio_get_snapshot(OdinAudioSnapshot *out);

void odin_audio_dev_init(void);

static int
odin_audio_open(dev_t dev, int flags, int devtype, struct proc *p)
{
	(void)dev; (void)flags; (void)devtype; (void)p;
	return 0;
}

static int
odin_audio_close(dev_t dev, int flags, int devtype, struct proc *p)
{
	(void)dev; (void)flags; (void)devtype; (void)p;
	return 0;
}

static int
odin_audio_read(dev_t dev, struct uio *uio, int ioflag)
{
	OdinAudioSnapshot s;
	char buf[512];
	int len;
	off_t off;

	(void)dev; (void)ioflag;
	odin_audio_get_snapshot(&s);
	len = snprintf(buf, sizeof(buf),
	    "stage=%d err=%d apr=%u(%s) q6core=%u afe=%u adm=%u(copp=%d) asm=%u(map=0x%x)\n"
	    "smmu=%u(cb=%d) ampL=%u(0x%05x/%02x irq1=0x%x) ampR=%u(0x%05x/%02x irq1=0x%x) pwr=%u\n"
	    "vol_q16=%u below8=%u muted=%u vol_ctl=%u periods=%llu played=%llu underruns=%llu max_tick_ms=%u\n"
	    "ring_wr=%llu ring_nz=%llu ring_peak=%u wr_calls=%u wr_hz=%u wr_gap_ms=%u wr_last=%u\n"
	    "glink_unknown=%s\ninfo=%s\n",
	    s.stage, s.error, s.apr_up, s.apr_ch_name[0] ? s.apr_ch_name : "-",
	    s.q6core_ready, s.afe_up, s.adm_up, s.copp_id, s.asm_up, s.asm_map_handle,
	    s.smmu_ok, s.smmu_cb,
	    s.amp_l_ok, s.amp_l_devid, s.amp_l_revid, s.amp_l_irq1,
	    s.amp_r_ok, s.amp_r_devid, s.amp_r_revid, s.amp_r_irq1, s.amp_powered,
	    s.vol_q16, s.vol_below_8db, s.muted, s.vol_ioctls,
	    (unsigned long long)s.periods_written,
	    (unsigned long long)s.frames_played,
	    (unsigned long long)s.underruns,
	    s.max_tick_ms,
	    (unsigned long long)s.ring_writes,
	    (unsigned long long)s.ring_nz_writes,
	    s.ring_peak, s.wr_calls, s.wr_hz, s.wr_max_gap_ms, s.wr_last_frames,
	    s.glink_unknown[0] ? s.glink_unknown : "-",
	    s.info[0] ? s.info : "-");
	if (len <= 0) {
		return 0;
	}
	if (len >= (int)sizeof(buf)) {
		len = (int)sizeof(buf) - 1;
	}
	off = uio_offset(uio);
	if (off < 0 || off >= len) {
		return 0;
	}
	return uiomove(buf + off, len - (int)off, uio);
}

static int
odin_audio_write(dev_t dev, struct uio *uio, int ioflag)
{
	uint8_t kbuf[4096];

	(void)dev; (void)ioflag;
	while (uio_resid(uio) > 0) {
		user_ssize_t rem = uio_resid(uio);
		int chunk = (rem > (user_ssize_t)sizeof(kbuf)) ? (int)sizeof(kbuf) : (int)rem;
		chunk &= ~3; /* 4-byte stereo 16-bit frame alignment */
		if (chunk <= 0) {
			/* Discard trailing partial frame bytes cleanly */
			int err = uiomove(kbuf, (int)rem, uio);
			return err;
		}
		int err = uiomove(kbuf, chunk, uio);
		if (err != 0) {
			return err;
		}
		(void)odin_audio_write_pcm(kbuf, (uint32_t)chunk);
	}
	return 0;
}

static int
odin_audio_ioctl(dev_t dev, u_long cmd, caddr_t data, int fflag, struct proc *p)
{
	(void)dev; (void)fflag; (void)p;
	if (cmd == HAKIOS_AUDIO_SET_VOLUME && data != NULL) {
		const struct hakios_audio_volume *v = (const struct hakios_audio_volume *)data;
		odin_audio_set_volume(v->below, v->muted);
		return 0;
	}
	if (cmd == ODIN_AUDIO_TEST_CHIME && data != NULL) {
		uint32_t ms = *(const uint32_t *)data;
		odin_audio_trigger_chime(ms);
		return 0;
	}
	return ENOTTY;
}

static const struct cdevsw odin_audio_cdevsw = {
	.d_open     = odin_audio_open,
	.d_close    = odin_audio_close,
	.d_read     = odin_audio_read,
	.d_write    = odin_audio_write,
	.d_ioctl    = odin_audio_ioctl,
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

void
odin_audio_dev_init(void)
{
	int major = cdevsw_add(-1, &odin_audio_cdevsw);
	if (major < 0) {
		printf("ODIN_AUDIO: cdevsw_add failed\n");
		return;
	}
	void *node = devfs_make_node(makedev(major, 0), DEVFS_CHAR,
	    UID_ROOT, GID_WHEEL, 0666, "hakios-audio");
	if (node == NULL) {
		printf("ODIN_AUDIO: devfs_make_node(/dev/hakios-audio) failed\n");
		return;
	}
	printf("ODIN_AUDIO: /dev/hakios-audio registered (major=%d)\n", major);
}

#else
void odin_audio_dev_init(void);
void odin_audio_dev_init(void) {}
#endif
