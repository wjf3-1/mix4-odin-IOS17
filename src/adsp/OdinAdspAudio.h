/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#ifndef ODIN_ADSP_AUDIO_H
#define ODIN_ADSP_AUDIO_H

#include <stdint.h>
#include "QcomGlink.h"

#ifdef __cplusplus
extern "C" {
#endif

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

void odin_audio_attach_glink(QcomGlink *glink);
void odin_audio_tick(void);
int  odin_audio_is_busy(void);
int  odin_audio_write_pcm(const void *data, uint32_t bytes);
void odin_audio_set_volume(uint32_t below_eighths_db, uint32_t muted);
void odin_audio_trigger_chime(uint32_t duration_ms);
void odin_audio_get_snapshot(OdinAudioSnapshot *out);

#ifdef __cplusplus
}
#endif

#endif /* ODIN_ADSP_AUDIO_H */
