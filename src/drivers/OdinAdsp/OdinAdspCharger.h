/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#ifndef ODIN_ADSP_CHARGER_H
#define ODIN_ADSP_CHARGER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct OdinAdspBatterySnapshot {
    int32_t stage;
    int32_t error;
    int32_t slave_bits;
    uint32_t ready_ms;
    uint32_t adsp_kib;
    uint8_t glink_up;
    uint8_t pmic_up;
    uint8_t batt_valid;
    uint8_t xm_layout_ok;
    uint8_t xm_real_type_prop;  /* discovered R = XM_PROP_REAL_TYPE */
    uint8_t xm_scan_done;
    uint16_t xm_scan_ok_count;
    uint32_t glink_rx;
    uint32_t glink_tx;
    uint32_t poll_cycles;
    uint32_t notifications;

    /* Standard QTI battery properties */
    int32_t batt_status;        /* 1=CHARGING, 2=DISCHARGING, 3=NOT_CHARGING, 4=FULL */
    int32_t batt_health;
    int32_t batt_present;
    int32_t batt_chg_type;
    int32_t capacity_x100;      /* 0..10000 (0.01%) */
    int32_t batt_uv;            /* microvolts */
    int32_t batt_ua;            /* microamps (QTI: negative=charging, positive=discharging) */
    int32_t batt_fcc_ua;        /* BATT_CHG_CTRL_LIM (10) */
    int32_t batt_fcc_max_ua;    /* BATT_CHG_CTRL_LIM_MAX (11) */
    int32_t batt_temp_c100;     /* 0.01 deg C */
    int32_t cycle_count;
    int32_t full_design_uah;
    int32_t full_uah;
    int32_t ttf_sec;
    int32_t tte_sec;

    /* Standard QTI USB properties */
    int32_t usb_online;
    int32_t usb_uv;             /* microvolts */
    int32_t usb_ua;             /* microamps */
    int32_t usb_curr_max_ua;
    int32_t usb_icl_ua;
    int32_t usb_type;
    int32_t usb_adap_type;
    int32_t usb_real_type;      /* 1=SDP, 2=DCP, 3=CDP, 6=PD, 8=PD_PPS, 0x80..0x84=HVDCP */

    /* Xiaomi MIX 4 (odin) BC_XM_STATUS_* properties */
    int32_t xm_authentic;
    int32_t xm_chip_ok;
    int32_t xm_real_type;
    int32_t xm_current_state;   /* 31 = SNK_Ready */
    int32_t xm_adapter_id;
    int32_t xm_adapter_svid;    /* 0x2717 = Xiaomi */
    int32_t xm_pd_verified;
    int32_t xm_pdo2;
    int32_t xm_fastchg_mode;
    int32_t xm_apdo_max;        /* Watts (e.g. 120) */
    int32_t smb_master_on;
    int32_t smb_master_iin_ma;
    int32_t smb_slave_on;
    int32_t smb_slave_iin_ma;

    /* Peak / last fast-charger telemetry (persists across unplug -> PC reconnect!) */
    uint32_t peak_charge_mw;
    uint32_t peak_usb_mv;
    uint32_t peak_usb_ma;
    int32_t  peak_batt_ma;
    int32_t  peak_real_type;
    int32_t  peak_svid;
    int32_t  peak_apdo_max;
    int32_t  peak_pd_verified;
    int32_t  peak_fastchg;
    /* UCSI (owner 0x800b) state & Source PDOs */
    uint16_t ucsi_version;
    uint8_t  ucsi_ready;
    uint8_t  ucsi_uor_done;
    int32_t  ucsi_uor_rc;
    uint32_t ucsi_conn_flags;
    uint32_t ucsi_rdo;
    uint32_t peak_rdo;
    uint32_t peak_pdos[7];
    uint8_t  peak_pdo_count;
    uint8_t  mipps_auth_ok;
    uint8_t  mipps_uvdm_state;
    int32_t  bq_bus_mv;
    int32_t  bq_bus_ma;
    int32_t  bq_slave_bus_ma;
    char xm_scan_str[256];
    char peak_scan_str[256];
    char wall_log[768];
    char info[96];
} OdinAdspBatterySnapshot;

void odin_adsp_charger_start(void);
void odin_adsp_get_battery(OdinAdspBatterySnapshot *out);

#ifdef __cplusplus
}
#endif

#endif /* ODIN_ADSP_CHARGER_H */
