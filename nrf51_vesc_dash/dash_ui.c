#include "dash_ui.h"

/* 7-segment font: 0-9 */
static const uint8_t kSegDigits[10] = {
    0x3F, /* 0 */
    0x06, /* 1 */
    0x5B, /* 2 */
    0x4F, /* 3 */
    0x66, /* 4 */
    0x6D, /* 5 */
    0x7D, /* 6 */
    0x07, /* 7 */
    0x7F, /* 8 */
    0x6F  /* 9 */
};

/* Special characters */
#define SEG_F   0x71 /* A, E, F, G */
#define SEG_L   0x38 /* D, E, F */
#define SEG_D_L 0x5E /* B, C, D, E, G ('d') */
#define SEG_N_L 0x54 /* C, E, G ('n') */

/* Outer perimeter snake path around "88": 1A -> 2A -> 2B -> 2C -> 2D -> 1D -> 1E -> 1F (no 1G/2G) */
static const uint8_t kSnakeLeft[8]  = { 0x01, 0x00, 0x00, 0x00, 0x00, 0x08, 0x10, 0x20 };
static const uint8_t kSnakeRight[8] = { 0x00, 0x01, 0x02, 0x04, 0x08, 0x00, 0x00, 0x00 };

static uint32_t m_idle_start_ms   = 0;
static bool     m_idle_was_still  = false;
static uint32_t m_snake_last_ms   = 0;
static uint8_t  m_snake_idx       = 0;

static uint32_t m_chg_last_ms     = 0;
static uint8_t  m_chg_step        = 0;
static bool     m_chg_blink       = false;

static uint32_t m_ota_done_ms     = 0;
static bool     m_ota_done_active = false;

static uint16_t m_vbat_ema_100    = 3800;
static bool     m_vbat_ema_init   = false;

void dash_ui_init(void) {
    m_idle_start_ms   = 0;
    m_idle_was_still  = false;
    m_snake_last_ms   = 0;
    m_snake_idx       = 0;
    m_chg_last_ms     = 0;
    m_chg_step        = 0;
    m_chg_blink       = false;
    m_ota_done_ms     = 0;
    m_ota_done_active = false;
    m_vbat_ema_init   = false;
}

/* 5 battery bars with EMA smoothing & C7 31.50V..33.00V protection */
static uint8_t calc_batt_bars(uint16_t v_bat_100, uint8_t batt_pct) {
    if (v_bat_100 > 2000) {
        if (!m_vbat_ema_init) {
            m_vbat_ema_100 = v_bat_100;
            m_vbat_ema_init = true;
        } else {
            /* EMA alpha = 1/8 to ignore brief throttle sag */
            m_vbat_ema_100 = (uint16_t)(((uint32_t)m_vbat_ema_100 * 7U + v_bat_100) / 8U);
        }
    }

    uint8_t bars_pct = 0;
    if (batt_pct >= 80)      bars_pct = 5;
    else if (batt_pct >= 60) bars_pct = 4;
    else if (batt_pct >= 40) bars_pct = 3;
    else if (batt_pct >= 20) bars_pct = 2;
    else if (batt_pct >= 5)  bars_pct = 1;

    /* Voltage-based cap (C7 protection: <= 31.50V -> 0 bars, <= 33.00V -> max 1 bar) */
    if (m_vbat_ema_init) {
        if (m_vbat_ema_100 <= 3150) return 0;
        if (m_vbat_ema_100 <= 3300 && bars_pct > 1) return 1;
    }
    return bars_pct;
}

static uint8_t bars_to_mask(uint8_t bars) {
    static const uint8_t kMasks[6] = { 0x00, 0x01, 0x03, 0x07, 0x0F, 0x1F };
    if (bars > 5) bars = 5;
    return kMasks[bars];
}

void dash_ui_tick(const dash_ui_input_t * in, uint32_t now_ms) {
    uint8_t buf[6] = {0, 0, 0, 0, 0, 0};

    /* 1. OTA Done ("dn" for 3.0s, rising-edge latched) */
    static bool m_ota_done_latched = false;
    if (!in->ota_done) {
        m_ota_done_latched = false;
    } else if (!m_ota_done_latched) {
        m_ota_done_latched = true;
        m_ota_done_active = true;
        m_ota_done_ms = now_ms;
    }
    if (m_ota_done_active) {
        if ((now_ms - m_ota_done_ms) < 3000U) {
            buf[0] = SEG_D_L;
            buf[2] = SEG_N_L;
            buf[5] = (in->ble_conn ? TM_ICON_BLE : 0);
            tm1637_write_raw(buf, 7);
            return;
        }
        m_ota_done_active = false;
    }

    /* 2. OTA Progress ("00".."99") */
    if (in->ota_active) {
        uint8_t p = (in->ota_pct > 99) ? 99 : in->ota_pct;
        buf[0] = kSegDigits[p / 10];
        buf[2] = kSegDigits[p % 10];
        buf[5] = (in->ble_conn ? TM_ICON_BLE : 0);
        tm1637_write_raw(buf, 7);
        return;
    }

    uint8_t target_bars = calc_batt_bars(in->v_bat_100, in->batt_pct);

    /* Common status icons */
    uint8_t icons = 0;
    if (in->headlight) icons |= TM_ICON_HEADLIGHT;
    if (in->ble_conn)  icons |= TM_ICON_BLE;
    if (in->ride_mode == DASH_MODE_ECO)        icons |= TM_ICON_ECO;
    else if (in->ride_mode == DASH_MODE_DRIVE) icons |= TM_ICON_D;
    else                                       icons |= TM_ICON_S;

    /* 3. Error State: clear everything else, show ONLY red digits + wrench (+ thermometer on overheat) */
    if (in->error_code > 0) {
        uint8_t ec = (in->error_code > 99) ? 99 : in->error_code;
        buf[1] = kSegDigits[ec / 10];
        buf[3] = kSegDigits[ec % 10];
        buf[4] = 0x40 | (in->error_temp ? TM_BAR_TEMP_WARN : 0x00); /* wrench on buf[4] bit 6 */
        buf[5] = 0x00;
        tm1637_write_raw(buf, 7);
        return;
    }

    /* 4. Charging Animation: only when stationary and throttle not pressed */
    if (in->charging && in->speed_kmh == 0 && !in->throttle_active) {
        if ((now_ms - m_chg_last_ms) >= 300U) {
            m_chg_last_ms = now_ms;
            m_chg_blink = !m_chg_blink;
        }
        uint8_t top_bar = (target_bars > 0) ? target_bars : 1;
        uint8_t disp_bars = m_chg_blink ? top_bar : (uint8_t)(top_bar - 1U);
        if (in->batt_pct >= 100) {
            buf[0] = SEG_F;
            buf[2] = SEG_L;
        } else {
            uint8_t p = in->batt_pct;
            buf[0] = kSegDigits[p / 10];
            buf[2] = kSegDigits[p % 10];
        }
        buf[4] = bars_to_mask(disp_bars);
        buf[5] = icons;
        tm1637_write_raw(buf, 7);
        return;
    }

    /* 5. Idle Snake Animation (>3s still & no throttle) */
    bool is_still = (in->speed_kmh == 0 && !in->throttle_active);
    if (!is_still) {
        m_idle_was_still = false;
    } else {
        if (!m_idle_was_still) {
            m_idle_was_still = true;
            m_idle_start_ms = now_ms;
        }
        if ((now_ms - m_idle_start_ms) >= 3000U) {
            if ((now_ms - m_snake_last_ms) >= 120U) {
                m_snake_last_ms = now_ms;
                m_snake_idx = (m_snake_idx + 1U) & 7U;
            }
            uint8_t prev = (m_snake_idx + 7U) & 7U;
            buf[0] = kSnakeLeft[m_snake_idx] | kSnakeLeft[prev];
            buf[2] = kSnakeRight[m_snake_idx] | kSnakeRight[prev];
            buf[4] = bars_to_mask(target_bars);
            buf[5] = icons;
            tm1637_write_raw(buf, in->headlight ? 3 : 7);
            return;
        }
    }

    /* 6. Normal Mode: Show Battery % right after stopping (2s), otherwise Speed (00..99 km/h) */
    static bool     m_was_moving = false;
    static uint32_t m_stop_pct_until = 0;

    if (in->speed_kmh >= 3) {
        m_was_moving = true;
    } else if (in->speed_kmh == 0 && !in->throttle_active && m_was_moving) {
        m_was_moving = false;
        m_stop_pct_until = now_ms + 2000U;
    }

    if (in->speed_kmh == 0 && !in->throttle_active && m_stop_pct_until != 0 && now_ms < m_stop_pct_until) {
        if (in->batt_pct >= 100) {
            buf[0] = SEG_F;
            buf[2] = SEG_L;
        } else {
            buf[0] = kSegDigits[in->batt_pct / 10];
            buf[2] = kSegDigits[in->batt_pct % 10];
        }
    } else {
        uint8_t sp = (in->speed_kmh > 99) ? 99 : in->speed_kmh;
        buf[0] = (sp >= 10) ? kSegDigits[sp / 10] : kSegDigits[0];
        buf[2] = kSegDigits[sp % 10];
        icons |= TM_ICON_KMH;
    }

    buf[4] = bars_to_mask(target_bars);
    buf[5] = icons;
    tm1637_write_raw(buf, in->headlight ? 3 : 7);
}
