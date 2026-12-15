#include "dash_btn.h"
#include "nrf.h"

#define DEBOUNCE_MS      40U
#define DOUBLE_CLICK_MS  320U
#define LONG_PRESS_MS    3000U

static uint8_t  m_btn_pin        = 16;
static bool     m_raw_last       = false;
static uint32_t m_debounce_ms    = 0;
static bool     m_stable_pressed = false;
static uint32_t m_press_start_ms = 0;
static bool     m_long_fired     = false;
static uint8_t  m_click_count    = 0;
static uint32_t m_last_release_ms = 0;

void dash_btn_init(uint8_t pin) {
    m_btn_pin = pin;
    /* Input, connect input buffer, pull-up (PIN_CNF: DIR=0, INPUT=0, PULL=3 -> 0x0C) */
    NRF_GPIO->PIN_CNF[m_btn_pin] = (3UL << 2);
    m_raw_last = false;
    m_stable_pressed = false;
    m_long_fired = false;
    m_click_count = 0;
}

bool dash_btn_is_pressed(void) {
    return m_stable_pressed;
}

dash_btn_event_t dash_btn_tick(uint32_t now_ms) {
    bool raw = ((NRF_GPIO->IN & (1UL << m_btn_pin)) == 0); /* active LOW */

    if (raw != m_raw_last) {
        m_raw_last = raw;
        m_debounce_ms = now_ms;
    }

    if ((now_ms - m_debounce_ms) >= DEBOUNCE_MS && raw != m_stable_pressed) {
        m_stable_pressed = raw;
        if (m_stable_pressed) {
            /* Pressed */
            m_press_start_ms = now_ms;
            m_long_fired = false;
        } else {
            /* Released */
            if (!m_long_fired) {
                m_click_count++;
                m_last_release_ms = now_ms;
                if (m_click_count >= 2) {
                    m_click_count = 0;
                    return BTN_EVT_DOUBLE_CLICK;
                }
            }
        }
    }

    /* Check 3-second long press while held */
    if (m_stable_pressed && !m_long_fired) {
        if ((now_ms - m_press_start_ms) >= LONG_PRESS_MS) {
            m_long_fired = true;
            m_click_count = 0;
            return BTN_EVT_LONG_PRESS_3S;
        }
    }

    /* Check single-click timeout after release */
    if (!m_stable_pressed && m_click_count == 1) {
        if ((now_ms - m_last_release_ms) >= DOUBLE_CLICK_MS) {
            m_click_count = 0;
            return BTN_EVT_SINGLE_CLICK;
        }
    }

    return BTN_EVT_NONE;
}
