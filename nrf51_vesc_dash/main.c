#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

#include "nordic_common.h"
#include "nrf.h"
#include "nrf_delay.h"
#include "ble_hci.h"
#include "ble_advdata.h"
#include "ble_advertising.h"
#include "ble_conn_params.h"
#include "softdevice_handler.h"
#include "app_timer.h"
#include "ble_nus.h"
#include "app_util_platform.h"

#include "tm1637.h"
#include "dash_ui.h"
#include "vesc_fault.h"
#include "dash_btn.h"

/* ---------------- Xiaomi Pro / Pro 2 (nRF51822 QFAA) Pinout ---------------- */
#define PIN_BUZZER          25  /* P0.25, active HIGH */
#define PIN_CTRL_OUT        3   /* P0.03, output LOW at boot */
#define PIN_BOARD_REV       8   /* P0.08, input pull-up (0 = Pro/Pro2) */
#define PIN_UART_BUS        15  /* P0.15 (1-wire half-duplex bus to ESC) */
#define PIN_UART_DUMMY      20  /* P0.20 (unconnected dummy pin for half-duplex) */
#define PIN_BUTTON          16  /* P0.16, active LOW */

/* ADC channels (verified on hardware): AIN1=P0.27 (Throttle), AIN0=P0.26 (Brake) */
#define ADC_CH_THROTTLE     1
#define ADC_CH_BRAKE        0

/* SHFW-matched limits (9.5" = 0.241m wheel, 15 pole pairs) */
#define KICKSTART_KMH       3
#define BRAKE_MIN_KMH       2
#define THROTTLE_ADC_MIN    185 /* ~0.60 V (idle ~165) */
#define THROTTLE_ADC_MAX    475 /* ~1.53 V */
#define BRAKE_ADC_MIN       185 /* ~0.60 V (idle ~165) */
#define BRAKE_ADC_MAX       475 /* ~1.53 V */

#define CURR_ECO_MA         8000
#define CURR_DRIVE_MA       18000
#define CURR_SPORT_MA       28000
#define CURR_BRAKE_MAX_MA   35000

/* VESC Protocol IDs */
#define COMM_FW_VERSION             0
#define COMM_JUMP_TO_BOOTLOADER     1
#define COMM_GET_VALUES             4
#define COMM_SET_CURRENT            6
#define COMM_SET_CURRENT_BRAKE      7
#define COMM_ALIVE                  30
#define COMM_SET_MCCONF             13
#define COMM_GET_MCCONF             14
#define COMM_SET_APPCONF            16
#define COMM_GET_APPCONF            17
#define COMM_REBOOT                 29
#define COMM_ERASE_NEW_APP          30
#define COMM_WRITE_NEW_APP_DATA     31
#define COMM_OTA_FINISH             32
#define COMM_GET_VALUES_SETUP       47
#define COMM_GET_VALUES_SELECTIVE   50
#define COMM_GET_VALUES_SETUP_SELECTIVE 51
#define COMM_GET_IMU_DATA           65
#define COMM_GET_DECODED_PPM        31
#define COMM_GET_DECODED_ADC        32
#define COMM_GET_DECODED_CHUK       33
#define COMM_GET_DECODED_BALANCE    79
#define COMM_BMS_GET_VALUES         96
#define COMM_GET_STATS              128
#define CAMILO_FROM_DASH            200
#define CAMILO_TO_DASH              201
#define OTA_DASH_BEGIN              210
#define OTA_DASH_DATA               211
#define OTA_DASH_FINISH             212

#define SLOT_B_ADDR                 0x00029000UL
#define SLOT_MAX_SIZE               0x0000E000UL
#define CTRL_PAGE_ADDR              0x0003FC00UL
#define CTRL_MAGIC                  0x53414458UL

typedef struct {
    uint32_t magic;
    uint32_t state;
    uint32_t app_size;
    uint32_t app_crc32;
    uint32_t stag_size;
    uint32_t stag_crc32;
    uint32_t boot_flags;
} nrf_boot_ctrl_t;

#define IS_SRVC_CHANGED_CHARACT_PRESENT 0
#define CENTRAL_LINK_COUNT              0
#define PERIPHERAL_LINK_COUNT           1

#define DEVICE_NAME                     "Xiaomi-VESC"
#define NUS_SERVICE_UUID_TYPE           BLE_UUID_TYPE_VENDOR_BEGIN

#define APP_ADV_INTERVAL                64  /* 40 ms */
#define APP_ADV_TIMEOUT_IN_SECONDS      0   /* Never timeout */

#define APP_TIMER_PRESCALER             0
#define APP_TIMER_OP_QUEUE_SIZE         6

#define MIN_CONN_INTERVAL               MSEC_TO_UNITS(7.5, UNIT_1_25_MS)
#define MAX_CONN_INTERVAL               MSEC_TO_UNITS(7.5, UNIT_1_25_MS)
#define SLAVE_LATENCY                   0
#define CONN_SUP_TIMEOUT                MSEC_TO_UNITS(6000, UNIT_10_MS)
#define FIRST_CONN_PARAMS_UPDATE_DELAY  APP_TIMER_TICKS(300, APP_TIMER_PRESCALER)
#define NEXT_CONN_PARAMS_UPDATE_DELAY   APP_TIMER_TICKS(30000, APP_TIMER_PRESCALER)
#define MAX_CONN_PARAMS_UPDATE_COUNT    3

static ble_nus_t    m_nus;
static uint16_t     m_conn_handle = BLE_CONN_HANDLE_INVALID;
static ble_uuid_t   m_adv_uuids[] = {{BLE_UUID_NUS_SERVICE, NUS_SERVICE_UUID_TYPE}};

APP_TIMER_DEF(m_tick_timer_id);
APP_TIMER_DEF(m_beep_timer_id);

static volatile uint16_t m_adc_raw[8] = {0};
static volatile uint32_t m_ms_ticks   = 0;
static volatile bool     m_tick_due   = false;

/* Dashboard & ESC live state */
static dash_mode_t m_mode        = DASH_MODE_SPORT;
static bool        m_headlight   = false;
static uint8_t     m_speed_kmh   = 0;
static uint8_t     m_batt_pct    = 99;
static uint8_t     m_fault_code  = 0;
static bool        m_temp_warn   = false;
static bool        m_manual_disp = false;
static uint32_t    m_last_ble_tx_ms = 0;
static uint32_t    m_ble_conn_ms    = 0;
static uint32_t    m_last_adc_tx_ms = 0;
static uint32_t    m_last_camilo_ms = 0;
static uint8_t     m_dash_poll_cmd  = 0xFFU;
static uint32_t    m_dash_poll_ms   = 0;
#define BLE_IN_RING_SIZE 1024
static uint8_t     m_ble_in_ring[BLE_IN_RING_SIZE];
static volatile uint16_t m_ble_in_head = 0;
static volatile uint16_t m_ble_in_tail = 0;

#define BLE_OUT_RING_SIZE 1024
static uint8_t     m_ble_out_ring[BLE_OUT_RING_SIZE];
static volatile uint16_t m_ble_out_head = 0;
static volatile uint16_t m_ble_out_tail = 0;
static bool        m_throttle_active = false;
static bool        m_has_camilo_flags = false;
static volatile bool m_esc_reply_pending = false;
static volatile uint8_t m_esc_reply_cmd = 0xFFU;
static uint32_t    m_esc_reply_ms     = 0;
static uint32_t    m_esc_reply_tmo    = 12U;
static uint8_t     m_esc_retry_frame[16];
static uint8_t     m_esc_retry_len     = 0;
static uint8_t     m_esc_retry_count   = 0;
static volatile bool     m_flash_done = false;
static volatile uint32_t m_flash_err  = 0;
static bool        m_boot_confirmed   = false;
static bool        m_dash_ota_active  = false;
static bool        m_esc_ota_active   = false;
static bool        m_ota_done_flag    = false;
static uint8_t     m_ota_pct          = 0;
static uint32_t    m_ota_total_size   = 0;
static uint16_t    m_ble_raw_idx      = 0;
static uint16_t    m_ble_pay_len      = 0;
static uint16_t    m_ble_hdr_len      = 0;
static uint16_t    m_ble_bypass_rem   = 0;
static uint8_t     m_ble_rx_st        = 0;
static volatile uint32_t m_dbg_ble_rx = 0;
static volatile uint32_t m_dbg_uart_pkt = 0;
static volatile uint32_t m_dbg_ble_err = 0;
static volatile uint32_t m_dbg_ble_in_drop = 0;
static volatile uint32_t m_dbg_ble_out_drop = 0;
static volatile uint32_t m_dbg_uart_err = 0;
static volatile uint32_t m_dbg_uart_rx_drop = 0;
static volatile uint32_t m_dbg_wait_sent = 0;
static volatile uint32_t m_dbg_wait_match = 0;
static volatile uint32_t m_dbg_wait_timeout = 0;
static volatile uint32_t m_dbg_wait_retry = 0;
static volatile uint8_t  m_dbg_last_cmd = 0xFFU;
static volatile uint8_t  m_dbg_ble_head[6];
static volatile uint16_t m_dbg_ble_len = 0;
static uint16_t    m_v_bat_100   = 3800;
static uint8_t     m_vesc_fault  = 0;
static uint32_t    m_last_uart_rx_ms = 0;
static bool        m_demo_mode   = false;
static dash_ui_input_t m_demo_in;
static bool        m_powered     = true;
static bool        m_charging    = false;

/* ---------------- Non-blocking Melody Buzzer ---------------- */
typedef struct {
    uint16_t dur_ms;
    bool     on;
} tone_step_t;

static const tone_step_t MELODY_STARTUP[] = {
    {35, true}, {0, false}
};
static const tone_step_t MELODY_BEEP[] = {
    {25, true}, {0, false}
};
static const tone_step_t MELODY_MODE[] = {
    {15, true}, {40, false}, {30, true}, {0, false}
};
static const tone_step_t MELODY_POWEROFF[] = {
    {350, true}, {0, false}
};
static const tone_step_t MELODY_OTA_START[] = {
    {20, true}, {40, false}, {20, true}, {0, false}
};
static const tone_step_t MELODY_OTA_DONE[] = {
    {25, true}, {45, false}, {55, true}, {0, false}
};

static const tone_step_t * m_melody_ptr = NULL;
static uint8_t             m_melody_idx = 0;

static void buzzer_init(void) {
    NRF_GPIO->PIN_CNF[PIN_BUZZER] = 3;
    NRF_GPIO->OUTCLR = (1UL << PIN_BUZZER);
}

static void beep_timer_handler(void * p_context) {
    (void)p_context;
    if (m_melody_ptr == NULL) {
        NRF_GPIO->OUTCLR = (1UL << PIN_BUZZER);
        return;
    }
    m_melody_idx++;
    if (m_melody_ptr[m_melody_idx].dur_ms == 0) {
        NRF_GPIO->OUTCLR = (1UL << PIN_BUZZER);
        m_melody_ptr = NULL;
        return;
    }
    if (m_melody_ptr[m_melody_idx].on) {
        NRF_GPIO->OUTSET = (1UL << PIN_BUZZER);
    } else {
        NRF_GPIO->OUTCLR = (1UL << PIN_BUZZER);
    }
    app_timer_start(m_beep_timer_id,
                    APP_TIMER_TICKS(m_melody_ptr[m_melody_idx].dur_ms, APP_TIMER_PRESCALER),
                    NULL);
}

static void buzzer_play(const tone_step_t * melody) {
    app_timer_stop(m_beep_timer_id);
    m_melody_ptr = melody;
    m_melody_idx = 0;
    if (melody == NULL || melody[0].dur_ms == 0) {
        NRF_GPIO->OUTCLR = (1UL << PIN_BUZZER);
        m_melody_ptr = NULL;
        return;
    }
    if (melody[0].on) {
        NRF_GPIO->OUTSET = (1UL << PIN_BUZZER);
    } else {
        NRF_GPIO->OUTCLR = (1UL << PIN_BUZZER);
    }
    app_timer_start(m_beep_timer_id,
                    APP_TIMER_TICKS(melody[0].dur_ms, APP_TIMER_PRESCALER),
                    NULL);
}

/* ---------------- ADC (10-bit, 1/3 prescaling, VDD/3 ref) ---------------- */
static uint16_t adc_read_channel(uint8_t ch) {
    if (ch > 7) return 0;
    NRF_ADC->CONFIG = ((1UL << ch) << 8) | 0x6A;
    NRF_ADC->ENABLE = 1;
    NRF_ADC->EVENTS_END = 0;
    NRF_ADC->TASKS_START = 1;
    for (uint32_t i = 0; i < 2000; i++) {
        if (NRF_ADC->EVENTS_END) break;
    }
    NRF_ADC->EVENTS_END = 0;
    uint16_t val = (uint16_t)(NRF_ADC->RESULT & 0x3FFU);
    NRF_ADC->ENABLE = 0;
    return val;
}

static int32_t map_clamp_q10(int32_t x, int32_t in_min, int32_t in_max) {
    if (x <= in_min) return 0;
    if (x >= in_max) return 1024;
    return ((x - in_min) * 1024) / (in_max - in_min);
}

/* ---------------- CRC32 & SoftDevice Flash Helpers ---------------- */
static uint32_t crc32_calc(const uint8_t *data, uint32_t len) {
    uint32_t crc = 0xFFFFFFFFUL;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; b++) {
            crc = (crc & 1U) ? ((crc >> 1) ^ 0xEDB88320UL) : (crc >> 1);
        }
    }
    return ~crc;
}

static bool sd_erase_sync(uint32_t page_num) {
    m_flash_done = false;
    m_flash_err = 0;
    uint32_t err = sd_flash_page_erase(page_num);
    if (err != NRF_SUCCESS) return false;
    while (!m_flash_done) { (void)sd_app_evt_wait(); }
    return (m_flash_err == 0);
}

static bool sd_write_sync(uint32_t *dst, const uint32_t *src, uint32_t words) {
    m_flash_done = false;
    m_flash_err = 0;
    uint32_t err = sd_flash_write(dst, src, words);
    if (err != NRF_SUCCESS) return false;
    while (!m_flash_done) { (void)sd_app_evt_wait(); }
    return (m_flash_err == 0);
}

/* ---------------- CRC16 CCITT ---------------- */
static uint16_t vesc_crc16(const uint8_t * buf, uint16_t len) {
    uint16_t cksum = 0;
    for (uint16_t i = 0; i < len; i++) {
        cksum ^= (uint16_t)buf[i] << 8;
        for (uint8_t b = 0; b < 8; b++) {
            cksum = (cksum & 0x8000U) ? (uint16_t)((cksum << 1) ^ 0x1021U) : (uint16_t)(cksum << 1);
        }
    }
    return cksum;
}

/* ---------------- 1-Wire Half-Duplex UART0 (P0.15 / P0.20) ---------------- */
#define UART_RX_RING_SIZE 512
static volatile uint8_t  m_uart_rx_ring[UART_RX_RING_SIZE];
static volatile uint16_t m_uart_rx_head = 0;
static volatile uint16_t m_uart_rx_tail = 0;

static volatile uint32_t m_uart_rx_cnt = 0;

void UART0_IRQHandler(void) {
    if (NRF_UART0->EVENTS_RXDRDY) {
        NRF_UART0->EVENTS_RXDRDY = 0;
        uint8_t b = (uint8_t)NRF_UART0->RXD;
        m_uart_rx_cnt++;
        uint16_t next = (m_uart_rx_head + 1U) & (UART_RX_RING_SIZE - 1U);
        if (next != m_uart_rx_tail) {
            m_uart_rx_ring[m_uart_rx_head] = b;
            m_uart_rx_head = next;
        } else {
            m_dbg_uart_rx_drop++;
        }
    }
    if (NRF_UART0->EVENTS_ERROR) {
        NRF_UART0->EVENTS_ERROR = 0;
        m_dbg_uart_err++;
        NRF_UART0->ERRORSRC = NRF_UART0->ERRORSRC;
    }
}

static void uart_set_rx_mode(void) {
    NRF_UART0->ENABLE = 0;
    NRF_GPIO->PIN_CNF[PIN_UART_BUS]   = 0x0C; /* Input with pull-up */
    NRF_GPIO->PIN_CNF[PIN_UART_DUMMY] = 3;    /* Output */
    NRF_UART0->PSELTXD = PIN_UART_DUMMY;
    NRF_UART0->PSELRXD = PIN_UART_BUS;
    NRF_UART0->EVENTS_RXDRDY = 0;
    NRF_UART0->EVENTS_ERROR  = 0;
    NRF_UART0->ERRORSRC      = 0x0F;
    NRF_UART0->ENABLE = UART_ENABLE_ENABLE_Enabled;
    NRF_UART0->TASKS_STARTRX = 1;
}

static void uart_hd_init(void) {
    NRF_UART0->ENABLE   = 0;
    NRF_UART0->BAUDRATE = UART_BAUDRATE_BAUDRATE_Baud115200;
    NRF_UART0->CONFIG   = 0;
    NRF_UART0->PSELCTS  = 0xFFFFFFFFUL;
    NRF_UART0->PSELRTS  = 0xFFFFFFFFUL;
    uart_set_rx_mode();
    NRF_UART0->INTENSET = UART_INTENSET_RXDRDY_Msk | UART_INTENSET_ERROR_Msk;
    NVIC_SetPriority(UART0_IRQn, APP_IRQ_PRIORITY_HIGH);
    NVIC_EnableIRQ(UART0_IRQn);
    NRF_UART0->ENABLE   = UART_ENABLE_ENABLE_Enabled;
    NRF_UART0->TASKS_STARTRX = 1;
}

static void uart_hd_send(const uint8_t * data, uint16_t len) {
    if (len == 0) return;

    NRF_UART0->TASKS_STOPRX = 1;
    NRF_UART0->ENABLE = 0;
    NRF_GPIO->OUTSET = (1UL << PIN_UART_BUS); /* idle HIGH before output */
    NRF_GPIO->PIN_CNF[PIN_UART_BUS]   = 3;    /* Output */
    NRF_GPIO->PIN_CNF[PIN_UART_DUMMY] = 0x0C; /* Input pull-up */
    NRF_UART0->PSELTXD = PIN_UART_BUS;
    NRF_UART0->PSELRXD = PIN_UART_DUMMY;
    NRF_UART0->ENABLE = UART_ENABLE_ENABLE_Enabled;

    NRF_UART0->EVENTS_TXDRDY = 0;
    NRF_UART0->TASKS_STARTTX = 1;

    for (uint16_t i = 0; i < len; i++) {
        NRF_UART0->TXD = data[i];
        for (uint32_t t = 0; t < 5000; t++) {
            if (NRF_UART0->EVENTS_TXDRDY) break;
        }
        NRF_UART0->EVENTS_TXDRDY = 0;
    }

    nrf_delay_us(150); /* wait for last byte stop bit before releasing 1-wire bus */
    NRF_UART0->TASKS_STOPTX = 1;
    uart_set_rx_mode();
}

static void vesc_send_payload(const uint8_t * payload, uint16_t len) {
    uint8_t frame[32];
    if (len > 25) return;
    uint16_t crc = vesc_crc16(payload, len);
    frame[0] = 0x02;
    frame[1] = (uint8_t)len;
    memcpy(&frame[2], payload, len);
    frame[2 + len] = (uint8_t)(crc >> 8);
    frame[3 + len] = (uint8_t)(crc & 0xFF);
    frame[4 + len] = 0x03;
    uart_hd_send(frame, (uint16_t)(5 + len));
}

static void send_raw_adc_to_esc(void) {
    uint16_t thr = m_adc_raw[ADC_CH_THROTTLE];
    uint16_t brk = m_adc_raw[ADC_CH_BRAKE];
    uint8_t adc_pl[5] = {
        CAMILO_FROM_DASH,
        (uint8_t)(thr >> 8), (uint8_t)(thr & 0xFF),
        (uint8_t)(brk >> 8), (uint8_t)(brk & 0xFF)
    };
    m_last_adc_tx_ms = m_ms_ticks;
    vesc_send_payload(adc_pl, sizeof(adc_pl));
}

static void send_zero_adc_to_esc(void) {
    uint8_t adc_pl[5] = { CAMILO_FROM_DASH, 0, 0, 0, 0 };
    m_last_adc_tx_ms = m_ms_ticks;
    vesc_send_payload(adc_pl, sizeof(adc_pl));
}

/* ---------------- Error / Assert Handlers ---------------- */
void assert_nrf_callback(uint16_t line_num, const uint8_t * p_file_name) {
    (void)line_num; (void)p_file_name;
    NVIC_SystemReset();
}

void app_error_fault_handler(uint32_t id, uint32_t pc, uint32_t info) {
    (void)id; (void)pc; (void)info;
    NVIC_SystemReset();
}

/* ---------------- BLE NUS & VESC Bridge ---------------- */
static void ble_send_bytes(const uint8_t * data, uint16_t len) {
    if (m_conn_handle == BLE_CONN_HANDLE_INVALID || !m_nus.is_notification_enabled || len == 0) return;
    for (uint16_t i = 0; i < len; i++) {
        uint16_t next = m_ble_out_head + 1U;
        if (next >= BLE_OUT_RING_SIZE) next = 0U;
        if (next == m_ble_out_tail) {
            m_dbg_ble_err = BLE_ERROR_NO_TX_PACKETS;
            m_dbg_ble_out_drop++;
            break;
        }
        m_ble_out_ring[m_ble_out_head] = data[i];
        m_ble_out_head = next;
    }
}

static void ble_drain_tx(void) {
    if (m_conn_handle == BLE_CONN_HANDLE_INVALID || !m_nus.is_notification_enabled) return;
    while (m_ble_out_tail != m_ble_out_head) {
        uint8_t chunk[BLE_NUS_MAX_DATA_LEN];
        uint16_t cnt = 0;
        uint16_t t = m_ble_out_tail;
        while (t != m_ble_out_head && cnt < BLE_NUS_MAX_DATA_LEN) {
            chunk[cnt++] = m_ble_out_ring[t];
            t++;
            if (t >= BLE_OUT_RING_SIZE) t = 0U;
        }
        uint32_t err = ble_nus_string_send(&m_nus, chunk, cnt);
        if (err == NRF_SUCCESS) {
            m_ble_out_tail = t;
        } else {
            if (err != BLE_ERROR_NO_TX_PACKETS) {
                m_dbg_ble_err = err;
                m_ble_out_tail = m_ble_out_head;
            }
            break;
        }
    }
}

static void ble_send_str(const char * str) {
    ble_send_bytes((const uint8_t *)str, (uint16_t)strlen(str));
}

static void nus_data_handler(ble_nus_t * p_nus, uint8_t * p_data, uint16_t length) {
    (void)p_nus;
    if (length == 0) return;

    if (!m_dash_ota_active && !m_esc_ota_active && m_ble_rx_st == 0) {
    if (length >= 4 && memcmp(p_data, "raw ", 4) == 0) {
        uint8_t buf[6] = {0, 0, 0, 0, 0, 0};
        if (length >= 16) {
            for (int i = 0; i < 6; i++) {
                char hx[3] = {(char)p_data[4 + i * 2], (char)p_data[5 + i * 2], '\0'};
                buf[i] = (uint8_t)strtoul(hx, NULL, 16);
            }
        }
        m_manual_disp = true;
        tm1637_write_raw(buf, 7);
        ble_send_str("RAW OK\n");
        return;
    }
    if (length >= 3 && memcmp(p_data, "adc", 3) == 0) {
        char msg[80];
        snprintf(msg, sizeof(msg), "A0=%u A1=%u A2=%u A3=%u A4=%u A5=%u A6=%u A7=%u\n",
                 adc_read_channel(0), adc_read_channel(1), adc_read_channel(2), adc_read_channel(3),
                 adc_read_channel(4), adc_read_channel(5), adc_read_channel(6), adc_read_channel(7));
        ble_send_str(msg);
        return;
    }
    if (length >= 4 && memcmp(p_data, "diag", 4) == 0) {
        char msg[280];
        snprintf(msg, sizeof(msg), "URX=%lu BRX=%lu PKT=%lu LC=%02X BE=%lu IDROP=%lu ODROP=%lu UERR=%lu UDROP=%lu W=%lu M=%lu T=%lu R=%lu P=%u C=%02X N=%u BL=%u %02X%02X%02X%02X\n",
                 (unsigned long)m_uart_rx_cnt,
                 (unsigned long)m_dbg_ble_rx,
                 (unsigned long)m_dbg_uart_pkt,
                 (unsigned int)m_dbg_last_cmd,
                 (unsigned long)m_dbg_ble_err,
                 (unsigned long)m_dbg_ble_in_drop,
                 (unsigned long)m_dbg_ble_out_drop,
                 (unsigned long)m_dbg_uart_err,
                 (unsigned long)m_dbg_uart_rx_drop,
                 (unsigned long)m_dbg_wait_sent,
                 (unsigned long)m_dbg_wait_match,
                 (unsigned long)m_dbg_wait_timeout,
                 (unsigned long)m_dbg_wait_retry,
                 (unsigned int)m_esc_reply_pending,
                 (unsigned int)m_esc_reply_cmd,
                 (unsigned int)m_nus.is_notification_enabled,
                 (unsigned int)m_dbg_ble_len,
                 (unsigned int)m_dbg_ble_head[0], (unsigned int)m_dbg_ble_head[1],
                 (unsigned int)m_dbg_ble_head[2], (unsigned int)m_dbg_ble_head[3]);
        ble_send_str(msg);
        return;
    }
    if (length >= 4 && memcmp(p_data, "beep", 4) == 0) {
        buzzer_play(MELODY_STARTUP);
        ble_send_str("BEEP OK\n");
        return;
    }
    if (length >= 4 && memcmp(p_data, "auto", 4) == 0) {
        m_manual_disp = false;
        m_demo_mode = false;
        ble_send_str("AUTO OK\n");
        return;
    }
    if (length >= 3 && memcmp(p_data, "ui ", 3) == 0) {
        m_manual_disp = false;
        memset(&m_demo_in, 0, sizeof(m_demo_in));
        m_demo_in.ride_mode = m_mode;
        m_demo_in.ble_conn = (m_conn_handle != BLE_CONN_HANDLE_INVALID);
        m_demo_in.v_bat_100 = 3850;
        m_demo_in.batt_pct = 80;
        if (length >= 6 && memcmp(p_data + 3, "off", 3) == 0) {
            m_demo_mode = false;
            ble_send_str("UI OFF\n");
        } else if (length >= 5 && memcmp(p_data + 3, "fl", 2) == 0) {
            m_demo_mode = true;
            m_demo_in.batt_pct = 100;
            m_demo_in.v_bat_100 = 4150;
            m_demo_in.throttle_active = true; /* suppress idle snake */
            ble_send_str("UI FL\n");
        } else if (length >= 6 && memcmp(p_data + 3, "chg", 3) == 0) {
            m_demo_mode = true;
            m_demo_in.charging = true;
            m_demo_in.batt_pct = 65;
            m_demo_in.v_bat_100 = 3780;
            ble_send_str("UI CHG\n");
        } else if (length >= 7 && memcmp(p_data + 3, "ota ", 4) == 0) {
            m_demo_mode = true;
            m_demo_in.ota_active = true;
            m_demo_in.ota_pct = (uint8_t)strtoul((const char *)(p_data + 7), NULL, 10);
            ble_send_str("UI OTA\n");
        } else if (length >= 5 && memcmp(p_data + 3, "dn", 2) == 0) {
            m_demo_mode = true;
            m_demo_in.ota_done = true;
            ble_send_str("UI DN\n");
        } else if (length >= 8 && memcmp(p_data + 3, "snake", 5) == 0) {
            m_demo_mode = true;
            m_demo_in.speed_kmh = 0;
            m_demo_in.throttle_active = false;
            ble_send_str("UI SNAKE\n");
        } else if (length >= 7 && memcmp(p_data + 3, "err ", 4) == 0) {
            uint8_t code = (uint8_t)strtoul((const char *)(p_data + 7), NULL, 10);
            m_demo_mode = true;
            m_demo_in.error_code = code;
            m_demo_in.error_temp = (code == 39 || code == 40);
            ble_send_str("UI ERR\n");
        }
        return;
    }
    } /* end ASCII debug commands */

    /* Queue raw VESC Tool bytes for main-loop 1-wire UART TX */
    m_dbg_ble_rx++;
    m_dbg_ble_len = length;
    for (uint16_t i = 0; i < 6; i++) {
        m_dbg_ble_head[i] = (i < length) ? p_data[i] : 0;
    }
    m_last_ble_tx_ms = m_ms_ticks;
    m_dash_poll_cmd  = 0xFFU;
    for (uint16_t i = 0; i < length; i++) {
        uint16_t next = (m_ble_in_head + 1U) & (BLE_IN_RING_SIZE - 1U);
        if (next == m_ble_in_tail) {
            m_dbg_ble_in_drop += length - i;
            break;
        }
        m_ble_in_ring[m_ble_in_head] = p_data[i];
        m_ble_in_head = next;
    }
}

/* Parse incoming VESC packets from STM32 UART and update display + forward to BLE */
static void process_uart_rx(void) {
    enum { ST_START, ST_LEN_8, ST_LEN_16H, ST_LEN_16L, ST_PAY, ST_CRC0, ST_CRC1, ST_END };
    static uint8_t  st = ST_START;
    static uint8_t  pkt[544];
    static uint16_t pay_len = 0, idx = 0, raw_len = 0;
    static uint16_t rx_crc = 0;
    static uint32_t last_byte_ms = 0;

    if (st != ST_START && (m_ms_ticks - last_byte_ms) > 60U) {
        st = ST_START;
    }

    while (m_uart_rx_tail != m_uart_rx_head) {
        uint8_t b = m_uart_rx_ring[m_uart_rx_tail];
        m_uart_rx_tail = (m_uart_rx_tail + 1U) & (UART_RX_RING_SIZE - 1U);
        last_byte_ms = m_ms_ticks;

        switch (st) {
            case ST_START:
                if (b == 0x02) { pkt[0] = b; st = ST_LEN_8; }
                else if (b == 0x03) { pkt[0] = b; st = ST_LEN_16H; }
                break;
            case ST_LEN_8:
                if (b >= 1 && b <= 120) {
                    pkt[1] = b; pay_len = b; raw_len = 2; idx = 0; st = ST_PAY;
                } else { st = ST_START; }
                break;
            case ST_LEN_16H:
                pkt[1] = b; pay_len = (uint16_t)b << 8; st = ST_LEN_16L;
                break;
            case ST_LEN_16L:
                pkt[2] = b; pay_len |= b; raw_len = 3; idx = 0;
                if (pay_len >= 1 && pay_len <= 536) st = ST_PAY;
                else st = ST_START;
                break;
            case ST_PAY:
                pkt[raw_len + idx++] = b;
                if (idx >= pay_len) st = ST_CRC0;
                break;
            case ST_CRC0:
                pkt[raw_len + pay_len] = b; rx_crc = (uint16_t)b << 8; st = ST_CRC1;
                break;
            case ST_CRC1:
                pkt[raw_len + pay_len + 1] = b; rx_crc |= b; st = ST_END;
                break;
            case ST_END:
                st = ST_START;
                if (b == 0x03) {
                    pkt[raw_len + pay_len + 2] = b;
                    uint16_t total = raw_len + pay_len + 3;
                    if (vesc_crc16(&pkt[raw_len], pay_len) == rx_crc) {
                        const uint8_t * pl = &pkt[raw_len];
                        m_last_uart_rx_ms = m_ms_ticks;
                        if (pl[0] == CAMILO_TO_DASH && pay_len >= 7) {
                            if ((pl[1] & 0x10U) != 0) { /* M365_MODE_OFF */
                                if (m_powered) {
                                    m_powered = false;
                                    uint8_t zero[6] = {0, 0, 0, 0, 0, 0};
                                    tm1637_write_raw(zero, 0);
                                    buzzer_play(MELODY_POWEROFF);
                                }
                                m_last_uart_rx_ms = m_ms_ticks;
                            } else {
                                uint8_t raw_mode = pl[1] & 0x07U;
                                dash_mode_t new_mode = (raw_mode & 0x02U) ? DASH_MODE_ECO :
                                                       (raw_mode & 0x01U) ? DASH_MODE_DRIVE :
                                                       (raw_mode & 0x04U) ? DASH_MODE_SPORT : m_mode;
                                bool new_light = (pl[3] != 0);
                                m_powered = true;
                                m_mode = new_mode;
                                m_headlight = new_light;
                                if (m_headlight) {
                                    NRF_GPIO->OUTSET = (1UL << PIN_CTRL_OUT);
                                } else {
                                    NRF_GPIO->OUTCLR = (1UL << PIN_CTRL_OUT);
                                }
                                m_batt_pct   = (pl[2] <= 100U) ? pl[2] : 100U;
                                m_speed_kmh  = pl[5];
                                m_vesc_fault = pl[6];
                                if (pay_len >= 8) {
                                    m_has_camilo_flags = true;
                                    m_charging         = ((pl[7] & 0x01U) != 0);
                                    m_temp_warn        = ((pl[7] & 0x02U) != 0);
                                    m_throttle_active  = ((pl[7] & 0x04U) != 0);
                                }
                                m_last_uart_rx_ms = m_ms_ticks;
                            }
                        }
                        bool is_dash_reply = (pl[0] == CAMILO_TO_DASH) ||
                                             (m_dash_poll_cmd != 0xFFU &&
                                              pl[0] == m_dash_poll_cmd &&
                                              (m_ms_ticks - m_dash_poll_ms) < 160U);
                        if (m_dash_poll_cmd != 0xFFU && pl[0] == m_dash_poll_cmd) {
                            m_dash_poll_cmd = 0xFFU;
                        }
                        if (!is_dash_reply && m_esc_reply_pending && pl[0] == m_esc_reply_cmd) {
                            m_esc_reply_pending = false;
                            m_esc_reply_cmd = 0xFFU;
                            m_esc_retry_len = 0U;
                            m_esc_retry_count = 0U;
                            m_dbg_wait_match++;
                        }
                        m_dbg_uart_pkt++;
                        m_dbg_last_cmd = pl[0];
                        if (m_conn_handle != BLE_CONN_HANDLE_INVALID && !is_dash_reply) {
                            ble_send_bytes(pkt, total);
                            /* Piggyback CAMILO_FROM_DASH & CAMILO_TO_DASH only on fast telemetry replies (not config transfers) */
                            bool is_cfg_pkt = (pl[0] == COMM_GET_MCCONF || pl[0] == COMM_GET_APPCONF ||
                                               pl[0] == COMM_SET_MCCONF || pl[0] == COMM_SET_APPCONF);
                            if (!is_cfg_pkt && m_powered && (m_ble_in_head == m_ble_in_tail) && (m_ms_ticks - m_ble_conn_ms) > 500U) {
                                if ((m_ms_ticks - m_last_adc_tx_ms) >= 20U) {
                                    send_raw_adc_to_esc();
                                }
                                if ((m_ms_ticks - m_last_camilo_ms) >= 120U) {
                                    uint8_t pl_c = CAMILO_TO_DASH;
                                    m_last_camilo_ms = m_ms_ticks;
                                    m_dash_poll_cmd = pl_c;
                                    m_dash_poll_ms  = m_ms_ticks;
                                    vesc_send_payload(&pl_c, 1);
                                }
                            }
                        }
                    }
                }
                break;
        }
    }
}

/* ---------------- Periodic 10ms Control & Display Loop ---------------- */
static void tick_timer_handler(void * p_context) {
    (void)p_context;
    m_ms_ticks += 10;
    m_tick_due = true;
}

static void run_tick_10ms(void) {

    m_adc_raw[ADC_CH_THROTTLE] = adc_read_channel(ADC_CH_THROTTLE);
    m_adc_raw[ADC_CH_BRAKE]    = adc_read_channel(ADC_CH_BRAKE);

    /* m_powered is initialized true and cleared on M365_MODE_OFF from STM32 */

    /* Send raw throttle/brake ADC to STM32 app_adc via CAMILO_FROM_DASH (no reply) */
    static uint8_t ctrl_div = 0;
    ctrl_div++;
    bool handshake_hold = (m_conn_handle != BLE_CONN_HANDLE_INVALID) &&
                          ((m_ms_ticks - m_ble_conn_ms) <= 500U);
    bool ble_quiet = !handshake_hold && ((m_ms_ticks - m_last_ble_tx_ms) > 80U);

    if (!m_boot_confirmed && m_ms_ticks >= 3000U) {
        m_boot_confirmed = true;
        const nrf_boot_ctrl_t *ctrl = (const nrf_boot_ctrl_t *)CTRL_PAGE_ADDR;
        if (ctrl->magic == CTRL_MAGIC && (ctrl->boot_flags & 0x10UL) != 0UL) {
            static uint32_t ok_flags;
            ok_flags = ctrl->boot_flags & ~0x10UL;
            (void)sd_flash_write((uint32_t *)(CTRL_PAGE_ADDR + offsetof(nrf_boot_ctrl_t, boot_flags)),
                                 &ok_flags, 1);
        }
    }

    if ((m_dash_ota_active || m_esc_ota_active) && ((m_ms_ticks - m_last_ble_tx_ms) > 3000U)) {
        m_dash_ota_active = false;
        m_esc_ota_active  = false;
    }

    bool uart_starving = (m_last_uart_rx_ms != 0U) && ((m_ms_ticks - m_last_uart_rx_ms) > 1000U);
    bool waiting_reply = ((m_dash_poll_cmd != 0xFFU) && ((m_ms_ticks - m_dash_poll_ms) < 30U)) ||
                         (m_esc_reply_pending && ((m_ms_ticks - m_esc_reply_ms) < 30U));
    if (m_powered && (ble_quiet || uart_starving) && !waiting_reply && !m_dash_ota_active && !m_esc_ota_active && (m_ble_in_head == m_ble_in_tail)) {
        if ((uart_starving && (m_ms_ticks - m_last_camilo_ms) >= 200U) || (!uart_starving && (ctrl_div % 4U) == 0U)) {
            uint8_t pl = CAMILO_TO_DASH;
            m_last_camilo_ms = m_ms_ticks;
            m_dash_poll_cmd  = pl;
            m_dash_poll_ms   = m_ms_ticks;
            vesc_send_payload(&pl, 1);
        } else if (!uart_starving && (ctrl_div % 2U) == 1U) {
            send_raw_adc_to_esc();
        }
    }

    /* Update TM1637 every 40ms for smooth animations */
    if (!m_manual_disp && (ctrl_div % 4U) == 0U) {
        if ((!m_powered && !m_demo_mode) ||
            (m_last_uart_rx_ms == 0 && m_ms_ticks < 120U && !m_demo_mode && !m_dash_ota_active && !m_esc_ota_active && !m_ota_done_flag)) {
            uint8_t zero[6] = {0, 0, 0, 0, 0, 0};
            tm1637_write_raw(zero, 0);
        } else if (m_demo_mode) {
            dash_ui_tick(&m_demo_in, m_ms_ticks);
        } else {
            uint32_t timeout_ms = 5000U;
            bool uart_timeout = (m_last_uart_rx_ms != 0) &&
                                ((m_ms_ticks - m_last_uart_rx_ms) > timeout_ms);
            xiaomi_fault_info_t fr = vesc_fault_to_xiaomi(m_vesc_fault, uart_timeout);
            int32_t thr_q10 = map_clamp_q10(m_adc_raw[ADC_CH_THROTTLE], THROTTLE_ADC_MIN, THROTTLE_ADC_MAX);
            dash_ui_input_t ui_in = {
                .speed_kmh       = m_speed_kmh,
                .batt_pct        = m_batt_pct,
                .v_bat_100       = m_v_bat_100,
                .throttle_active = m_has_camilo_flags ? m_throttle_active : (thr_q10 > 20),
                .charging        = m_charging,
                .headlight       = m_headlight,
                .ble_conn        = (m_conn_handle != BLE_CONN_HANDLE_INVALID),
                .ride_mode       = m_mode,
                .error_code      = (fr.xiaomi_code != 0) ? fr.xiaomi_code : m_fault_code,
                .error_temp      = (fr.temp_icon || m_temp_warn),
                .ota_pct         = m_ota_pct,
                .ota_active      = (m_dash_ota_active || m_esc_ota_active),
                .ota_done        = m_ota_done_flag,
            };
            dash_ui_tick(&ui_in, m_ms_ticks);
        }
    }
}

/* ---------------- BLE Stack & Services ---------------- */
static void gap_params_init(void) {
    uint32_t                err_code;
    ble_gap_conn_params_t   gap_conn_params;
    ble_gap_conn_sec_mode_t sec_mode;

    BLE_GAP_CONN_SEC_MODE_SET_OPEN(&sec_mode);
    err_code = sd_ble_gap_device_name_set(&sec_mode,
                                          (const uint8_t *)DEVICE_NAME,
                                          strlen(DEVICE_NAME));
    APP_ERROR_CHECK(err_code);

    memset(&gap_conn_params, 0, sizeof(gap_conn_params));
    gap_conn_params.min_conn_interval = MIN_CONN_INTERVAL;
    gap_conn_params.max_conn_interval = MAX_CONN_INTERVAL;
    gap_conn_params.slave_latency     = SLAVE_LATENCY;
    gap_conn_params.conn_sup_timeout  = CONN_SUP_TIMEOUT;

    err_code = sd_ble_gap_ppcp_set(&gap_conn_params);
    APP_ERROR_CHECK(err_code);
}

static void services_init(void) {
    uint32_t       err_code;
    ble_nus_init_t nus_init;

    memset(&nus_init, 0, sizeof(nus_init));
    nus_init.data_handler = nus_data_handler;

    err_code = ble_nus_init(&m_nus, &nus_init);
    APP_ERROR_CHECK(err_code);
}

static void on_conn_params_evt(ble_conn_params_evt_t * p_evt) {
    (void)p_evt; /* Never drop BLE connection if host rejects conn param update */
}

static void conn_params_error_handler(uint32_t nrf_error) {
    APP_ERROR_HANDLER(nrf_error);
}

static void conn_params_init(void) {
    uint32_t               err_code;
    ble_conn_params_init_t cp_init;

    memset(&cp_init, 0, sizeof(cp_init));
    cp_init.p_conn_params                  = NULL;
    cp_init.first_conn_params_update_delay = FIRST_CONN_PARAMS_UPDATE_DELAY;
    cp_init.next_conn_params_update_delay  = NEXT_CONN_PARAMS_UPDATE_DELAY;
    cp_init.max_conn_params_update_count   = MAX_CONN_PARAMS_UPDATE_COUNT;
    cp_init.start_on_notify_cccd_handle    = BLE_GATT_HANDLE_INVALID;
    cp_init.disconnect_on_fail             = false;
    cp_init.evt_handler                    = on_conn_params_evt;
    cp_init.error_handler                  = conn_params_error_handler;

    err_code = ble_conn_params_init(&cp_init);
    APP_ERROR_CHECK(err_code);
}

static void on_adv_evt(ble_adv_evt_t ble_adv_evt) {
    (void)ble_adv_evt;
}

static void on_ble_evt(ble_evt_t * p_ble_evt) {
    uint32_t err_code;

    switch (p_ble_evt->header.evt_id) {
        case BLE_GAP_EVT_CONNECTED:
            m_conn_handle = p_ble_evt->evt.gap_evt.conn_handle;
            m_ble_conn_ms    = m_ms_ticks;
            m_last_ble_tx_ms = m_ms_ticks;
            m_dash_poll_cmd  = 0xFFU;
            m_esc_reply_pending = false;
            m_esc_reply_cmd = 0xFFU;
            m_esc_retry_len = 0U;
            m_esc_retry_count = 0U;
            m_ble_rx_st = 0; m_ble_raw_idx = 0; m_ble_bypass_rem = 0;
            break;

        case BLE_GAP_EVT_DISCONNECTED:
            m_conn_handle = BLE_CONN_HANDLE_INVALID;
            m_ble_out_head = 0;
            m_ble_out_tail = 0;
            m_ble_in_head = 0;
            m_ble_in_tail = 0;
            m_dash_ota_active = false;
            m_esc_ota_active  = false;
            m_ota_done_flag   = false;
            m_esc_reply_pending = false;
            m_esc_reply_cmd = 0xFFU;
            m_esc_retry_len = 0U;
            m_esc_retry_count = 0U;
            m_ble_rx_st = 0; m_ble_raw_idx = 0; m_ble_bypass_rem = 0;
            break;

        case BLE_GAP_EVT_SEC_PARAMS_REQUEST: {
            ble_gap_sec_params_t sec_params;
            memset(&sec_params, 0, sizeof(sec_params));
            sec_params.bond         = 0;
            sec_params.mitm         = 0;
            sec_params.io_caps      = BLE_GAP_IO_CAPS_NONE;
            sec_params.oob          = 0;
            sec_params.min_key_size = 7;
            sec_params.max_key_size = 16;
            err_code = sd_ble_gap_sec_params_reply(m_conn_handle, BLE_GAP_SEC_STATUS_SUCCESS, &sec_params, NULL);
            APP_ERROR_CHECK(err_code);
        } break;

        case BLE_GATTS_EVT_SYS_ATTR_MISSING:
            err_code = sd_ble_gatts_sys_attr_set(m_conn_handle, NULL, 0, 0);
            APP_ERROR_CHECK(err_code);
            break;

        case BLE_GATTC_EVT_TIMEOUT:
            err_code = sd_ble_gap_disconnect(p_ble_evt->evt.gattc_evt.conn_handle,
                                             BLE_HCI_REMOTE_USER_TERMINATED_CONNECTION);
            APP_ERROR_CHECK(err_code);
            break;

        case BLE_GATTS_EVT_TIMEOUT:
            err_code = sd_ble_gap_disconnect(p_ble_evt->evt.gatts_evt.conn_handle,
                                             BLE_HCI_REMOTE_USER_TERMINATED_CONNECTION);
            APP_ERROR_CHECK(err_code);
            break;

        default:
            break;
    }
}

static void on_sys_evt(uint32_t sys_evt) {
    if (sys_evt == NRF_EVT_FLASH_OPERATION_SUCCESS) {
        m_flash_err = 0;
        m_flash_done = true;
    } else if (sys_evt == NRF_EVT_FLASH_OPERATION_ERROR) {
        m_flash_err = 1;
        m_flash_done = true;
    }
}

static void ble_evt_dispatch(ble_evt_t * p_ble_evt) {
    ble_conn_params_on_ble_evt(p_ble_evt);
    ble_nus_on_ble_evt(&m_nus, p_ble_evt);
    on_ble_evt(p_ble_evt);
    ble_advertising_on_ble_evt(p_ble_evt);
}

static void ble_stack_init(void) {
    uint32_t err_code;

    nrf_clock_lf_cfg_t clock_lf_cfg = {
        .source        = NRF_CLOCK_LF_SRC_RC,
        .rc_ctiv       = 16,
        .rc_temp_ctiv  = 2,
        .xtal_accuracy = NRF_CLOCK_LF_XTAL_ACCURACY_250_PPM
    };

    SOFTDEVICE_HANDLER_INIT(&clock_lf_cfg, NULL);

    ble_enable_params_t ble_enable_params;
    err_code = softdevice_enable_get_default_config(CENTRAL_LINK_COUNT,
                                                    PERIPHERAL_LINK_COUNT,
                                                    &ble_enable_params);
    APP_ERROR_CHECK(err_code);

    CHECK_RAM_START_ADDR(CENTRAL_LINK_COUNT, PERIPHERAL_LINK_COUNT);

    ble_enable_params.gatts_enable_params.service_changed = IS_SRVC_CHANGED_CHARACT_PRESENT;
    err_code = softdevice_enable(&ble_enable_params);
    APP_ERROR_CHECK(err_code);

    err_code = softdevice_ble_evt_handler_set(ble_evt_dispatch);
    APP_ERROR_CHECK(err_code);
    err_code = softdevice_sys_evt_handler_set(on_sys_evt);
    APP_ERROR_CHECK(err_code);
}

static void advertising_init(void) {
    uint32_t               err_code;
    ble_advdata_t          advdata;
    ble_advdata_t          scanrsp;
    ble_adv_modes_config_t options;

    memset(&advdata, 0, sizeof(advdata));
    advdata.name_type          = BLE_ADVDATA_FULL_NAME;
    advdata.include_appearance = false;
    advdata.flags              = BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE;

    memset(&scanrsp, 0, sizeof(scanrsp));
    scanrsp.uuids_complete.uuid_cnt = sizeof(m_adv_uuids) / sizeof(m_adv_uuids[0]);
    scanrsp.uuids_complete.p_uuids  = m_adv_uuids;

    memset(&options, 0, sizeof(options));
    options.ble_adv_fast_enabled  = true;
    options.ble_adv_fast_interval = APP_ADV_INTERVAL;
    options.ble_adv_fast_timeout  = APP_ADV_TIMEOUT_IN_SECONDS;

    err_code = ble_advertising_init(&advdata, &scanrsp, &options, on_adv_evt, NULL);
    APP_ERROR_CHECK(err_code);
}

static void timers_init(void) {
    APP_TIMER_INIT(APP_TIMER_PRESCALER, APP_TIMER_OP_QUEUE_SIZE, false);
    app_timer_create(&m_tick_timer_id, APP_TIMER_MODE_REPEATED, tick_timer_handler);
    app_timer_create(&m_beep_timer_id, APP_TIMER_MODE_SINGLE_SHOT, beep_timer_handler);
}

static void ble_send_vesc_ack(uint8_t cmd, uint8_t ok) {
    uint8_t pl[2] = { cmd, ok };
    uint8_t fr[7];
    uint16_t crc = vesc_crc16(pl, 2);
    fr[0] = 0x02; fr[1] = 2; fr[2] = pl[0]; fr[3] = pl[1];
    fr[4] = (uint8_t)(crc >> 8); fr[5] = (uint8_t)(crc & 0xFF); fr[6] = 0x03;
    ble_send_bytes(fr, sizeof(fr));
}

static void handle_dash_ota_frame(const uint8_t *pl, uint16_t len) {
    if (len == 0) return;
    if (pl[0] == OTA_DASH_BEGIN && len >= 9) {
        m_ota_total_size = ((uint32_t)pl[1] << 24) | ((uint32_t)pl[2] << 16) |
                           ((uint32_t)pl[3] << 8) | pl[4];
        m_dash_ota_active = true;
        m_ota_pct = 0;
        send_zero_adc_to_esc();
        buzzer_play(MELODY_OTA_START);
        bool ok = (m_ota_total_size >= 1024U && m_ota_total_size <= SLOT_MAX_SIZE);
        uint32_t pages = (m_ota_total_size + 1023U) / 1024U;
        for (uint32_t p = 0; ok && p < pages; p++) {
            ok = sd_erase_sync((SLOT_B_ADDR / 1024U) + p);
        }
        ble_send_vesc_ack(OTA_DASH_BEGIN, ok ? 1 : 0);
    } else if (pl[0] == OTA_DASH_DATA && len >= 6) {
        uint32_t off = ((uint32_t)pl[1] << 24) | ((uint32_t)pl[2] << 16) |
                       ((uint32_t)pl[3] << 8) | pl[4];
        uint16_t dlen = len - 5U;
        bool ok = false;
        if (off + dlen <= SLOT_MAX_SIZE && (off & 3U) == 0U && dlen <= 256U) {
            static uint32_t wbuf[64];
            memset(wbuf, 0xFF, sizeof(wbuf));
            memcpy(wbuf, &pl[5], dlen);
            ok = sd_write_sync((uint32_t *)(SLOT_B_ADDR + off), wbuf, (dlen + 3U) / 4U);
            if (m_ota_total_size > 0) {
                m_ota_pct = (uint8_t)(((off + dlen) * 100UL) / m_ota_total_size);
            }
            dash_ui_input_t ota_ui = { .ota_active = true, .ota_pct = m_ota_pct, .ble_conn = true };
            dash_ui_tick(&ota_ui, m_ms_ticks);
        }
        ble_send_vesc_ack(OTA_DASH_DATA, ok ? 1 : 0);
    } else if (pl[0] == OTA_DASH_FINISH && len >= 9) {
        uint32_t sz = ((uint32_t)pl[1] << 24) | ((uint32_t)pl[2] << 16) |
                      ((uint32_t)pl[3] << 8) | pl[4];
        uint32_t ecrc = ((uint32_t)pl[5] << 24) | ((uint32_t)pl[6] << 16) |
                        ((uint32_t)pl[7] << 8) | pl[8];
        bool ok = (sz >= 1024U && sz <= SLOT_MAX_SIZE &&
                   crc32_calc((const uint8_t *)SLOT_B_ADDR, sz) == ecrc);
        if (ok) {
            nrf_boot_ctrl_t next = {
                .magic = CTRL_MAGIC, .state = 1UL,
                .app_size = 0, .app_crc32 = 0,
                .stag_size = sz, .stag_crc32 = ecrc,
                .boot_flags = 0xFFFFFFF7UL
            };
            ok = sd_erase_sync(CTRL_PAGE_ADDR / 1024U) &&
                 sd_write_sync((uint32_t *)CTRL_PAGE_ADDR, (const uint32_t *)&next, sizeof(next) / 4U);
        }
        ble_send_vesc_ack(OTA_DASH_FINISH, ok ? 1 : 0);
        if (ok) {
            m_dash_ota_active = false;
            m_ota_done_flag = true;
            buzzer_play(MELODY_OTA_DONE);
            dash_ui_input_t ota_ui = { .ota_done = true, .ble_conn = true };
            dash_ui_tick(&ota_ui, m_ms_ticks);
            for (int d = 0; d < 300; d++) {
                ble_drain_tx();
                nrf_delay_ms(10);
            }
            NVIC_SystemReset();
        }
        m_dash_ota_active = false;
    }
}

static void process_ble_in(void) {
    if (m_ble_in_tail == m_ble_in_head) return;

    static uint8_t raw_buf[300];

    while (m_ble_in_tail != m_ble_in_head) {
        if (!m_dash_ota_active && m_esc_reply_pending) {
            if ((m_ms_ticks - m_esc_reply_ms) < m_esc_reply_tmo) {
                break;
            }
            if (m_esc_retry_count == 0U && m_esc_retry_len > 0U) {
                m_esc_retry_count = 1U;
                m_esc_reply_ms = m_ms_ticks;
                m_dbg_wait_retry++;
                uart_hd_send(m_esc_retry_frame, m_esc_retry_len);
                break;
            }
            m_esc_reply_pending = false;
            m_esc_reply_cmd = 0xFFU;
            m_esc_retry_len = 0U;
            m_esc_retry_count = 0U;
            m_dbg_wait_timeout++;
        }
        if (m_ble_bypass_rem > 0) {
            uint8_t chunk[64];
            uint16_t n = 0;
            while (m_ble_in_tail != m_ble_in_head && m_ble_bypass_rem > 0 && n < sizeof(chunk)) {
                chunk[n++] = m_ble_in_ring[m_ble_in_tail];
                m_ble_in_tail = (m_ble_in_tail + 1U) & (BLE_IN_RING_SIZE - 1U);
                m_ble_bypass_rem--;
            }
            if (n > 0 && !m_dash_ota_active) {
                uart_hd_send(chunk, n);
            }
            continue;
        }

        uint8_t b = m_ble_in_ring[m_ble_in_tail];
        m_ble_in_tail = (m_ble_in_tail + 1U) & (BLE_IN_RING_SIZE - 1U);

        if (m_dash_ota_active || m_ble_rx_st > 0 || b == 0x02 || b == 0x03) {
            if (m_ble_raw_idx < sizeof(raw_buf)) raw_buf[m_ble_raw_idx++] = b;
            switch (m_ble_rx_st) {
                case 0:
                    m_ble_raw_idx = 1; raw_buf[0] = b;
                    m_ble_rx_st = (b == 0x02) ? 1 : 2;
                    break;
                case 1:
                    if (b >= 1 && b <= 255) { m_ble_pay_len = b; m_ble_hdr_len = 2; m_ble_rx_st = 4; }
                    else { uart_hd_send(raw_buf, m_ble_raw_idx); m_ble_raw_idx = 0; m_ble_rx_st = 0; }
                    break;
                case 2:
                    m_ble_pay_len = (uint16_t)b << 8; m_ble_rx_st = 3;
                    break;
                case 3:
                    m_ble_pay_len |= b; m_ble_hdr_len = 3;
                    if (m_ble_pay_len >= 1 && m_ble_pay_len <= 280) {
                        m_ble_rx_st = 4;
                    } else {
                        uart_hd_send(raw_buf, m_ble_raw_idx);
                        m_ble_bypass_rem = (m_ble_pay_len > 0 && m_ble_pay_len <= 600) ? (m_ble_pay_len + 3U) : 0U;
                        m_ble_raw_idx = 0; m_ble_rx_st = 0;
                    }
                    break;
                case 4:
                    if (m_ble_raw_idx >= m_ble_hdr_len + m_ble_pay_len + 3U) {
                        uint8_t cmd = raw_buf[m_ble_hdr_len];
                        uint16_t rx_crc = ((uint16_t)raw_buf[m_ble_hdr_len + m_ble_pay_len] << 8) | raw_buf[m_ble_hdr_len + m_ble_pay_len + 1U];
                        bool valid = (raw_buf[m_ble_raw_idx - 1U] == 0x03) &&
                                     (vesc_crc16(&raw_buf[m_ble_hdr_len], m_ble_pay_len) == rx_crc);
                        if (valid && (cmd == OTA_DASH_BEGIN || cmd == OTA_DASH_DATA || cmd == OTA_DASH_FINISH)) {
                            handle_dash_ota_frame(&raw_buf[m_ble_hdr_len], m_ble_pay_len);
                        } else {
                            if (valid) {
                                /* STM32 bootloader uses 30/31/32, which overlap VESC app
                                 * COMM_ALIVE(30)/COMM_GET_DECODED_PPM(31)/COMM_GET_DECODED_ADC(32).
                                 * Guard by payload length and active ESC-OTA state so VESC Tool
                                 * telemetry never triggers false OTA UI ("00" / "dn"). */
                                if (cmd == COMM_JUMP_TO_BOOTLOADER && m_ble_pay_len == 1U) {
                                    m_esc_ota_active = true;
                                    m_ota_done_flag = false;
                                    m_ota_pct = 0;
                                    send_zero_adc_to_esc();
                                    buzzer_play(MELODY_OTA_START);
                                    dash_ui_input_t ota_ui = { .ota_active = true, .ota_pct = 0, .ble_conn = true };
                                    dash_ui_tick(&ota_ui, m_ms_ticks);
                                } else if (cmd == COMM_ERASE_NEW_APP && m_ble_pay_len == 5U) {
                                    m_esc_ota_active = true;
                                    m_ota_done_flag = false;
                                    m_ota_pct = 0;
                                    send_zero_adc_to_esc();
                                    m_ota_total_size = ((uint32_t)raw_buf[m_ble_hdr_len + 1] << 24) |
                                                       ((uint32_t)raw_buf[m_ble_hdr_len + 2] << 16) |
                                                       ((uint32_t)raw_buf[m_ble_hdr_len + 3] << 8) |
                                                       raw_buf[m_ble_hdr_len + 4];
                                    dash_ui_input_t ota_ui = { .ota_active = true, .ota_pct = 0, .ble_conn = true };
                                    dash_ui_tick(&ota_ui, m_ms_ticks);
                                } else if (m_esc_ota_active && cmd == COMM_WRITE_NEW_APP_DATA && m_ble_pay_len >= 6U && m_ota_total_size > 0U) {
                                    uint32_t off = ((uint32_t)raw_buf[m_ble_hdr_len + 1] << 24) |
                                                   ((uint32_t)raw_buf[m_ble_hdr_len + 2] << 16) |
                                                   ((uint32_t)raw_buf[m_ble_hdr_len + 3] << 8) |
                                                   raw_buf[m_ble_hdr_len + 4];
                                    m_ota_pct = (uint8_t)(((off + (m_ble_pay_len - 5U)) * 100UL) / m_ota_total_size);
                                    dash_ui_input_t ota_ui = { .ota_active = true, .ota_pct = m_ota_pct, .ble_conn = true };
                                    dash_ui_tick(&ota_ui, m_ms_ticks);
                                } else if (m_esc_ota_active && cmd == COMM_OTA_FINISH && m_ble_pay_len == 9U) {
                                    m_esc_ota_active = false;
                                    m_ota_done_flag = true;
                                    buzzer_play(MELODY_OTA_DONE);
                                    dash_ui_input_t ota_ui = { .ota_done = true, .ble_conn = true };
                                    dash_ui_tick(&ota_ui, m_ms_ticks);
                                }
                            }
                            if (!m_dash_ota_active) {
                                uart_hd_send(raw_buf, m_ble_raw_idx);
                                /* GET_STATS is polled by VESC Tool, but this ESC firmware
                                 * has no COMM_GET_STATS handler and sends no reply. Don't
                                 * stall the BLE command stream waiting for one. */
                                bool wait_for_reply = valid && (
                                    cmd == COMM_FW_VERSION ||
                                    cmd == COMM_GET_VALUES ||
                                    cmd == COMM_GET_MCCONF ||
                                    cmd == COMM_GET_APPCONF ||
                                    cmd == COMM_GET_VALUES_SETUP ||
                                    cmd == COMM_GET_VALUES_SELECTIVE ||
                                    cmd == COMM_GET_VALUES_SETUP_SELECTIVE ||
                                    cmd == COMM_GET_IMU_DATA ||
                                    cmd == COMM_GET_DECODED_PPM ||
                                    cmd == COMM_GET_DECODED_ADC ||
                                    cmd == COMM_GET_DECODED_CHUK ||
                                    cmd == COMM_GET_DECODED_BALANCE ||
                                    cmd == COMM_BMS_GET_VALUES);
                                if (!m_dash_ota_active && wait_for_reply) {
                                    m_esc_reply_pending = true;
                                    m_esc_reply_cmd = cmd;
                                    m_esc_reply_ms = m_ms_ticks;
                                    m_esc_retry_len = 0U;
                                    m_esc_retry_count = 0U;
                                    if (m_ble_raw_idx <= sizeof(m_esc_retry_frame) &&
                                        (cmd == COMM_FW_VERSION || cmd == COMM_GET_VALUES ||
                                         cmd == COMM_GET_VALUES_SETUP || cmd == COMM_GET_VALUES_SELECTIVE ||
                                         cmd == COMM_GET_VALUES_SETUP_SELECTIVE || cmd == COMM_GET_IMU_DATA ||
                                         cmd == COMM_GET_DECODED_PPM || cmd == COMM_GET_DECODED_ADC ||
                                         cmd == COMM_GET_DECODED_CHUK || cmd == COMM_GET_DECODED_BALANCE ||
                                         cmd == COMM_BMS_GET_VALUES)) {
                                        memcpy(m_esc_retry_frame, raw_buf, m_ble_raw_idx);
                                        m_esc_retry_len = (uint8_t)m_ble_raw_idx;
                                    }
                                    /* m_ms_ticks advances in 10 ms steps. Give the
                                     * half-duplex STM32 enough time to finish larger
                                     * telemetry replies before releasing the next query. */
                                    m_esc_reply_tmo = 120U;
                                    m_dbg_wait_sent++;
                                }
                            }
                        }
                        m_ble_raw_idx = 0; m_ble_rx_st = 0;
                        if (!m_dash_ota_active && m_esc_reply_pending) {
                            break;
                        }
                    }
                    break;
            }
        } else {
            uart_hd_send(&b, 1);
        }
    }
}

int main(void) {
    uint32_t err_code;

    NRF_GPIO->PIN_CNF[PIN_CTRL_OUT] = 3;
    NRF_GPIO->OUTCLR = (1UL << PIN_CTRL_OUT);

    timers_init();
    buzzer_init();
    dash_btn_init(PIN_BUTTON);
    tm1637_init();
    dash_ui_init();

    ble_stack_init();
    sd_clock_hfclk_request();
    gap_params_init();
    services_init();
    advertising_init();
    conn_params_init();
    uart_hd_init();

    sd_ble_gap_tx_power_set(4); /* +4 dBm max TX power */

    err_code = ble_advertising_start(BLE_ADV_MODE_FAST);
    APP_ERROR_CHECK(err_code);

    app_timer_start(m_tick_timer_id, APP_TIMER_TICKS(10, APP_TIMER_PRESCALER), NULL);
    buzzer_play(MELODY_STARTUP);

    for (;;) {
        if (m_ble_in_tail != m_ble_in_head) {
            /* Let any in-flight dashboard poll reply finish before taking the 1-wire bus */
            for (int w = 0; w < 4 && m_dash_poll_cmd != 0xFFU && (m_ms_ticks - m_dash_poll_ms) < 40U; w++) {
                process_uart_rx();
                ble_drain_tx();
                nrf_delay_ms(1);
            }
            process_ble_in();
        }
        process_uart_rx();
        ble_drain_tx();
        if (m_tick_due) {
            m_tick_due = false;
            run_tick_10ms();
        }
        ble_drain_tx();
        err_code = sd_app_evt_wait();
        APP_ERROR_CHECK(err_code);
    }
}
