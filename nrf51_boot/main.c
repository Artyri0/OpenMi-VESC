#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "nordic_common.h"
#include "nrf.h"
#include "nrf_mbr.h"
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

#define SLOT_A_ADDR       0x0001B000UL
#define SLOT_B_ADDR       0x00029000UL
#define SLOT_MAX_SIZE     0x0000E000UL /* 56 KB */
#define CTRL_PAGE_ADDR    0x0003FC00UL
#define CTRL_MAGIC        0x53414458UL /* "XDAS" little-endian */
#define DFU_GPREGRET_VAL  0xB1UL

#define STATE_OK          0UL
#define STATE_PENDING     1UL

#define OTA_DASH_BEGIN    210
#define OTA_DASH_DATA     211
#define OTA_DASH_FINISH   212
#define COMM_FW_VERSION   0
#define COMM_REBOOT       29

typedef struct {
    uint32_t magic;
    uint32_t state;
    uint32_t app_size;
    uint32_t app_crc32;
    uint32_t stag_size;
    uint32_t stag_crc32;
    uint32_t boot_flags; /* bit4=0: confirmed OK; bits0..2: 3 trial attempts */
} nrf_boot_ctrl_t;

#define DEVICE_NAME                     "Xiaomi-VESC-DFU"
#define IS_SRVC_CHANGED_CHARACT_PRESENT 0
#define CENTRAL_LINK_COUNT              0
#define PERIPHERAL_LINK_COUNT           1
#define APP_ADV_INTERVAL                64
#define APP_ADV_TIMEOUT_IN_SECONDS      0
#define APP_TIMER_PRESCALER             0
#define APP_TIMER_OP_QUEUE_SIZE         4
#define MIN_CONN_INTERVAL               MSEC_TO_UNITS(7.5, UNIT_1_25_MS)
#define MAX_CONN_INTERVAL               MSEC_TO_UNITS(15, UNIT_1_25_MS)
#define SLAVE_LATENCY                   0
#define CONN_SUP_TIMEOUT                MSEC_TO_UNITS(4000, UNIT_10_MS)
#define FIRST_CONN_PARAMS_UPDATE_DELAY  APP_TIMER_TICKS(300, APP_TIMER_PRESCALER)
#define NEXT_CONN_PARAMS_UPDATE_DELAY   APP_TIMER_TICKS(30000, APP_TIMER_PRESCALER)
#define MAX_CONN_PARAMS_UPDATE_COUNT    3

static ble_nus_t  m_nus;
static uint16_t   m_conn_handle = BLE_CONN_HANDLE_INVALID;
static ble_uuid_t m_adv_uuids[] = {{BLE_UUID_NUS_SERVICE, BLE_UUID_TYPE_VENDOR_BEGIN}};
static volatile bool m_flash_done = false;
static volatile uint32_t m_flash_err = 0;

static uint32_t m_ota_total_size = 0;
static uint32_t m_ota_expected_crc = 0;
static uint8_t  m_rx_pkt[280];
static uint16_t m_rx_pay_len = 0, m_rx_idx = 0, m_rx_crc = 0;
static uint8_t  m_rx_st = 0;

static const uint8_t kSegDigits[10] = {0x3F,0x06,0x5B,0x4F,0x66,0x6D,0x7D,0x07,0x7F,0x6F};

static void show_dfu_tag(void) {
    uint8_t buf[6] = {0x5E /* d */, 0, 0x71 /* F */, 0, 0, TM_ICON_BLE};
    tm1637_write_raw(buf, 7);
}

static void show_pct(uint8_t pct) {
    if (pct > 99) pct = 99;
    uint8_t buf[6] = {kSegDigits[pct / 10], 0, kSegDigits[pct % 10], 0, 0, TM_ICON_BLE};
    tm1637_write_raw(buf, 7);
}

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

static uint16_t vesc_crc16(const uint8_t *buf, uint16_t len) {
    uint16_t c = 0;
    for (uint16_t i = 0; i < len; i++) {
        c ^= (uint16_t)buf[i] << 8;
        for (uint8_t b = 0; b < 8; b++) {
            c = (c & 0x8000U) ? (uint16_t)((c << 1) ^ 0x1021U) : (uint16_t)(c << 1);
        }
    }
    return c;
}

/* ---------------- Raw NVMC Helpers (pre-SoftDevice) ---------------- */
static void nvmc_wait(void) {
    while (NRF_NVMC->READY == NVMC_READY_READY_Busy) {}
}

static void nvmc_erase_page(uint32_t addr) {
    NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Een;
    nvmc_wait();
    NRF_NVMC->ERASEPAGE = addr;
    nvmc_wait();
    NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Ren;
    nvmc_wait();
}

static void nvmc_write_word(uint32_t addr, uint32_t val) {
    NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Wen;
    nvmc_wait();
    *(volatile uint32_t *)addr = val;
    nvmc_wait();
    NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Ren;
    nvmc_wait();
}

static void copy_slot_b_to_a(const nrf_boot_ctrl_t *ctrl) {
    if (ctrl->stag_size < 1024U || ctrl->stag_size > SLOT_MAX_SIZE) return;
    if (crc32_calc((const uint8_t *)SLOT_B_ADDR, ctrl->stag_size) != ctrl->stag_crc32) return;

    uint32_t pages = (ctrl->stag_size + 1023U) / 1024U;
    for (uint32_t p = 0; p < pages; p++) {
        nvmc_erase_page(SLOT_A_ADDR + p * 1024U);
    }
    uint32_t words = (ctrl->stag_size + 3U) / 4U;
    const uint32_t *src = (const uint32_t *)SLOT_B_ADDR;
    for (uint32_t w = 0; w < words; w++) {
        nvmc_write_word(SLOT_A_ADDR + w * 4U, src[w]);
    }

    nrf_boot_ctrl_t next = {
        .magic = CTRL_MAGIC,
        .state = STATE_OK,
        .app_size = ctrl->stag_size,
        .app_crc32 = ctrl->stag_crc32,
        .stag_size = 0,
        .stag_crc32 = 0,
        .boot_flags = 0xFFFFFFF7UL /* 3 trial boots */
    };
    nvmc_erase_page(CTRL_PAGE_ADDR);
    const uint32_t *cw = (const uint32_t *)&next;
    for (uint32_t i = 0; i < sizeof(next) / 4U; i++) {
        nvmc_write_word(CTRL_PAGE_ADDR + i * 4U, cw[i]);
    }
}

static bool app_is_valid(const nrf_boot_ctrl_t *ctrl) {
    uint32_t sp = *(const volatile uint32_t *)SLOT_A_ADDR;
    if ((sp & 0x2FFE0000UL) != 0x20000000UL) return false;
    if (ctrl->magic != CTRL_MAGIC) return false;
    if (ctrl->app_size < 1024U || ctrl->app_size > SLOT_MAX_SIZE) return false;
    return crc32_calc((const uint8_t *)SLOT_A_ADDR, ctrl->app_size) == ctrl->app_crc32;
}

static void jump_to_app(void) {
    sd_mbr_command_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.command = SD_MBR_COMMAND_INIT_SD;
    (void)sd_mbr_command(&cmd);
    NVIC->ICER[0] = 0xFFFFFFFFUL;
    (void)sd_softdevice_vector_table_base_set(SLOT_A_ADDR);
    __ASM volatile (
        "ldr r1, [%0]      \n"
        "msr msp, r1       \n"
        "ldr r0, [%0, #4]  \n"
        "bx  r0            \n"
        : : "r" (SLOT_A_ADDR) : "r0", "r1"
    );
    for (;;) {}
}

/* ---------------- SoftDevice Flash Helpers (DFU mode) ---------------- */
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

static void ble_send_vesc(const uint8_t *pl, uint16_t len) {
    if (m_conn_handle == BLE_CONN_HANDLE_INVALID || !m_nus.is_notification_enabled) return;
    uint8_t frame[40];
    if (len > 32) return;
    frame[0] = 0x02;
    frame[1] = (uint8_t)len;
    memcpy(&frame[2], pl, len);
    uint16_t crc = vesc_crc16(pl, len);
    frame[2 + len] = (uint8_t)(crc >> 8);
    frame[3 + len] = (uint8_t)(crc & 0xFF);
    frame[4 + len] = 0x03;
    uint16_t total = len + 5U;
    uint16_t off = 0;
    while (off < total) {
        uint16_t ch = (total - off > 20) ? 20 : (total - off);
        for (int t = 0; t < 100; t++) {
            uint32_t err = ble_nus_string_send(&m_nus, &frame[off], ch);
            if (err == NRF_SUCCESS) break;
            nrf_delay_ms(1);
        }
        off += ch;
    }
}

static void handle_ota_packet(const uint8_t *pl, uint16_t len) {
    if (len == 0) return;
    if (pl[0] == COMM_FW_VERSION) {
        uint8_t resp[24];
        uint16_t i = 0;
        resp[i++] = COMM_FW_VERSION;
        resp[i++] = 5; resp[i++] = 2;
        const char *s = "XDAS-DFU";
        while (*s) resp[i++] = (uint8_t)*s++;
        resp[i++] = 0;
        ble_send_vesc(resp, i);
    } else if (pl[0] == OTA_DASH_BEGIN && len >= 9) {
        m_ota_total_size = ((uint32_t)pl[1] << 24) | ((uint32_t)pl[2] << 16) |
                           ((uint32_t)pl[3] << 8) | pl[4];
        m_ota_expected_crc = ((uint32_t)pl[5] << 24) | ((uint32_t)pl[6] << 16) |
                             ((uint32_t)pl[7] << 8) | pl[8];
        bool ok = (m_ota_total_size >= 1024U && m_ota_total_size <= SLOT_MAX_SIZE);
        uint32_t pages = (m_ota_total_size + 1023U) / 1024U;
        for (uint32_t p = 0; ok && p < pages; p++) {
            ok = sd_erase_sync((SLOT_B_ADDR / 1024U) + p);
        }
        show_pct(0);
        uint8_t resp[2] = { OTA_DASH_BEGIN, ok ? 1 : 0 };
        ble_send_vesc(resp, 2);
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
                uint8_t pct = (uint8_t)(((off + dlen) * 100UL) / m_ota_total_size);
                show_pct(pct);
            }
        }
        uint8_t resp[2] = { OTA_DASH_DATA, ok ? 1 : 0 };
        ble_send_vesc(resp, 2);
    } else if (pl[0] == OTA_DASH_FINISH && len >= 9) {
        uint32_t sz = ((uint32_t)pl[1] << 24) | ((uint32_t)pl[2] << 16) |
                      ((uint32_t)pl[3] << 8) | pl[4];
        uint32_t ecrc = ((uint32_t)pl[5] << 24) | ((uint32_t)pl[6] << 16) |
                        ((uint32_t)pl[7] << 8) | pl[8];
        bool ok = (sz >= 1024U && sz <= SLOT_MAX_SIZE &&
                   crc32_calc((const uint8_t *)SLOT_B_ADDR, sz) == ecrc);
        if (ok) {
            nrf_boot_ctrl_t next = {
                .magic = CTRL_MAGIC,
                .state = STATE_PENDING,
                .app_size = 0,
                .app_crc32 = 0,
                .stag_size = sz,
                .stag_crc32 = ecrc,
                .boot_flags = 0xFFFFFFF7UL
            };
            ok = sd_erase_sync(CTRL_PAGE_ADDR / 1024U) &&
                 sd_write_sync((uint32_t *)CTRL_PAGE_ADDR, (const uint32_t *)&next, sizeof(next) / 4U);
        }
        uint8_t resp[2] = { OTA_DASH_FINISH, ok ? 1 : 0 };
        ble_send_vesc(resp, 2);
        if (ok) {
            nrf_delay_ms(80);
            NVIC_SystemReset();
        }
    } else if (pl[0] == COMM_REBOOT) {
        NVIC_SystemReset();
    }
}

static void nus_data_handler(ble_nus_t * p_nus, uint8_t * p_data, uint16_t length) {
    (void)p_nus;
    for (uint16_t i = 0; i < length; i++) {
        uint8_t b = p_data[i];
        switch (m_rx_st) {
            case 0:
                if (b == 0x02) m_rx_st = 1;
                else if (b == 0x03) m_rx_st = 2;
                break;
            case 1:
                if (b >= 1 && b <= 255) { m_rx_pay_len = b; m_rx_idx = 0; m_rx_st = 4; }
                else m_rx_st = 0;
                break;
            case 2:
                m_rx_pay_len = (uint16_t)b << 8; m_rx_st = 3;
                break;
            case 3:
                m_rx_pay_len |= b; m_rx_idx = 0;
                if (m_rx_pay_len >= 1 && m_rx_pay_len <= sizeof(m_rx_pkt)) m_rx_st = 4;
                else m_rx_st = 0;
                break;
            case 4:
                m_rx_pkt[m_rx_idx++] = b;
                if (m_rx_idx >= m_rx_pay_len) m_rx_st = 5;
                break;
            case 5:
                m_rx_crc = (uint16_t)b << 8; m_rx_st = 6;
                break;
            case 6:
                m_rx_crc |= b; m_rx_st = 7;
                break;
            case 7:
                m_rx_st = 0;
                if (b == 0x03 && vesc_crc16(m_rx_pkt, m_rx_pay_len) == m_rx_crc) {
                    handle_ota_packet(m_rx_pkt, m_rx_pay_len);
                }
                break;
        }
    }
}

void assert_nrf_callback(uint16_t line_num, const uint8_t * p_file_name) {
    (void)line_num; (void)p_file_name;
    NVIC_SystemReset();
}
void app_error_fault_handler(uint32_t id, uint32_t pc, uint32_t info) {
    (void)id; (void)pc; (void)info;
    NVIC_SystemReset();
}

static void on_sys_evt(uint32_t sys_evt) {
    if (sys_evt == NRF_EVT_FLASH_OPERATION_SUCCESS) { m_flash_err = 0; m_flash_done = true; }
    else if (sys_evt == NRF_EVT_FLASH_OPERATION_ERROR) { m_flash_err = 1; m_flash_done = true; }
}

static void on_ble_evt(ble_evt_t * p_ble_evt) {
    switch (p_ble_evt->header.evt_id) {
        case BLE_GAP_EVT_CONNECTED: m_conn_handle = p_ble_evt->evt.gap_evt.conn_handle; break;
        case BLE_GAP_EVT_DISCONNECTED: m_conn_handle = BLE_CONN_HANDLE_INVALID; break;
        case BLE_GAP_EVT_SEC_PARAMS_REQUEST: {
            ble_gap_sec_params_t sp;
            memset(&sp, 0, sizeof(sp));
            sp.io_caps = BLE_GAP_IO_CAPS_NONE;
            sp.min_key_size = 7; sp.max_key_size = 16;
            sd_ble_gap_sec_params_reply(m_conn_handle, BLE_GAP_SEC_STATUS_SUCCESS, &sp, NULL);
        } break;
        case BLE_GATTS_EVT_SYS_ATTR_MISSING:
            sd_ble_gatts_sys_attr_set(m_conn_handle, NULL, 0, 0);
            break;
        default: break;
    }
}

static void ble_evt_dispatch(ble_evt_t * p_ble_evt) {
    ble_conn_params_on_ble_evt(p_ble_evt);
    ble_nus_on_ble_evt(&m_nus, p_ble_evt);
    on_ble_evt(p_ble_evt);
    ble_advertising_on_ble_evt(p_ble_evt);
}

static void on_adv_evt(ble_adv_evt_t e) { (void)e; }
static void on_cp_evt(ble_conn_params_evt_t * e) { (void)e; }
static void cp_err(uint32_t err) { APP_ERROR_HANDLER(err); }

int main(void) {
    const nrf_boot_ctrl_t *ctrl = (const nrf_boot_ctrl_t *)CTRL_PAGE_ADDR;
    bool force_dfu = (NRF_POWER->GPREGRET == DFU_GPREGRET_VAL);
    if (force_dfu) {
        NRF_POWER->GPREGRET = 0;
    }

    if (ctrl->magic == CTRL_MAGIC && ctrl->state == STATE_PENDING) {
        copy_slot_b_to_a(ctrl);
    }

    if (!force_dfu && app_is_valid(ctrl)) {
        bool confirmed = ((ctrl->boot_flags & 0x10UL) == 0UL);
        uint32_t attempts = ctrl->boot_flags & 0x07UL;
        if (confirmed || attempts > 0U) {
            if (!confirmed) {
                /* Clear lowest set trial bit without erasing page */
                uint32_t new_flags = ctrl->boot_flags & ~(attempts & (~attempts + 1U));
                nvmc_write_word(CTRL_PAGE_ADDR + offsetof(nrf_boot_ctrl_t, boot_flags), new_flags);
            }
            jump_to_app();
        }
    }

    /* Stay in BLE Recovery DFU Mode */
    tm1637_init();
    show_dfu_tag();
    APP_TIMER_INIT(APP_TIMER_PRESCALER, APP_TIMER_OP_QUEUE_SIZE, false);

    nrf_clock_lf_cfg_t clock_lf_cfg = {
        .source = NRF_CLOCK_LF_SRC_RC, .rc_ctiv = 16, .rc_temp_ctiv = 2,
        .xtal_accuracy = NRF_CLOCK_LF_XTAL_ACCURACY_250_PPM
    };
    SOFTDEVICE_HANDLER_INIT(&clock_lf_cfg, NULL);

    ble_enable_params_t ble_enable_params;
    softdevice_enable_get_default_config(CENTRAL_LINK_COUNT, PERIPHERAL_LINK_COUNT, &ble_enable_params);
    ble_enable_params.gatts_enable_params.service_changed = IS_SRVC_CHANGED_CHARACT_PRESENT;
    softdevice_enable(&ble_enable_params);
    softdevice_ble_evt_handler_set(ble_evt_dispatch);
    softdevice_sys_evt_handler_set(on_sys_evt);

    ble_gap_conn_sec_mode_t sec_mode;
    BLE_GAP_CONN_SEC_MODE_SET_OPEN(&sec_mode);
    sd_ble_gap_device_name_set(&sec_mode, (const uint8_t *)DEVICE_NAME, strlen(DEVICE_NAME));
    ble_gap_conn_params_t gcp = {
        .min_conn_interval = MIN_CONN_INTERVAL, .max_conn_interval = MAX_CONN_INTERVAL,
        .slave_latency = SLAVE_LATENCY, .conn_sup_timeout = CONN_SUP_TIMEOUT
    };
    sd_ble_gap_ppcp_set(&gcp);

    ble_nus_init_t nus_init = { .data_handler = nus_data_handler };
    ble_nus_init(&m_nus, &nus_init);

    ble_advdata_t adv, scanrsp;
    memset(&adv, 0, sizeof(adv));
    adv.name_type = BLE_ADVDATA_FULL_NAME;
    adv.flags = BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE;
    memset(&scanrsp, 0, sizeof(scanrsp));
    scanrsp.uuids_complete.uuid_cnt = 1;
    scanrsp.uuids_complete.p_uuids = m_adv_uuids;
    ble_adv_modes_config_t opts;
    memset(&opts, 0, sizeof(opts));
    opts.ble_adv_fast_enabled = true;
    opts.ble_adv_fast_interval = APP_ADV_INTERVAL;
    ble_advertising_init(&adv, &scanrsp, &opts, on_adv_evt, NULL);

    ble_conn_params_init_t cp;
    memset(&cp, 0, sizeof(cp));
    cp.first_conn_params_update_delay = FIRST_CONN_PARAMS_UPDATE_DELAY;
    cp.next_conn_params_update_delay = NEXT_CONN_PARAMS_UPDATE_DELAY;
    cp.max_conn_params_update_count = MAX_CONN_PARAMS_UPDATE_COUNT;
    cp.start_on_notify_cccd_handle = BLE_GATT_HANDLE_INVALID;
    cp.evt_handler = on_cp_evt; cp.error_handler = cp_err;
    ble_conn_params_init(&cp);

    sd_ble_gap_tx_power_set(4);
    ble_advertising_start(BLE_ADV_MODE_FAST);

    for (;;) {
        (void)sd_app_evt_wait();
    }
}
