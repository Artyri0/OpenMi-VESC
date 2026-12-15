#ifndef DASH_UI_H_
#define DASH_UI_H_

#include <stdint.h>
#include <stdbool.h>
#include "tm1637.h"

typedef enum {
    UI_MODE_NORMAL = 0,
    UI_MODE_CHARGING,
    UI_MODE_OTA_PROGRESS,
    UI_MODE_OTA_DONE,
    UI_MODE_ERROR
} dash_ui_state_t;

typedef struct {
    uint8_t     speed_kmh;
    uint8_t     batt_pct;       /* 0..100 */
    uint16_t    v_bat_100;      /* e.g. 4150 = 41.50 V */
    bool        throttle_active;
    bool        charging;
    bool        headlight;
    bool        ble_conn;
    dash_mode_t ride_mode;
    uint8_t     error_code;     /* 0 = none, 10..40 = Xiaomi error */
    bool        error_temp;     /* true = show thermometer icon */
    uint8_t     ota_pct;        /* 0..99 */
    bool        ota_active;
    bool        ota_done;
} dash_ui_input_t;

void dash_ui_init(void);
void dash_ui_tick(const dash_ui_input_t * in, uint32_t now_ms);

#endif /* DASH_UI_H_ */
