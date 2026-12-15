#ifndef TM1637_H_
#define TM1637_H_

#include <stdint.h>
#include <stdbool.h>

#define TM1637_PIN_DIO  4
#define TM1637_PIN_CLK  5

/* Verified Grid 5 (buf[5]) icon bitmasks on Xiaomi Pro / Pro 2 green board */
#define TM_ICON_KMH        0x01
#define TM_ICON_MPH        0x02
#define TM_ICON_ECO        0x04
#define TM_ICON_D          0x08
#define TM_ICON_S          0x10
#define TM_ICON_HEADLIGHT  0x20
#define TM_ICON_BLE        0x40

/* Grid 4 (buf[4]) */
#define TM_BAR_TEMP_WARN   0x20

typedef enum {
    DASH_MODE_ECO = 0,
    DASH_MODE_DRIVE = 1,
    DASH_MODE_SPORT = 2
} dash_mode_t;

void tm1637_init(void);
void tm1637_write_raw(const uint8_t data[6], uint8_t brightness);
void tm1637_update(int value, bool show_kmh, dash_mode_t mode,
                   bool headlight, bool ble_conn, uint8_t batt_pct,
                   bool temp_warn, uint8_t error_code);

#endif /* TM1637_H_ */
