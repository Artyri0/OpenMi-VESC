#ifndef DASH_BTN_H_
#define DASH_BTN_H_

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    BTN_EVT_NONE = 0,
    BTN_EVT_SINGLE_CLICK,
    BTN_EVT_DOUBLE_CLICK,
    BTN_EVT_LONG_PRESS_3S
} dash_btn_event_t;

void dash_btn_init(uint8_t pin);
dash_btn_event_t dash_btn_tick(uint32_t now_ms);
bool dash_btn_is_pressed(void);

#endif /* DASH_BTN_H_ */
