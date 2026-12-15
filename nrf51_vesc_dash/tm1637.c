#include "tm1637.h"
#include "nrf.h"
#include "nrf_delay.h"

static inline void clk_high(void) { NRF_GPIO->OUTSET = (1UL << TM1637_PIN_CLK); }
static inline void clk_low(void)  { NRF_GPIO->OUTCLR = (1UL << TM1637_PIN_CLK); }
static inline void dio_high(void) { NRF_GPIO->OUTSET = (1UL << TM1637_PIN_DIO); }
static inline void dio_low(void)  { NRF_GPIO->OUTCLR = (1UL << TM1637_PIN_DIO); }

static inline void dio_dir_out(void) {
    NRF_GPIO->PIN_CNF[TM1637_PIN_DIO] = 3;
}

static inline void dio_dir_in(void) {
    NRF_GPIO->PIN_CNF[TM1637_PIN_DIO] = 0;
}

static void tm1637_start(void) {
    dio_dir_out();
    clk_high();
    dio_high();
    nrf_delay_us(5);
    dio_low();
    nrf_delay_us(5);
    clk_low();
}

static void tm1637_stop(void) {
    dio_dir_out();
    clk_low();
    dio_low();
    nrf_delay_us(5);
    clk_high();
    nrf_delay_us(5);
    dio_high();
    nrf_delay_us(5);
}

static void tm1637_write_byte(uint8_t b) {
    dio_dir_out();
    for (uint8_t i = 0; i < 8; i++) {
        clk_low();
        if (b & 1) {
            dio_high();
        } else {
            dio_low();
        }
        nrf_delay_us(5);
        clk_high();
        nrf_delay_us(5);
        b >>= 1;
    }

    clk_low();
    dio_dir_in();
    nrf_delay_us(5);
    clk_high();
    for (uint8_t t = 0; t < 100; t++) {
        if (((NRF_GPIO->IN >> TM1637_PIN_DIO) & 1UL) == 0) {
            break;
        }
        nrf_delay_us(1);
    }
    clk_low();
    dio_dir_out();
}

void tm1637_init(void) {
    NRF_GPIO->PIN_CNF[TM1637_PIN_CLK] = 3;
    NRF_GPIO->PIN_CNF[TM1637_PIN_DIO] = 3;
    clk_high();
    dio_high();
}

void tm1637_write_raw(const uint8_t data[6], uint8_t brightness) {
    tm1637_start();
    tm1637_write_byte(0x40);
    tm1637_stop();

    tm1637_start();
    tm1637_write_byte(0xC0);
    for (uint8_t i = 0; i < 6; i++) {
        tm1637_write_byte(data[i]);
    }
    tm1637_stop();

    tm1637_start();
    tm1637_write_byte(0x88 | (brightness & 0x07));
    tm1637_stop();
}

static const uint8_t kSeg7[10] = {
    0x3F, 0x06, 0x5B, 0x4F, 0x66,
    0x6D, 0x7D, 0x07, 0x7F, 0x6F
};

void tm1637_update(int value, bool show_kmh, dash_mode_t mode,
                   bool headlight, bool ble_conn, uint8_t batt_pct,
                   bool temp_warn, uint8_t error_code) {
    uint8_t buf[6] = {0, 0, 0, 0, 0, 0};

    if (error_code > 0) {
        buf[0] = 0x79; /* 'E' */
        buf[2] = kSeg7[error_code % 10];
    } else {
        if (value < 0) value = 0;
        if (value > 99) value = 99;
        buf[0] = (value >= 10) ? kSeg7[value / 10] : 0x00;
        buf[2] = kSeg7[value % 10];
    }

    uint8_t bars = 0;
    if (batt_pct >= 80)      bars = 0x1F;
    else if (batt_pct >= 60) bars = 0x0F;
    else if (batt_pct >= 40) bars = 0x07;
    else if (batt_pct >= 20) bars = 0x03;
    else if (batt_pct >= 5)  bars = 0x01;
    buf[4] = bars | (temp_warn ? TM_BAR_TEMP_WARN : 0);

    uint8_t icons = 0;
    if (show_kmh)  icons |= TM_ICON_KMH;
    if (headlight) icons |= TM_ICON_HEADLIGHT;
    if (ble_conn)  icons |= TM_ICON_BLE;

    if (mode == DASH_MODE_ECO)        icons |= TM_ICON_ECO;
    else if (mode == DASH_MODE_DRIVE) icons |= TM_ICON_D;
    else                              icons |= TM_ICON_S;

    buf[5] = icons;
    tm1637_write_raw(buf, headlight ? 3 : 7);
}
