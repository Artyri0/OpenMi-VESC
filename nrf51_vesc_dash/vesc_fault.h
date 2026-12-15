#ifndef VESC_FAULT_H_
#define VESC_FAULT_H_

#include <stdint.h>
#include <stdbool.h>

/* VESC mc_fault_code values (from VescDatatypes.h) */
typedef enum {
    VESC_FAULT_NONE = 0,
    VESC_FAULT_OVER_VOLTAGE = 1,
    VESC_FAULT_UNDER_VOLTAGE = 2,
    VESC_FAULT_DRV = 3,
    VESC_FAULT_ABS_OVER_CURRENT = 4,
    VESC_FAULT_OVER_TEMP_FET = 5,
    VESC_FAULT_OVER_TEMP_MOTOR = 6,
    VESC_FAULT_GATE_DRIVER_OVER_VOLTAGE = 7,
    VESC_FAULT_GATE_DRIVER_UNDER_VOLTAGE = 8,
    VESC_FAULT_MCU_UNDER_VOLTAGE = 9,
    VESC_FAULT_BOOTING_FROM_WATCHDOG_RESET = 10,
    VESC_FAULT_ENCODER_SPI = 11,
    VESC_FAULT_ENCODER_SINCOS_BELOW_MIN_AMPLITUDE = 12,
    VESC_FAULT_ENCODER_SINCOS_ABOVE_MAX_AMPLITUDE = 13,
    VESC_FAULT_FLASH_CORRUPTION = 14,
    VESC_FAULT_HIGH_OFFSET_CURRENT_SENSOR_1 = 15,
    VESC_FAULT_HIGH_OFFSET_CURRENT_SENSOR_2 = 16,
    VESC_FAULT_HIGH_OFFSET_CURRENT_SENSOR_3 = 17,
    VESC_FAULT_UNBALANCED_CURRENTS = 18,
    VESC_FAULT_BRK = 19,
    VESC_FAULT_RESOLVER_LOT = 20,
    VESC_FAULT_RESOLVER_DOS = 21,
    VESC_FAULT_RESOLVER_LOS = 22,
    VESC_FAULT_FLASH_CORRUPTION_APP_CFG = 23,
    VESC_FAULT_FLASH_CORRUPTION_MC_CFG = 24,
    VESC_FAULT_ENCODER_NO_MAGNET = 25,
    VESC_FAULT_HALL = 26
} vesc_fault_code_t;

typedef struct {
    uint8_t xiaomi_code; /* 0 = no error, 10..40 = Xiaomi error code */
    bool    temp_icon;   /* true for thermal faults (39/40) */
} xiaomi_fault_info_t;

xiaomi_fault_info_t vesc_fault_to_xiaomi(uint8_t vesc_fault, bool uart_timeout);

#endif /* VESC_FAULT_H_ */
