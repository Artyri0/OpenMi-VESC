#include "vesc_fault.h"

typedef struct {
    uint8_t vesc_code;
    uint8_t xiaomi_code;
    bool    temp_icon;
} fault_map_entry_t;

static const fault_map_entry_t kFaultMap[] = {
    { VESC_FAULT_OVER_VOLTAGE,    22, false },
    { VESC_FAULT_UNDER_VOLTAGE,   21, false },
    { VESC_FAULT_DRV,             27, false },
    { VESC_FAULT_ABS_OVER_CURRENT,28, false },
    { VESC_FAULT_OVER_TEMP_FET,   39, true  },
    { VESC_FAULT_OVER_TEMP_MOTOR, 40, true  },
    { VESC_FAULT_HALL,            18, false },
    { VESC_FAULT_ENCODER_SPI,     18, false },
    { VESC_FAULT_ENCODER_NO_MAGNET,18, false },
};

xiaomi_fault_info_t vesc_fault_to_xiaomi(uint8_t vesc_fault, bool uart_timeout) {
    xiaomi_fault_info_t res = {0, false};

    if (uart_timeout) {
        res.xiaomi_code = 10;
        return res;
    }
    if (vesc_fault == VESC_FAULT_NONE) {
        return res;
    }

    for (uint32_t i = 0; i < (sizeof(kFaultMap) / sizeof(kFaultMap[0])); i++) {
        if (kFaultMap[i].vesc_code == vesc_fault) {
            res.xiaomi_code = kFaultMap[i].xiaomi_code;
            res.temp_icon   = kFaultMap[i].temp_icon;
            return res;
        }
    }

    /* Any other non-zero mc_fault_code -> general fault 27 */
    res.xiaomi_code = 27;
    return res;
}
