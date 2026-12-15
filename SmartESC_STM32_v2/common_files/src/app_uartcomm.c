/*
 * m365
 *
 * Copyright (c) 2021 Jens Kerrinnes
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy of
 * this software and associated documentation files (the "Software"), to deal in
 * the Software without restriction, including without limitation the rights to
 * use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of
 * the Software, and to permit persons to whom the Software is furnished to do so,
 * subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS
 * FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR
 * COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER
 * IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
 * CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
*/

#include "main.h"
#include "app.h"
#include "buffer.h"
#include "utils.h"
#include "VescToSTM.h"
#include "FreeRTOS.h"
#include "task.h"
#include "product.h"
#include "ninebot.h"
#include "VescCommand.h"
#include "task_init.h"
#include "timers.h"
#include <math.h>
#include <stdlib.h>

m365Answer m365_to_display = {.start1=NinebotHeader0, .start2=NinebotHeader1, .len=8, .addr=0x21, .cmd=0x64, .arg=0, .mode=M365_MODE_SPORT};

/* ---------------- Xiaomi Stock BMS Reader State (port from esp32c3_vesc_ble) ---------------- */
typedef struct {
	bool     valid;
	uint8_t  socPct;
	int16_t  currentMa;   /* 10 mA units (0.01 A) */
	uint16_t voltageMv;   /* 10 mV units (0.01 V) */
	int8_t   temp1C;
	int8_t   temp2C;
	uint16_t cellMv[10];
	uint32_t lastUpdateMs;
} xiao_bms_state_t;

static xiao_bms_state_t bmsState = {0};
static float    bmsAhUsed = 0.0f;
static float    bmsWhUsed = 0.0f;
static uint32_t lastBmsEnergyMs = 0;

static uint16_t bms_checksum(const uint8_t *buf, uint8_t len) {
	uint32_t sum = 0;
	for (uint8_t i = 0; i < len; i++) sum += buf[i];
	return (uint16_t)(sum ^ 0xFFFFU);
}

bool bms_is_charging(void) {
	return bmsState.valid && (bmsState.currentMa > 250) && (fabsf(VescToSTM_get_speed()) < 0.05f);
}

static uint16_t bms_min_cell_mv(void) {
	uint16_t minCell = 9999;
	for (int i = 0; i < 10; i++) {
		if (bmsState.cellMv[i] > 1000 && bmsState.cellMv[i] < minCell) {
			minCell = bmsState.cellMv[i];
		}
	}
	return (minCell == 9999) ? 0 : minCell;
}

static uint8_t bms_calc_effective_soc_pct(void) {
	uint8_t bmsSoc = bmsState.socPct;
	uint16_t minCell = bms_min_cell_mv();
	if (minCell == 0) return bmsSoc;
	float dischargeA = (bmsState.currentMa > 0) ? ((float)bmsState.currentMa / 100.0f) : 0.0f;
	float compMv = (float)minCell + dischargeA * 35.0f;
	int cellSoc = (int)(((compMv - 3150.0f) / (4150.0f - 3150.0f)) * 100.0f + 0.5f);
	if (cellSoc < 0) cellSoc = 0;
	if (cellSoc > 100) cellSoc = 100;
	return (uint8_t)((bmsSoc < (uint8_t)cellSoc) ? bmsSoc : (uint8_t)cellSoc);
}

bool bms_fill_vesc_values(uint8_t *buffer, int32_t *ind) {
	if (!bmsState.valid) return false;
	buffer[(*ind)++] = COMM_BMS_GET_VALUES;
	int32_t vTotUv = (int32_t)bmsState.voltageMv * 10000L;
	int32_t iInUa  = (int32_t)bmsState.currentMa * 10000L;
	buffer_append_int32(buffer, vTotUv, ind);
	buffer_append_int32(buffer, vTotUv, ind);
	buffer_append_int32(buffer, iInUa, ind);
	buffer_append_int32(buffer, iInUa, ind);
	buffer_append_int32(buffer, (int32_t)(bmsAhUsed * 1000.0f), ind);
	buffer_append_int32(buffer, (int32_t)(bmsWhUsed * 1000.0f), ind);

	buffer[(*ind)++] = 10; /* cell_num */
	for (int c = 0; c < 10; c++) {
		buffer_append_int16(buffer, (int16_t)bmsState.cellMv[c], ind);
	}
	for (int c = 0; c < 10; c++) {
		buffer[(*ind)++] = 0; /* bal_state */
	}

	buffer[(*ind)++] = 1; /* temp_adc_num: 1 ADC (T1) + temp_ic (T2) = 2 sensors in VESC Tool */
	buffer_append_int16(buffer, (int16_t)bmsState.temp1C * 100, ind);
	buffer_append_int16(buffer, (int16_t)bmsState.temp2C * 100, ind); /* temp_ic -> T2 */
	buffer_append_int16(buffer, 0, ind); /* temp_hum */
	buffer_append_int16(buffer, 0, ind); /* hum */
	int8_t maxT = (bmsState.temp1C > bmsState.temp2C) ? bmsState.temp1C : bmsState.temp2C;
	buffer_append_int16(buffer, (int16_t)maxT * 100, ind);
	buffer_append_int16(buffer, (int16_t)bms_calc_effective_soc_pct() * 10, ind);
	buffer_append_int16(buffer, 1000, ind);
	return true;
}

static void bms_process_byte(uint8_t b) {
	enum { ST_H0, ST_H1, ST_LEN, ST_BODY, ST_CRC0, ST_CRC1 };
	static uint8_t st = ST_H0;
	static uint8_t buf[48];
	static uint8_t idx = 0;
	static uint8_t expectedBodyLen = 0;
	static uint16_t rxCrc = 0;

	switch (st) {
		case ST_H0:
			if (b == 0x55) st = ST_H1;
			break;
		case ST_H1:
			st = (b == 0xAA) ? ST_LEN : ST_H0;
			break;
		case ST_LEN:
			if (b >= 2 && b <= 40) {
				buf[0] = b;
				expectedBodyLen = b + 2;
				idx = 1;
				st = ST_BODY;
			} else {
				st = ST_H0;
			}
			break;
		case ST_BODY:
			buf[idx++] = b;
			if (idx >= expectedBodyLen) st = ST_CRC0;
			break;
		case ST_CRC0:
			rxCrc = b;
			st = ST_CRC1;
			break;
		case ST_CRC1: {
			rxCrc |= ((uint16_t)b << 8);
			st = ST_H0;
			if (bms_checksum(buf, expectedBodyLen) == rxCrc && buf[1] == 0x25) {
				uint8_t reg = buf[3];
				const uint8_t *d = &buf[4];
				uint8_t dLen = expectedBodyLen - 4;
				uint32_t nowMs = HAL_GetTick();
				if (reg == 0x31 && dLen >= 10) {
					bmsState.socPct    = d[2];
					bmsState.currentMa = (int16_t)(d[4] | (d[5] << 8));
					bmsState.voltageMv = (uint16_t)(d[6] | (d[7] << 8));
					bmsState.temp1C    = (int8_t)(d[8] - 20);
					bmsState.temp2C    = (int8_t)(d[9] - 20);
					bmsState.valid     = true;
					if (lastBmsEnergyMs != 0 && (nowMs - lastBmsEnergyMs) < 36000) {
						float dtH = (float)(nowMs - lastBmsEnergyMs) / 3600000.0f;
						int16_t cur = bmsState.currentMa;
						if (cur < 0) cur = -cur;
						if (cur > 15) {
							float curA  = (float)cur / 100.0f;
							float packV = (float)bmsState.voltageMv / 100.0f;
							bmsAhUsed += curA * dtH;
							bmsWhUsed += curA * packV * dtH;
						}
					}
					lastBmsEnergyMs = nowMs;
					bmsState.lastUpdateMs = nowMs;
					VescToSTM_set_bms_info(bms_calc_effective_soc_pct(), bms_min_cell_mv(), (uint16_t)(bmsState.voltageMv * 10));
				} else if (reg == 0x40 && dLen >= 20) {
					for (int c = 0; c < 10; c++) {
						bmsState.cellMv[c] = (uint16_t)(d[c * 2] | (d[c * 2 + 1] << 8));
					}
					bmsState.valid = true;
					bmsState.lastUpdateMs = nowMs;
					VescToSTM_set_bms_info(bms_calc_effective_soc_pct(), bms_min_cell_mv(), (uint16_t)(bmsState.voltageMv * 10));
				}
			}
			break;
		}
	}
}

static void bms_send_read_req(port_str *port, uint8_t reg, uint8_t readBytes) {
	uint8_t body[5] = { 0x03, 0x22, 0x01, reg, readBytes };
	uint16_t crc = bms_checksum(body, sizeof(body));
	uint8_t pkt[9] = {
		0x55, 0xAA,
		body[0], body[1], body[2], body[3], body[4],
		(uint8_t)(crc & 0xFF), (uint8_t)(crc >> 8)
	};
	my_uart_send_data(pkt, sizeof(pkt), port);
}

uint8_t app_connection_timout = 8;

void vTimerCallback( TimerHandle_t xTimer );
uint32_t app_updaterate();

TaskHandle_t task_app_handle;
TimerHandle_t xTimer;

void my_uart_send_data(unsigned char *buf, unsigned int len, port_str * port){
	if(port->half_duplex){
		port->uart->Instance->CR1 &= ~USART_CR1_RE;
		vTaskDelay(1);
	}
	HAL_UART_Transmit_DMA(port->uart, buf, len);
	while(port->uart->hdmatx->State != HAL_DMA_STATE_READY){
		port->uart->gState = HAL_UART_STATE_READY;
		vTaskDelay(1);
	}
	if(port->half_duplex) port->uart->Instance->CR1 |= USART_CR1_RE;
}

static uint32_t uart_get_write_pos(port_str * port){
	return ( ((uint32_t)port->rx_buffer_size - port->uart->hdmarx->Instance->CNDTR) & ((uint32_t)port->rx_buffer_size -1));
}

static uint16_t adc1 = 165;
static uint16_t adc2 = 165;
static TickType_t last_adc_tick = 0;
void app_adc_set_adc(uint16_t AD1, uint16_t AD2){
	if(xTimer!=NULL && xTimerIsTimerActive(xTimer)==pdFALSE){
		xTimerStart(xTimer, 100);
	}
	if (AD1 > 1023) AD1 = 1023;
	if (AD2 > 1023) AD2 = 1023;
	adc1 = AD1;
	adc2 = AD2;
	last_adc_tick = xTaskGetTickCount();
}



static float decoded_level = 0.0;
static float decoded_level2 = 0.0;

#define config		appconf.app_adc_conf

#define TimeMsElapsedSinceX(start)                                        \
  ((uint32_t)((xTaskGetTickCount()- (start))/2))


void vTimerCallback( TimerHandle_t xTimer ){
	//uint32_t cycles = *DWT_CYCCNT;
	if(SpeednTorqCtrlM1.SPD->open_loop==true) return;
	if ((xTaskGetTickCount() - last_adc_tick) > pdMS_TO_TICKS(250)) {
		adc1 = 165;
		adc2 = 165;
	}
	uint32_t temp1 = adc1;
	uint32_t temp2 = adc2;
	static uint16_t aver1 = 165;
	static uint16_t aver2 = 165;

	if(config.use_filter){
		aver1 = (uint16_t)(((uint32_t)aver1 + temp1) / 2U);
		aver2 = (uint16_t)(((uint32_t)aver2 + temp2) / 2U);
	}else{
		aver1 = (uint16_t)temp1;
		aver2 = (uint16_t)temp2;
	}

	float pwr = utils_map((float)aver1, 165.0f, 480.0f, 0.50f, 3.00f); //Throttle mapped to 0.50..3.00V;
	float brake = utils_map((float)aver2, 165.0f, 480.0f, 0.50f, 3.00f); //Brake mapped to 0.50..3.00V;
	utils_truncate_number(&pwr, 0.0f, 3.3f);
	utils_truncate_number(&brake, 0.0f, 3.3f);
	VescToSTM_set_ADC1(pwr);
	VescToSTM_set_ADC2(brake);

	VescToSTM_thermal_step(1.0f / (float)((config.update_rate_hz > 0) ? config.update_rate_hz : 100));


	// Map the read voltage
	switch (config.ctrl_type) {
	case ADC_CTRL_TYPE_CURRENT_REV_CENTER:
	case ADC_CTRL_TYPE_CURRENT_REV_BUTTON_BRAKE_CENTER:
	case ADC_CTRL_TYPE_CURRENT_NOREV_BRAKE_CENTER:
	case ADC_CTRL_TYPE_DUTY_REV_CENTER:
	case ADC_CTRL_TYPE_PID_REV_CENTER:
		// Mapping with respect to center voltage
		if (pwr < config.voltage_center) {
			pwr = utils_map(pwr, config.voltage_start,
					config.voltage_center, 0.0, 0.5);
		} else {
			pwr = utils_map(pwr, config.voltage_center,
					config.voltage_end, 0.5, 1.0);
		}
		break;

	default:
		// Linear mapping between the start and end voltage
		pwr = utils_map(pwr, config.voltage_start, config.voltage_end, 0.0, 1.0);
		break;
	}

	// Optionally invert the read voltage
	if (config.voltage_inverted) {
		pwr = 1.0 - pwr;
	}
	utils_truncate_number(&pwr, 0.0, 1.0);

	brake = utils_map(brake, config.voltage2_start, config.voltage2_end, 0.0, 1.0);
	// Optionally invert the read voltage
	if (config.voltage2_inverted) {
		brake = 1.0 - brake;
	}
	utils_truncate_number(&brake, 0.0, 1.0);
	decoded_level = pwr;
	decoded_level2 = brake;

	switch (config.ctrl_type) {
		case ADC_CTRL_TYPE_CURRENT_REV_CENTER:
		case ADC_CTRL_TYPE_CURRENT_REV_BUTTON_BRAKE_CENTER:
		case ADC_CTRL_TYPE_CURRENT_NOREV_BRAKE_CENTER:
		case ADC_CTRL_TYPE_DUTY_REV_CENTER:
		case ADC_CTRL_TYPE_PID_REV_CENTER:
			// Scale the voltage and set 0 at the center
			pwr *= 2.0;
			pwr -= 1.0;
			break;

		case ADC_CTRL_TYPE_CURRENT_NOREV_BRAKE_ADC:
		case ADC_CTRL_TYPE_CURRENT_REV_BUTTON_BRAKE_ADC:
			pwr -= brake;
			break;

		default:
			break;
	}

	// Apply deadband
	utils_deadband(&pwr, config.hyst, 1.0);
	utils_deadband(&brake, config.hyst, 1.0);

	float spd_kmh = fabsf(VescToSTM_get_speed()) * 3.6f;

	// Apply throttle curve (linear DPC when throttle_exp == 0), then mode current scale
	pwr = utils_throttle_curve(pwr, config.throttle_exp, config.throttle_exp_brake, config.throttle_exp_mode);
	pwr *= mc_conf.lo_current_max_scale;
	utils_truncate_number(&pwr, 0.0f, 1.0f);

	// Apply ramping (instant 0ms release when throttle is released for road safety)
	static uint32_t last_time = 0;
	static float pwr_ramp = 0.0;
	if (pwr <= 0.001f) {
		pwr_ramp = 0.0f;
		pwr = 0.0f;
		last_time = xTaskGetTickCount();
	} else {
		float ramp_time = fabsf(pwr) > fabsf(pwr_ramp) ? config.ramp_time_pos : config.ramp_time_neg;
		if (ramp_time > 0.01f) {
			const float ramp_step = (float)TimeMsElapsedSinceX(last_time) / (ramp_time * 1000.0f);
			utils_step_towards(&pwr_ramp, pwr, ramp_step);
			last_time = xTaskGetTickCount();
			pwr = pwr_ramp;
		} else {
			pwr_ramp = pwr;
			last_time = xTaskGetTickCount();
		}
	}

	if(app_is_output_disabled()){
		return;
	}

	// Use the filtered and mapped voltage for control according to the configuration.
	switch (config.ctrl_type) {
	case ADC_CTRL_TYPE_CURRENT:
	case ADC_CTRL_TYPE_CURRENT_REV_CENTER:
		VescToSTM_set_current_rel(pwr);
		break;

	case ADC_CTRL_TYPE_CURRENT_NOREV_BRAKE_CENTER:
		if(pwr>=0){
			VescToSTM_set_current_rel(pwr);
		}else{
			VescToSTM_set_brake_current_rel(pwr);
		}
		break;
	case ADC_CTRL_TYPE_CURRENT_NOREV_BRAKE_ADC:
		if(brake>0){
			VescToSTM_timeout_reset();
			if(spd_kmh >= 2.0f){
				VescToSTM_set_brake_current_rel(brake);
			}else{
				extern stm_state VescToSTM_mode;
				extern volatile bool VescToSTM_brake_active;
				VescToSTM_set_current_rel(0.0f);
				VescToSTM_mode = STM_STATE_BRAKE;
				VescToSTM_brake_active = true;
			}
		}else if(pwr>=0){
			VescToSTM_timeout_reset();
			VescToSTM_set_current_rel(pwr);
		}

		break;

	case ADC_CTRL_TYPE_PID:
	case ADC_CTRL_TYPE_PID_REV_CENTER:
	case ADC_CTRL_TYPE_PID_REV_BUTTON:{
		float speed = 0.0;
		if (pwr >= 0.0) {
			speed = pwr * mc_conf.lo_max_erpm;
		} else {
			speed = pwr * fabsf(mc_conf.lo_min_erpm);
		}
		VescToSTM_set_speed(speed);
	}
		break;
	default:
		break;
	}
//	FOCVars[M1].cycles_last = *DWT_CYCCNT - cycles;
//		if(FOCVars[M1].cycles_last > FOCVars[M1].cycles_max){
//			FOCVars[M1].cycles_max = FOCVars[M1].cycles_last;
//		}
}

float app_adc_get_decoded_level(void) {
	return decoded_level;
}
float app_adc_get_decoded_level2(void) {
	return decoded_level2;
}

void app_adc_stop_output(void) {
	if(xTimer!=NULL){
		xTimerStop(xTimer, 2000);
	}
}

void app_adc_set_mode(uint8_t mode_bit){
	m365_to_display.mode |= mode_bit;
}

void app_adc_clear_mode(uint8_t mode_bit){
	m365_to_display.mode &= ~mode_bit;
}

void app_adc_speed_mode(uint8_t speed){
	m365_to_display.mode &= 0xF8;
	m365_to_display.mode |= speed;
}

uint32_t app_updaterate(){
	return 2000 / config.update_rate_hz;
}

void app_check_timer(){
	if(xTimerIsTimerActive(xTimer)==pdFALSE){
		xTimerChangePeriod(xTimer, app_updaterate(),100);
		xTimerStart(xTimer, 100);
	}
}

void app_adc_init_timer(){
	if(xTimer==NULL){
		xTimer = xTimerCreate("ADC_UP",app_updaterate() , pdTRUE, ( void * ) 0,vTimerCallback );
	}
}

void app_timer_update_period(){
	xTimerChangePeriod(xTimer, app_updaterate(), 1000);
}

void task_app(void * argument)
{
	uint32_t rd_ptr=0;
	port_str * port = (port_str*) argument;
	uint8_t * usart_rx_dma_buffer = pvPortMalloc(port->rx_buffer_size);
	HAL_UART_MspInit(port->uart);
	if(port->half_duplex){
		HAL_HalfDuplex_Init(port->uart);
	}
	HAL_UART_Receive_DMA(port->uart, usart_rx_dma_buffer, port->rx_buffer_size);
	CLEAR_BIT(port->uart->Instance->CR3, USART_CR3_EIE);

	app_adc_init_timer();

	xTimerStart(xTimer, 100);


	uint32_t last_poll_ms = 0;
	uint8_t  poll_phase   = 0;
  /* Infinite loop: BMS reader on USART3 (800 ms alternating 0x31 / 0x40) */
	for(;;)
	{
		while(rd_ptr != uart_get_write_pos(port)) {
			bms_process_byte(usart_rx_dma_buffer[rd_ptr]);
			rd_ptr++;
			rd_ptr &= ((uint32_t)port->rx_buffer_size - 1);
		}

		uint32_t now_ms = HAL_GetTick();
		if((now_ms - last_poll_ms) >= 800U) {
			last_poll_ms = now_ms;
			if(poll_phase == 0) {
				bms_send_read_req(port, 0x31, 10);
			} else {
				bms_send_read_req(port, 0x40, 20);
			}
			poll_phase ^= 1;
		}

		vTaskDelay(10);
		if(ulTaskNotifyTake(pdTRUE, 10)){
			xTimerStop(xTimer, 2000);
			HAL_UART_MspDeInit(port->uart);
			port->task_handle = NULL;
			vPortFree(usart_rx_dma_buffer);
			vTaskDelete(NULL);
			vTaskDelay(portMAX_DELAY);
		}

	}
}

void task_app_init(port_str * port){
	if(port->task_handle == NULL){
		xTaskCreate(task_app, "APP-ADC", 256, (void*)port, PRIO_BELOW_NORMAL, &port->task_handle);
	}else{
		app_timer_update_period();
	}
}

void task_app_kill(port_str * port){
	if(port->task_handle){
		xTaskNotify(port->task_handle, 0, eIncrement);
		vTaskDelay(200);
	}
}
