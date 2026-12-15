/**
  ******************************************************************************
  * @file    pqd_motor_power_measurement.c
  * @author  Motor Control SDK Team, ST Microelectronics
  * @brief   This file provides firmware functions that implement the following features
  *          of the PQD Motor Power Measurement component of the Motor Control SDK:
  *
  *           * Calculate power of the motor
  *           * Clear power measurement
  *           * Get Power of the motor
  *           * Get average Power of the motor
  *
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2019 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under Ultimate Liberty license
  * SLA0044, the "License"; You may not use this file except in compliance with
  * the License. You may obtain a copy of the License at:
  *                             www.st.com/SLA0044
  *
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/

#include "pqd_motor_power_measurement.h"

#include "mc_type.h"


/** @addtogroup MCSDK
  * @{
  */

/** @addtogroup motorpowermeasurement
  * @{
  */

/** @defgroup pqd_motorpowermeasurement PQD Motor Power Measurement
  * @brief PQD Motor Power Measurement component of the Motor Control SDK
  *
  * pqd method to measure power of the motor
  *
  * @todo Document the PQD Motor Power Measurement "module".
  *
  * @{
  */

/**
  * @brief  This method should be called with periodicity. It computes and
  *         returns the measured motor power expressed in watt. It is also used
  *         to fill, with that measure, the buffer used to compute the average
  *         motor power.
  * @param power handle.
  * @retval int16_t The measured motor power expressed in watt.
  */
__weak void PQD_CalcElMotorPower( PQD_MotorPowMeas_Handle_t * pHandle )
{

  int32_t wAux, wAux2, wAux3;
  qd_t Iqd = pHandle->pFOCVars->Iqd;
  qd_t Vqd = pHandle->pFOCVars->Vqd;
  wAux = ( ( int32_t )Iqd.q * ( int32_t )Vqd.q ) +
         ( ( int32_t )Iqd.d * ( int32_t )Vqd.d );
  wAux /= 65536;

  int32_t vbus = VBS_GetAvBusVoltage_V( pHandle->pVBS );
  if (vbus < 1) {
    vbus = 1;
  }

  wAux2 = pHandle->wConvFact * vbus;
  wAux2 /= 600; /* 600 is max bus voltage expressed in volt.*/

  wAux3 = wAux * wAux2;
  wAux3 *= 6; /* 6 is max bus voltage expressed in thousend of volt.*/
  wAux3 /= 10;
  wAux3 /= 65536;
  if (wAux3 >= 0) {
    pHandle->_super.SumWDraw += (uint32_t)wAux3;
    pHandle->_super.SumdADraw += (uint32_t)((wAux3 * 100) / vbus);
  } else {
    int32_t wChg = -wAux3;
    pHandle->_super.SumWCharged += (uint32_t)wChg;
    pHandle->_super.SumdACharged += (uint32_t)((wChg * 100) / vbus);
  }
  if(pHandle->meas_count < 1000){
	  pHandle->meas_count++;
  }else{
	  pHandle->meas_count=0;
	  pHandle->_super.WsDraw += pHandle->_super.SumWDraw / 1000;
	  pHandle->_super.dAsDraw += pHandle->_super.SumdADraw / 1000;
	  pHandle->_super.WsCharged += pHandle->_super.SumWCharged / 1000;
	  pHandle->_super.dAsCharged += pHandle->_super.SumdACharged / 1000;
	  pHandle->_super.SumWDraw = 0;
	  pHandle->_super.SumdADraw = 0;
	  pHandle->_super.SumWCharged = 0;
	  pHandle->_super.SumdACharged = 0;
  }

  MPM_CalcElMotorPower( &pHandle->_super, wAux3 );

}

/**
  * @}
  */

/**
  * @}
  */

/** @} */

/************************ (C) COPYRIGHT 2019 STMicroelectronics *****END OF FILE****/
