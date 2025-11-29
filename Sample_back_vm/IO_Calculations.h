/*
 * IO_Calculations.h
 *
 *  Created on: Mar 13, 2025
 *      Author: USER
 */
#include <stdio.h>
#include <stdint.h>
#include "stm32f4xx_hal.h"

#ifndef INC_IO_CALCULATIONS_H_
#define INC_IO_CALCULATIONS_H_


void Analog_Input_Handler();
void Digital_Input_Handler();
void Analog_Out_Handler();
void Analog_In_Calculation_0();
void Analog_In_Calculation_1();
void Analog_Out_Calculation();


void MCP4921_CS_Low(uint8_t dac);
void MCP4921_CS_High(uint8_t dac);
void MCP4921_Write(uint8_t dac, uint16_t data);
float  ntc_20k(float resistance);
float pt1000_temp_from_resistance(float resistance);
float ntc_10k(float resistance);

#endif /* INC_IO_CALCULATIONS_H_ */
