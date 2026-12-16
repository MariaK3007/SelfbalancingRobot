/*
 * mpu.h
 *
 *  Created on: Jul 12, 2025
 *      Author: korisnik
 */

#ifndef INC_MPU_H_
#define INC_MPU_H_

#include "stm32f4xx_hal.h"
#include <math.h>
#include "stdio.h"

#define MPU6050_ADRR 0X68<<1
#define MPU6050_GYRO_CONFIG 0x1B
#define MPU6050_ACCE_CONFIG 0x1C
#define MPU6050_ACCE_MESURE 0x3B
#define MPU6050_GYRO_MESURE 0x43
#define MPU6050_POWER_1 0x6B
#define MPU6050_CONFIG 0x1A

extern I2C_HandleTypeDef hi2c2;
extern UART_HandleTypeDef huart2;

void MPU6050_Init(void);
void Gyro_Values(void);
void All_Values(void);
float Pitch_Angle(void);
void uart_data(float Transmit_Data);

#endif /* INC_MPU_H_ */
