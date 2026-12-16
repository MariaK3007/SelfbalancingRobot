/*
 * mpu.c
 *
 *  Created on: Jul 1, 2025
 *      Author: korisnik
 */

#include "mpu.h"
#include "stdio.h"
#include "i2c.h"


uint8_t data[1];
uint8_t Gyro_Buffer[6];
uint8_t Gyro_Cal_Buffer[6];
uint8_t Acce_Buffer[6];
int16_t Gyro_Cal_Raw_X, Gyro_Cal_Raw_Y, Gyro_Cal_Raw_Z;
int16_t Gyro_Raw_X, Gyro_Raw_Y, Gyro_Raw_Z;
int16_t Acce_Raw_X, Acce_Raw_Y, Acce_Raw_Z;
int16_t Acce_Raw_Cal_X, Acce_Raw_Cal_Y, Acce_Raw_Cal_Z;
float Gyro_X, Gyro_Y, Gyro_Z;
float Acce_X, Acce_Y, Acce_Z;
float Gyro_Cal_X, Gyro_Cal_Y, Gyro_Cal_Z = 0;
float Angle_Yaw_Gyro;
float Mesured_Angle_Pitch_Acce,Old_Angle_Pitch_Acce,New_Angle_Pitch_Acce ;
float Mesured_Angle_Roll_Acce,Old_Angle_Roll_Acce,New_Angle_Roll_Acce;
float Filtered_Pitch, Filtered_Roll,Filtered_Yaw;
const float dt=0.02f,Radyan_to_Degree=57.2957795131f
		,Omega=0.00034906585;// Omega= dt/Radyan_to_Degree
uint32_t Time=0;


// inicijalizacija MPU6050
void MPU6050_Init(void) {

	data[0] = 0x00;
	HAL_I2C_Mem_Write(&hi2c2, MPU6050_ADRR, MPU6050_POWER_1, 1, data, 1, 10000);
	// low pass filter na gyro
	data[0] = 0x04;
	HAL_I2C_Mem_Write(&hi2c2, MPU6050_ADRR, MPU6050_CONFIG, 1, data, 1, 10000);
	// akcelometar na +/- 8g
	data[0] = 0x10;
	HAL_I2C_Mem_Write(&hi2c2, MPU6050_ADRR, MPU6050_ACCE_CONFIG, 1, data, 1,
			10000);
	// gyro na +/- 500 °/s
	data[0] = 0x08;
	HAL_I2C_Mem_Write(&hi2c2, MPU6050_ADRR, MPU6050_GYRO_CONFIG, 1, data, 1,
			10000);
}

//kalibracija gyro
void Gyro_Values(void) {

	for (int i = 0; i < 500; i++) { // mozda smanjiti broj

		HAL_I2C_Mem_Read(&hi2c2, MPU6050_ADRR, MPU6050_GYRO_MESURE, 1,
		Gyro_Cal_Buffer, 6, HAL_MAX_DELAY);

		Gyro_Cal_Raw_X = (Gyro_Cal_Buffer[0] << 8 | Gyro_Cal_Buffer[1]);
		Gyro_Cal_Raw_Y = (Gyro_Cal_Buffer[2] << 8 | Gyro_Cal_Buffer[3]);
		Gyro_Cal_Raw_Z = (Gyro_Cal_Buffer[4] << 8 | Gyro_Cal_Buffer[5]);

		Gyro_Cal_X += (float) Gyro_Cal_Raw_X;
		Gyro_Cal_Y += (float) Gyro_Cal_Raw_Y;
		Gyro_Cal_Z += (float) Gyro_Cal_Raw_Z;

		HAL_Delay(5);

	}

	Gyro_Cal_X /= 500;
	Gyro_Cal_Y /= 500;
	Gyro_Cal_Z /= 500;
	HAL_Delay(1000);

}

// svi podaci
void All_Values(void) {

	if (HAL_GetTick() - Time >= 20) {

		HAL_I2C_Mem_Read(&hi2c2, MPU6050_ADRR, MPU6050_GYRO_MESURE, 1,
				Gyro_Buffer, 6, 100000);

		Gyro_Raw_X = (Gyro_Buffer[0] << 8 | Gyro_Buffer[1]);
		Gyro_Raw_Y = (Gyro_Buffer[2] << 8 | Gyro_Buffer[3]);
		Gyro_Raw_Z = (Gyro_Buffer[4] << 8 | Gyro_Buffer[5]);

		Gyro_Raw_X -= Gyro_Cal_X;
		Gyro_Raw_Y -= Gyro_Cal_Y;
		Gyro_Raw_Z -= Gyro_Cal_Z;

		// MPU6050 65.5 LSB/(°/s)
		Gyro_X = Gyro_Raw_X / 65.5;
		Gyro_Y = Gyro_Raw_Y / 65.5;
		Gyro_Z = Gyro_Raw_Z / 65.5;

		// akceleracija
		HAL_I2C_Mem_Read(&hi2c2, MPU6050_ADRR, MPU6050_ACCE_MESURE, 1,
				Acce_Buffer, 6, 100000);

		Acce_Raw_X = (Acce_Buffer[0] << 8 | Acce_Buffer[1]);
		Acce_Raw_Y = (Acce_Buffer[2] << 8 | Acce_Buffer[3]);
		Acce_Raw_Z = (Acce_Buffer[4] << 8 | Acce_Buffer[5]);

		// 4096 LSB/g za ±8g
		Acce_X = (float) Acce_Raw_X / 4096;
		Acce_Y = (float) Acce_Raw_Y / 4096;
		Acce_Z = (float) Acce_Raw_Z / 4096;

		// trigonometrija za pitch i roll iz akcelometra
		Mesured_Angle_Pitch_Acce = (atan(Acce_Y / sqrt(Acce_X * Acce_X + Acce_Z * Acce_Z)) * 1 / (3.142 / 180) + 1);
		Mesured_Angle_Roll_Acce = (-atan(Acce_X / sqrt(Acce_Y * Acce_Y + Acce_Z * Acce_Z)) * 1 / (3.142 / 180) - 0.80);

		// low-pass filter za izravnavanje
		New_Angle_Pitch_Acce=Old_Angle_Pitch_Acce*0.2+Mesured_Angle_Pitch_Acce*0.8;
		New_Angle_Roll_Acce=Old_Angle_Roll_Acce*0.2+Mesured_Angle_Roll_Acce*0.8;
		Old_Angle_Pitch_Acce=New_Angle_Pitch_Acce;
		Old_Angle_Roll_Acce=New_Angle_Roll_Acce;


		// komplementarni filter za gyro + acc
		Filtered_Pitch = (0.96f) * (Filtered_Pitch + Gyro_X * dt) + (New_Angle_Pitch_Acce * 0.04f);
		Filtered_Roll = (0.96f) * (Filtered_Roll + Gyro_Y * dt) + (New_Angle_Roll_Acce *0.04f);

		// filtriranje pitch i roll zbog rotacija
		Filtered_Pitch += Filtered_Roll * sin(Gyro_Z * Omega);
		Filtered_Roll -= Filtered_Pitch * sin(Gyro_Z * Omega);

		Time = HAL_GetTick();
	}
}

void uart_data(float Transmit_Data){
	char Buffer[16];

	sprintf(Buffer," P: %.2f\r\n",Transmit_Data);
	HAL_UART_Transmit(&huart2, (uint8_t*)Buffer, sizeof(Buffer), HAL_MAX_DELAY);

}

float Pitch_Angle(void) {

	All_Values();
	return Filtered_Pitch;
}

