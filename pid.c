/*
 * pid.c
 *
 *  Created on: Jul 2, 2025
 *      Author: korisnik
 */


#include "pid.h"

// inicijalizacija
void PID_Init(PID *pid, float Kp, float Ki, float Kd, float output) {
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->output = output;
}

float PID_Math(PID *pid, float setpoint, float measured, float dt) {

	// setpoint - željeni kut, measured - izračunato
	float error = setpoint - measured;

	// integralno djelovanje
    pid->integral += error * dt;

    // derivacijsko djelovanje
    float derivative = (error - pid->prev_error) / dt;

    // PID izlaz
    float output = pid->Kp * error + pid->Ki * pid->integral + pid->Kd * derivative;

    if (output > pid->output) {
        output = pid->output;
        pid->integral -= error * dt;
    } else if (output < -pid->output) {
        output = -pid->output;
        pid->integral -= error * dt;
    }

    // spremanje stare pogreške i izlaz
    pid->prev_error = error;
    return output;
}
