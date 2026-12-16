/*
 * pid.h
 *
 *  Created on: Jul 2, 2025
 *      Author: korisnik
 */

#ifndef INC_PID_H_
#define INC_PID_H_

typedef struct {
    float Kp;
    float Ki;
    float Kd;
    float integral;
    float prev_error;
    float output;
} PID;

void PID_Init(PID *pid, float Kp, float Ki, float Kd, float izlaz);
float PID_Math(PID *pid, float setpoint, float izmjereno, float dt);

#endif /* INC_PID_H_ */
