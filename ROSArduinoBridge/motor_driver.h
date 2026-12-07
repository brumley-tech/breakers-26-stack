#ifndef MOTOR_DRIVER_H
#define MOTOR_DRIVER_H

// Left Motor Driver (L298N) Pins
#define LEFT_MOTOR_PWM  3
#define LEFT_DIR_A      7
#define LEFT_DIR_B      4

// Right Motor Driver (L298N) Pins
#define RIGHT_MOTOR_PWM 5
#define RIGHT_DIR_A     9
#define RIGHT_DIR_B     8

// L293D Offloader Driver Pins
#define OFFLOAD_PWM     10
#define OFFLOAD_DIR1    11
#define OFFLOAD_DIR2    12

// Set to 1 if a wheel spins the wrong way for a positive command
#define LEFT_MOTOR_INVERT   0
#define RIGHT_MOTOR_INVERT  0

// Dead-zone compensation: lowest PWM at which your motors reliably start
// turning under load. Tune with "o N N". Use 0 to disable.
#define MOTOR_MIN_PWM   40

void initMotorController();
void setMotorSpeed(int i, int spd);
void setMotorSpeeds(int leftSpeed, int rightSpeed);
void setOffloaderSpeed(int spd);

#endif
