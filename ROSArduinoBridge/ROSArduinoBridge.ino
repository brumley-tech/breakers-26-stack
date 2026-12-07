/*********************************************************************
   ROSArduinoBridge for Dual L298N + L293D Offloader + Analog Encoders
 *********************************************************************/

#define USE_BASE  // Enable the base controller code

#ifdef USE_BASE
#define ARDUINO_ENC_COUNTER   // encoders on A0-A3
#define L298_MOTOR_DRIVER
#endif

/* Serial port baud rate (must match the ROS side) */
#define BAUDRATE 57600

/* Maximum PWM signal */
#define MAX_PWM 255

#include <Arduino.h>
#include "imu_driver.h"
#include "commands.h"

#ifdef USE_BASE
#include "motor_driver.h"
#include "encoder_driver.h"
#include "diff_controller.h"

/* Run the PID loop at 30 times per second */
#define PID_RATE 30  // Hz
const int PID_INTERVAL = 1000 / PID_RATE;
unsigned long nextPID = PID_INTERVAL;

/* Stop the robot if no movement command arrives within this many ms */
#define AUTO_STOP_INTERVAL 2000
unsigned long lastMotorCommand = 0;
bool autoStopArmed = false;

/* Spin-in-place override.
   On this chassis the PID cannot hold a slow in-place spin: below full
   power the wheels stall, and at full power (raw 255) all four wheels turn
   well. So an "m" command whose two wheels go in opposite directions, each
   at least SPIN_MIN_TICKS, bypasses the PID and drives both sides at
   SPIN_PWM. Gentler turns and straight driving still use the PID. */
#define SPIN_MIN_TICKS 10          // ticks/frame, both wheels, opposite signs
#define SPIN_PWM 200            // power used for a spin
#define SPIN_AUTO_STOP_INTERVAL 1000  // ms; shorter than normal, spin is full power
bool spinning = false;
#endif

/* Variable initialization */
int arg = 0;
int argIdx = 0;
char chr;
char cmd;
char argv1[16];
char argv2[16];
long arg1;
long arg2;

/* Clear the current command parameters */
void resetCommand() {
  cmd = 0;
  memset(argv1, 0, sizeof(argv1));
  memset(argv2, 0, sizeof(argv2));
  arg1 = 0;
  arg2 = 0;
  arg = 0;
  argIdx = 0;
}

/* Run a command. Commands are defined in commands.h */
void runCommand() {
  int i = 0;
  char *p = argv1;
  char *str;
  int pid_args[4] = {0, 0, 0, 0};
  arg1 = atol(argv1);
  arg2 = atol(argv2);

  switch (cmd) {
    case GET_BAUDRATE:
      Serial.println(BAUDRATE);
      break;
    case ANALOG_READ:
      Serial.println(analogRead(arg1));
      break;
    case DIGITAL_READ:
      Serial.println(digitalRead(arg1));
      break;
    case ANALOG_WRITE:
      analogWrite(arg1, arg2);
      Serial.println("OK");
      break;
    case DIGITAL_WRITE:
      if (arg2 == 0) digitalWrite(arg1, LOW);
      else if (arg2 == 1) digitalWrite(arg1, HIGH);
      Serial.println("OK");
      break;
    case PIN_MODE:
      if (arg2 == 0) pinMode(arg1, INPUT);
      else if (arg2 == 1) pinMode(arg1, OUTPUT);
      Serial.println("OK");
      break;

#ifdef USE_BASE
    case READ_IMU:
      {
        float ax, ay, az, gx, gy, gz;
        readIMU(ax, ay, az, gx, gy, gz);
        float qw, qx, qy, qz;
        getQuaternion(qw, qx, qy, qz);

        // 4 decimals keeps the line short so it doesn't stall the loop
        Serial.print(ax, 4); Serial.print(" ");
        Serial.print(ay, 4); Serial.print(" ");
        Serial.print(az, 4); Serial.print(" ");
        Serial.print(gx, 4); Serial.print(" ");
        Serial.print(gy, 4); Serial.print(" ");
        Serial.print(gz, 4); Serial.print(" ");
        Serial.print(qw, 4); Serial.print(" ");
        Serial.print(qx, 4); Serial.print(" ");
        Serial.print(qy, 4); Serial.print(" ");
        Serial.println(qz, 4);
        break;
      }
    case READ_ENCODERS:
      Serial.print(readEncoder(LEFT));
      Serial.print(" ");
      Serial.println(readEncoder(RIGHT));
      break;
    case RESET_ENCODERS:
      resetEncoders();
      resetPID();
      Serial.println("OK");
      break;
    case MOTOR_SPEEDS:
      lastMotorCommand = millis();
      autoStopArmed = true;
      if ((arg1 >= SPIN_MIN_TICKS && arg2 <= -SPIN_MIN_TICKS) ||
          (arg1 <= -SPIN_MIN_TICKS && arg2 >= SPIN_MIN_TICKS)) {
        // Spin in place: skip the PID, full power on both sides
        // (same path as the raw 255 / -255 test that spun the robot well).
        if (!spinning) {
          spinning = true;
          moving = 0;      // take the PID out of the loop
          resetPID();
          leftCmd = 0;
          rightCmd = 0;
        }
        setMotorSpeeds(arg1 > 0 ? SPIN_PWM : -SPIN_PWM,
                       arg2 > 0 ? SPIN_PWM : -SPIN_PWM);
      } else {
        if (spinning) {
          // Leaving a spin (including "m 0 0"): cut power now and
          // restart the PID from rest.
          spinning = false;
          setMotorSpeeds(0, 0);
          resetPID();
        }
        // Targets are ramped toward these in updatePID(). A (0,0) command
        // ramps down and stops smoothly instead of cutting power.
        leftCmd = arg1;
        rightCmd = arg2;
        if (arg1 != 0 || arg2 != 0) moving = 1;
      }
      Serial.println("OK");
      break;
    case MOTOR_RAW_PWM:
      lastMotorCommand = millis();
      autoStopArmed = true;
      spinning = false;
      moving = 0;
      resetPID();
      setMotorSpeeds(arg1, arg2);
      Serial.println("OK");
      break;

    // L293D offloader motor
    case OFFLOAD_MOTOR:
      setOffloaderSpeed(arg1);
      Serial.println("OK");
      break;

    case UPDATE_PID:
      while (i < 4 && (str = strtok_r(p, ":", &p)) != NULL) {
        pid_args[i] = atoi(str);
        i++;
      }
      if (i == 4 && pid_args[3] != 0) {   // Ko must not be 0 (divisor)
        Kp = pid_args[0];
        Kd = pid_args[1];
        Ki = pid_args[2];
        Ko = pid_args[3];
        Serial.println("OK");
      } else {
        Serial.println("Invalid PID args");
      }
      break;
#endif
    default:
      Serial.println("Invalid Command");
      break;
  }
}

void setup() {
  Serial.begin(BAUDRATE);
  initIMU();

#ifdef USE_BASE
#ifdef ARDUINO_ENC_COUNTER
  // A0-A3 as inputs with pull-ups for the encoders
  DDRC &= ~((1 << PC0) | (1 << PC1) | (1 << PC2) | (1 << PC3));
  PORTC |= (1 << PC0) | (1 << PC1) | (1 << PC2) | (1 << PC3);

  // Pin-change interrupts on A0-A3 only (A4/A5 are I2C for the IMU)
  PCMSK1 |= (1 << PCINT8) | (1 << PCINT9) | (1 << PCINT10) | (1 << PCINT11);
  PCICR |= (1 << PCIE1);
#endif
  initMotorController();

  // Match pin 3 (Timer2) PWM to pin 5 (Timer0): both ~980 Hz.
  // Forces phase-correct mode + /32 prescaler, so the result is the same
  // regardless of what motor_driver.ino did to Timer2.
#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega168__)
  TCCR2A &= ~_BV(WGM21);
  TCCR2B = (TCCR2B & 0b11111000) | 0x03;
#endif

  resetPID();
#endif
}

void loop() {
  while (Serial.available() > 0) {
    chr = Serial.read();
    if (chr == 13) {                       // CR ends a command
      if (arg == 1) argv1[argIdx] = 0;
      else if (arg == 2) argv2[argIdx] = 0;
      runCommand();
      resetCommand();
    } else if (chr == 10) {                // ignore LF
      continue;
    } else if (chr == ' ') {
      if (arg == 0) arg = 1;
      else if (arg == 1) {
        argv1[argIdx] = 0;
        arg = 2;
        argIdx = 0;
      }
      continue;
    } else {
      if (arg == 0) {
        cmd = chr;
      } else if (arg == 1) {
        if (argIdx < 15) argv1[argIdx++] = chr;
      } else if (arg == 2) {
        if (argIdx < 15) argv2[argIdx++] = chr;
      }
    }
  }

#ifdef USE_BASE
  unsigned long now = millis();

  if ((long)(now - nextPID) >= 0) {
    updatePID();
    nextPID += PID_INTERVAL;
    // If we fell behind (e.g. blocked on serial), resync instead of
    // running the PID several times back-to-back.
    if ((long)(now - nextPID) >= 0) nextPID = now + PID_INTERVAL;
  }

  // A spin runs at full power, so it times out sooner than normal driving.
  unsigned long stopAfter = spinning ? SPIN_AUTO_STOP_INTERVAL : AUTO_STOP_INTERVAL;
  if (autoStopArmed && (now - lastMotorCommand) > stopAfter) {
    setMotorSpeeds(0, 0);
    moving = 0;
    spinning = false;
    resetPID();
    autoStopArmed = false;
  }
#endif
}