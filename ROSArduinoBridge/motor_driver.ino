/***************************************************************
   Motor driver for Dual L298N + L293D Offloader
 ***************************************************************/
#ifdef USE_BASE

void initMotorController() {
  pinMode(LEFT_MOTOR_PWM, OUTPUT);
  pinMode(LEFT_DIR_A, OUTPUT);
  pinMode(LEFT_DIR_B, OUTPUT);

  pinMode(RIGHT_MOTOR_PWM, OUTPUT);
  pinMode(RIGHT_DIR_A, OUTPUT);
  pinMode(RIGHT_DIR_B, OUTPUT);

  pinMode(OFFLOAD_PWM, OUTPUT);
  pinMode(OFFLOAD_DIR1, OUTPUT);
  pinMode(OFFLOAD_DIR2, OUTPUT);

#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega168__)
  // Pin 3 (Timer2) defaults to ~490 Hz phase-correct PWM while pin 5 (Timer0)
  // runs ~976 Hz fast PWM. Put Timer2 in fast-PWM mode so both wheels see the
  // same PWM frequency (~976 Hz).
  TCCR2A |= _BV(WGM21);
#endif

  setMotorSpeeds(0, 0);
}

void setMotorSpeed(int i, int spd) {
  uint8_t pwmPin, dirA, dirB;

  if (i == LEFT) {
    pwmPin = LEFT_MOTOR_PWM; dirA = LEFT_DIR_A; dirB = LEFT_DIR_B;
#if LEFT_MOTOR_INVERT
    spd = -spd;
#endif
  } else {
    pwmPin = RIGHT_MOTOR_PWM; dirA = RIGHT_DIR_A; dirB = RIGHT_DIR_B;
#if RIGHT_MOTOR_INVERT
    spd = -spd;
#endif
  }

  bool reverse = false;
  if (spd < 0) { spd = -spd; reverse = true; }
  if (spd > 255) spd = 255;

  // Skip the L298N dead zone: map 1..255 onto MOTOR_MIN_PWM..255
  if (spd > 0) spd = map(spd, 1, 255, MOTOR_MIN_PWM, 255);

  digitalWrite(dirA, reverse ? LOW : HIGH);
  digitalWrite(dirB, reverse ? HIGH : LOW);
  analogWrite(pwmPin, spd);
}

void setMotorSpeeds(int leftSpeed, int rightSpeed) {
  setMotorSpeed(LEFT, leftSpeed);
  setMotorSpeed(RIGHT, rightSpeed);
}

// L293D offloader TT motor
void setOffloaderSpeed(int spd) {
  bool reverse = false;
  if (spd < 0) { spd = -spd; reverse = true; }
  if (spd > 255) spd = 255;

  digitalWrite(OFFLOAD_DIR1, reverse ? LOW : HIGH);
  digitalWrite(OFFLOAD_DIR2, reverse ? HIGH : LOW);
  analogWrite(OFFLOAD_PWM, spd);
}

#else
  #error A motor driver must be selected!
#endif
