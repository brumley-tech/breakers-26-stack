/***************************************************************
   Encoder definitions for Analog Pins A0-A3 (PORTC)
 ***************************************************************/
#ifdef USE_BASE

#ifdef ARDUINO_ENC_COUNTER
volatile long left_enc_pos = 0L;
volatile long right_enc_pos = 0L;
static const int8_t ENC_STATES[] = { 0, 1, -1, 0, -1, 0, 0, 1, 1, 0, 0, -1, 0, -1, 1, 0 };

/* Interrupt routine for BOTH encoders on PORTC (A0..A3) */
ISR(PCINT1_vect) {
  static uint8_t right_last = 0;
  static uint8_t left_last = 0;

  uint8_t curr = PINC;

  uint8_t right_curr = curr & 0x03;          // A0, A1
  right_last <<= 2;
  right_last |= right_curr;
  right_enc_pos += ENC_STATES[(right_last & 0x0f)];

  uint8_t left_curr = (curr & 0x0C) >> 2;    // A2, A3
  left_last <<= 2;
  left_last |= left_curr;
  left_enc_pos += ENC_STATES[(left_last & 0x0f)];
}

/* 32-bit reads are NOT atomic on AVR: block the ISR while copying. */
long readEncoder(int i) {
  long v;
  uint8_t sreg = SREG;
  noInterrupts();
  v = (i == LEFT) ? left_enc_pos : right_enc_pos;
  SREG = sreg;

  if (i == LEFT) {
#if LEFT_ENC_INVERT
    v = -v;
#endif
  } else {
#if RIGHT_ENC_INVERT
    v = -v;
#endif
  }
  return v;
}

void resetEncoder(int i) {
  uint8_t sreg = SREG;
  noInterrupts();
  if (i == LEFT) left_enc_pos = 0L;
  else           right_enc_pos = 0L;
  SREG = sreg;
}
#else
#error An encoder driver must be selected!
#endif

void resetEncoders() {
  resetEncoder(LEFT);
  resetEncoder(RIGHT);
}

#endif
