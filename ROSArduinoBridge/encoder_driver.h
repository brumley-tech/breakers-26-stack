/* Encoder driver definitions for Analog Pins A0-A3 (PORTC) */

#ifdef ARDUINO_ENC_COUNTER
  // Left encoder on A2/A3
  #define LEFT_ENC_PIN_A PC3
  #define LEFT_ENC_PIN_B PC2
  // Right encoder on A0/A1
  #define RIGHT_ENC_PIN_A PC1
  #define RIGHT_ENC_PIN_B PC0
#endif

// Set to 1 if a wheel's count goes NEGATIVE when it drives forward
// (or swap that encoder's A/B wires instead).
#define LEFT_ENC_INVERT   0
#define RIGHT_ENC_INVERT  0

long readEncoder(int i);
void resetEncoder(int i);
void resetEncoders();
