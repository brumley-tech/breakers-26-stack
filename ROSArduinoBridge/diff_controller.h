/* PID velocity control for a differential drive base.
   Based on Mike Ferguson's ArbotiX code. Changes:
   - PrevEnc tracks encoders while stopped (no start-up spike)
   - Acceleration ramp + smooth stop
   - Separate (faster) deceleration step so stops are quick
*/

typedef struct {
  double TargetTicksPerFrame;    // current (ramped) target speed, ticks/frame
  long Encoder;                  // encoder count
  long PrevEnc;                  // last encoder count
  int PrevInput;                 // last input (avoids derivative kick)
  int ITerm;                     // integrated term
  long output;                   // last motor setting
} SetPointInfo;

SetPointInfo leftPID, rightPID;

/* PID Parameters (change live with: u Kp:Kd:Ki:Ko) */
int Kp = 20;
int Kd = 12;
int Ki = 0;
int Ko = 50;

unsigned char moving = 0;

/* Commanded targets from the PC; PID targets ramp toward these. */
double leftCmd = 0.0, rightCmd = 0.0;

/* Max change of target per PID cycle (ticks/frame per cycle, one cycle is
   1000 / PID_RATE ms, about 33 ms at 30 Hz).

   RAMP_STEP  : speeding up. Lower = gentler acceleration.
   DECEL_STEP : slowing down or reversing. Higher = quicker stop.
                Time to stop from V ticks/frame is about V / DECEL_STEP
                cycles (V = 60 -> about 8 cycles -> about 0.25 s).
                If the robot rocks or skids when stopping, lower it.
                Set very large (e.g. 1000) for an immediate stop.
   Set both very large to disable ramping altogether. */
#define RAMP_STEP  2.0
#define DECEL_STEP 8.0

static double rampToward(double cur, double tgt) {
  // "Slowing" = the target is moving toward zero or past it (reversing).
  bool slowing = (cur > 0.0 && tgt < cur) || (cur < 0.0 && tgt > cur);
  double step = slowing ? DECEL_STEP : RAMP_STEP;

  if (cur < tgt)      { cur += step; if (cur > tgt) cur = tgt; }
  else if (cur > tgt) { cur -= step; if (cur < tgt) cur = tgt; }
  return cur;
}

void resetPID() {
  leftCmd = 0.0;
  rightCmd = 0.0;

  leftPID.TargetTicksPerFrame = 0.0;
  leftPID.Encoder = readEncoder(LEFT);
  leftPID.PrevEnc = leftPID.Encoder;
  leftPID.output = 0;
  leftPID.PrevInput = 0;
  leftPID.ITerm = 0;

  rightPID.TargetTicksPerFrame = 0.0;
  rightPID.Encoder = readEncoder(RIGHT);
  rightPID.PrevEnc = rightPID.Encoder;
  rightPID.output = 0;
  rightPID.PrevInput = 0;
  rightPID.ITerm = 0;
}

/* PID routine to compute the next motor command */
void doPID(SetPointInfo * p) {
  long Perror;
  long output;
  int input;

  input = p->Encoder - p->PrevEnc;
  Perror = p->TargetTicksPerFrame - input;

  output = (Kp * Perror - Kd * (input - p->PrevInput) + p->ITerm) / Ko;
  p->PrevEnc = p->Encoder;

  output += p->output;
  // Stop accumulating the integral when output saturates
  if (output >= MAX_PWM)
    output = MAX_PWM;
  else if (output <= -MAX_PWM)
    output = -MAX_PWM;
  else
    p->ITerm += Ki * Perror;

  p->output = output;
  p->PrevInput = input;
}

/* Read the encoders and call the PID routine */
void updatePID() {
  leftPID.Encoder = readEncoder(LEFT);
  rightPID.Encoder = readEncoder(RIGHT);

  if (!moving) {
    // Keep the baseline fresh so the first moving cycle sees a true delta
    leftPID.PrevEnc = leftPID.Encoder;
    rightPID.PrevEnc = rightPID.Encoder;
    if (leftPID.PrevInput != 0 || rightPID.PrevInput != 0) resetPID();
    return;
  }

  /* Slew the targets toward the commanded values */
  leftPID.TargetTicksPerFrame  = rampToward(leftPID.TargetTicksPerFrame,  leftCmd);
  rightPID.TargetTicksPerFrame = rampToward(rightPID.TargetTicksPerFrame, rightCmd);

  /* Commanded stop and ramp finished: stop cleanly */
  if (leftCmd == 0.0 && rightCmd == 0.0 &&
      leftPID.TargetTicksPerFrame == 0.0 && rightPID.TargetTicksPerFrame == 0.0) {
    setMotorSpeeds(0, 0);
    resetPID();
    moving = 0;
    return;
  }

  doPID(&rightPID);
  doPID(&leftPID);

  setMotorSpeeds(leftPID.output, rightPID.output);
}