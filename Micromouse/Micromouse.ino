#ifndef ARDUINO_ARCH_ESP32
#error "Selecione uma placa ESP32 (core 3.x)."
#endif

#include <Arduino.h>
#include <BluetoothSerial.h>
#include <math.h>
#include <stdio.h>
#include "Calibration.h"
#include "MazeNav.h"
#include "PoseControl.h"


BluetoothSerial SerialBT;

constexpr int IN1 = 16;
constexpr int IN2 = 17;
constexpr int IN3 = 19;
constexpr int IN4 = 18;
constexpr int PIN_EEP = 25;

constexpr int ENC_L = 34;
constexpr int ENC_R = 35;

enum IrIndex : uint8_t { IR_LEFT=0, IR_RIGHT=1, IR_FRONT_LEFT=2, IR_FRONT_RIGHT=3 };
constexpr uint8_t IR_COUNT = 4;
const int IR_PINS[IR_COUNT] = {33, 32, 39, 36};
const char* const IR_NAMES[IR_COUNT] = {"L", "R", "FL", "FR"};
uint16_t irThreshold[IR_COUNT] = {Calibration::irThreshold, Calibration::irThreshold, Calibration::irThreshold, Calibration::irThreshold};
uint16_t irMargin = Calibration::irMargin;
uint16_t irMaxJitter = Calibration::irMaxJitter;
bool irArmed = false;
bool irAnalogLog = false;
uint32_t irAnalogLastMs = 0;

struct IrMeasurement {
  uint16_t mean[IR_COUNT] = {};
  uint16_t low[IR_COUNT] = {};
  uint16_t high[IR_COUNT] = {};
  bool stable = true;
};

int8_t irClassify(uint8_t i, const IrMeasurement &m) {
  if (m.high[i]-m.low[i] > irMaxJitter) return -1;
  if (m.mean[i] <= irThreshold[i]) return 1;
  if (m.mean[i] >= (uint16_t)(irThreshold[i]+irMargin)) return 0;
  return -1;
}
void sampleIr(IrMeasurement &m, unsigned samples=24) {
  for(uint8_t i=0;i<IR_COUNT;++i){m.low[i]=4095; m.high[i]=0; m.mean[i]=0;}
  uint32_t sums[IR_COUNT] = {};
  for(uint8_t i=0;i<IR_COUNT;++i) (void)analogRead(IR_PINS[i]);
  for(unsigned k=0;k<samples;++k) {
    for(uint8_t i=0;i<IR_COUNT;++i) {
      uint16_t v=(uint16_t)analogRead(IR_PINS[i]);
      sums[i]+=v;
      if(v < m.low[i]) m.low[i]=v;
      if(v > m.high[i]) m.high[i]=v;
    }
    delayMicroseconds(150);
  }
  m.stable = true;
  for(uint8_t i=0;i<IR_COUNT;++i) {
    m.mean[i]=sums[i]/samples;
    if (m.high[i]-m.low[i]>irMaxJitter) m.stable=false;
  }
}


int8_t frontWall(const IrMeasurement &m) {
  int8_t a=irClassify(IR_FRONT_LEFT,m), b=irClassify(IR_FRONT_RIGHT,m);
  if (a==1 || b==1) return 1;
  if (a==0 && b==0) return 0;
  return -1;
}
void printIrAnalog(unsigned samples=24) {
  IrMeasurement m; sampleIr(m,samples);
  SerialBT.printf("[IR4] L=%u (%u..%u) R=%u (%u..%u) FL=%u (%u..%u) FR=%u (%u..%u)\r\n",
    (unsigned)m.mean[0],(unsigned)m.low[0],(unsigned)m.high[0],
    (unsigned)m.mean[1],(unsigned)m.low[1],(unsigned)m.high[1],
    (unsigned)m.mean[2],(unsigned)m.low[2],(unsigned)m.high[2],
    (unsigned)m.mean[3],(unsigned)m.low[3],(unsigned)m.high[3]);
  SerialBT.printf("[IR4 WALL] L=%d F=%d R=%d | -1=incerto | arm=%s | thresholds=%u,%u,%u,%u margin=%u\r\n",
    (int)irClassify(IR_LEFT,m),(int)frontWall(m),(int)irClassify(IR_RIGHT,m),
    irArmed?"ON":"OFF", (unsigned)irThreshold[0],(unsigned)irThreshold[1],
    (unsigned)irThreshold[2],(unsigned)irThreshold[3],(unsigned)irMargin);
}


constexpr int   SLOTS_PER_REV = Calibration::encoderSlots;
constexpr float WHEEL_D_CM    = Calibration::wheelDiameterCm;
constexpr float PI_F          = 3.1415926f;
constexpr float WHEEL_P_CM    = PI_F * WHEEL_D_CM;
constexpr float PULSES_PER_CM = SLOTS_PER_REV / WHEEL_P_CM;


constexpr float BASE_B_CM     = Calibration::wheelBaseCm;

constexpr float ROBOT_WIDTH_CM  = 13.0f;
constexpr float ROBOT_LENGTH_CM = 13.0f;
constexpr bool ROBOT_FRONT_ROUNDED = true;


float axleToRearCm = 3.5f;

int startTargetPulses = Calibration::startupPulses;
bool startRoutinePending = false;
bool startPositionEstimated = false;
const char* startLastResult = "NAO_EXECUTADO";


int deadEndApproachMaxPulses = 0;


constexpr uint32_t PWM_FREQ = 20000;
constexpr uint8_t  PWM_RES  = 10;
constexpr uint32_t PWM_MAX  = (1U << PWM_RES) - 1;

inline void pwmAttach(int pin) {
  ledcAttach(pin, PWM_FREQ, PWM_RES);
}
inline void pwmWrite(int pin, uint32_t duty) {
  ledcWrite(pin, duty);
}


void printStatusSerial();
void cmdPoseMoveCm(float cm);
void cmdPoseMovePulses(int pulses);
void cmdPoseTurn(char side,float deg);
void poseTrackUpdate();
void poseControllerStep();
void poseResetReference();
void posePrintConfig();


constexpr float    Ts_s  = 0.010f;
constexpr uint32_t Ts_us = 10000;
uint32_t tNextControl = 0;


volatile uint32_t encRawL = 0;
volatile uint32_t encRawR = 0;

volatile uint32_t encEdgesAllL = 0, encEdgesAllR = 0;
volatile uint32_t encEdgesRejectedL = 0, encEdgesRejectedR = 0;
volatile uint32_t encLastAcceptedUsL = 0, encLastAcceptedUsR = 0;
volatile uint32_t encGlitchMinUs = Calibration::encoderDebounceUs;


uint32_t encPrevRawL = 0;
uint32_t encPrevRawR = 0;


long posL = 0;
long posR = 0;


int dirL = 0;
int dirR = 0;


long basePosL = 0;
long basePosR = 0;

void IRAM_ATTR isrEncL() {
  const uint32_t now = micros();
  ++encEdgesAllL;
  const uint32_t prev = encLastAcceptedUsL;
  if (prev != 0 && (uint32_t)(now - prev) < encGlitchMinUs) {
    ++encEdgesRejectedL;
    return;
  }
  encLastAcceptedUsL = now;
  ++encRawL;
}
void IRAM_ATTR isrEncR() {
  const uint32_t now = micros();
  ++encEdgesAllR;
  const uint32_t prev = encLastAcceptedUsR;
  if (prev != 0 && (uint32_t)(now - prev) < encGlitchMinUs) {
    ++encEdgesRejectedR;
    return;
  }
  encLastAcceptedUsR = now;
  ++encRawR;
}

struct EncoderDiag {
  uint32_t acceptedL, acceptedR;
  uint32_t allL, allR;
  uint32_t rejectedL, rejectedR;
};
void snapshotEncoderDiag(EncoderDiag &d);
void printEncoderDiag();

void snapshotEncoderDiag(EncoderDiag &d) {
  noInterrupts();
  d.acceptedL = encRawL; d.acceptedR = encRawR;
  d.allL = encEdgesAllL; d.allR = encEdgesAllR;
  d.rejectedL = encEdgesRejectedL; d.rejectedR = encEdgesRejectedR;
  interrupts();
}
void printEncoderDiag() {
  EncoderDiag d;
  snapshotEncoderDiag(d);
  SerialBT.printf("[ENC DIAG] todas L=%lu R=%lu | aceitas L=%lu R=%lu | rejeitadas L=%lu R=%lu | filtro=%lu us\r\n",
    (unsigned long)d.allL, (unsigned long)d.allR,
    (unsigned long)d.acceptedL, (unsigned long)d.acceptedR,
    (unsigned long)d.rejectedL, (unsigned long)d.rejectedR,
    (unsigned long)encGlitchMinUs);
  Serial.printf("[ENC DIAG] todas L=%lu R=%lu | aceitas L=%lu R=%lu | rejeitadas L=%lu R=%lu | filtro=%lu us\n",
    (unsigned long)d.allL, (unsigned long)d.allR,
    (unsigned long)d.acceptedL, (unsigned long)d.acceptedR,
    (unsigned long)d.rejectedL, (unsigned long)d.rejectedR,
    (unsigned long)encGlitchMinUs);
}


struct PID {
  float Kp = 0.0f;
  float Ki = 0.0f;
  float Kd = 0.0f;

  float integral = 0.0f;
  float prevE    = 0.0f;

  float outMin = -1.0f;
  float outMax =  1.0f;

  void reset() {
    integral = 0.0f;
    prevE    = 0.0f;
  }

  float step(float e, float dt) {
    integral += e * dt * Ki;

    float deriv = (e - prevE) / dt;
    prevE = e;

    float u = Kp * e + integral + Kd * deriv;
    if (u > outMax) u = outMax;
    if (u < outMin) u = outMin;
    return u;
  }
};


PID pidDist;
PID pidAngle;


float minDutyL = 0.0f;
float minDutyR = 0.0f;

float lastDutyL = 0.0f;
float lastDutyR = 0.0f;
float lastUDist = 0.0f;
float lastUAngle = 0.0f;

float mapDeadband(float u, float minDuty) {

  if (fabsf(u) < 0.0001f) return 0.0f;
  float sign = (u >= 0.0f) ? 1.0f : -1.0f;
  float mag  = fabsf(u);

  float duty = minDuty + (1.0f - minDuty) * mag;
  if (duty > 1.0f) duty = 1.0f;
  return sign * duty;
}

enum class PwmDecay { FAST, SLOW };
PwmDecay pwmDecay = PwmDecay::SLOW;

const char* pwmDecayName() {
  return pwmDecay == PwmDecay::FAST ? "FAST" : "SLOW";
}

void driveMotor(int pinForward, int pinReverse, float signedDuty, int &direction) {
  uint32_t duty = (uint32_t)(fabsf(signedDuty) * PWM_MAX + 0.5f);
  if (duty > PWM_MAX) duty = PWM_MAX;
  const int newDirection = (duty == 0) ? 0 : (signedDuty > 0.0f ? +1 : -1);

  if (newDirection == 0) {

    if (direction != 0) {
      pwmWrite(pinForward, 0);
      pwmWrite(pinReverse, 0);
    }
    direction = 0;
    return;
  }

  if (direction != newDirection) {


    pwmWrite(pinForward, 0);
    pwmWrite(pinReverse, 0);
  }
  direction = newDirection;

  const int active = (newDirection > 0) ? pinForward : pinReverse;
  const int opposite = (newDirection > 0) ? pinReverse : pinForward;
  if (pwmDecay == PwmDecay::FAST) {
    pwmWrite(opposite, 0);
    pwmWrite(active, duty);
  } else {

    pwmWrite(active, PWM_MAX);
    pwmWrite(opposite, PWM_MAX - duty);
  }
}

bool kickEnabled = true;
bool kickPidEnabled = false;
float kickPower = Calibration::kickPower;
uint32_t kickDurationMs = Calibration::kickDurationMs;

struct KickState {
  int lastSign = 0;
  uint32_t startedMs = 0;
  bool active = false;
};
KickState kickL, kickR;
float lastAppliedL = 0.0f;
float lastAppliedR = 0.0f;

int bridgeDirL = 0;
int bridgeDirR = 0;

float applyKickstart(float requested, bool isLeft, bool allowKick) {
  KickState &state = isLeft ? kickL : kickR;
  if (fabsf(requested) < 0.0001f) {
    state.lastSign = 0;
    state.active = false;
    return 0.0f;
  }

  int sign = (requested > 0.0f) ? 1 : -1;
  if (sign != state.lastSign) {

    state.lastSign = sign;
    state.startedMs = millis();
    state.active = allowKick && kickEnabled && kickDurationMs > 0
                && fabsf(requested) < kickPower;
  }

  if (!allowKick || !kickEnabled) {
    state.active = false;
    return requested;
  }
  if (state.active) {
    if ((uint32_t)(millis() - state.startedMs) < kickDurationMs) {
      return sign * kickPower;
    }
    state.active = false;
  }
  return requested;
}

void setMotorPWM(float uL, float uR, bool allowKick = false) {
  float dL = mapDeadband(constrain(uL, -1.0f, 1.0f), minDutyL);
  float dR = mapDeadband(constrain(uR, -1.0f, 1.0f), minDutyR);

  lastDutyL = dL;
  lastDutyR = dR;
  lastAppliedL = applyKickstart(dL, true, allowKick);
  lastAppliedR = applyKickstart(dR, false, allowKick);

  driveMotor(IN1, IN2, lastAppliedL, bridgeDirL);

  driveMotor(IN4, IN3, lastAppliedR, bridgeDirR);
  dirL = bridgeDirL;
  dirR = bridgeDirR;
}

void motorsStop() {
  setMotorPWM(0.0f, 0.0f);
}


enum class Mode { IDLE, MOVING, TURNING, TESTING, SPEED, SYNC, MOVE_PI, MOVE_BRAKE, TURN_PI, TURN_BRAKE, POSE_RUN, POSE_BRAKE };
Mode mode = Mode::IDLE;


bool navLastMoveOk = false;
bool navLastTurnOk = false;
bool navPoseTrusted = true;
int navMaxDiffPulses = 5;


uint32_t motionStartMs = 0;
uint32_t testStartMs = 0;
constexpr uint32_t MAX_MOTION_MS = 12000;
constexpr uint32_t TEST_DURATION_MS = 1000;
float testUL = 0.0f, testUR = 0.0f;


float targetDistPulses  = 0.0f;
float targetAnglePulses = 0.0f;


float kDist   = Calibration::distanceScale;
float kTheta  = Calibration::headingScale;
float cell_cm = Calibration::mazeCellCm;

constexpr float DIST_EPS_PULSES  = 0.75f;
constexpr float ANGLE_EPS_PULSES = 1.5f;


void setDirection(int dL, int dR) {
  dirL = dL;
  dirR = dR;
}


void updateOdom() {
  uint32_t cL, cR;
  noInterrupts();
  cL = encRawL;
  cR = encRawR;
  interrupts();

  uint32_t dL = cL - encPrevRawL;
  uint32_t dR = cR - encPrevRawR;
  encPrevRawL = cL;
  encPrevRawR = cR;


  posL += (long)dL * dirL;
  posR += (long)dR * dirR;
}

constexpr uint32_t SPEED_SAMPLE_MS = 50;
constexpr uint8_t SPEED_WINDOW_BINS = 6;
uint32_t speedTestMs = 12000;
float speedKp = Calibration::speedKp;
float speedKi = Calibration::speedKi;
float speedBaseDutyL = Calibration::forwardBaseLeft;
float speedBaseDutyR = Calibration::forwardBaseRight;
float reverseBaseDutyL = Calibration::reverseBaseLeft;
float reverseBaseDutyR = Calibration::reverseBaseRight;
float speedMinDuty = Calibration::minDuty;
float speedMaxDuty = Calibration::maxDuty;

struct SpeedWheel {
  float targetPps = 0.0f;
  float filteredPps = 0.0f;
  float integral = 0.0f;
  float output = 0.0f;
};
SpeedWheel speedLeft, speedRight;
uint32_t speedStartMs = 0;
uint32_t speedLastSampleMs = 0;
uint32_t speedLastRawL = 0, speedLastRawR = 0;
uint32_t speedLastReportMs = 0;
uint32_t speedPulsesL[SPEED_WINDOW_BINS] = {};
uint32_t speedPulsesR[SPEED_WINDOW_BINS] = {};
uint32_t speedDurationsMs[SPEED_WINDOW_BINS] = {};
uint8_t speedBinIndex = 0;
uint8_t speedBinCount = 0;
bool speedFilterReady = false;
uint32_t speedWindowCountL = 0, speedWindowCountR = 0, speedWindowMs = 0;
float speedRawWindowL = 0.0f, speedRawWindowR = 0.0f;

float syncKp = Calibration::syncKp;
float syncMaxCorrectionPps = Calibration::syncMaxCorrectionPps;
float syncBasePps = 0.0f;
uint32_t syncStartRawL = 0, syncStartRawR = 0;
uint32_t syncPulsesL = 0, syncPulsesR = 0;
int32_t syncErrorPulses = 0;
float syncCorrectionPps = 0.0f;

enum class SyncMode { REF, PWM };
SyncMode syncMode = SyncMode::PWM;
float syncDutyKp = Calibration::moveSyncKp;
float syncDutyMaxCorrection = Calibration::moveSyncMax;
float syncDutyCorrection = 0.0f;

const char* syncModeName() { return syncMode == SyncMode::REF ? "REF" : "PWM"; }


void updateSyncReferences(uint32_t rawL, uint32_t rawR) {
  if (mode != Mode::SYNC) return;
  syncPulsesL = rawL - syncStartRawL;
  syncPulsesR = rawR - syncStartRawR;
  syncErrorPulses = (int32_t)syncPulsesL - (int32_t)syncPulsesR;

  float speedMag = fabsf(syncBasePps);
  if (speedMag < 0.1f) return;

  const float maxCorrection = fminf(syncMaxCorrectionPps, speedMag * 0.5f);
  const float sign = syncBasePps >= 0.0f ? 1.0f : -1.0f;
  if (syncMode == SyncMode::REF) {
    syncCorrectionPps = constrain(syncKp * (float)syncErrorPulses,
                                  -maxCorrection, maxCorrection);
    syncDutyCorrection = 0.0f;
    speedLeft.targetPps  = sign * (speedMag - syncCorrectionPps);
    speedRight.targetPps = sign * (speedMag + syncCorrectionPps);
  } else {

    syncCorrectionPps = 0.0f;
    speedLeft.targetPps = sign * speedMag;
    speedRight.targetPps = sign * speedMag;
    syncDutyCorrection = constrain(syncDutyKp * (float)syncErrorPulses,
                                    -syncDutyMaxCorrection, syncDutyMaxCorrection);
  }
}

void printSyncStatus() {
  if (syncMode == SyncMode::REF) {
    SerialBT.printf("[SYNC REF] L=%lu R=%lu | erro=%ld | ajuste=%.1f PPS | refs L=%.1f R=%.1f PPS\r\n",
      (unsigned long)syncPulsesL, (unsigned long)syncPulsesR,
      (long)syncErrorPulses, syncCorrectionPps,
      speedLeft.targetPps, speedRight.targetPps);
    Serial.printf("[SYNC REF] L=%lu R=%lu | erro=%ld | ajuste=%.1f PPS | refs L=%.1f R=%.1f PPS\n",
      (unsigned long)syncPulsesL, (unsigned long)syncPulsesR,
      (long)syncErrorPulses, syncCorrectionPps,
      speedLeft.targetPps, speedRight.targetPps);
  } else {
    SerialBT.printf("[SYNC PWM] L=%lu R=%lu | erro=%ld | correcao duty=%.4f | PWM final L=%.3f R=%.3f\r\n",
      (unsigned long)syncPulsesL, (unsigned long)syncPulsesR,
      (long)syncErrorPulses, syncDutyCorrection,
      speedLeft.output, speedRight.output);
    Serial.printf("[SYNC PWM] L=%lu R=%lu | erro=%ld | correcao duty=%.4f | PWM final L=%.3f R=%.3f\n",
      (unsigned long)syncPulsesL, (unsigned long)syncPulsesR,
      (long)syncErrorPulses, syncDutyCorrection,
      speedLeft.output, speedRight.output);
  }
}

void resetSpeedMeasurement() {
  noInterrupts();
  speedLastRawL = encRawL;
  speedLastRawR = encRawR;
  interrupts();
  speedLastSampleMs = millis();
  speedLastReportMs = millis();
  speedBinIndex = 0;
  speedBinCount = 0;
  speedFilterReady = false;
  speedWindowCountL = speedWindowCountR = speedWindowMs = 0;
  speedRawWindowL = speedRawWindowR = 0.0f;
  for (uint8_t i = 0; i < SPEED_WINDOW_BINS; ++i) {
    speedPulsesL[i] = 0;
    speedPulsesR[i] = 0;
    speedDurationsMs[i] = 0;
  }
  speedLeft.filteredPps = speedRight.filteredPps = 0.0f;
  speedLeft.integral = speedRight.integral = 0.0f;
}

float calcSpeedOutput(bool isLeft, float dt) {
  SpeedWheel &wheel = isLeft ? speedLeft : speedRight;
  if (fabsf(wheel.targetPps) < 0.1f) {
    wheel.integral = 0.0f;
    wheel.output = 0.0f;
    return 0.0f;
  }
  float err = fabsf(wheel.targetPps) - wheel.filteredPps;
  const float baseDuty = isLeft ? speedBaseDutyL : speedBaseDutyR;
  float nextIntegral = constrain(wheel.integral + speedKi * err * dt,
                                 -0.25f, 0.25f);
  float unclamped = baseDuty + speedKp * err + nextIntegral;

  if ((unclamped >= speedMinDuty && unclamped <= speedMaxDuty) ||
      (unclamped > speedMaxDuty && err < 0.0f) ||
      (unclamped < speedMinDuty && err > 0.0f)) {
    wheel.integral = nextIntegral;
  }
  float mag = constrain(baseDuty + speedKp * err + wheel.integral,
                        speedMinDuty, speedMaxDuty);
  wheel.output = (wheel.targetPps < 0.0f) ? -mag : mag;
  return wheel.output;
}

void printSpeedStatus() {
  SerialBT.printf("[SPEED] alvo L=%.1f R=%.1f PPS | med L=%.1f R=%.1f PPS | PWM L=%.3f R=%.3f\r\n",
    speedLeft.targetPps, speedRight.targetPps,
    speedLeft.filteredPps, speedRight.filteredPps,
    speedLeft.output, speedRight.output);
  Serial.printf("[SPEED] alvo L=%.1f R=%.1f PPS | med L=%.1f R=%.1f PPS | PWM L=%.3f R=%.3f\n",
    speedLeft.targetPps, speedRight.targetPps,
    speedLeft.filteredPps, speedRight.filteredPps,
    speedLeft.output, speedRight.output);
  SerialBT.printf("[ENC WINDOW] %lu ms | L=%lu (%.1f PPS) | R=%lu (%.1f PPS)\r\n",
    (unsigned long)speedWindowMs, (unsigned long)speedWindowCountL, speedRawWindowL,
    (unsigned long)speedWindowCountR, speedRawWindowR);
  Serial.printf("[ENC WINDOW] %lu ms | L=%lu (%.1f PPS) | R=%lu (%.1f PPS)\n",
    (unsigned long)speedWindowMs, (unsigned long)speedWindowCountL, speedRawWindowL,
    (unsigned long)speedWindowCountR, speedRawWindowR);
}

void speedControlStep() {
  uint32_t nowMs = millis();
  if ((uint32_t)(nowMs - speedStartMs) >= speedTestMs) {
    bool wasSync = (mode == Mode::SYNC);
    if (wasSync) {
      uint32_t rawL, rawR;
      noInterrupts();
      rawL = encRawL; rawR = encRawR;
      interrupts();
      updateSyncReferences(rawL, rawR);
    }
    motorsStop();
    speedLeft.targetPps = speedRight.targetPps = 0.0f;
    mode = Mode::IDLE;
    if (wasSync) {
      SerialBT.printf("[SYNC DONE] %lu ms | pulsos L=%lu R=%lu | diferenca L-R=%ld\r\n",
        (unsigned long)speedTestMs, (unsigned long)syncPulsesL,
        (unsigned long)syncPulsesR, (long)syncErrorPulses);
      Serial.printf("[SYNC DONE] %lu ms | pulsos L=%lu R=%lu | diferenca L-R=%ld\n",
        (unsigned long)speedTestMs, (unsigned long)syncPulsesL,
        (unsigned long)syncPulsesR, (long)syncErrorPulses);
    } else {
      SerialBT.printf("[SPEED DONE] %lu ms completos; motores parados\r\n", (unsigned long)speedTestMs);
      Serial.printf("[SPEED DONE] %lu ms completos; motores parados\n", (unsigned long)speedTestMs);
    }
    return;
  }

  uint32_t elapsedMs = (uint32_t)(nowMs - speedLastSampleMs);
  if (elapsedMs < SPEED_SAMPLE_MS) return;

  uint32_t rawL, rawR;
  noInterrupts();
  rawL = encRawL;
  rawR = encRawR;
  interrupts();
  uint32_t pulsesL = rawL - speedLastRawL;
  uint32_t pulsesR = rawR - speedLastRawR;
  speedLastRawL = rawL;
  speedLastRawR = rawR;
  speedLastSampleMs = nowMs;

  updateSyncReferences(rawL, rawR);


  speedPulsesL[speedBinIndex] = pulsesL;
  speedPulsesR[speedBinIndex] = pulsesR;
  speedDurationsMs[speedBinIndex] = elapsedMs;
  speedBinIndex = (speedBinIndex + 1) % SPEED_WINDOW_BINS;
  if (speedBinCount < SPEED_WINDOW_BINS) ++speedBinCount;

  uint32_t sumL = 0, sumR = 0, sumMs = 0;
  for (uint8_t i = 0; i < speedBinCount; ++i) {
    sumL += speedPulsesL[i];
    sumR += speedPulsesR[i];
    sumMs += speedDurationsMs[i];
  }
  if (sumMs == 0) return;
  float instL = (1000.0f * sumL) / sumMs;
  float instR = (1000.0f * sumR) / sumMs;
  speedWindowCountL = sumL;
  speedWindowCountR = sumR;
  speedWindowMs = sumMs;
  speedRawWindowL = instL;
  speedRawWindowR = instR;

  if (speedBinCount < SPEED_WINDOW_BINS) return;
  if (!speedFilterReady) {

    speedLeft.filteredPps = instL;
    speedRight.filteredPps = instR;
    speedFilterReady = true;
  } else {
    constexpr float ALPHA = 0.35f;
    speedLeft.filteredPps += ALPHA * (instL - speedLeft.filteredPps);
    speedRight.filteredPps += ALPHA * (instR - speedRight.filteredPps);
  }

  float dt = elapsedMs / 1000.0f;
  float outL = calcSpeedOutput(true, dt);
  float outR = calcSpeedOutput(false, dt);
  if (mode == Mode::SYNC && syncMode == SyncMode::PWM) {


    const float dir = syncBasePps >= 0.0f ? 1.0f : -1.0f;
    const float magL = constrain(fabsf(outL) - syncDutyCorrection,
                                 speedMinDuty, speedMaxDuty);
    const float magR = constrain(fabsf(outR) + syncDutyCorrection,
                                 speedMinDuty, speedMaxDuty);
    outL = dir * magL;
    outR = dir * magR;

    speedLeft.output = outL;
    speedRight.output = outR;
  }

  setMotorPWM(outL, outR, false);

  if ((uint32_t)(nowMs - speedLastReportMs) >= 1000U) {
    speedLastReportMs = nowMs;
    printSpeedStatus();
    if (mode == Mode::SYNC) printSyncStatus();
  }
}

void cmdSpeed(float leftPps, float rightPps, bool synchronized = false) {

  motorsStop();
  speedLeft.targetPps = constrain(leftPps, -250.0f, 250.0f);
  speedRight.targetPps = constrain(rightPps, -250.0f, 250.0f);
  if (fabsf(speedLeft.targetPps) < 0.1f &&
      fabsf(speedRight.targetPps) < 0.1f) {
    mode = Mode::IDLE;
    SerialBT.println(F("[SPEED] alvo zero; motores parados"));
    return;
  }


  resetSpeedMeasurement();
  speedStartMs = millis();
  syncBasePps = synchronized ? speedLeft.targetPps : 0.0f;
  syncStartRawL = speedLastRawL;
  syncStartRawR = speedLastRawR;
  syncPulsesL = syncPulsesR = 0;
  syncErrorPulses = 0;
  syncCorrectionPps = 0.0f;
  syncDutyCorrection = 0.0f;
  mode = synchronized ? Mode::SYNC : Mode::SPEED;
  speedLeft.output = speedLeft.targetPps > 0 ? speedBaseDutyL :
                    (speedLeft.targetPps < 0 ? -speedBaseDutyL : 0.0f);
  speedRight.output = speedRight.targetPps > 0 ? speedBaseDutyR :
                     (speedRight.targetPps < 0 ? -speedBaseDutyR : 0.0f);
  setMotorPWM(speedLeft.output, speedRight.output, false);
  SerialBT.printf("[%s START] L=%.1f R=%.1f PPS; bases L=%.3f R=%.3f; teste %lu ms; PWMODE=%s\r\n",
    synchronized ? "SYNC" : "SPEED", speedLeft.targetPps, speedRight.targetPps,
    speedBaseDutyL, speedBaseDutyR, (unsigned long)speedTestMs, pwmDecayName());
  if (synchronized) {
    SerialBT.printf("[SYNC CFG] modo=%s | Kref=%.3f PPS/pulso maxRef=%.1f PPS | Kduty=%.4f duty/pulso maxDuty=%.3f\r\n",
      syncModeName(), syncKp, syncMaxCorrectionPps,
      syncDutyKp, syncDutyMaxCorrection);
  }
}

constexpr uint32_t MOVE_SAMPLE_MS = 50;
constexpr uint8_t MOVE_WINDOW_BINS = 4;
float movePeakPps = Calibration::maxMovePpsOld;
float moveMinPps = Calibration::minMovePpsOld;
float moveAccelPps2 = 350.0f;
float moveDecelPps2 = 350.0f;
float moveFfDutyPerPps = Calibration::moveFfPerPps;
float moveStopLeadPulses = Calibration::moveLeadPulses;
int moveMaxSyncErrorPulses = 6;
int moveFinishTolerancePulses = 2;
float moveMaxDutyDelta = 0.04f;
float moveStartDuty = Calibration::moveStartDuty;
uint32_t moveStartBoostMs = 80;
uint32_t moveMaxMs = 4000;
uint32_t moveBrakeMs = 80;
bool moveDebug = true;

int moveSign = 1;
float moveTargetPulses = 0.0f;
float moveRequestedCm = 0.0f;
float moveRefPps = 0.0f;
float moveMeasuredL = 0.0f, moveMeasuredR = 0.0f;
float moveIntegralL = 0.0f, moveIntegralR = 0.0f;
float moveOutL = 0.0f, moveOutR = 0.0f;
float moveSyncDuty = 0.0f;
uint32_t moveStartMs = 0, moveLastSampleMs = 0, moveLastLogMs = 0;
uint32_t moveStartRawL = 0, moveStartRawR = 0;
uint32_t movePrevRawL = 0, movePrevRawR = 0;
uint32_t moveL=0, moveR=0;
uint32_t moveBinsL[MOVE_WINDOW_BINS] = {};
uint32_t moveBinsR[MOVE_WINDOW_BINS] = {};
uint32_t moveBinsMs[MOVE_WINDOW_BINS] = {};
uint8_t moveBinIndex = 0, moveBinCount = 0;
uint32_t moveBrakeStartMs = 0;
const char* moveFinishReason = "TARGET";
uint32_t moveBrakeRawL = 0, moveBrakeRawR = 0;
EncoderDiag moveDiagStart{};
uint32_t moveGuardPrevL = 0, moveGuardPrevR = 0;
uint32_t moveGuardLastMs = 0;
constexpr float MOVE_MAX_IMPLAUSIBLE_PPS = 300.0f;


void readEncoderRaw(uint32_t &l, uint32_t &r) {
  noInterrupts();
  l = encRawL; r = encRawR;
  interrupts();
}

void brakeMotors() {


  pwmWrite(IN1, PWM_MAX); pwmWrite(IN2, PWM_MAX);
  pwmWrite(IN3, PWM_MAX); pwmWrite(IN4, PWM_MAX);
}

void beginMoveBrake(const char* reason) {
  moveFinishReason = reason;
  moveBrakeStartMs = millis();

  readEncoderRaw(moveBrakeRawL, moveBrakeRawR);
  mode = Mode::MOVE_BRAKE;
  if (moveBrakeMs > 0) brakeMotors();
  else motorsStop();
  const uint32_t beforeL = moveBrakeRawL - moveStartRawL;
  const uint32_t beforeR = moveBrakeRawR - moveStartRawR;
  SerialBT.printf("[MOVE BRAKE START] %s | L=%lu R=%lu dif=%ld | t=%lu ms\r\n",
    reason, (unsigned long)beforeL, (unsigned long)beforeR,
    (long)((int32_t)beforeL - (int32_t)beforeR), (unsigned long)(millis() - moveStartMs));
  Serial.printf("[MOVE BRAKE START] %s | L=%lu R=%lu dif=%ld | t=%lu ms\n",
    reason, (unsigned long)beforeL, (unsigned long)beforeR,
    (long)((int32_t)beforeL - (int32_t)beforeR), (unsigned long)(millis() - moveStartMs));
}

void finishMoveBrake() {
  uint32_t l, r;
  readEncoderRaw(l, r);
  moveL = l - moveStartRawL;
  moveR = r - moveStartRawR;
  float average = 0.5f * ((float)moveL + (float)moveR);
  float cmEst = moveSign * average / (PULSES_PER_CM * kDist);
  const int32_t navDiff = (int32_t)moveL - (int32_t)moveR;
  navLastMoveOk = (strcmp(moveFinishReason,"TARGET")==0 ||
                   strcmp(moveFinishReason,"DESALINHADO")==0) &&
                  fabsf(average-moveTargetPulses)<=3.0f &&
                  abs(navDiff)<=navMaxDiffPulses;
  motorsStop();
  mode = Mode::IDLE;
  moveOutL = moveOutR = 0.0f;
  const uint32_t brakingExtraL = l - moveBrakeRawL;
  const uint32_t brakingExtraR = r - moveBrakeRawR;
  SerialBT.printf("[MOVE BRAKE DELTA] L=+%lu R=+%lu (pulsos durante a frenagem)\r\n",
    (unsigned long)brakingExtraL, (unsigned long)brakingExtraR);
  Serial.printf("[MOVE BRAKE DELTA] L=+%lu R=+%lu (pulsos durante a frenagem)\n",
    (unsigned long)brakingExtraL, (unsigned long)brakingExtraR);
  SerialBT.printf("[MOVE %s] req=%.2fcm alvo=%.1f pulsos | L=%lu R=%lu media=%.1f | diferenca=%ld | estimado=%.2fcm | tempo=%lu ms\r\n",
    moveFinishReason, moveRequestedCm, moveTargetPulses,
    (unsigned long)moveL, (unsigned long)moveR, average,
    (long)((int32_t)moveL - (int32_t)moveR), cmEst,
    (unsigned long)(millis() - moveStartMs));
  Serial.printf("[MOVE %s] req=%.2fcm alvo=%.1f pulsos | L=%lu R=%lu media=%.1f | diferenca=%ld | estimado=%.2fcm | tempo=%lu ms\n",
    moveFinishReason, moveRequestedCm, moveTargetPulses,
    (unsigned long)moveL, (unsigned long)moveR, average,
    (long)((int32_t)moveL - (int32_t)moveR), cmEst,
    (unsigned long)(millis() - moveStartMs));
  EncoderDiag dEnd;
  snapshotEncoderDiag(dEnd);
  SerialBT.printf("[MOVE ENC] bordas totais L=%lu R=%lu | aceitas L=%lu R=%lu | REJEITADAS L=%lu R=%lu\r\n",
    (unsigned long)(dEnd.allL - moveDiagStart.allL), (unsigned long)(dEnd.allR - moveDiagStart.allR),
    (unsigned long)(dEnd.acceptedL - moveDiagStart.acceptedL), (unsigned long)(dEnd.acceptedR - moveDiagStart.acceptedR),
    (unsigned long)(dEnd.rejectedL - moveDiagStart.rejectedL), (unsigned long)(dEnd.rejectedR - moveDiagStart.rejectedR));
  Serial.printf("[MOVE ENC] bordas totais L=%lu R=%lu | aceitas L=%lu R=%lu | REJEITADAS L=%lu R=%lu\n",
    (unsigned long)(dEnd.allL - moveDiagStart.allL), (unsigned long)(dEnd.allR - moveDiagStart.allR),
    (unsigned long)(dEnd.acceptedL - moveDiagStart.acceptedL), (unsigned long)(dEnd.acceptedR - moveDiagStart.acceptedR),
    (unsigned long)(dEnd.rejectedL - moveDiagStart.rejectedL), (unsigned long)(dEnd.rejectedR - moveDiagStart.rejectedR));
  if (abs((int32_t)moveL - (int32_t)moveR) >= 3) {
    SerialBT.println(F("[MOVE ALERTA] rodas diferiram >= 3 pulsos; a trajetoria pode ter desviado"));
    Serial.println(F("[MOVE ALERTA] diferenca >= 3 pulsos"));
  }
  if (startRoutinePending) {
    const int32_t mismatch = (int32_t)moveL - (int32_t)moveR;
    const bool reached = strcmp(moveFinishReason, "TARGET") == 0 &&
      abs(mismatch) <= moveFinishTolerancePulses &&
      fabsf(average - moveTargetPulses) <= 2.5f;
    startPositionEstimated = reached;
    startLastResult = reached ? "ALVO_ESTIMADO" : "FALHOU";
    startRoutinePending = false;
    SerialBT.printf("[START %s] alvo=%d pulsos | L=%lu R=%lu media=%.1f | dif=%ld | pose celular NAO alterada\r\n",
      reached ? "DONE" : "FALHOU", startTargetPulses,
      (unsigned long)moveL, (unsigned long)moveR, average, (long)mismatch);
    SerialBT.println(F("[START AVISO] Conclusao por encoders; centro fisico NAO verificado por sensor externo."));
  }
}

void cmdMoveCascadeTarget(float cm, float targetPulses) {
  if (mode != Mode::IDLE) {
    SerialBT.println(F("[MOVE] use STOP antes de iniciar outro movimento"));
    return;
  }
  if (!isfinite(cm) || !isfinite(targetPulses) ||
      targetPulses < 2.5f || targetPulses > 100.0f ||
      kDist <= 0.0f || PULSES_PER_CM <= 0.0f) {
    SerialBT.println(F("[MOVE] alvo de pulsos invalido"));
    return;
  }
  motorsStop();
  moveRequestedCm = cm;
  moveSign = (cm >= 0.0f) ? 1 : -1;
  moveTargetPulses = targetPulses;
  readEncoderRaw(moveStartRawL, moveStartRawR);
  snapshotEncoderDiag(moveDiagStart);
  moveGuardPrevL = moveStartRawL;
  moveGuardPrevR = moveStartRawR;
  moveGuardLastMs = millis();
  movePrevRawL = moveStartRawL; movePrevRawR = moveStartRawR;
  moveL = moveR = 0;
  for (uint8_t i = 0; i < MOVE_WINDOW_BINS; ++i) {
    moveBinsL[i] = moveBinsR[i] = moveBinsMs[i] = 0;
  }
  moveBinIndex = moveBinCount = 0;
  moveMeasuredL = moveMeasuredR = 0.0f;
  moveIntegralL = moveIntegralR = 0.0f;
  moveSyncDuty = 0.0f;
  moveRefPps = moveMinPps;
  moveStartMs = moveLastSampleMs = moveLastLogMs = millis();
  mode = Mode::MOVE_PI;

  moveOutL = moveSign * constrain(fmaxf(speedBaseDutyL + moveFfDutyPerPps * (moveRefPps - 60.0f), moveStartDuty), speedMinDuty, speedMaxDuty);
  moveOutR = moveSign * constrain(fmaxf(speedBaseDutyR + moveFfDutyPerPps * (moveRefPps - 60.0f), moveStartDuty), speedMinDuty, speedMaxDuty);
  setMotorPWM(moveOutL, moveOutR, false);
  SerialBT.printf("[MOVE START] %.2f cm | alvo %.1f pulsos | sent=%d | pico=%.0f min=%.0f PPS | bases=%.3f/%.3f | Ksync=%.4f\r\n",
    cm, moveTargetPulses, moveSign, movePeakPps, moveMinPps,
    speedBaseDutyL, speedBaseDutyR, syncDutyKp);
}

void cmdMoveCascade_cm(float cm) {
  if (!isfinite(cm) || fabsf(cm) < 2.0f || fabsf(cm) > 36.0f) {
    SerialBT.println(F("[MOVE] para testes, use 2 a 36 cm (negativo = re)"));
    return;
  }
  if (kDist <= 0.0f || PULSES_PER_CM <= 0.0f) {
    SerialBT.println(F("[MOVE] KDIST invalido"));
    return;
  }
  cmdMoveCascadeTarget(cm, fabsf(cm) * PULSES_PER_CM * kDist);
}

void cmdMoveCascadePulses(int pulses) {
  if (pulses < 3 || pulses > 20 || kDist <= 0.0f) {
    SerialBT.println(F("[START] Configure STARTPULSES 3..20; KDIST deve ser valido"));
    return;
  }
  const float cm = ((float)pulses) / (PULSES_PER_CM * kDist);
  cmdMoveCascadeTarget(cm, (float)pulses);
}

void moveCascadeStep() {
  const uint32_t now = millis();
  if (mode == Mode::MOVE_BRAKE) {
    if ((uint32_t)(now - moveBrakeStartMs) >= moveBrakeMs) finishMoveBrake();
    return;
  }
  uint32_t rawL, rawR;
  readEncoderRaw(rawL, rawR);


  const uint32_t guardDtMs = (uint32_t)(now - moveGuardLastMs);
  if (guardDtMs >= 5) {
    const uint32_t guardL = rawL - moveGuardPrevL;
    const uint32_t guardR = rawR - moveGuardPrevR;
    const float allowed = 2.0f + MOVE_MAX_IMPLAUSIBLE_PPS * guardDtMs / 1000.0f;
    moveGuardPrevL = rawL;
    moveGuardPrevR = rawR;
    moveGuardLastMs = now;
    if (guardL > allowed || guardR > allowed) {
      SerialBT.printf("[ENC PICO] dt=%lu ms | L=%lu R=%lu | limite=%.1f pulsos\r\n",
        (unsigned long)guardDtMs, (unsigned long)guardL, (unsigned long)guardR, allowed);
      Serial.printf("[ENC PICO] dt=%lu ms | L=%lu R=%lu | limite=%.1f pulsos\n",
        (unsigned long)guardDtMs, (unsigned long)guardL, (unsigned long)guardR, allowed);
      beginMoveBrake("ENC_PICO");
      return;
    }
  }
  moveL = rawL - moveStartRawL;
  moveR = rawR - moveStartRawR;
  const float progress = 0.5f * ((float)moveL + (float)moveR);
  const float remaining = moveTargetPulses - progress;
  const int32_t syncError = (int32_t)moveL - (int32_t)moveR;
  const int32_t absSyncError = (syncError < 0) ? -syncError : syncError;

  if (progress >= 4.0f && absSyncError > moveMaxSyncErrorPulses) {
    beginMoveBrake("DESVIO");
    return;
  }
  if (remaining <= moveStopLeadPulses) {
    beginMoveBrake(absSyncError <= moveFinishTolerancePulses ? "TARGET" : "DESALINHADO");
    return;
  }
  if ((uint32_t)(now - moveStartMs) >= moveMaxMs) {
    beginMoveBrake("TIMEOUT");
    return;
  }
  uint32_t dtMs = (uint32_t)(now - moveLastSampleMs);
  if (dtMs < MOVE_SAMPLE_MS) return;
  moveLastSampleMs = now;

  uint32_t countL = rawL - movePrevRawL;
  uint32_t countR = rawR - movePrevRawR;
  movePrevRawL = rawL; movePrevRawR = rawR;
  moveBinsL[moveBinIndex] = countL;
  moveBinsR[moveBinIndex] = countR;
  moveBinsMs[moveBinIndex] = dtMs;
  moveBinIndex = (moveBinIndex + 1) % MOVE_WINDOW_BINS;
  if (moveBinCount < MOVE_WINDOW_BINS) ++moveBinCount;
  uint32_t sumL = 0, sumR = 0, sumMs = 0;
  for (uint8_t i = 0; i < moveBinCount; ++i) {
    sumL += moveBinsL[i]; sumR += moveBinsR[i]; sumMs += moveBinsMs[i];
  }
  float rawPpsL = sumMs ? 1000.0f * sumL / sumMs : 0.0f;
  float rawPpsR = sumMs ? 1000.0f * sumR / sumMs : 0.0f;
  if (moveBinCount == 1) {
    moveMeasuredL = rawPpsL; moveMeasuredR = rawPpsR;
  } else {
    const float alpha = 0.45f;
    moveMeasuredL += alpha * (rawPpsL - moveMeasuredL);
    moveMeasuredR += alpha * (rawPpsR - moveMeasuredR);
  }


  const float accelLimit = sqrtf(moveMinPps * moveMinPps + 2.0f * moveAccelPps2 * progress);
  const float distanceToStop = fmaxf(0.0f, remaining - moveStopLeadPulses);
  const float decelLimit = sqrtf(2.0f * moveDecelPps2 * distanceToStop);
  moveRefPps = fmaxf(moveMinPps, fminf(movePeakPps, fminf(accelLimit, decelLimit)));

  const float referenceBaseL = speedBaseDutyL + moveFfDutyPerPps * (moveRefPps - 60.0f);
  const float referenceBaseR = speedBaseDutyR + moveFfDutyPerPps * (moveRefPps - 60.0f);
  const float baseL = constrain(referenceBaseL, speedMinDuty, speedMaxDuty);
  const float baseR = constrain(referenceBaseR, speedMinDuty, speedMaxDuty);
  float errL = moveRefPps - moveMeasuredL;
  float errR = moveRefPps - moveMeasuredR;
  const float dt = dtMs / 1000.0f;
  float proposedIL = constrain(moveIntegralL + speedKi * errL * dt, -0.15f, 0.15f);
  float proposedIR = constrain(moveIntegralR + speedKi * errR * dt, -0.15f, 0.15f);
  float unconstrainedL = baseL + speedKp * errL + proposedIL;
  float unconstrainedR = baseR + speedKp * errR + proposedIR;
  if ((unconstrainedL >= speedMinDuty && unconstrainedL <= speedMaxDuty) ||
      (unconstrainedL > speedMaxDuty && errL < 0) ||
      (unconstrainedL < speedMinDuty && errL > 0)) moveIntegralL = proposedIL;
  if ((unconstrainedR >= speedMinDuty && unconstrainedR <= speedMaxDuty) ||
      (unconstrainedR > speedMaxDuty && errR < 0) ||
      (unconstrainedR < speedMinDuty && errR > 0)) moveIntegralR = proposedIR;
  float cmdL = constrain(baseL + speedKp * errL + moveIntegralL,
                         speedMinDuty, speedMaxDuty);
  float cmdR = constrain(baseR + speedKp * errR + moveIntegralR,
                         speedMinDuty, speedMaxDuty);


  const float errorLMinusR = (float)((int32_t)moveL - (int32_t)moveR);
  moveSyncDuty = constrain(syncDutyKp * errorLMinusR,
                            -syncDutyMaxCorrection, syncDutyMaxCorrection);
  cmdL = constrain(cmdL - moveSyncDuty, speedMinDuty, speedMaxDuty);
  cmdR = constrain(cmdR + moveSyncDuty, speedMinDuty, speedMaxDuty);


  if ((uint32_t)(now - moveStartMs) < moveStartBoostMs) {
    cmdL = fmaxf(cmdL, moveStartDuty);
    cmdR = fmaxf(cmdR, moveStartDuty);
  }

  float oldL = fabsf(moveOutL), oldR = fabsf(moveOutR);
  cmdL = constrain(cmdL, fmaxf(speedMinDuty, oldL - moveMaxDutyDelta),
                   fminf(speedMaxDuty, oldL + moveMaxDutyDelta));
  cmdR = constrain(cmdR, fmaxf(speedMinDuty, oldR - moveMaxDutyDelta),
                   fminf(speedMaxDuty, oldR + moveMaxDutyDelta));
  moveOutL = moveSign * cmdL;
  moveOutR = moveSign * cmdR;
  setMotorPWM(moveOutL, moveOutR, false);

  if (moveDebug && (uint32_t)(now - moveLastLogMs) >= 100U) {
    moveLastLogMs = now;
    SerialBT.printf("[MOVE] %.1f/%.1f pulsos | L=%lu R=%lu dif=%ld | ref=%.1f PPS med=%.1f/%.1f | pwm=%.3f/%.3f | sync=%.4f\r\n",
      progress, moveTargetPulses, (unsigned long)moveL, (unsigned long)moveR,
      (long)((int32_t)moveL - (int32_t)moveR), moveRefPps,
      moveMeasuredL, moveMeasuredR, cmdL, cmdR, moveSyncDuty);
    Serial.printf("[MOVE] %.1f/%.1f pulsos | L=%lu R=%lu dif=%ld | ref=%.1f PPS med=%.1f/%.1f | pwm=%.3f/%.3f | sync=%.4f\n",
      progress, moveTargetPulses, (unsigned long)moveL, (unsigned long)moveR,
      (long)((int32_t)moveL - (int32_t)moveR), moveRefPps,
      moveMeasuredL, moveMeasuredR, cmdL, cmdR, moveSyncDuty);
  }
}

constexpr uint32_t TURN_SAMPLE_MS = 50;
constexpr uint8_t TURN_WINDOW_BINS = 3;
float turnBaseDutyL = Calibration::turnBaseLeft;
float turnBaseDutyR = Calibration::turnBaseRight;
float turnReverseBaseDutyL = Calibration::turnReverseLeft;
float turnReverseBaseDutyR = Calibration::turnReverseRight;
float turnPeakPps = Calibration::maxTurnPpsOld;
float turnMinPps = Calibration::minTurnPpsOld;
float turnAccelPps2 = 250.0f;
float turnDecelPps2 = 250.0f;
float turnStopLeadPulses = Calibration::turnLeadPulses;


float turnMinDuty = Calibration::minTurnDuty;
float turnStartDuty = Calibration::startTurnDuty;
int turnMaxSyncErrorPulses = 6;
int turnFinishTolerancePulses = 2;
uint32_t turnBrakeMs = 80;
uint32_t turnMaxMs = 3000;
bool turnDebug = true;
char turnSide = 'R';


float turnActiveBaseL() { return turnSide=='R' ? turnBaseDutyL : turnReverseBaseDutyL; }
float turnActiveBaseR() { return turnSide=='R' ? turnReverseBaseDutyR : turnBaseDutyR; }
float turnRequestedDeg = 0.0f;
float turnTargetEach = 0.0f;
float turnMeasuredL = 0.0f, turnMeasuredR = 0.0f;
float turnOutL = 0.0f, turnOutR = 0.0f;
float turnRefPps = 0.0f;
float turnIntegralL = 0.0f, turnIntegralR = 0.0f;
uint32_t turnStartMs = 0, turnLastSampleMs = 0, turnLastLogMs = 0;
uint32_t turnStartRawL = 0, turnStartRawR = 0;
uint32_t turnPrevRawL = 0, turnPrevRawR = 0;
uint32_t turnL = 0, turnR = 0;
uint32_t turnBinsL[TURN_WINDOW_BINS] = {};
uint32_t turnBinsR[TURN_WINDOW_BINS] = {};
uint32_t turnBinsMs[TURN_WINDOW_BINS] = {};
uint8_t turnBinIndex = 0, turnBinCount = 0;
uint32_t turnBrakeStartMs = 0, turnBrakeRawL = 0, turnBrakeRawR = 0;
const char* turnFinishReason = "TARGET";
EncoderDiag turnDiagStart{};
uint32_t turnGuardPrevL = 0, turnGuardPrevR = 0, turnGuardLastMs = 0;

void beginTurnBrake(const char* reason) {
  turnFinishReason = reason;
  turnBrakeStartMs = millis();
  readEncoderRaw(turnBrakeRawL, turnBrakeRawR);
  mode = Mode::TURN_BRAKE;
  if (turnBrakeMs > 0) brakeMotors();
  else motorsStop();
  const uint32_t l = turnBrakeRawL - turnStartRawL;
  const uint32_t r = turnBrakeRawR - turnStartRawR;
  SerialBT.printf("[TURN BRAKE START] %s | %c %.1f | L=%lu R=%lu dif=%ld | t=%lu ms\r\n",
    reason, turnSide, turnRequestedDeg, (unsigned long)l, (unsigned long)r,
    (long)((int32_t)l - (int32_t)r), (unsigned long)(millis()-turnStartMs));
  Serial.printf("[TURN BRAKE START] %s | %c %.1f | L=%lu R=%lu dif=%ld | t=%lu ms\n",
    reason, turnSide, turnRequestedDeg, (unsigned long)l, (unsigned long)r,
    (long)((int32_t)l - (int32_t)r), (unsigned long)(millis()-turnStartMs));
}

void finishTurnBrake() {
  uint32_t rawL, rawR;
  readEncoderRaw(rawL, rawR);
  turnL = rawL - turnStartRawL;
  turnR = rawR - turnStartRawR;
  const float meanPulses = 0.5f * ((float)turnL+(float)turnR);
  const float degEstimated = (turnTargetEach > 0.0f)
    ? turnRequestedDeg * (meanPulses/turnTargetEach) : 0.0f;
  const uint32_t deltaL = rawL - turnBrakeRawL;
  const uint32_t deltaR = rawR - turnBrakeRawR;
  motorsStop();
  mode = Mode::IDLE;
  turnOutL = turnOutR = 0.0f;
  const int32_t diff = (int32_t)turnL - (int32_t)turnR;
  const bool arrived = meanPulses >= turnTargetEach - 2.0f;

  const char* finalReason = turnFinishReason;
  if (!strcmp(turnFinishReason, "TARGET") || !strcmp(turnFinishReason, "DESALINHADO")) {
    finalReason = arrived && abs(diff) <= turnFinishTolerancePulses ? "TARGET" : "DESALINHADO";
  }
  navLastTurnOk = strcmp(finalReason,"TARGET")==0 &&
                  fabsf(meanPulses-turnTargetEach)<=2.5f;
  SerialBT.printf("[TURN BRAKE DELTA] L=+%lu R=+%lu\r\n",
    (unsigned long)deltaL, (unsigned long)deltaR);
  SerialBT.printf("[TURN %s] %c %.1f deg | alvo=%.1f pulsos/roda | L=%lu R=%lu media=%.1f dif=%ld | estimado=%.1f deg | tempo=%lu ms\r\n",
    finalReason, turnSide, turnRequestedDeg, turnTargetEach,
    (unsigned long)turnL, (unsigned long)turnR, meanPulses,
    (long)diff, degEstimated, (unsigned long)(millis()-turnStartMs));
  Serial.printf("[TURN %s] %c %.1f | alvo=%.1f/roda | L=%lu R=%lu media=%.1f dif=%ld | est=%.1f deg | t=%lu ms\n",
    finalReason, turnSide, turnRequestedDeg, turnTargetEach,
    (unsigned long)turnL, (unsigned long)turnR, meanPulses,
    (long)diff, degEstimated, (unsigned long)(millis()-turnStartMs));
  EncoderDiag end;
  snapshotEncoderDiag(end);
  SerialBT.printf("[TURN ENC] todas L=%lu R=%lu | aceitas L=%lu R=%lu | rejeitadas L=%lu R=%lu\r\n",
    (unsigned long)(end.allL-turnDiagStart.allL), (unsigned long)(end.allR-turnDiagStart.allR),
    (unsigned long)(end.acceptedL-turnDiagStart.acceptedL), (unsigned long)(end.acceptedR-turnDiagStart.acceptedR),
    (unsigned long)(end.rejectedL-turnDiagStart.rejectedL), (unsigned long)(end.rejectedR-turnDiagStart.rejectedR));
  if (abs(diff) >= 3) SerialBT.println(F("[TURN ALERTA] assimetria dos encoders; angulo real pode estar incorreto"));
}

void cmdTurnCascade(char side, float deg) {
  if (mode != Mode::IDLE) {
    SerialBT.println(F("[TURN] use STOP antes de iniciar outro giro"));
    return;
  }
  side = (char)toupper((unsigned char)side);
  if (side == 'D') side = 'R';
  if (side == 'E') side = 'L';
  if ((side != 'L' && side != 'R') || !isfinite(deg) || deg < 15.0f || deg > 180.0f || kTheta <= 0.0f) {
    SerialBT.println(F("Use TURN R 45 ou TURN L 90 (15..180 deg); KTHETA precisa ser > 0"));
    return;
  }
  motorsStop();
  turnSide = side;
  turnRequestedDeg = deg;
  turnTargetEach = (PI_F * BASE_B_CM * (deg / 360.0f)) * PULSES_PER_CM * kTheta;
  readEncoderRaw(turnStartRawL, turnStartRawR);
  snapshotEncoderDiag(turnDiagStart);
  turnGuardPrevL = turnPrevRawL = turnStartRawL;
  turnGuardPrevR = turnPrevRawR = turnStartRawR;
  turnL = turnR = 0;
  for (uint8_t i=0; i<TURN_WINDOW_BINS; ++i) {
    turnBinsL[i] = turnBinsR[i] = turnBinsMs[i] = 0;
  }
  turnBinIndex = turnBinCount = 0;
  turnMeasuredL = turnMeasuredR = 0.0f;
  turnIntegralL = turnIntegralR = 0.0f;
  turnRefPps = turnMinPps;
  turnStartMs = turnLastSampleMs = turnLastLogMs = turnGuardLastMs = millis();
  mode = Mode::TURN_PI;


  const float lMag = constrain(fmaxf(turnActiveBaseL(), turnStartDuty), turnMinDuty, speedMaxDuty);
  const float rMag = constrain(fmaxf(turnActiveBaseR(), turnStartDuty), turnMinDuty, speedMaxDuty);
  turnOutL = (side == 'R' ? +lMag : -lMag);
  turnOutR = (side == 'R' ? -rMag : +rMag);
  setMotorPWM(turnOutL, turnOutR, false);
  SerialBT.printf("[TURN START] %c %.1f deg | alvo=%.1f pulsos/roda | KTHETA=%.3f | bases=%.3f/%.3f | Ksync=%.4f\r\n",
    turnSide, turnRequestedDeg, turnTargetEach, kTheta, turnActiveBaseL(), turnActiveBaseR(), syncDutyKp);
}

void turnCascadeStep() {
  const uint32_t now = millis();
  if (mode == Mode::TURN_BRAKE) {
    if ((uint32_t)(now-turnBrakeStartMs) >= turnBrakeMs) finishTurnBrake();
    return;
  }
  uint32_t rawL, rawR;
  readEncoderRaw(rawL, rawR);
  const uint32_t dtGuard = (uint32_t)(now-turnGuardLastMs);
  if (dtGuard >= 5) {
    const uint32_t nL = rawL-turnGuardPrevL, nR = rawR-turnGuardPrevR;
    const float allowed = 2.0f + MOVE_MAX_IMPLAUSIBLE_PPS*dtGuard/1000.0f;
    turnGuardLastMs = now;
    turnGuardPrevL = rawL; turnGuardPrevR = rawR;
    if (nL > allowed || nR > allowed) {
      SerialBT.printf("[TURN ENC PICO] dt=%lu ms L=%lu R=%lu limite=%.1f\r\n",
        (unsigned long)dtGuard, (unsigned long)nL, (unsigned long)nR, allowed);
      beginTurnBrake("ENC_PICO");
      return;
    }
  }
  turnL = rawL-turnStartRawL;
  turnR = rawR-turnStartRawR;
  const float progress=0.5f*((float)turnL+(float)turnR);
  const int32_t diff=(int32_t)turnL-(int32_t)turnR;
  const float remaining=turnTargetEach-progress;
  if (progress >= 4.0f && abs(diff) > turnMaxSyncErrorPulses) {
    beginTurnBrake("DESVIO");
    return;
  }
  if (remaining <= turnStopLeadPulses) {
    beginTurnBrake(abs(diff)<=turnFinishTolerancePulses ? "TARGET" : "DESALINHADO");
    return;
  }
  if ((uint32_t)(now-turnStartMs) >= turnMaxMs) {
    beginTurnBrake("TIMEOUT");
    return;
  }
  const uint32_t dtMs = (uint32_t)(now-turnLastSampleMs);
  if (dtMs < TURN_SAMPLE_MS) return;
  turnLastSampleMs = now;
  const uint32_t nL = rawL-turnPrevRawL, nR = rawR-turnPrevRawR;
  turnPrevRawL = rawL; turnPrevRawR = rawR;
  turnBinsL[turnBinIndex] = nL;
  turnBinsR[turnBinIndex] = nR;
  turnBinsMs[turnBinIndex] = dtMs;
  turnBinIndex = (turnBinIndex+1)%TURN_WINDOW_BINS;
  if (turnBinCount<TURN_WINDOW_BINS) ++turnBinCount;
  uint32_t sumL=0, sumR=0, sumMs=0;
  for (uint8_t i=0; i<turnBinCount; ++i) {
    sumL+=turnBinsL[i]; sumR+=turnBinsR[i]; sumMs+=turnBinsMs[i];
  }
  const float ppsL = sumMs ? 1000.0f*sumL/sumMs : 0.0f;
  const float ppsR = sumMs ? 1000.0f*sumR/sumMs : 0.0f;
  if (turnBinCount == 1) { turnMeasuredL=ppsL; turnMeasuredR=ppsR; }
  else {
    turnMeasuredL += 0.45f*(ppsL-turnMeasuredL);
    turnMeasuredR += 0.45f*(ppsR-turnMeasuredR);
  }
  const float accel = sqrtf(turnMinPps*turnMinPps+2.0f*turnAccelPps2*progress);
  const float decel = sqrtf(2.0f*turnDecelPps2*fmaxf(0.0f, remaining-turnStopLeadPulses));
  turnRefPps = fmaxf(turnMinPps, fminf(turnPeakPps, fminf(accel,decel)));
  const float ffL = turnActiveBaseL() + moveFfDutyPerPps*(turnRefPps-45.0f);
  const float ffR = turnActiveBaseR() + moveFfDutyPerPps*(turnRefPps-45.0f);
  const float baseL = constrain(ffL, turnMinDuty, speedMaxDuty);
  const float baseR = constrain(ffR, turnMinDuty, speedMaxDuty);
  const float errL = turnRefPps-turnMeasuredL;
  const float errR = turnRefPps-turnMeasuredR;
  const float seconds = dtMs/1000.0f;
  const float newIL = constrain(turnIntegralL+speedKi*errL*seconds,-0.15f,0.15f);
  const float newIR = constrain(turnIntegralR+speedKi*errR*seconds,-0.15f,0.15f);
  const float unL = baseL+speedKp*errL+newIL;
  const float unR = baseR+speedKp*errR+newIR;
  if ((unL>=turnMinDuty && unL<=speedMaxDuty) || (unL>speedMaxDuty && errL<0) || (unL<turnMinDuty && errL>0)) turnIntegralL=newIL;
  if ((unR>=turnMinDuty && unR<=speedMaxDuty) || (unR>speedMaxDuty && errR<0) || (unR<turnMinDuty && errR>0)) turnIntegralR=newIR;
  float cmdL=constrain(baseL+speedKp*errL+turnIntegralL,turnMinDuty,speedMaxDuty);
  float cmdR=constrain(baseR+speedKp*errR+turnIntegralR,turnMinDuty,speedMaxDuty);
  const float sync=constrain(syncDutyKp*(float)diff, -syncDutyMaxCorrection, syncDutyMaxCorrection);
  cmdL=constrain(cmdL-sync, turnMinDuty,speedMaxDuty);
  cmdR=constrain(cmdR+sync, turnMinDuty,speedMaxDuty);
  const float prevL=fabsf(turnOutL), prevR=fabsf(turnOutR);
  cmdL=constrain(cmdL, fmaxf(turnMinDuty,prevL-moveMaxDutyDelta), fminf(speedMaxDuty,prevL+moveMaxDutyDelta));
  cmdR=constrain(cmdR, fmaxf(turnMinDuty,prevR-moveMaxDutyDelta), fminf(speedMaxDuty,prevR+moveMaxDutyDelta));
  turnOutL=(turnSide=='R' ? +cmdL:-cmdL);
  turnOutR=(turnSide=='R' ? -cmdR:+cmdR);
  setMotorPWM(turnOutL,turnOutR,false);
  if (turnDebug && (uint32_t)(now-turnLastLogMs)>=100U) {
    turnLastLogMs=now;
    SerialBT.printf("[TURN] %c %.1f/%.1f pulsos/roda | L=%lu R=%lu dif=%ld | ref=%.1f PPS med=%.1f/%.1f | pwm=%.3f/%.3f sync=%.4f\r\n",
      turnSide,progress,turnTargetEach,(unsigned long)turnL,(unsigned long)turnR,(long)diff,
      turnRefPps,turnMeasuredL,turnMeasuredR,cmdL,cmdR,sync);
  }
}

bool pcUseNew=true;
bool pcLog=true;
PoseControl::Pose pcPose;
PoseControl::Gains pcGains;
float pcPlannedHeadingRad=0.0f;
float pcGoalPathCm=0.0f;
float pcGoalThetaRad=0.0f;
float pcStartPathCm=0.0f, pcStartHeadingRad=0.0f;
float pcRequiredDistanceCm=0.0f, pcRequestedAngleDeg=0.0f;
float pcRefL=0.0f,pcRefR=0.0f;
float pcMeasuredL=0.0f,pcMeasuredR=0.0f;
float pcVmeas=0.0f,pcWmeas=0.0f;
float pcIntL=0.0f,pcIntR=0.0f;
float pcDutyL=0.0f,pcDutyR=0.0f;
float pcLastRefL=0.0f,pcLastRefR=0.0f;
float pcMoveLeadPulses=Calibration::positionLeadPulses,pcTurnLeadPulses=Calibration::headingLeadPulses;
float pcMaxCenterErrorCm=Calibration::maxCenterErrorCm;
float pcMaxHeadingErrorDeg=Calibration::maxHeadingErrorDeg;


float pcTurnSyncDutyKp=Calibration::turnSyncDutyKp;
float pcTurnSyncDutyMax=Calibration::maxTurnSyncDuty;
int pcTurnHoldDiffPulses=Calibration::turnHoldDiffPulses;
float pcTurnCatchupPps=Calibration::turnCatchupPps;
bool pcTurnHoldL=false,pcTurnHoldR=false;
uint32_t pcPrevPoseL=0,pcPrevPoseR=0;
long pcLastOdomPosL=0,pcLastOdomPosR=0;
uint32_t pcStartRawL=0,pcStartRawR=0,pcPrevSampleRawL=0,pcPrevSampleRawR=0;
uint32_t pcLastSampleMs=0,pcStartMs=0,pcLastLogMs=0,pcBrakeAtMs=0;
uint32_t pcBrakeRawL=0,pcBrakeRawR=0,pcLastGuardL=0,pcLastGuardR=0,pcGuardMs=0;
uint32_t pcMaxMsMove=6000,pcMaxMsTurn=4500;
EncoderDiag pcDiagStart{};
const char* pcReason="TARGET";
bool pcTurning=false;
int pcTravelSign=+1;
char pcSide='R';
float pcCurrentPpsCap=0.0f;
constexpr uint32_t PC_SAMPLE_MS=50;
constexpr uint8_t PC_BINS=3;
uint32_t pcBinsL[PC_BINS]={},pcBinsR[PC_BINS]={},pcBinsTime[PC_BINS]={};
uint8_t pcBinIdx=0,pcBinSize=0;

PoseControl::Geometry pcGeometry(){
  PoseControl::Geometry g;
  g.wheelDiameterCm=WHEEL_D_CM;
  g.wheelBaseCm=BASE_B_CM;
  g.slots=(float)SLOTS_PER_REV;
  g.kDist=kDist;g.kTheta=kTheta;
  return g;
}
void poseTrackUpdate(){

  const long deltaL=posL-pcLastOdomPosL,deltaR=posR-pcLastOdomPosR;
  pcLastOdomPosL=posL;pcLastOdomPosR=posR;
  if(deltaL||deltaR)pcPose.integrate((float)deltaL,(float)deltaR,pcGeometry());
}
void poseResetReference(){

  pcLastOdomPosL=posL;pcLastOdomPosR=posR;
  pcPose.pathCm=0.0f;pcPose.angleRad=0.0f;
  pcPlannedHeadingRad=0.0f;
}
void posePrintConfig(){
  const auto g=pcGeometry();
  SerialBT.printf("[PCTRL CFG] modo=%s | Ks=%.2f Ktheta=%.2f Kv=%.2f Kw=%.2f | pico MOVE=%.1f TURN=%.1f PPS\r\n",
    pcUseNew?"NEW":"OLD",pcGains.ks,pcGains.ktheta,pcGains.kv,pcGains.kw,
    pcGains.maxCenterPps,pcGains.maxTurnPps);
  SerialBT.printf("[PCTRL CFG] q=%.3f pulso/cm, B_eff=%.2f cm; KDIST=%.3f KTHETA=%.3f | lead M/T=%.2f/%.2f pulso\r\n",
    g.linearPulsesPerCm(),g.effectiveBaseCm(),kDist,kTheta,pcMoveLeadPulses,pcTurnLeadPulses);
  SerialBT.printf("[PCTRL GIRO] sync=%.3f duty/pulso max=%.2f | holdDiff=%d pulsos | catchup=%.1f PPS | bases F L/R=%.2f/%.2f, RE L/R=%.2f/%.2f\r\n",
    pcTurnSyncDutyKp,pcTurnSyncDutyMax,pcTurnHoldDiffPulses,pcTurnCatchupPps,
    turnBaseDutyL,turnBaseDutyR,turnReverseBaseDutyL,turnReverseBaseDutyR);
  SerialBT.printf("[PCTRL MOVE] VBASE frente L/R=%.3f/%.3f | base RE L/R=%.3f/%.3f | VPK=%.4f | piso=%.3f\r\n",
    speedBaseDutyL,speedBaseDutyR,reverseBaseDutyL,reverseBaseDutyR,speedKp,speedMinDuty);
  SerialBT.printf("[PCTRL POSE] caminho=%.2fcm rumoEst=%.1fdeg rumoPlanejado=%.1fdeg | ADC nao entra no controle | log=%s\r\n",
    pcPose.pathCm,PoseControl::deg(pcPose.angleRad),PoseControl::deg(pcPlannedHeadingRad),pcLog?"ON":"OFF");
}
void poseBrakeBegin(const char* why){
  pcReason=why;
  pcBrakeAtMs=millis();
  readEncoderRaw(pcBrakeRawL,pcBrakeRawR);
  mode=Mode::POSE_BRAKE;
  if((pcTurning?turnBrakeMs:moveBrakeMs)>0)brakeMotors();
  else motorsStop();
  SerialBT.printf("[PCTRL BRAKE] %s %s | nL=%lu nR=%lu | errS=%.2f cm errTh=%.1f deg\r\n",
    pcTurning?"TURN":"MOVE",why,(unsigned long)(pcBrakeRawL-pcStartRawL),
    (unsigned long)(pcBrakeRawR-pcStartRawR),pcGoalPathCm-pcPose.pathCm,
    PoseControl::deg(pcGoalThetaRad-pcPose.angleRad));
}
void poseFinish(){
  const auto g=pcGeometry();
  const float ds=pcPose.pathCm-pcStartPathCm;
  const float dtheta=PoseControl::deg(pcPose.angleRad-pcStartHeadingRad);
  const float errS=pcGoalPathCm-pcPose.pathCm;
  const float errT=PoseControl::deg(pcGoalThetaRad-pcPose.angleRad);
  uint32_t endL,endR;readEncoderRaw(endL,endR);
  const uint32_t nL=endL-pcStartRawL,nR=endR-pcStartRawR;
  const int32_t diff=(int32_t)nL-(int32_t)nR;
  const float meanPulses=0.5f*(nL+nR);
  const float toleranceCm=2.5f/g.linearPulsesPerCm();
  const float toleranceAngleDeg=2.5f*g.anglePerOneOpposedPulseDeg();
  const bool requestedTarget=(strcmp(pcReason,"TARGET")==0);


  const bool moveOk=requestedTarget && !pcTurning && fabsf(errS)<=toleranceCm &&
    fabsf(errT)<=10.0f && abs(diff)<=navMaxDiffPulses;
  const bool turnOk=requestedTarget && pcTurning && fabsf(errT)<=toleranceAngleDeg &&
    fabsf(errS)<=1.5f;
  if(pcTurning)navLastTurnOk=turnOk;
  else navLastMoveOk=moveOk;
  motorsStop();mode=Mode::IDLE;
  pcDutyL=pcDutyR=0.0f;
  SerialBT.printf("[PCTRL %s] %s %s | ds=%.2fcm dth=%.1fdeg | errS=%.2fcm errTh=%.1fdeg | L=%lu R=%lu | aceito=%s | tempo=%lums\r\n",
    (moveOk||turnOk)?"DONE":"ALERTA",pcTurning?"TURN":"MOVE",pcReason,
    ds,dtheta,errS,errT,(unsigned long)nL,(unsigned long)nR,
    (moveOk||turnOk)?"SIM":"NAO",(unsigned long)(millis()-pcStartMs));
  EncoderDiag diagEnd{};snapshotEncoderDiag(diagEnd);
  SerialBT.printf("[PCTRL ENC] rejeitadas L=%lu R=%lu | freio delta L=%lu R=%lu\r\n",
    (unsigned long)(diagEnd.rejectedL-pcDiagStart.rejectedL),
    (unsigned long)(diagEnd.rejectedR-pcDiagStart.rejectedR),
    (unsigned long)(endL-pcBrakeRawL),(unsigned long)(endR-pcBrakeRawR));
  if(startRoutinePending){
    const bool startOk=moveOk && fabsf(meanPulses-startTargetPulses)<=2.5f;
    startPositionEstimated=startOk;
    startLastResult=startOk?"ALVO_ESTIMADO":"FALHOU";
    startRoutinePending=false;
    SerialBT.printf("[START %s] alvo=%d pulsos/roda media=%.1f | trajeto=%.2fcm\r\n",
      startOk?"DONE":"FALHOU",startTargetPulses,meanPulses,ds);
  }
}
void cmdPoseTarget(float cm,float angleDeg,bool turning){
  if(mode!=Mode::IDLE){SerialBT.println(F("[PCTRL] STOP antes de iniciar"));return;}
  if(kDist<=0.0f||kTheta<=0.0f ||!isfinite(cm)||!isfinite(angleDeg)){
    SerialBT.println(F("[PCTRL] geometria ou alvo invalido"));return;
  }
  motorsStop();
  pcTurning=turning;
  pcRequiredDistanceCm=turning?0.0f:cm;
  pcRequestedAngleDeg=turning?angleDeg:0.0f;
  pcTravelSign=turning?(angleDeg<0.0f?-1:+1):(cm<0.0f?-1:+1);
  pcSide=angleDeg<0.0f?'R':'L';
  pcStartPathCm=pcPose.pathCm;pcStartHeadingRad=pcPose.angleRad;
  pcGoalPathCm=pcStartPathCm+(turning?0.0f:cm);


  if(turning) pcPlannedHeadingRad+=PoseControl::rad(angleDeg);
  pcGoalThetaRad=pcPlannedHeadingRad;
  pcTurnHoldL=pcTurnHoldR=false;
  pcRefL=pcRefR=pcMeasuredL=pcMeasuredR=0.0f;
  pcIntL=pcIntR=pcDutyL=pcDutyR=pcLastRefL=pcLastRefR=0.0f;
  for(uint8_t i=0;i<PC_BINS;++i){pcBinsL[i]=pcBinsR[i]=pcBinsTime[i]=0;}
  pcBinIdx=pcBinSize=0;
  readEncoderRaw(pcStartRawL,pcStartRawR);
  pcPrevSampleRawL=pcLastGuardL=pcStartRawL;
  pcPrevSampleRawR=pcLastGuardR=pcStartRawR;
  snapshotEncoderDiag(pcDiagStart);
  pcStartMs=pcLastSampleMs=pcLastLogMs=pcGuardMs=millis();
  pcReason="TARGET";
  mode=Mode::POSE_RUN;
  SerialBT.printf("[PCTRL START] %s | ds*=%.2fcm dth*=%.1fdeg | meta rumo=%.1fdeg | kDist=%.2f kTheta=%.2f | peak=%.0f PPS\r\n",
    turning?"TURN":"MOVE",pcRequiredDistanceCm,pcRequestedAngleDeg,
    PoseControl::deg(pcGoalThetaRad),kDist,kTheta,
    turning?pcGains.maxTurnPps:pcGains.maxCenterPps);
}
void cmdPoseMoveCm(float cm){
  if(!isfinite(cm)||fabsf(cm)<2.0f||fabsf(cm)>36.0f){
    SerialBT.println(F("[PCTRL MOVE] use 2..36 cm (sinal negativo para re)"));return;
  }
  cmdPoseTarget(cm,0.0f,false);
}
void cmdPoseMovePulses(int n){
  if(n<3||n>20||kDist<=0.0f){SerialBT.println(F("[START] STARTPULSES 3..20"));return;}
  cmdPoseTarget((float)n/pcGeometry().linearPulsesPerCm(),0.0f,false);
}
void cmdPoseTurn(char side,float deg){
  side=(char)toupper((unsigned char)side);
  if(side=='D')side='R';
  if(side=='E')side='L';
  if((side!='R'&&side!='L')||!isfinite(deg)||deg<15.0f||deg>180.0f){
    SerialBT.println(F("[PCTRL TURN] use TURN R 90 ou TURN L 90 (15..180)"));return;
  }
  cmdPoseTarget(0.0f,(side=='R'?-deg:+deg),true);
}
float poseWheelDuty(float signedRef,float measuredPps,bool left,float dt){
  if(fabsf(signedRef)<1.0f)return 0.0f;
  const float reference=fabsf(signedRef);
  const bool backward=(signedRef<0.0f);

  const float ffBase=pcTurning
    ? (left ? (backward?turnReverseBaseDutyL:turnBaseDutyL)
            : (backward?turnReverseBaseDutyR:turnBaseDutyR))
    : (backward ? (left?reverseBaseDutyL:reverseBaseDutyR)
                : (left?speedBaseDutyL:speedBaseDutyR));
  const float minD=pcTurning?turnMinDuty:speedMinDuty;
  float ff=ffBase+moveFfDutyPerPps*(reference-(pcTurning?45.0f:60.0f));
  ff=constrain(ff,minD,speedMaxDuty);
  const float err=reference-measuredPps;
  float &I=left?pcIntL:pcIntR;
  const float candidate=constrain(I+speedKi*err*dt,-0.12f,0.12f);
  const float unconstrained=ff+speedKp*err+candidate;
  if((unconstrained>=minD && unconstrained<=speedMaxDuty)||
     (unconstrained>speedMaxDuty && err<0.0f)||
     (unconstrained<minD && err>0.0f)) I=candidate;
  float mag=constrain(ff+speedKp*err+I,minD,speedMaxDuty);
  float &old=left?pcDutyL:pcDutyR;
  const float previous=(old>0.0f)?old:minD;
  mag=constrain(mag,fmaxf(minD,previous-moveMaxDutyDelta),
                fminf(speedMaxDuty,previous+moveMaxDutyDelta));
  old=mag;
  return (backward?-mag:+mag);
}
void poseControllerStep(){
  const uint32_t now=millis();
  if(mode==Mode::POSE_BRAKE){
    if((uint32_t)(now-pcBrakeAtMs)>=(pcTurning?turnBrakeMs:moveBrakeMs))poseFinish();
    return;
  }
  uint32_t rawL,rawR;readEncoderRaw(rawL,rawR);
  const auto g=pcGeometry();
  const float errorS=pcGoalPathCm-pcPose.pathCm;
  const float errorTh=pcGoalThetaRad-pcPose.angleRad;
  const uint32_t guardDt=(uint32_t)(now-pcGuardMs);
  if(guardDt>=10){
    const uint32_t recentL=rawL-pcLastGuardL,recentR=rawR-pcLastGuardR;
    const float limit=2.0f+300.0f*guardDt/1000.0f;
    pcGuardMs=now;pcLastGuardL=rawL;pcLastGuardR=rawR;
    if(recentL>limit||recentR>limit){poseBrakeBegin("ENC_PICO");return;}
  }
  if((uint32_t)(now-pcStartMs)>(pcTurning?pcMaxMsTurn:pcMaxMsMove)){
    poseBrakeBegin("TIMEOUT");return;
  }
  if(pcTurning){

    const float intendedDeltaDeg=PoseControl::deg(pcGoalThetaRad-pcStartHeadingRad);
    const float perWheelTarget=g.turnPulsesPerWheel(intendedDeltaDeg);
    const float perWheelCutoff=fmaxf(2.0f,perWheelTarget-pcTurnLeadPulses);
    const float progressedL=(float)(rawL-pcStartRawL);
    const float progressedR=(float)(rawR-pcStartRawR);
    if(progressedL>=perWheelCutoff && progressedR>=perWheelCutoff){
      poseBrakeBegin("TARGET");return;
    }
    if(fabsf(errorS)>pcMaxCenterErrorCm){poseBrakeBegin("CENTRO_DESVIO");return;}
  }else{
    const float remaining=errorS*pcTravelSign;
    const float leadCm=pcMoveLeadPulses/g.linearPulsesPerCm();
    if(remaining<=leadCm){poseBrakeBegin("TARGET");return;}
    if(fabsf(PoseControl::deg(errorTh))>pcMaxHeadingErrorDeg){
      poseBrakeBegin("RUMO_DESVIO");return;
    }
  }
  const uint32_t dtMs=(uint32_t)(now-pcLastSampleMs);
  if(dtMs<PC_SAMPLE_MS)return;
  const float dt=fmaxf(0.001f,dtMs/1000.0f);
  pcLastSampleMs=now;
  const uint32_t cntL=rawL-pcPrevSampleRawL,cntR=rawR-pcPrevSampleRawR;
  pcPrevSampleRawL=rawL;pcPrevSampleRawR=rawR;
  pcBinsL[pcBinIdx]=cntL;pcBinsR[pcBinIdx]=cntR;pcBinsTime[pcBinIdx]=dtMs;
  pcBinIdx=(pcBinIdx+1)%PC_BINS;
  if(pcBinSize<PC_BINS)pcBinSize++;
  uint32_t sumL=0,sumR=0,sumDt=0;
  for(uint8_t i=0;i<pcBinSize;++i){sumL+=pcBinsL[i];sumR+=pcBinsR[i];sumDt+=pcBinsTime[i];}
  const float ml=sumDt?1000.0f*sumL/sumDt:0.0f;
  const float mr=sumDt?1000.0f*sumR/sumDt:0.0f;
  if(pcBinSize==1){pcMeasuredL=ml;pcMeasuredR=mr;}
  else {pcMeasuredL+=0.45f*(ml-pcMeasuredL);pcMeasuredR+=0.45f*(mr-pcMeasuredR);}
  const int dL=pcTurning?(pcTravelSign<0?+1:-1):pcTravelSign;
  const int dR=pcTurning?-dL:pcTravelSign;
  pcVmeas=0.5f*(dL*pcMeasuredL+dR*pcMeasuredR)/g.linearPulsesPerCm();
  pcWmeas=(dR*pcMeasuredR-dL*pcMeasuredL)/(g.linearPulsesPerCm()*g.effectiveBaseCm());
  const auto refs=PoseControl::compute(g,pcGains,pcPose,
    pcGoalPathCm,pcGoalThetaRad,pcVmeas,pcWmeas,
    dt,pcTurning,pcTravelSign,pcLastRefL,pcLastRefR);
  pcRefL=refs.leftPps;pcRefR=refs.rightPps;
  pcTurnHoldL=pcTurnHoldR=false;
  const uint32_t progressL=rawL-pcStartRawL,progressR=rawR-pcStartRawR;
  float syncDuty=0.0f;
  if(pcTurning){
    const int signL=(pcTravelSign<0)?+1:-1;
    const int signR=-signL;
    const float requestedDeg=PoseControl::deg(pcGoalThetaRad-pcStartHeadingRad);
    const float cutoff=fmaxf(2.0f,g.turnPulsesPerWheel(requestedDeg)-pcTurnLeadPulses);
    const int32_t diff=(int32_t)progressL-(int32_t)progressR;


    pcTurnHoldL=(progressL>=cutoff || diff>=pcTurnHoldDiffPulses);
    pcTurnHoldR=(progressR>=cutoff || diff<=-pcTurnHoldDiffPulses);


    if(!pcTurnHoldL && fabsf(pcRefL)<pcTurnCatchupPps)pcRefL=signL*pcTurnCatchupPps;
    if(!pcTurnHoldR && fabsf(pcRefR)<pcTurnCatchupPps)pcRefR=signR*pcTurnCatchupPps;
    syncDuty=constrain(pcTurnSyncDutyKp*(float)diff,-pcTurnSyncDutyMax,pcTurnSyncDutyMax);
  }

  float uL=pcTurnHoldL?0.0f:poseWheelDuty(pcRefL,pcMeasuredL,true,dt);
  float uR=pcTurnHoldR?0.0f:poseWheelDuty(pcRefR,pcMeasuredR,false,dt);
  if(pcTurning){

    if(!pcTurnHoldL && fabsf(uL)>0.0f)
      uL=copysignf(constrain(fabsf(uL)-syncDuty,turnMinDuty,speedMaxDuty),uL);
    if(!pcTurnHoldR && fabsf(uR)>0.0f)
      uR=copysignf(constrain(fabsf(uR)+syncDuty,turnMinDuty,speedMaxDuty),uR);
  }
  setMotorPWM(uL,uR,false);
  if(pcTurning){

    if(pcTurnHoldL){pwmWrite(IN1,PWM_MAX);pwmWrite(IN2,PWM_MAX);dirL=(pcTravelSign<0)?+1:-1;}
    if(pcTurnHoldR){pwmWrite(IN3,PWM_MAX);pwmWrite(IN4,PWM_MAX);dirR=(pcTravelSign<0)?-1:+1;}
  }
  if(pcLog && (uint32_t)(now-pcLastLogMs)>=100){
    pcLastLogMs=now;
    if(pcTurning){
      SerialBT.printf("[PCTRL] TURN | eS=%.2fcm eT=%.1fdeg | nL/R=%lu/%lu | refL/R=%.1f/%.1f pps | medL/R=%.1f/%.1f | pwmL/R=%.3f/%.3f | sync=%.3f hold=%c%c\r\n",
        refs.linearErrorCm,refs.angleErrorDeg,(unsigned long)progressL,(unsigned long)progressR,
        pcRefL,pcRefR,pcMeasuredL,pcMeasuredR,uL,uR,syncDuty,
        pcTurnHoldL?'L':'-',pcTurnHoldR?'R':'-');
    }else{
      SerialBT.printf("[PCTRL] MOVE | eS=%.2fcm eT=%.1fdeg | refL/R=%.1f/%.1f pps | medL/R=%.1f/%.1f | pwmL/R=%.3f/%.3f\r\n",
        refs.linearErrorCm,refs.angleErrorDeg,pcRefL,pcRefR,pcMeasuredL,pcMeasuredR,uL,uR);
    }
  }
}


void captureBaseline() {
  basePosL = posL;
  basePosR = posR;
}

void cmdMove_cm(float cm) {
  if (cm == 0.0f) return;
  float cmAbs = fabsf(cm);
  float pulses = cmAbs * PULSES_PER_CM * kDist;
  if (pulses < 1.0f) pulses = 1.0f;

  int sign = (cm > 0.0f) ? +1 : -1;
  setDirection(sign, sign);

  captureBaseline();
  targetDistPulses  = pulses * sign;
  targetAnglePulses = 0.0f;

  pidDist.reset();
  pidAngle.reset();
  motionStartMs = millis();
  mode = Mode::MOVING;

  Serial.println(F("[MOVE] cm="));
  Serial.println(cm);
  SerialBT.println(F("[MOVE] cmd recebido"));
}

void cmdCells(int n) {
  if(pcUseNew)cmdPoseMoveCm(n*cell_cm);
  else cmdMoveCascade_cm(n * cell_cm);
}

void cmdTurnSide(char side, float deg) {
  if (deg <= 0.0f) deg = 90.0f;
  char s = (char)toupper((int)side);


  float s_cm   = PI_F * BASE_B_CM * (deg / 360.0f);
  float pulses = s_cm * PULSES_PER_CM * kTheta;
  if (pulses < 1.0f) pulses = 1.0f;

  captureBaseline();
  targetDistPulses = 0.0f;

  if (s == 'L') {

    setDirection(-1, +1);

    targetAnglePulses = -2.0f * pulses;
    SerialBT.println(F("[TURN] L"));
  } else {

    setDirection(+1, -1);
    targetAnglePulses = +2.0f * pulses;
    SerialBT.println(F("[TURN] R"));
  }

  pidDist.reset();
  pidAngle.reset();
  motionStartMs = millis();
  mode = Mode::TURNING;
}


void cmdTest(char side, float duty) {
  motorsStop();
  mode = Mode::IDLE;
  updateOdom();
  captureBaseline();
  duty = constrain(duty, -1.0f, 1.0f);
  testUL = 0.0f;
  testUR = 0.0f;
  char s = (char)toupper((int)side);
  if (s == 'L' || s == 'E') testUL = duty;
  else if (s == 'R' || s == 'D') testUR = duty;
  else {
    SerialBT.println(F("[TEST] lado invalido; use L ou R"));
    return;
  }
  if (fabsf(duty) < 0.01f) return;
  testStartMs = millis();
  mode = Mode::TESTING;
  setMotorPWM(testUL, testUR, true);
  SerialBT.printf("[TEST] %c manter=%.2f por %lu ms | kick=%s power=%.2f ms=%lu\r\n",
    s, duty, (unsigned long)TEST_DURATION_MS,
    kickEnabled ? "ON" : "OFF", kickPower, (unsigned long)kickDurationMs);
}

void cmdAbort() {
  pcPlannedHeadingRad=pcPose.angleRad;
  if (startRoutinePending) {
    startRoutinePending = false;
    startPositionEstimated = false;
    startLastResult = "ABORTADO";
    SerialBT.println(F("[START ABORT] rotina interrompida; inicio nao considerado centralizado"));
  }
  mode = Mode::IDLE;
  targetDistPulses  = 0.0f;
  targetAnglePulses = 0.0f;
  motorsStop();
  speedLeft.targetPps = speedRight.targetPps = 0.0f;
  syncBasePps = 0.0f;
  SerialBT.println(F("[ABORT] movimento cancelado"));
}

void cmdHome() {
  startRoutinePending = false;
  startPositionEstimated = false;
  navPoseTrusted=false;
  startLastResult = "RESET_ODOMETRIA";
  noInterrupts();
  encRawL = encRawR = 0;
  encPrevRawL = encPrevRawR = 0;
  interrupts();

  posL = posR = 0;
  basePosL = basePosR = 0;
  targetDistPulses  = 0.0f;
  targetAnglePulses = 0.0f;
  mode = Mode::IDLE;
  motorsStop();
  speedLeft.targetPps = speedRight.targetPps = 0.0f;
  syncBasePps = 0.0f;
  syncErrorPulses = 0;
  resetSpeedMeasurement();
  poseResetReference();
  SerialBT.println(F("[HOME] odometria zerada"));
}


int status = 0;
void controlStep() {
  updateOdom();
  poseTrackUpdate();
  if(mode==Mode::POSE_RUN || mode==Mode::POSE_BRAKE) {poseControllerStep();return;}
  if (mode == Mode::SPEED || mode == Mode::SYNC) {
    speedControlStep();
    return;
  }
  if (mode == Mode::MOVE_PI || mode == Mode::MOVE_BRAKE) {
    moveCascadeStep();
    return;
  }
  if (mode == Mode::TURN_PI || mode == Mode::TURN_BRAKE) {
    turnCascadeStep();
    return;
  }


  float dL = float(posL - basePosL);
  float dR = float(posR - basePosR);


  float distP  = 0.5f * (dL + dR);
  float angleP = dL - dR;

  if (mode == Mode::TESTING) {
    if (millis() - testStartMs >= TEST_DURATION_MS) {
      motorsStop();
      mode = Mode::IDLE;
      SerialBT.printf("[TEST DONE] dL=%.0f dR=%.0f pulsos assinados\r\n", dL, dR);
      Serial.printf("[TEST DONE] dL=%.0f dR=%.0f\n", dL, dR);
    } else {


      setMotorPWM(testUL, testUR, true);
    }
    return;
  }

  if (mode == Mode::IDLE) {
    pidDist.reset();
    pidAngle.reset();
    motorsStop();
    return;
  }

  if (millis() - motionStartMs >= MAX_MOTION_MS) {
    motorsStop();
    mode = Mode::IDLE;
    SerialBT.println(F("[TIMEOUT] movimento nao concluiu; motores parados"));
    Serial.println(F("[TIMEOUT] movimento nao concluiu; motores parados"));
    return;
  }


  float e_dist  = targetDistPulses  - distP;
  float e_angle = targetAnglePulses - angleP;


  if (fabsf(e_dist) <= DIST_EPS_PULSES &&
      fabsf(e_angle) <= ANGLE_EPS_PULSES) {
    Mode finished = mode;
    motorsStop();
    mode = Mode::IDLE;
    SerialBT.println(finished == Mode::MOVING ? F("[DONE] MOVE concluido") : F("[DONE] TURN concluido"));
    return;
  }


  float u_dist  = pidDist.step(e_dist, Ts_s);
  float u_angle = pidAngle.step(e_angle, Ts_s);


  if (mode == Mode::MOVING) {
    u_dist = constrain(u_dist, -0.65f, 0.65f);
    u_angle = constrain(u_angle, -0.30f, 0.30f);
  }
  lastUDist = u_dist;
  lastUAngle = u_angle;


  float uL = u_dist + u_angle;
  float uR = u_dist - u_angle;


  float peak = fmaxf(1.0f, fmaxf(fabsf(uL), fabsf(uR)));
  uL /= peak;
  uR /= peak;

  setMotorPWM(uL, uR, kickPidEnabled);
  status  = status + 1;
  if (status == 15){
  printStatusSerial();
  status = 0;
  }

}


const char *modeName() {
  switch (mode) {
    case Mode::IDLE: return "IDLE";
    case Mode::MOVING: return "MOVING";
    case Mode::TURNING: return "TURNING";
    case Mode::TESTING: return "TESTING";
    case Mode::SPEED: return "SPEED";
    case Mode::SYNC: return "SYNC";
    case Mode::MOVE_PI: return "MOVE_PI";
    case Mode::MOVE_BRAKE: return "MOVE_BRAKE";
    case Mode::TURN_PI: return "TURN_PI";
    case Mode::TURN_BRAKE: return "TURN_BRAKE";
    case Mode::POSE_RUN: return "POSE_RUN";
    case Mode::POSE_BRAKE: return "POSE_BRAKE";
  }
  return "?";
}

void printStatus() {
  float dL = float(posL - basePosL);
  float dR = float(posR - basePosR);
  float distP  = 0.5f * (dL + dR);
  float angleP = dL - dR;

  SerialBT.printf("mode=%s | dist=%.2f target=%.2f | angle=%.2f target=%.2f\r\n",
    modeName(),
    distP, targetDistPulses, angleP, targetAnglePulses);

  SerialBT.printf("dL=%.0f dR=%.0f | eDist=%.2f eAngle=%.2f | rawL=%lu rawR=%lu\r\n",
    dL, dR, targetDistPulses - distP, targetAnglePulses - angleP,
    (unsigned long)encRawL, (unsigned long)encRawR);

  SerialBT.printf("PID Dist: Kp=%.4f Ki=%.4f Kd=%.4f\r\n", pidDist.Kp, pidDist.Ki, pidDist.Kd);
  SerialBT.printf("PID Angle: Kp=%.4f Ki=%.4f Kd=%.4f\r\n", pidAngle.Kp, pidAngle.Ki, pidAngle.Kd);
  SerialBT.printf("PWMODE=%s | KICK=%s POWER=%.2f MS=%lu KICKPID=%s\r\n",
    pwmDecayName(), kickEnabled ? "ON" : "OFF", kickPower,
    (unsigned long)kickDurationMs, kickPidEnabled ? "ON" : "OFF");
  SerialBT.printf("PWM solicit.=L %.2f R %.2f | aplicado=L %.2f R %.2f | kickAtivo=L %d R %d\r\n",
    lastDutyL, lastDutyR, lastAppliedL, lastAppliedR, kickL.active, kickR.active);
  SerialBT.printf("Deadband: DBL=%.2f DBR=%.2f | dutyL=%.2f dutyR=%.2f\r\n",
    minDutyL, minDutyR, lastDutyL, lastDutyR);
  SerialBT.printf("Comando PD: uDist=%.3f uAngle=%.3f\r\n", lastUDist, lastUAngle);
  SerialBT.printf("CELL=%.2fcm KDIST=%.3f KTHETA=%.3f\r\n", cell_cm, kDist, kTheta);
  SerialBT.printf("[PCTRL POSE] rumo=%.1f deg meta=%.1f deg centro=%.2f cm controle=%s\r\n",
    PoseControl::deg(pcPose.angleRad), PoseControl::deg(pcPlannedHeadingRad),pcPose.pathCm,pcUseNew?"NEW":"OLD");
  if (mode == Mode::SPEED || mode == Mode::SYNC) {
    printSpeedStatus();
    if (mode == Mode::SYNC) printSyncStatus();
  }
  if (mode == Mode::MOVE_PI || mode == Mode::MOVE_BRAKE) {
    SerialBT.printf("[MOVE STATUS] alvo=%.1f pulsos | L=%lu R=%lu | PPSref=%.1f med=%.1f/%.1f | PWM=%.3f/%.3f\r\n",
      moveTargetPulses, (unsigned long)moveL, (unsigned long)moveR, moveRefPps,
      moveMeasuredL, moveMeasuredR, moveOutL, moveOutR);
  }
}

void printStatusSerial() {
  float dL = float(posL - basePosL);
  float dR = float(posR - basePosR);
  float distP  = 0.5f * (dL + dR);
  float angleP = dL - dR;

  Serial.printf("mode=%s | dist=%.2f target=%.2f | angle=%.2f target=%.2f\r\n",
    modeName(),
    distP, targetDistPulses, angleP, targetAnglePulses);

  Serial.printf("dL=%.0f dR=%.0f | eDist=%.2f eAngle=%.2f | rawL=%lu rawR=%lu\r\n",
    dL, dR, targetDistPulses - distP, targetAnglePulses - angleP,
    (unsigned long)encRawL, (unsigned long)encRawR);

  Serial.printf("PID Dist: Kp=%.4f Ki=%.4f Kd=%.4f\r\n", pidDist.Kp, pidDist.Ki, pidDist.Kd);
  Serial.printf("PID Angle: Kp=%.4f Ki=%.4f Kd=%.4f\r\n", pidAngle.Kp, pidAngle.Ki, pidAngle.Kd);
  Serial.printf("PWMODE=%s | KICK=%s POWER=%.2f MS=%lu KICKPID=%s\r\n",
    pwmDecayName(), kickEnabled ? "ON" : "OFF", kickPower,
    (unsigned long)kickDurationMs, kickPidEnabled ? "ON" : "OFF");
  Serial.printf("PWM solicitado=L %.2f R %.2f | aplicado=L %.2f R %.2f | kickAtivo=L %d R %d\r\n",
    lastDutyL, lastDutyR, lastAppliedL, lastAppliedR, kickL.active, kickR.active);
  Serial.printf("Deadband: DBL=%.2f DBR=%.2f | dutyL=%.2f dutyR=%.2f\r\n",
    minDutyL, minDutyR, lastDutyL, lastDutyR);
  Serial.printf("Comando PD: uDist=%.3f uAngle=%.3f\r\n", lastUDist, lastUAngle);
  Serial.printf("CELL=%.2fcm KDIST=%.3f KTHETA=%.3f\r\n", cell_cm, kDist, kTheta);
}

void printHelp() {
  SerialBT.println(F("\n=== Micromouse DRV8833 PD Dist+Angle (Bluetooth) ==="));
  SerialBT.println(F("CONTROLE NOVO: CTRL NEW (padrao) / CTRL OLD (fallback)"));
  SerialBT.println(F("  PCFG / PSTATUS / POSEZERO (apos reposicionar) / PLOG ON-OFF"));
  SerialBT.println(F("  PKS 3 / PKT 3.2   (ganhos externos de distancia e rumo)"));
  SerialBT.println(F("  PKV 0 / PKW 0     (amortecimento externo opcional)"));
  SerialBT.println(F("  PVMAX 60 / PWMAX 22  (limites de velocidade em PPS)"));
  SerialBT.println(F("  PTSYNC 0.015 / PTGATE 4 / PTCATCH 10 (equilibrio do TURN NEW)"));
  SerialBT.println(F("  PMLEAD 1 / PTLEAD 1.25 (inicio antecipado de freio)"));
  SerialBT.println(F("  MOVEOLD 18 / TURNOLD R 90 (controlador anterior)"));
  SerialBT.println(F("Básico:"));
  SerialBT.println(F("  HELP"));
  SerialBT.println(F("  NAVHELP5 / IRADC / IRARM / NAVSTEP / NAVRUN / NAVSTOP  (demo fisica 5x5)"));
  SerialBT.println(F("  NAVHELP / MAZE / WALL / NEXT / SIMSTEP / MAP / FLOOD (simulacao)"));
  SerialBT.println(F("  STARTINFO / STARTPULSES 4 / NAVSTEP (primeiro MOVE inclui offset; STARTMOVE opcional)"));
  SerialBT.println(F("  ROBOT / AXLEREAR 3.5 / DEADEND / RECALCHECK (geometria medida)"));
  SerialBT.println(F("  STATUS     (inclui rawL e rawR dos encoders)"));
  SerialBT.println(F("  STOP / ABORT"));
  SerialBT.println(F("  HOME"));
  SerialBT.println(F(""));
  SerialBT.println(F("Movimento:"));
  SerialBT.println(F("  MOVE <cm>           (novo: distancia+perfil+PI+sync, ex: MOVE 18)"));
  SerialBT.println(F("  MOVEPD <cm>         (controlador PD antigo, apenas comparacao)"));
  SerialBT.println(F("  MPEAK 60 / MMIN 35 (PPS do perfil de MOVE)"));
  SerialBT.println(F("  MACC 350 / MDEC 350 (rampa em PPS/s)"));
  SerialBT.println(F("  MFF 0.002          (feedforward duty por PPS)"));
  SerialBT.println(F("  MSTOPLEAD 1.0      (antecipacao de parada, pulsos)"));
  SerialBT.println(F("  MBRAKEMS 80        (freio eletrico ao fim do MOVE, ms)"));
  SerialBT.println(F("  MSTART 0.54        (piso inicial de PWM)"));
  SerialBT.println(F("  MSTARTMS 80        (duracao do piso inicial, ms)"));
  SerialBT.println(F("  MTIME 4000         (timeout do MOVE, ms)"));
  SerialBT.println(F("  MSTEP 0.04         (limite de alteracao PWM por 50ms)"));
  SerialBT.println(F("  MLOG ON/OFF        (logs detalhados de MOVE)"));
  SerialBT.println(F("  MERRMAX 6          (aborta se L-R ultrapassar 6 pulsos)"));
  SerialBT.println(F("  MTOL 2             (tolerancia de diferenca para TARGET)"));
  SerialBT.println(F("  ENCSTAT            (bordas brutas / aceitas / rejeitadas)"));
  SerialBT.println(F("  ENCGLITCH 2000     (intervalo minimo entre bordas aceitas, us; 0=OFF)"));
  SerialBT.println(F("  IRADC              (media / minimo / maximo dos quatro YL-73)"));
  SerialBT.println(F("  IRLOG ON/OFF       (IRADC a cada 500ms, apenas parado)"));
  SerialBT.println(F("  CELL <n>            (ex: CELL 1)"));
  SerialBT.println(F("  TURN L 90 / TURN R 90  (novo giro com controle+freio+logs)"));
  SerialBT.println(F("  TURNPD L 90        (giro com PD legado, apenas comparacao)"));
  SerialBT.println(F("  TBASEL <valor> / TBASER <valor> (bases girando; tambem reinicia REV)"));
  SerialBT.println(F("  TLREV <valor> / TRREV <valor> (PWM de roda em RE no giro, ajuste independente)"));
  SerialBT.println(F("  TPEAK 45 / TMIN 25 (PPS do giro)"));
  SerialBT.println(F("  TDMIN <valor> / TSTART <valor> (pisos PWM so do TURN)"));
  SerialBT.println(F("  TSTOPLEAD 1.0 / TBRAKEMS 80 (pulsos / ms)"));
  SerialBT.println(F("  TERRMAX 6 / TTOL 2 (seguranca e tolerancia)"));
  SerialBT.println(F("  TLOG ON/OFF        (logs de TURN via Bluetooth)"));
  SerialBT.println(F("  TEST L <duty>      (uma roda, 1000 ms; ex: TEST L 0.40)"));
  SerialBT.println(F("  TEST R <duty>      (duty negativo = re)"));
  SerialBT.println(F("  PWMODE FAST        (PWM + roda livre na fase OFF)"));
  SerialBT.println(F("  PWMODE SLOW        (PWM + freio na fase OFF)"));
  SerialBT.println(F("  KICK ON / OFF      (impulso de partida nos TESTs)"));
  SerialBT.println(F("  KPOWER <0..1>      (duty inicial; ex: KPOWER 0.80)"));
  SerialBT.println(F("  KMS <0..400>       (duracao inicial em ms; ex: KMS 100)"));
  SerialBT.println(F("  KICKPID ON / OFF  (kick somente no MOVEPD/TURNPD antigo)"));
  SerialBT.println(F(""));
  SerialBT.println(F("PI de velocidade - teste temporizado, rodas suspensas:"));
  SerialBT.println(F("  SPEED 15          (ambas rodas a 15 pulsos/s)"));
  SerialBT.println(F("  SPEED L 15        (so esquerda; direita para)"));
  SerialBT.println(F("  SPEED R -15       (so direita em re; esquerda para)"));
  SerialBT.println(F("  SYNC 60           (ambas +60 PPS; sincroniza pulsos acumulados)"));
  SerialBT.println(F("  SYNC -60          (ambas em re; sincroniza pulsos acumulados)"));
  SerialBT.println(F("  SYNCKP 0.7        (PPS de correcao por pulso de diferenca)"));
  SerialBT.println(F("  SYNCMAX 12        (limite da correcao em PPS por roda)"));
  SerialBT.println(F("  SYNCMODE REF      (corrige referencias de PPS; modo anterior)"));
  SerialBT.println(F("  SYNCMODE PWM      (corrige diretamente o PWM final; novo)"));
  SerialBT.println(F("  SYNCDKP <valor>    (duty por pulso de diferenca; modo PWM)"));
  SerialBT.println(F("  SYNCDMAX 0.08     (limite da correcao em duty por roda)"));
  SerialBT.println(F("  VPK 0.002         (ganho P velocidade)"));
  SerialBT.println(F("  VKI 0             (ganho I velocidade; inicialmente desativado)"));
  SerialBT.println(F("  VBASE 0.50        (define base das duas rodas)"));
  SerialBT.println(F("  VBASEL 0.55       (base so da esquerda)"));
  SerialBT.println(F("  VBASER <valor>       (base so da direita)"));
  SerialBT.println(F("  VMIN 0.40         (piso de duty durante teste)"));
  SerialBT.println(F("  VMAX 0.80         (limite de duty durante teste)"));
  SerialBT.println(F("  VTIME 12000       (duracao SPEED/SYNC em ms: 3000..20000)"));
  SerialBT.println(F(""));
  SerialBT.println(F("Ganhos (PD):"));
  SerialBT.println(F("  KPD <v>             (Kp distancia)"));
  SerialBT.println(F("  KDD <v>             (Kd distancia)"));
  SerialBT.println(F("  KPA <v>             (Kp angulo)"));
  SerialBT.println(F("  KDA <v>             (Kd angulo)"));
  SerialBT.println(F("  KID <v> | KIA <v>   (Ki se quiser PID)"));
  SerialBT.println(F(""));
  SerialBT.println(F("Outros:"));
  SerialBT.println(F("  DBL <0..1>          (deadband esquerda)"));
  SerialBT.println(F("  DBR <0..1>          (deadband direita)"));
  SerialBT.println(F("  CELLSET <cm>"));
  SerialBT.println(F("  KDIST <fator>"));
  SerialBT.println(F("  KTHETA <fator>"));
}

bool readLineFrom(Stream &port, String &pending, String &line) {
  int processed = 0;
  while (port.available() && processed++ < 64) {
    char ch = (char)port.read();
    if (ch == '\r') continue;
    if (ch == '\n') {
      line = pending;
      pending = "";
      return true;
    }
    if (pending.length() < 80) pending += ch;
    else pending = "";
  }
  return false;
}

bool readLineFromAny(String &line, bool &fromBT) {
  static String pendingBT, pendingUSB;
  if (readLineFrom(SerialBT, pendingBT, line)) {
    fromBT = true;
    return true;
  }
  if (readLineFrom(Serial, pendingUSB, line)) {
    fromBT = false;
    return true;
  }
  return false;
}

bool parseCmd(String &c1, String &c2, String &c3) {
  String line;
  bool fromBT = true;
  if (!readLineFromAny(line, fromBT)) return false;

  line.trim();
  if (!line.length()) return false;

  int s1 = line.indexOf(' ');
  if (s1 < 0) {
    c1 = line; c1.toUpperCase();
    c2 = ""; c3 = "";
    return true;
  }
  c1 = line.substring(0, s1);
  c1.toUpperCase();
  String rest = line.substring(s1 + 1);
  rest.trim();
  int s2 = rest.indexOf(' ');
  if (s2 < 0) {
    c2 = rest;
    c3 = "";
    return true;
  }
  c2 = rest.substring(0, s2); c2.trim();
  c3 = rest.substring(s2 + 1); c3.trim();
  return true;
}

MazeNav nav;

uint8_t navStartSideMode = 0;
bool navStartSideResolved = false;
uint8_t navStartSideChosen = 0;

const char* navStartSideName(uint8_t side) {
  return side==1 ? "LEFT" : side==2 ? "RIGHT" : "AUTO";
}
void navResetStartSide() {
  navStartSideMode=0;
  navStartSideResolved=false;
  navStartSideChosen=0;
}
void navResolveStartSide(uint8_t side) {
  if (navStartSideResolved || (side != 1 && side != 2)) return;
  if (side == 2) nav.mirrorHorizontal();
  navStartSideResolved = true;
  navStartSideChosen = side;
  SerialBT.printf("[NAV ORIGEM] parede externa=%s | pos=(%u,%u) %c | meta 2x2 inicia em (%u,%u)\r\n",
    side==1?"ESQUERDA":"DIREITA", (unsigned)nav.x(), (unsigned)nav.y(),
    MazeNav::headingChar(nav.heading()), (unsigned)nav.goalX(), (unsigned)nav.goalY());
}

void navPrintStatus() {
  const MazeNav::Cell &c = nav.cell(nav.x(), nav.y());
  SerialBT.printf("[NAV] mapa=%ux%u | pos=(%u,%u) rumo=%c | custo=%u | objetivo=%s\r\n",
    (unsigned)nav.size(), (unsigned)nav.size(), (unsigned)nav.x(), (unsigned)nav.y(),
    MazeNav::headingChar(nav.heading()), (unsigned)c.flood,
    nav.centerGoal() ? "CENTRO" : (nav.blockGoal() ? "BLOCO_2X2" : "UNICO"));
  if (nav.blockGoal()) SerialBT.printf("[NAV] objetivo=bloco 2x2 de (%u,%u) ate (%u,%u)\r\n",
    (unsigned)nav.goalX(),(unsigned)nav.goalY(),(unsigned)(nav.goalX()+1),(unsigned)(nav.goalY()+1));
  else if (!nav.centerGoal()) SerialBT.printf("[NAV] objetivo=(%u,%u)\r\n", (unsigned)nav.goalX(), (unsigned)nav.goalY());
  SerialBT.println(F("[NAV] 0,0=canto sudoeste; Norte=+Y; L/F/R relativos ao rumo"));
  SerialBT.printf("[NAV ORIGEM] modo=%s | %s\r\n", navStartSideName(navStartSideMode),
    navStartSideResolved ? (navStartSideChosen==1?"borda esquerda confirmada":"borda direita confirmada"):
    "ainda nao definida; coordenadas provisorias, somente reta ate descobrir");
}

void navPrintNext() {
  const MazeNav::Decision d=nav.next();
  if (d.atGoal) {
    SerialBT.println(F("[NAV GOAL] Robô virtual esta no objetivo. Nenhum movimento necessario."));
    return;
  }
  if (!d.valid) {
    SerialBT.println(F("[NAV SEM_CAMINHO] Nenhuma direcao com custo decrescente; revise paredes/objetivo."));
    return;
  }
  const char *rel = d.relative=='F' ? "FRENTE" : d.relative=='L' ? "ESQUERDA" :
                     d.relative=='R' ? "DIREITA" : "MEIA_VOLTA";
  SerialBT.printf("[NAV NEXT] %s (%c), rumo absoluto %c | (%u,%u)->(%u,%u) | flood=%u->%u | passagem=%s\r\n",
    rel, d.relative, MazeNav::headingChar(d.direction), (unsigned)nav.x(), (unsigned)nav.y(),
    (unsigned)d.nextX, (unsigned)d.nextY, (unsigned)d.costNow, (unsigned)d.costNext,
    d.knownOpen ? "confirmada" : "DESCONHECIDA (hipotese)");
  SerialBT.println(F("[NAV SAFE] NEXT nao liga os motores."));
}

void navPrintMap() {


  SerialBT.println(F("[MAP] ^ > v < = robô; G=objetivo; .=visitado; ?=aresta desconhecida"));
  for (int y=(int)nav.size()-1;y>=0;--y) {
    String upper, middle;
    upper.reserve((unsigned)nav.size()*4+2);
    middle.reserve((unsigned)nav.size()*4+2);
    for (uint8_t x=0;x<nav.size();++x) {
      const MazeNav::Cell &c=nav.cell(x, (uint8_t)y);
      const uint8_t north=(uint8_t)(1U << MazeNav::N);
      const uint8_t west =(uint8_t)(1U << MazeNav::W);
      upper += '+';
      upper += !(c.known & north) ? "???" : (c.walls & north) ? "---" : "   ";
      middle += !(c.known & west) ? '?' : (c.walls & west) ? '|' : ' ';
      char symbol=' ';
      if (nav.x()==x && nav.y()==y) symbol=MazeNav::arrow(nav.heading());
      else if (nav.isGoal(x,(uint8_t)y)) symbol='G';
      else if (c.visited) symbol='.';
      middle += ' '; middle += symbol; middle += ' ';
    }
    upper += '+';
    const MazeNav::Cell &eastCell=nav.cell((uint8_t)(nav.size()-1),(uint8_t)y);
    const uint8_t east=(uint8_t)(1U << MazeNav::E);
    middle += !(eastCell.known & east) ? '?' : (eastCell.walls & east) ? '|' : ' ';
    SerialBT.println(upper);
    SerialBT.println(middle);
  }
  String bottom;
  bottom.reserve((unsigned)nav.size()*4+2);
  for (uint8_t x=0;x<nav.size();++x) {
    const MazeNav::Cell &c=nav.cell(x,0);
    const uint8_t south=(uint8_t)(1U << MazeNav::S);
    bottom+='+';
    bottom+=!(c.known & south) ? "???" : (c.walls & south) ? "---" : "   ";
  }
  bottom+='+';
  SerialBT.println(bottom);
}

void navPrintFlood() {
  SerialBT.println(F("[FLOOD] mapa de custos (y decrescente; x cresce para direita). -- = inacessivel"));
  for (int y=(int)nav.size()-1;y>=0;--y) {
    String line;
    line.reserve((unsigned)nav.size()*4+8);
    line += "y="; line += String(y); line += ' ';
    for (uint8_t x=0;x<nav.size();++x) {
      const uint16_t cost=nav.cell(x,(uint8_t)y).flood;
      char piece[8];
      if (cost==MazeNav::INF) snprintf(piece,sizeof(piece)," -- ");
      else snprintf(piece,sizeof(piece),"%3u ",(unsigned)cost);
      line+=piece;
    }
    SerialBT.println(line);
  }
}

void navPrintHelp() {
  SerialBT.println(F("\n=== MAPA + FLOOD FILL (simulacao, sem mover motores) ==="));
  SerialBT.println(F("  MAZE SIZE 4       (reinicia mapa 4x4, disponivel 2..16; padrao 16x16)"));
  SerialBT.println(F("  MAZE RESET        (reinicia mapa, origem AUTO, meta padrao)"));
  SerialBT.println(F("  MAZE STATUS       (estado virtual)"));
  SerialBT.println(F("  GOAL 2 2          (meta em uma celula especifica)"));
  SerialBT.println(F("  GOAL CENTER       (volta ao objetivo central)"));
  SerialBT.println(F("  POSE 0 0 N        (define posicao/rumo VIRTUAIS)"));
  SerialBT.println(F("  STARTSIDE AUTO|LEFT|RIGHT (lado exterior relativo ao inicio; AUTO default)"));
  SerialBT.println(F("  WALL 1 0 1        (esq=parede, frente=livre, dir=parede)"));
  SerialBT.println(F("  WALL L=1 F=0 R=1  (mesma observacao)"));
  SerialBT.println(F("  NEXT              (decide proxima direcao pelo Flood Fill)"));
  SerialBT.println(F("  SIMSTEP           (aplica NEXT a pose VIRTUAL; nao aciona motores)"));
  SerialBT.println(F("  ROBOT             (chassi 13x13, frente arredondada, folgas NOMINAIS)"));
  SerialBT.println(F("  AXLEREAR 6.5      (medida do eixo a traseira, cm; hipotese inicial)"));
  SerialBT.println(F("  STARTPULSES 4     (alvo em pulsos/roda da partida, 3..20)"));
  SerialBT.println(F("  STARTINFO         (estado e sugestao geometrica de partida)"));
  SerialBT.println(F("  STARTMOVE         (OPCIONAL: partida curta antiga; nao necessario com NAVSTEP)"));
  SerialBT.println(F("  STARTRESET        (libera repetir; reposicione fisicamente antes!)"));
  SerialBT.println(F("  DEADEND           (detecta 3 paredes conhecidas L/F/R, sem mover)"));
  SerialBT.println(F("  RECALPULSES 4     (limite para FUTURA rotina traseira; nao executa)"));
  SerialBT.println(F("  RECALCHECK        (recalibracao fisica desabilitada sem contato seguro)"));
  SerialBT.println(F("  MAP               (desenha mapa; ? = parede desconhecida)"));
  SerialBT.println(F("  FLOOD             (matriz de custos ate o objetivo)"));
  SerialBT.println(F("  NAVHELP           (esta ajuda)"));
  SerialBT.println(F("NAVSTEP inicial integra STARTPULSES + 1 celula no PRIMEIRO MOVE F; STARTMOVE isolado e opcional."));
  SerialBT.println(F("RECALCHECK nao encosta na parede; meia-volta em beco fechado ainda NAO liberada."));
  SerialBT.println(F("Paredes sao espelhadas entre celulas e bordas externas sao fixas."));
  SerialBT.println(F("Desconhecido e considerado LIVRE para planejamento, mas nunca confirmado automaticamente."));
}


void printRobotGeometry() {
  const float nominalSideClearance = (cell_cm - ROBOT_WIDTH_CM) * 0.5f;


  const float centerAdvance = cell_cm * 0.5f - ROBOT_LENGTH_CM * 0.5f;
  const float axleToCenter = ROBOT_LENGTH_CM * 0.5f - axleToRearCm;
  const float suggestedPulses = centerAdvance * PULSES_PER_CM * kDist;
  SerialBT.printf("[ROBOT] chassi=%.1f x %.1f cm; frente=%s | celula=%.1f cm\r\n",
    ROBOT_WIDTH_CM, ROBOT_LENGTH_CM, ROBOT_FRONT_ROUNDED ? "ARREDONDADA" : "RETA", cell_cm);
  SerialBT.printf("[ROBOT] folga lateral NOMINAL=%.2f cm/lado (desconsidera espessura das paredes)\r\n",
    nominalSideClearance);
  SerialBT.printf("[ROBOT] eixo->traseira=%.2f cm | eixo->centro geometrico=%.2f cm\r\n", axleToRearCm, axleToCenter);
  SerialBT.printf("[ROBOT] se traseira encostada: avancar centro GEOMETRICO ate centro da celula=%.2f cm (~%.1f pulsos)\r\n",
    centerAdvance, suggestedPulses);
  SerialBT.println(F("[ROBOT] Geometria nominal NAO garante espaco para girar em beco fechado."));
}

void printStartStatus() {
  SerialBT.printf("[START CFG] pulsos=%d | inicio_estimado=%s | ultimo=%s | pos_virtual=(%u,%u) %c\r\n",
    startTargetPulses, startPositionEstimated ? "SIM" : "NAO", startLastResult,
    (unsigned)nav.x(), (unsigned)nav.y(), MazeNav::headingChar(nav.heading()));
  SerialBT.println(F("[START] Partida: traseira junto a parede de fundo, rumo N; NAVSTEP incorpora o ajuste ao primeiro MOVE F."));
  SerialBT.println(F("[START] Nenhuma pose real e medida; se errar, reposicione manualmente e use STARTRESET."));
  printRobotGeometry();
}

bool navIsKnownDeadEnd() {
  const MazeNav::Cell &c = nav.cell(nav.x(), nav.y());
  for (int rel=-1; rel<=1; ++rel) {
    const uint8_t d=(uint8_t)((nav.heading()+4+rel)&3);
    const uint8_t bit=(uint8_t)(1U<<d);
    if (!(c.known & bit) || !(c.walls & bit)) return false;
  }
  return true;
}

void printDeadEndStatus() {
  const bool closed=navIsKnownDeadEnd();
  SerialBT.printf("[RECAL] beco sem saida (paredes L/F/R CONFIRMADAS)=%s | limite futuro=%d pulsos\r\n",
    closed ? "SIM" : "NAO", deadEndApproachMaxPulses);
  SerialBT.println(F("[RECAL SAFE] NAO recua, NAO encosta na parede e NAO redefine odometria. Falta validar folga para giro e contato."));
}

bool navHandleCommand(const String &C1,const String &C2,const String &C3) {
  if (C1!="MAZE" && C1!="NAVHELP" && C1!="NAVSTATUS" && C1!="MAP" && C1!="FLOOD" &&
      C1!="GOAL" && C1!="POSE" && C1!="WALL" && C1!="NEXT" && C1!="SIMSTEP" &&
      C1!="ROBOT" && C1!="AXLEREAR" && C1!="STARTPULSES" && C1!="STARTINFO" &&
      C1!="STARTRESET" && C1!="STARTMOVE" && C1!="DEADEND" &&
      C1!="RECALPULSES" && C1!="RECALCHECK") return false;
  if (mode!=Mode::IDLE) {
    SerialBT.println(F("[NAV] Pare o robo com STOP antes de usar comandos de mapa"));
    return true;
  }
  String c2=C2, c3=C3;
  c2.toUpperCase(); c3.toUpperCase();
  if (C1=="NAVHELP" || (C1=="MAZE" && (c2=="HELP" || c2==""))) {
    navPrintHelp(); return true;
  }
  if (C1=="ROBOT") { printRobotGeometry(); return true; }
  if (C1=="AXLEREAR") {
    const float value=c2.toFloat();
    if (c2.length()==0 || !isfinite(value) || value<1.0f || value>ROBOT_LENGTH_CM) {
      SerialBT.println(F("[ROBOT ERRO] AXLEREAR em cm: 1.0 ate 13.0"));
    } else {
      axleToRearCm=value;
      printRobotGeometry();
    }
    return true;
  }
  if (C1=="STARTPULSES") {
    const int n=c2.toInt();
    if (c2.length()==0 || n<3 || n>20) {
      SerialBT.println(F("[START ERRO] STARTPULSES 3..20 (pulsos/roda). Requer calibracao manual."));
    } else {
      startTargetPulses=n;
      printStartStatus();
    }
    return true;
  }
  if (C1=="STARTINFO") { printStartStatus(); return true; }
  if (C1=="STARTRESET") {
    startPositionEstimated=false;
    startLastResult="RESET_MANUAL";
    SerialBT.println(F("[START RESET] estado zerado, SEM movimento. Reposicione fisicamente na parede antes de tentar novamente."));
    return true;
  }
  if (C1=="STARTMOVE") {
    if(!navPoseTrusted) {
      SerialBT.println(F("[START BLOQUEADO] Pose virtual diferente da real; use MAZE RESET e reposicione."));
      return true;
    }
    if (startPositionEstimated) {
      SerialBT.println(F("[START BLOQUEADO] ja executou. STARTRESET e reposicionamento manual para repetir."));
      return true;
    }
    if (startTargetPulses==0) {
      SerialBT.println(F("[START BLOQUEADO] Configure STARTPULSES 3..20 antes de executar."));
      return true;
    }
    if ((nav.x()!=0 && nav.x()!=nav.size()-1) || nav.y()!=0 || nav.heading()!=MazeNav::N) {
      SerialBT.println(F("[START BLOQUEADO] inicio deve ser canto inferior esquerdo OU direito apontado para N."));
      return true;
    }
    if (kDist<=0.0f || !isfinite(kDist)) {
      SerialBT.println(F("[START BLOQUEADO] KDIST invalido"));
      return true;
    }
    startRoutinePending=true;
    startPositionEstimated=false;
    startLastResult="EM_ANDAMENTO";
    SerialBT.printf("[START MOVE] mover %d pulsos/roda para frente; mantenha area livre; STOP aborta\r\n",startTargetPulses);
    if(pcUseNew)cmdPoseMovePulses(startTargetPulses);
    else cmdMoveCascadePulses(startTargetPulses);
    return true;
  }
  if (C1=="RECALPULSES") {
    const int n=c2.toInt();
    if (c2.length()==0 || n<0 || n>12) {
      SerialBT.println(F("[RECAL ERRO] RECALPULSES 0..12; apenas configuracao FUTURA, nao executa motores"));
    } else {
      deadEndApproachMaxPulses=n;
      printDeadEndStatus();
    }
    return true;
  }
  if (C1=="DEADEND" || C1=="RECALCHECK") { printDeadEndStatus(); return true; }
  if (C1=="MAZE") {
    if (c2=="RESET") {
      nav.reset(nav.size());
      poseResetReference();
      navResetStartSide();
      navPoseTrusted=true;
      startPositionEstimated=false;
      startLastResult="MAPA_REINICIADO";
      SerialBT.println(F("[NAV] Mapa reiniciado; configuracoes MOVE/TURN preservadas"));
      navPrintStatus();
    } else if (c2=="SIZE") {
      const int n=c3.toInt();
      if (n<2 || n>16) SerialBT.println(F("[NAV ERRO] Tamanho valido: 2..16"));
      else { nav.reset((uint8_t)n); poseResetReference(); navResetStartSide(); navPoseTrusted=true; startPositionEstimated=false; startLastResult="MAPA_REINICIADO"; SerialBT.printf("[NAV] Novo mapa %dx%d; para 5x5 meta e bloco 2x2 no canto oposto\r\n",n,n); }
    } else if (c2=="STATUS") navPrintStatus();
    else if (c2=="MAP") navPrintMap();
    else if (c2=="FLOOD") navPrintFlood();
    else if (c2=="CENTER") { nav.useCenterGoal(); navPrintStatus(); }
    else if (c2=="GOAL") {
      int x=-1,y=-1;
      if (sscanf(c3.c_str(),"%d %d",&x,&y)!=2 || !nav.setGoal(x,y))
        SerialBT.println(F("[NAV ERRO] MAZE GOAL x y (dentro do mapa)"));
      else navPrintStatus();
    }
    else SerialBT.println(F("[NAV ERRO] Use NAVHELP"));
    return true;
  }
  if (C1=="NAVSTATUS") { navPrintStatus(); return true; }
  if (C1=="MAP") { navPrintMap(); return true; }
  if (C1=="FLOOD") { navPrintFlood(); return true; }
  if (C1=="GOAL") {
    if (c2=="CENTER") { nav.useCenterGoal(); navPrintStatus(); return true; }
    if (c2=="BLOCK2") {
      int gx=-1, gy=-1;
      if(sscanf(c3.c_str(),"%d %d",&gx,&gy)!=2 || !nav.useGoalBlock2(gx,gy))
        SerialBT.println(F("[NAV ERRO] GOAL BLOCK2 x y (canto inferior esquerdo do 2x2)"));
      else navPrintStatus();
      return true;
    }
    int x=-1,y=-1;
    if (sscanf((c2+" "+c3).c_str(),"%d %d",&x,&y)!=2 || !nav.setGoal(x,y))
      SerialBT.println(F("[NAV ERRO] Use GOAL x y ou GOAL CENTER"));
    else navPrintStatus();
    return true;
  }
  if (C1=="POSE") {
    int x=-1,y=-1; char h='?';
    if (sscanf((c2+" "+c3).c_str(),"%d %d %c",&x,&y,&h)!=3 ||
        !nav.setPose(x,y,MazeNav::parseHeading(h)))
      SerialBT.println(F("[NAV ERRO] POSE x y N/E/S/W dentro do mapa"));
    else { navPoseTrusted=false; startPositionEstimated=false; startLastResult="POSE_ALTERADA"; navPrintStatus(); SerialBT.println(F("[NAV SAFE] Pose apenas virtual; nao move nem localiza fisicamente o robo")); }
    return true;
  }
  if (C1=="WALL") {
    int l=-1,f=-1,r=-1;
    String args=c2+" "+c3;
    const bool ok=(sscanf(args.c_str(),"L=%d F=%d R=%d",&l,&f,&r)==3 ||
                   sscanf(args.c_str(),"%d %d %d",&l,&f,&r)==3);
    uint8_t conflicts=0;
    if (!ok || l<0 || l>1 || f<0 || f>1 || r<0 || r>1 ||
        !nav.observe((uint8_t)l,(uint8_t)f,(uint8_t)r,conflicts)) {
      SerialBT.println(F("[NAV ERRO] Use WALL L=1 F=0 R=1; bordas externas nao podem ser abertas"));
    } else {
      SerialBT.printf("[NAV WALL] pos=(%u,%u) rumo=%c | L=%d F=%d R=%d | contradicoes=%u\r\n",
        (unsigned)nav.x(),(unsigned)nav.y(),MazeNav::headingChar(nav.heading()),l,f,r,(unsigned)conflicts);
      navPrintNext();
    }
    return true;
  }
  if (C1=="NEXT") { navPrintNext(); return true; }
  if (C1=="SIMSTEP") {
    MazeNav::Decision d;
    if (!nav.simulateStep(d)) {
      if (d.atGoal) SerialBT.println(F("[NAV GOAL] Meta alcancada na simulacao"));
      else SerialBT.println(F("[NAV SEM_CAMINHO] Sem passo seguro pelo mapa atual"));
    } else {
      navPoseTrusted=false;
      SerialBT.printf("[NAV SIMSTEP] %c -> pos=(%u,%u) rumo=%c | aresta=%s\r\n",
        d.relative, (unsigned)nav.x(),(unsigned)nav.y(), MazeNav::headingChar(nav.heading()),
        d.knownOpen ? "conhecida livre" : "DESCONHECIDA, assumida livre");
      SerialBT.println(F("[NAV SAFE] SIMSTEP alterou APENAS o mapa virtual; NAO houve movimento real"));
      if (nav.isGoal(nav.x(),nav.y())) SerialBT.println(F("[NAV GOAL] Objetivo alcancado virtualmente!"));
    }
    return true;
  }
  return false;
}

enum class NavStage : uint8_t { OFF, SCAN, WAIT_TURN, VERIFY_FRONT, WAIT_MOVE,
                                  CURVE_WAIT_TURN1, CURVE_WAIT_MID, CURVE_WAIT_TURN2, PAUSE };
NavStage navStage = NavStage::OFF;
MazeNav::Decision navPlan{};
uint8_t navRemaining=0;
uint32_t navStageAt=0;
uint8_t navReplansAfterTurn=0;
bool navAllow180 = false;
bool navAllowTurns = false;
bool navManualSensors = false;
bool navVirtualEdges = false;

bool navCurveEnabled = false;
float navCurveFirstDeg = Calibration::curveFirstAngle;
float navCurveMidCm = Calibration::curveMiddleDistance;
float navCurveSecondDeg = Calibration::curveSecondAngle;
float navCurveExitCm = Calibration::curveExitDistance;
bool navCurveActive = false;

bool navCurveCardinalCalibration = Calibration::curveFrameCalibration;


bool navFirstMoveWithStartOffset = false;
bool navReverseEnabled = false;
bool navReverseLeg = false;

bool navPhysicalStepInProgress() {
  return navStage==NavStage::WAIT_TURN || navStage==NavStage::WAIT_MOVE ||
         navStage==NavStage::CURVE_WAIT_TURN1 || navStage==NavStage::CURVE_WAIT_MID ||
         navStage==NavStage::CURVE_WAIT_TURN2 ||
         (navStage==NavStage::VERIFY_FRONT && navPlan.relative!='F');
}
void navPrintManeuverConfig(){
  const float theta=navCurveFirstDeg+navCurveSecondDeg;
  const float alpha=PoseControl::rad(navCurveFirstDeg);
  const float beta=PoseControl::rad(theta);
  const float axleCenter=ROBOT_LENGTH_CM*0.5f-axleToRearCm;


  const float lateral=navCurveMidCm*sinf(alpha)+(navCurveExitCm+axleCenter)*sinf(beta);
  const float forward=-axleCenter+navCurveMidCm*cosf(alpha)+(navCurveExitCm+axleCenter)*cosf(beta);
  SerialBT.printf("[NAV CURVE] %s | TURN %.1f / MOVE %.2f / TURN %.1f / MOVE %.2f | soma=%.1f deg\r\n",
      navCurveEnabled?"ON":"OFF",navCurveFirstDeg,navCurveMidCm,navCurveSecondDeg,navCurveExitCm,theta);
  SerialBT.printf("[NAV CURVE GEO] centro final estimado: lateral=%.2fcm (alvo celula %.2f), frente=%.2fcm (alvo 0) | ideal sem deslizamento\r\n",
      lateral,cell_cm,forward);
  SerialBT.printf("[NAV CURVE FRAME] %s | ao fim da curva aceita, referencial angular ajustado em %.1f graus/curva para rumo cardinal; CALIBRACAO EMPIRICA sem IMU\r\n",
      navCurveCardinalCalibration?"ON":"OFF",90.0f-theta);
  SerialBT.printf("[NAV REVERSE] %s | requer beco L/F/R fechado, aresta atras livre e celula anterior VISITADA | sem IR traseiro\r\n",
      navReverseEnabled?"ON":"OFF");
}

const char* navStageName() {
  switch(navStage) {
    case NavStage::OFF: return "OFF";
    case NavStage::SCAN: return "SCAN";
    case NavStage::WAIT_TURN: return "TURN";
    case NavStage::VERIFY_FRONT: return "CHECK_FRONT";
    case NavStage::WAIT_MOVE: return navReverseLeg?"REVERSE":"MOVE";
    case NavStage::CURVE_WAIT_TURN1: return "CURVE_T1";
    case NavStage::CURVE_WAIT_MID: return "CURVE_MID";
    case NavStage::CURVE_WAIT_TURN2: return "CURVE_T2";
    case NavStage::PAUSE: return "PAUSE";
  }
  return "?";
}
void navHalt(const char* reason, bool lostPose=false) {
  navStage=NavStage::OFF;
  navRemaining=0;
  navCurveActive=false;
  navFirstMoveWithStartOffset=false;
  navReverseLeg=false;
  if(lostPose) navPoseTrusted=false;
  SerialBT.printf("[NAV STOP] %s | pose_confiavel=%s | local=(%u,%u) %c\r\n",
    reason, navPoseTrusted?"SIM":"NAO", (unsigned)nav.x(),(unsigned)nav.y(),
    MazeNav::headingChar(nav.heading()));
  if(lostPose) SerialBT.println(F("[NAV] Movimento ocorreu mas pose nao pode ser confirmada. Reposicione fisicamente, MAZE RESET e NAVSTEP (STARTMOVE separado nao e necessario)."));
}
void navStartSteps(uint8_t n) {
  if(navStage!=NavStage::OFF || mode!=Mode::IDLE){SerialBT.println(F("[NAV] Robô ocupado; use STOP"));return;}
  if(!navManualSensors && !irArmed){SerialBT.println(F("[NAV] Configure/teste IR4 e depois IRARM ON, ou NAVMODE MANUAL"));return;}
  if(navManualSensors && n>1){SerialBT.println(F("[NAV MANUAL] somente NAVSTEP (um passo). Use WALL em cada celula."));return;}
  if(navManualSensors && !navStartSideResolved) {
    SerialBT.println(F("[NAV MANUAL] Informe STARTSIDE LEFT ou STARTSIDE RIGHT antes de WALL/NAVSTEP."));return;
  }
  if(!navPoseTrusted){SerialBT.println(F("[NAV] Pose incerta; reposicione e use MAZE RESET antes de NAVSTEP"));return;}
  if(!startPositionEstimated){


    if(strcmp(startLastResult,"NAO_EXECUTADO")!=0 &&
       strcmp(startLastResult,"MAPA_REINICIADO")!=0 &&
       strcmp(startLastResult,"RESET_MANUAL")!=0){
      SerialBT.println(F("[NAV START] STARTMOVE anterior falhou/foi interrompido; reposicione fisicamente e MAZE RESET antes do NAVSTEP"));return;
    }


    if(nav.y()!=0 || (nav.x()!=0 && nav.x()!=nav.size()-1) || nav.heading()!=MazeNav::N){
      SerialBT.println(F("[NAV START] deslocamento inicial pendente fora da origem; reposicione e MAZE RESET"));return;
    }
    if(startTargetPulses<3 || startTargetPulses>20 || kDist<=0.0f){
      SerialBT.println(F("[NAV START] STARTPULSES 3..20 e KDIST valido sao necessarios"));return;
    }
  }
  if(cell_cm < ROBOT_WIDTH_CM+1.0f || cell_cm>36.0f){SerialBT.println(F("[NAV] CELLSET invalido para o robô/ MOVE (14..36 cm nominais)"));return;}
  if(nav.size()!=5) SerialBT.println(F("[NAV AVISO] O alvo padrao de canto 2x2 corresponde ao mapa 5x5"));
  navRemaining=n;
  navCurveActive=false;
  navFirstMoveWithStartOffset=false;
  navReverseLeg=false;
  navReplansAfterTurn=0;
  navStage=NavStage::SCAN;
  navStageAt=millis();
  SerialBT.printf("[NAV START] ate %u passo(s) | cell=%.1f cm | objetivo=%s | STOP a qualquer momento\r\n",
     (unsigned)n,cell_cm,nav.blockGoal()?"bloco 2x2":"configurado");
  if(!startPositionEstimated)
    SerialBT.printf("[NAV START] primeiro NAVSTEP F incorporara STARTPULSES %d (~%.2f cm) ao MOVE %.2f cm; SEM STARTMOVE curto\r\n",
      startTargetPulses,(float)startTargetPulses/pcGeometry().linearPulsesPerCm(),cell_cm);
}
void navTick() {
  const uint32_t now=millis();
  switch(navStage) {
    case NavStage::OFF: return;
    case NavStage::SCAN: {
      if(mode!=Mode::IDLE || (uint32_t)(now-navStageAt)<160U) return;
      if(nav.isGoal(nav.x(),nav.y())) {navHalt("OBJETIVO ALCANCADO");return;}
      if(navManualSensors) {
        const MazeNav::Cell &c=nav.cell(nav.x(),nav.y());
        const uint8_t dirs[3]={(uint8_t)((nav.heading()+3)&3),nav.heading(),(uint8_t)((nav.heading()+1)&3)};
        for(int k=0;k<3;++k) {
          if(!(c.known & (1U<<dirs[k]))) {
            navHalt("MANUAL: defina as tres paredes com WALL L=1 F=0 R=1 antes de NAVSTEP");
            return;
          }
        }
        SerialBT.printf("[NAV MANUAL] Paredes conhecidas L=%d F=%d R=%d | (%u,%u) %c\r\n",
          (c.walls&(1U<<dirs[0]))?1:0,(c.walls&(1U<<dirs[1]))?1:0,
          (c.walls&(1U<<dirs[2]))?1:0,(unsigned)nav.x(),(unsigned)nav.y(),
          MazeNav::headingChar(nav.heading()));
      } else {
        IrMeasurement m; sampleIr(m);
        const int8_t left=irClassify(IR_LEFT,m), right=irClassify(IR_RIGHT,m), front=frontWall(m);
        SerialBT.printf("[NAV SCAN] (%u,%u) %c | ADC L=%u R=%u FL=%u FR=%u | paredes L=%d F=%d R=%d\r\n",
          (unsigned)nav.x(),(unsigned)nav.y(),MazeNav::headingChar(nav.heading()),
          (unsigned)m.mean[0],(unsigned)m.mean[1],(unsigned)m.mean[2],(unsigned)m.mean[3],
          (int)left,(int)front,(int)right);
        if(left<0 || right<0 || front<0){navHalt("Sensor IR incerto: ajuste IRTH/IRMARGIN e repita");return;}
        if(!navStartSideResolved) {
          if(nav.heading()!=MazeNav::N || nav.x()!=0 || navStartSideMode!=0) {
            navHalt("Origem provisoria inconsistente: MAZE RESET; STARTSIDE AUTO/LEFT/RIGHT");return;
          }
          if(left==1 && right==0) navResolveStartSide(1);
          else if(left==0 && right==1) navResolveStartSide(2);
          else if(left==1 && right==1) {
            SerialBT.println(F("[NAV ORIGEM] Ambos laterais fechados; lado externo indistinguivel. So permite seguir FRENTE."));
          } else {
            navHalt("L/R abertos na origem provisoria; nao e possivel identificar borda. STARTSIDE LEFT/RIGHT");return;
          }
        }

        uint8_t wallsForMap[3] = {
          (uint8_t)left, (uint8_t)front, (uint8_t)right
        };
        const uint8_t dirs[3] = {
          (uint8_t)((nav.heading()+3)&3),
          nav.heading(),
          (uint8_t)((nav.heading()+1)&3)
        };
        const char* relNames[3] = {"L", "F", "R"};
        const int8_t dx[4] = {0,1,0,-1};
        const int8_t dy[4] = {1,0,-1,0};
        for(uint8_t k=0;k<3;++k) {
          const int nx=(int)nav.x()+dx[dirs[k]];
          const int ny=(int)nav.y()+dy[dirs[k]];
          if(!nav.inBounds(nx,ny) && wallsForMap[k]==0) {
            SerialBT.printf("[NAV EDGE] %s sem parede fisica, mas (%d,%d) esta FORA do mapa | (%u,%u) %c\r\n",
              relNames[k], nx, ny, (unsigned)nav.x(), (unsigned)nav.y(),
              MazeNav::headingChar(nav.heading()));
            if(!navVirtualEdges) {
              navHalt("Borda externa sem parede: confirme pose real; se borda do isopor for aberta, NAVEDGE VIRTUAL");
              return;
            }
            wallsForMap[k]=1;
            SerialBT.printf("[NAV EDGE VIRTUAL] %s mantida como LIMITE do mapa; NAO permite atravessar\r\n", relNames[k]);
          }
        }
        uint8_t conflicts=0;
        if(!nav.observe(wallsForMap[0],wallsForMap[1],wallsForMap[2],conflicts)) {
          navHalt("Observacao IR contradiz limite externo; verificar posicao e orientacao");return;
        }
        if(conflicts>0){
          navHalt("Leitura contradiz parede ja observada; validar sensor antes de sair");return;
        }
      }
      navPlan=nav.next();
      if(navPlan.atGoal){navHalt("OBJETIVO ALCANCADO");return;}
      if(!navPlan.valid){navHalt("Flood Fill sem rota disponivel");return;}
      if(!navPlan.knownOpen){navHalt("Aresta desconhecida: leitura insuficiente");return;}
      if(!navStartSideResolved && navPlan.relative!='F') {
        navHalt("Inicio ainda ambiguo: nao girar ate descobrir lado externo. STARTSIDE LEFT/RIGHT se necessario");return;
      }
      if(!startPositionEstimated && navPlan.relative!='F') {
        navHalt("Partida integrada so permite primeiro passo F; para iniciar virando, centralize manualmente com STARTMOVE ou NAVANCHOR CONFIRM");return;
      }
      SerialBT.printf("[NAV PLAN] %c | (%u,%u)->(%u,%u) | custo %u -> %u | abertura confirmada\r\n",
        navPlan.relative,(unsigned)nav.x(),(unsigned)nav.y(),
        (unsigned)navPlan.nextX,(unsigned)navPlan.nextY,
        (unsigned)navPlan.costNow,(unsigned)navPlan.costNext);
      if(navPlan.relative!='F' && navPlan.relative!='B' && !navAllowTurns){
        navHalt("Giro em celula bloqueado: teste TURN 90 no corredor e envie NAVTURNARM ON");return;
      }
      navReverseLeg=false;
      navCurveActive=false;
      if(navPlan.relative=='B'){

        const MazeNav::Cell &dest=nav.cell(navPlan.nextX,navPlan.nextY);
        if(navReverseEnabled && pcUseNew && navIsKnownDeadEnd() && dest.visited && navPlan.knownOpen){
          navReverseLeg=true;
          navLastMoveOk=false;
          SerialBT.printf("[NAV RE] beco (%u,%u) -> (%u,%u), manter rumo %c, MOVE -%.2fcm | sem sensor traseiro\r\n",
            (unsigned)nav.x(),(unsigned)nav.y(),(unsigned)navPlan.nextX,(unsigned)navPlan.nextY,
            MazeNav::headingChar(nav.heading()),cell_cm);
          cmdPoseMoveCm(-cell_cm);
          if(mode!=Mode::POSE_RUN){navHalt("Falha ao iniciar RE",false);return;}
          navStage=NavStage::WAIT_MOVE;
          return;
        }
        if(!navAllow180){
          navHalt("Beco/retorno: RE requer NAVREVERSE ON, celula visitada e L/F/R paredes; 180 bloqueado");return;
        }
        if(!navAllowTurns){navHalt("Giro 180 exige NAVTURNARM ON");return;}
      }
      if(navPlan.relative=='F') {
        navStage=NavStage::VERIFY_FRONT; navStageAt=now;
      } else {
        const char side=(navPlan.relative=='L')?'L':'R';
        const float degrees=navPlan.relative=='B'?180.0f:90.0f;
        navLastTurnOk=false;
        if((navPlan.relative=='L'||navPlan.relative=='R') && navCurveEnabled && pcUseNew){
          navCurveActive=true;
          SerialBT.printf("[NAV CURVE] %c | %.1f -> %.2fcm -> %.1f -> %.2fcm (config experimental)\r\n",
            side,navCurveFirstDeg,navCurveMidCm,navCurveSecondDeg,navCurveExitCm);
          cmdPoseTurn(side,navCurveFirstDeg);
          if(mode!=Mode::POSE_RUN){navHalt("Falha ao iniciar CURVE T1");return;}
          navStage=NavStage::CURVE_WAIT_TURN1;
        }else{
          if(pcUseNew)cmdPoseTurn(side,degrees);
          else cmdTurnCascade(side,degrees);
          if(mode!=(pcUseNew?Mode::POSE_RUN:Mode::TURN_PI)) {navHalt("Falha ao iniciar TURN");return;}
          navStage=NavStage::WAIT_TURN;
        }
      }
      return;
    }
    case NavStage::CURVE_WAIT_TURN1: {
      if(mode!=Mode::IDLE)return;
      if(!navLastTurnOk){navHalt("CURVE T1 nao confirmado",true);return;}
      navLastMoveOk=false;
      cmdPoseMoveCm(navCurveMidCm);
      if(mode!=Mode::POSE_RUN){navHalt("Falha ao iniciar CURVE MID",true);return;}
      navStage=NavStage::CURVE_WAIT_MID;
      return;
    }
    case NavStage::CURVE_WAIT_MID: {
      if(mode!=Mode::IDLE)return;
      if(!navLastMoveOk){navHalt("CURVE MOVE intermediario nao confirmado",true);return;}
      navLastTurnOk=false;
      const char side=(navPlan.relative=='L')?'L':'R';
      cmdPoseTurn(side,navCurveSecondDeg);
      if(mode!=Mode::POSE_RUN){navHalt("Falha ao iniciar CURVE T2",true);return;}
      navStage=NavStage::CURVE_WAIT_TURN2;
      return;
    }
    case NavStage::CURVE_WAIT_TURN2: {
      if(mode!=Mode::IDLE)return;
      if(!navLastTurnOk){navHalt("CURVE T2 nao confirmado",true);return;}
      if(!nav.confirmTurnDirection(navPlan.direction)){navHalt("Rumo apos CURVE invalido",true);return;}

      SerialBT.printf("[NAV CURVE RUMO] mapa=%c | rumo trajetoria=%.1f deg, curva=%.1f deg (sem forcar 90 durante MOVE final) | ainda na celula (%u,%u)\r\n",
        MazeNav::headingChar(nav.heading()),PoseControl::deg(pcPlannedHeadingRad),
        navCurveFirstDeg+navCurveSecondDeg,(unsigned)nav.x(),(unsigned)nav.y());
      navStage=NavStage::VERIFY_FRONT;navStageAt=now;
      return;
    }
    case NavStage::WAIT_TURN: {
      if(mode!=Mode::IDLE) return;
      if(!navLastTurnOk){navHalt("TURN nao confirmado: orientacao fisica incerta",true);return;}
      if(!nav.confirmTurnDirection(navPlan.direction)) {navHalt("Rumo apos TURN invalido",true);return;}
      SerialBT.printf("[NAV TURN OK] NOVO RUMO=%c, celula ainda=(%u,%u); verificando frente\r\n",
        MazeNav::headingChar(nav.heading()),(unsigned)nav.x(),(unsigned)nav.y());
      navStage=NavStage::VERIFY_FRONT; navStageAt=now;
      return;
    }
    case NavStage::VERIFY_FRONT: {
      if(mode!=Mode::IDLE || (uint32_t)(now-navStageAt)<140U) return;
      IrMeasurement m;
      int8_t front=0;
      if(!navManualSensors) {sampleIr(m);front=frontWall(m);}
      if(front!=0){
        if(navCurveActive){
          navHalt("CURVE parcial: frente bloqueada/incerta; nao replanejar fora do centro da celula",true);
          return;
        }


        if(front<0) {
          navHalt("IR frontal inconclusivo apos giro; pose mantida. Verifique IRADC e NAVSTEP");
          return;
        }
        bool conflict=false;
        if(!nav.noteFrontWall(true,conflict)) {
          navHalt("Parede frontal inconsistente com limite do mapa; pose mantida");
          return;
        }
        SerialBT.printf("[NAV PAREDE APOS TURN] rumo=%c, frente bloqueada; conflito_previo=%s; recalculando\r\n",
          MazeNav::headingChar(nav.heading()),conflict?"SIM":"NAO");
        if (++navReplansAfterTurn>2) {
          navHalt("Excesso de replanejamentos apos TURN; confira sensores e posicao");
          return;
        }
        navStage=NavStage::SCAN;
        navStageAt=now;
        return;
      }
      navLastMoveOk=false;
      navFirstMoveWithStartOffset = !startPositionEstimated && navPlan.relative=='F' && !navCurveActive;
      float cm=navCurveActive?navCurveExitCm:cell_cm;
      if(navFirstMoveWithStartOffset){
        const float extraCm=(float)startTargetPulses/pcGeometry().linearPulsesPerCm();
        cm+=extraCm;
        SerialBT.printf("[NAV START INTEGRADO] MOVE %.2fcm = celula %.2fcm + partida %d pulsos (%.2fcm) | primeiro passo UNICO\r\n",
          cm,cell_cm,startTargetPulses,extraCm);
      }
      if(pcUseNew)cmdPoseMoveCm(cm);
      else cmdMoveCascade_cm(cm);
      if(mode!=(pcUseNew?Mode::POSE_RUN:Mode::MOVE_PI)){
        navHalt("Falha ao iniciar MOVE",navPlan.relative!='F');return;
      }
      navStage=NavStage::WAIT_MOVE;
      return;
    }
    case NavStage::WAIT_MOVE: {
      if(mode!=Mode::IDLE) return;
      if(!navLastMoveOk){navHalt("MOVE/RE nao confirmado (pulsos/assimetria)",true);return;}
      const bool committed=navReverseLeg
        ? nav.commitConfirmedReverseStep(navPlan)
        : nav.commitConfirmedStep(navPlan);
      if(!committed){navHalt("Mapa mudou ou passagem invalida",true);return;}
      if(navFirstMoveWithStartOffset){

        startPositionEstimated=true;
        startLastResult="INTEGRADO_NAVSTEP";
        navFirstMoveWithStartOffset=false;
        SerialBT.printf("[NAV START OK] primeiro passo integra %d pulsos de partida; sem movimento curto separado\r\n",startTargetPulses);
      }
      if(navCurveActive){

        const float signedDirection=(navPlan.relative=='R')?-1.0f:1.0f;
        const float correctionDeg=signedDirection*(90.0f-navCurveFirstDeg-navCurveSecondDeg);
        if(navCurveCardinalCalibration && fabsf(correctionDeg)>0.001f){
          const float shift=PoseControl::rad(correctionDeg);
          const float rawEstimatedDeg=PoseControl::deg(pcPose.angleRad);
          pcPose.angleRad+=shift;
          pcPlannedHeadingRad+=shift;
          SerialBT.printf("[NAV CURVE FRAME] trajeto estimado=%.1f deg | ajuste de referencial=%.1f deg | rumo corrigido=%.1f deg | SEM medida fisica (validar alinhamento)\r\n",
             rawEstimatedDeg,correctionDeg,PoseControl::deg(pcPose.angleRad));
        } else if(fabsf(correctionDeg)>0.001f) {
          SerialBT.printf("[NAV CURVE FRAME OFF] diferenca %.1f deg mantida na odometria; rumo do mapa continua cardinal\r\n",correctionDeg);
        }
        SerialBT.println(F("[NAV CURVE OK] celula atualizada POR APROXIMACAO; centro geometrico e orientacao real nao medidos fisicamente"));
      }
      if(navReverseLeg){
        SerialBT.printf("[NAV RE OK] celula anterior visitada, rumo preservado=%c\r\n",MazeNav::headingChar(nav.heading()));
      }
      navCurveActive=false;
      navReverseLeg=false;
      navReplansAfterTurn=0;
      SerialBT.printf("[NAV CELL OK] pos=(%u,%u) rumo=%c | restantes=%u\r\n",
        (unsigned)nav.x(),(unsigned)nav.y(),MazeNav::headingChar(nav.heading()),
        (unsigned)(navRemaining-1));
      if(navRemaining>0) --navRemaining;
      if(nav.isGoal(nav.x(),nav.y())) {
        SerialBT.println(F("[NAV GOAL] Objetivo logico alcancado; confirme posicao fisica no labirinto."));
        navHalt("OBJETIVO ALCANCADO");return;
      }
      if(navRemaining==0){navHalt("Passo(s) solicitado(s) concluido(s)");return;}
      navStage=NavStage::PAUSE; navStageAt=now;
      return;
    }
    case NavStage::PAUSE: {
      if((uint32_t)(now-navStageAt)>=300U) {
        navStage=NavStage::SCAN; navStageAt=now;
      }
      return;
    }
  }
}
void navDemoHelp() {
  SerialBT.println(F("[NAV DEMO 5x5] IR4 L=33 R=32 FL=VN/39 FR=VP/36, VCC=3V3"));
  SerialBT.println(F("  IRADC / IRLOG ON-OFF     : quatro canais analogicos (sem movimento)"));
  SerialBT.println(F("  IRTH ALL <valor>            : limite ADC de parede; perto = ADC menor"));
  SerialBT.println(F("  IRTH L|R|FL|FR <valor>     : limite independente"));
  SerialBT.println(F("  IRMARGIN 250             : zona incerta entre parede e livre"));
  SerialBT.println(F("  IRARM ON / OFF           : confirma que os 4 sensores foram verificados"));
  SerialBT.println(F("  NAVMODE MANUAL/AUTO     : fallback com WALL manual, ou sensores reais"));
  SerialBT.println(F("  WALL L=1 F=0 R=1 + NAVSTEP : passo fisico guiado (MANUAL)"));
  SerialBT.println(F("  MAZE SIZE 5 / GOAL BLOCK2 3 3 / GOAL CENTER / GOAL 2 2"));
  SerialBT.println(F("  STARTSIDE AUTO (padrao) : se L=R=parede, avanca reto; distingue lado quando possivel"));
  SerialBT.println(F("  STARTSIDE LEFT / RIGHT : opcao explicita se sensores nao desambiguarem"));
  SerialBT.println(F("  STARTPULSES 4           : offset embutido no PRIMEIRO NAVSTEP; STARTMOVE opcional"));
  SerialBT.println(F("  NAVSTEP                  : 1 passo fisico; testa sensores e Flood Fill"));
  SerialBT.println(F("  NAVRUN 5                 : ate 5 passos fisicos, para em erro ou meta"));
  SerialBT.println(F("  NAVCURVE ON/OFF         : curva experimental para esquerda/direita, opt-in"));
  SerialBT.println(F("  CURVEA 48 / CURVEM 4.5 / CURVEB 42 / CURVEEXIT 9 : sequencia da curva"));
  SerialBT.println(F("  CURVECFG                : verifica parametros e posicao final geometrica estimada"));
  SerialBT.println(F("  NAVCURVEFRAME ON/OFF    : calibra rumo cardinal APOS curva completa; configuracao local (experimental)"));
  SerialBT.println(F("  NAVREVERSE ON/OFF       : recua 1 celula em BECO fechado, sem sensor traseiro"));
  SerialBT.println(F("  NAVANCHOR / NAVANCHOR CONFIRM : zerar odometria SO apos posicionamento MANUAL"));
  SerialBT.println(F("  RVBASEL <valor> / RVBASER <valor> : bases de re independentes de VBASE 0"));
  SerialBT.println(F("  NAVSTOP ou STOP          : cancela imediatamente os motores/roteiro"));
  SerialBT.println(F("  NAVTURNARM ON            : libera giros 90 apos teste fisico em celula"));
  SerialBT.println(F("  NAVALLOW180 ON           : PERIGOSO, so depois de validar em beco 13x13"));
  SerialBT.println(F("  STARTSIDE AUTO|LEFT|RIGHT  : descubra lado externo sem assumir esquerda"));
  SerialBT.println(F("  NAVEDGE STRICT|VIRTUAL   : borda do mapa exige parede IR ou pode ser virtual"));
  SerialBT.println(F("[EDGE] VIRTUAL apenas se faltam paredes externas FISICAS no isopor; nao corrige pose errada."));
  SerialBT.println(F("  NSTAT / MAP / FLOOD      : logs, pose, custo e paredes"));
  SerialBT.println(F("[SEGURANCA] ADC IR sem medida absoluta. Meia-volta e contato traseiro nao calibrados."));
}
bool navDemoCommand(const String &c1, const String &c2, const String &c3) {
  if(c1=="NAVCURVE" || c1=="NAVCURVEFRAME" || c1=="NAVREVERSE" || c1=="CURVEA" || c1=="CURVEB" ||
     c1=="CURVEM" || c1=="CURVEEXIT" || c1=="CURVECFG" || c1=="NAVANCHOR") {
    if(mode!=Mode::IDLE || navStage!=NavStage::OFF){
      SerialBT.println(F("[NAV CFG] STOP antes de alterar parametros/manualmente ancorar"));return true;
    }
    if(c1=="CURVECFG"){navPrintManeuverConfig();return true;}
    if(c1=="NAVANCHOR"){
      if(c2!="CONFIRM"){
        SerialBT.printf("[NAV ANCHOR] MANUAL: coloque CENTRO GEOMETRICO no centro fisico da celula (%u,%u), alinhe com rumo %c; depois NAVANCHOR CONFIRM\r\n",
          (unsigned)nav.x(),(unsigned)nav.y(),MazeNav::headingChar(nav.heading()));
        SerialBT.println(F("[NAV ANCHOR] Nao bate na parede, nao mede posicao; nao corrige celula do mapa."));
        return true;
      }
      if(!navStartSideResolved){
        SerialBT.println(F("[NAV ANCHOR] STARTSIDE precisa estar resolvido; evite ancorar no mapa provisorio"));return true;
      }

      poseResetReference();
      navPoseTrusted=true;
      startPositionEstimated=true;
      startLastResult="ANCORA_MANUAL";
      SerialBT.printf("[NAV ANCHOR OK] pose relativa zerada, pos=(%u,%u) rumo=%c CONFIRMADOS PELO OPERADOR (nao por sensor)\r\n",
          (unsigned)nav.x(),(unsigned)nav.y(),MazeNav::headingChar(nav.heading()));
      return true;
    }
    if(c1=="NAVCURVE" || c1=="NAVREVERSE" || c1=="NAVCURVEFRAME"){
      String v=c2;v.toUpperCase();
      if(v!="ON"&&v!="OFF"){SerialBT.println(F("Use NAVCURVE ON/OFF, NAVCURVEFRAME ON/OFF ou NAVREVERSE ON/OFF"));return true;}
      if(c1=="NAVCURVE")navCurveEnabled=(v=="ON");
      else if(c1=="NAVCURVEFRAME")navCurveCardinalCalibration=(v=="ON");
      else navReverseEnabled=(v=="ON");
      navPrintManeuverConfig();return true;
    }
    if(c2.length()==0){SerialBT.println(F("Use CURVEA 60, CURVEB 45, CURVEM 8, CURVEEXIT 12"));return true;}
    const float v=c2.toFloat();
    if(!isfinite(v)){SerialBT.println(F("[NAV CURVE] valor invalido"));return true;}
    if((c1=="CURVEA"||c1=="CURVEB") && (v<15.0f||v>75.0f)){
      SerialBT.println(F("[NAV CURVE] angulo: 15..75 graus"));return true;
    }
    if((c1=="CURVEM"||c1=="CURVEEXIT") && (v<2.0f||v>36.0f)){
      SerialBT.println(F("[NAV CURVE] movimento: 2..36 cm (limite controlador)"));return true;
    }
    if(c1=="CURVEA")navCurveFirstDeg=v;
    else if(c1=="CURVEB")navCurveSecondDeg=v;
    else if(c1=="CURVEM")navCurveMidCm=v;
    else navCurveExitCm=v;
    navPrintManeuverConfig();
    if(fabsf(navCurveFirstDeg+navCurveSecondDeg-90.0f)>0.5f)
      SerialBT.println(F("[NAV CURVE AVISO] soma != 90: MOVE final usa soma configurada; apos concluir, NAVCURVEFRAME pode assumir alinhamento cardinal empirico."));
    return true;
  }
  if(c1=="NAVSTOP") {
    navHalt("CANCELADO PELO USUARIO",navPhysicalStepInProgress());
    cmdAbort(); return true;
  }
  if(c1=="NAVHELP5") {navDemoHelp();return true;}
  if(c1=="STARTSIDE") {
    if(mode!=Mode::IDLE || navStage!=NavStage::OFF) {
      SerialBT.println(F("[STARTSIDE] STOP antes de alterar a origem"));return true;
    }
    String side=c2;side.toUpperCase();
    uint8_t chosen = side=="AUTO"?0:side=="LEFT"?1:side=="RIGHT"?2:255;
    if(chosen==255) {
      SerialBT.println(F("[STARTSIDE] Use STARTSIDE AUTO, LEFT ou RIGHT"));return true;
    }
    if(navStartSideResolved || (nav.cell(0,0).visited && !navStartSideResolved)) {
      SerialBT.println(F("[STARTSIDE] Origem ja utilizada. Reposicione o robo, MAZE RESET e tente novamente."));return true;
    }
    if(nav.heading()!=MazeNav::N || nav.x()!=0 || nav.y()!=0) {
      SerialBT.println(F("[STARTSIDE] So antes de navegar: MAZE RESET e reposicionamento fisico."));return true;
    }
    navStartSideMode = chosen;
    if(chosen!=0) navResolveStartSide(chosen);
    SerialBT.printf("[STARTSIDE] %s | AUTO usa sensores, pode avancar reto enquanto L=R=1\r\n",navStartSideName(chosen));
    return true;
  }
  if(c1=="NAVEDGE") {
    if(mode!=Mode::IDLE || navStage!=NavStage::OFF) {
      SerialBT.println(F("[NAVEDGE] Pare a navegacao com STOP antes de configurar"));
      return true;
    }
    String v=c2;v.toUpperCase();
    if(v=="STRICT") navVirtualEdges=false;
    else if(v=="VIRTUAL") navVirtualEdges=true;
    else { SerialBT.println(F("Use NAVEDGE STRICT ou NAVEDGE VIRTUAL")); return true; }
    SerialBT.printf("[NAVEDGE] %s | paredes externas do MAPA continuam bloqueadas\r\n",
      navVirtualEdges?"VIRTUAL (sensor pode ver abertura fora do mapa)":"STRICT (exige parede fisica externa)");
    if(navVirtualEdges) SerialBT.println(F("[NAVEDGE AVISO] Nao use para mascarar erro na posicao/rumo do robo!"));
    return true;
  }
  if(c1=="NAVMODE") {
    if(mode!=Mode::IDLE || navStage!=NavStage::OFF){SerialBT.println(F("[NAVMODE] STOP antes de alterar"));return true;}
    String v=c2;v.toUpperCase();
    if(v!="AUTO" && v!="MANUAL") {SerialBT.println(F("NAVMODE AUTO ou NAVMODE MANUAL"));return true;}
    navManualSensors=v=="MANUAL";
    SerialBT.printf("[NAVMODE] %s\r\n",navManualSensors?"MANUAL (WALL digitado por celula)":"AUTO (YL-73 analogicos)");
    return true;
  }
  if(c1=="NSTAT") {
    SerialBT.printf("[NAV DEMO] state=%s steps=%u modo=%s IRARM=%s pose_confiavel=%s 180=%s bordas=%s\r\n",
      navStageName(),(unsigned)navRemaining,navManualSensors?"MANUAL":"AUTO",irArmed?"ON":"OFF",
      navPoseTrusted?"SIM":"NAO",navAllow180?"ON":"OFF",navVirtualEdges?"VIRTUAL":"STRICT");
    navPrintStatus();return true;
  }
  if(c1=="IRARM" || c1=="IRMARGIN" || c1=="IRTH") {
    if(mode!=Mode::IDLE || navStage!=NavStage::OFF){SerialBT.println(F("[IR CFG] STOP antes de configurar"));return true;}
    if(c1=="IRARM") {
      String v=c2;v.toUpperCase();
      if(v=="ON") irArmed=true;
      else if(v=="OFF") irArmed=false;
      else {SerialBT.println(F("Use IRARM ON/OFF"));return true;}
      SerialBT.printf("[IRARM] %s: %s\r\n",irArmed?"ON":"OFF",irArmed?"confianca nos sensores e responsabilidade do operador":"navegacao fisica bloqueada");
    } else if(c1=="IRMARGIN") {
      int v=c2.toInt();
      if(v<0 || v>1000){SerialBT.println(F("IRMARGIN 0..1000"));return true;}
      irMargin=(uint16_t)v;
      SerialBT.printf("[IRMARGIN] %u\r\n",(unsigned)irMargin);
    } else {
      String side=c2;side.toUpperCase();
      int v=c3.toInt();
      if(v<150 || v>3000 || v+irMargin>4095){SerialBT.println(F("IRTH L|R|FL|FR|ALL 150..3000"));return true;}
      if(side=="ALL") {for(uint8_t i=0;i<4;++i) irThreshold[i]=(uint16_t)v;}
      else {
        int i=side=="L"?0:side=="R"?1:side=="FL"?2:side=="FR"?3:-1;
        if(i<0){SerialBT.println(F("IRTH L|R|FL|FR|ALL 1500"));return true;}
        irThreshold[i]=(uint16_t)v;
      }
      irArmed=false;
      printIrAnalog();
    }
    return true;
  }
  if(c1=="NAVTURNARM") {
    if(mode!=Mode::IDLE || navStage!=NavStage::OFF){SerialBT.println(F("STOP antes"));return true;}
    String a=c2;a.toUpperCase();
    if(a!="ON" && a!="OFF"){SerialBT.println(F("NAVTURNARM ON/OFF"));return true;}
    navAllowTurns=(a=="ON");
    SerialBT.printf("[NAV TURN 90] %s. Valide os giros de 90 no espaco real antes de liberar.\r\n",navAllowTurns?"ON":"OFF");
    return true;
  }
  if(c1=="NAVALLOW180") {
    if(mode!=Mode::IDLE || navStage!=NavStage::OFF){SerialBT.println(F("STOP antes"));return true;}
    String a=c2;a.toUpperCase();
    if(a!="ON" && a!="OFF"){SerialBT.println(F("NAVALLOW180 ON/OFF"));return true;}
    navAllow180=(a=="ON");
    SerialBT.printf("[NAV 180] %s. 13x13 cm em corredor de ~18 cm pode colidir nas paredes!\r\n",navAllow180?"ON":"OFF");
    return true;
  }
  if(c1=="NAVSTEP" || c1=="NAVRUN") {
    uint8_t steps=1;
    if(c1=="NAVRUN") {
      int n=c2.toInt();
      if(n<1 || n>25){SerialBT.println(F("NAVRUN 1..25"));return true;}
      steps=(uint8_t)n;
    }
    navStartSteps(steps);
    return true;
  }
  return false;
}

void handleCmd(const String &C1, const String &C2, const String &C3) {
  String c1 = C1, c2 = C2, c3 = C3;

  if(c1=="STOP" || c1=="ABORT") {
    if(navStage!=NavStage::OFF)navHalt("STOP/ABORT",navPhysicalStepInProgress());
    cmdAbort(); return;
  }
  if(navDemoCommand(c1,c2,c3)) return;
  if(navStage!=NavStage::OFF) {
    SerialBT.println(F("[NAV BUSY] Sequencia em andamento; STOP para cancelar; NSTAT para status"));
    return;
  }
  if (navHandleCommand(c1,c2,c3)) return;
  if(c1=="CONTROL" || c1=="CTRL") {
    if(mode!=Mode::IDLE){SerialBT.println(F("[CONTROL] STOP antes de alterar"));return;}
    String v=c2;v.toUpperCase();
    if(v=="NEW") {pcUseNew=true;pcPlannedHeadingRad=pcPose.angleRad;}
    else if(v=="OLD") {pcUseNew=false;pcPlannedHeadingRad=pcPose.angleRad;}
    else {posePrintConfig();SerialBT.println(F("Use CTRL NEW ou CTRL OLD"));return;}
    posePrintConfig();return;
  }
  if(c1=="PCFG" || c1=="PSTATUS") {posePrintConfig();return;}
  if(c1=="RVBASEL" || c1=="RVBASER") {
    if(mode!=Mode::IDLE){SerialBT.println(F("[RE] STOP antes de calibrar"));return;}
    if(c2.length()==0){SerialBT.println(F("[RE] Use RVBASEL <valor> / RVBASER <valor>"));return;}
    const float v=c2.toFloat();
    if(!isfinite(v) || v<0.0f || v>speedMaxDuty){SerialBT.println(F("[RE] PWM fora do limite"));return;}
    if(c1=="RVBASEL")reverseBaseDutyL=v;else reverseBaseDutyR=v;
    SerialBT.printf("[RE CFG] bases re L/R=%.3f/%.3f | MOVE frente L/R=%.3f/%.3f\r\n",
                    reverseBaseDutyL,reverseBaseDutyR,speedBaseDutyL,speedBaseDutyR);
    return;
  }
  if(c1=="POSEZERO") {
    if(mode!=Mode::IDLE){SerialBT.println(F("[POSEZERO] STOP antes de zerar"));return;}
    poseResetReference();
    SerialBT.println(F("[POSEZERO] Estimativa zerada; reposicione fisicamente antes"));return;
  }
  if(c1=="PLOG") {
    String v=c2;v.toUpperCase();
    if(v!="ON" && v!="OFF"){SerialBT.println(F("Use PLOG ON/OFF"));return;}
    pcLog=(v=="ON");posePrintConfig();return;
  }
  if(c1=="PKS"||c1=="PKT"||c1=="PKV"||c1=="PKW"||
     c1=="PVMAX"||c1=="PWMAX"||c1=="PMLEAD"||c1=="PTLEAD") {
    if(mode!=Mode::IDLE){SerialBT.println(F("[PCTRL] STOP antes de mudar ganhos"));return;}
    if(c2.length()==0){SerialBT.println(F("[PCTRL] Informe valor"));return;}
    const float val=c2.toFloat();
    if(!isfinite(val)){SerialBT.println(F("[PCTRL] Valor invalido"));return;}
    if(c1=="PKS")pcGains.ks=constrain(val,0.1f,15.0f);
    else if(c1=="PKT")pcGains.ktheta=constrain(val,0.1f,15.0f);
    else if(c1=="PKV")pcGains.kv=constrain(val,0.0f,5.0f);
    else if(c1=="PKW")pcGains.kw=constrain(val,0.0f,5.0f);
    else if(c1=="PVMAX")pcGains.maxCenterPps=constrain(val,10.0f,100.0f);
    else if(c1=="PWMAX")pcGains.maxTurnPps=constrain(val,8.0f,65.0f);
    else if(c1=="PMLEAD")pcMoveLeadPulses=constrain(val,0.0f,5.0f);
    else if(c1=="PTLEAD")pcTurnLeadPulses=constrain(val,0.0f,5.0f);
    posePrintConfig();return;
  }
  if(c1=="PTSYNC" || c1=="PTGATE" || c1=="PTCATCH"){
    if(mode!=Mode::IDLE){SerialBT.println(F("[PCTRL] STOP antes de configurar giro"));return;}
    if(c2.length()==0){posePrintConfig();return;}
    const float val=c2.toFloat();
    if(!isfinite(val)){SerialBT.println(F("[PCTRL] Valor invalido"));return;}
    if(c1=="PTSYNC")pcTurnSyncDutyKp=constrain(val,0.0f,0.040f);
    else if(c1=="PTGATE")pcTurnHoldDiffPulses=constrain((int)val,2,8);
    else pcTurnCatchupPps=constrain(val,4.0f,20.0f);
    posePrintConfig();return;
  }
  if(c1=="MOVEOLD") {cmdMoveCascade_cm(c2.toFloat());return;}
  if(c1=="TURNOLD") {
    const char s=c2.length()?c2.charAt(0):'R';
    cmdTurnCascade(s,c3.length()?c3.toFloat():90.0f);return;
  }
  if (c1 == "HELP")   { printHelp();   return; }
  if (c1 == "STATUS") { updateOdom(); printStatus(); return; }
  if (c1 == "STOP")   { cmdAbort();    return; }
  if (c1 == "ABORT")  { cmdAbort();    return; }
  if (c1 == "HOME")   { cmdHome();     return; }
  if (c1 == "ENCSTAT") { printEncoderDiag(); return; }
  if (c1 == "IRADC") {
    if (mode != Mode::IDLE) { SerialBT.println(F("[IRADC] use STOP antes de medir")); return; }
    printIrAnalog();
    return;
  }
  if (c1 == "IRLOG") {
    if (mode != Mode::IDLE) { SerialBT.println(F("[IRLOG] use STOP antes")); return; }
    String setting = c2; setting.toUpperCase();
    if (setting != "ON" && setting != "OFF") {
      SerialBT.println(F("Use IRLOG ON ou IRLOG OFF")); return;
    }
    irAnalogLog = (setting == "ON");
    irAnalogLastMs = millis();
    SerialBT.printf("[IRLOG] %s (somente parado)\r\n", irAnalogLog ? "ON" : "OFF");
    return;
  }
  if (c1 == "ENCGLITCH") {
    if (mode != Mode::IDLE) { SerialBT.println(F("Use STOP antes")); return; }
    const long us = constrain(c2.toInt(), 0L, 10000L);
    noInterrupts(); encGlitchMinUs = (uint32_t)us; interrupts();
    SerialBT.printf("[ENCGLITCH] intervalo minimo = %ld us (0 desativa filtro)\r\n", us);
    return;
  }

  if (c1 == "SPEED") {
    if (mode != Mode::IDLE) { SerialBT.println(F("Use STOP antes de SPEED")); return; }

    if (c2.length() == 0) {
      SerialBT.println(F("Use SPEED 15, SPEED L 15 ou SPEED R 15"));
      return;
    }
    String side = c2;
    side.toUpperCase();
    if (side == "L" || side == "E") {
      cmdSpeed(c3.toFloat(), 0.0f);
    } else if (side == "R" || side == "D") {
      cmdSpeed(0.0f, c3.toFloat());
    } else {
      cmdSpeed(c2.toFloat(), c2.toFloat());
    }
    return;
  }
  if (c1 == "SYNC") {
    if (mode != Mode::IDLE) { SerialBT.println(F("Use STOP antes de SYNC")); return; }
    if (!c2.length()) { SerialBT.println(F("Use SYNC 60 ou SYNC -60")); return; }
    float pps = constrain(c2.toFloat(), -250.0f, 250.0f);
    if (fabsf(pps) < 0.1f) { SerialBT.println(F("SYNC precisa de PPS diferente de zero")); return; }
    cmdSpeed(pps, pps, true);
    return;
  }
  if (c1 == "SYNCMODE") {
    if (mode != Mode::IDLE) { SerialBT.println(F("Use STOP antes")); return; }
    String value = c2;
    value.toUpperCase();
    if (value == "REF") syncMode = SyncMode::REF;
    else if (value == "PWM") syncMode = SyncMode::PWM;
    else { SerialBT.println(F("Use SYNCMODE REF ou SYNCMODE PWM")); return; }
    SerialBT.printf("[SYNCMODE] %s\r\n", syncModeName());
    return;
  }
  if (c1 == "SYNCDKP" || c1 == "SYNCDMAX") {
    if (mode != Mode::IDLE) { SerialBT.println(F("Use STOP antes")); return; }
    if (c1 == "SYNCDKP") syncDutyKp = constrain(c2.toFloat(), 0.0f, 0.02f);
    else syncDutyMaxCorrection = constrain(c2.toFloat(), 0.0f, 0.20f);
    SerialBT.printf("[SYNC PWM CFG] K=%.5f duty/pulso | max=%.3f duty\r\n",
      syncDutyKp, syncDutyMaxCorrection);
    return;
  }
  if (c1 == "SYNCKP" || c1 == "SYNCMAX") {
    if (mode != Mode::IDLE) { SerialBT.println(F("Use STOP antes")); return; }
    if (c1 == "SYNCKP") syncKp = constrain(c2.toFloat(), 0.0f, 5.0f);
    else syncMaxCorrectionPps = constrain(c2.toFloat(), 0.0f, 80.0f);
    SerialBT.printf("[SYNC CFG] Ksync=%.3f PPS/pulso | max=%.1f PPS\r\n", syncKp, syncMaxCorrectionPps);
    return;
  }
  if (c1 == "VTIME") {
    if (mode != Mode::IDLE) { SerialBT.println(F("Use STOP antes")); return; }
    speedTestMs = (uint32_t)constrain(c2.toInt(), 3000, 20000);
    SerialBT.printf("[VTIME] %lu ms\r\n", (unsigned long)speedTestMs);
    return;
  }
  if (c1 == "VPK") {
    if (mode != Mode::IDLE) { SerialBT.println(F("Use STOP antes")); return; }
    speedKp = constrain(c2.toFloat(), 0.0f, 0.05f);
    SerialBT.printf("[VPK] %.4f\r\n", speedKp);
    return;
  }
  if (c1 == "VKI") {
    if (mode != Mode::IDLE) { SerialBT.println(F("Use STOP antes")); return; }
    speedKi = constrain(c2.toFloat(), 0.0f, 0.05f);
    SerialBT.printf("[VKI] %.4f\r\n", speedKi);
    return;
  }
  if (c1 == "VBASE" || c1 == "VBASEL" || c1 == "VBASER" || c1 == "VMIN" || c1 == "VMAX") {
    if (mode != Mode::IDLE) { SerialBT.println(F("Use STOP antes")); return; }
    float v = constrain(c2.toFloat(), 0.0f, 1.0f);
    if (c1 == "VMIN") speedMinDuty = fminf(v, speedMaxDuty);
    else if (c1 == "VMAX") speedMaxDuty = fmaxf(v, speedMinDuty);
    else if (c1 == "VBASEL") speedBaseDutyL = v;
    else if (c1 == "VBASER") speedBaseDutyR = v;
    else { speedBaseDutyL = v; speedBaseDutyR = v; }
    SerialBT.printf("[VEL CFG] baseL=%.3f baseR=%.3f min=%.2f max=%.2f Kp=%.4f Ki=%.4f\r\n",
      speedBaseDutyL, speedBaseDutyR, speedMinDuty, speedMaxDuty, speedKp, speedKi);
    return;
  }

  if (c1 == "MOVE") {
    if (c2.length() == 0) { SerialBT.println(F("Use MOVE 5 ou MOVE 18")); return; }
    if(pcUseNew)cmdPoseMoveCm(c2.toFloat());
    else cmdMoveCascade_cm(c2.toFloat());
    return;
  }
  if (c1 == "MOVEPD") {
    if (mode != Mode::IDLE) { SerialBT.println(F("Use STOP antes de MOVEPD")); return; }
    cmdMove_cm(c2.toFloat());
    return;
  }
  if (c1 == "MERRMAX" || c1 == "MTOL") {
    if (mode != Mode::IDLE) { SerialBT.println(F("Use STOP antes")); return; }
    if (c1 == "MERRMAX") moveMaxSyncErrorPulses = constrain(c2.toInt(), 3, 30);
    else moveFinishTolerancePulses = constrain(c2.toInt(), 0, 8);
    SerialBT.printf("[MOVE SEG] maxErro=%d pulsos | toleranciaTARGET=%d pulsos\r\n",
      moveMaxSyncErrorPulses, moveFinishTolerancePulses);
    return;
  }
  if (c1 == "MLOG") {
    if (mode != Mode::IDLE) { SerialBT.println(F("Use STOP antes")); return; }
    String v = c2; v.toUpperCase();
    if (v != "ON" && v != "OFF") { SerialBT.println(F("Use MLOG ON ou OFF")); return; }
    moveDebug = (v == "ON");
    SerialBT.printf("[MLOG] %s\r\n", moveDebug ? "ON" : "OFF");
    return;
  }
  if (c1 == "MPEAK" || c1 == "MMIN" || c1 == "MACC" || c1 == "MDEC" ||
      c1 == "MFF" || c1 == "MSTOPLEAD" || c1 == "MBRAKEMS" ||
      c1 == "MSTART" || c1 == "MSTARTMS" || c1 == "MTIME" || c1 == "MSTEP") {
    if (mode != Mode::IDLE) { SerialBT.println(F("Use STOP antes")); return; }
    if (c1 == "MPEAK") movePeakPps = constrain(c2.toFloat(), moveMinPps, 120.0f);
    else if (c1 == "MMIN") moveMinPps = constrain(c2.toFloat(), 15.0f, movePeakPps);
    else if (c1 == "MACC") moveAccelPps2 = constrain(c2.toFloat(), 50.0f, 2000.0f);
    else if (c1 == "MDEC") moveDecelPps2 = constrain(c2.toFloat(), 50.0f, 2000.0f);
    else if (c1 == "MFF") moveFfDutyPerPps = constrain(c2.toFloat(), 0.0f, 0.01f);
    else if (c1 == "MSTOPLEAD") moveStopLeadPulses = constrain(c2.toFloat(), 0.0f, 5.0f);
    else if (c1 == "MBRAKEMS") moveBrakeMs = (uint32_t)constrain(c2.toInt(), 0L, 250L);
    else if (c1 == "MSTART") moveStartDuty = constrain(c2.toFloat(), 0.0f, speedMaxDuty);
    else if (c1 == "MSTARTMS") moveStartBoostMs = (uint32_t)constrain(c2.toInt(), 0L, 250L);
    else if (c1 == "MTIME") moveMaxMs = (uint32_t)constrain(c2.toInt(), 500L, 10000L);
    else if (c1 == "MSTEP") moveMaxDutyDelta = constrain(c2.toFloat(), 0.005f, 0.20f);
    SerialBT.printf("[MOVE CFG] min=%.1f peak=%.1f PPS | acc=%.0f dec=%.0f | FF=%.4f | lead=%.1f pulsos | brake=%lu ms | start=%.2f por %lu ms | timeout=%lu ms | step=%.3f\r\n",
      moveMinPps, movePeakPps, moveAccelPps2, moveDecelPps2,
      moveFfDutyPerPps, moveStopLeadPulses, (unsigned long)moveBrakeMs,
      moveStartDuty, (unsigned long)moveStartBoostMs, (unsigned long)moveMaxMs,
      moveMaxDutyDelta);
    return;
  }
  if (c1 == "CELL") {
    if (mode != Mode::IDLE) { SerialBT.println(F("Use STOP antes de CELL")); return; }
    int n = c2.toInt();
    cmdCells(n);
    return;
  }
  if (c1 == "TURN" || c1 == "TURNPD") {
    if (mode != Mode::IDLE) { SerialBT.println(F("Use STOP antes de TURN")); return; }
    char side = (c2.length() ? c2.charAt(0) : 'R');
    float deg = (c3.length() ? c3.toFloat() : 90.0f);
    if (c1 == "TURNPD") cmdTurnSide(side, deg);
    else if(pcUseNew)cmdPoseTurn(side,deg);
    else cmdTurnCascade(side, deg);
    return;
  }
  if (c1 == "TBASEL" || c1 == "TBASER" || c1 == "TLREV" || c1 == "TRREV" || c1 == "TPEAK" || c1 == "TMIN" || c1 == "TDMIN" || c1 == "TSTART" ||
      c1 == "TSTOPLEAD" || c1 == "TBRAKEMS" || c1 == "TERRMAX" || c1 == "TTOL" || c1 == "TLOG") {
    if (mode != Mode::IDLE) { SerialBT.println(F("Use STOP antes de alterar TURN")); return; }
    if (c1 == "TBASEL") { turnBaseDutyL=constrain(c2.toFloat(), 0.0f, 1.0f); turnReverseBaseDutyL=turnBaseDutyL; }
    else if (c1 == "TBASER") { turnBaseDutyR=constrain(c2.toFloat(), 0.0f, 1.0f); turnReverseBaseDutyR=turnBaseDutyR; }
    else if (c1 == "TLREV") turnReverseBaseDutyL=constrain(c2.toFloat(), 0.0f, 1.0f);
    else if (c1 == "TRREV") turnReverseBaseDutyR=constrain(c2.toFloat(), 0.0f, 1.0f);
    else if (c1 == "TDMIN") { turnMinDuty=constrain(c2.toFloat(), 0.20f, speedMaxDuty); turnStartDuty=fmaxf(turnStartDuty, turnMinDuty); }
    else if (c1 == "TSTART") turnStartDuty=constrain(c2.toFloat(), turnMinDuty, speedMaxDuty);
    else if (c1 == "TPEAK") turnPeakPps=constrain(c2.toFloat(), turnMinPps, 100.0f);
    else if (c1 == "TMIN") turnMinPps=constrain(c2.toFloat(), 15.0f, turnPeakPps);
    else if (c1 == "TSTOPLEAD") turnStopLeadPulses=constrain(c2.toFloat(), 0.0f, 5.0f);
    else if (c1 == "TBRAKEMS") turnBrakeMs=(uint32_t)constrain(c2.toInt(), 0L, 250L);
    else if (c1 == "TERRMAX") turnMaxSyncErrorPulses=constrain(c2.toInt(), 2, 30);
    else if (c1 == "TTOL") turnFinishTolerancePulses=constrain(c2.toInt(), 0, 8);
    else {
      String v=c2; v.toUpperCase();
      if (v != "ON" && v != "OFF") { SerialBT.println(F("Use TLOG ON ou OFF")); return; }
      turnDebug=(v=="ON");
    }
    SerialBT.printf("[TURN CFG] forward L/R=%.3f/%.3f reverse L/R=%.3f/%.3f | min=%.1f peak=%.1f PPS | dutyMin=%.3f start=%.3f | lead=%.1f | brake=%lu ms | maxDiff=%d tol=%d | log=%s\r\n",
      turnBaseDutyL,turnBaseDutyR,turnReverseBaseDutyL,turnReverseBaseDutyR,turnMinPps,turnPeakPps,turnMinDuty,turnStartDuty,turnStopLeadPulses,
      (unsigned long)turnBrakeMs,turnMaxSyncErrorPulses,turnFinishTolerancePulses,
      turnDebug ? "ON":"OFF");
    return;
  }
  if (c1 == "TEST") {
    if (mode != Mode::IDLE) { SerialBT.println(F("Use STOP antes de TEST")); return; }
    cmdTest(c2.length() ? c2.charAt(0) : '?', c3.toFloat());
    return;
  }
  if (c1 == "PWMODE") {
    String modeText = c2;
    modeText.toUpperCase();
    if (modeText != "FAST" && modeText != "SLOW") {
      SerialBT.println(F("Use PWMODE FAST ou PWMODE SLOW"));
      return;
    }

    if (mode != Mode::IDLE) {
      SerialBT.println(F("Pare o motor antes de trocar PWMODE (STOP)"));
      return;
    }
    motorsStop();
    pwmDecay = modeText == "SLOW" ? PwmDecay::SLOW : PwmDecay::FAST;
    SerialBT.printf("[PWMODE] %s\r\n", pwmDecayName());
    return;
  }

  if (c1 == "KICK" || c1 == "KICKPID") {
    if (mode != Mode::IDLE) {
      SerialBT.println(F("Use STOP antes de alterar o kickstart"));
      return;
    }
    String value = c2;
    value.toUpperCase();
    if (value != "ON" && value != "OFF") {
      SerialBT.println(F("Use KICK ON/OFF ou KICKPID ON/OFF"));
      return;
    }
    bool enabled = value == "ON";
    if (c1 == "KICK") kickEnabled = enabled;
    else kickPidEnabled = enabled;
    motorsStop();
    printStatus();
    return;
  }
  if (c1 == "KPOWER" || c1 == "KMS") {
    if (mode != Mode::IDLE) {
      SerialBT.println(F("Use STOP antes de alterar o kickstart"));
      return;
    }
    if (c1 == "KPOWER") kickPower = constrain(c2.toFloat(), 0.0f, 1.0f);
    else kickDurationMs = (uint32_t)constrain(c2.toInt(), 0, 400);
    motorsStop();
    printStatus();
    return;
  }

  if (c1 == "KPD") { pidDist.Kp = c2.toFloat(); printStatus(); return; }
  if (c1 == "KDD") { pidDist.Kd = c2.toFloat(); printStatus(); return; }
  if (c1 == "KID") { pidDist.Ki = c2.toFloat(); printStatus(); return; }

  if (c1 == "KPA") { pidAngle.Kp = c2.toFloat(); printStatus(); return; }
  if (c1 == "KDA") { pidAngle.Kd = c2.toFloat(); printStatus(); return; }
  if (c1 == "KIA") { pidAngle.Ki = c2.toFloat(); printStatus(); return; }

  if (c1 == "DBL") { minDutyL = constrain(c2.toFloat(), 0.0f, 0.95f); printStatus(); return; }
  if (c1 == "DBR") { minDutyR = constrain(c2.toFloat(), 0.0f, 0.95f); printStatus(); return; }

  if (c1 == "CELLSET") { cell_cm = c2.toFloat(); printStatus(); return; }
  if (c1 == "KDIST")   { kDist   = c2.toFloat(); printStatus(); return; }
  if (c1 == "KTHETA")  { if (mode!=Mode::IDLE) { SerialBT.println(F("Use STOP antes de KTHETA")); return; } float v=c2.toFloat(); if (!isfinite(v) || v<0.2f || v>5.0f) { SerialBT.println(F("KTHETA valido: 0.2 a 5.0")); return; } kTheta=v; printStatus(); return; }

  SerialBT.println(F("Comando inválido. Use HELP."));
}


void setup() {
  Serial.begin(115200);
  SerialBT.begin("Micromouse");

  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);

  pwmAttach(IN1);
  pwmAttach(IN2);
  pwmAttach(IN3);
  pwmAttach(IN4);
  motorsStop();

  digitalWrite(PIN_EEP, LOW);
  pinMode(PIN_EEP, OUTPUT);
  digitalWrite(PIN_EEP, HIGH);
  delay(2);


  analogReadResolution(12);
  for(uint8_t i=0;i<IR_COUNT;++i) {
    pinMode(IR_PINS[i], INPUT);
    analogSetPinAttenuation(IR_PINS[i], ADC_11db);
  }


  pinMode(ENC_L, INPUT);
  pinMode(ENC_R, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENC_L), isrEncL, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_R), isrEncR, RISING);


  pidDist.Kp  = Calibration::legacyDistanceKp;
  pidDist.Ki  = 0.00f;
  pidDist.Kd  = 0.00f;
  pidDist.outMin = -1.0f;
  pidDist.outMax =  1.0f;

  pidAngle.Kp = Calibration::legacyHeadingKp;
  pidAngle.Ki = 0.00f;
  pidAngle.Kd = 0.00f;
  pidAngle.outMin = -0.6f;
  pidAngle.outMax =  0.6f;

  poseResetReference();
  tNextControl = micros() + Ts_us;

  SerialBT.println(F("Micromouse ESP32 CASCATA + NAVCURVE / NAVREVERSE experimentais; CTRL OLD disponivel. HELP"));
  Serial.println(F("DRV8833: GPIOs 16,17,19,18; EEP=GPIO25 HIGH; MOVE PI+SYNC, SPEED/SYNC mantidos"));
  nav.reset(5);
  printHelp();
  navPrintStatus();
  printStartStatus();
  navDemoHelp();
  navPrintManeuverConfig();
}

void loop() {

  uint32_t now = micros();
  if ((int32_t)(now - tNextControl) >= 0) {
    tNextControl += Ts_us;
    controlStep();
  }


  String c1, c2, c3;
  if (parseCmd(c1, c2, c3)) {
    handleCmd(c1, c2, c3);
  }


  const uint32_t ms = millis();
  if (irAnalogLog && mode == Mode::IDLE && (uint32_t)(ms-irAnalogLastMs)>=500U) {
    irAnalogLastMs = ms;
    printIrAnalog();
  }
  navTick();
}
