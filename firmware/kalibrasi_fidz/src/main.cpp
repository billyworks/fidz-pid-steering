//=====================================================================================================
// ALGORITMA PID + FIDZ INNER-LOOP + TELEMETRI CANBUS (0x120/0x121) + AUTO-KALIBRASI & LIVE TUNING
//=====================================================================================================

#include <Arduino.h>
#include <math.h>
#include <string.h>
#include "driver/twai.h"

// ==========================================
// 1. KONFIGURASI PIN & PARAMETER
// ==========================================
#define PIN_RPWM 26
#define PIN_LPWM 25

#define PIN_ENCODER_A 4
#define PIN_ENCODER_B 16
const float ENCODER_PPR = 2000.0;
const float TOTAL_PULSES_PER_REV = ENCODER_PPR * 4.0; // 8000 pulse/rev (Quadrature 4x)

#define PIN_CANBUS_TX GPIO_NUM_18
#define PIN_CANBUS_RX GPIO_NUM_17
const uint32_t CAN_STEERING_RX_ID  = 0x120;
const uint32_t CAN_TELEMETRY_TX_ID = 0x121;
const unsigned long CAN_TIMEOUT_MS = 500;

const float FULL_LOCK_STEER_DEG  = 595.0;
const float SAFE_STEER_LIMIT_DEG = 300.0;

// ==========================================
// 2. VARIABEL GLOBAL & ISR ENCODER (4X)
// ==========================================
volatile long encoderTicks = 0;
float currentAngle = 0.0;

void IRAM_ATTR readEncoderISR_A() {
  if (digitalRead(PIN_ENCODER_A) == digitalRead(PIN_ENCODER_B)) encoderTicks += 1;
  else encoderTicks -= 1;
}

void IRAM_ATTR readEncoderISR_B() {
  if (digitalRead(PIN_ENCODER_A) != digitalRead(PIN_ENCODER_B)) encoderTicks += 1;
  else encoderTicks -= 1;
}

// ==========================================
// 3. FUNGSI KENDALI MOTOR
// ==========================================
void CW(int kecepatan) {
  analogWrite(PIN_RPWM, kecepatan);
  analogWrite(PIN_LPWM, 0);
}

void CCW(int kecepatan) {
  analogWrite(PIN_RPWM, 0);
  analogWrite(PIN_LPWM, kecepatan);
}

void stop() {
  analogWrite(PIN_RPWM, 0);
  analogWrite(PIN_LPWM, 0);
}

// ==========================================
// 4. PID, FIDZ & STATE KOMUNIKASI
// ==========================================
float Kp = 18.0;
float Ki = 0.001;
float Kd = 0.649;

float b_cw  = 25.0;  // Offset kompensasi dead-zone arah CW (skala PWM 0-255)
float b_ccw = 25.0;  // Offset kompensasi dead-zone arah CCW (skala PWM 0-255)
float e_db  = 0.35;  // Pita toleransi mikro (derajat) mencegah chattering
bool fidzEnabled = true;

float setPoint   = 0.0;
float prevError  = 0.0;
float totalError = 0.0;

bool steeringEnabled = false;
bool manualTuneMode  = false; // true = kendali via GUI Serial (abaikan frame CAN)
bool openLoopPwmMode = false; // true = uji PWM konstan open-loop
int openLoopPwm      = 0;

// State Auto-Kalibrasi Ramp (RAMP_CW / RAMP_CCW)
int rampDirection = 0;          // 0 = mati, 1 = CW, -1 = CCW
int rampPwm = 0;
long rampStartTicks = 0;
unsigned long lastRampMillis = 0;
const int RAMP_MAX_PWM = 120;
const long RAMP_MOVE_TICKS = 8; // ~0.36 derajat (pada 8000 PPR) sebagai ambang gerak awal
const unsigned long RAMP_STEP_MS = 80;

String serialCmdBuffer = "";

uint8_t lastAliveCounter = 0;
unsigned long lastCanRxMillis = 0;

unsigned long prevMillis = 0;
const long interval = 20; // 50 Hz (dt = 0.02 detik)

// ==========================================
// 5. BLOK KOMPENSATOR FIXED-INVERSE DEAD-ZONE (FIDZ)
// ==========================================
float applyFIDZCompensator(float uPID, float errorDeg) {
  if (fabs(errorDeg) <= e_db) {
    return 0.0f;
  }
  if (uPID > 0.0f) {
    return uPID + b_cw;
  } else if (uPID < 0.0f) {
    return uPID - b_ccw;
  }
  return 0.0f;
}

// ==========================================
// 6. PARSING PERINTAH SERIAL (SESUAI GUI PYTHON)
// ==========================================
void handleSerialCommand(String cmd) {
  cmd.trim();
  cmd.toUpperCase();
  if (cmd.length() == 0) return;

  if (cmd == "FIDZ_ON" || cmd == "TUNE=1") {
    manualTuneMode  = true;
    openLoopPwmMode = false;
    rampDirection   = 0;
    fidzEnabled     = true;
    steeringEnabled = true;
    totalError      = 0.0f;
    prevError       = 0.0f;
  } else if (cmd == "FIDZ_OFF") {
    manualTuneMode  = true;
    openLoopPwmMode = false;
    rampDirection   = 0;
    fidzEnabled     = false;
    steeringEnabled = true;
    totalError      = 0.0f;
    prevError       = 0.0f;
  } else if (cmd == "STOP") {
    manualTuneMode  = true; // Tetap tahan mode manual agar tidak langsung ditimpa CAN Bus
    openLoopPwmMode = false;
    rampDirection   = 0;
    steeringEnabled = false;
    totalError      = 0.0f;
    prevError       = 0.0f;
    stop();
  } else if (cmd == "TUNE=0") {
    // Kembalikan kendali penuh ke CAN Bus (0x120)
    manualTuneMode  = false;
    openLoopPwmMode = false;
    rampDirection   = 0;
    steeringEnabled = false;
    totalError      = 0.0f;
    prevError       = 0.0f;
    stop();
  } else if (cmd == "ZERO") {
    noInterrupts();
    encoderTicks = 0;
    interrupts();
    currentAngle = 0.0f;
    setPoint     = 0.0f;
    totalError   = 0.0f;
    prevError    = 0.0f;
  } else if (cmd == "RAMP_CW" || cmd == "RAMP_CCW") {
    manualTuneMode  = true;
    openLoopPwmMode = false;
    steeringEnabled = true;
    rampDirection   = (cmd == "RAMP_CW") ? 1 : -1;
    rampPwm         = 5;
    noInterrupts();
    rampStartTicks  = encoderTicks;
    interrupts();
    lastRampMillis  = millis();
  } else if (cmd.startsWith("PWM_CW ")) {
    manualTuneMode  = true;
    openLoopPwmMode = true;
    rampDirection   = 0;
    steeringEnabled = true;
    openLoopPwm     = constrain(cmd.substring(7).toInt(), 0, 255);
  } else if (cmd.startsWith("PWM_CCW ")) {
    manualTuneMode  = true;
    openLoopPwmMode = true;
    rampDirection   = 0;
    steeringEnabled = true;
    openLoopPwm     = -constrain(cmd.substring(8).toInt(), 0, 255);
  } else if (cmd.startsWith("BCW ")) {
    b_cw = constrain(cmd.substring(4).toFloat(), 0.0f, 150.0f);
  } else if (cmd.startsWith("BCCW ")) {
    b_ccw = constrain(cmd.substring(5).toFloat(), 0.0f, 150.0f);
  } else if (cmd.startsWith("EDB ")) {
    e_db = constrain(cmd.substring(4).toFloat(), 0.0f, 5.0f);
  } else if (cmd.startsWith("KP ")) {
    Kp = cmd.substring(3).toFloat();
    totalError = 0.0f;
  } else if (cmd.startsWith("KI ")) {
    Ki = cmd.substring(3).toFloat();
    totalError = 0.0f;
  } else if (cmd.startsWith("KD ")) {
    Kd = cmd.substring(3).toFloat();
  } else if (cmd.startsWith("SP ")) {
    manualTuneMode  = true;
    openLoopPwmMode = false;
    rampDirection   = 0;
    steeringEnabled = true;
    float reqSp = cmd.substring(3).toFloat();
    setPoint = constrain(reqSp, -SAFE_STEER_LIMIT_DEG, SAFE_STEER_LIMIT_DEG);
  }
}

void processIncomingSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialCmdBuffer.length() > 0) {
        handleSerialCommand(serialCmdBuffer);
        serialCmdBuffer = "";
      }
    } else {
      serialCmdBuffer += c;
    }
  }
}

// ==========================================
// 7. KOMUNIKASI CAN BUS (RX & TX FEEDBACK)
// ==========================================
void processIncomingCAN() {
  twai_message_t message;

  while (twai_receive(&message, 0) == ESP_OK) {
    if (manualTuneMode) continue; // Abaikan frame CAN saat mode kalibrasi/tuning aktif

    if (message.identifier == CAN_STEERING_RX_ID &&
        !message.extd &&
        !message.rtr &&
        message.data_length_code == 8) {

      int16_t rawNormScaled = (int16_t)((uint16_t)message.data[0] |
                                        ((uint16_t)message.data[1] << 8));
      float normalizedCmd = constrain(rawNormScaled / 10000.0f, -1.0f, 1.0f);

      float targetDeg = normalizedCmd * FULL_LOCK_STEER_DEG;
      targetDeg = constrain(targetDeg, -SAFE_STEER_LIMIT_DEG, SAFE_STEER_LIMIT_DEG);

      uint8_t enableFlag = message.data[2];
      lastAliveCounter   = message.data[3];
      lastCanRxMillis    = millis();

      if (enableFlag == 1) {
        steeringEnabled = true;
        setPoint = targetDeg;
      } else {
        steeringEnabled = false;
        setPoint   = 0.0f;
        totalError = 0.0f;
        prevError  = 0.0f;
        stop();
      }
    }
  }
}

void sendSteeringFeedbackCAN(float spDeg, float actDeg) {
  twai_message_t tx_msg;
  tx_msg.identifier = CAN_TELEMETRY_TX_ID;
  tx_msg.extd = 0;
  tx_msg.rtr  = 0;
  tx_msg.data_length_code = 8;

  memcpy(&tx_msg.data[0], &spDeg, sizeof(float));
  memcpy(&tx_msg.data[4], &actDeg, sizeof(float));
  twai_transmit(&tx_msg, 0);
}

// ==========================================
// 8. INISIALISASI (SETUP)
// ==========================================
void setup() {
  Serial.begin(115200);

  pinMode(PIN_RPWM, OUTPUT);
  pinMode(PIN_LPWM, OUTPUT);
  stop();

  pinMode(PIN_ENCODER_A, INPUT_PULLUP);
  pinMode(PIN_ENCODER_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENCODER_A), readEncoderISR_A, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENCODER_B), readEncoderISR_B, CHANGE);

  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(PIN_CANBUS_TX, PIN_CANBUS_RX, TWAI_MODE_NORMAL);
  twai_timing_config_t t_config  = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f_config  = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_config, &t_config, &f_config) == ESP_OK) {
    twai_start();
  }

  delay(1000);
}

// ==========================================
// 9. PROGRAM UTAMA (LOOP 50 Hz)
// ==========================================
void loop() {
  processIncomingSerial();
  processIncomingCAN();

  noInterrupts();
  long ticks = encoderTicks;
  interrupts();
  currentAngle = (ticks / TOTAL_PULSES_PER_REV) * 360.0;

  unsigned long currentMillis = millis();
  if (currentMillis - prevMillis >= interval) {
    float dt = (currentMillis - prevMillis) / 1000.0;
    prevMillis = currentMillis;

    float error    = setPoint - currentAngle;
    float logUpid  = 0.0f;
    float logVcomp = 0.0f;
    int activeMode = 0;

    if (!manualTuneMode && steeringEnabled && (currentMillis - lastCanRxMillis > CAN_TIMEOUT_MS)) {
      steeringEnabled = false;
      totalError      = 0.0f;
      prevError       = 0.0f;
      stop();
    }

    if (steeringEnabled) {
      if (rampDirection != 0) {
        // Mode 1: Auto-Ramp pencarian ambang gesek statis b_cw / b_ccw
        if (labs(ticks - rampStartTicks) >= RAMP_MOVE_TICKS) {
          stop();
          if (rampDirection == 1) {
            b_cw = (float)rampPwm;
            Serial.print("EVENT,FOUND_BCW,");
            Serial.println(b_cw, 1);
          } else {
            b_ccw = (float)rampPwm;
            Serial.print("EVENT,FOUND_BCCW,");
            Serial.println(b_ccw, 1);
          }
          rampDirection   = 0;
          steeringEnabled = false;
        } else if (currentMillis - lastRampMillis >= RAMP_STEP_MS) {
          lastRampMillis = currentMillis;
          rampPwm++;
          if (rampPwm > RAMP_MAX_PWM) {
            stop();
            Serial.println("EVENT,TIMEOUT,120");
            rampDirection   = 0;
            steeringEnabled = false;
          } else {
            if (rampDirection == 1) CW(rampPwm);
            else CCW(rampPwm);
          }
        }
        logVcomp = (float)(rampDirection * rampPwm);
      } else if (openLoopPwmMode) {
        // Mode 2: Uji PWM konstan open-loop
        logVcomp = (float)openLoopPwm;
        if (openLoopPwm > 0) CW(openLoopPwm);
        else if (openLoopPwm < 0) CCW(-openLoopPwm);
        else stop();
      } else {
        // Mode 3: Kendali tertutup (closed-loop) PID + FIDZ
        activeMode = fidzEnabled ? 1 : 0;
        totalError = constrain(totalError + (error * dt), -1000.0f, 1000.0f);
        float errorRate = (error - prevError) / dt;

        logUpid = (Kp * error) + (Ki * totalError) + (Kd * errorRate);
        prevError = error;

        float signal = fidzEnabled ? applyFIDZCompensator(logUpid, error) : logUpid;
        signal = constrain(signal, -255.0f, 255.0f);
        logVcomp = signal;

        if (signal > 0.0f) CW((int)signal);
        else if (signal < 0.0f) CCW((int)(-signal));
        else stop();
      }
    } else {
      stop();
    }

    sendSteeringFeedbackCAN(setPoint, currentAngle);

    // Format 10 kolom sesuai parser Python:
    // DATA,sp,act,ticks,err,upid,vcomp,bcw,bccw,edb,mode
    Serial.print("DATA,");
    Serial.print(setPoint, 2);     Serial.print(",");
    Serial.print(currentAngle, 2); Serial.print(",");
    Serial.print(ticks);           Serial.print(",");
    Serial.print(error, 2);        Serial.print(",");
    Serial.print(logUpid, 2);      Serial.print(",");
    Serial.print(logVcomp, 2);     Serial.print(",");
    Serial.print(b_cw, 1);         Serial.print(",");
    Serial.print(b_ccw, 1);        Serial.print(",");
    Serial.print(e_db, 2);         Serial.print(",");
    Serial.println(activeMode);
  }
}