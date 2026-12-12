// 助走つき起き上がり：開ループ再生（モデル検証用）
//
// 1. 助走：寝たまま（約 -27°）後ろ向きに全力で走る（車体の先端は床に着いたまま）
// 2. 車輪の速さが TRAJ_V0_MPS（-0.55 m/s）に達したら、trajectory2.h の電圧 V(t) を流す
//    （swingup_v2.py で、実測パラメータのモデルから作った軌道。-27° → 80° を 1.0 s で）
// フィードバックは無いので途中で倒れる。最初の 0.2〜0.3 s が計画と合うかを確かめるのが目的。
//
// やり方
//   - 自然に寝かせる。前後に 50 cm 以上空ける（後ろに助走し、前に起き上がる）。
//   - A を押したら手を離し、何にも触らない（2 秒後に開始。最初の 1 秒でジャイロを較正）。
//   - 助走で目標の速さに 0.6 s 以内に届かなければ、起き上がりはせずに止まる（赤 LED）。
//     そのときも B で記録（助走の結果）を出力してほしい。
//   - 終わったら USB をつないで B で記録を出力する。できれば横から動画も撮る。
//
// ボタン
//   A : 実行   B : 記録を出力

#include <Balboa32U4.h>
#include <Wire.h>
#include <LSM6.h>
#include "trajectory2.h"

Balboa32U4Motors motors;
Balboa32U4Encoders encoders;
Balboa32U4ButtonA buttonA;
Balboa32U4ButtonB buttonB;
LSM6 imu;

// 向き（これまでの試験で確認済み）
const int8_t MOTOR_SIGN = 1;
const int8_t ENC_SIGN = 1;
const int8_t GYRO_SIGN = -1;
const float THETA0_DEG = -27.0;     // 自然に寝かせたときの車体角

const float R_WHEEL = 0.04;         // 車輪半径 [m]
const float CPR = 1778.0;
const int16_t SPEED_MAX = 300;
const float GYRO_SCALE = 0.035 * PI / 180.0;   // [rad/s/LSB]

// 助走
const float V_RUNUP = -6.5;                    // 助走の電圧 [V]（後ろ向き）
const uint16_t RUNUP_TIMEOUT_MS = 600;         // これまでに目標の速さに届かなければ中止
const float OMEGA_TRIGGER = TRAJ_V0_MPS / R_WHEEL;   // 目標の車輪の角速度 [rad/s]（負）

// 安全のための停止
const float THETA_STOP_DEG = 130.0;

// 記録（起き上がり部分のみ、10 ms ごと）
const uint16_t EXTRA_N = 60;                   // 軌道の後、モータを止めて記録を続ける区間数（0.3 s）
const uint16_t LOG_EVERY = 2;
const uint16_t LOG_N = (TRAJ_N + EXTRA_N) / LOG_EVERY + 1;
int16_t logTheta[LOG_N];   // [0.01 deg]
int16_t logCL[LOG_N];      // 起き上がり開始からの左カウント
int16_t logCR[LOG_N];      // 右カウント
int16_t logVolt[LOG_N];    // 指令電圧 [mV]
int16_t logVbatt[LOG_N];   // 電池電圧 [mV]
uint16_t logLen = 0;

// 助走の結果
uint16_t runupMs = 0;
float omegaAtSwitch = 0;
float thetaAtSwitchDeg = 0;
bool runupOk = false;
uint16_t batteryMv = 0;
float gyroZero = 0;

void setup()
{
  Wire.begin();
  if (!imu.init())
  {
    while (true) { ledRed(1); delay(100); ledRed(0); delay(100); }
  }
  imu.enableDefault();
  imu.writeReg(LSM6::CTRL2_G, 0b01011000);   // 208 Hz, 1000 deg/s
  motors.setSpeeds(0, 0);
}

void calibrateGyro()
{
  int32_t total = 0;
  const int n = 200;
  for (int i = 0; i < n; i++)
  {
    imu.readGyro();
    total += imu.g.y;
    delay(5);
  }
  gyroZero = (float)total / n;
}

float readGyroRate()   // [rad/s]
{
  imu.readGyro();
  return GYRO_SIGN * (imu.g.y - gyroZero) * GYRO_SCALE;
}

int16_t avgCounts()
{
  return ENC_SIGN * (int16_t)(((int32_t)encoders.getCountsLeft() + encoders.getCountsRight()) / 2);
}

// 電圧 [V] を、そのときの電池電圧でデューティに直して出す
void setVolt(float volt, float vbatt)
{
  float duty = constrain(volt / vbatt, -1.0, 1.0);
  int16_t speed = (int16_t)(duty * SPEED_MAX);
  motors.setSpeeds(MOTOR_SIGN * speed, MOTOR_SIGN * speed);
}

void run()
{
  ledYellow(1);
  delay(1000);
  calibrateGyro();
  ledYellow(0);

  batteryMv = readBatteryMillivolts();
  float vbatt = batteryMv / 1000.0;
  encoders.getCountsAndResetLeft();
  encoders.getCountsAndResetRight();
  float theta = THETA0_DEG * PI / 180.0;
  const float dt = TRAJ_DT_US * 1e-6;
  logLen = 0;
  runupOk = false;

  // ---- 1. 助走 ----
  ledRed(1);
  int16_t cPrev = 0;
  uint32_t t0 = micros();
  uint16_t k = 0;
  while (true)
  {
    while ((uint32_t)(micros() - t0) < (uint32_t)k * TRAJ_DT_US) {}
    if (k > 0) theta += readGyroRate() * dt;
    vbatt = readBatteryMillivolts() / 1000.0;
    setVolt(V_RUNUP, vbatt);
    if (k % 2 == 0)                                   // 10 ms ごとに速さを見る
    {
      int16_t c = avgCounts();
      float omega = (c - cPrev) * (2 * PI / CPR) / (2 * dt);
      cPrev = c;
      if (k > 0 && omega <= OMEGA_TRIGGER)
      {
        runupOk = true;
        omegaAtSwitch = omega;
        break;
      }
    }
    if ((uint32_t)k * TRAJ_DT_US / 1000 >= RUNUP_TIMEOUT_MS)
    {
      int16_t c = avgCounts();
      omegaAtSwitch = (c - cPrev) * (2 * PI / CPR) / (2 * dt);
      break;
    }
    k++;
  }
  runupMs = (uint32_t)k * TRAJ_DT_US / 1000;
  thetaAtSwitchDeg = theta * 180.0 / PI;
  ledRed(0);
  if (!runupOk)
  {
    motors.setSpeeds(0, 0);
    ledRed(1);                                        // 中止（赤 LED が付いたまま）
    return;
  }

  // ---- 2. 起き上がり（記録の 0 秒・0 カウントはここ） ----
  ledGreen(1);
  int16_t cL0 = encoders.getCountsLeft(), cR0 = encoders.getCountsRight();
  t0 = micros();
  bool stopped = false;
  for (k = 0; k <= TRAJ_N + EXTRA_N; k++)
  {
    while ((uint32_t)(micros() - t0) < (uint32_t)k * TRAJ_DT_US) {}
    theta += readGyroRate() * dt;
    vbatt = readBatteryMillivolts() / 1000.0;

    float volt = 0;
    if (theta * 180.0 / PI > THETA_STOP_DEG) stopped = true;
    if (k < TRAJ_N && !stopped)
    {
      volt = pgm_read_float(&trajV[k]);
      setVolt(volt, vbatt);
    }
    else
    {
      motors.setSpeeds(0, 0);
    }

    if (k % LOG_EVERY == 0 && logLen < LOG_N)
    {
      logTheta[logLen] = (int16_t)(theta * 180.0 / PI * 100.0);
      logCL[logLen] = ENC_SIGN * (encoders.getCountsLeft() - cL0);
      logCR[logLen] = ENC_SIGN * (encoders.getCountsRight() - cR0);
      logVolt[logLen] = (int16_t)(volt * 1000.0);
      logVbatt[logLen] = (int16_t)(vbatt * 1000.0);
      logLen++;
    }
  }
  motors.setSpeeds(0, 0);
  ledGreen(0);
}

void printLog()
{
  Serial.print(F("# battery_mV="));      Serial.println(batteryMv);
  Serial.print(F("# theta0_deg="));      Serial.println(THETA0_DEG, 1);
  Serial.print(F("# runup_ok="));        Serial.println(runupOk ? 1 : 0);
  Serial.print(F("# runup_ms="));        Serial.println(runupMs);
  Serial.print(F("# omega_switch="));    Serial.println(omegaAtSwitch, 2);
  Serial.print(F("# v_switch_mps="));    Serial.println(omegaAtSwitch * R_WHEEL, 3);
  Serial.print(F("# theta_switch_deg="));Serial.println(thetaAtSwitchDeg, 2);
  Serial.println(F("t,theta_deg,cL,cR,volt,vbatt"));
  float dtLog = TRAJ_DT_US * 1e-6 * LOG_EVERY;
  for (uint16_t i = 0; i < logLen; i++)
  {
    Serial.print(i * dtLog, 3);           Serial.print(',');
    Serial.print(logTheta[i] / 100.0, 2); Serial.print(',');
    Serial.print(logCL[i]);               Serial.print(',');
    Serial.print(logCR[i]);               Serial.print(',');
    Serial.print(logVolt[i] / 1000.0, 3); Serial.print(',');
    Serial.println(logVbatt[i] / 1000.0, 3);
  }
}

void loop()
{
  if (buttonA.getSingleDebouncedPress()) run();
  if (buttonB.getSingleDebouncedPress()) printLog();
}
