// 助走つき起き上がり v5（値を合わせた簡略モデルで作った軌道）を開ループで流し、動きを記録する
//
// records/ の v4 の記録も、このプログラムの trajectory5.h を trajectory4.h に替えたもので取った。
// 06 の SwingupRunup.ino との違いは、助走の電圧を徐々に上げること、切り替えの判定、左右の合わせ込みの 3 つ。
//
// 1. 助走：寝たまま（約 -27°）後ろ向きに走る（車体の先端は床に着いたまま）
//    タイヤが滑らないように、電圧を TRAJ_RAMP_S 秒かけて 0 から TRAJ_V_RUNUP まで上げる
// 2. 車輪の速さが目標（約 -0.59 m/s）に達したら、trajectory5.h の電圧 V(t) を流す
//    （作り方は ../README.md。0.42 s より後は電圧がほぼ 0 なので、そのまま倒れる）
// 3. 曲がらないように、左右のカウントの差を見て、遅れた車輪の電圧を上げ、進んだ車輪の電圧を同じだけ下げる
//    （左右の平均は計画どおり。SYNC_GAIN を 0 にすると止められる）
// 姿勢のフィードバックは無いので途中で倒れる。0.5 s までの角度が計算と合うかを確かめるのが目的。
//
// やり方
//   - 自然に寝かせる。前後に 50 cm 以上空ける（後ろに助走し、前に起き上がる）。
//   - A を押したら手を離し、何にも触らない（2 秒後に開始。最初の 1 秒でジャイロを較正）。
//    切り替えの判定は、5 ms ごとに直前 20 ms の左右の合計カウントで行う（1 カウントの丸めの影響を減らすため）
//   - 助走で目標の速さに 0.6 s 以内に届かなければ、起き上がりはせずに止まる（赤 LED）。
//     そのときも B で記録（助走の結果）を出力してほしい。
//   - 終わったら USB をつないで B で記録を出力する。できれば横から動画も撮る。
//
// ボタン
//   A : 実行   B : 記録を出力

#include <Balboa32U4.h>
#include <Wire.h>
#include <LSM6.h>
#include "trajectory5.h"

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
const uint16_t RUNUP_TIMEOUT_MS = 600;         // これまでに目標の速さに届かなければ中止
// 左右の合わせ込み
const float SYNC_GAIN = 0.009;                 // カウントの差 1 あたりに足し引きする電圧 [V]
const float SYNC_MAX = 0.8;                    // 足し引きの上限 [V]
const uint8_t TRIG_STEPS = 4;                  // 速さを見る幅：4 区間 = 20 ms

// 安全のための停止
const float THETA_STOP_DEG = 130.0;

// 記録（起き上がり部分のみ、10 ms ごと）
const uint16_t EXTRA_N = 20;                   // 軌道の後、モータを止めて記録を続ける区間数（0.1 s）
const uint16_t LOG_EVERY = 2;
const uint16_t LOG_N = (TRAJ_N + EXTRA_N) / LOG_EVERY + 1;
int16_t logTheta[LOG_N];   // [0.01 deg]
int16_t logCL[LOG_N];      // 起き上がり開始からの左カウント
int16_t logCR[LOG_N];      // 右カウント
int16_t logVolt[LOG_N];    // 指令電圧 [mV]
int16_t logVbatt[LOG_N];   // 電池電圧 [mV]
uint16_t logLen = 0;

// 助走の記録（20 ms ごとの左右のカウント）
const uint8_t RUN_N = RUNUP_TIMEOUT_MS / 20 + 1;
int16_t runCL[RUN_N], runCR[RUN_N];
uint8_t runLen = 0;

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

int16_t sumCounts()   // 左右の合計
{
  return ENC_SIGN * (encoders.getCountsLeft() + encoders.getCountsRight());
}

float omegaFrom(int16_t dSum, float t)   // 合計カウントの変化 → 車輪の角速度 [rad/s]
{
  return dSum * (PI / CPR) / t;
}

int16_t toSpeed(float volt, float vbatt)      // 電圧 [V] を、そのときの電池電圧でデューティに直す
{
  return MOTOR_SIGN * (int16_t)(constrain(volt / vbatt, -1.0, 1.0) * SPEED_MAX);
}

// 左右の平均が volt になるように出す。走り始めてからのカウントの差（左 - 右）で左右に振り分ける
void setVolt(float volt, float vbatt)
{
  int16_t diff = ENC_SIGN * (encoders.getCountsLeft() - encoders.getCountsRight());
  float u = constrain(SYNC_GAIN * diff, -SYNC_MAX, SYNC_MAX);
  motors.setSpeeds(toSpeed(volt - u, vbatt), toSpeed(volt + u, vbatt));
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
  runLen = 0;
  runupOk = false;

  // ---- 1. 助走 ----
  ledRed(1);
  int16_t hist[TRIG_STEPS + 1] = {0};                 // 直前 20 ms の合計カウント（k % 5 番目に入れる）
  uint32_t t0 = micros();
  uint16_t k = 0;
  while (true)
  {
    while ((uint32_t)(micros() - t0) < (uint32_t)k * TRAJ_DT_US) {}
    if (k > 0) theta += readGyroRate() * dt;
    vbatt = readBatteryMillivolts() / 1000.0;
    setVolt(TRAJ_V_RUNUP * min(1.0, (k + 1) * dt / TRAJ_RAMP_S), vbatt);
    if (k % 4 == 0 && runLen < RUN_N)
    {
      runCL[runLen] = ENC_SIGN * encoders.getCountsLeft();
      runCR[runLen] = ENC_SIGN * encoders.getCountsRight();
      runLen++;
    }
    int16_t c = sumCounts();                          // 5 ms ごとに、直前 20 ms の動きを見る
    hist[k % (TRIG_STEPS + 1)] = c;
    int16_t d = c - hist[(k + 1) % (TRIG_STEPS + 1)]; // 20 ms 前との差（k < 4 のうちは 0 との差）
    omegaAtSwitch = omegaFrom(d, TRIG_STEPS * dt);
    if (k >= TRIG_STEPS && d <= -TRAJ_TRIGGER_COUNTS)
    {
      runupOk = true;
      break;
    }
    if ((uint32_t)k * TRAJ_DT_US / 1000 >= RUNUP_TIMEOUT_MS) break;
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
  Serial.println(F("# traj=v5"));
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
  Serial.println(F("# runup: t,cL,cR"));       // 助走の開始からの時刻とカウント
  for (uint8_t i = 0; i < runLen; i++)
  {
    Serial.print(i * 0.02, 2);  Serial.print(',');
    Serial.print(runCL[i]);     Serial.print(',');
    Serial.println(runCR[i]);
  }
}

void loop()
{
  if (buttonA.getSingleDebouncedPress()) run();
  if (buttonB.getSingleDebouncedPress()) printLog();
}
