// 起き上がり軌道の開ループ再生：床から開始・左右別記録版（モデル検証用）
//
// 04 の run_trajectory と同じ方法で電圧を流す（軌道は、04 のものを作り直す前の版）。違いは次の 3 点。
//   1. 指で支えず、自然に寝かせた状態（約 -27°、車体の先端が床に着いた状態）から始める
//   2. 左右のエンコーダを別々に記録する（左右差・向きの変化を見る）
//   3. 電池電圧も 10 ms ごとに記録する（電流が流れたときの電圧降下を見る）
//
// やり方
//   - ロボットを机の上に自然に寝かせる。車体の先端の向き（前方）に 40 cm ほど空ける。
//   - A を押したら手を離し、何にも触らない（2 秒後に開始。最初の 1 秒でジャイロを較正）。
//   - 終わったら USB をつないで B で記録を出力する。できれば横から動画も撮る。
//
// ボタン
//   A : 起き上がり実行（押してから 2 秒後に開始。最初の 1 秒でジャイロを較正するので触らない）
//   B : 直前の実行の記録をシリアルに出力する（USB をつないでシリアルモニタを開いてから押す）
//   C : 向きの確認モード（モータを一瞬回す → 10 秒間センサの値を表示）
//
// 必要なライブラリ：Balboa32U4、LSM6（Balancer サンプルと同じ）

#include <Balboa32U4.h>
#include <Wire.h>
#include <LSM6.h>
#include "trajectory.h"

Balboa32U4Motors motors;
Balboa32U4Encoders encoders;
Balboa32U4ButtonA buttonA;
Balboa32U4ButtonB buttonB;
Balboa32U4ButtonC buttonC;
LSM6 imu;

// ---------------------------------------------------------------------
// 向きの設定（最初に C の確認モードで調べて、必要なら -1 に変える）
//   +x 方向 = 寝た状態で車体（重心）がある側。モデルでは +τ でこの向きに進む
//   +θ 方向 = 車体が起き上がる向き
// ---------------------------------------------------------------------
const int8_t MOTOR_SIGN = 1;   // setSpeeds(+) で +x 方向に進むなら 1、逆なら -1
const int8_t ENC_SIGN = 1;     // +x 方向に進むとき、エンコーダのカウントが増えるなら 1
const int8_t GYRO_SIGN = -1;   // 車体を起こす向きに回したとき、角速度が正になる向き（実験 1 で確認済み）

const float THETA0_DEG = -27.0; // 自然に寝かせたときの車体角 [deg]（実測）

// 逆起電力の補正に使う車輪の角速度
//   true  : 計画した角速度を使う（車輪が回り出せなくても、計画どおりの電圧をかける）
//   false : エンコーダで測った角速度を使う（車輪が止まったままだと電圧が小さいままになる）
const bool USE_PLANNED_OMEGA = true;

// ---------------------------------------------------------------------
// モータ（ホイール軸換算、1輪あたり。シャーシ側ギア 2.88:1）
// ---------------------------------------------------------------------
const float RA = 3.75;         // 巻線抵抗 [Ohm]
const float KT = 0.194;        // トルク定数 [N m/A]
const float KE = 0.264;        // 逆起電力定数 [V s/rad]
const float CPR = 1778.0;      // ホイール1回転あたりのエンコーダカウント
const int16_t SPEED_MAX = 300; // setSpeeds の最大値（デューティ 100%）

// ジャイロ：±1000 deg/s レンジで 0.035 deg/s/LSB（LSM6DS33 のデータシート値）
const float GYRO_SCALE = 0.035 * PI / 180.0;   // [rad/s/LSB]

// ---------------------------------------------------------------------
// 記録（SRAM が 2.5 KB しかないので、10 ms ごとに int16 で 5 つ）
// ---------------------------------------------------------------------
const uint16_t EXTRA_N = 60;                         // 軌道の後、モータを止めて記録を続ける区間数（0.3 s）
const uint16_t LOG_EVERY = 2;                        // 2 区間（10 ms）ごとに記録
const uint16_t LOG_N = (TRAJ_N + EXTRA_N) / LOG_EVERY + 1;
int16_t logTheta[LOG_N];   // 車体角 [0.01 deg]
int16_t logCL[LOG_N];      // 左のエンコーダカウント（車体に対する車輪の回転）
int16_t logCR[LOG_N];      // 右のエンコーダカウント
int16_t logVolt[LOG_N];    // モータに指令した電圧 [mV]
int16_t logVbatt[LOG_N];   // 電池電圧 [mV]（電流が流れている間の値）
uint16_t logLen = 0;
uint16_t batteryMv = 0;

float gyroZero = 0;

void setup()
{
  Wire.begin();
  if (!imu.init())
  {
    // IMU が見つからないときは赤 LED を点滅させて止まる
    while (true)
    {
      ledRed(1); delay(100); ledRed(0); delay(100);
    }
  }
  imu.enableDefault();
  imu.writeReg(LSM6::CTRL2_G, 0b01011000);   // 208 Hz, 1000 deg/s
  motors.setSpeeds(0, 0);
}

// 車体が静止している間にジャイロのゼロ点を求める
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

float readGyroRate()   // +θ 方向の角速度 [rad/s]
{
  imu.readGyro();
  return GYRO_SIGN * (imu.g.y - gyroZero) * GYRO_SCALE;
}

int16_t readCounts()   // 左右平均のカウント（+x 方向が正）
{
  int16_t left = encoders.getCountsLeft();
  int16_t right = encoders.getCountsRight();
  return ENC_SIGN * (int16_t)(((int32_t)left + right) / 2);
}

void setMotors(int16_t speed)
{
  speed = constrain(speed, -SPEED_MAX, SPEED_MAX);
  motors.setSpeeds(MOTOR_SIGN * speed, MOTOR_SIGN * speed);
}

// ---------------------------------------------------------------------
// 起き上がりの実行
// ---------------------------------------------------------------------
void runSwingup()
{
  ledYellow(1);
  delay(1000);                 // ボタンから手を離す時間
  calibrateGyro();             // 約 1 秒
  ledYellow(0);

  batteryMv = readBatteryMillivolts();
  float vBatt = batteryMv / 1000.0;

  encoders.getCountsAndResetLeft();
  encoders.getCountsAndResetRight();

  float theta = THETA0_DEG * PI / 180.0;
  int16_t countsPrev = 0;
  const float dt = TRAJ_DT_US * 1e-6;
  logLen = 0;

  ledGreen(1);
  uint32_t t0 = micros();
  for (uint16_t k = 0; k <= TRAJ_N + EXTRA_N; k++)
  {
    // 5 ms ごとに処理する
    while ((uint32_t)(micros() - t0) < (uint32_t)k * TRAJ_DT_US) {}

    // センサ
    float rate = readGyroRate();
    if (k > 0) theta += rate * dt;
    int16_t counts = readCounts();
    float omegaRel = (counts - countsPrev) * (2 * PI / CPR) / dt;   // 車体に対する車輪の角速度 [rad/s]
    countsPrev = counts;

    // トルク指令 → モータ電圧 → デューティ
    float volt = 0;
    if (k < TRAJ_N)
    {
      float tau = pgm_read_float(&trajTau[k]);             // 2輪合計
      float omegaFF = USE_PLANNED_OMEGA ? pgm_read_float(&trajOmega[k]) : omegaRel;
      volt = RA / KT * (tau / 2) + KE * omegaFF;           // 1輪あたりに必要な電圧
      float duty = constrain(volt / vBatt, -1.0, 1.0);
      setMotors((int16_t)(duty * SPEED_MAX));
    }
    else
    {
      setMotors(0);            // 軌道が終わったらモータを止める
    }

    // 記録
    if (k % LOG_EVERY == 0 && logLen < LOG_N)
    {
      logTheta[logLen] = (int16_t)(theta * 180.0 / PI * 100.0);
      logCL[logLen] = ENC_SIGN * encoders.getCountsLeft();
      logCR[logLen] = ENC_SIGN * encoders.getCountsRight();
      logVolt[logLen] = (int16_t)(volt * 1000.0);
      logVbatt[logLen] = (int16_t)readBatteryMillivolts();
      logLen++;
    }
  }
  setMotors(0);
  ledGreen(0);
}

// ---------------------------------------------------------------------
// 記録の出力（シリアルモニタからコピーして log.csv として保存する）
// ---------------------------------------------------------------------
void printLog()
{
  Serial.print(F("# battery_mV="));
  Serial.println(batteryMv);
  Serial.print(F("# theta0_deg="));
  Serial.println(THETA0_DEG, 1);
  Serial.println(F("t,theta_deg,cL,cR,volt,vbatt"));
  float dtLog = TRAJ_DT_US * 1e-6 * LOG_EVERY;
  for (uint16_t i = 0; i < logLen; i++)
  {
    Serial.print(i * dtLog, 3);          Serial.print(',');
    Serial.print(logTheta[i] / 100.0, 2); Serial.print(',');
    Serial.print(logCL[i]);               Serial.print(',');
    Serial.print(logCR[i]);               Serial.print(',');
    Serial.print(logVolt[i] / 1000.0, 3); Serial.print(',');
    Serial.println(logVbatt[i] / 1000.0, 3);
  }
}

// ---------------------------------------------------------------------
// 向きの確認モード
// ---------------------------------------------------------------------
void checkMode()
{
  // 1. 寝かせた状態でモータを 0.2 秒だけ弱く回す → +x 方向（車体がある側）に進めば MOTOR_SIGN は正しい
  delay(1000);
  encoders.getCountsAndResetLeft();
  encoders.getCountsAndResetRight();
  setMotors(60);               // デューティ 20%
  delay(200);
  setMotors(0);
  delay(300);
  Serial.print(F("motor test: counts = "));
  Serial.println(readCounts());   // +x に進んでいれば正になるのが正しい

  // 2. 10 秒間、センサの値を表示する
  //    車体を手で起こす向きに回す → rate が正なら GYRO_SIGN は正しい
  //    車輪を +x 方向に転がす   → counts が増えれば ENC_SIGN は正しい
  calibrateGyro();
  float theta = 0;
  uint32_t tStart = millis(), tPrint = 0, tPrev = micros();
  while (millis() - tStart < 10000)
  {
    float rate = readGyroRate();
    uint32_t now = micros();
    theta += rate * (now - tPrev) * 1e-6;
    tPrev = now;
    if (millis() - tPrint > 100)
    {
      tPrint = millis();
      Serial.print(F("rate[deg/s]="));  Serial.print(rate * 180 / PI, 1);
      Serial.print(F("  theta[deg]=")); Serial.print(theta * 180 / PI, 1);
      Serial.print(F("  counts="));     Serial.println(readCounts());
    }
    delay(5);
  }
}

void loop()
{
  if (buttonA.getSingleDebouncedPress()) runSwingup();
  if (buttonB.getSingleDebouncedPress()) printLog();
  if (buttonC.getSingleDebouncedPress()) checkMode();
}
