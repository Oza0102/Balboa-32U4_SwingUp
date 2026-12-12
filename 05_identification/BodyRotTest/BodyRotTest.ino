// 車輪を固定して、車体だけを回す試験
//
// 目的：モータに電圧をかけたとき、車体がどれだけの速さで起き上がるかを測り、
//       「車体の慣性 + モータの回転子の慣性」と、モータのトルク定数を求める。
//
// やり方
//   1. ロボットを自然に寝かせる（車体が床に着いた状態、約 -27°）。
//   2. USB をつないでシリアルモニタを開く（この試験はロボットが走らないので、つないだままでよい）。
//   3. A ボタンを押したら、すぐに両方の車輪を手でしっかり押さえて、回らないようにする。
//      （押してから 1.5 秒後にジャイロの較正、さらに 0.5 秒後に試験が始まる。黄色 LED が点灯中）
//   4. 車体が起き上がり、約 50° で自動的にモータが止まる（ブレーキ）。車体は手で寝かせ直す。
//   5. 結果が自動でシリアルに出る。A を押すたびに、電圧が 2.0 → 2.5 → 3.0 V の順に変わる。
//
// ボタン
//   A : 試験を 1 回実行
//   B : 直前の試験の結果をもう一度出力

#include <Balboa32U4.h>
#include <Wire.h>
#include <LSM6.h>

Balboa32U4Motors motors;
Balboa32U4Encoders encoders;
Balboa32U4ButtonA buttonA;
Balboa32U4ButtonB buttonB;
LSM6 imu;

// 起き上がり実験（04 の run_trajectory）と同じ向きの設定
const int8_t MOTOR_SIGN = 1;
const int8_t ENC_SIGN = 1;
const int8_t GYRO_SIGN = -1;      // 起き上がり実験で -1 が正しいと分かった

const float CPR = 1778.0;
const int16_t SPEED_MAX = 300;
const float GYRO_SCALE = 0.035;   // ±1000 deg/s レンジで [deg/s/LSB]

// 試験の設定
const float V_LIST[] = {2.0, 2.5, 3.0};       // モータにかける電圧 [V]
const uint8_t N_V = sizeof(V_LIST) / sizeof(V_LIST[0]);
const uint16_t DT_US = 2000;                  // 2 ms ごとに記録
const uint16_t LOG_N = 150;                   // 2 ms × 150 = 0.3 s
const float STOP_DEG = 80.0;                  // 寝た状態からこの角度だけ回ったらモータを止める

// 記録
int16_t logCL[LOG_N], logCR[LOG_N];   // エンコーダカウント（左、右）
int16_t logGyro[LOG_N];               // ジャイロで積分した角度 [0.01 deg]
uint16_t logLen = 0;
int16_t stopIndex = -1;               // モータを止めたサンプル番号（-1 は止めずに終わった）
float vTest = 0;
uint16_t vbattMv = 0;
uint8_t vIndex = 0;
float gyroZero = 0;

void setDutyFromVolt(float volt, float vbatt)
{
  float duty = constrain(volt / vbatt, -1.0, 1.0);
  int16_t speed = (int16_t)(duty * SPEED_MAX);
  motors.setSpeeds(MOTOR_SIGN * speed, MOTOR_SIGN * speed);
}

void calibrateGyro()
{
  int32_t total = 0;
  const int n = 250;
  for (int i = 0; i < n; i++)
  {
    imu.readGyro();
    total += imu.g.y;
    delay(2);
  }
  gyroZero = (float)total / n;
}

void runTrial()
{
  vTest = V_LIST[vIndex];
  vIndex = (vIndex + 1) % N_V;

  ledYellow(1);
  delay(1500);                        // ボタンを押した手を車輪に移す時間
  calibrateGyro();                    // 約 0.5 秒（車体は動かさない）

  vbattMv = readBatteryMillivolts();
  float vbatt = vbattMv / 1000.0;
  encoders.getCountsAndResetLeft();
  encoders.getCountsAndResetRight();

  float gyroDeg = 0;
  stopIndex = -1;
  logLen = 0;
  setDutyFromVolt(vTest, vbatt);
  uint32_t t0 = micros();
  for (uint16_t k = 0; k < LOG_N; k++)
  {
    while ((uint32_t)(micros() - t0) < (uint32_t)k * DT_US) {}

    int16_t cL = ENC_SIGN * encoders.getCountsLeft();
    int16_t cR = ENC_SIGN * encoders.getCountsRight();
    imu.readGyro();
    float rate = GYRO_SIGN * (imu.g.y - gyroZero) * GYRO_SCALE;   // [deg/s]
    if (k > 0) gyroDeg += rate * DT_US * 1e-6;

    logCL[k] = cL;
    logCR[k] = cR;
    logGyro[k] = (int16_t)(gyroDeg * 100);
    logLen++;

    // 車体が STOP_DEG だけ回ったらモータを止める（ブレーキ）
    float relDeg = (cL + cR) / 2.0 * 360.0 / CPR;
    if (stopIndex < 0 && relDeg >= STOP_DEG)
    {
      motors.setSpeeds(0, 0);
      stopIndex = k;
    }
  }
  motors.setSpeeds(0, 0);
  ledYellow(0);
}

void printTrial()
{
  if (logLen == 0)
  {
    Serial.println(F("まだ試験をしていません（A ボタンで実行）"));
    return;
  }
  Serial.println(F("[trial]"));
  Serial.print(F("# volt="));       Serial.print(vTest, 2);
  Serial.print(F(" vbatt_mV="));    Serial.print(vbattMv);
  Serial.print(F(" stop_index="));  Serial.println(stopIndex);
  Serial.println(F("t,counts_left,counts_right,gyro_deg"));
  for (uint16_t k = 0; k < logLen; k++)
  {
    Serial.print((uint32_t)k * DT_US * 1e-6, 3);  Serial.print(',');
    Serial.print(logCL[k]);             Serial.print(',');
    Serial.print(logCR[k]);             Serial.print(',');
    Serial.println(logGyro[k] / 100.0, 2);
  }
  Serial.println(F("[end]"));
}

void setup()
{
  Wire.begin();
  Wire.setClock(400000);              // 2 ms ごとに読むので I2C を速くする
  if (!imu.init())
  {
    while (true) { ledRed(1); delay(100); ledRed(0); delay(100); }
  }
  imu.enableDefault();
  imu.writeReg(LSM6::CTRL2_G, 0b10001000);   // 1.66 kHz, 1000 deg/s
  motors.setSpeeds(0, 0);
}

void loop()
{
  if (buttonA.getSingleDebouncedPress())
  {
    runTrial();
    printTrial();
  }
  if (buttonB.getSingleDebouncedPress()) printTrial();
}
