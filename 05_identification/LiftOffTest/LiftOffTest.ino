// 車体そのものをおもりにして、「浮き始める電圧」と「落ち始める電圧」を測る試験
//
// 目的：止まった状態の試験（StallTorque）の値が、実際に車体を持ち上げるときにも
//       そのまま使えるかを確かめる。電圧を「ゆっくり」上げ下げする。
//
// やり方
//   1. ロボットを自然に寝かせる（約 -27°）。車体は床に着いたまま。
//   2. USB をつないで、シリアルモニタを開いておく（開いていないと始まらない）。
//   3. A を押すと 3 回ブザーが鳴る。この間に両方の車輪を手でしっかり押さえる
//      （本などを前後からタイヤに当てて動かないようにしてもよい）。車体には触らない。
//   4. 1 秒間ジャイロを較正（車体を動かさない）→ 電圧を 0 V から 0.2 V/s でゆっくり上げる。
//   5. 車体が LIFT_DEG 浮いたら、その電圧を記録してブザー（高）。今度は電圧をゆっくり下げる。
//   6. 車体が一番高い位置から FALL_DEG 下がったら、その電圧を記録してブザー（低）、モータを止めて終了。
//      車体は床に戻る。
//   安全のため、45° を超えたら、または 3.0 V まで上げても浮かなければ、そこで止める。
//
// 出力：試験中に 20 ms ごとの記録がシリアルに流れ、最後に結果の行（# result ...）が出る。
//       [lift] から [end] までをコピーして送ってほしい。
//
// 注意：1 回ごとに 1 分ほど休ませる。

#include <Balboa32U4.h>
#include <Wire.h>
#include <LSM6.h>

Balboa32U4Motors motors;
Balboa32U4Encoders encoders;
Balboa32U4ButtonA buttonA;
Balboa32U4Buzzer buzzer;
LSM6 imu;

// 他の試験と同じ向きの設定（+ で車体が起き上がる）
const int8_t MOTOR_SIGN = 1;
const int8_t ENC_SIGN = 1;
const int8_t GYRO_SIGN = -1;

const int16_t SPEED_MAX = 300;
const float CPR = 1778.0;
const float GYRO_SCALE = 0.035;     // ±1000 deg/s レンジで [deg/s/LSB]

// 試験の設定
const float RAMP_V_PER_S = 0.2;     // 電圧を上げ下げする速さ [V/s]
const float V_MAX = 3.0;            // ここまで上げても浮かなければ中止 [V]
const float LIFT_DEG = 3.0;         // 「浮いた」とみなす角度 [deg]
const float FALL_DEG = 3.0;         // 一番高い位置からこれだけ下がったら「落ちた」とみなす [deg]
const float SAFE_DEG = 45.0;        // これを超えたら中止 [deg]
const int16_t ENC_MOVE = 5;         // エンコーダがこれだけ動いたら「ギアが動き始めた」とみなす [count]
const uint16_t DT_US = 4000;        // ジャイロを読む間隔（4 ms）
const uint8_t PRINT_EVERY = 5;      // 5 回に 1 回（20 ms ごと）出力

float gyroZero = 0;

void beep(uint16_t freq, uint16_t ms) { buzzer.playFrequency(freq, ms, 12); }

void setBothVolt(float volt, float vbatt)
{
  int16_t speed = (int16_t)(volt / vbatt * SPEED_MAX + 0.5);
  speed = constrain(speed, 0, SPEED_MAX);
  motors.setSpeeds(MOTOR_SIGN * speed, MOTOR_SIGN * speed);
}

void calibrateGyro()
{
  int32_t total = 0;
  const int n = 500;                  // 約 1 秒
  for (int i = 0; i < n; i++)
  {
    imu.readGyro();
    total += imu.g.y;
    delay(2);
  }
  gyroZero = (float)total / n;
}

void runTest()
{
  ledYellow(1);
  for (uint8_t i = 0; i < 3; i++) { beep(440, 100); delay(1000); }   // 車輪を押さえる時間
  calibrateGyro();

  encoders.getCountsAndResetLeft();
  encoders.getCountsAndResetRight();
  uint16_t vbattStartMv = readBatteryMillivolts();
  float vbatt = vbattStartMv / 1000.0;

  Serial.println(F("[lift]"));
  Serial.print(F("# vbatt_mV="));  Serial.print(vbattStartMv);
  Serial.print(F(" ramp_V_per_s=")); Serial.println(RAMP_V_PER_S, 2);
  Serial.println(F("t_ms,phase,v_mV,theta_cdeg,cL,cR"));

  // phase: 'u' 上げている  'd' 下げている
  char phase = 'u';
  float volt = 0, theta = 0, thetaMax = 0;
  float vEnc = -1, vLift = -1, vFall = -1, thLift = 0, thFall = 0;
  const char *endReason = "fall";
  uint32_t k = 0;
  uint32_t t0 = micros();
  uint32_t tDown = 0;                 // 下げ始めた時刻 [us]

  while (true)
  {
    while ((uint32_t)(micros() - t0) < k * DT_US) {}
    uint32_t tUs = k * DT_US;
    float dt = DT_US * 1e-6;

    // 角度（ジャイロを積分）とエンコーダ
    imu.readGyro();
    float rate = GYRO_SIGN * (imu.g.y - gyroZero) * GYRO_SCALE;
    if (k > 0) theta += rate * dt;
    int16_t cL = ENC_SIGN * encoders.getCountsLeft();
    int16_t cR = ENC_SIGN * encoders.getCountsRight();

    // 電池電圧はときどき読み直す（電流が流れると下がるため）
    if (k % 125 == 0) vbatt = readBatteryMillivolts() / 1000.0;

    if (phase == 'u')
    {
      volt = RAMP_V_PER_S * tUs * 1e-6;
      if (vEnc < 0 && (cL + cR) / 2 >= ENC_MOVE) vEnc = volt;
      if (theta >= LIFT_DEG)
      {
        vLift = volt; thLift = theta; thetaMax = theta;
        phase = 'd'; tDown = tUs;
        beep(1320, 80);
      }
      else if (volt >= V_MAX) { endReason = "no_lift"; break; }
    }
    else
    {
      volt = vLift - RAMP_V_PER_S * (tUs - tDown) * 1e-6;
      if (theta > thetaMax) thetaMax = theta;
      if (theta <= thetaMax - FALL_DEG)
      {
        vFall = volt; thFall = thetaMax;
        beep(440, 300);
        break;
      }
      if (volt <= 0) { endReason = "zero_volt"; break; }
    }
    if (theta >= SAFE_DEG) { endReason = "over_45deg"; break; }

    setBothVolt(volt, vbatt);

    if (k % PRINT_EVERY == 0)
    {
      Serial.print(tUs / 1000);               Serial.print(',');
      Serial.print(phase);                    Serial.print(',');
      Serial.print((int16_t)(volt * 1000));   Serial.print(',');
      Serial.print((int16_t)(theta * 100));   Serial.print(',');
      Serial.print(cL);                       Serial.print(',');
      Serial.println(cR);
    }
    k++;
  }
  motors.setSpeeds(0, 0);
  ledYellow(0);

  Serial.print(F("# result end=")); Serial.print(endReason);
  Serial.print(F(" v_enc="));    Serial.print(vEnc, 3);
  Serial.print(F(" v_lift="));   Serial.print(vLift, 3);
  Serial.print(F(" v_fall="));   Serial.print(vFall, 3);
  Serial.print(F(" theta_max_deg=")); Serial.print(thFall, 1);
  Serial.print(F(" vbatt_end_mV=")); Serial.println(readBatteryMillivolts());
  Serial.println(F("[end]"));
}

void setup()
{
  Wire.begin();
  Wire.setClock(400000);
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
    if (!Serial)                     // シリアルモニタが開いていないと出力で止まるので始めない
    {
      beep(220, 500);
      return;
    }
    runTest();
  }
}
