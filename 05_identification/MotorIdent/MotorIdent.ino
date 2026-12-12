// モータの同定（車輪を浮かせて行う）
//
// 車体を箱などに載せて、車輪が床から浮いて自由に回る状態にしてから A ボタンを押す。
// 3 つの試験を続けて行う（全部で約 45 秒）。
//   1. 動き出し試験：デューティを 0 から少しずつ上げ、車輪が動き出したデューティを記録
//   2. 定常試験  ：いくつかのデューティで回し、落ち着いた後の回転速度を記録
//   3. ステップ応答：止まった状態から 50% を入れ、回り始めの速度変化を 5 ms ごとに記録
// 終わったら USB をつないでシリアルモニタを開き、B ボタンで結果を出力する。
//
// ボタン
//   A : 試験を実行（黄色 LED が点いている間は試験中）
//   B : 結果をシリアルに出力

#include <Balboa32U4.h>

Balboa32U4Motors motors;
Balboa32U4Encoders encoders;
Balboa32U4ButtonA buttonA;
Balboa32U4ButtonB buttonB;

// 起き上がり実験（04 の run_trajectory）と同じ向きの設定
const int8_t MOTOR_SIGN = 1;
const int8_t ENC_SIGN = 1;

const float CPR = 1778.0;        // ホイール1回転あたりのエンコーダカウント
const int16_t SPEED_MAX = 300;   // setSpeeds の最大値（デューティ 100%）

// ---------------------------------------------------------------------
// 試験の設定
// ---------------------------------------------------------------------
// 1. 動き出し試験
const float BREAK_DUTY_MAX = 30.0;   // ここまで上げても動かなければ打ち切る [%]
const float BREAK_DUTY_STEP = 0.1;   // 20 ms ごとに上げるデューティ [%]
const int16_t BREAK_COUNTS = 5;      // このカウント以上回ったら「動き出した」とみなす

// 2. 定常試験
const int8_t DUTY_LIST[] = {10, 15, 20, 30, 40, 50, 60, 70, 80};   // [%]
const uint8_t N_DUTY = sizeof(DUTY_LIST);
const uint16_t SETTLE_MS = 1000;     // 回転が落ち着くまで待つ時間
const uint16_t MEASURE_MS = 500;     // この時間の平均速度を測る

// 3. ステップ応答
const int8_t STEP_DUTY = 50;         // [%]
const uint16_t STEP_N = 80;          // 5 ms × 80 = 0.4 s

// ---------------------------------------------------------------------
// 結果を入れておく変数
// ---------------------------------------------------------------------
uint16_t vbattIdleMv = 0;

float breakDuty[2][2];               // [方向 0:+ 1:-][0:左 1:右] 動き出したデューティ [%]
uint16_t breakVbattMv[2];

struct SteadyResult
{
  int8_t duty;          // [%]（負は逆回転）
  uint16_t vbattMv;     // 回している最中の電池電圧
  float omegaL, omegaR; // 車輪の角速度 [rad/s]
};
SteadyResult steady[2 * N_DUTY];

int16_t stepL[STEP_N], stepR[STEP_N];
uint16_t stepVbattMv = 0;

bool done = false;

// ---------------------------------------------------------------------
void setDuty(float dutyPercent)
{
  int16_t speed = (int16_t)(dutyPercent / 100.0 * SPEED_MAX + (dutyPercent >= 0 ? 0.5 : -0.5));
  speed = constrain(speed, -SPEED_MAX, SPEED_MAX);
  motors.setSpeeds(MOTOR_SIGN * speed, MOTOR_SIGN * speed);
}

uint16_t readVbattAvg()
{
  uint32_t total = 0;
  for (int i = 0; i < 8; i++) total += readBatteryMillivolts();
  return total / 8;
}

void resetEncoders()
{
  encoders.getCountsAndResetLeft();
  encoders.getCountsAndResetRight();
}

// 1. 動き出し試験
void runBreakaway()
{
  for (int d = 0; d < 2; d++)
  {
    int8_t dir = (d == 0) ? 1 : -1;
    breakDuty[d][0] = -1;     // -1 は「動かなかった」
    breakDuty[d][1] = -1;
    resetEncoders();
    breakVbattMv[d] = readVbattAvg();
    for (float duty = 0; duty <= BREAK_DUTY_MAX; duty += BREAK_DUTY_STEP)
    {
      setDuty(dir * duty);
      delay(20);
      int16_t cL = ENC_SIGN * encoders.getCountsLeft() * dir;
      int16_t cR = ENC_SIGN * encoders.getCountsRight() * dir;
      if (breakDuty[d][0] < 0 && abs(cL) >= BREAK_COUNTS) breakDuty[d][0] = duty;
      if (breakDuty[d][1] < 0 && abs(cR) >= BREAK_COUNTS) breakDuty[d][1] = duty;
      if (breakDuty[d][0] >= 0 && breakDuty[d][1] >= 0) break;
    }
    setDuty(0);
    delay(1000);
  }
}

// 2. 定常試験
void runSteady()
{
  uint8_t n = 0;
  for (int d = 0; d < 2; d++)
  {
    int8_t dir = (d == 0) ? 1 : -1;
    for (uint8_t i = 0; i < N_DUTY; i++)
    {
      int8_t duty = dir * DUTY_LIST[i];
      resetEncoders();
      setDuty(duty);
      delay(SETTLE_MS);

      int16_t cL0 = encoders.getCountsLeft();
      int16_t cR0 = encoders.getCountsRight();
      uint32_t t0 = micros();
      uint16_t vb = readVbattAvg();
      while (micros() - t0 < (uint32_t)MEASURE_MS * 1000) {}
      int16_t cL1 = encoders.getCountsLeft();
      int16_t cR1 = encoders.getCountsRight();
      float sec = (micros() - t0) * 1e-6;

      steady[n].duty = duty;
      steady[n].vbattMv = vb;
      steady[n].omegaL = ENC_SIGN * (cL1 - cL0) * (2 * PI / CPR) / sec;
      steady[n].omegaR = ENC_SIGN * (cR1 - cR0) * (2 * PI / CPR) / sec;
      n++;
    }
    setDuty(0);
    delay(1000);
  }
}

// 3. ステップ応答
void runStep()
{
  setDuty(0);
  delay(1000);
  resetEncoders();
  setDuty(STEP_DUTY);
  uint32_t t0 = micros();
  for (uint16_t k = 0; k < STEP_N; k++)
  {
    while ((uint32_t)(micros() - t0) < (uint32_t)k * 5000) {}
    stepL[k] = ENC_SIGN * encoders.getCountsLeft();
    stepR[k] = ENC_SIGN * encoders.getCountsRight();
  }
  stepVbattMv = readVbattAvg();   // 回っている最中の電池電圧
  setDuty(0);
}

void runAll()
{
  ledYellow(1);
  delay(1000);                    // ボタンから手を離す時間
  vbattIdleMv = readVbattAvg();
  runBreakaway();
  runSteady();
  runStep();
  setDuty(0);
  ledYellow(0);
  done = true;
}

// ---------------------------------------------------------------------
// 結果の出力（シリアルモニタの内容を全部コピーして motor_log.txt として保存する）
// ---------------------------------------------------------------------
void printResults()
{
  if (!done)
  {
    Serial.println(F("まだ試験をしていません（A ボタンで実行）"));
    return;
  }
  Serial.print(F("# vbatt_idle_mV="));
  Serial.println(vbattIdleMv);

  Serial.println(F("[breakaway]"));
  Serial.println(F("dir,duty_left,duty_right,vbatt_mV"));
  for (int d = 0; d < 2; d++)
  {
    Serial.print(d == 0 ? 1 : -1);     Serial.print(',');
    Serial.print(breakDuty[d][0], 1);  Serial.print(',');
    Serial.print(breakDuty[d][1], 1);  Serial.print(',');
    Serial.println(breakVbattMv[d]);
  }

  Serial.println(F("[steady]"));
  Serial.println(F("duty,vbatt_mV,omega_left,omega_right"));
  for (uint8_t i = 0; i < 2 * N_DUTY; i++)
  {
    Serial.print(steady[i].duty);          Serial.print(',');
    Serial.print(steady[i].vbattMv);       Serial.print(',');
    Serial.print(steady[i].omegaL, 3);     Serial.print(',');
    Serial.println(steady[i].omegaR, 3);
  }

  Serial.println(F("[step]"));
  Serial.print(F("# step_duty="));   Serial.print(STEP_DUTY);
  Serial.print(F(" vbatt_mV="));     Serial.println(stepVbattMv);
  Serial.println(F("t,counts_left,counts_right"));
  for (uint16_t k = 0; k < STEP_N; k++)
  {
    Serial.print(k * 0.005, 3);  Serial.print(',');
    Serial.print(stepL[k]);      Serial.print(',');
    Serial.println(stepR[k]);
  }
  Serial.println(F("[end]"));
}

void setup()
{
  motors.setSpeeds(0, 0);
}

void loop()
{
  if (buttonA.getSingleDebouncedPress()) runAll();
  if (buttonB.getSingleDebouncedPress()) printResults();
}
