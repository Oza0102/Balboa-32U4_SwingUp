// 止まった状態のトルク（ストールトルク）の測定
//
// 目的：車輪が回らない状態（ω = 0）で、電圧とトルクの関係を測る。
//       ω = 0 なので逆起電力（Ke）の影響がなく、Kt/Ra と摩擦だけが分かる。
//
// 準備
//   - MotorIdent と同じように、車体を箱に載せて車輪を浮かせる。
//   - 測る側の車輪に定規をテープで固定し、軸から決まった距離（例 10 cm）の点をスケールに載せる。
//   - 車体は手でしっかり押さえる（車輪と定規には触らない）。
//   - USB をつないでシリアルモニタを開いておく（結果は測定後に自動で出る）。
//
// ボタン
//   B : 測る車輪と向きを切り替え（左+ → 左- → 右+ → 右- → …）。シリアルに表示する
//   C : 向きの確認（1.0 V を 0.3 秒だけかける）。定規のどちら側が下がるかを見る
//   A : 測定開始。3 回鳴った後に始まり、段が変わるたびにブザーが鳴る
//
// 電圧の段：0 V → 0.5, 1.0, …, 3.0, 4.0, 5.0 V（上り）→ 4.0, 3.0, 2.5, …, 0.5 V（下り）→ 0 V。
// 1 段 2.5 秒、全部で 17 段（約 43 秒）。
// 出力の grams の列に、各段の終わり（次のブザーの直前）に読んだスケールの値を書き込む。
//
// 注意：車輪が止まった状態で電流を流し続けるとモータが熱くなる。
//       5 V では約 1.3 A 流れる。1 回の測定のあとは 3 分ほど休ませ、モータが温かければさらに待つ。

#include <Balboa32U4.h>

Balboa32U4Motors motors;
Balboa32U4Encoders encoders;
Balboa32U4ButtonA buttonA;
Balboa32U4ButtonB buttonB;
Balboa32U4ButtonC buttonC;
Balboa32U4Buzzer buzzer;

// 他の試験と同じ向きの設定（+ は BodyRotTest で車体が起き上がった向き）
const int8_t MOTOR_SIGN = 1;
const int8_t ENC_SIGN = 1;

const int16_t SPEED_MAX = 300;    // setSpeeds の最大値（デューティ 100%）
const float CPR = 1778.0;

// 試験の設定
// 3 V までは 0.5 V 刻み、それより上は 1 V 刻み（大きな電流を流す時間を短くするため）
const float V_UP[] = {0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0};   // 上りの電圧 [V]
const uint8_t N_UP = sizeof(V_UP) / sizeof(V_UP[0]);
const float V_DOWN[] = {4.0, 3.0, 2.5, 2.0, 1.5, 1.0, 0.5};      // 下りの電圧 [V]
const uint8_t N_DOWN = sizeof(V_DOWN) / sizeof(V_DOWN[0]);
const uint16_t STEP_MS = 2500;    // 1 段の長さ
const float CHECK_V = 1.0;        // 向きの確認でかける電圧
const uint16_t CHECK_MS = 300;

// 段の数：0 V + 上り + 下り + 0 V
const uint8_t N_STEP = 1 + N_UP + N_DOWN + 1;

struct StepLog
{
  char phase;     // 'z':0 V  'u':上り  'd':下り
  float vCmd;     // 目標の電圧 [V]
  float vAct;     // 実際にかけた電圧 [V]（その段の電池電圧で計算）
  int16_t enc;    // 測定開始からのエンコーダカウント（車輪が動いていないかの確認用）
};
StepLog logs[N_STEP];

uint8_t config = 0;     // 0:左+  1:左-  2:右+  3:右-
uint8_t runConfig = 0;  // 測定したときの設定
uint16_t vbattIdleMv = 0;
bool done = false;

bool isLeft(uint8_t c) { return c < 2; }
int8_t dirOf(uint8_t c) { return (c % 2 == 0) ? 1 : -1; }

void printConfig()
{
  Serial.print(F("測る車輪: "));
  Serial.print(isLeft(config) ? F("左") : F("右"));
  Serial.print(F("   向き: "));
  Serial.println(dirOf(config) > 0 ? F("+（起き上がり方向）") : F("-"));
}

// 選んだ車輪だけに電圧をかける。実際にかかる電圧を vAct に返す
void setWheelVolt(uint8_t c, float volt, float vbatt, float *vAct)
{
  int16_t speed = (int16_t)(volt / vbatt * SPEED_MAX + 0.5);
  speed = constrain(speed, 0, SPEED_MAX);
  *vAct = speed * vbatt / SPEED_MAX;
  int16_t s = MOTOR_SIGN * dirOf(c) * speed;
  if (isLeft(c)) motors.setSpeeds(s, 0);
  else           motors.setSpeeds(0, s);
}

int16_t readCounts(uint8_t c)
{
  return ENC_SIGN * (isLeft(c) ? encoders.getCountsLeft() : encoders.getCountsRight());
}

void runStep(uint8_t i, char phase, float vCmd)
{
  buzzer.playFrequency(phase == 'd' ? 660 : 880, 80, 12);
  float vAct;
  float vbatt = readBatteryMillivolts() / 1000.0;
  setWheelVolt(runConfig, vCmd, vbatt, &vAct);
  delay(500);
  vbatt = readBatteryMillivolts() / 1000.0;   // 電流が流れている間の電池電圧で合わせ直す
  setWheelVolt(runConfig, vCmd, vbatt, &vAct);
  delay(STEP_MS - 500);

  logs[i].phase = phase;
  logs[i].vCmd = vCmd;
  logs[i].vAct = vAct;
  logs[i].enc = readCounts(runConfig);
}

void runAll()
{
  runConfig = config;
  ledYellow(1);
  for (uint8_t i = 0; i < 3; i++)     // 3 秒の間に車体を押さえる
  {
    buzzer.playFrequency(440, 100, 12);
    delay(1000);
  }
  vbattIdleMv = readBatteryMillivolts();
  encoders.getCountsAndResetLeft();
  encoders.getCountsAndResetRight();

  uint8_t n = 0;
  runStep(n++, 'z', 0.0);
  for (uint8_t i = 0; i < N_UP; i++) runStep(n++, 'u', V_UP[i]);
  for (uint8_t i = 0; i < N_DOWN; i++) runStep(n++, 'd', V_DOWN[i]);
  runStep(n++, 'z', 0.0);

  motors.setSpeeds(0, 0);
  buzzer.playFrequency(1320, 400, 12);   // 終わりの合図
  ledYellow(0);
  done = true;
}

void printResults()
{
  Serial.println(F("[run]"));
  Serial.print(F("# wheel="));        Serial.print(isLeft(runConfig) ? 'L' : 'R');
  Serial.print(F(" dir="));           Serial.print(dirOf(runConfig));
  Serial.print(F(" vbatt_idle_mV=")); Serial.println(vbattIdleMv);
  Serial.println(F("step,phase,v_cmd,v_act,enc,grams"));
  for (uint8_t i = 0; i < N_STEP; i++)
  {
    Serial.print(i);                  Serial.print(',');
    Serial.print(logs[i].phase == 'z' ? F("zero") : (logs[i].phase == 'u' ? F("up") : F("down")));
    Serial.print(',');
    Serial.print(logs[i].vCmd, 2);    Serial.print(',');
    Serial.print(logs[i].vAct, 3);    Serial.print(',');
    Serial.print(logs[i].enc);        Serial.println(',');   // この後ろに grams を書き込む
  }
  Serial.println(F("[end]"));
}

void checkDirection()
{
  float vAct;
  float vbatt = readBatteryMillivolts() / 1000.0;
  setWheelVolt(config, CHECK_V, vbatt, &vAct);
  delay(CHECK_MS);
  motors.setSpeeds(0, 0);
}

void setup()
{
  motors.setSpeeds(0, 0);
}

void loop()
{
  if (buttonB.getSingleDebouncedPress())
  {
    config = (config + 1) % 4;
    printConfig();
    for (uint8_t i = 0; i <= config; i++)  // 鳴る回数で設定が分かる（1:左+ 2:左- 3:右+ 4:右-）
    {
      buzzer.playFrequency(1000, 60, 10);
      delay(150);
    }
  }
  if (buttonC.getSingleDebouncedPress()) checkDirection();
  if (buttonA.getSingleDebouncedPress())
  {
    printConfig();
    runAll();
    printResults();
  }
}
