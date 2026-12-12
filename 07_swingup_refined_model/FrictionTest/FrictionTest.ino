// ギヤの摩擦の測定（車輪を浮かせて行う）
//
// 目的：摩擦が「回転速度・止まっていた時間・回し始めてからの時間・車輪の回転位置・左右」で
//       どう変わるかを分けて調べる。
//
// 準備
//   - MotorIdent と同じように、車体を箱に載せて車輪を浮かせ、自由に回る状態にする。
//   - 電池を入れて電源を ON にし、USB もつなぐ（結果は測定しながらシリアルに出る）。
//   - シリアルモニタを開き、出力を消してからボタンを押す。車輪とケーブルが当たらないようにする。
//
// ボタン（押すと 2 秒後に始まる。測定中に A を押すと中止）
//   A : 試験 1 連続回転（約 1 分 40 秒）… 回転位置と、回し始めてからの時間による変化
//   B : 試験 2 動き出しと停止（約 4 分）… 静止摩擦と、止まっていた時間による変化
//   C : 試験 3 速度（約 2 分半）        … 速度による変化（1 回転単位で平均して、位置の影響を消す）
//
// 出力は試験ごとに [track]・[break]・[speed] で始まり [end] で終わる。
// 全部コピーして、このフォルダに friction_log_01.txt のような名前で保存し（3 つの試験を
// 1 つのファイルに続けて貼ってよい）、analyze_friction.py で解析する。
//
// カウントは電源を入れてから一度もリセットしない。3 つの試験を続けて行えば、車輪の同じ位置は
// いつも「カウントを 1778 で割った余り」が同じになる（電源を切るとこの対応は失われる）。

#include <Balboa32U4.h>

Balboa32U4Motors motors;
Balboa32U4Encoders encoders;
Balboa32U4ButtonA buttonA;
Balboa32U4ButtonB buttonB;
Balboa32U4ButtonC buttonC;
Balboa32U4Buzzer buzzer;

// 他の試験と同じ向きの設定（+ は起き上がり方向）
const int8_t MOTOR_SIGN = 1;
const int8_t ENC_SIGN = 1;
const int16_t SPEED_MAX = 300;     // setSpeeds の最大値（デューティ 100%）
const int16_t CPR = 1778;          // 車輪 1 回転あたりのカウント

// 試験 1：連続回転
const float TRACK_V[] = {2.5, 4.0, 5.5, -4.0};   // [V]
const uint8_t TRACK_REP[] = {4, 4, 4, 2};        // それぞれの回数
const uint8_t N_TRACK = sizeof(TRACK_REP);
const uint16_t TRACK_MS = 5000;        // 1 回の長さ
const uint16_t TRACK_REST_MS = 2000;   // 始める前に止めておく時間
const uint16_t TRACK_FAST_MS = 500;    // ここまでは 10 ms ごと、その後は 20 ms ごとに記録

// 試験 2：動き出しと停止
const uint16_t DWELL_MS[] = {1000, 5000, 20000};   // 止めておく時間
const uint8_t N_DWELL = sizeof(DWELL_MS) / sizeof(DWELL_MS[0]);
const uint8_t BREAK_REP = 5;
const float RAMP = 0.5;                // 電圧を変える速さ [V/s]
const float BREAK_VMAX = 4.0;          // ここまで上げても動かなければ打ち切る [V]
const int16_t MOVE_COUNTS = 90;        // 止まらずにこれ以上（約 18°）回ったら「動き出した」とみなす
                                       // （ギアの遊びだけが動いたときを、動き出しと間違えないため）
// 試験 3：速度
const float SPEED_V[] = {1.0, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0};   // [V]
const uint8_t N_SPEED = sizeof(SPEED_V) / sizeof(SPEED_V[0]);
const uint8_t SPEED_REVS = 2;          // 平均する回転数
const uint16_t SPEED_SETTLE_MS = 700;
const uint16_t SPEED_TIMEOUT_MS = 10000;

// 試験 2 で使う、車輪 1 つ分の状態（Arduino の仕様で、最初の関数より前に書く必要がある）
struct Wheel
{
  uint8_t phase;          // 0:上げている 1:動いた直後 2:下げている 3:終わり
  float v;                // いまの電圧 [V]
  int32_t anchor;         // 動いたかどうかの基準の位置
  uint32_t tMove;         // 最後に動いた時刻 [ms]
  float vMove;            // 最後に動いたときの電圧
  int32_t stillPos;       // 最後に止まっていた位置
  float stillV;           // 最後に止まっていたときの電圧
  uint32_t tBreak;
  float vBreak, vStop;    // 結果（-1 は「動かなかった」「止まらなかった」）
  int32_t posBreak, posStop;
};
Wheel wl, wr;

// ---------------------------------------------------------------------
// 共通の部品
// ---------------------------------------------------------------------
int32_t posL = 0, posR = 0;            // 電源を入れてからのカウント（あふれないように 32 ビット）
int16_t rawL = 0, rawR = 0;
uint16_t lines = 0;                    // 出力したデータの行数（コピーの抜けを見つけるため）

void updateEncoders()
{
  int16_t l = encoders.getCountsLeft(), r = encoders.getCountsRight();
  posL += ENC_SIGN * (int16_t)(l - rawL);
  posR += ENC_SIGN * (int16_t)(r - rawR);
  rawL = l;
  rawR = r;
}

// 電圧 [V] を setSpeeds の値に直す
int16_t toSpeed(float volt, float vbatt)
{
  float s = volt / vbatt * SPEED_MAX;
  return constrain((int16_t)(s + (s >= 0 ? 0.5 : -0.5)), -SPEED_MAX, SPEED_MAX);
}

void drive(int16_t speedL, int16_t speedR)
{
  motors.setSpeeds(MOTOR_SIGN * speedL, MOTOR_SIGN * speedR);
}

float vbattNow()
{
  uint32_t total = 0;
  for (uint8_t i = 0; i < 4; i++) total += readBatteryMillivolts();
  return total / 4000.0;
}

// ms の間待つ（カウントは追い続ける）。A が押されたら false
bool waitMs(uint32_t ms)
{
  uint32_t t0 = millis();
  while (millis() - t0 < ms)
  {
    updateEncoders();
    if (buttonA.isPressed()) return false;
    delay(1);
  }
  return true;
}

// ---------------------------------------------------------------------
// 試験 1：一定の電圧で回し続け、カウントを記録する
// ---------------------------------------------------------------------
bool trackOnce(uint8_t run, float volt)
{
  drive(0, 0);
  if (!waitMs(TRACK_REST_MS)) return false;
  int16_t speed = toSpeed(volt, vbattNow() - 0.05);    // 回すと電池電圧が少し下がる分を見込む
  Serial.print(F("# run="));    Serial.print(run);
  Serial.print(F(" speed="));   Serial.println(speed);

  updateEncoders();
  uint32_t t0 = micros();
  drive(speed, speed);
  uint16_t t = 0;                                      // 次に記録する時刻 [ms]
  while (t <= TRACK_MS)
  {
    while (micros() - t0 < (uint32_t)t * 1000) {}
    updateEncoders();
    uint32_t now = (micros() - t0) / 100;              // 実際の時刻 [0.1 ms]
    Serial.print(run);    Serial.print(',');
    Serial.print(now);    Serial.print(',');
    Serial.print(posL);   Serial.print(',');
    Serial.print(posR);   Serial.print(',');
    Serial.println(readBatteryMillivolts());
    lines++;
    if (buttonA.isPressed()) return false;
    t += (t < TRACK_FAST_MS) ? 10 : 20;
  }
  return true;
}

bool runTrack()
{
  Serial.println(F("[track]"));
  Serial.println(F("run,t_01ms,posL,posR,vbatt_mV"));
  uint8_t run = 0, rep = 0;
  bool any = true;
  while (any)                          // 電圧の順番を混ぜる（温まりの影響が 1 つの電圧に偏らないように）
  {
    any = false;
    for (uint8_t i = 0; i < N_TRACK; i++)
    {
      if (rep >= TRACK_REP[i]) continue;
      any = true;
      if (!trackOnce(run++, TRACK_V[i])) return false;
    }
    rep++;
  }
  return true;
}

// ---------------------------------------------------------------------
// 試験 2：電圧をゆっくり上げて動き出す電圧を、ゆっくり下げて止まる電圧を調べる
// ---------------------------------------------------------------------

void startWheel(Wheel &w, int32_t pos)
{
  w.phase = 0;
  w.v = 0;
  w.anchor = w.stillPos = pos;
  w.tMove = millis();
  w.vMove = w.stillV = 0;
  w.vBreak = w.vStop = -1;
  w.posBreak = w.posStop = pos;
}

void updateWheel(Wheel &w, int32_t pos, float dv)
{
  uint32_t now = millis();
  if (abs(pos - w.anchor) >= 2)
  {
    w.anchor = pos;
    w.tMove = now;
    w.vMove = w.v;
  }
  bool still = now - w.tMove >= 150;   // 150 ms の間、動いていない

  if (w.phase == 0)
  {
    if (still)
    {
      w.stillPos = pos;
      w.stillV = w.v;
    }
    if (pos - w.stillPos >= MOVE_COUNTS)
    {
      w.vBreak = w.stillV;             // 動き出す直前の電圧
      w.posBreak = w.stillPos;
      w.tBreak = now;
      w.phase = 1;
    }
    else if (w.v >= BREAK_VMAX)
    {
      w.v = 0;
      w.phase = 3;
    }
    else w.v += dv;
  }
  else if (w.phase == 1)
  {
    if (now - w.tBreak >= 300) w.phase = 2;
  }
  else if (w.phase == 2)
  {
    if (still)
    {
      w.vStop = w.vMove;               // 最後に動いていたときの電圧
      w.posStop = pos;
      w.v = 0;
      w.phase = 3;
    }
    else w.v = max(w.v - dv, 0.0f);
  }
}

void printWheel(char name, const Wheel &w, uint16_t dwell)
{
  Serial.print(name);           Serial.print(',');
  Serial.print(dwell);          Serial.print(',');
  Serial.print(w.vBreak, 3);    Serial.print(',');
  Serial.print(w.vStop, 3);     Serial.print(',');
  Serial.print(w.posBreak);     Serial.print(',');
  Serial.println(w.posStop);
  lines++;
}

bool breakOnce(uint8_t n, uint16_t dwell)
{
  // 毎回、同じ回し方をしてから止める。長さを変えて、止まる位置をばらつかせる
  float vb = vbattNow();
  drive(toSpeed(3.0, vb), toSpeed(3.0, vb));
  if (!waitMs(400 + 130 * n)) return false;
  drive(0, 0);
  if (!waitMs(300 + (uint32_t)dwell)) return false;    // 止まるまでの 0.3 s + 止めておく時間

  startWheel(wl, posL);
  startWheel(wr, posR);
  uint32_t t = millis();
  while (wl.phase < 3 || wr.phase < 3)
  {
    while (millis() - t < 10) {}
    t += 10;
    updateEncoders();
    updateWheel(wl, posL, RAMP * 0.010);
    updateWheel(wr, posR, RAMP * 0.010);
    vb = readBatteryMillivolts() / 1000.0;
    drive(toSpeed(wl.v, vb), toSpeed(wr.v, vb));
    if (buttonA.isPressed()) return false;
  }
  drive(0, 0);
  printWheel('L', wl, dwell);
  printWheel('R', wr, dwell);
  return true;
}

bool runBreak()
{
  Serial.println(F("[break]"));
  Serial.println(F("wheel,dwell_ms,v_break,v_stop,pos_break,pos_stop"));
  uint8_t n = 0;
  for (uint8_t rep = 0; rep < BREAK_REP; rep++)
    for (uint8_t i = 0; i < N_DWELL; i++)
      if (!breakOnce(n++, DWELL_MS[i])) return false;
  return true;
}

// ---------------------------------------------------------------------
// 試験 3：電圧ごとの速度を、ちょうど整数回転の平均で求める
// ---------------------------------------------------------------------
bool speedOnce(float volt, char order)
{
  float vb = vbattNow();
  int16_t speed = toSpeed(volt, vb);
  drive(speed, speed);
  if (!waitMs(SPEED_SETTLE_MS)) return false;

  updateEncoders();
  int32_t l0 = posL, r0 = posR;
  uint32_t t0 = micros(), tl = 0, tr = 0, vSum = 0;
  uint8_t nl = 0, nr = 0;              // 回り終えた回転数
  uint16_t nv = 0;
  while ((nl < SPEED_REVS || nr < SPEED_REVS) && micros() - t0 < SPEED_TIMEOUT_MS * 1000UL)
  {
    updateEncoders();
    uint32_t t = micros() - t0;
    if (nl < SPEED_REVS && abs(posL - l0) >= (int32_t)CPR * (nl + 1)) { nl++; tl = t; }
    if (nr < SPEED_REVS && abs(posR - r0) >= (int32_t)CPR * (nr + 1)) { nr++; tr = t; }
    if (nv < 2000) { vSum += readBatteryMillivolts(); nv++; }
    if (buttonA.isPressed()) return false;
  }
  int8_t dir = volt > 0 ? 1 : -1;
  Serial.print(order);                              Serial.print(',');
  Serial.print(volt, 2);                            Serial.print(',');
  Serial.print(speed * (vSum / (float)nv) / SPEED_MAX / 1000.0, 4);   Serial.print(',');
  Serial.print(nl ? dir * nl * 2 * PI / (tl * 1e-6) : 0.0, 4);        Serial.print(',');
  Serial.print(nr ? dir * nr * 2 * PI / (tr * 1e-6) : 0.0, 4);        Serial.print(',');
  Serial.print(nl);                                 Serial.print(',');
  Serial.print(nr);                                 Serial.print(',');
  Serial.print(posL - l0);                          Serial.print(',');
  Serial.println(posR - r0);
  lines++;
  return true;
}

bool runSpeed()
{
  Serial.println(F("[speed]"));
  Serial.println(F("order,v_cmd,v_act,omegaL,omegaR,revL,revR,countsL,countsR"));
  for (int8_t dir = 1; dir >= -1; dir -= 2)
  {
    for (uint8_t i = 0; i < N_SPEED; i++)              // 上り（u）
      if (!speedOnce(dir * SPEED_V[i], 'u')) return false;
    for (int8_t i = N_SPEED - 1; i >= 0; i--)          // 下り（d）
      if (!speedOnce(dir * SPEED_V[i], 'd')) return false;
    drive(0, 0);
    if (!waitMs(1000)) return false;
  }
  return true;
}

// ---------------------------------------------------------------------
void start(bool (*test)())
{
  if (!Serial)                         // シリアルモニタが開いていない
  {
    for (uint8_t i = 0; i < 6; i++) { ledRed(i % 2 == 0); delay(150); }
    return;
  }
  ledYellow(1);
  buzzer.playFrequency(880, 200, 12);
  delay(2000);                         // ボタンから手を離す時間
  lines = 0;
  updateEncoders();
  Serial.print(F("# vbatt_idle_mV="));
  Serial.println(readBatteryMillivolts());
  bool ok = test();
  drive(0, 0);
  if (encoders.checkErrorLeft() | encoders.checkErrorRight())
    Serial.println(F("# encoder_error=1"));
  Serial.print(ok ? F("[end]") : F("[abort]"));
  Serial.print(F(" lines="));
  Serial.println(lines);
  ledYellow(0);
  buzzer.playFrequency(ok ? 1320 : 330, 400, 12);      // 高い音：終わり、低い音：中止
  while (buttonA.isPressed()) {}       // 中止の A で、試験 1 が始まらないようにする
  delay(50);
  buttonA.getSingleDebouncedPress();
}

void setup()
{
  motors.setSpeeds(0, 0);
}

void loop()
{
  updateEncoders();
  if (buttonA.getSingleDebouncedPress()) start(runTrack);
  if (buttonB.getSingleDebouncedPress()) start(runBreak);
  if (buttonC.getSingleDebouncedPress()) start(runSpeed);
}
