// ギアの遊び（バックラッシュ）の測定（車輪を固定して行う）
//
// 原理：エンコーダはモータの軸に付いているので、車輪を固定しても、歯の隙間の分だけカウントが動く。
//       電圧を + と - にゆっくり往復させ、+ 側で歯が当たった位置と - 側で当たった位置の差から遊びを求める。
//       歯が当たった後も、ギアや車輪がねじれて少し動く。ねじれは電圧に比例するので、解析で差し引く。
//       そのままだと静止摩擦で歯が途中で固まるので、±3 V を 5 ms ごとに切り替える細かい振動を
//       重ねて、固まらないようにする（測定中はジーという音がする）。
//
// 準備
//   - 電池を入れて電源を ON にし、USB もつなぐ。シリアルモニタを開く。
//   - 測る側の車輪が、車体に対して回らないように固定する（車輪と車体をテープで留めるのが確実。
//     手でつかむ場合は、タイヤと車体を一緒に握り、測定中は力を変えない）。
//   - もう片方の車輪は動かないので、そのままでよい。
//
// ボタン
//   B : 測る車輪を切り替え（左 → 右 → 左 …）。1 回鳴る：左、2 回鳴る：右
//   A : 測定開始（押して 2 秒後から約 18 秒。もう一度 A を押すと中止）
//
// やり方：左右それぞれ、車輪の位置を 1/3 回転くらいずつ変えて 3 回ずつ測る（歯の当たる場所で遊びが変わるため）。
//   位置を変えるときは、固定を外して車輪を手でゆっくり回し、また固定する。
//   モータを止めたまま電流を流すので熱くなる。1 回測ったら 1 分ほど休ませる。
//   出力を全部コピーし、このフォルダに backlash_log_01.txt の名前で保存して analyze_backlash.py で解析する。

#include <Balboa32U4.h>

Balboa32U4Motors motors;
Balboa32U4Encoders encoders;
Balboa32U4ButtonA buttonA;
Balboa32U4ButtonB buttonB;
Balboa32U4Buzzer buzzer;

// 他の試験と同じ向きの設定（+ は起き上がり方向）
const int8_t MOTOR_SIGN = 1;
const int8_t ENC_SIGN = 1;
const int16_t SPEED_MAX = 300;        // setSpeeds の最大値（デューティ 100%）

const float V_MAX = 2.2;              // 往復させる電圧の大きさ [V]
const float RAMP = 1.5;               // 電圧を変える速さ [V/s]（1 往復 約 6 秒）
const float DITHER = 3.0;             // 重ねる振動の大きさ [V]（静止摩擦より大きくする）
const uint8_t CYCLES = 3;             // 往復の回数
const uint8_t TICK_MS = 5;            // 電圧を更新する間隔
const uint8_t LOG_EVERY = 8;          // 8 回（40 ms、0.06 V）ごとに記録（偶数にして、振動の同じ位相で読む）
const int16_t SLIP_COUNTS = 200;      // これ以上動いたら、車輪が固定されていないとみなす（約 40°）

bool isRight = false;
uint8_t setNo = 0;
uint16_t lines = 0;

void drive(int16_t speed)
{
  if (isRight) motors.setSpeeds(0, MOTOR_SIGN * speed);
  else         motors.setSpeeds(MOTOR_SIGN * speed, 0);
}

int16_t counts()
{
  return ENC_SIGN * (isRight ? encoders.getCountsRight() : encoders.getCountsLeft());
}

// 往復する電圧（0 → +V_MAX → 0 → -V_MAX → 0）の、時刻 t [s] での値
float waveform(float t)
{
  float q = RAMP * t / V_MAX;                  // 1 で V_MAX に達し、4 で 1 往復
  q -= 4 * (int16_t)(q / 4);
  if (q < 1) return V_MAX * q;
  if (q < 3) return V_MAX * (2 - q);
  return V_MAX * (q - 4);
}

// 戻り値  0：正常  1：中止  2：車輪が動いた
uint8_t measure()
{
  const uint16_t nTick = (uint16_t)(CYCLES * 4 * V_MAX / RAMP * 1000 / TICK_MS);
  int16_t c0 = counts();
  uint32_t t0 = millis();
  for (uint16_t n = 0; n <= nTick; n++)
  {
    while (millis() - t0 < (uint32_t)n * TICK_MS) {}
    int16_t c = counts() - c0;                 // 電圧を変える前（いまの電圧で動いた結果）を読む
    float vb = readBatteryMillivolts() / 1000.0;
    float v = waveform(n * TICK_MS * 0.001);
    float s = (v + (n % 2 ? DITHER : -DITHER)) / vb * SPEED_MAX;
    int16_t speed = (int16_t)(s + (s >= 0 ? 0.5 : -0.5));
    drive(constrain(speed, -SPEED_MAX, SPEED_MAX));
    if (n % LOG_EVERY == 0)
    {
      Serial.print((uint32_t)n * TICK_MS);               Serial.print(',');
      Serial.print(v, 3);                                Serial.print(',');   // 振動を除いた電圧
      Serial.println(c);
      lines++;
    }
    if (abs(c) > SLIP_COUNTS) return 2;
    if (buttonA.isPressed()) return 1;
  }
  return 0;
}

void beep(uint8_t times, uint16_t freq)
{
  for (uint8_t i = 0; i < times; i++)
  {
    buzzer.playFrequency(freq, 100, 12);
    delay(200);
  }
}

void runSet()
{
  if (!Serial)                                 // シリアルモニタが開いていない
  {
    for (uint8_t i = 0; i < 6; i++) { ledRed(i % 2 == 0); delay(150); }
    return;
  }
  ledYellow(1);
  beep(1, 880);
  delay(1800);                                 // ボタンから手を離す時間
  lines = 0;
  setNo++;
  Serial.println(F("[backlash]"));
  Serial.print(F("# set="));        Serial.print(setNo);
  Serial.print(F(" wheel="));       Serial.println(isRight ? 'R' : 'L');
  Serial.print(F("# v_max="));      Serial.print(V_MAX, 2);
  Serial.print(F(" ramp="));        Serial.print(RAMP, 2);
  Serial.print(F(" dither="));      Serial.println(DITHER, 2);
  Serial.println(F("t_ms,volt,counts"));
  uint8_t result = measure();
  drive(0);
  Serial.print(result == 0 ? F("[end]") : (result == 1 ? F("[abort]") : F("[slip]")));
  Serial.print(F(" lines="));
  Serial.println(lines);
  ledYellow(0);
  if (result == 0) beep(1, 1320);              // 高い音 1 回：正常に終わった
  else             beep(result == 1 ? 1 : 4, 330);   // 低い音 1 回：中止、4 回：車輪が動いた（固定し直す）
  while (buttonA.isPressed()) {}
  delay(50);
  buttonA.getSingleDebouncedPress();
}

void setup()
{
  motors.setSpeeds(0, 0);
}

void loop()
{
  if (buttonB.getSingleDebouncedPress())
  {
    isRight = !isRight;
    Serial.println(isRight ? F("# 測る車輪: 右") : F("# 測る車輪: 左"));
    beep(isRight ? 2 : 1, 1000);
  }
  if (buttonA.getSingleDebouncedPress()) runSet();
}
