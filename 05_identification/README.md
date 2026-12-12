# 05 モータのパラメータ同定

## 概要

[04 実機実験](../04_swingup_hardware_experiment/) で計画と実機の動きが大きく異なったため、
カタログ値を使っていたモータのパラメータを、実機の試験で求める。

- 求めるのは、逆起電力定数 $K_e$、摩擦の電圧 $V_0$、電圧をトルクに変える係数 $K_t/R_a$ と、モータの回転子を含めた慣性
- 条件の違う5つの試験を行う

| 試験 | 条件 | 分かること |
|---|---|---|
| MotorIdent | 車輪を浮かせて自由に回す | $K_e$、 $V_0$、回り始めの時定数 $T$ |
| BodyRotTest | 車輪を固定して車体を回す | 車体側の慣性 $J$、 $K_t/R_a$ |
| StallTorque | 車輪を止めて押す力を測る | 止まった状態の電圧とトルクの関係（ $K_t/R_a$） |
| LiftOffTest | 車輪を固定して電圧をゆっくり上げ下げする | 車体が浮き始める電圧、落ち始める電圧 |
| SwingupFloorStart | 床に寝た状態から、起き上がりの電圧を流す | 実際に走っているときの $K_t/R_a$ |

## 同定の方法

[02 最急降下法](../02_swingup_steepest_descent/README.md#問題設定) のモータの式に、摩擦を表す電圧 $V_0$ を加えたモデルを使う。
モータ1個のトルク $\tau_1$ は、かけた電圧を $V$、車体に対する車輪の角速度を $\omega$ として

$$
\tau_1=\frac{K_t}{R_a}\left(V-K_e\,\omega-V_0\,\mathrm{sgn}\,\omega\right)
$$

**MotorIdent**

一定の速さで回っているときは $\tau_1=0$ なので、電圧と角速度は直線の関係になる。
電圧を変えて角速度を測り、傾きから $K_e$、切片から $V_0$ を求める。

$$
V=V_0+K_e\,\omega
$$

また、止まった状態から一定の電圧をかけたときの回転を次の式に当てはめ、時定数 $T$ を求める。

$$
\omega(t)=\omega_{ss}\left(1-e^{-t/T}\right),\qquad T=\frac{J_w}{(K_t/R_a)\,K_e}
$$

$J_w$ は車輪側から見た慣性（1輪あたり。車輪とモータの回転子を合わせたもの）。

**BodyRotTest**

車輪を固定すると $\omega=\dot{\theta}$ になる。次の式の解が車体の角度の記録に合うように、 $J$ と $K_t/R_a$ を最小二乗法で決める。
$K_e$ と $V_0$ には MotorIdent の結果を使う。

$$
J\ddot{\theta}=2\,\frac{K_t}{R_a}\left(V-K_e\,\dot{\theta}-V_0\,\mathrm{sgn}\,\dot{\theta}\right)-m_2 g s\cos\theta
$$

**StallTorque**

車輪に棒を固定し、車軸から $L$ 離れた点がスケールを押す力 $W$ [kg] を測る。
$\omega=0$ なので $K_e$ の影響がなく、電圧を上げていくときの傾きから $K_t/R_a$ が求まる。

$$
WgL=\frac{K_t}{R_a}\left(V-V_0\right)
$$

**LiftOffTest**

車体そのものをおもりにして、電圧を 0.2 V/s で上げ、車体が 3 deg 浮いたときの電圧を記録する。
その後、電圧を同じ速さで下げ、車体が 3 deg 下がったときの電圧を記録する。

**SwingupFloorStart**

04 では指で車体を支えて始めたため、最初の動きに指の影響が入る。そこで、床に自然に寝かせた状態（−27 deg）から、何も触らずに始める。
記録した電圧を 02 の運動方程式とこの章のモータの式に入れて動きを計算し、実測との差が最も小さくなるように $K_t/R_a$ を決める。

- $K_e$ と $V_0$ には MotorIdent の結果を使う
- 車体は床（−27 deg）より下がらないとする
- 車体の角度に合わせる場合と、車輪の回転に合わせる場合で、別々に求めて比べる。モデルが正しければ、同じ値になるはずである
- 電圧を流し始めてから 0.3 s までを使う（車体が浮いて、床に戻るまでを含む）

## パラメータ

解析に使った既知の値

| 記号 | 値 | 内容 |
|---|---|---|
| $m_2$ | 0.288 kg | 車体質量（実測：電池込み、ホイール除外） |
| $s$ | 0.0165 m | 車軸から車体重心まで（実測） |
| $\theta_0$ | −27 deg | 自然に寝かせたときの車体の角度（実測） |
| $C$ | 1778 | 車輪1回転あたりのエンコーダのカウント |
| $L$ | 0.10 m | StallTorque の棒の長さ（車軸からスケールを押す点まで） |

SwingupFloorStart では、このほかに $m_1$、 $I_1$、 $I_2$、 $r$ も使う（[03 直接法](../03_swingup_direct_method/) と同じ値）。

同定する値のカタログ値（02 ～ 04 で使った値）

| 記号 | 値 | 内容 |
|---|---|---|
| $K_e$ | 0.264 V s/rad | 逆起電力定数 |
| $K_t/R_a$ | 0.0517 N m/V | トルク定数 0.194 N m/A ÷ 巻線抵抗 3.75 Ω |
| $V_0$ | 0 V | 摩擦の電圧（考えていなかった） |

モータの定数は 02 ～ 04 と同じく、ギヤ込みで「車輪の軸に直接つながった1個のモータ」とみなした値（モータ1個あたり）。

## 手順

どの試験も、`.ino` を Arduino IDE で Balboa 32U4 に書き込んで行う（ライブラリ：Balboa32U4。BodyRotTest、LiftOffTest、SwingupFloorStart は LSM6 も使う）。

**MotorIdent**

1. 車体を箱に載せて、車輪を床から浮かせる
2. ボタン A を押す（約 45 秒。動き出し・定常・ステップ応答の3つを続けて行う）
3. シリアルモニタを開いてボタン B を押し、出力を `motor_log.txt` として保存する
4. `analyze_motor.py` を実行する

**BodyRotTest**

1. ロボットを寝かせ、シリアルモニタを開く
2. ボタン A を押し、すぐに両方の車輪を手で押さえる（2 秒後に開始）
3. A を押すたびに電圧が 2.0 → 2.5 → 3.0 V と変わるので、3回行う
4. 3回分の出力を続けて `body_log.txt` に保存し、`analyze_body.py` を実行する

**StallTorque**

1. 車体を箱に載せて車輪を浮かせ、測る側の車輪に棒を固定して、先端をスケールに載せる
2. ボタン B で測る車輪と向きを選ぶ
3. ボタン A を押す（電圧が 0 → 5 → 0 V と 2.5 秒ごとに変わる）。段が変わる直前のスケールの値を読む
4. 出力の `grams` の列に、読んだ値を書き込んで保存する
5. 左右それぞれで繰り返し、`analyze_stall.py` を実行する

**LiftOffTest**

1. ロボットを寝かせ、シリアルモニタを開く
2. ボタン A を押し、ブザーが3回鳴る間に両方の車輪を手で押さえる
3. 終わったら、出力を保存する

**SwingupFloorStart**

1. ロボットを自然に寝かせ、車体の先端の向きに 40 cm ほど空ける
2. ボタン A を押したら手を離し、何にも触らない（2 秒後に開始）
3. シリアルモニタを開いてボタン B を押し、出力を `SwingupFloorStart_000〇.txt` として保存する
4. 繰り返した後、`analyze_floorstart.py` を実行する

## ファイル

| ファイル | 内容 |
|---|---|
| MotorIdent/MotorIdent.ino | 車輪を浮かせて回し、回転速度を記録する（Arduino） |
| MotorIdent/motor_log.txt | 記録（動き出し・定常・ステップ応答） |
| MotorIdent/analyze_motor.py | 記録から $K_e$、 $V_0$、 $T$ を求める |
| MotorIdent/analyze_motor.png | analyze_motor.py のグラフ |
| BodyRotTest/BodyRotTest.ino | 車輪を固定して車体を回し、角度を記録する（Arduino） |
| BodyRotTest/body_log.txt | 記録（2.0、2.5、3.0 V の3回） |
| BodyRotTest/analyze_body.py | 記録から $J$、 $K_t/R_a$ を求める |
| BodyRotTest/analyze_body.png | analyze_body.py のグラフ |
| StallTorque/StallTorque.ino | 車輪を止めた状態で電圧を段階的に変える（Arduino） |
| StallTorque/L_Pulus_V0to5_000〇.txt | 左車輪の記録（4回） |
| StallTorque/R_Pulus_V0to5_000〇.txt | 右車輪の記録（4回） |
| StallTorque/analyze_stall.py | 記録から左右の $K_t/R_a$ を求める |
| StallTorque/analyze_stall.png | analyze_stall.py のグラフ |
| StallTorque_V0to3/StallTorque_V0to3.ino | StallTorque の初期版。電圧は 3 V まで（Arduino） |
| StallTorque_V0to3/StallTorque_〇.txt | 初期版での左車輪の記録（10回） |
| LiftOffTest/LiftOffTest.ino | 電圧をゆっくり上げ下げし、車体の角度を記録する（Arduino） |
| LiftOffTest/LiftOffTest_000〇.txt | 記録（3回） |
| SwingupFloorStart/SwingupFloorStart.ino | 床に寝た状態から電圧を流し、車体の角度・車輪の回転・電池電圧を記録する（Arduino） |
| SwingupFloorStart/trajectory.h | 流した軌道（04 のものを作り直す前の版） |
| SwingupFloorStart/SwingupFloorStart_000〇.txt | 記録（3回） |
| SwingupFloorStart/analyze_floorstart.py | 記録から $K_t/R_a$ を求める |
| SwingupFloorStart/analyze_floorstart.png | analyze_floorstart.py のグラフ |

`body_log.txt` の `t` の列は、出力時の桁あふれで約 65 ms ごとに 0 に戻っている。
`analyze_body.py` では、記録の間隔（2 ms）から時刻を作り直している。`BodyRotTest.ino` は修正済み。

## 結果

$K_e$ と $V_0$ は求まった。 $K_t/R_a$ はカタログ値の半分程度かそれ以下だったが、試験によって値が異なり、1つに決まらなかった。

| 記号 | カタログ値 | 同定した値 | カタログ値との比 | 試験 |
|---|---|---|---|---|
| $K_e$ | 0.264 V s/rad | 0.351 V s/rad | 1.33 倍 | MotorIdent |
| $V_0$ | 0 V | 0.73 V | | MotorIdent |
| $K_t/R_a$ | 0.0517 N m/V | 0.018 N m/V | 0.35 倍 | BodyRotTest（当てはまりが悪い） |
| | | 0.022 ～ 0.028 N m/V | 0.43 ～ 0.54 倍 | StallTorque |
| | | 0.021 N m/V | 0.40 倍 | SwingupFloorStart（車体の角度に合わせる） |
| | | 0.014 N m/V | 0.28 倍 | SwingupFloorStart（車輪の回転に合わせる） |

**MotorIdent**

| 向き | 車輪 | $V_0$ | $K_e$ |
|---|---|---|---|
| +（起き上がり方向） | 左 | 0.84 V | 0.338 V s/rad |
| | 右 | 0.45 V | 0.360 V s/rad |
| − | 左 | 0.99 V | 0.348 V s/rad |
| | 右 | 0.66 V | 0.359 V s/rad |
| 平均 | | 0.73 V | 0.351 V s/rad |

- どちらの向きでも、左の方が右より $V_0$ が大きい
- 左の車輪は、定常の試験では約 1.65 V 以下で回らなかった
- 時定数は左右とも $T$ = 36 ms だった

![MotorIdent の結果](MotorIdent/analyze_motor.png)

左のグラフの破線はカタログ値。

**BodyRotTest**

| 項目 | 値 |
|---|---|
| 車体側の慣性 $J$ | 1.12e-3 kg m²（振り子法で求めた車体だけの慣性 3.0e-4 kg m² の約 3.7 倍） |
| $K_t/R_a$ | 0.0182 N m/V |
| 当てはめの誤差（二乗平均） | 2.0 deg |

- 実測は動き始めが速く、その後だんだん遅くなるのに対し、モデルは速くなり続けており、曲線の形が合っていない
- そのため、 $J$ と $K_t/R_a$ は参考値とする

![BodyRotTest の結果](BodyRotTest/analyze_body.png)

**StallTorque**

スケールの値 [g]（4回の平均）

| 電圧 | 0.5 V | 1.0 V | 1.5 V | 2.0 V | 2.5 V | 3.0 V | 4.0 V | 5.0 V |
|---|---|---|---|---|---|---|---|---|
| 左（上げるとき） | 14.5 | 24.8 | 28.0 | 46.2 | 57.2 | 82.2 | 97.2 | 95.2 |
| 左（下げるとき） | 28.2 | 58.2 | 84.2 | 91.2 | 92.0 | 93.0 | 94.5 | |
| 右（上げるとき） | 0.0 | 3.0 | 21.2 | 30.2 | 45.0 | 59.0 | 76.5 | 104.8 |
| 右（下げるとき） | 73.2 | 84.2 | 99.8 | 100.5 | 101.5 | 102.2 | 103.2 | |

- 電圧を上げるときの 1.5 ～ 4.0 V を直線に当てはめると、 $K_t/R_a$ は左 0.028、右 0.022 N m/V になる
- 左は 4.0 V から 5.0 V に上げても力が増えなかった
- 電圧を下げても、2 V 付近まで力がほとんど減らなかった。0 V に戻した後も 23 ～ 36 g の力が残った
- 3 V までの初期版（StallTorque_V0to3）では、2.5 V と 3.0 V で力がほとんど変わらず、傾きを求める範囲が狭いため、 $K_t/R_a$ の計算には使っていない

![StallTorque の結果](StallTorque/analyze_stall.png)

直線は、電圧を上げるときの 1.5 ～ 4.0 V の当てはめ。

**LiftOffTest**

| | 1回目 | 2回目 | 3回目 |
|---|---|---|---|
| 車体が 3 deg 浮いたときの電圧 | 1.90 V | 1.83 V | 2.07 V |
| 浮いた後に上がった角度の最大 | 31.2 deg | 3.7 deg | 5.4 deg |
| 車体が落ち始めた電圧 | 落ちなかった | 落ちなかった | 落ちなかった |

- 浮き始める電圧は 1.8 ～ 2.1 V だった
- 3回とも、電圧を 0 V まで下げても車体は落ちず、その角度で止まったままだった

**SwingupFloorStart**

| | 1回目 | 2回目 | 3回目 |
|---|---|---|---|
| 車体の角度の最大（開始は −27 deg） | −22.0 deg | −21.2 deg | −19.1 deg |

| 使った値 | $K_t/R_a$ | 車体の角度の誤差 | 車輪の回転の誤差 |
|---|---|---|---|
| 車体の角度に合わせる | 0.021 N m/V | 1.3 deg | 9.1 deg |
| 車輪の回転に合わせる | 0.014 N m/V | 2.6 deg | 2.7 deg |
| カタログ値のまま（ $K_e$、 $V_0$ も） | 0.0517 N m/V | 40.2 deg | 78.7 deg |

誤差は二乗平均（0 ～ 0.3 s、3回分）。

- 3回とも、車体は 5 ～ 8 deg 浮いただけで床に戻り、起き上がらなかった
- 同じ電圧を入れても、カタログ値のモデルでは車体が 30.9 deg まで上がる計算になる。同定した値を使うと、実測に近い動きになった
- 車体の角度と車輪の回転のどちらに合わせるかで $K_t/R_a$ が違い、1つの値では両方を合わせられなかった
- 車体の角度に合わせた値は、重心までの距離 $s$ によって大きく変わる（0.0165 m を 0.0178 m にすると 0.029 N m/V）。車輪の回転に合わせた値は、ほとんど変わらない

![SwingupFloorStart の結果](SwingupFloorStart/analyze_floorstart.png)

モデルの線は、1回目の電圧を入れて計算したもの。

## 考察



---

前の章：[04 Segway の起き上がり（実機実験）](../04_swingup_hardware_experiment/)　次の章：[06 Segway の起き上がり（助走つき）](../06_swingup_runup/)
