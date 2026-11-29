# 04 Segway の起き上がり（実機実験）

## 概要

[03 直接法](../03_swingup_direct_method/) で求めた起き上がり軌道のトルク $\tau(t)$ を Balboa 32U4 にそのまま流し、
実機の動きを記録して計画した軌道と比べる。

- フィードバックは入れない（開ループ）。モデルが実機をどれくらい表せているかを確かめるのが目的
- 実機の車体角 $\theta$・エンコーダのカウント・指令した電圧を記録し、Python で計画した軌道と重ねて表示する
- 使う軌道は、03 で求めた `swingup_direct.csv`

## 実験の方法

**トルクからモータ電圧への変換**

各区間（5 ms）の始めに、計画したトルク $\tau_k$ から、モータ1個にかける電圧を次の式で求める（[02 最急降下法](../02_swingup_steepest_descent/README.md#問題設定) と同じ式）。

$$
V_k=\frac{R_a}{K_t}\cdot\frac{\tau_k}{2}+K_e\,\omega_k
$$

$\omega_k$ は車体に対する車輪の角速度。実測値ではなく、計画どおりに動いたときの値
（区間の両端での $\dot{x}/r+\dot{\theta}$ の平均）を使う。
これを電池電圧 $V_{batt}$ で割ってデューティ $V_k/V_{batt}$ にし、左右のモータに同じ値を出す。
軌道が終わった後（$t>1.0$ s）はモータを止める。

**記録**

10 ms ごとに次の3つを記録する（SRAM が 2.5 KB しかないので int16 で保存）。

| 記録 | 内容 |
|---|---|
| $\theta$ | ジャイロの角速度を積分した車体角 [deg]（開始時を 0 とする） |
| カウント | 左右のエンコーダの平均（車体に対する車輪の回転） |
| 電圧 | モータに指令した電圧 [V] |

車輪の位置は、エンコーダが車体に対する回転を測っていることから、車体の回転分を引いて求める。

$$
x=r\left(\frac{2\pi}{C}\,\mathrm{counts}-(\theta-\theta_0)\right)
$$

## パラメータ

| 記号 | 値 | 内容 |
|---|---|---|
| $R_a$ | 3.75 Ω | 巻線抵抗 |
| $K_t$ | 0.194 N m/A | トルク定数 |
| $K_e$ | 0.264 V s/rad | 逆起電力定数 |
| $r$ | 0.04 m | 車輪半径 |
| $C$ | 1778 | 車輪1回転あたりのエンコーダのカウント |
| $\Delta t$ | 5 ms | 制御の周期（軌道の1区間） |
| | 10 ms | 記録の周期 |
| | ±1000 deg/s | ジャイロのレンジ（208 Hz） |
| $V_{batt}$ | 8.36 V | 実験時の電池電圧（実測） |

モータの定数は 02・03 と同じ（ギヤ込みで「車輪の軸に直接つながった1個のモータ」とみなした値）。

## 手順

1. 03 の `swingup_direct.csv` を `compare_log` フォルダにコピーし、`make_trajectory_h.py` で `run_trajectory/trajectory.h` を作る
2. `run_trajectory` を Arduino IDE で Balboa 32U4 に書き込む（ライブラリ：Balboa32U4、LSM6）
3. ボタン C の確認モードで、モータ・エンコーダ・ジャイロの向きを確かめる（違っていれば `MOTOR_SIGN`・`ENC_SIGN`・`GYRO_SIGN` を変える）
4. 車体を前に寝かせてボタン A を押す（2 秒後に開始。最初の 1 秒でジャイロを較正するので触らない）
5. USB をつないでシリアルモニタを開き、ボタン B を押して記録を出力する
6. 「# battery_mV=…」から最後の行までをコピーし、`compare_log/log.csv` として保存する
7. `compare_log/compare_log.py` で、記録と計画した軌道を重ねて表示する

## ファイル

| ファイル | 内容 |
|---|---|
| make_trajectory_h.py | 軌道の CSV から `trajectory.h`（`trajTau`・`trajOmega`）を作る |
| run_trajectory/run_trajectory.ino | 軌道を開ループで流し、動きを記録する（Arduino） |
| run_trajectory/trajectory.h | 軌道のデータ（自動生成。手で編集しない） |
| compare_log/swingup_direct.csv | 実機に流す軌道（03 の出力のコピー。列：`t,x,theta,dx,dtheta,tau`） |
| compare_log/log.csv | 実機の記録（列：`t,theta_deg,counts,volt`） |
| compare_log/compare_log.py | 記録と計画した軌道を重ねて表示する |
| compare_log/compare_log.png | compare_log.py のグラフ（プログラムを実行すると保存される） |

## 結果

実機は起き上がれなかった。

| 項目 | 計画 | 実機 |
|---|---|---|
| $\theta$ の最大値 | 112.5 deg（$t$ = 0.6 s 付近） | 21.9 deg（$t$ = 0.21 s） |
| 終わりの $\theta$ | 90.0 deg | −27.0 deg |
| $x$ の最大値 | 0.292 m | 0.187 m |
| 指令した電圧の範囲 | | −0.89 ～ 5.76 V |

- $\theta$ は始めから計画より小さく、$t$ = 0.04 s で計画との差が 5 deg を超えた
- $t$ = 0.21 s で最大 21.9 deg になった後に下がり、$t$ = 0.33 s で 0 deg を下回って、$t$ = 0.44 s 以降は −27 deg 付近で止まった
- $x$ は $t$ = 0.4 s 付近まで計画に近い形で増え、$t$ = 0.7 s 以降は 0.187 m で止まった

![実機と計画の比較](compare_log/compare_log.png)

## 考察



---

前の章：[03 Segway の起き上がり軌道（直接法）](../03_swingup_direct_method/)
