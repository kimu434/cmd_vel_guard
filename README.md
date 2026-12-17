# cmd_vel_guard

![test](https://github.com/kimu434/cmd_vel_guard/actions/workflows/test.yml/badge.svg)

移動ロボットへの速度指令（`geometry_msgs/msg/Twist`）を中継し、速度上限の制限、加速度制限、通信途絶時の自動停止（ウォッチドッグ）、非常停止を行うROS 2パッケージです。

## 機能

`cmd_vel_guard` ノードが `/cmd_vel_raw` から受け取った速度指令を安全側に加工し、一定周期で `/cmd_vel` へ出力します。制御対象は並進速度（`linear.x`）と角速度（`angular.z`）で、その他の成分は `0.0` を出力します。

- 速度制限: 並進速度・角速度をそれぞれ設定した上限値（正負両方向）の範囲内に収めます。
- 加速度制限: 急発進や急停止を抑えるため、1周期ごとの速度変化量を上限加速度以内に制限します。
- ウォッチドッグ停止: 一定時間 `/cmd_vel_raw` の入力が途絶えると、目標速度を `0.0` にして減速停止します。
- 非常停止: サービス呼び出しで即座に出力を `0.0` に固定し、解除されるまで速度指令を遮断します。解除直後も新しい指令が届くまで停止状態を維持します。
- 異常値対策: `NaN` や `Inf` を含むメッセージを受信した場合は指令を破棄し、減速停止します。

## ノードと通信仕様

### ノード

- `cmd_vel_guard`

### サブスクライブするトピック

- `/cmd_vel_raw` (`geometry_msgs/msg/Twist`) : 制限前の速度指令

### パブリッシュするトピック

- `/cmd_vel` (`geometry_msgs/msg/Twist`) : 速度・加速度制限と安全処理を通した速度指令
- `/guard_status` (`std_msgs/msg/String`) : 現在の動作状態
  - `IDLE` : 起動直後または非常停止解除後の待機状態
  - `ACTIVE` : 正常に速度指令を処理している状態
  - `TIMEOUT` : 一定時間入力がなく停止処理を行っている状態
  - `INVALID_INPUT` : `NaN` や `Inf` を受信して停止処理を行っている状態
  - `ESTOP` : 非常停止が有効な状態

### サービス

- `/emergency_stop` (`std_srvs/srv/SetBool`) : `data: true` で非常停止、`data: false` で解除

### パラメータ

| パラメータ名 | 型 | デフォルト値 | 説明 |
|---|---|---|---|
| `max_linear_vel` | double | `0.5` | 並進速度の上限 [m/s] |
| `max_angular_vel` | double | `1.5` | 角速度の上限 [rad/s] |
| `max_linear_accel` | double | `0.5` | 並進加速度の上限 [m/s^2] |
| `max_angular_accel` | double | `2.0` | 角加速度の上限 [rad/s^2] |
| `timeout_sec` | double | `0.5` | 入力途絶を判定する時間 [s] |
| `control_rate` | double | `20.0` | 制御・配信周期 [Hz] |

※0以下の値が指定された場合は警告を出し、デフォルト値を使用します。

## 使い方

### ノードの起動

`ros2 launch` または `ros2 run` で起動します。

```bash
$ ros2 launch cmd_vel_guard cmd_vel_guard.launch.py
```

パラメータを変更して起動する場合は引数で指定します。

```bash
$ ros2 launch cmd_vel_guard cmd_vel_guard.launch.py max_linear_vel:=0.3 timeout_sec:=1.0
```

単体で起動する場合は次のとおりです。

```bash
$ ros2 run cmd_vel_guard cmd_vel_guard
```

### 動作確認の例

ノードを起動した状態で、別の端末から出力と状態を確認します。

```bash
$ ros2 topic echo /cmd_vel
```

さらに別の端末から上限を超える速度指令を送信すると、徐々に加速しながら `0.5` に制限されます。送信を止めると `0.5` 秒後に減速停止します。

```bash
$ ros2 topic pub -r 10 /cmd_vel_raw geometry_msgs/msg/Twist "{linear: {x: 1.0}, angular: {z: 0.5}}"
```

非常停止を有効にする場合と解除する場合は、サービスを呼び出します。

```bash
$ ros2 service call /emergency_stop std_srvs/srv/SetBool "{data: true}"
$ ros2 service call /emergency_stop std_srvs/srv/SetBool "{data: false}"
```

状態は `/guard_status` で確認できます。

```bash
$ ros2 topic echo /guard_status
data: ESTOP
---
```

## 必要なソフトウェア・テスト環境

- OS: Ubuntu 24.04 LTS
- ROS 2: Jazzy Jalisco
- 依存パッケージ: `rclpy`, `geometry_msgs`, `std_msgs`, `std_srvs`, `launch_ros`（いずれもROS 2標準パッケージ。追加のPythonライブラリは不要です）

## ライセンス

- このソフトウェアパッケージは、3条項BSDライセンスの下、再頒布および使用が許可されます。
- © 2026 Kazutoshi Murata
