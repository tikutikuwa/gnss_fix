# gnss_fix

ArduSimple simpleRTK2B Budget（u-blox ZED-F9P）をUSBで接続し、ROS 2に
`sensor_msgs/msg/NavSatFix` を配信するC++パッケージです。NMEA GGAとUBXを読み取り、
補正を使った測位状態をトピックで区別します。Ubuntu 24.04、ROS 2 Jazzyで動作確認しています。

## ビルド

このリポジトリをROS 2ワークスペースの `src/gnss_fix` に置き、ワークスペースの
ルートで実行します。
初回は `rosdep update` を実行してください。ソース一覧が未初期化の場合は、先に
`sudo rosdep init` を実行します。

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src/gnss_fix --ignore-src -r -y
colcon build --packages-select gnss_fix --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
```

## USB接続と起動

simpleRTK2Bの **POWER + GPS** USB端子を使います。シリアルポートは
`ls -l /dev/serial/by-id/` で確認できます。デバイスを開くには、実行ユーザーに読み書き権限が
必要です。Ubuntuではデバイスのグループが `dialout` の場合、そのグループに所属するユーザーが
アクセスできます。グループを変更した場合は再ログインしてください。

ZED-F9Pの既定USBパスで起動するには以下を実行します。

```bash
ros2 launch gnss_fix gnss_fix.launch.py
```

ポート、ボーレート、アンテナのフレーム名は起動引数で上書きできます。
複数台を使う場合は、それぞれ別のポートと名前空間で起動します。

```bash
ros2 launch gnss_fix gnss_fix.launch.py \
  namespace:=front port:=/dev/ttyACM0 baud:=115200 frame_id:=front_gps_link
```

パッケージ内の設定、または手元のパラメータYAMLは `config` で指定できます。
UART1の出力で受信機の送信バッファが埋まり、USB上で `NAV-SIG` が欠落する構成では、
UART1のNMEA出力を使わない場合に限り、次のプロファイルを選びます。

```bash
ros2 launch gnss_fix gnss_fix.launch.py config:=simplertk2b_usb.yaml
```

このプロファイルは受信機のRAM上でUART1のNMEA出力を無効にします。
設定はノード終了後も受信機のリセットまたは電源再投入まで有効で、フラッシュには書き込みません。

## トピック

各測位データは最初の3トピックのいずれか1つに出ます。有効な位置解は同じヘッダーと
座標で `/gnss/best` にも出ます。トピック名は名前空間を指定しない場合の例です。

| トピック | 内容 |
| --- | --- |
| `/gnss` | 未測位、単独測位、RTK FLOATなど、RTK FIXEDに達していないデータ |
| `/gnss/fix` | RTK FIXED |
| `/gnss/clas` | RTK FIXEDかつ同じ測位周期の `UBX-NAV-SIG` でCLAS補正の使用を確認したデータ |
| `/gnss/best` | 各測位周期の有効な位置解。補正状態の切り替えをまたいで購読可能 |
| `/gnss/velocity` | UBXの有効な3D測位時のアンテナ速度。ENU・m/sの `geometry_msgs/msg/Vector3Stamped` |
| `/gnss/time_reference` | 受信機の有効なUTCと端末の受信ROS時刻の対応。型は `sensor_msgs/msg/TimeReference` |
| `/diagnostics` | 受信機の接続と測位状態。名前空間を付けた場合も同じ診断トピックに出力 |

単独測位中は `ros2 topic echo /gnss --once` で確認できます。未測位では
`status.status` が `STATUS_NO_FIX` の測位メッセージが `/gnss` に出ます。CLASには
受信機側でNEO-D9Cからの補正を利用できる構成が必要です。

診断では `position_rate_hz`、`position_stamp_ros_ns`、`serial_age_s`、`fix_mode`、
`nav_sig_recent`、`matching_nav_sig`、`clas_used` を確認できます。たとえば
`nav_sig_recent` が有効で `clas_used` が無効なら、判定用メッセージは届いていますが、
その測位周期でCLASの使用は確認されていません。補正が届いているかは
`correction_input_protocol`、`correction_input_age_s`、`correction_input_usage` で確認できます。
`qzss_l6` はQZSS L6の補正入力を示します。測位にCLASが使われたかは
同じ周期の `clas_used` を確認してください。

```bash
ros2 topic echo /gnss --once
ros2 topic echo /diagnostics --once
```

| 起動時パラメータ | 既定値 | 内容 |
| --- | --- | --- |
| `port` | u-bloxの `/dev/serial/by-id/` パス | 受信機のシリアルポート |
| `baud` | `115200` | シリアルのボーレート |
| `frame_id` | `gps_link` | GNSSアンテナのROSフレーム名 |
| `velocity_frame_id` | `gnss_enu` | ENU速度ベクトルのフレーム名 |
| `configure_ubx_usb` | `true` | USBのUBX出力をRAMで有効にする。受信機側で設定済みの場合はオフにできる |
| `disable_uart1_nmea` | `false` | USBのUBX設定時にUART1のNMEA出力も無効にする |
| `diagnostics_timeout` | `2.0` | シリアルまたは測位情報が途絶えたとみなす秒数 |

## 自己位置推定への入力

- 位置は `/gnss/best` を購読します。測位周期が一致する有効な
  `UBX-NAV-COV` があれば、受信機の位置共分散をNEDからENUへ変換して格納します。
  3D測位で共分散が取得できない場合は、NAV-PVTの水平・垂直精度が得られれば
  対角の概算値を `COVARIANCE_TYPE_APPROXIMATED` として出します。GGAのみの場合や
  精度が不明な場合は `COVARIANCE_TYPE_UNKNOWN` です。
- `/gnss/velocity` の `x`、`y`、`z` は東、北、上の順です。アンテナの速度なので、
  車体フレームへ統合する場合は向きとアンテナ取付位置を下流側で扱います。
- NTPを使わない環境を想定しています。測位と速度の `header.stamp` は、
  対応する測位メッセージを受信した端末のROS時刻です。GNSSのUTCは
  `/gnss/time_reference` の `time_ref` で確認できます。同じ端末のROS時計を使う
  センサー同士で時刻を比較できます。別端末のセンサーを統合する場合は、
  端末間の時刻差を別途扱う必要があります。

## 自動テスト

疑似シリアルで測位の振り分け、CLAS情報の周期照合、有効解の統合出力、
診断、共分散、速度、UTC、再接続を確認します。実機は不要です。

```bash
colcon test --packages-select gnss_fix
colcon test-result --verbose
```
