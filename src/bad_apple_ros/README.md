# ==============================================================================
# Bad Apple!! ROS 2 — Draw Bot
#
# Publishes the Bad Apple!! music video as `sensor_msgs/Image` messages and
# lets two cooperating three-DOF arms with genuine UR10e meshes split one
# character on paper (URDF, TF, path planning, IK, state estimation).
#
#   ros2 launch bad_apple_ros bad_apple.launch.py
#
# The package is built as `ament_cmake` (like every other package in the
# workspace) while the node implementations stay in Python.
# ==============================================================================

# Bad Apple!! ROS 2 — Draw Bot

`Bad Apple!!` を **ROS 2 ロボット制御**として流すパッケージ。
動画を `sensor_msgs/Image` に publish し、UR10e の実メッシュを使う
2 本の 3 自由度アームが 1 つのキャラクターの輪郭を左右に分担して描きます。
現在フレームの細い輪郭を 30 fps のライブガイドとして紙面に表示し、
アームはその上を太い黒インクでなぞるため、物理アームの速度に左右されず
映像の位置と動きが保たれます。

ASCII art はオプション（`ascii:=true`）として残していますが、既定の
表示はロボット制御のダッシュボードです。

---

## 構成

| ノード | 役割 |
| --- | --- |
| `bad_apple_node` | mp4 をデコードして `/bad_apple/image` に publish する |
| `bad_apple_arm` | 知覚 → 軌跡 → 逆運動学 → 関節制御。`/joint_states` と TF・経路・テレメトリを publish |
| `bad_apple_dashboard` | 制御テレメトリと ROS 2 グラフをリアルタイムにターミナル表示 |
| `bad_apple_ascii` | （オプション）`/bad_apple/image` を ASCII art として描画 |
| `bad_apple_audio` | `/bad_apple/playing` を購読して音楽を再生する（ホスト側ブリッジ経由、またはコンテナ内プレイヤー） |
| `robot_state_publisher` | URDF から `/robot_description` と TF ツリーを publish |

### Topics

| Topic | Type | 説明 |
| --- | --- | --- |
| `/bad_apple/image` | `sensor_msgs/Image` | 映像フレーム（既定は `mono8`） |
| `/bad_apple/playing` | `std_msgs/Bool` | 再生中フラグ（音声ノードが購読） |
| `/joint_states` | `sensor_msgs/JointState` | 標準の関節状態（`robot_state_publisher` が TF に変換） |
| `/bad_apple/arm/joint_states` | `sensor_msgs/JointState` | アームの関節状態（コピー） |
| `/bad_apple/arm/pose` | `geometry_msgs/PoseStamped` | ペン先の実際の位置・姿勢 |
| `/bad_apple/arm/path` | `nav_msgs/Path` | 参照経路（RViz の Path 表示用） |
| `/bad_apple/arm/markers` | `visualization_msgs/MarkerArray` | 描画済みインク、ターゲット、ツール位置 |
| `/bad_apple/arm/telemetry` | `std_msgs/String` | 制御テレメトリ（JSON） |
| `/tf`, `/tf_static` | `tf2_msgs/*` | `world` → `base_link` → … → `tool_link` |

### Services

| Service | Type | 説明 |
| --- | --- | --- |
| `/bad_apple/start` | `std_srvs/Trigger` | 再生開始 |
| `/bad_apple/stop` | `std_srvs/Trigger` | 再生停止 |
| `/bad_apple/audio_start` | `std_srvs/Trigger` | 音声再生開始 |
| `/bad_apple/audio_stop` | `std_srvs/Trigger` | 音声再生停止 |
| `/bad_apple/ascii_next` | `std_srvs/Trigger` | 1 フレーム手動送り |
| `/bad_apple/arm/reset` | `std_srvs/Trigger` | アームの軌跡・代入状態をリセット |

---

## 使い方

このパッケージは**リポジトリ自体が ROS 2 ワークスペース**なので、
リポジトリのルート（`compose.yaml` があるディレクトリ）を基準に操作します。

### 準備

```bash
cd bad-apple-ros

# コンテナをビルドしてパッケージをビルド
docker compose build
docker compose run --rm --no-deps ros2-dev bash -lc '
  source /opt/ros/lyrical/setup.bash
  cd /workspace/ros2_ws
  colcon build --packages-select bad_apple_ros
'

# メディアを取得（動画・音声は git に入らないので）
./src/bad_apple_ros/scripts/fetch_media.sh
```

### 再生（アーム描画）

最も簡単な方法:

```bash
cd bad-apple-ros
./src/bad_apple_ros/scripts/run_bad_apple.sh
```

このスクリプトは以下を自動で行います。

1. コンテナイメージのビルド（初回のみ）
2. `colcon build` でパッケージをビルド
3. `ros2-dev` コンテナを起動
4. `ros2 launch bad_apple_ros bad_apple.launch.py` をコンテナ内で実行

ターミナルには**制御ダッシュボード**が描画されます。作業空間のライブ
キャンバス（`.` 参照経路 / `#` 描画済みインク / `+` 目標 / `@` ツール）、
関節位置・速度、追従誤差、IK 統計、Kalman 推定値、ROS 2 グラフの状態、
誤差スパークラインが並びます。`Ctrl-C` で停止します。

TTY は不要です。`docker compose exec -T` を使うため、起動端末が
パイプでも起動できます（`COLUMNS` / `LINES` は `/dev/tty` から取得して
渡します）。

手動でやる場合:

```bash
cd bad-apple-ros
docker compose up -d ros2-dev
docker compose exec ros2-dev bash -lc '
  source /opt/ros/lyrical/setup.bash
  source /workspace/ros2_ws/install/setup.bash
  ros2 launch bad_apple_ros bad_apple.launch.py
'
```

### 3D ビュー（RViz）

```bash
./src/bad_apple_ros/scripts/run_bad_apple.sh --rviz
```

RViz は**明示指定したときだけ**起動します。`<fixed frame>` は `world` で、
RobotModel / TF / MarkerArray（細いライブガイド・太い黒インク・ペン先）/
Path を表示します。アームは半透明にして紙面の線画が透けるようにし、
既定カメラは紙面いっぱいにズームしたプレゼン用の構図です。左ドックも
無効化してあります。Wayland 環境では Xwayland の認証ファイル
（`/run/user/$UID/.mutter-Xwaylandauth.*`）をコンテナにマウントして
渡します。

HiDPI（200% など）の Xwayland では、Qt がウィンドウを拡大している状態で
RViz をリサイズすると 3D ビューがちらつきます（ros2/rviz#1052 / #1079）。
このデモでは RViz だけ `QT_SCALE_FACTOR=1`・
`QT_ENABLE_HIGHDPI_SCALING=0` で 1:1 描画にし、`QT_FONT_DPI=192` で
文字サイズを補っています。ウィンドウは 2800x1800 px で開きます。

`/dev/dri` が存在する場合は GPU（Intel / AMD の DRM デバイス）を自動で
コンテナへ渡します。GPU が無い・権限が無い場合は Mesa のソフトウェア描画へ
フォールバックするので、どちらでも同じコマンドで動きます。

### 音声つき

```bash
cd bad-apple-ros
./src/bad_apple_ros/scripts/run_bad_apple.sh --audio
```

#### なぜ音をホスト側で鳴らすのか

コンテナから直接サウンドカードを鳴らすと、ホストが PipeWire / PulseAudio を
使っている場合 **44.1 kHz と 48 kHz のクロックが競合して音質が悪化**します
（こもり・ピッチの揺れ・ノイズ）。`ffplay` には出力デバイスを指定する
オプションが無いため、コンテナ内では ALSA の生のデバイスを直接叩いてしまい、
PipeWire と衝突した状態になります。

そこで **ホスト側で音を鳴らす**方式にしています。

```
ホスト: scripts/host_audio.py  (ffplay / paplay / pw-play / mpv)
   ↑ HTTP (http://127.0.0.1:8765/play, /stop)
コンテナ: bad_apple_audio ノード（/bad_apple/playing を購読して play/stop を送る）
```

- コンテナは `network_mode: host` なので `127.0.0.1` はホストのループバック
- ホストの音声サーバがサウンドカードを掌握したままなので、ネイティブ再生と
  ほぼ同一の音質（実測: Peak 0.00 dBFS / RMS -12.3 dB で参照再生と一致）
- ブリッジは Python 標準ライブラリだけで動くので、依存は何も増えません

`bridge_url` を指定しない場合はコンテナ内で直接再生します（`ffmpeg -f pulse`
を使うこと。`ffplay` は ALSA 直叩きになるので避けること）。

```bash
# コンテナ内で再生する場合（ffmpeg が必要）
ros2 run bad_apple_ros bad_apple_audio --ros-args \
  -p output:=pulse -p sample_rate:=48000
```

audio ファイルは既定で `~/.cache/bad_apple_ros/bad_apple.wav` を探します。
無い場合は `scripts/fetch_media.sh` で取得してください。

### RMW (通信層) について

このリポジトリの `compose.yaml` は `rmw_fastrtps_cpp`（素の DDS）を使うので、
Zenoh ルーターは**不要**です。他の ROS 2 システムと混線しないよう
`ROS_DOMAIN_ID=77` を割り当てています。

---

## launch 引数

```bash
ros2 launch bad_apple_ros bad_apple.launch.py \
  max_velocity:=6.0 \      # ペンの最大速度 [m/s]
  max_acceleration:=30.0 \ # 最大加速度 [m/s^2]
  joint_velocity_limit:=16.0 \         # 最大関節速度 [rad/s]
  workspace_origin:='[-0.02, 0.0]' \   # 作業空間の左下 [m]
  workspace_size:='[1.60, 1.20]' \     # 作業空間の大きさ [m]
  ascii:=false \            # 従来の ASCII art も表示する場合は true
  rviz:=false \             # RViz 3D ビューを開く
  dashboard:=true \         # 制御ダッシュボードを表示
  robot:=true \             # アームの制御ノードを起動
  width:=100 \              # ASCII art の文字数
  invert:=false \           # 明暗を反転
  loop:=true \              # 末尾でループ
  autoplay:=true \          # 自動再生
  publish_rate:=30.0        # publish 周波数 [Hz]
  media_path:=""            # 空なら同梱の mp4
  sync:=false \             # 描画同期モード（下記）
  sheet_lead:=4.0 \         # 次の1枚を何秒先のフレームにするか [s]
  end_hold:=0.0             # 完成時のキープ秒数（0 = キープなし）
```

### 描画同期モード（`sync:=true` / `--sync`）

通常モードでは動画は 30 fps で進み、アームは最新ポーズを追いかけ続けます。
**描画同期モード**では背景の動画は 30 fps で動き続けたまま、アームが
**線画を 1 枚ずつ完成させ、その完成瞬間に背景の絵とピッタリ一致**
します。

仕組み:

1. アームは `sheet_lead` 秒（既定 4 s）先のフレームを
   `/bad_apple/frame_request`（連続動画時刻 [s]）でリクエスト
2. 動画ノードは通常再生とは別のデコーダでそのフレームを取り出し、
   `/bad_apple/preview_image` で返す（再生は乱れない）
3. アームはそのフレームの線画を描き始め、ストロークの時間刻みを
   クローズドループで調整して **目標フレームの表示時刻に完了**させる
4. 完成したら `/bad_apple/sheet_done` を発行し、すぐ紙をクリアして
   次の 1 枚へ（`end_hold` を 0 より大きくすれば、完成時に動画を
   その秒数だけ静止させて一致を見せることもできる。既定は 0 = キープなし）

背景のガイド線と朱色の塗りつぶしは常に現在の動画フレームなので、
描画中もアニメーションは滑らかに動き続けます。音声は通常どおり
`--audio` で再生できます（完成キープ中だけ動画が止まるため、
厳密なリップシンクが必要なら編集で調整してください）。

## ノードのパラメータ

`bad_apple_node`:

| パラメータ | 既定値 | 説明 |
| --- | --- | --- |
| `media_path` | 同梱 mp4 | 再生する動画 |
| `publish_rate` | `30.0` | publish 周波数 [Hz] |
| `loop` | `true` | ループ再生 |
| `autoplay` | `true` | 自動再生 |
| `publish_color` | `false` | `true` で `rgb8`、既定は `mono8` |
| `end_hold` | `0.0` | 完成時に動画を静止する秒数（0 = キープなし） |

`bad_apple_arm`:

| パラメータ | 既定値 | 説明 |
| --- | --- | --- |
| `workspace_origin` | `[-0.02, 0.0]` | 作業空間の左下座標 [m] |
| `workspace_size` | `[1.60, 1.20]` | 作業空間の大きさ [m] |
| `max_velocity` | `6.0` | ペンの最大速度 [m/s] |
| `max_acceleration` | `30.0` | 最大加速度 [m/s^2] |
| `joint_velocity_limit` | `16.0` | 最大関節速度 [rad/s] |
| `publish_rate` | `50.0` | 制御ループの周波数 [Hz] |
| `stroke_hold` | `0.12` | 描き終えた絵を保持する時間 [s] |
| `sync` | `false` | 描画同期モード（`sync` launch 引数と連動） |
| `sheet_lead` | `4.0` | 次の 1 枚のフレームを何秒先に取りに行くか [s] |
| `end_hold` | `0.0` | 完成した絵を保持する時間 [s]（0 = すぐ次へ） |
| `approach_tolerance` | `0.004` | ストローク開始点への位置決め許容誤差 [m] |
| `orientation_weight` | `0.35` | IK における姿勢誤差の重み |
| `tool_angle` | `0.0` | ペン（手首）の保持角度 [rad] |
| `ik_damping` | `0.05` | DLS の減衰係数 |
| `ik_max_iterations` | `25` | DLS の最大反復回数 |
| `ik_regularization` | `0.02` | 関節空間の正則化（枝の切り替え抑制） |
| `enabled` | `true` | 制御を有効化 |

`bad_apple_dashboard`:

| パラメータ | 既定値 | 説明 |
| --- | --- | --- |
| `refresh_rate` | `10.0` | 再描画周波数 [Hz] |
| `history` | `60` | 誤差スパークラインの履歴長 |

`bad_apple_ascii`:

| パラメータ | 既定値 | 説明 |
| --- | --- | --- |
| `width` | `100` | ASCII art の文字数 |
| `auto_fit` | `true` | ターミナル幅に合わせる |
| `invert` | `false` | 明暗を反転 |
| `ramp` | ` .:-=+*#%@` | 明度ランプ |
| `fps_limit` | `30.0` | 描画上限 [fps] |

`bad_apple_audio`:

| パラメータ | 既定値 | 説明 |
| --- | --- | --- |
| `bridge_url` | 空 | ホスト側プレイヤーの HTTP ブリッジ URL（空ならコンテナ内で再生） |
| `audio_path` | キャッシュを検索 | 再生する音源 |
| `player` | `ffmpeg` | コンテナ内で再生する場合のコマンド（`ffplay` も指定可） |
| `output` | `auto` | `pulse` / `alsa` / `auto`（`auto` は Pulse 優先） |
| `extra_args` | プレイヤー別既定値 | コマンドライン引数の上書き |
| `autoplay` | `true` | 自動再生 |
| `volume` | `100` | 音量（0〜100、100 が原音量） |
| `sample_rate` | `48000` | PulseAudio 出力のサンプリング周波数 [Hz] |
| `resample` | `true` | soxr で高品質リサンプリングする |

---

## ロボット

`urdf/ur10e.urdf` に 2 本のアームとシーン（白い床・紙）が定義されています。
実ロボットと同じ Universal Robots UR10e のメッシュを `ur_description`
（BSD-3-Clause）から読み込み、描画機構のリンク長に合わせて長軸のみを
スケーリングしています。ボードやキャンバスの枠はありません。

| ジョイント | 長さ | 制限 [rad] | 速度上限 [rad/s] |
| --- | --- | --- | --- |
| `shoulder_joint` | 0.80 m | ±2.9 | 16.0 |
| `elbow_joint` | 0.70 m | ±3.0 | 16.0 |
| `tool_joint` | 0.15 m | ±3.5 | 16.0 |

シーンの高さ（`world` フレーム、Z 上）:

```
白い床の上面    z = 0.000 m
紙              z = 0.241 .. 0.244 m  (1.60 x 1.20 m、枠なし)
アームの平面    z = 0.320 m
ペンの先端      z = 0.244 m  (紙に接する)
```

アーム 1 の肩は `(-0.14, -0.10, 0.32)`、アーム 2 の肩は
`(1.70, 1.30, 0.32)` で yaw = π です。輪郭はキャンバス中心
`x = 0.78 m` で切断し、アーム 1 が左半分、アーム 2 が右半分を
担当します。アーム 2 のローカル座標は 180 度のベース取付に合わせて
中心 `(0.78, 0.60)` で点対称に変換されますが、**絵は 1 枚だけ**です。

`tool_link` はペン先そのものなので、`ros2 run tf2_ros tf2_echo base_link tool_link`
で Z = 0.244 m を確認できます。

### 制御パイプライン

1. **知覚** — `/bad_apple/image` からキャラクターのシルエットを抽出し、
   映像フレームを固定スケールのまま作業空間へ写像します。映像の Y 軸は
   下向き、紙面の Y 軸は上向きなので、上下を反転して構図を一致させます。
   フレームごとの拡大・縮小は行わないので、人物の位置と大きさが安定します。
   小さい人物や端のフレームは品質ゲートで捨てます。背景の極性はフレーム
   境界に接する側として自動判定します。抽出した輪郭は、そのまま 30 fps の
   ライブガイドとして紙面に表示され、内側は影絵のように暖色で塗りつぶされ
   ます。塗りは輪郭と同じ写像を使うので、線と面がずれません。
2. **軌跡生成** — 外郭・内郭を 3.0 mm 間隔でリサンプルし、複数ループ間は
   ペンを上げて移動します。台形速度則（速度 `max_velocity`、加速度
   `max_acceleration`）で時間軸に乗せ、`stroke_hold` 秒だけ完成した輪郭を
   保持してから次のポーズへ移動します。インクは実測ツール位置ではなく
   参照パスから描くため、高速でも輪郭が崩れません。
3. **逆運動学** — 2 リンク鎖の閉形式解（解析解）を初期値とし、
   DLS（Levenberg-Marquardt）で反復。関節制限、肘の枝固定、ペン角度の
   保持を適用。位置タスクのみのフォールバックも持ちます。
4. **関節制御** — 関節速度を制限したうえで `/joint_states` に publish。
   `robot_state_publisher` がこれを TF に変換します。
5. **状態推定** — 定速度 Kalman フィルタがキャラクターの位置と速度を推定。

---

## メディアの取得

動画・音声は git に入らず、スクリプトで取得します。

```bash
./src/bad_apple_ros/scripts/fetch_media.sh
```

- 動画: `src/bad_apple_ros/media/bad_apple.mp4`（480x360 / 30fps / 219秒 / 6572フレーム）
- 音声: `~/.cache/bad_apple_ros/bad_apple.wav`

## テスト

```bash
docker compose run --rm --no-deps ros2-dev bash -lc '
  source /opt/ros/lyrical/setup.bash
  cd /workspace/ros2_ws
  colcon build --packages-select bad_apple_ros --cmake-args -DBUILD_TESTING=ON
  colcon test --packages-select bad_apple_ros
  colcon test-result --verbose
'
```

結合テスト（publisher と subscriber の通信確認）:

```bash
docker compose run --rm --no-deps ros2-dev bash -lc '
  source /opt/ros/lyrical/setup.bash
  cd /workspace/ros2_ws && source install/setup.bash
  ros2 run bad_apple_ros bad_apple_node &
  sleep 4
  ros2 run bad_apple_ros bad_apple_check
'
```

## ライセンス

コードは Apache-2.0。動画・音声は東方Project 二次創作 <
https://en.touhouwiki.net/Legal_Copyright>
 を参照してください。
