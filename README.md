# Bad Apple!! ROS 2 — Draw Bot

東方Project の「Bad Apple!!」の MUSIC VIDEO を **ROS 2 のロボット制御** として
再生する、自己完結した ROS 2 ワークスペースです。

音声 art ではなく、**2 本の 3 自由度アームが 1 つのキャラクターを左右に分担して描き続ける**、
という「ロボット制御屋の本気」を見せるデモです。

- 協調作業する 2 アーム（各 3-DOF 平面アーム、本物の UR10e メッシュ + URDF/TF）
- 映像知覚（輪郭抽出）→ 軌跡生成 → 逆運動学 → 関節速度制限 → `/joint_states`
- Kalman フィルタによるキャラクター状態推定
- 制御テレメトリをリアルタイム表示するターミナルダッシュボード
- RViz 3D ビュー（任意・`--rviz`）。GPU があれば自動でパススルー
- ホストの PipeWire / PulseAudio を介した高品質な音声再生

```
.
├── Dockerfile              # ROS 2 "lyrical" ベースのイメージ
├── compose.yaml            # コンテナ定義（X11 / 音声ブリッジ対応）
├── compose.gpu.yaml        # /dev/dri がある場合の GPU パススルー
├── src/bad_apple_ros/      # ROS 2 パッケージ本体
└── src/ur_description/     # UR10e 実メッシュ（BSD-3-Clause、必要分のみ同梱）
```

このリポジトリは ROS 2 ワークスペースそのものなので、**他のワークスペースに
何も追加する必要はありません**。clone してそのまま起動できます。

## 必要なもの

- Docker / Docker Compose v2
- 音声を鳴らしたい場合: ホストに `ffplay` / `paplay` / `pw-play` / `mpv` の
  いずれか（Sink へ直接再生するため、ホストの PipeWire / PulseAudio が
  そのまま制御できます）
- RViz 3D ビューを使う場合: ホストに X サーバー（Wayland 環境なら Xwayland）

## クイックスタート

```bash
git clone git@github.com:lazytatzv/bad-apple-ros.git
cd bad-apple-ros

# 1) メディアを取得（動画・音声は git には含めていません）
./src/bad_apple_ros/scripts/fetch_media.sh

# 2) 再生（アーム描画 + 制御ダッシュボード）
./src/bad_apple_ros/scripts/run_bad_apple.sh

# 3) 音楽つき
./src/bad_apple_ros/scripts/run_bad_apple.sh --audio

# 4) 3D ビューつき（RViz ウィンドウがホストの画面に出ます）
./src/bad_apple_ros/scripts/run_bad_apple.sh --rviz

# 5) 音楽 + 3D ビュー（YouTube 撮影向けのフル構成）
./src/bad_apple_ros/scripts/run_bad_apple.sh --audio --rviz

# 6) 描画同期モード（線画1枚の完成瞬間に背景の動画とピッタリ一致）
./src/bad_apple_ros/scripts/run_bad_apple.sh --rviz --sync
```

`Ctrl-C` で停止します。**TTY 付の実行は不要**です（ダッシュボードは ANSI
エスケープのプレーンテキストなので、パイプ経由でも表示できます）。
RViz は **明示指定したときだけ** ウィンドウを開くので、デスクトップが
勝手に開くことはありません。`/dev/dri` がある環境では GPU（Intel / AMD の
DRM デバイス）を自動でコンテナへ渡し、無い場合はソフトウェア描画へ
フォールバックします。追加設定は不要です。

初回はコンテナイメージのビルド（ROS 2 lyrical イメージ）に数分かかります。
2 回目以降はキャッシュが効きます。

## デモの中身

```
   Bad Apple!! mp4
          │  /bad_apple/image (sensor_msgs/Image, 30 Hz)
          ▼
   ┌──────────────┐   シルエット抽出 → 固定フレームで紙へ写像 → ハッチ生成
   │  知覚         │
   └──────┬───────┘
          │  参照経路 (x, y)
          ▼
   ┌──────────────┐   台形速度則（速度制限 + 加速度制限）
   │  軌跡生成     │
   └──────┬───────┘
          │  s(t), v(t), 目標姿勢
          ▼
   ┌──────────────┐   解析解で初期化 → DLS（Levenberg-Marquardt）反復
   │  逆運動学     │   関節制限 / 枝固定 / 姿勢レート制限
   └──────┬───────┘
          │  q_cmd
          ▼
   ┌──────────────┐   関節速度制限 → /joint_states
   │  関節制御     │
   └──────┬───────┘
          │
          ├──▶ /joint_states → robot_state_publisher → /tf, /tf_static
          ├──▶ /bad_apple/arm/path      (nav_msgs/Path)
          ├──▶ /bad_apple/arm/markers   (visualization_msgs/MarkerArray)
          └──▶ /bad_apple/arm/telemetry (std_msgs/String, JSON)
                                      │
                                      ▼
                            ターミナルダッシュボード
```

- **アーム**: 肩・肘・手首の 3 自由度を 2 本、左右の描画領域を分担して駆動。URDF は `src/bad_apple_ros/urdf/ur10e.urdf`。
  Universal Robots 公式のオープンソース UR10e メッシュを使用し、
  作業領域（紙）は 1.60 × 1.20 m、リンク長は 0.80 / 0.70 / 0.15 m。
  白い床の上に紙だけを置き、キャンバスの枠や描画ボードはありません。
- **30 fps のライブガイド**: 現在フレームの細い輪郭線を紙面に 30 fps で表示し、
  2 本のアームがその上を太い黒インクでなぞります。物理アームの描画速度に
  左右されず、映像の位置と動きがそのまま保たれます。
- **影絵の塗り**: 輪郭の内側を暖色の半透明メッシュで塗りつぶします。線画だけ
  ではなく、影絵のような面の表現になります。
- **知覚**: 背景の極性を自動判定してキャラクターの黒シルエットを取り出し、
  映像フレームを**固定スケールのまま**紙へ写像します。フレームごとに拡大率が
  変わらないので、構図が安定します。小さい人物や端のフレームは品質ゲートで
  捨て、読みやすいポーズだけを描きます。
- **軌跡生成**: シルエットの外郭・内郭を 3.0 mm 間隔でリサンプルし、
  複数ループ間はペンを上げて移動します。台形速度則で速度・加速度を制限し、
  描き切ったら 0.12 秒保持して次のポーズへ移ります。インクは参照パスから
  描くので、高速でも線が乱れません。
- **逆運動学**: 解析解（2 リンク鎖の閉形式解）を初期値として DLS で収束。
  肘の枝は機械的に固定し、ペン角度はプロッタのように一定に保持します。
- **状態推定**: 定速度 Kalman フィルタでキャラクターの位置・速度を推定。
- **RViz**: UR10e ロボットモデル / TF / 影絵の塗り / 細いライブガイド /
  太い黒インク / ペン先を表示。アームは半透明にして紙面の線画が透けて
  見えるようにし、既定カメラは紙面いっぱいにズームした構図です。未来の
  参照パスや残像は表示しません。HiDPI の Xwayland でウィンドウのリサイズ中に
  ちらつく問題を避けるため、RViz だけ Qt の拡大を 1:1 にしてフォントを
  拡大しています。

## 音の出し方（重要）

コンテナから直接サウンドカード鳴らすと、ホストが PipeWire / PulseAudio を
使っている場合 **44.1 kHz と 48 kHz のクロックが競合して音質が悪化**します
（こもり・ピッチの揺れ・ノイズ）。

そこでこのリポジトリは **音をホスト側で鳴らします**。

```
ホスト: scripts/host_audio.py  (ffplay / paplay / pw-play / mpv)
   ↑ HTTP (http://127.0.0.1:8765/play, /stop)
コンテナ: bad_apple_audio ノード（/bad_apple/playing を購読して play/stop を送る）
```

コンテナは `network_mode: host` なので `127.0.0.1` はホストのループバックです。
ホストの音声サーバがサウンドカードを掌握したままなので、ネイティブ再生と
ほぼ同一の音質になります。

## 手動で操作する場合

```bash
cd bad-apple-ros
docker compose build
docker compose up -d ros2-dev

# 音声つき（ホスト側のブリッジを起動）
python3 src/bad_apple_ros/scripts/host_audio.py \
  --audio ~/.cache/bad_apple_ros/bad_apple.wav &

docker compose exec ros2-dev bash -lc '
  source /opt/ros/lyrical/setup.bash
  source /workspace/ros2_ws/install/setup.bash
  ros2 run bad_apple_ros bad_apple_audio --ros-args \
    -p bridge_url:=http://127.0.0.1:8765 &
  sleep 1
  ros2 launch bad_apple_ros bad_apple.launch.py
'
```

## 別ターミナルから観察・操作

```bash
# 実行中のノードとトピック
docker compose exec ros2-dev bash -lc \
  'source /opt/ros/lyrical/setup.bash && ros2 node list && ros2 topic list'

# TF ツリー（ペン先 tool_link の位置）
docker compose exec ros2-dev bash -lc \
  'source /opt/ros/lyrical/setup.bash && ros2 run tf2_ros tf2_echo base_link tool_link'

# 制御テレメトリ（JSON）
docker compose exec ros2-dev bash -lc \
  'source /opt/ros/lyrical/setup.bash && ros2 topic echo /bad_apple/arm/telemetry'

# 描画済みのインク（RViz の MarkerArray）
docker compose exec ros2-dev bash -lc \
  'source /opt/ros/lyrical/setup.bash && ros2 topic echo /bad_apple/arm/markers'
```

## 調整

```bash
ros2 launch bad_apple_ros bad_apple.launch.py \
  max_velocity:=3.0 \      # ペンの最大速度 [m/s]
  max_acceleration:=8.0 \  # 最大加速度 [m/s^2]
  joint_velocity_limit:=16.0 \         # 最大関節速度 [rad/s]
  workspace_origin:='[0.30, 0.12]' \   # 作業空間の左下 [m]
  workspace_size:='[1.00, 0.75]' \     # 作業空間の大きさ [m]
  ascii:=true \             # 従来の ASCII art も同時に表示
  rviz:=true                 # RViz 3D ビューを開く
```

## 通信層 (RMW)

既定は `rmw_fastrtps_cpp`（素の DDS）なので、**Zenoh ルーターは不要**です。
他の ROS 2 システムと混線しないよう `ROS_DOMAIN_ID=77` を割り当てています。

## 詳しい資料

- パッケージの README: [`src/bad_apple_ros/README.md`](src/bad_apple_ros/README.md)
  （ Topics 一覧、ノードのパラメータ、テスト手順など）

## ライセンス

コードは Apache-2.0。動画・音声は東方Project の二次創作であり、ライセンスは
<https://en.touhouwiki.net/Legal_Copyright> を参照してください。
