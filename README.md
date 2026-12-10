# Bad Apple!! ROS 2

`Bad Apple!!` の MUSIC VIDEO を ROS 2 で再生し、ターミナルに ASCII art として
描画する**自己完結した ROS 2 ワークスペース**です。

- 動画デコーダ + publisher ノード（`/bad_apple/image`）
- ASCII art レンダラ（購読ノード）
- 音声プレイヤ（購読ノード）

このリポジトリは ROS 2 ワークスペースそのものなので、**他のワークスペースに
何も追加する必要はありません**。clone してそのまま起動できます。

```
.
├── Dockerfile              # ROS 2 "lyrical" ベースのイメージ
├── compose.yaml            # コンテナ定義
└── src/bad_apple_ros/      # ROS 2 パッケージ本体
```

## 必要なもの

- Docker / Docker Compose v2
- 音声を鳴らしたい場合: ホストに `ffplay` / `paplay` / `pw-play` / `mpv` の
  いずれか（Sink へ直接再生するため、ホストの PipeWire / PulseAudio が
  そのまま制御できます）

## クイックスタート

```bash
git clone git@github.com:lazytatzv/bad-apple-ros.git
cd bad-apple-ros

# 1) メディアを取得（動画・音声は git には含めていません）
./src/bad_apple_ros/scripts/fetch_media.sh

# 2) 再生（映像 + ASCII art + 音楽）
./src/bad_apple_ros/scripts/run_bad_apple.sh --audio
```

`Ctrl-C` で停止します。**実ターミナル**（Terminator / GNOME Terminal など）で
実行してください（ターミナル幅は `/dev/tty` から取得してコンテナに
`COLUMNS` / `LINES` として渡します。TTY 付きでない環境でも描画はできます）。

初回はコンテナイメージのビルド（ROS 2 lyrical イメージ）に数分かかります。
2 回目以降はキャッシュが効きます。

## 音の出し方（重要）

コンテナから直接サウンドカード鳴らすと、ホストが PipeWire / PulseAudio を
使っている場合 **44.1 kHz と 48 kHz のクロックが競合して音质が悪化**します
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

## 別ターミナルから再生制御

```bash
# 停止 / 再開
docker compose exec ros2-dev bash -lc \
  'source /opt/ros/lyrical/setup.bash && ros2 service call /bad_apple/stop std_srvs/srv/Trigger'
docker compose exec ros2-dev bash -lc \
  'source /opt/ros/lyrical/setup.bash && ros2 service call /bad_apple/start std_srvs/srv/Trigger'
# 音だけ止める / 鳴らす
docker compose exec ros2-dev bash -lc \
  'source /opt/ros/lyrical/setup.bash && ros2 service call /bad_apple/audio_stop std_srvs/srv/Trigger'
docker compose exec ros2-dev bash -lc \
  'source /opt/ros/lyrical/setup.bash && ros2 service call /bad_apple/audio_start std_srvs/srv/Trigger'
```

## 調整

```bash
ros2 launch bad_apple_ros bad_apple.launch.py \
  width:=120 \        # ASCII art の文字数
  invert:=true \      # 白背景ターミナルなら反転
  loop:=true \
  autoplay:=true \
  publish_rate:=30.0
```

## 通信層 (RMW)

既定は `rmw_fastrtps_cpp`（素の DDS）なので、**Zenoh ルーターは不要**です。
他の ROS 2 システムと混線しないよう `ROS_DOMAIN_ID=77` を割り当てています。

## 詳しい資料

- パッケージの README: [`src/bad_apple_ros/README.md`](src/bad_apple_ros/README.md)
  （ Topics / Services 一覧、ノードのパラメータ、テスト手順など）

## ライセンス

コードは Apache-2.0。動画・音声は東方Project の二次創作であり、ライセンスは
<https://en.touhouwiki.net/Legal_Copyright> を参照してください。
