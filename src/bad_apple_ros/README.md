# ==============================================================================
# Bad Apple!! ROS 2
#
# Publishes the Bad Apple!! music video as `sensor_msgs/Image` messages and
# renders it as ASCII art in a terminal.
#
#   ros2 launch bad_apple_ros bad_apple.launch.py
#
# The package is built as `ament_cmake` (like every other package in the
# workspace) while the node implementations stay in Python.
# ==============================================================================

# Bad Apple!! ROS 2

`Bad Apple!!` を ROS 2 で流すパッケージ。動画を `sensor_msgs/Image` に publish
し、購読するノードがターミナルに ASCII art として描画します。

---

## 構成

| ノード | 役割 |
| --- | --- |
| `bad_apple_node` | mp4 をデコードして `/bad_apple/image` に publish する |
| `bad_apple_ascii` | `/bad_apple/image` を購読してターミナルに ASCII art を描画する |
| `bad_apple_audio` | `/bad_apple/playing` を購読して音楽を再生する（ホスト側ブリッジ経由、またはコンテナ内プレイヤー） |

### Topics

| Topic | Type | 説明 |
| --- | --- | --- |
| `/bad_apple/image` | `sensor_msgs/Image` | 映像フレーム（既定は `mono8`） |
| `/bad_apple/playing` | `std_msgs/Bool` | 再生中フラグ（音声ノードが購読） |

### Services

| Service | Type | 説明 |
| --- | --- | --- |
| `/bad_apple/start` | `std_srvs/Trigger` | 再生開始 |
| `/bad_apple/stop` | `std_srvs/Trigger` | 再生停止 |
| `/bad_apple/audio_start` | `std_srvs/Trigger` | 音声再生開始 |
| `/bad_apple/audio_stop` | `std_srvs/Trigger` | 音声再生停止 |
| `/bad_apple/ascii_next` | `std_srvs/Trigger` | Manually advance one frame |

---

## 使い方

このパッケージは**リポジトリ自体が ROS 2 ワークスペース**なので、
リポジトリのルート（`compose.yaml` があるディレクトリ）を 기준으로操作します。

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

### 再生（ASCII art）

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

ASCII art はこのターミナルに描画されます。`Ctrl-C` で停止します。

`ros2 launch` は標準で各行に `[bad_apple_ascii-2] ` という前缀を付けるため、
launch ファイルでは `output_format='{line}'` を指定して前缀を消しています
（前置文字列が付くと ASCII art の位置がずれるため）。また、コンテナ側は TTY を要求せず
`docker compose exec -T` で動くため、TTY を持たない環境でも起動できます。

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

`docker compose run` は `-t` なしだと TTY を割り当てないため、ASCII art を
ちゃんと見たい場合は `up` してから `exec` してください。

### 音声つき

```bash
cd bad-apple-ros
./src/bad_apple_ros/scripts/run_bad_apple.sh --audio
```

#### なぜ音をホスト側で鳴らすのか

コンテナから直接サウンドカードを鳴らすと、ホストが PipeWire / PulseAudio を
使っている場合 **44.1 kHz と 48 kHz のクロックが競合して音质が悪化**します
（こもり・ピッチの揺れ・ノイズ）。`ffplay` には出力デバイスを指定する
オプションが無いため、コンテナ内では ALSA の生のデバイスを直接叩いてしまい、
PipeWire と喧嘩的状态になります。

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
  width:=120 \        # ASCII art の文字数
  invert:=false \     # 明暗を反転
  loop:=true \        # 末尾でループ
  autoplay:=true \    # 自動再生
  publish_rate:=30.0  # publish 周波数 [Hz]
  media_path:=""      # 空なら同梱の mp4
```

## ノードのパラメータ

`bad_apple_node`:

| パラメータ | 既定値 | 説明 |
| --- | --- | --- |
| `media_path` | 同梱 mp4 | 再生する動画 |
| `publish_rate` | `30.0` | publish 周波数 [Hz] |
| `loop` | `true` | ループ再生 |
| `autoplay` | `true` | 自動再生 |
| `publish_color` | `false` | `true` で `rgb8`、既定は `mono8` |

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
