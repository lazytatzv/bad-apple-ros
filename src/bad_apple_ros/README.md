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
| `bad_apple_audio` | `/bad_apple/playing` を購読して `ffmpeg -f pulse` で音楽を再生する |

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

### 準備

ワークスペースは `~/abu2027-br-pc/ros2_ws` にあり、ROS 2 本体はコンテナ内で
動きます。

```bash
cd ~/abu2027-br-pc

# ビルド
docker compose run --rm --no-deps ros2-dev bash -lc '
  source /opt/ros/lyrical/setup.bash
  cd /workspace/ros2_ws
  colcon build --packages-select bad_apple_ros
'
```

### 再生（ASCII art）

最も簡単な方法:

```bash
cd ~/abu2027-br-pc/ros2_ws/src/dev/bad_apple_ros
./scripts/run_bad_apple.sh
```

このスクリプトは以下を自動で行います。

1. `compose.yaml` を含むディレクトリを親方向から探して、`ros2-dev` コンテナを
   ビルド（`colcon build`）
2. Zenoh ルーターのサイドカーと `ros2-dev` コンテナを起動
3. `ros2 launch bad_apple_ros bad_apple.launch.py` をコンテナ内で実行

ASCII art はこのターミナルに描画されます。`Ctrl-C` で停止します。

手動でやる場合:

```bash
cd ~/abu2027-br-pc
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
cd ~/abu2027-br-pc/ros2_ws/src/dev/bad_apple_ros
./scripts/run_bad_apple.sh --audio
```

`--audio` を付けると、コンテナ内で `ffmpeg`（ffmpeg パッケージ）を必要に応じて
導入してから、`/bad_apple/playing` を購読して音楽を再生します。Docker コンテナ
を使い捨てにすると導入したパッケージも消えるため、**起動中の** `ros2-dev`
コンテナに対して `docker compose exec -u root` で導入しています。

#### なぜ `ffplay` ではなく `ffmpeg -f pulse` なのか

ホストの音声は PipeWire (pipewire-pulse) が管理しています。`ffplay` には
出力デバイスを指定するオプションが無いので、コンテナ内で `ffplay` を実行すると
ALSA の、生のサウンドカード (`hw:CARD=PCH,DEV=0`) を直接叩いてしまいます。
これは PipeWire が同時に同じデバイスを 48 kHz で操作している状態と重なって、
**44.1 kHz と 48 kHz のクロックが競合し、音質が悪化します**
（こもり・ピッチの揺れ・ノイズ）。

そこで `ffmpeg` を使い、**出力側**に `-f pulse` を指定してホストの
PulseAudio 互換サーバーへ流します。PipeWire（Easy Effects を含む）が
サウンドカードを管理したまま扱えるので、ネイティブ再生とほぼ同一の
音质になります。

```bash
# コンテナ内で実際に実行されるコマンド
ffmpeg -hide_banner -nostats -loglevel error \
  -i ~/.cache/bad_apple_ros/bad_apple.wav \
  -af aresample=resampler=soxr:osr=48000,volume=1.000000 \
  -f pulse /dev/null
```

- `aresample=resampler=soxr:osr=48000`: 44.1 kHz → 48 kHz を高品質リサンプリング
- `volume=...`: `volume` パラメータ（0〜100）を線形ゲインに変換
- `-f pulse /dev/null`: PulseAudio へ出力（`/dev/null` は出力先の器）

PulseAudio ソケットに到達できない環境（`PULSE_SERVER` が無い /
`/run/user/<uid>/pulse/native` が無い）では、自動的に ALSA
(`-f alsa default`) にフォールバックします。PulseAudio を優先したい場合は
`compose.bad_apple.yaml` の `/run/user/${UID:-1000}/pulse` マウントが必要です。

audio ファイルは既定で `~/.cache/bad_apple_ros/bad_apple.wav` を探します。
このキャッシュは `compose.bad_apple.yaml` でコンテナにもマウントされるので、
ホストで取得すればそのまま使えます。無い場合は `scripts/fetch_media.sh` で
取得してください。

### RMW (通信層) について

ワークスペース既定の RMW は `rmw_zenoh_cpp` で、Zenoh ルーターが必要です。
`compose.bad_apple.yaml` には `zenohd` のサイドカーも定義してあるので、
追加設定なしで動きます。手早く検証したいだけなら:

```bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

で DDS 実装を切り替えられます（単機ならこれで十分）。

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
| `audio_path` | キャッシュを検索 | 再生する音源 |
| `player` | `ffmpeg` | 再生コマンド（`ffplay` も指定可） |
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
./scripts/fetch_media.sh
```

- 動画: `media/bad_apple.mp4`（480x360 / 30fps / 219秒 / 6572フレーム）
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
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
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
