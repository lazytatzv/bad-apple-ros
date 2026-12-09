# Bad Apple!! ROS 2

`Bad Apple!!` の MUSIC VIDEO を ROS 2 で再生し、ターミナルに ASCII art として
描画するパッケージです。

- 動画デコーダ + publisher ノード
- ASCII art レンダラ（購読ノード）
- 音声プレイヤ（購読ノード）

本リポジトリは ROS 2 ワークスペースの `src/` ディレクトリに配置される
`ament_cmake` パッケージ（`bad_apple_ros`）のソースです。

```
.
├── compose.bad_apple.yaml   # デモ用の compose override（音声 + Zenoh ルーター）
├── zenoh/                   # Zenoh ルーター設定（compose.bad_apple.yaml 用）
└── src/bad_apple_ros/       # ROS 2 パッケージ本体
```

## クイックスタート

```bash
# 1) ワークスペースへ配置してビルド
cp -r src/bad_apple_ros <your_ws>/src/
cd <your_ws>
colcon build --packages-select bad_apple_ros
source install/setup.bash

# 2) メディアを取得（動画・音声は git には含めていません）
./src/bad_apple_ros/scripts/fetch_media.sh

# 3) 再生
ros2 launch bad_apple_ros bad_apple.launch.py
```

詳しい使い方・パラメータ・ Topics / Services 一覧は
[`src/bad_apple_ros/README.md`](src/bad_apple_ros/README.md) を参照してください。

## ライセンス

コードは Apache-2.0。動画・音声は東方Project の二次創作であり、ライセンスは
<https://en.touhouwiki.net/Legal_Copyright> を参照してください。
