# perception_3d

[![Contributors][contributors-shield]][contributors-url]
[![Forks][forks-shield]][forks-url]
[![Stargazers][stars-shield]][stars-url]
[![Issues][issues-shield]][issues-url]
[![License][license-shield]][license-url]

[JA](README.md) | [EN](README.en.md)

2Dの物体検出結果と深度画像、カメラ情報を用いて、物体を3D空間に投影するROS 2パッケージ。入力と出力の両方で `masa_interfaces` パッケージのカスタムメッセージを使用します。

## 必要条件

- OS: Ubuntu (22.04 / 24.04推奨)
- ROS 2: Humble / Jazzy

## インストール

```bash
bash install.sh
```

## 使い方

### ノードの起動

```bash
ros2 launch perception_3d perception_3d.launch.py
```

## パラメータ

| パラメータ名 | 説明 | デフォルト値 |
|---|---|---|
| display_params | 起動時にパラメータを表示するか | true |
| target_frame | 3D投影先の座標フレーム | camera_link |
| enable_id | IDを有効にするか | true |
| search_radius | 深度情報の検索半径 | 5 |
| depth_topic | 入力深度画像トピック | /camera/camera/aligned_depth_to_color/image_raw |
| camera_info_topic | カメラ情報トピック | /camera/camera/color/camera_info |

## ライセンス

[BSD 3-Clause License](LICENSE)

[contributors-shield]: https://img.shields.io/github/contributors/m-shigemori/perception_3d?style=for-the-badge
[contributors-url]: https://github.com/m-shigemori/perception_3d/graphs/contributors

[forks-shield]: https://img.shields.io/github/forks/m-shigemori/perception_3d?style=for-the-badge
[forks-url]: https://github.com/m-shigemori/perception_3d/network/members

[stars-shield]: https://img.shields.io/github/stars/m-shigemori/perception_3d?style=for-the-badge
[stars-url]: https://github.com/m-shigemori/perception_3d/stargazers

[issues-shield]: https://img.shields.io/github/issues/m-shigemori/perception_3d?style=for-the-badge
[issues-url]: https://github.com/m-shigemori/perception_3d/issues

[license-shield]: https://img.shields.io/github/license/m-shigemori/perception_3d?style=for-the-badge
[license-url]: https://github.com/m-shigemori/perception_3d/blob/main/LICENSE
