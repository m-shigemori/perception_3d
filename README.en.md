# perception_3d

[![Contributors][contributors-shield]][contributors-url]
[![Forks][forks-shield]][forks-url]
[![Stargazers][stars-shield]][stars-url]
[![Issues][issues-shield]][issues-url]
[![License][license-shield]][license-url]

[JA](README.md) | [EN](README.en.md)

ROS 2 package for 3D perception that projects 2D object detections into 3D space using depth images and camera information. It uses the custom message package `masa_interfaces` for both input and output.

## Requirements

- OS: Ubuntu (22.04 / 24.04 recommended)
- ROS 2: Humble / Jazzy

## Installation

```bash
bash install.sh
```

## Usage

### Launching the Node

```bash
ros2 launch perception_3d perception_3d.launch.py
```

## Parameter Configuration

| Parameter Name | Description | Default Value |
|---|---|---|
| display_params | Whether to display parameters on startup | true |
| target_frame | Target coordinate frame for 3D projection | camera_link |
| enable_id | Whether to enable ID tracking/assignment | true |
| search_radius | Search radius for depth information | 5 |
| depth_topic | Input depth image topic | /camera/camera/aligned_depth_to_color/image_raw |
| camera_info_topic | Camera information topic | /camera/camera/color/camera_info |

## License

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
