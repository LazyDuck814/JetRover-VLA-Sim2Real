# jetrover_vision

## Role

Locates blocks and the collection bin using a wrist-mounted RGB-D camera. It provides map landmarks for navigation and converts the selected target's image position and depth into close-range base commands.

## Key files

| File | Role |
|---|---|
| [detect.launch.py](launch/detect.launch.py) · [yolo26_isaac.yaml](config/yolo26_isaac.yaml) | Define the detector node, camera inputs and YOLO settings. |
| [detector.py](scripts/detector.py) | Runs detection, localizes targets and publishes observations and map markers. |
| [geometry.py](scripts/geometry.py) | Registers depth to RGB and projects image samples into 3D. |
| [landmark_map.py](scripts/landmark_map.py) | Associates repeated observations with stored landmarks. |
| [align_target.py](scripts/align_target.py) · [approach_controller.py](scripts/approach_controller.py) | Connect sensor callbacks to the visual approach controller. |
| [approach_velocity.py](scripts/approach_velocity.py) · [approach_wrist.py](scripts/approach_wrist.py) | Compute turning and braking speeds and coordinate wrist motion. |

## Design and behavior

- **Observation routing.** The detector publishes candidates on `/vision/collection_observations`. The mission manager selects one and forwards it to the alignment node on `/vision/collection_target`.
- **Mapping and approach windows.** In Isaac Sim, the detector accepts a full box one pixel inside the image for mapping when depth and transforms are valid. [Bringup](../jetrover_bringup/config/isaac.yaml) requires 10% clearance for blocks and 3% for the bin at the left, right and top edges before switching to alignment.
- **Steering and braking.** Horizontal box error drives rotation. As the wrist moves into the grasp pose, the controller uses depth to slow the base toward a 297 mm camera-to-target distance.
- **Bin alignment.** The simulated bin approach targets the front wall at 250 mm along the base X axis. If the wall leaves view at close range, the controller estimates remaining travel from the last wall measurement and odometry.

## License

The project code and configuration in this package are licensed under [AGPL-3.0-only](LICENSE). [Ultralytics YOLO](https://www.ultralytics.com/license) is an external dependency covered by its own license terms.
