# jetrover_vision

JetRover uses a wrist-mounted RGB-D camera to locate objects and the collection bin. The detector estimates where each target is, and the alignment controller turns those observations into short-range base commands.

## Detection and mapping

[detector.py](scripts/detector.py) runs an Ultralytics YOLO model on RGB frames. It samples depth within a detection and uses camera calibration to estimate a 3D point. [geometry.py](scripts/geometry.py) handles projection, and [landmark_map.py](scripts/landmark_map.py) maintains target locations in the map frame.

A box can appear in the annotated image before the system has enough depth and transform information to place it on the map. In Isaac Sim collection mode, mapping requires a box at least one pixel inside the frame, a valid position and a map transform. The mission manager applies a separate image window when entering visual alignment.

| Collection profile | Object margins (left / right / top) | Bin margins (left / right / top) |
|---|---|---|
| Isaac Sim | 10% / 10% / 10% | 3% / 3% / 3% |
| Hardware | 7.5% / 7.5% / 5% | 3% / 3% / 3% |

These percentages refer to image width for the sides and image height for the top. A detection during a Nav2 landmark drive does not interrupt the drive.

| Isaac Sim interface | Role |
|---|---|
| `/camera/color/image_raw`, `/camera/depth/image_raw` | Wrist RGB and depth inputs |
| `/camera/color/camera_info`, `/camera/depth/camera_info` | Camera calibration inputs |
| `/vision/image_result` | Annotated image for visual inspection |
| `/vision/target_status` | Selected target observation for standalone alignment |
| `/vision/collection_observations` | Observations and mapped landmarks in collection mode |
| `/vision/collection_target` | Target selected by the mission manager for alignment |

## Inspect the detector

Install Ultralytics in a Python environment that can also import the ROS 2 dependencies. Supply a trained checkpoint with the expected class labels. The default package location is `weights/best.pt`; place the file there before building, or pass an absolute path at launch.

```bash
ros2 launch jetrover_vision detect.launch.py \
  model_path:=/absolute/path/to/best.pt target_class:=blacklego device:=cpu
```

With the camera and simulation clock running, inspect `/vision/image_result` in RViz and compare it with `ros2 topic echo /vision/target_status --once`. This launch runs detection only. It uses [yolo26_isaac.yaml](config/yolo26_isaac.yaml) and the same `detect_yolo26` executable as the integrated mission.

## Close-range alignment

[align_target.py](scripts/align_target.py) consumes the selected observation. The controller uses horizontal pixel error for steering and a distance measurement for forward motion. Wrist motion changes the camera viewpoint, so the distance reference matters.

The [integrated Isaac Sim profile](../jetrover_bringup/config/isaac.yaml) uses different references for the two tasks.

| Task | Reference | Target |
|---|---|---:|
| Pick up an object | Wrist camera depth | 0.297 m |
| Approach the bin | Forward distance from `base_link` to the visible bin wall | 0.250 m |

The [hardware profile](../jetrover_bringup/config/real.yaml) uses a wrist depth target of 0.296 m for object pickup. For the bin it uses a 0.250 m front-wall target and ±0.012 m lateral tolerance in `base_footprint`. This requires a calibrated camera-to-base transform. Only live depth can complete the hardware bin approach.

The [approach launch](launch/approach.launch.py) defaults to `execute:=false`. During collection, bringup starts the detector first and starts alignment only when the mission reaches that stage.

## License

The project code and configuration in this package are licensed under [AGPL-3.0-only](LICENSE). Install [Ultralytics YOLO](https://www.ultralytics.com/license) separately under its applicable license.
