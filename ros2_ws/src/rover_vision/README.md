# rover_vision

Camera perception for the micro-ROS rover, in C++ with OpenCV. It is started by `rover_bringup`; see the [main README](../../../README.md) for setup.

| Executable | What it does | Publishes |
|---|---|---|
| `color_detector` | Finds red, orange, yellow, green and blue cubes and estimates where they are | `detections` (`rover_interfaces/ColorDetectionArray`) |
| `obstacle_detector` | Checks whether the floor in front of the robot is clear | `obstacle_ahead` (`Bool`); `blocked_ratio`, `blocked_left`, `blocked_right`, `image_motion` (`Float32`) |
| `hsv_tuner` | Window for measuring colour ranges | nothing |

All three read a compressed camera image. Both detectors also publish a debug image, which you can view in Foxglove.

## How colour detection works

1. The image is converted to HSV and filtered by each colour's range.
2. Only blobs that look like a cube face are kept (`cube_only`, `cube_max_aspect`, `cube_min_fill`).
3. Distance comes from the pinhole camera model, `z = fx * object_size / width_px`, with a cube size of 0.057 m. The focal length comes from `camera_info`.

Positions are in metres in the camera optical frame: `x` right, `y` down, `z` forward. White is not detected, because the floor it was tested on is white.

## Measuring colours

```sh
ros2 run rover_vision hsv_tuner --ros-args -p image_topic:=/<phone>/camera/image/compressed
```

Click a colour to print a suggested range, adjust the sliders, press `p` to print the result and `q` to quit. Put the values in `rover_bringup/config/rover.yaml`, for example `green_h`, `green_s` and `green_v`. Measure in the same light the robot will drive in.

## Notes

- In OpenCV 5, `contourArea`, `moments` and `boundingRect` are in `opencv2/geometry.hpp`.
- On macOS, give your terminal app Local Network permission, or ROS 2 cannot reach the phone and the rover.
