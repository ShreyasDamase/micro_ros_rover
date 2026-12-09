# micro_ros_rover

A small ROS 2 rover that runs on an ESP32. The ESP32 is a micro-ROS node that drives the motors, an Android phone is the camera and IMU, and a laptop runs the vision and behaviours.

It is a getting-started ROS 2 project on low-cost hardware: no encoders, no LiDAR, no Raspberry Pi.

**What it does**

- Drives from `/cmd_vel` over Wi-Fi, and stops by itself if commands stop for 500 ms
- Finds a coloured Rubik's cube, drives to it and stops in front of it (`GoToColor` action)
- Roams a room and turns away from obstacles (`ExploreRoom` action)
- Detects bumps and "stuck" from the phone's IMU, then backs off and tries again
- Shows its IP address, Agent connection and motor power on an OLED screen

## How it fits together

```mermaid
flowchart LR
  Phone["Android phone (ASR app)<br/>camera + IMU"] --> Vision["rover_vision<br/>color_detector, obstacle_detector"]
  Vision --> Behaviors["rover_behaviors<br/>go_to_color, explore_room"]
  Phone --> Behaviors
  Behaviors -->|/rover/cmd_vel_raw| Safety["safety_monitor"]
  Safety -->|/cmd_vel| Agent["micro-ROS Agent"]
  Teleop["rover_teleop (keyboard)"] -->|/cmd_vel| Agent
  Agent <-->|"Wi-Fi, UDP 8888"| ESP32["ESP32: rover_node"]
  ESP32 --> Motors["TB6612 + 4 motors"]
```

Keyboard driving goes straight to `/cmd_vel`, so the safety monitor does not filter it.

## Repository layout

| Path | What it is |
|---|---|
| `esp32_firmware/` | ESP-IDF firmware: micro-ROS node, motor control, OLED screen |
| `esp32_firmware/components/micro_ros_espidf_component` | micro-ROS for ESP-IDF (git submodule) |
| `patches/` | One-line fix needed to build micro-ROS on macOS |
| `ros2_ws/src/rover_bringup` | Launch files and `rover.yaml` (all parameters) |
| `ros2_ws/src/rover_vision` | Colour and obstacle detection (C++, OpenCV) |
| `ros2_ws/src/rover_behaviors` | Action servers and the safety monitor (C++) |
| `ros2_ws/src/rover_interfaces` | Messages and actions |
| `ros2_ws/src/rover_teleop` | Keyboard console |
| `ros2_ws/scripts/motor_check.py` | Quick wheel test, checked with the phone's gyro |
| `ros2_ws/rover.repos` | Pinned versions of the micro-ROS Agent packages |

## Hardware

- ESP32 development board (4 MB flash)
- TB6612 motor driver and four TT gear motors
- 8 V lithium battery, an LM2596 converter for the motors (set to about 7.2 V) and a 5 V module for the ESP32
- SH1106 128x64 I2C OLED and two push buttons (the robot also works without them)
- Android phone running [ASR](https://github.com/ShreyasDamase/asr-android-runtime), which publishes its sensors to ROS 2

| ESP32 pin | Connects to |
|---|---|
| 33 | TB6612 STBY |
| 25, 26, 32 | Left motors: PWMA, AIN1, AIN2 |
| 4, 17, 16 | Right motors: PWMB, BIN1, BIN2 |
| 21, 22 | OLED SDA, SCL |
| 18, 19 | Left and right page buttons (to GND) |

## Setup

Built with ROS 2 Lyrical and ESP-IDF 6.0.2 on macOS.

### 1. Clone

```sh
git clone --recurse-submodules https://github.com/ShreyasDamase/micro_ros_rover.git
cd micro_ros_rover
```

### 2. Flash the ESP32

On macOS, apply the compiler fix first:

```sh
git -C esp32_firmware/components/micro_ros_espidf_component apply ../../../patches/0001-macos-libmicroros-stage1-gxx.patch
```

Then, in a terminal with ESP-IDF loaded:

```sh
cd esp32_firmware
idf.py set-target esp32
idf.py menuconfig      # micro-ROS settings: Wi-Fi name, password and your laptop's IP address
idf.py build flash monitor
```

Wi-Fi details are stored only in `sdkconfig`, which git ignores.

### 3. Build the ROS 2 workspace

In a terminal with ROS 2 loaded:

```sh
cd ros2_ws
vcs import src < rover.repos
colcon build
source install/setup.zsh     # or setup.bash
```

`foxglove_bridge` and OpenCV are also needed. The code was written for OpenCV 5.

## Run

Start everything:

```sh
ros2 launch rover_bringup robot.launch.py
```

Open a second terminal for the keyboard console:

```sh
ros2 run rover_teleop rover_teleop
```

| Key | Action |
|---|---|
| `i` `,` `j` `l` | Forward, backward, turn left, turn right |
| `k` or space | Stop |
| `1` to `5` | Go to the red, orange, yellow, green or blue cube |
| `r` | Explore the room |
| `0` or Esc | Cancel |
| `h` | Show all keys |

Other ways to start it:

```sh
ros2 launch rover_bringup robot.launch.py mode:=manual                     # hand driving only, no phone needed
ros2 launch rover_bringup robot.launch.py mode:=go_to_color color:=green   # start by finding the green cube
ros2 launch rover_bringup robot.launch.py mode:=explore duration:=120.0    # start by exploring
ros2 launch rover_bringup robot.launch.py phone:=<asr_node_name>           # if your phone has another name
```

Foxglove connects to `ws://localhost:8687`.

## Tuning it for your robot

- **Speed:** `V_MAX`, `D_MIN` and `TRACK_L` in `esp32_firmware/main/esp32_firmware.c` were measured on this robot at about 7.2 V. Measure your own.
- **Colours:** run `ros2 run rover_vision hsv_tuner`, then put the values in `ros2_ws/src/rover_bringup/config/rover.yaml`.
- **Floor:** at startup the robot learns what the floor looks like, so keep the space in front of it clear for about a second.

## Known limits

- With no encoders the robot drifts, and it cannot measure how far it has moved.
- Distance is estimated from how large the 5.7 cm cube looks in the camera.
- Obstacle detection compares the floor with what it learned at startup, so light changes and patterned floors can confuse it.
- A low battery makes the motors stall.
- If the micro-ROS Agent restarts, reset the ESP32 to reconnect.

## Learn more

- [micro-ROS documentation](https://micro.vulcanexus.org/)
- [micro-ROS client library](https://micro.vulcanexus.org/docs/concepts/client_library/introduction/)
- [micro-ROS component for ESP-IDF](https://github.com/micro-ROS/micro_ros_espidf_component)
- [Micro XRCE-DDS documentation](https://micro-xrce-dds.docs.eprosima.com)
- [ROS 2 documentation](https://docs.ros.org/en/lyrical/)

## License

[Apache-2.0](LICENSE)
