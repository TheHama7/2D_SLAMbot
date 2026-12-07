# slambot_teleop: gamepad driving

Drive the robot with an 8BitDo controller over Bluetooth. `joy_node` → `/joy` → `teleop_twist_joy` → `/cmd_vel` → `esp32_bridge_node` → ESP32.

## 1. Pair the gamepad (on the RPi host, not in the container)
1. Put the 8BitDo in **XInput / X-mode** (on most 8BitDo pads: hold **X + Start** to power on; see your model's manual).
2. Pair it once:
   ```bash
   bluetoothctl
   power on
   agent on
   scan on            # put the pad in pairing mode, wait for its MAC to show up
   pair  <MAC>
   trust <MAC>        # so it reconnects automatically
   connect <MAC>
   ```
3. Check it shows up: `ls /dev/input/js*`. `jstest /dev/input/js0` (package `joystick`) shows live values.

## 2. Rebuild the container + workspace
```bash
docker compose build          # adds joy / teleop_twist_joy / teleop_twist_keyboard
docker compose run --rm slam_toolbox bash
# inside the container (src is mounted from ros2/src, so build it there):
cd /ros2_ws && colcon build --symlink-install && source install/setup.bash
```

## 3. Run
```bash
ros2 launch my_robot_description robot_full.launch.py              # gamepad (default)
ros2 launch my_robot_description robot_full.launch.py teleop:=keyboard
#   ...then in a second shell: ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
Gamepad only: `ros2 launch slambot_teleop gamepad_teleop.launch.py`

## Controls (`config/8bitdo_xinput.yaml`)
| Input | Action |
|---|---|
| **Hold LB** | Deadman: the robot only moves while held |
| Left stick up/down | Forward / backward (0.25 m/s) |
| Left stick left/right | Turn (1.5 rad/s) |
| Hold RB | Turbo instead of LB (0.5 m/s, 3 rad/s) |

If a button or axis is wrong, run `ros2 topic echo /joy`, press it, and change the index in the YAML.
Safety: if the gamepad disconnects, `/cmd_vel` stops, and the bridge's 0.5 s watchdog sends `0,0` to the motors.
