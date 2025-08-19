# ROS2 Qt Control Application

Qt-based GUI application for controlling a differential drive robot and visualizing maps from ROS2 SLAM.

## Key Changes
- **Removed /scan topic subscription** - Application now only subscribes to /map topic
- **Enhanced manual control** - Added continuous velocity publishing at 10Hz for smoother control
- **Debug logging** - Added console output to track control commands

## Features

✅ **Real-time Map Display** - Shows occupancy grid maps from SLAM Toolbox
✅ **Manual Robot Control** - Differential drive control with:
  - Forward/Backward movement (tiến/lùi)
  - Left/Right rotation (xoay trái/phải)
  - GUI buttons and keyboard shortcuts
  - Adjustable linear and angular speeds
✅ **Interactive Map** - Zoom and pan capabilities

## Building

```bash
cd /data/hard_disk/nhat_tung/ros2_ws
colcon build --packages-select ros2_qt_control_app
source install/setup.bash
```

## Usage

### Quick Start - Launch Everything
```bash
ros2 launch ros2_qt_control_app full_system_with_qt.launch.py
```

### Manual Launch (3 terminals)

**Terminal 1 - Gazebo:**
```bash
ros2 launch temi_v1 gazebo.launch.py
```

**Terminal 2 - Control & SLAM:**
```bash
ros2 launch temi_v1 control_and_slamtec.launch.py
```

**Terminal 3 - Qt Application:**
```bash
ros2 launch ros2_qt_control_app qt_control_app.launch.py
```

## Testing Manual Control

To verify velocity commands are being published:

```bash
# In a separate terminal, run the velocity monitor
python3 src/ros2_qt_control_app/scripts/test_velocity.py

# Or use ros2 topic echo
ros2 topic echo /cmd_vel
```

## Controls

### Keyboard
- **W / ↑** : Move forward (tiến)
- **S / ↓** : Move backward (lùi)  
- **A / ←** : Turn left (xoay trái)
- **D / →** : Turn right (xoay phải)
- **Space** : Emergency stop

### GUI
- Arrow buttons for movement
- Speed sliders (0-100% of max speed)
- Red STOP button for emergency stop

### Differential Drive Behavior
The robot uses differential drive kinematics:
- **Forward/Backward**: Both wheels rotate at same speed in same direction
- **Turning**: Wheels rotate at different speeds or opposite directions
- **Combined motion**: Can move forward/backward while turning

## Troubleshooting

### Manual control not working?

1. **Check topic connection:**
```bash
ros2 topic list | grep cmd_vel
ros2 topic info /cmd_vel
```

2. **Verify velocity commands are published:**
```bash
ros2 topic echo /cmd_vel
```

3. **Check if controller is receiving commands:**
```bash
ros2 topic echo /diffbot_base_controller/cmd_vel_unstamped
```

4. **Ensure relay is working:**
Check if the relay node in control_and_slamtec.launch.py is running properly.

5. **Test with manual command:**
```bash
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}, angular: {z: 0.0}}"
```

### Map not displaying?

1. **Check SLAM is running:**
```bash
ros2 topic echo /map --once
```

2. **Verify map topic:**
```bash
ros2 topic hz /map
```

## Configuration

### Speed Settings
Edit `src/main_window.cpp` to adjust maximum speeds:
```cpp
max_linear_speed_(1.0)   // Max 1.0 m/s
max_angular_speed_(1.0)  // Max 1.0 rad/s
```

Default speed sliders are set to 30% (0.3 m/s and 0.3 rad/s).

## Topics

### Subscribed
- `/map` (nav_msgs/OccupancyGrid) - Map from SLAM

### Published  
- `/cmd_vel` (geometry_msgs/Twist) - Velocity commands at 10Hz

## Notes

- The application continuously publishes velocity commands at 10Hz when buttons are pressed
- Console logs show when controls are activated (check terminal output)
- Emergency stop immediately sets all velocities to zero
