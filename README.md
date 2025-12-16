# TurtleHand - Hand Gesture Control for TurtleSim

Control ROS2 TurtleSim using hand gestures detected via webcam and MediaPipe!

![ROS2](https://img.shields.io/badge/ROS2-Humble-blue)
![Python](https://img.shields.io/badge/Python-3.10-green)
![MediaPipe](https://img.shields.io/badge/MediaPipe-Latest-orange)

## 🎯 Features

- **Position-Based Control**: Move your hand to different screen areas to control the turtle
- **Circular Motion**: Draw circles with your finger for circular turtle movement
- **Real-time Feedback**: Visual zones and hand tracking overlay
- **Easy to Use**: Just point your index finger and move your hand!

## 🎮 Controls

| Hand Position | Turtle Action |
|--------------|---------------|
| Top of screen | Move Forward |
| Bottom of screen | Move Backward |
| Left side | Turn Left |
| Right side | Turn Right |
| Circular motion | Move in circle |

## 📋 Prerequisites

- ROS2 Humble
- Python 3.10+
- Webcam
- Ubuntu 22.04 (recommended)

## 🚀 Installation

### 1. Install Dependencies
```bash
pip install mediapipe opencv-python
```

### 2. Clone Repository
```bash
mkdir -p ~/turtlehand/src
cd ~/turtlehand/src
git clone https://github.com/JIthin017/turtlehand.git
```

### 3. Build Package
```bash
cd ~/turtlehand
colcon build --packages-select turtlehand --symlink-install
source install/setup.bash
```

## 🎯 Usage

### Quick Start
```bash
ros2 launch turtlehand hand_turtle.launch.py
```

This launches both TurtleSim and the hand controller with debug visualization.

### Manual Start

**Terminal 1:**
```bash
ros2 run turtlesim turtlesim_node
```

**Terminal 2:**
```bash
ros2 run turtlehand hand_controller
```

### Configuration
```bash
# Disable debug visualization
ros2 launch turtlehand hand_turtle.launch.py debug:=false

# Adjust speeds
ros2 launch turtlehand hand_turtle.launch.py max_linear_speed:=3.0 max_angular_speed:=4.0

# Change camera
ros2 run turtlehand hand_controller --ros-args -p camera_index:=1
```

## 📸 Demo

The debug window shows:
- Hand skeleton overlay
- Colored control zones (green when active)
- Fingertip tracking (green circle)
- Purple trail for circular motions
- Real-time velocity display

## 🛠️ Troubleshooting

### Camera not opening
```bash
# Test camera
python3 -c "import cv2; cap = cv2.VideoCapture(0); print('OK' if cap.isOpened() else 'FAIL')"

# Try different camera index
ros2 run turtlehand hand_controller --ros-args -p camera_index:=1
```

### Hand not detected
- Ensure good lighting
- Show your full hand to camera
- Extend index finger clearly
- Keep hand 30-60cm from camera

### Package not found
```bash
source ~/turtlehand/install/setup.bash
# Or add to ~/.bashrc:
echo "source ~/turtlehand/install/setup.bash" >> ~/.bashrc
```

## 📁 Project Structure
```
turtlehand/
├── src/
│   └── turtlehand/
│       ├── turtlehand/
│       │   ├── __init__.py
│       │   └── hand_turtle_controller.py
│       ├── launch/
│       │   └── hand_turtle.launch.py
│       ├── resource/
│       │   └── turtlehand
│       ├── package.xml
│       └── setup.py
├── build/
├── install/
└── log/
```

## 🤝 Contributing

Contributions are welcome! Please feel free to submit a Pull Request.

## 📝 License

MIT License

## 👤 Author

**Jithin**
- GitHub: [@JIthin017](https://github.com/JIthin017)

## 🙏 Acknowledgments

- ROS2 Team
- MediaPipe by Google
- TurtleSim package

## 📧 Contact

For issues and questions, please open an issue on GitHub.
