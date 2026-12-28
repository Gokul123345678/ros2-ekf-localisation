# ROS 2 Robot Localisation with a Kalman Filter

Hi, I am Gokul Parthasarathy, an MSc Artificial Intelligence and Robotics student at the University of Hertfordshire.

In this project a robot finds its own position. The wheels slowly drift away from the real position, and the GPS jumps around. I mix the wheels, a compass and the GPS with an Extended Kalman Filter (EKF) to get one better position.

The robot runs in the Gazebo simulator. The GPS is simulated too.

## What I used

- Ubuntu 22.04
- ROS 2 Humble
- Python and NumPy
- Gazebo Classic, to simulate the robot
- RViz, to see the paths
- My robot from [ros2-mobile-robot-gazebo](https://github.com/Gokul123345678/ros2-mobile-robot-gazebo)

## How it works

1. **Predict:** the filter uses the wheel speed to guess where the robot is.
2. **Correct:** the compass and the GPS move the guess closer to the real position.

The filter trusts each sensor by how accurate it is. I made the wheel data wrong on purpose (8% on speed and 10% on turning) to test if the filter can fix it.

## My result

The robot drove in a circle for about 14 minutes.

| Method | Average error (RMSE) |
|---|---|
| Wheels only | 0.95 m |
| Kalman filter | **0.12 m** |

The wheel error kept growing. The filter error stayed small.

## Install

```bash
sudo apt install git python3-numpy ros-humble-gazebo-ros-pkgs ros-humble-xacro ros-humble-robot-state-publisher ros-humble-rviz2
```

## Download and build

This project needs my robot project, so download both:

```bash
mkdir -p ~/ekf_ws/src
cd ~/ekf_ws/src
git clone https://github.com/Gokul123345678/ros2-mobile-robot-gazebo.git
git clone https://github.com/Gokul123345678/ros2-ekf-localisation.git
cd ~/ekf_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

## Run

```bash
source ~/ekf_ws/install/setup.bash
ros2 launch p06_ekf_localisation sim.launch.py
```

Gazebo and RViz open, and the robot drives in a circle by itself. The error is printed in the terminal.

| Colour in RViz | Meaning |
|---|---|
| Green | Real position |
| Red | Wheels only |
| Yellow | GPS |
| Blue | Kalman filter |

To make the GPS worse, run this in a second terminal:

```bash
source ~/ekf_ws/install/setup.bash
ros2 param set /ekf_node gps_std 1.0
```

## Contact

**Gokul Parthasarathy**  
MSc Artificial Intelligence and Robotics, University of Hertfordshire  
[GitHub](https://github.com/Gokul123345678)

## License

MIT
