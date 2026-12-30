# ROS 2 Vision-Guided Robotic Pick and Place

An autonomous robotic manipulation project implementing vision-based
object localisation, collision-aware motion planning and pick-and-place
operations using a Franka Emika Panda robot in Gazebo.

## Features

- Simulated seven-degree-of-freedom Franka Panda manipulator
- Overhead RGB camera
- OpenCV-based object detection using HSV colour segmentation
- Camera intrinsic calibration parameters
- Pixel-to-world coordinate transformation
- ROS 2 perception and manipulation nodes
- MoveIt 2 inverse kinematics and OMPL motion planning
- Cartesian approach, grasping and lifting trajectories
- Parallel gripper control
- Collision-aware planning scene management
- Failed-grasp recovery
- Automatic return to an observation pose

## System Architecture

```mermaid
flowchart TD
    A[Gazebo Overhead Camera] --> B[ROS 2 Camera Bridge]
    B --> C[OpenCV Object Detection]
    C --> D[Pixel-to-World Transformation]
    D --> E[Vision Pick-and-Place Controller]
    E --> F[MoveIt 2]
    F --> G[ROS 2 Control]
    G --> H[Franka Panda]
```

## Technologies

- ROS 2 Lyrical
- Gazebo Sim Jetty
- MoveIt 2
- OpenCV
- Python
- NumPy
- ros2_control
- ros_gz_bridge

## How It Works

### 1. Object Detection

An overhead RGB camera observes the robot's workspace.
The camera images are transferred from Gazebo to ROS 2
using ros_gz_bridge.

The perception node subscribes to the image topic,
converts the image into HSV colour space and identifies
the orange cube using colour thresholding and contour detection.

A bounding box is calculated around the object, and its
centre is represented by pixel coordinates (u, v).

### 2. Object Localisation

The camera intrinsic parameters are obtained from the
CameraInfo topic.

Using the pinhole camera model, image coordinates are
converted into metric camera coordinates:

Xc = (u - cx) Z / fx

Yc = (v - cy) Z / fy

The resulting coordinates are transformed into the world
reference frame using the known position and orientation
of the overhead camera.

The depth is calculated from the known camera height,
table height and cube dimensions.

The detected object's physical position is published as
a geometry_msgs/PointStamped message on:

`/cube_detector/position`

### 3. Motion Planning

The manipulation controller receives the detected physical
position and updates the MoveIt planning scene.

MoveIt uses inverse kinematics and the OMPL planning
pipeline to generate collision-aware trajectories towards
the object.

Cartesian trajectories are used for controlled straight-line
approach, lifting, placement and retreat.

### 4. Grasping and Placement

The complete manipulation sequence is:

1. Move to the observation pose.
2. Open the gripper.
3. Detect and localise the cube.
4. Update the collision planning scene.
5. Plan a movement above the cube.
6. Descend using a Cartesian trajectory.
7. Close the gripper.
8. Attach the object in the MoveIt planning scene.
9. Lift the object.
10. Confirm the physical grasp in Gazebo.
11. Move to the placement location.
12. Descend and release the object.
13. Retreat and return to the observation pose.

The MoveIt attachment represents the carried object for
collision planning. Physical grasping is handled by the
Gazebo simulation.

### 5. Failure Recovery

If a grasp fails, the robot opens its gripper, corrects
the planning scene and returns to a predefined observation
pose.

This reduces camera occlusion caused by the robot arm and
allows the object to be detected again during the next trial.

The gripper goal tolerance is configured permanently
to 0.001 metres in the local controller YAML file.

## Project Structure

| File | Description |
|---|---|
| gazebo_panda.launch.py | Launches Gazebo, MoveIt and robot controllers |
| cube_detector.py | Object detection and world-coordinate estimation |
| pick_place.py | Baseline coordinate-based manipulation |
| vision_pick_place.py | Vision-guided manipulation and recovery |
| config/ros2_controllers.yaml | Arm and gripper controller configuration |
| worlds/pick_place.sdf | Gazebo manipulation environment and camera |

## Prerequisites

The project was developed using ROS 2 Lyrical and Gazebo Jetty.

Required components include:

- MoveIt 2 and Panda MoveIt configuration resources
- ros2_control and ros2_controllers
- gz_ros2_control
- ros_gz_sim and ros_gz_bridge
- OpenCV and cv_bridge
- NumPy
- rqt_image_view (optional)

This project uses standalone Python ROS 2 nodes and does
not require a colcon build.

## Running the Project

Clone the repository:

```bash
git clone https://github.com/Ephraimosse9/ros2-vision-pick-place.git
cd ros2-vision-pick-place
```

Source ROS 2 in each terminal:

```bash
source /opt/ros/lyrical/setup.bash
```

### Terminal 1: Launch the simulation

```bash
ros2 launch ./gazebo_panda.launch.py
```

Verify the controllers:

```bash
ros2 control list_controllers
ros2 param get /panda_hand_controller goal_tolerance
```

All three controllers should be active and the gripper
goal tolerance should be 0.001.

### Terminal 2: Start the camera bridge

```bash
ros2 run ros_gz_bridge parameter_bridge \
'/overhead_camera/image@sensor_msgs/msg/Image[gz.msgs.Image' \
'/overhead_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo'
```

### Terminal 3: Start the perception node

```bash
python3 cube_detector.py
```

### Terminal 4: Execute vision-guided manipulation

```bash
python3 vision_pick_place.py
```

### Optional: View the processed camera image

```bash
ros2 run rqt_image_view rqt_image_view
```

Select `/cube_detector/image`.

## Validation

The project was tested in Gazebo through successful
vision-guided cube detection, grasping and placement.

The estimated object position can be compared with the
Gazebo ground truth:

```bash
ros2 topic echo /cube_detector/position --once
gz model -m cube --pose
```

Ground truth is used for validation, not object localisation
during manipulation.

## Limitations

- Object detection is based on colour rather than general object recognition.
- The camera is fixed and calibrated for the simulated workspace.
- The cube height and table height are known.
- The grasp orientation and placement position are predefined.
- A manual physical-grasp confirmation is retained.
- The object position is estimated before planning rather than
  continuously tracked during the grasp.

## Future Work

- Wrist-mounted and RGB-D cameras
- General object detection and pose estimation
- Closed-loop visual servoing
- Automatic grasp verification
- Imitation learning
- Vision-Language-Action (VLA) models

## Author

Ephraim Osse

MSc Engineering Systems, Robotics, Skoltech.
