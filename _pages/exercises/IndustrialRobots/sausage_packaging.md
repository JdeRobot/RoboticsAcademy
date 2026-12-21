---
permalink: /exercises/IndustrialRobots/conveyor_exercise
title: "Sausage Packaging"

sidebar:
  nav: "docs"

toc: true
toc_label: "TOC Sausage Packaging"
toc_icon: "cog"

<!--- layout: archive --->

<!--- classes: wide --->

gallery:
  - url: /assets/images/exercises/sausage_packaging/sausage_packaging.jpg
    image_path: /assets/images/exercises/sausage_packaging/sausage_packaging.jpg
    alt: "Sausage Packaging world"
    title: "Sausage Packaging world"
  - url: /assets/images/exercises/sausage_packaging/hand_camera.png
    image_path: /assets/images/exercises/sausage_packaging/hand_camera.png
    alt: "Sausages seen by the hand camera"
    title: "Sausages seen by the hand camera"
---

## Goal

The goal of this exercise is to pack the sausages that arrive on a conveyor belt with a UR3 arm. The robot has to find the sausages with its cameras, pick each one with its gripper, aligned with its long side, and leave them in order.

{% include gallery caption="The UR3 next to the conveyor belts (left) and the sausages seen by the hand camera (right)." %}

The exercise runs on **Gazebo Harmonic** and offers two worlds:

- **Conveyor Belt World** (default): four sausages arrive together and the belt stops in front of the arm.
- **Sausage exercise servo**: a sausage arrives every 50 seconds and the belt only stops while the gripper touches one. The arm can also be moved with MoveIt Servo.

## Frequency API

### Python

- `import Frequency` - to import the Frequency library class. This class contains the tick function to regulate the execution rate.
- `Frequency.tick(ideal_rate)` - regulates the execution rate to the number of Hz specified. Defaults to 50 Hz.

### C++

- `#include "Frequency.hpp"` - to import the Frequency library class. This class contains the tick function to regulate the execution rate.
- `Frequency freq = Frequency();` - to instanciate the Frequency class.
- `freq.tick(ideal_rate);` - regulates the execution rate to the number of Hz specified. Defaults to 50 Hz.

## Robot API

This exercise now supports ROS 2-direct implementation in addition to the original HAL-based approach. Below you'll find the details for both options.

### HAL-based Implementation

#### Python

- `import HAL` - to import the HAL (Hardware Abstraction Layer) library class. This class contains the functions that send and receive information to and from the Hardware (Gazebo).
- `import WebGUI` - to import the WebGUI (Web Graphical User Interface) library class. This class contains the functions used to view the debugging information, like image widgets.

**Direct Kinematics**

- `HAL.MoveAbsJ(absolute_joints, speed, wait_time)` - Moves the robot to the given angular position for each joint (in degrees), at a given relative speed in the range [0-1], adding a final delay in seconds. `absolute_joints` is a list of 6 joint angles.
- `HAL.MoveSingleJ(joint_number, relative_angle, speed, wait_time)` - Moves the joint `joint_number` [1 to 6] by a relative angular increment (in degrees), at a given relative speed in the range [0-1], adding a final delay in seconds.
- `HAL.move_joint_arm(joint_0, joint_1, joint_2, joint_3, joint_4, joint_5)` - Moves the robot to these joint angles (in degrees) at half speed.

**Inverse Kinematics**

- `HAL.MoveJoint(absolute_XYZ, absolute_YPR, speed, wait_time)` - Moves the robot Tool Center Point (TCP) to an absolute (X,Y,Z) pose (in metres) with an absolute orientation (Yaw,Pitch,Roll in degrees). The robot moves point-to-point, resulting in a non-linear trajectory.
- `HAL.MoveLinear(absolute_XYZ, absolute_YPR, speed, wait_time)` - Moves the robot TCP to an absolute (X,Y,Z) pose (in metres) with an absolute orientation (Yaw,Pitch,Roll in degrees) following a linear trajectory.
- `HAL.MoveRelLinear(increment_XYZ, speed, wait_time)` - Moves the robot TCP in a linear trajectory by the Cartesian displacement given in `increment_XYZ` (in metres). The tool orientation is not changed.
- `HAL.MoveRelReor(increment_YPR, speed, wait_time)` - Reorients the robot TCP by the angular increments given in `increment_YPR` (Yaw,Pitch,Roll in degrees). The TCP position stays fixed.

**MoveIt Servo** (only in the Sausage exercise servo world)

- `HAL.Servo(enable)` - Enables (`True`) or disables (`False`) MoveIt Servo. Disable it before using the `Move` functions again. Returns `False` if the request failed.
- `HAL.ServoTwist(vx, vy, vz, wx=0.0, wy=0.0, wz=0.0)` - Sends one velocity command to the TCP, linear in m/s and angular in rad/s, in the `base_link` frame. Servo stops the arm if no new command arrives in 0.1 s, so it has to be sent in a loop.
- `HAL.ServoForTime(vx, vy, vz, seconds, wx=0.0, wy=0.0, wz=0.0)` - Keeps sending the same velocity command for `seconds` and then stops the arm.

**Robot state**

- `HAL.get_Joint_states()` - Returns the current joint angles in degrees, as a list of 6 values in the order `MoveAbsJ` takes them.
- `HAL.get_TCP_pose()` - Returns the current TCP pose as a tuple `(xyz, ypr)`, position in metres and orientation in degrees.

**Home position**

- `HAL.set_home_position(joint_angles)` - Sets the home position, a list of 6 joint angles in degrees. Defaults to `[0, -90, 0, 0, -90, 0]`.
- `HAL.get_home_position()` - Returns the home position.
- `HAL.back_to_home()` - Moves the robot to the home position and opens the gripper.

**Gripper**

The gripper grasps and releases the sausages automatically through a contact-based attachment system, so **no manual attach/detach calls are required**.

- `HAL.GripperSet(percentage_closure, wait_time)` - Closes (`100`) or opens (`0`) the two-finger gripper to the given closing percentage, adding a final delay in seconds. When it starts closing (`> 5`) automatic attachment is enabled; when it opens (`<= 5`) any attached sausage is automatically detached.

**Cameras**

- `HAL.getImage(camera="hand")` - Returns the 640 x 480 BGR image of the `"hand"` camera, on the wrist, or of the `"base"` camera, fixed over the belt.
- `HAL.detect_sausages(camera="hand", draw=False)` - Finds the sausages on the belt in the image of that camera and returns a list with one dictionary per sausage. With `draw=True` it returns a tuple `(detections, drawing)`, where `drawing` is the image with the sausages marked on it. Each dictionary has:
  - `center` - `(u, v)` pixel of the sausage centre, in the image rotated 90 degrees clockwise.
  - `position` - position of the sausage across the belt, from `0` at one black edge to `100` at the other.
  - `orientation` - angle of the long side of the sausage in the rotated image, in degrees in [0, 180).
  - `inside_roi` - whether the sausage is inside the area where detections are kept.

**WebGUI**

- `WebGUI.showImage(image)` - Shows a BGR image in the GUI.

#### C++

- `#include "HAL.hpp"` - to import the HAL (Hardware Abstraction Layer) library class. This class contains the functions that send and receive information to and from the Hardware (Gazebo).
- `#include "WebGUI.hpp"` - to import the WebGUI (Web Graphical User Interface) library class. This class contains the functions used to view the debugging information, like image widgets.

**Direct Kinematics**

- `HAL::MoveAbsJ(joints, speed, wait_time);` - Moves the robot to the given angular position for each joint. `joints` is `std::array<double, 6>` in degrees, `speed` in [0,1], `wait_time` in seconds.
- `HAL::MoveSingleJ(joint_number, relative_angle, speed, wait_time);` - Moves a single joint by a relative angular increment. `joint_number` in [1,6], angle in degrees.
- `HAL::move_joint_arm(joint_0, joint_1, joint_2, joint_3, joint_4, joint_5);` - Moves the robot to these joint angles (in degrees) at half speed.

**Inverse Kinematics**

- `HAL::MoveJoint(xyz, ypr, speed, wait_time);` - Moves the TCP to an absolute Cartesian pose. `xyz` is `std::array<double, 3>` in metres, `ypr` in degrees.
- `HAL::MoveLinear(xyz, ypr, speed, wait_time);` - Moves the TCP in a linear trajectory to an absolute Cartesian pose. `xyz` in metres, `ypr` in degrees.
- `HAL::MoveRelLinear(xyz, speed, wait_time);` - Moves the TCP by a relative Cartesian increment. `xyz` is `std::array<double, 3>` in metres.
- `HAL::MoveRelReor(ypr, speed, wait_time);` - Reorients the TCP by relative angular increments. `ypr` is `std::array<double, 3>` in degrees.

**MoveIt Servo** (only in the Sausage exercise servo world)

- `HAL::Servo(enable);` - Enables (`true`) or disables (`false`) MoveIt Servo. Disable it before using the `Move` functions again. Returns `false` if the request failed.
- `HAL::ServoTwist(vx, vy, vz, wx, wy, wz);` - Sends one velocity command to the TCP, linear in m/s and angular in rad/s, in the `base_link` frame. The angular velocities default to `0.0`. Servo stops the arm if no new command arrives in 0.1 s, so it has to be sent in a loop.
- `HAL::ServoForTime(vx, vy, vz, seconds, wx, wy, wz);` - Keeps sending the same velocity command for `seconds` and then stops the arm.

**Robot state**

- `HAL::get_Joint_states();` - Returns the current joint angles in degrees as `std::array<double, 6>`, in the order `MoveAbsJ` takes them.
- `HAL::get_TCP_position();` - Returns the current TCP position in metres as `std::array<double, 3>`.
- `HAL::get_TCP_orientation();` - Returns the current TCP orientation in degrees as `std::array<double, 3>`, in the order `[yaw, pitch, roll]`.

**Home position**

- `HAL::set_home_position(joints);` - Sets the home position, a `std::array<double, 6>` in degrees. Defaults to `{0, -90, 0, 0, -90, 0}`.
- `HAL::get_home_position();` - Returns the home position as `std::array<double, 6>`.
- `HAL::back_to_home();` - Moves the robot to the home position and opens the gripper.

**Gripper**

- `HAL::GripperSet(relative_closure, wait_time);` - Controls the gripper. `relative_closure` in [0,100] (0 = fully open, 100 = fully closed). When closing (`> 5`) contact-based automatic attachment is enabled; when opening (`<= 5`) the attached sausage is automatically released.

**Cameras**

- `HAL::get_image(camera);` - Returns the 640 x 480 BGR image of the `"hand"` camera (default), on the wrist, or of the `"base"` camera, fixed over the belt, as a `cv::Mat`.
- `HAL::detect_sausages(camera);` - Finds the sausages on the belt in the image of that camera (`"hand"` by default) and returns a `std::vector<SausageDetection>`.
- `HAL::detect_sausages(camera, drawing);` - Same, and also fills the `cv::Mat` `drawing` with the image with the sausages marked on it.

Each `SausageDetection` has the same fields as in Python: `center` (`cv::Point`), `position`, `orientation` and `inside_roi`.

**WebGUI**

- `WebGUI::show_image(image);` - Shows a BGR `cv::Mat` in the GUI.

In order to use the HAL-based controls you must include the following lines:

```cpp
#include "HAL.hpp"
#include "WebGUI.hpp"
#include "Frequency.hpp"

void exercise() {
    Frequency freq = Frequency();
    // Enter sequential code!

    while (true)
    {
        // Enter iterative code!
        freq.tick();


    }
}
```

### ROS 2-direct Implementation

Use standard ROS 2 topics, services and actions for direct communication with the simulation.

- `/joint_states` - Subscribe to this topic to read the position of every joint. Message type: `sensor_msgs/msg/JointState`

- `/Robpose` - Subscribe to this topic to receive the current TCP pose in `base_link`. Message type: `ros2srrc_data/msg/Robpose`

- `/Robmove` - Action to move the TCP to a pose planned by MoveIt 2 (`type` `"PTP"` or `"LIN"`, `speed` between 0 and 1, position `x`, `y`, `z` and quaternion `qx`, `qy`, `qz`, `qw` in `base_link`). Action type: `ros2srrc_data/action/Robmove`

- `/Move` - Action for the joint and relative movements (`MoveJ`, `MoveR`, `MoveL` and `MoveROT`). Action type: `ros2srrc_data/action/Move`

- `/gripper_controller/follow_joint_trajectory` - Action to move `robotiq_85_left_knuckle_joint`, from `0.0` (open) to `1.0` (closed). Action type: `control_msgs/action/FollowJointTrajectory`

- `/gripper_auto_attach` - Publish `true` to grasp the sausage the gripper touches and `false` to release it. Message type: `std_msgs/msg/Bool`

- `/hand_camera/image` and `/base_camera/image` - Subscribe to these topics to receive the images of the hand and base cameras. Message type: `sensor_msgs/msg/Image`

- `/servo_node/switch_command_type` - Service to choose the command MoveIt Servo follows, call it with `command_type` `1` (twist) before sending velocities (only in the Sausage exercise servo world). Service type: `moveit_msgs/srv/ServoCommandType`

- `/servo_node/pause_servo` - Service to pause (`data` `true`) or resume (`data` `false`) MoveIt Servo (only in the Sausage exercise servo world). Service type: `std_srvs/srv/SetBool`

- `/servo_node/delta_twist_cmds` - Publish to this topic the TCP velocity for MoveIt Servo, with `frame_id` `base_link`. Message type: `geometry_msgs/msg/TwistStamped`

For image debugging:

- `/webgui_image` - Publish to this topic to set the debug image in the GUI interface. Message type: `sensor_msgs/msg/Image`

#### Python

**Note**: Ensure this import is included in your script to access the Web GUI functionalities.

`import WebGUI` - to enable the Web GUI for visualizing camera images.

To have frequency control you need to use standard ROS 2 mechanisms to manage loop timing:

- `rclpy.spin()` - Event-driven execution using callbacks.
- `rclpy.spin_once()` - Single-step processing, often with custom timers.
- `rclpy.Rate()` - Loop-based frequency control.

**Note**
`WebGUI` already initializes `rclpy` internally, so this should be taken into account when building a direct ROS 2 solution.

#### C++

In order to use direct ros controls you must include the following lines:

```cpp
#ifndef USER_NODE
#define USER_NODE

#include "rclcpp/rclcpp.hpp"

class UserNode : public rclcpp::Node {
  // Your class
};

#endif
```

You must define `USER_NODE` and a `UserNode` node class.

To have frequency control you may use a timer and a control function as follows:

```cpp
  UserNode() : Node("user_node")
  {
    // More subscribers and publishers
    timer_ = create_wall_timer(100ms, std::bind(&UserNode::control_cycle, this));
  };

// More Code

  void control_cycle(){
    // Your function
  };
```

### Argument examples

**Data targets for `MoveAbsJ` (joint angles, in degrees)**

```
absj_home = [0, -90, 0, 0, -90, 0]
absj_down = [0, -90, 90, -90, -90, 0]
```

`absj_home` is the pose the arm starts in, pointing up. At `absj_down` the gripper points down over the robot base.

**Absolute YPR orientation for `MoveJoint` and `MoveLinear` (in degrees)**

```
YPR_down = [180, 0, 0]
```

**Cartesian increments for `MoveRelLinear`, [Ax, Ay, Az] in metres**

```
decrease_z_10 = [0, 0, -0.10]
increase_z_10 = [0, 0,  0.10]
```

**The same examples in C++**

```cpp
HAL::MoveAbsJ({0, -90, 90, -90, -90, 0}, 0.5, 0.5);
HAL::MoveRelLinear({0, 0, -0.10}, 0.1, 0.5);
```

### Robot and scene

- The robot is a UR3 arm with a Robotiq 2F-85 gripper, standing on a pedestal 0.8 m tall next to the belts.
- All the poses of the `Move` functions are in the `base_link` frame of the arm, with its origin at the base of the arm and `z` up.
- The sausages are about 8.5 cm long and 2 cm thick, and lie on their side.
- The sausages arrive on the belt next to the robot, 0.5 m wide and 1.2 m long, with its surface about 6 cm below the base of the arm. A second belt, which does not move, crosses in front of the robot.
- The hand camera is mounted on the side of the wrist, 6.7 cm away from the gripper axis, so a sausage right under the gripper is not in the centre of the image.

**Conveyor Belt World.** In `base_link`, `x` runs across the belt and `y` along it, towards the far end.

- Four sausages appear at the far end of the belt with random positions and orientations, about 25 s after the world starts.
- The belt carries them towards the robot at 0.15 m/s and stops when the first one reaches `y` ≈ 0.35 m. They end up within `x` ∈ [-0.18, 0.18] m.

**Sausage exercise servo.** The arm is turned 90 degrees: in `base_link`, `x` runs along the belt, towards its far end, and `y` across it.

- A sausage appears at the far end of the belt every 50 s, the first one about 25 s after the world starts.
- The belt carries them towards the robot at 0.07 m/s. It stops while the gripper, closing, touches a sausage, and starts again when the gripper opens.

## Theory

### Detecting objects by colour

The sausages are found by colour. Colour segmentation works better in the HSV colour space than in BGR, because the hue separates the colour from the lighting. A mask of the sausage colour, cleaned with morphological operations, gives one contour per sausage, and the minimum area rectangle around a contour gives its centre and the angle of its long side.

### From a pixel to the belt

A camera turns a point of the scene into a pixel and loses its distance. Since all the sausages lie on the belt, which is a plane, the pixels of a camera that does not move can be turned back into belt coordinates with a homography, a 3 x 3 matrix that can be computed from four or more pixels whose belt coordinates are known.

### Relationship among ROS 2, MoveIt 2, Gazebo and the JdeRobot API

- [ROS](https://www.ros.org/) (Robot Operating System) is a robotics middleware which contains a set of open source libraries for developing robot applications.
- [MoveIt](https://moveit.ros.org/) is an open source Motion Planning framework for industrial robots which integrates motion planning, collision checking, manipulation and 3D perception capabilities. [MoveIt Servo](https://moveit.picknik.ai/humble/doc/examples/realtime_servo/realtime_servo_tutorial.html) moves the arm in real time from velocity commands.
- [Gazebo](https://gazebosim.org/) is a physics simulator mainly used for robot simulation.
- The HAL API provided by JdeRobot Robotics Academy is built on top of the above tools and the IFRA Cranfield repositories (see References), so you do not need to learn all of them to start simulating industrial robot manipulation.

## Hints

Simple hints to help you solve the Sausage Packaging exercise.

### Where to insert and run the code

In the launched web page, type your code in the text editor and run it by pressing the play button:

```python
import HAL
import WebGUI
# Enter sequential code here!

while True:
    # Enter iterative code here!
```

### Why does the robot sometimes fail to move to a desired pose?

The most likely reason is that your specified pose is unreachable for the robot arm, so MoveIt cannot plan a trajectory from the current pose to the desired pose. You will see this message when that happens:

```bash
Robot movement FAILED, check REASON in MoveIt output
```

A linear move from the starting pose, with the arm pointing up, usually fails. Move the joints first with `MoveAbsJ`.

### Why does `detect_sausages` return an empty list?

The first time it is called with each camera, it looks for the black surface of the belt to find its edges, and they must be in the image. If they are not, it prints a warning and returns an empty list. Sausages outside the band of rows it checks are also left out.

## References

1. IFRA-Cranfield (2023). ROS 2 Sim-to-Real Robot Control. [https://github.com/IFRA-Cranfield/ros2_SimRealRobotControl](https://github.com/IFRA-Cranfield/ros2_SimRealRobotControl)
2. [https://moveit.ros.org/](https://moveit.ros.org/)
3. [https://gazebosim.org/](https://gazebosim.org/)
4. [https://docs.opencv.org/4.x/df/d9d/tutorial_py_colorspaces.html](https://docs.opencv.org/4.x/df/d9d/tutorial_py_colorspaces.html)
