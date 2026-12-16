---
permalink: /exercises/MobileRobots/laser_slam
title: "Laser SLAM"

sidebar:
  nav: "docs"

toc: true
toc_label: "TOC Laser SLAM"
toc_icon: "cog"

gallery:
  - url: /assets/images/exercises/laser_slam/laser_slam_teaser.png
    image_path: /assets/images/exercises/laser_slam/laser_slam_teaser.png
    alt: "Laser SLAM"
    title: "Laser SLAM"

world:
  - url: /assets/images/exercises/laser_slam/intel_lab.png
    image_path: /assets/images/exercises/laser_slam/intel_lab.png
    alt: "Intel Research Lab"
    title: "Intel Research Lab"

drift:
  - url: /assets/images/exercises/laser_slam/odometry_vs_slam.png
    image_path: /assets/images/exercises/laser_slam/odometry_vs_slam.png
    alt: "Map built with odometry only and with SLAM"
    title: "Map built with odometry only and with SLAM"

particles:
  - url: /assets/images/exercises/laser_slam/particle_filter.png
    image_path: /assets/images/exercises/laser_slam/particle_filter.png
    alt: "Particle filter on the map being built"
    title: "Particle filter on the map being built"

loop_closure:
  - url: /assets/images/exercises/laser_slam/loop_closure.png
    image_path: /assets/images/exercises/laser_slam/loop_closure.png
    alt: "Map without and with loop closures"
    title: "Map without and with loop closures"

pose_graph:
  - url: /assets/images/exercises/laser_slam/pose_graph.png
    image_path: /assets/images/exercises/laser_slam/pose_graph.png
    alt: "Pose graph"
    title: "Pose graph"

frontiers:
  - url: /assets/images/exercises/laser_slam/frontiers.png
    image_path: /assets/images/exercises/laser_slam/frontiers.png
    alt: "Frontier-based exploration"
    title: "Frontier-based exploration"
---

## Goal

The goal of this exercise is to build the map of an unknown office floor while localizing the robot on that same map, the problem known as SLAM (Simultaneous Localization And Mapping). The robot only has a LIDAR and a noisy odometry, its real position is not available to the code.

The robot must be able to:

- Estimate its own pose on the map it is building
- Build a consistent map of the whole floor while moving
- Correct the accumulated error when it comes back to a place it has already seen
- Explore the floor autonomously until every reachable room has been mapped

The GUI has two panels. The left one shows the real map of the floor and the real pose of the robot with its trail, only for comparison. The right one shows what your code sends: your map, your estimated pose and your particles.

{% include gallery caption="Laser SLAM." %}

## Frequency API

### Python

- `import Frequency` - to import the Frequency library class. This class contains the tick function to regulate the execution rate.
- `Frequency.tick(ideal_rate)` - regulates the execution rate to the number of Hz specified. Defaults to 50 Hz.

### C++

- `#include "Frequency.hpp"` - to import the Frequency library class. This class contains the tick function to regulate the execution rate.
- `Frequency freq = Frequency();` - to instanciate the Frequency class.
- `freq.tick(ideal_rate);` - regulates the execution rate to the number of Hz specified. Defaults to 50 Hz.

## Available Worlds

- **Intel Research Lab TurtleBot4** — office floor of about 29 x 29 m inspired by the Intel Research Lab in Seattle, a classic data set of the SLAM literature. A ring of corridors surrounds a central block of meeting rooms, with around thirty offices on the outer side and an open laboratory in the north-east corner. The robot is a **TurtleBot 4** with low odometry noise that starts in the east corridor at (8.58, 0.28), facing north. The odometry is given in world coordinates, so it starts at that pose and drifts from there.

{% include gallery id="world" caption="Intel Research Lab." %}

## Robot API

This exercise now supports ROS 2-direct implementation in addition to the original HAL-based approach. Below you'll find the details for both options.

### HAL-based Implementation

#### Python

- `import HAL` - to import the HAL library class. This class contains the functions that receive information from the sensors or work with the actuators.
- `import WebGUI` - to import the WebGUI (Web Graphical User Interface) library class. This class contains the functions used to view the debugging information, like image widgets.
- `HAL.getOdom().x` - to get the approximated X coordinate of the robot (with noise).
- `HAL.getOdom().y` - to get the approximated Y coordinate of the robot (with noise).
- `HAL.getOdom().yaw` - to get the approximated orientation of the robot (with noise).
- `HAL.getOdom().timeStamp` - to get the time of the odometry reading, in seconds.
- `HAL.setV(velocity)` - to set the linear velocity.
- `HAL.setW(velocity)` - to set the angular velocity.
- `HAL.getLaserData()` - to get the data of the LIDAR, which consists of 360 values, one per degree. Index 0 points to the front of the robot and the angle grows counterclockwise. A value that is not finite means that the ray got no valid echo. Also contains `minAngle`, `maxAngle`, `minRange`, `maxRange` and `timeStamp`.
- `WebGUI.setUserMap(map)` - shows the user built map on the right panel. Accepts a two-dimensional uint8 numpy array (grayscale) or a three-dimensional one (BGR). The array must be 590 pixels high and 590 pixels wide, 5 cm per pixel, with the world origin at the centre.
- `WebGUI.setUserMapPoints(points)` - shows a map made of points on the right panel. Accepts a list of `[x, y]` points in gazebo world coordinates, each one is drawn as a black pixel.
- `WebGUI.showPosition(x, y, yaw)` - shows the estimated pose of the robot on the right panel. The values must be in gazebo world coordinates.
- `WebGUI.showParticles(particles)` - shows the particles on the right panel. Accepts a list of particles, each one a list `[x, y, yaw]` in gazebo world coordinates.
- `WebGUI.poseToMap(x, y, yaw)` - converts a gazebo world coordinate system position to a map pixel. Returns `[column, row, yaw]`.
- `WebGUI.mapToPose(column, row, yaw)` - converts a map pixel to a gazebo world coordinate system position. Returns `[x, y, yaw]`.

#### C++

- `#include "HAL.hpp"` - to import the HAL (Hardware Abstraction Layer) library class. This class contains the functions that send and receive information to and from the Hardware (Gazebo).
- `#include "WebGUI.hpp"` - to import the WebGUI (Web Graphical User Interface) library class. This class contains the functions used to view the debugging information, like image widgets.
- `HAL::set_v(velocity);` - sets the linear velocity of the robot. The input is a `float`. Returns `void`.
- `HAL::set_w(velocity);` - sets the angular velocity of the robot. The input is a `float`. Returns `void`.
- `HAL::get_odom();` - returns the noisy odometry pose as a `HAL::Pose3d`.
- `HAL::get_odom().x;` - gets the noisy odometry x position (`double`).
- `HAL::get_odom().y;` - gets the noisy odometry y position (`double`).
- `HAL::get_odom().yaw;` - gets the noisy odometry orientation around the vertical axis (`double`).
- `HAL::get_odom().timeStamp;` - gets the time of the odometry reading in seconds (`double`).
- `HAL::get_laser_data();` - returns the laser sensor data as a `HAL::LaserData`.
- `HAL::get_laser_data().values;` - contains the 360 laser distance readings as a `std::vector<float>`, index 0 points to the front and the angle grows counterclockwise.
- `HAL::get_laser_data().minAngle;` - minimum laser angle (`double`).
- `HAL::get_laser_data().maxAngle;` - maximum laser angle (`double`).
- `HAL::get_laser_data().minRange;` - minimum valid laser range (`double`).
- `HAL::get_laser_data().maxRange;` - maximum valid laser range (`double`).
- `HAL::get_laser_data().timeStamp;` - time of the laser reading in seconds (`double`).
- `WebGUI::set_user_map(image);` - displays the user built map on the right panel. The input must be a 590x590 `cv::Mat`, grayscale or BGR. Returns `void`.
- `WebGUI::set_user_map_points(points);` - displays a map made of points on the right panel. The input must be a `std::vector<std::vector<double>>` of `[x, y]` points in Gazebo world coordinates. Returns `void`.
- `WebGUI::show_position(x, y, yaw);` - displays the estimated robot pose on the right panel. The inputs are `double` values in Gazebo world coordinates. Returns `void`.
- `WebGUI::show_particles(particles);` - displays the particle set on the right panel. The input must be a `std::vector<std::vector<double>>`, where each particle is `[x, y, yaw]` in Gazebo world coordinates. Returns `void`.
- `WebGUI::pose_to_map(x, y, yaw);` - converts a pose from Gazebo world coordinates to map pixel coordinates. The inputs are `double` values. Returns a `std::vector<double>` with `[column, row, yaw]`.
- `WebGUI::map_to_pose(map_x, map_y, map_yaw);` - converts a pose from map pixel coordinates to Gazebo world coordinates. The inputs are `double` values. Returns a `std::vector<double>` with `[x, y, yaw]`.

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

##### C++ API Examples

1. Example to get the noisy odometry:

   ```cpp
   HAL::Pose3d odom = HAL::get_odom();

   double odom_x = odom.x;
   double odom_y = odom.y;
   double odom_yaw = odom.yaw;
   ```

2. Example to get laser data:

   ```cpp
   HAL::LaserData laser = HAL::get_laser_data();

   if (!laser.values.empty()) {
       float front_distance = laser.values[0];
   }
   ```

3. Example to show the estimated pose and the particles:

   ```cpp
   WebGUI::show_position(x, y, yaw);

   std::vector<std::vector<double>> particles;
   particles.push_back({x, y, yaw});
   particles.push_back({x + 0.1, y, yaw});
   WebGUI::show_particles(particles);
   ```

4. Example to show a map made of points:

   ```cpp
   std::vector<std::vector<double>> points;
   points.push_back({1.0, 2.0});
   points.push_back({1.05, 2.0});
   WebGUI::set_user_map_points(points);
   ```

### ROS 2-direct Implementation

Use standard ROS 2 topics for direct communication with the simulation.

- `/do150/cmd_vel` - Publish to this topic to set both linear and angular velocities. Message type: `geometry_msgs/msg/Twist`

- `/do150/odom_noisy` - Subscribe to this topic to receive the noisy odometry. Message type: `nav_msgs/msg/Odometry`

- `/do150/laser/scan` - Subscribe to this topic to receive laser data. Message type: `sensor_msgs/msg/LaserScan`. The first range points to the front of the robot (`angle_min` is 0).

For WebGUI debugging:

- `/webgui/user_map` - Publish to this topic to display your map on the right panel. Message type: `sensor_msgs/msg/Image`  
  QoS: `TRANSIENT_LOCAL`, depth `1` The map must be a `mono8` image with **590 pixels width** and **590 pixels height**.

- `/webgui/user_map_points` - Publish to this topic to display a map made of points on the right panel, the `x` and `y` of each pose are the point in world coordinates. Message type: `geometry_msgs/msg/PoseArray`  
  QoS: `TRANSIENT_LOCAL`, depth `1`

- `/webgui/estimated_pose` - Publish to this topic to display the estimated robot pose. Message type: `geometry_msgs/msg/PoseStamped`  
  QoS: `TRANSIENT_LOCAL`, depth `1`

- `/webgui/particles` - Publish to this topic to display the particle set. Message type: `geometry_msgs/msg/PoseArray`  
  QoS: `TRANSIENT_LOCAL`, depth `1`

#### Python

**Note**: Ensure this import is included in your script to access the Web GUI functionalities.

`import WebGUI` - to enable the Web GUI for visualizing the map.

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

### Types conversion

#### Laser

```python
import math
import numpy as np

def parse_laser_data(laser_data):
    """ Returns the valid laser readings as (x, y) points in the robot frame.
        Index 0 points to the front of the robot and the angle grows
        counterclockwise, one degree per reading.
    """
    ranges = np.asarray(laser_data.values)
    angles = np.radians(np.arange(len(ranges)))
    valid = np.isfinite(ranges) & (ranges > laser_data.minRange)
    x = ranges[valid] * np.cos(angles[valid])
    y = ranges[valid] * np.sin(angles[valid])
    return np.column_stack((x, y))

# Usage
laser_data = HAL.getLaserData()
if len(laser_data.values) > 0:
    points = parse_laser_data(laser_data)
```

## Theory

SLAM joins the two previous exercises. In [Laser Mapping](https://jderobot.github.io/RoboticsAcademy/exercises/MobileRobots/laser_mapping) the pose of the robot was known and the map was built from it. In [Montecarlo Laser Localization](https://jderobot.github.io/RoboticsAcademy/exercises/MobileRobots/montecarlo_laser_loc/) the map was known and the pose was estimated on it. Here neither the map nor the pose are known: each one has to be estimated using the other.

### Why odometry is not enough

The odometry integrates the wheel motion, so every small error in a turn or an advance stays in the estimate forever. After a few minutes the robot believes it is metres away from where it is, and a map built by placing the laser readings at the odometry pose is useless. The figure shows the same run mapped with the odometry pose and with a SLAM estimate.

{% include gallery id="drift" caption="Odometry only (left) against a SLAM estimate (right). The green line is the real path." %}

### Localization on the map being built

The particle filter of the Montecarlo exercise can be reused, with the map it localizes on being the map built so far. Each particle is a hypothesis of the pose. When the robot moves, every particle moves with the odometry increment plus some noise (motion model). When a scan arrives, every particle is weighted by how well the scan, placed at that particle, matches the map (observation model). Resampling keeps the particles that explain the scan and discards the rest.

A practical way to evaluate the observation model is a *likelihood field*: a grid where each cell stores how close it is to an obstacle of the map, so the weight of a particle combines the values of the cells where a few of its laser beams end. The field only has to be recomputed when the map changes, not for every particle.

{% include gallery id="particles" caption="Particles around the robot. The orange points are the current scan placed at the estimated pose." %}

### Building the map

Once the pose is estimated, the scan can be added to the map. Two common representations are:

- **Occupancy grid** - the same grid of the Laser Mapping exercise, with each scan updating the cells along its rays.
- **Point map with keyframes** - the scan is stored as a set of points together with the pose where it was taken (a *keyframe*), only every few tens of centimetres or after a turn. The map is the union of all keyframes placed at their poses.

Each new keyframe can also be aligned with the last ones (*scan matching*) before being stored, searching the small displacement that best overlaps both, which reduces the drift between consecutive keyframes.

Keyframes are useful because the map can be rebuilt when their poses change, which is exactly what a loop closure needs.

### Loop closure

Even with a good filter the error grows slowly along a long corridor. When the robot comes back to a place it has already seen, the new scan can be matched against the old keyframes of that place. If they match, the robot knows how far its estimate has drifted, and that error has to be spread along all the path travelled since then. Without this step the map ends up with doubled walls.

{% include gallery id="loop_closure" caption="The same run mapped without loop closures (left) and with them (right). The bottom row zooms into the orange square, where the walls seen twice end up doubled." %}

### Pose graph

The usual way to spread the correction is a pose graph. Each keyframe is a node, and each edge is a constraint between two keyframes: consecutive keyframes are linked by the motion between them, and a loop closure adds an edge between two distant ones. Finding the node poses that best satisfy all the edges is a least squares problem, solved with a few Gauss-Newton iterations. After the optimization the map is rebuilt from the new keyframe poses.

{% include gallery id="pose_graph" caption="Pose graph after exploring the whole floor. Blue edges come from consecutive keyframes and orange edges from loop closures." %}

### Exploration

To map the whole floor the robot needs to decide where to go. Wall following is simple but tends to circle around rooms and furniture forever. A common alternative is *frontier-based exploration*: a frontier is the border between known free space and unknown space. The robot plans a path to the nearest reachable frontier, goes there, updates the map and repeats until no frontier is left. Each trip opens new frontiers in the next room, and when there are none left the reachable floor is fully mapped.

{% include gallery id="frontiers" caption="Free (white), occupied (black) and unknown (grey) cells. The green cells are frontiers and the blue line is the path to the nearest one." %}

## References

1. S. Thrun, W. Burgard, D. Fox. *Probabilistic Robotics*. MIT Press, 2005.
2. G. Grisetti, R. Kümmerle, C. Stachniss, W. Burgard. [A Tutorial on Graph-Based SLAM](http://www2.informatik.uni-freiburg.de/~stachnis/pdf/grisetti10titsmag.pdf). IEEE Intelligent Transportation Systems Magazine, 2010.
3. E. Olson. [Real-Time Correlative Scan Matching](https://april.eecs.umich.edu/pdfs/olson2009icra.pdf). ICRA, 2009.
4. B. Yamauchi. [A Frontier-Based Approach for Autonomous Exploration](https://www.cs.cmu.edu/~motionplanning/papers/sbp_papers/integrated1/yamauchi_frontiers.pdf). CIRA, 1997.
