# Info for developers: exercise status about direct ROS2 support, C++ support and which simulator it is based on

## 🟢 Operational Exercises

| Exercise ID                          | Python simpleAPI | Python ROS2 | C++ simpleAPI | C++ ROS2 | URL Docs                          | Video                              | 🟧 Gazebo Harmonic | 🟧 Gazebo Jetty |          Notes          |
| ------------------------------------ | :--------------: | :---------: | :-----------: | :------: | --------------------------------- | ---------------------------------- | :----------------: | :-------------: | :---------------------: |
| Basic Vacuum Cleaner                 |        ok        |     ok      |      ok       |    ok    | [Docs][doc_basic_vacuum_cleaner]  | [Link][vid_basic_vacuum]           |         ok         |     Python      |           FSM           |
| Follow Line                          |        ok        |     ok      |      ok       |    ok    | [Docs][doc_follow_line]           | [Link][vid_follow_line]            |         ok         |       ok        |       PID control       |
| Obstacle Avoidance                   |        ok        |     ok      |      ok       |    ok    | [Docs][doc_obstacle_avoidance]    | [Link][vid_obstacle]               |         ok         |     Python      |           VFF           |
| Global navigation                    |        ok        |     ok      |      ok       |    ok    | [Docs][doc_global_navigation]     | [Link][vid_global_nav]             |         ok         |     Python      |           GPP           |
| Laser Gridmap mapping                |        ok        |     ok      |      ok       |    ok    | [Docs][doc_laser_grid_map]        | [Link][vid_laser_mapping]          |         ok         |     Python      |                         |
| MonteCarlo Laser Loc                 |        ok        |     ok      |      ok       |    ok    | [Docs][doc_mntcrl_laser_loc]      | [Link][vid_montecarlo_laser]       |         ok         |     Python      |          AMCL           |
| MonteCarlo Visual Loc                |        ok        |     ok      |      ok       |    ok    | [Docs][doc_mntcrl_visual_loc]     | -                                  |         ok         |     Python      |          AMCL           |
| Marker-based visual Loc              |        ok        |     ok      |      ok       |    ok    | [Docs][doc_marker_visual_loc]     | [Link][vid_marker_loc]             |         ok         |     Python      |           PnP           |
| Localized Vacuum Cleaner             |        ok        |     ok      |      ok       |    ok    | [Docs][doc_localized_vacuum]      | [Link][vid_localized_vacuum]       |         ok         |     Python      |           BSA           |
| Autoparking                          |        ok        |     ok      |      ok       |    ok    | [Docs][doc_autoparking]           | [Link][vid_autoparking]            |         ok         |     Python      |                         |
| Amazon Warehouse                     |        ok        |     ok      |      ok       |    ok    | [Docs][doc_amazon_warehouse]      | [Link][vid_amazon_warehouse]       |         ok         |     Python      |                         |
| Follow Person                        |        ok        |     ok      |      ok       |    ok    | [Docs][doc_follow_person]         | [Link][vid_follow_person]          |         ok         |     Python      |                         |
| Drone Follow Road                    |        ok        |     ok      |      ok       |    ok    | [Docs][doc_drone_follow_road]     | -                                  |         ok         |   missing As2   |                         |
| Drone Rescue people                  |        ok        |     ok      |      ok       |    ok    | [Docs][doc_drone_rescue_people]   | -                                  |         ok         |   missing As2   |                         |
| Drone Gymkhana                       |        ok        |     ok      |      ok       |    ok    | [Docs][doc_drone_gymkhana]        | [Link][vid_drone_gymkhana]         |         ok         |   missing As2   |                         |
| Drone Power tower Inspection         |        ok        |     ok      |      ok       |    ok    | [Docs][doc_drone_inspection]      | -                                  |         ok         |   missing As2   |                         |
| Visual 3D reconstruction             |        ok        |     ok      |      ok       |    ok    | [Docs][doc_3d_reconstruction]     | [Link][vid_3d_reconstr]            |         ok         |                 |                         |
| DL e2e Visual control                |        ok        |     ok      |      ok       |    ok    | [Docs][doc_dl_e2e_visual_control] | -                                  |         ok         |     Python      |                         |
| Basic Computer Vision                |        ok        |     ok      |      ok       |    ok    | [Docs][doc_basic_comp_vision]     | [Link][vid_basic_cv]               |        none        |      none       |                         |
| DL image classification              |        ok        |     ok      |      ok       |    ok    | [Docs][doc_dl_classification]     | -                                  |        none        |      none       |                         |
| DL visual object detection           |        ok        |     ok      |      ok       |    ok    | [Docs][doc_visual_obj_detection]  | -                                  |        none        |      none       |                         |
| Pick and Place                       |        ok        |     ok      |      ok       |    ok    | [Docs][doc_pick_and_place]        | [Link][vid_pick_place]             |         ok         |       ok        |      reset failure      |
| Machine Vision with industrial robot |        ok        |     ok      |      ok       |    ok    | [Docs][doc_machine_vision_indus]  | [Link][vid_machine_vision]         |         ok         |       ok        |      reset failure      |
| Palletizing with industrial robot    |        ok        |     ok      |      ok       |    ok    | [Docs][doc_palletizing]           | -                                  |         ok         |       ok        |      reset failure      |
| Car junction                         |        ok        |     ok      |      ok       |    ok    | [Docs][doc_car_junction]          | -                                  |         ok         |     Python      |                         |
| Drone Labyrinth escape               |        ok        |     ok      |      ok       |    ok    | [Docs][doc_labyrinth_escape]      | [Link (old)][vid_labyrinth_escape] |         ok         |   missing As2   |                         |
| Drone Position control               |        ok        |     ok      |      ok       |    ok    | [Docs][doc_position_control]      | [Link (old)][vid_position_control] |         ok         |   missing As2   |                         |
| Drone Follow TurtleBot               |        ok        |     ok      |      ok       |    ok    | [Docs][doc_follow_turtlebot]      | [Link (old)][vid_follow_turtlebot] |         ok         |   missing As2   |                         |
| Drone Package delivery               |        ok        |     ok      |      ok       |    ok    | [Docs][doc_package_delivery]      | [Link (old)][vid_package_delivery] |         ok         |   missing As2   |      reset failure      |
| Drone hangar                         |        ok        |     ok      |      ok       |    ok    | [Docs][doc_drone_hangar]          | [Link (old)][vid_drone_hangar]     |         ok         |   missing As2   |                         |
| Drone Visual Lander                  |        ok        |     ok      |      ok       |    ok    | [Docs][doc_visual_lander]         | [Link (old)][vid_visual_lander]    |         ok         |   missing As2   | missing actor collision |
| Drone Cat and Mouse                  |        ok        |     ok      |      ok       |    ok    | [Docs][doc_drone_cat_mouse]       | [Link][vid_drone_cat_mouse]        |         ok         |   missing As2   |                         |
|                                      |                  |             |               |          |                                   |                                    |                    |                 |                         |
| Dynamic Window Approach              |        ok        |     ok      |      ok       |    ok    | [Docs][doc_dynamic_window]        | [Link][vid_dynamic_window]         |         ok         |                 |                         |
| Visual Odometry                      |        ok        |     ok      |      ok       |    ok    | [Docs][doc_visual_odom]           | [Link][vid_visual_odometry]        |         ok         |                 |                         |
| Visibility Graph Navigation          |        ok        |     ok      |      ok       |    ok    | [Docs][doc_visibility_graph]      | [Link][vid_visibility_graph]       |         ok         |                 |                         |
| Rapidly Exploring Random Trees nav   |        ok        |     ok      |      ok       |    ok    | [Docs][doc_rrt]                   | [Link][vid_rrt]                    |         ok         |                 |                         |
| Line-based Mapping                   |        ok        |     ok      |      ok       |    ok    | [Docs][doc_line_mapper]           | [Link][vid_line_mapper]            |         ok         |                 |                         |
| Mobile Manipulation                  |        ok        |     ok      |      ok       |    ok    | [Docs][doc_mobile_manipulation]   | -                                  |        ok         |                         |
| Sausage Packaging                    |        ok        |     ok      |      ok       |    ok    | -                                 | [Link][vid_sausage]                |        ok         |                         |
| F1 Pursuit                           |        ok        |     ok      |      ok       |    ok    | [Docs][doc_f1_pursuit]            | -                                  |        ok         |                         |
| F1 Race                              |        ok        |     ok      |      ok       |    ok    | [Docs][doc_obstacle_avoidance]    | -                                  |        ok         |                         |
| Tomatoes Harvesting                  |        ok        |     ok      |      ok       |    ok    | [Docs][doc_tomatoes_harvesting]   | [Link][vid_tomatoes]               |        ok         |                         |
| HRI Sound                            |        ok        |     ok      |      ok       |    ok    | [Docs][doc_hri_sound]             | [Link][vid_hri_sound]              |        ok         |  

## 🚧 Exercises under repair / workshop state

| Exercise ID                      | Python simpleAPI | Python ROS2 | C++ simpleAPI | C++ ROS2 | Video | 🟧 Gazebo Harmonic | 🟧 Gazebo Jetty | Notes  |
| -------------------------------- | :--------------: | :---------: | :-----------: | :------: | ----- | :----------------: | :----------------: | ------ |
| Digital Image Processing         |        ok        |             |               |          | -     |        none        |        none        | broken |
| Follow face                      |                  |             |               |          | -     |         -          |         -          | broken |
| Follow line Turtlebot (physical) |                  |             |               |          | -     |         -          |         -          | broken |
| Opticalflow teleop               |                  |             |               |          | -     |         -          |         -          | broken |

[vid_follow_line]: https://www.youtube.com/watch?v=HRZC1-tGW-s
[vid_obstacle]: https://www.youtube.com/watch?v=6JvlBnJsP90
[vid_autoparking]: https://www.youtube.com/watch?v=vQbbNEC_Dc8
[vid_follow_person]: https://www.youtube.com/watch?v=_5i4MkE5HxI
[vid_basic_cv]: https://www.youtube.com/watch?v=vXg-QYPyvhk
[vid_machine_vision]: https://www.youtube.com/watch?v=ELx35ymlQXk
[vid_basic_vacuum]: https://www.youtube.com/watch?v=ceQO6Z_ZiCM
[vid_pick_place]: https://www.youtube.com/watch?v=6AJ77qydej4
[vid_amazon_warehouse]: https://www.youtube.com/watch?v=t-sJ1vK8yGk
[vid_laser_mapping]: https://www.youtube.com/watch?v=rH7A-gPXplU
[vid_localized_vacuum]: https://www.youtube.com/watch?v=cajn0qb-oeY
[vid_global_nav]: https://www.youtube.com/watch?v=mOqtXiUAny0
[vid_marker_loc]: https://www.youtube.com/watch?v=HF57L6ekrRg
[vid_drone_gymkhana]: https://www.youtube.com/watch?v=uNVWs_-JfV8
[vid_montecarlo_laser]: https://www.youtube.com/watch?v=mkEZ-ffX6cA
[vid_3d_reconstr]: https://www.youtube.com/watch?v=nJeppI5i5H0
[vid_dynamic_window]: https://www.youtube.com/watch?v=0fsE49EijDc
[vid_visual_odometry]: https://www.youtube.com/watch?v=B95ZKyl_bIk
[doc_basic_vacuum_cleaner]: https://jderobot.github.io/RoboticsAcademy/exercises/MobileRobots/vacuum_cleaner
[doc_follow_line]: https://jderobot.github.io/RoboticsAcademy/exercises/AutonomousCars/follow_line
[doc_obstacle_avoidance]: https://jderobot.github.io/RoboticsAcademy/exercises/AutonomousCars/obstacle_avoidance
[doc_global_navigation]: https://jderobot.github.io/RoboticsAcademy/exercises/AutonomousCars/global_navigation
[doc_laser_grid_map]: https://jderobot.github.io/RoboticsAcademy/exercises/MobileRobots/laser_mapping
[doc_mntcrl_laser_loc]: https://jderobot.github.io/RoboticsAcademy/exercises/MobileRobots/montecarlo_laser_loc
[doc_mntcrl_visual_loc]: https://jderobot.github.io/RoboticsAcademy/exercises/ComputerVision/montecarlo_visual_loc
[doc_marker_visual_loc]: https://jderobot.github.io/RoboticsAcademy/exercises/ComputerVision/marker_visual_loc
[doc_localized_vacuum]: https://jderobot.github.io/RoboticsAcademy/exercises/MobileRobots/vacuum_cleaner_loc
[doc_autoparking]: https://jderobot.github.io/RoboticsAcademy/exercises/AutonomousCars/autoparking
[doc_amazon_warehouse]: https://jderobot.github.io/RoboticsAcademy/exercises/MobileRobots/amazon_warehouse
[doc_follow_person]: https://jderobot.github.io/RoboticsAcademy/exercises/MobileRobots/follow_person
[doc_drone_follow_road]: https://jderobot.github.io/RoboticsAcademy/exercises/Drones/follow_road
[doc_drone_rescue_people]: https://jderobot.github.io/RoboticsAcademy/exercises/Drones/rescue_people
[doc_drone_gymkhana]: https://jderobot.github.io/RoboticsAcademy/exercises/Drones/drone_gymkhana
[doc_drone_inspection]: https://jderobot.github.io/RoboticsAcademy/exercises/Drones/power_tower_inspection
[doc_3d_reconstruction]: https://jderobot.github.io/RoboticsAcademy/exercises/ComputerVision/3d_reconstruction
[doc_dl_e2e_visual_control]: https://jderobot.github.io/RoboticsAcademy/exercises/AutonomousCars/end_to_end_visual_control
[doc_basic_comp_vision]: https://jderobot.github.io/RoboticsAcademy/exercises/ComputerVision/basic_computer_vision
[doc_dl_classification]: https://jderobot.github.io/RoboticsAcademy/exercises/ComputerVision/image_classification
[doc_visual_obj_detection]: https://jderobot.github.io/RoboticsAcademy/exercises/ComputerVision/object_detection
[doc_pick_and_place]: https://jderobot.github.io/RoboticsAcademy/exercises/IndustrialRobots/pick_place
[doc_machine_vision_indus]: https://jderobot.github.io/RoboticsAcademy/exercises/IndustrialRobots/machine_vision
[doc_car_junction]: https://jderobot.github.io/RoboticsAcademy/exercises/AutonomousCars/car_junction
[doc_palletizing]: https://jderobot.github.io/RoboticsAcademy/exercises/IndustrialRobots/palletizing
[doc_labyrinth_escape]: https://jderobot.github.io/RoboticsAcademy/exercises/Drones/labyrinth_escape
[doc_position_control]: https://jderobot.github.io/RoboticsAcademy/exercises/Drones/position_control
[doc_follow_turtlebot]: https://jderobot.github.io/RoboticsAcademy/exercises/Drones/follow_turtlebot
[doc_package_delivery]: https://jderobot.github.io/RoboticsAcademy/exercises/Drones/package_delivery
[doc_drone_hangar]: https://jderobot.github.io/RoboticsAcademy/exercises/Drones/drone_hangar
[doc_visual_lander]: https://jderobot.github.io/RoboticsAcademy/exercises/Drones/visual_lander
[doc_drone_cat_mouse]: https://jderobot.github.io/RoboticsAcademy/exercises/Drones/drone_cat_mouse
[doc_dynamic_window]: https://jderobot.github.io/RoboticsAcademy/exercises/AutonomousCars/dynamic_window_approach
[doc_visual_odom]: https://jderobot.github.io/RoboticsAcademy/exercises/ComputerVision/visual_odom
[doc_visibility_graph]: https://jderobot.github.io/RoboticsAcademy/exercises/MobileRobots/visibility_graph
[doc_rrt]: https://jderobot.github.io/RoboticsAcademy/exercises/MobileRobots/rrt
[doc_line_mapper]: https://jderobot.github.io/RoboticsAcademy/exercises/MobileRobots/line_mapper_pr
[doc_mobile_manipulation]: https://jderobot.github.io/RoboticsAcademy/exercises/IndustrialRobots/mobile_manipulation
[doc_tomatoes_harvesting]: https://jderobot.github.io/RoboticsAcademy/exercises/IndustrialRobots/tomatoes_harvesting
[doc_f1_pursuit]: https://jderobot.github.io/RoboticsAcademy/exercises/AutonomousCars/f1_pursuit
[vid_labyrinth_escape]: https://www.youtube.com/watch?v=JR5OH_XHw7U
[vid_position_control]: https://www.youtube.com/watch?v=L1suayB3vVA
[vid_follow_turtlebot]: https://www.youtube.com/watch?v=uehDVlBzpmU
[vid_package_delivery]: https://www.youtube.com/watch?v=aWkTDp2UobM
[vid_drone_hangar]: https://www.youtube.com/watch?v=c9y89vZVkjg
[vid_visual_lander]: https://www.youtube.com/watch?v=i0PGusLHXQM
[vid_drone_cat_mouse]: https://www.youtube.com/watch?v=Jj9ORzrbMdQ
[vid_visibility_graph]: https://www.youtube.com/watch?v=40PUcMTKfw4
[vid_rrt]: https://www.youtube.com/watch?v=ZDO0mNhJ99c
[vid_line_mapper]: https://www.youtube.com/watch?v=He2zlLsXcKs
[vid_montecarlo_visual]: https://www.youtube.com/watch?v=n-Fk4VCfvL8
[vid_drone_follow_road]: https://www.youtube.com/watch?v=MKA5FcO0Jy8
[vid_drone_rescue_people]: https://www.youtube.com/watch?v=pwtvTTDCi2I
[vid_palletizing]: https://www.youtube.com/watch?v=R9nKdS6MKUo
[vid_car_junction]: https://www.youtube.com/watch?v=VBmhHapRpw4
[vid_sausage]: https://www.youtube.com/watch?v=582AF_l46-A
[doc_hri_sound]: https://jderobot.github.io/RoboticsAcademy/exercises/HRI/hri_sound
[vid_hri_sound]: https://www.youtube.com/watch?v=utNTaveaVEs
[vid_tomatoes]: https://www.youtube.com/watch?v=kxeUywzc0tk
