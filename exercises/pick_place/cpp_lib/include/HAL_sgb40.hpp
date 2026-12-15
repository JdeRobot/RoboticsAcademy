#ifndef INCLUDE_HAL_SGB40_HPP_
#define INCLUDE_HAL_SGB40_HPP_

#include <array>

// HAL for the UR5 with the side mounted SCHUNK SGB 40 gripper, poses are those of the grasp point between the fingers
// It starts the first time one of its functions is called
namespace sgb40
{

class HAL
{
public:
    // Prevent instantiation. HAL acts as a global static utility.
    HAL() = delete;

    // Absolute joint movement. joints[6] in degrees, speed in [0,1], wait_time in seconds.
    static void MoveAbsJ(const std::array<double, 6>& joints, double speed, double wait_time);

    // Relative single-joint movement. joint_number in [1,6], relative_angle in degrees.
    static void MoveSingleJ(int joint_number, double relative_angle, double speed, double wait_time);

    // Absolute linear (Cartesian) move. xyz in metres, ypr in degrees.
    static void MoveLinear(const std::array<double, 3>& xyz, const std::array<double, 3>& ypr, double speed, double wait_time);

    // Absolute point-to-point (Cartesian) move. xyz in metres, ypr in degrees.
    static void MoveJoint(const std::array<double, 3>& xyz, const std::array<double, 3>& ypr, double speed, double wait_time);

    // Relative linear Cartesian increment. xyz in metres.
    static void MoveRelLinear(const std::array<double, 3>& xyz, double speed, double wait_time);

    // Relative TCP reorientation. ypr in degrees.
    static void MoveRelReor(const std::array<double, 3>& ypr, double speed, double wait_time);

    // TCP pose in the same frame and angle order MoveLinear takes. Position in metres, orientation in degrees.
    static std::array<double, 3> get_TCP_position();
    static std::array<double, 3> get_TCP_orientation();

    // Current joint angles in degrees, in the order MoveAbsJ takes them.
    static std::array<double, 6> get_Joint_states();

    // Pneumatic gripper, relative_closure above 5 closes it and up to 5 opens it.
    static void GripperSet(double relative_closure, double wait_time);
};

}  // namespace sgb40

using HAL = sgb40::HAL;

#endif
