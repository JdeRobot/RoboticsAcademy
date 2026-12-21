"""Build the starter code that the editor puts in a new project file."""


def select_template(template):
    """Return the source text for a template ID.

    The editor sends py-reactive, py-ros2, cpp-reactive or cpp-ros2.
    An unknown ID returns an empty string so the new file starts empty.
    """
    if template == "py-reactive":
        return python_reactive()
    elif template == "py-ros2":
        return python_ros()
    elif template == "cpp-reactive":
        return cpp_reactive()
    elif template == "cpp-ros2":
        return cpp_ros()
    return ""


def python_reactive():
    """Return a Python loop that calls Frequency.tick() on each pass."""
    return """import WebGUI
import HAL
import Frequency

# Enter sequential code!

while True:
    Frequency.tick()

    # Enter iterative code!
    """


def python_ros():
    """Return a Python node with ROS 2 startup, spin and shutdown code."""
    return """import rclpy
from rclpy.node import Node
import WebGUI

class MyNode(Node):
    def __init__(self):
        super().__init__('my_node')
        # Enter your code!

def main(args=None):
    # Initialize ROS2 (if not already initialized)
    if not rclpy.ok():
        rclpy.init(args=args)
    
    my_node = MyNode()
    
    try:
        rclpy.spin(my_node)
    except KeyboardInterrupt:
        my_node.get_logger().info("Shutting down...")
    finally:
        my_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
    """


def cpp_reactive():
    """Return a C++ exercise loop with a Frequency object to pace it."""
    return """#include "HAL.hpp"
#include "WebGUI.hpp"
#include "Frequency.hpp"

void exercise() {
    Frequency freq = Frequency();
    // Enter sequential code!

    while (true)
    {
        freq.tick();
        // Enter iterative code!


    }
}
    """


def cpp_ros():
    """Return a C++ ROS 2 node skeleton with a 100 ms control timer."""
    return """#ifndef USER_NODE
#define USER_NODE

#include "rclcpp/rclcpp.hpp"

class UserNode : public rclcpp::Node {
    // Your class

public:
    UserNode() : Node("user_node")
    {
        // Change to control the frequency
        timer_ = create_wall_timer(100ms, std::bind(&UserNode::control_cycle, this));

        // More subscribers and publishers
    };

    // More Code

    void control_cycle(){
        // Your function
    };

};



#endif

    """
