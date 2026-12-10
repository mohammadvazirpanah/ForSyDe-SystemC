# SY ROS wrapper: omni-robot example

ForSyDe-SystemC SY model of a three-wheel omni robot, co-simulated with
ROS/Gazebo through `SY::roswrap` (`src/forsyde/ros_sy_wrapper.hpp`).

Paper: M. Vazirpanah, S.-H. Attarzadeh-Niaki, A. Salimi-Badr,
"ROS-Based Co-Simulation for Formal Cyber-Physical Robotic System Design",
CSICC 2022, https://doi.org/10.1109/CSICC55295.2022.9780500

The wrapper subscribes to `/robot/joint_states` and the sonar topics and
publishes `std_msgs/Float64` wheel-velocity commands (see `top.hpp`).

Build (ROS Noetic, SystemC 2.3.3):

    mkdir -p gen
    make SYSTEMC=/path/to/systemc
    ./main.x

The Gazebo omni robot is on the `omni-robot` branch of
https://github.com/mohammadvazirpanah/forsyde-ros-gazebo-worlds
