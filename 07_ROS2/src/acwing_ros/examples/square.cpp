/** @file square.cpp  A square of 1 m, then the landing. Here the pilot must allow at least 2 m. */
#include "acwing_ros/link.hpp"
#include <rclcpp/utilities.hpp>

static void square(acwing::Drone &drone)
{
    drone.wait_for_pilot();
    drone.takeoff(1.5);
    drone.speed = 0.8;
    for (int side = 0; side < 4; ++side) {
        drone.forward(1);
        drone.turn_left(90);
    }
    drone.land();
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    const int result = acwing::run(square, acwing_ros::open());
    rclcpp::shutdown();
    return result;
}
