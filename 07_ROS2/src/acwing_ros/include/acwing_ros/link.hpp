/**
 * @file  link.hpp
 * @brief The programs of acwing/drone.hpp through ROS 2: the same words, with acwing_bridge in between.
 *
 *     int main(int argc, char **argv)
 *     {
 *         rclcpp::init(argc, argv);
 *         return acwing::run(program, acwing_ros::open());
 *     }
 */
#pragma once
#include "acwing/drone.hpp"
#include <rclcpp/node.hpp>

namespace acwing_ros {
/** node: the one of the program, which then spins it in another thread; without it this makes a node and a thread of its own.
 *  rclcpp::init() comes first */
std::unique_ptr<acwing::Link> open(rclcpp::Node::SharedPtr node = nullptr);
}  // namespace acwing_ros
