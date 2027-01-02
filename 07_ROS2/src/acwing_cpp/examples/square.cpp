/** @file square.cpp  A square of 1 m, then the landing. Here the pilot must allow at least 2 m. */
#include "acwing/drone.hpp"

int main()
{
    return acwing::run([](acwing::Drone &drone) {
        drone.wait_for_pilot();
        drone.takeoff(1.5);
        drone.speed = 0.8;
        for (int side = 0; side < 4; ++side) {
            drone.forward(1);
            drone.turn_left(90);
        }
        drone.land();
    });
}
