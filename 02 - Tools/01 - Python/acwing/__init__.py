"""Programs that fly the ACwing drone: the same words as the blocks of the app.

    from acwing import Drone

    drone = Drone()
    drone.wait_for_pilot()
    drone.takeoff(1)
    drone.forward(1)
    drone.land()

The pilot arms, takes off and allows the program; then the drone flies each order by itself and says when it is done
(ADR 0033, ADR 0034). Today this flies the simulated drone only.
"""
from .drone import Drone
from .orders import DroneError, Ended, LinkLost, NotAllowed, Order, Refused, State, Velocity

__all__ = ["Drone", "DroneError", "Ended", "LinkLost", "NotAllowed", "Order", "Refused", "State", "Velocity"]
