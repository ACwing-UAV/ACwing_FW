/**
 * @file  drone.hpp
 * @brief Programs that fly the ACwing drone: the same words as the blocks of the app and as the Python library. No ROS here.
 *
 *     int main()
 *     {
 *         return acwing::run([](acwing::Drone &drone) {
 *             drone.wait_for_pilot();
 *             drone.takeoff(1);
 *             drone.forward(1);
 *             drone.land();
 *         });
 *     }
 *
 * The pilot arms, takes off and allows the program; then the drone flies each order by itself and says when it is done (ADR 0033,
 * ADR 0034). Today this flies the simulated drone only.
 */
#pragma once
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>

namespace acwing {

/** every reason why a program cannot go on. reason: number of the drone, 0 = none */
struct DroneError : std::runtime_error {
    explicit DroneError(const std::string &what, int why = 0) : std::runtime_error(what), reason(why) {}
    int reason;
};
/** the pilot has not allowed the program */
struct NotAllowed : DroneError { NotAllowed(); };
/** the drone does not fly this order. It hovers, and the next one can be different */
struct Refused : DroneError { explicit Refused(int reason, const std::string &message = ""); };
/** the program is over, the drone is not. Only the pilot can allow it again */
struct Ended : DroneError { explicit Ended(int reason); };
/** nothing arrives from the drone. It ends the order that it has, then hovers */
struct LinkLost : DroneError { using DroneError::DroneError; };

/** Ctrl+C, in a program started by run(). Not a DroneError: a program that goes on after an error does not go on after this */
struct Interrupted : std::runtime_error { Interrupted() : std::runtime_error("stopped") {} };
/** for a Link: to be called while it waits. Throws Interrupted once for each Ctrl+C */
void check_interrupt();

/** one move from the goal of the move before. Metres, degrees to the left, m/s */
struct Order {
    double forward = 0, left = 0, up = 0, turn = 0, speed = 0.5;
    /** std::invalid_argument for a number that no drone can fly */
    void check() const;
};

/** a speed, for half a second. m/s, degrees per second to the left */
struct Velocity {
    double forward = 0, left = 0, up = 0, turn = 0;
    void check() const;
};

struct State {
    bool   armed = false, in_air = false;
    bool   allowed = false;      ///< the pilot lets the program fly
    bool   landing = false;      ///< by an order or by a safety rule
    double height = 0;           ///< m above the take-off point
    int    battery = 0;          ///< %
    int    ended = 0;            ///< why the last program ended, 0 = it did not
    void need_permission() const;
};

/** a way to the drone: the serial port below, or the topics and actions of ROS 2 (acwing_ros) */
class Link {
public:
    virtual ~Link() = default;
    virtual State state() = 0;
    virtual void  fly(const Order &order) = 0;      ///< returns at the goal, at rest
    virtual void  velocity(const Velocity &v) = 0;  ///< returns at once
    virtual void  land() = 0;                       ///< returns on the floor
    virtual void  hold() = 0;                       ///< ends the program: the drone hovers and waits for the pilot
};
/** port: a serial port or "tcp:127.0.0.1:5770". Empty = the variable ACWING_PORT, or the simulator, which is that one */
std::unique_ptr<Link> open_serial(const std::string &port = "");

class Drone {
public:
    explicit Drone(std::unique_ptr<Link> link = open_serial()) : link_(std::move(link)) {}
    /** without a landing the drone hovers and waits for the pilot */
    ~Drone();
    Drone(Drone &&) = default;

    /** until the pilot has armed, taken off and allowed the program. timeout: s, then NotAllowed; 0 = for ever */
    void wait_for_pilot(double timeout = 0);

    /* each one returns when it is done */
    void move(double forward, double left = 0, double up = 0, double turn = 0);
    void takeoff(double height = 1);                /**< to this height. The pilot has taken off already */
    void land() { link_->land(); }
    void forward(double m)          { move(m); }
    void back(double m)             { move(-m); }
    void left(double m)             { move(0, m); }
    void right(double m)            { move(0, -m); }
    void up(double m)               { move(0, 0, m); }
    void down(double m)             { move(0, 0, -m); }
    void turn_left(double degrees)  { move(0, 0, 0, degrees); }
    void turn_right(double degrees) { move(0, 0, 0, -degrees); }
    void hover(double seconds);
    /** A speed: returns at once. Call it again within half a second, or the drone stops. For programs that look and correct; to go
     *  somewhere, move() is more precise */
    void velocity(double forward, double left = 0, double up = 0, double turn = 0);

    double height()  { return link_->state().height; }
    int    battery() { return link_->state().battery; }
    Link  &link()    { return *link_; }

    double speed = 0.5;                             ///< m/s, of the moves that follow

private:
    std::unique_ptr<Link> link_;
};

/** Flies a program and tells why it stopped: 0 = it came to its end, 130 = Ctrl+C, 1 = an error. In every case the pilot gets the drone
 *  back: an exception that nobody catches, or a Ctrl+C that ends the process, would leave it in the hands of a program that is no more.
 *  With ROS 2: after rclcpp::init(), whose answer to Ctrl+C it replaces. */
int run(const std::function<void(Drone &)> &program, std::unique_ptr<Link> link = nullptr);

}  // namespace acwing
