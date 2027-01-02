/** @file drone.cpp  The words of a program, and what can go wrong. No port here. */
#include "acwing/drone.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <thread>

namespace acwing {
using Clock = std::chrono::steady_clock;
using Seconds = std::chrono::duration<double>;

namespace {
volatile std::sig_atomic_t s_stop;
extern "C" void on_signal(int) { s_stop = 1; }

/** SIGINT and SIGTERM for the life of this object */
class Signals {
public:
    Signals()
    {
        struct sigaction a = {};
        a.sa_handler = on_signal;
        s_stop = 0;
        sigaction(SIGINT, &a, &before_[0]);
        sigaction(SIGTERM, &a, &before_[1]);
    }
    ~Signals() { sigaction(SIGINT, &before_[0], nullptr); sigaction(SIGTERM, &before_[1], nullptr); }

private:
    struct sigaction before_[2];
};

constexpr double SAME_HEIGHT = 0.12;                /* m: closer than this it is already at the height of a take-off */

std::string why_ended(int r)                        /* PV2_GUIDED_* */
{
    switch (r) {
    case 1:  return "the program was stopped";
    case 2:  return "the pilot took the drone back";
    case 4:  return "the drone lost its position";
    case 5:  return "the drone does not get closer to the goal: an obstacle, or too much wind";
    default: return "another command or a safety rule of the drone";
    }
}
std::string why_refused(int r)                      /* PV2_R_* */
{
    switch (r) {
    case 5:  return "the battery is low";
    case 7:  return "the radio has control";
    case 14: return "outside the circle that the pilot allowed, too low or too high";
    case 16: return "a sensor does not measure";
    case 18: return "the drone takes no orders through the cable";
    case 19: return "a program cannot ask for this";
    case 28: return "a firmware update is running";
    default: return "reason " + std::to_string(r);
    }
}
void within(const char *name, double v, double low, double high)
{
    if (!(v >= low && v <= high)) throw std::invalid_argument(std::string(name) + ": " + std::to_string(v) + " is not possible");
}
}  // namespace

NotAllowed::NotAllowed() : DroneError("the pilot has not allowed the program: call wait_for_pilot() first") {}
Refused::Refused(int r, const std::string &m) : DroneError("order refused: " + (m.empty() ? why_refused(r) : m), r) {}
Ended::Ended(int r) : DroneError("the program is over: " + why_ended(r), r) {}

void check_interrupt()
{
    if (!s_stop) return;
    s_stop = 0;
    throw Interrupted();
}

void Order::check() const
{
    within("forward", forward, -100, 100);
    within("left", left, -100, 100);
    within("up", up, -100, 100);
    within("turn", turn, -720, 720);
    within("speed", speed, 0.1, 10);
}

void Velocity::check() const
{
    within("forward", forward, -10, 10);
    within("left", left, -10, 10);
    within("up", up, -10, 10);
    within("turn", turn, -360, 360);
}

void State::need_permission() const
{
    if (allowed) return;
    if (ended) throw Ended(ended);
    throw NotAllowed();
}

Drone::~Drone()
{
    if (!link_) return;
    try { link_->hold(); } catch (const std::exception &) { }        /* no link: the drone hovers by itself */
}

void Drone::wait_for_pilot(double timeout)
{
    const auto start = Clock::now();
    for (bool told = false; !link_->state().allowed; std::this_thread::sleep_for(Seconds(0.05))) {
        if (timeout > 0 && Seconds(Clock::now() - start).count() > timeout) throw NotAllowed();
        if (!told) { std::puts("Waiting for the pilot: arm, take off, allow the program."); std::fflush(stdout); }
        told = true;
    }
}

void Drone::move(double forward, double left, double up, double turn)
{
    const Order o{forward, left, up, turn, speed};
    o.check();
    link_->fly(o);
}

void Drone::velocity(double forward, double left, double up, double turn)
{
    const Velocity v{forward, left, up, turn};
    v.check();
    link_->velocity(v);
}

void Drone::takeoff(double height_m)
{
    const double d = height_m - height();
    if (!(std::fabs(d) <= SAME_HEIGHT)) up(d);
}

void Drone::hover(double seconds)
{
    link_->state().need_permission();
    const auto end = Clock::now() + Seconds(seconds);
    for (Seconds left = end - Clock::now(); left.count() > 0; left = end - Clock::now()) {
        const State s = link_->state();
        if (!s.allowed) throw Ended(s.ended);
        std::this_thread::sleep_for(std::min(left, Seconds(0.05)));
    }
}

int run(const std::function<void(Drone &)> &program, std::unique_ptr<Link> link)
{
    const Signals handler;
    try {
        Drone drone(link ? std::move(link) : open_serial());
        program(drone);
        return 0;
    } catch (const Interrupted &) {
        return 130;
    } catch (const std::exception &e) {
        std::fprintf(stderr, "%s\n", e.what());
        return 1;
    }
}
}  // namespace acwing
