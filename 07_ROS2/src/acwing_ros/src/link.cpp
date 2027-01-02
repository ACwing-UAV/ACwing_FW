/** @file link.cpp  The way to the drone through the topics, the actions and the service of acwing_bridge. */
#include "acwing_ros/link.hpp"
#include <acwing_msgs/action/land.hpp>
#include <acwing_msgs/action/move.hpp>
#include <acwing_msgs/msg/event.hpp>
#include <acwing_msgs/msg/flight_state.hpp>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <thread>

namespace acwing_ros {
namespace {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Flight = acwing_msgs::msg::FlightState;
using Event = acwing_msgs::msg::Event;
using Battery = sensor_msgs::msg::BatteryState;
using Twist = geometry_msgs::msg::TwistStamped;
using Move = acwing_msgs::action::Move;
using Land = acwing_msgs::action::Land;
using Trigger = std_srvs::srv::Trigger;
constexpr auto SILENCE = 3s;
constexpr int GUIDED_ENDED = 63;

class RosLink : public acwing::Link {
public:
    explicit RosLink(rclcpp::Node::SharedPtr node) : node_(node ? node : std::make_shared<rclcpp::Node>("acwing_program"))
    {
        moves_ = rclcpp_action::create_client<Move>(node_, "move");
        lands_ = rclcpp_action::create_client<Land>(node_, "land");
        holds_ = node_->create_client<Trigger>("hold");
        speeds_ = node_->create_publisher<Twist>("cmd_vel", 1);
        subs_ = {node_->create_subscription<Flight>("flight_state", 10, [this](const Flight &m) { on_flight(m); }),
                 node_->create_subscription<Battery>("battery", 10, [this](const Battery &m) { const Lock k(m_); battery_ = m.percentage; news_.notify_all(); }),
                 node_->create_subscription<Event>("drone_events", 20, [this](const Event &m) { const Lock k(m_); if (m.code == GUIDED_ENDED) ended_ = m.arg >> 8; })};
        if (node) return;
        run_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
        run_->add_node(node_);
        thread_ = std::thread([this] {
            try { run_->spin(); } catch (const std::exception &) { }        /* ROS was shut down: the silence tells the program */
        });
    }
    ~RosLink() override
    {
        if (!run_) return;
        run_->cancel();
        thread_.join();
    }

    acwing::State state() override
    {
        acwing::check_interrupt();
        Lock k(m_);
        const auto known = [this] { return heard_ && battery_ >= 0; };          /* the battery too: a program may decide on it at once */
        if (!known()) news_.wait_for(k, 2 * SILENCE, known);                     /* ROS has to find the bridge */
        if (!known() || Clock::now() - when_ > SILENCE) throw acwing::LinkLost("the drone says nothing: is acwing_bridge running?");
        acwing::State s;
        s.armed = flight_.armed;
        s.in_air = flight_.armed && flight_.in_air;
        s.allowed = guided() && !ended_;
        s.landing = flight_.automatic == Flight::AUTO_LAND || flight_.automatic == Flight::AUTO_FAILSAFE;
        s.height = flight_.altitude;
        s.battery = static_cast<int>(std::lround(battery_ * 100));
        s.ended = ended_;
        return s;
    }
    void fly(const acwing::Order &o) override
    {
        Move::Goal g;
        g.forward = o.forward; g.left = o.left; g.up = o.up; g.turn = o.turn * M_PI / 180; g.speed = o.speed;
        act<Move>(*moves_, g);
    }
    void velocity(const acwing::Velocity &v) override
    {
        state().need_permission();
        Twist m;
        m.header.stamp = node_->now();
        m.header.frame_id = "base_link";
        m.twist.linear.x = v.forward; m.twist.linear.y = v.left; m.twist.linear.z = v.up; m.twist.angular.z = v.turn * M_PI / 180;
        speeds_->publish(m);
    }
    void land() override { act<Land>(*lands_, Land::Goal()); }
    void hold() override
    {
        { const Lock k(m_); if (!guided()) return; }
        if (!holds_->wait_for_service(1s)) return;
        wait(holds_->async_send_request(std::make_shared<Trigger::Request>()).future.share());
    }

private:
    using Lock = std::unique_lock<std::mutex>;
    bool guided() const { return flight_.armed && flight_.automatic == Flight::AUTO_GUIDED; }
    void on_flight(const Flight &m)
    {
        const Lock k(m_);
        const bool before = guided();
        flight_ = m;
        if (guided() && !before) ended_ = 0;
        heard_ = true;
        when_ = Clock::now();
        news_.notify_all();
    }
    /** the thread that spins the node is another one. A bridge that is no more gives no answer */
    template <typename Future> auto wait(Future f) -> decltype(f.get())
    {
        while (f.wait_for(100ms) != std::future_status::ready) (void)state();
        return f.get();
    }
    template <typename Action> void act(rclcpp_action::Client<Action> &client, const typename Action::Goal &goal)
    {
        if (!client.wait_for_action_server(5s)) throw acwing::LinkLost("acwing_bridge takes no orders: it needs the parameter 'port'");
        const auto handle = wait(client.async_send_goal(goal));
        if (!handle) throw acwing::Refused(0, "the bridge does not take it");
        const auto r = wait(client.async_get_result(handle)).result;
        switch (r->outcome) {
        case Move::Result::DONE:        return;
        case Move::Result::REFUSED:     throw acwing::Refused(r->reason, r->reason ? "" : r->message);
        case Move::Result::NOT_ALLOWED: throw acwing::NotAllowed();
        case Move::Result::LINK_LOST:   throw acwing::LinkLost(r->message);
        default:                        throw acwing::Ended(r->reason);
        }
    }

    rclcpp::Node::SharedPtr node_;
    rclcpp_action::Client<Move>::SharedPtr moves_;
    rclcpp_action::Client<Land>::SharedPtr lands_;
    rclcpp::Client<Trigger>::SharedPtr holds_;
    rclcpp::Publisher<Twist>::SharedPtr speeds_;
    std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> run_;
    std::thread thread_;
    std::mutex m_;
    std::condition_variable news_;
    Flight flight_;
    Clock::time_point when_{};
    bool heard_ = false;
    int ended_ = 0;
    float battery_ = -1;
};
}  // namespace

std::unique_ptr<acwing::Link> open(rclcpp::Node::SharedPtr node) { return std::make_unique<RosLink>(std::move(node)); }
}  // namespace acwing_ros
