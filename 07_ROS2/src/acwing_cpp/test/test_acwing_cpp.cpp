/**
 * @file  test_acwing_cpp.cpp
 * @brief The C++ library on a pseudo terminal: a made-up drone that loses messages, refuses and is taken back by the pilot.
 *        The flights with the real firmware are in test_acwing_flight.py (02 - Tools/01 - Python).
 */
#include "acwing/drone.hpp"
#include <atomic>
#include <cstdio>
#include <cstring>
#include <functional>
#include <mutex>
#include <poll.h>
#include <pty.h>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <vector>

using Bytes = std::vector<uint8_t>;
static int s_fail;
#define CHECK(c) do { if (!(c)) { ++s_fail; std::printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)

static uint16_t crc16(const uint8_t *p, size_t n)
{
    uint16_t c = 0xFFFF;
    while (n--) { c ^= static_cast<uint16_t>(*p++ << 8); for (int i = 0; i < 8; ++i) c = static_cast<uint16_t>(c & 0x8000 ? (c << 1) ^ 0x1021 : c << 1); }
    return c;
}

/** move: what to do with the n-th MOVE (the first one only learns the number) */
enum What { FLY, DEAF, LOSE_THE_END, TOO_FAR, BUSY, TAKEN_BACK, SILENT };
class FakeDrone {
public:
    explicit FakeDrone(std::vector<What> moves, bool allowed = true) : moves_(std::move(moves)), autom_(allowed ? 9 : 4)
    {
        char name[128];
        if (openpty(&fd_, &slave_, name, nullptr, nullptr) != 0) std::abort();
        termios t{};
        tcgetattr(slave_, &t); cfmakeraw(&t); tcsetattr(slave_, TCSANOW, &t);
        port = name;
        run_ = std::thread([this] { live(); });
    }
    ~FakeDrone() { stop_ = true; run_.join(); close(fd_); close(slave_); }
    std::string port;
    std::atomic<int> asked{0}, holds{0};
    std::vector<Bytes> flown() { const std::lock_guard<std::mutex> k(m_); return flown_; }

private:
    void send(uint8_t type, const Bytes &p)
    {
        Bytes f{0xA5, 0x5A, type, static_cast<uint8_t>(p.size())};
        f.insert(f.end(), p.begin(), p.end());
        const uint16_t c = crc16(f.data() + 2, f.size() - 2);
        f.push_back(static_cast<uint8_t>(c & 0xFF)); f.push_back(static_cast<uint8_t>(c >> 8));
        if (write(fd_, f.data(), f.size()) < 0) std::abort();
    }
    void flight()
    {
        Bytes p(25, 0);
        p[0] = 1; p[1] = 3; p[2] = autom_; p[4] = air_ ? 1 : 2; p[9] = 100;
        if (!silent_) send(0x06, p);
    }
    void event(uint8_t code, uint8_t arg, uint8_t arg1 = 0) { send(0x0B, {0, code, 0, arg, arg1, 0, 0, 0}); }
    void command(const uint8_t *p, size_t n)
    {
        const auto answer = [&](uint8_t result, uint8_t reason = 0) { send(0x0E, {p[0], p[1], result, reason}); };
        if (p[0] == 0x17) { ++holds; answer(0); autom_ = 4; event(63, 0, 3); flight(); return; }
        if (p[0] == 0x15) { answer(0); event(63, 0, 3); autom_ = 2; flight(); usleep(100000); air_ = false; autom_ = 0; flight(); return; }
        if (p[0] == 0x28) { answer(0); const std::lock_guard<std::mutex> k(m_); flown_.emplace_back(p + 2, p + n); return; }
        const What w = moves_[std::min(static_cast<size_t>(asked++), moves_.size() - 1)];
        if (w == DEAF) return;
        if (w == TOO_FAR) { answer(1, 14); return; }
        if (w == BUSY) { answer(2); return; }
        answer(0);
        const Bytes m(p + 2, p + n);
        { const std::lock_guard<std::mutex> k(m_); if (flown_.empty() || flown_.back() != m) flown_.push_back(m); }
        if (w == FLY) event(62, p[2]);
        if (w == TAKEN_BACK) { event(63, p[2], 2); autom_ = 0; flight(); }
        if (w == SILENT) silent_ = true;
    }
    void live()
    {
        Bytes in;
        while (!stop_) {
            flight();
            if (!silent_) send(0x07, Bytes{0, 0, 0, 0, 0, 0, 4, 0, 0, 80, 0, 0, 0});
            pollfd q{fd_, POLLIN, 0};
            if (poll(&q, 1, 20) <= 0) continue;
            uint8_t b[256];
            const ssize_t n = read(fd_, b, sizeof b);
            if (n > 0) in.insert(in.end(), b, b + n);
            while (in.size() >= 6 && in.size() >= 6u + in[3]) {
                const size_t len = in[3];
                CHECK(in[2] == 0x20 && crc16(in.data() + 2, len + 2) == (in[4 + len] | in[5 + len] << 8));
                command(in.data() + 4, len);
                in.erase(in.begin(), in.begin() + static_cast<std::ptrdiff_t>(6 + len));
            }
        }
    }
    std::vector<What> moves_;
    std::mutex m_;
    std::vector<Bytes> flown_;
    std::atomic<uint8_t> autom_;
    bool air_ = true, silent_ = false;
    std::atomic<bool> stop_{false};
    int fd_ = -1, slave_ = -1;
    std::thread run_;
};

/** the reason of the error, -1 = none */
template <typename E> static int error(const std::function<void()> &f)
{
    try { f(); } catch (const E &e) { return e.reason; } catch (const std::exception &e) { std::printf("another error: %s\n", e.what()); return -2; }
    return -1;
}
static Bytes move(int f, int l, int u, int t, int v)
{
    Bytes b;
    for (int x : {f, l, u, t, v}) { b.push_back(static_cast<uint8_t>(x & 0xFF)); b.push_back(static_cast<uint8_t>((x >> 8) & 0xFF)); }
    return b;
}

static void words()
{
    FakeDrone d({FLY});
    {
        acwing::Drone drone(acwing::open_serial(d.port));
        drone.wait_for_pilot(1);
        drone.back(0.5);
        drone.turn_right(90);
        drone.speed = 0.8;
        drone.move(1, 2, 0.3, -720);
        drone.takeoff(1.05);                         /* it is there already */
        drone.takeoff(1.5);
        CHECK(drone.battery() == 80 && drone.height() == 1.0);
    }
    const std::vector<Bytes> want{move(0, 0, 0, 0, 50), move(-50, 0, 0, 0, 50), move(0, 0, 0, -900, 50), move(100, 200, 30, -7200, 80), move(0, 0, 50, 0, 80)};
    const std::vector<Bytes> got = d.flown();
    CHECK(got.size() == want.size());
    for (size_t i = 0; i < want.size() && i < got.size(); ++i) CHECK(Bytes(got[i].begin() + 1, got[i].end()) == want[i]);
    CHECK(d.holds == 1);                             /* no landing: it gives the drone back */
}
static void lost_messages()
{
    for (const std::vector<What> &w : {std::vector<What>{FLY, DEAF, DEAF, FLY}, {FLY, LOSE_THE_END, FLY}, {FLY, BUSY, BUSY, FLY}}) {
        FakeDrone d(w);
        acwing::Drone(acwing::open_serial(d.port)).forward(1);
        CHECK(d.flown().size() == 2 && d.asked == static_cast<int>(w.size()));
    }
}
static void speeds()
{
    FakeDrone d({FLY});
    acwing::Drone n(acwing::open_serial(d.port));
    n.velocity(0.5, -0.2, 0.1, 30);
    const std::vector<Bytes> got = d.flown();
    CHECK(got.size() == 1 && got[0] == (Bytes{50, 0, 0xEC, 0xFF, 10, 0, 0x2C, 1}));
    bool thrown = false; try { n.velocity(11); } catch (const std::invalid_argument &) { thrown = true; } CHECK(thrown);
    FakeDrone no({FLY}, false);
    acwing::Drone m(acwing::open_serial(no.port));
    CHECK(error<acwing::NotAllowed>([&] { m.velocity(1); }) == 0 && no.flown().empty());
}
static void errors()
{
    { FakeDrone d({FLY}, false); acwing::Drone n(acwing::open_serial(d.port)); CHECK(error<acwing::NotAllowed>([&] { n.forward(1); }) == 0); CHECK(error<acwing::NotAllowed>([&] { n.wait_for_pilot(0.1); }) == 0); }
    { FakeDrone d({FLY, TOO_FAR, FLY}); acwing::Drone n(acwing::open_serial(d.port)); CHECK(error<acwing::Refused>([&] { n.forward(9); }) == 14); n.forward(1); }
    { FakeDrone d({FLY, TAKEN_BACK}); acwing::Drone n(acwing::open_serial(d.port)); CHECK(error<acwing::Ended>([&] { n.forward(1); }) == 2); CHECK(error<acwing::Ended>([&] { n.hover(0.1); }) == 2); }
    { FakeDrone d({FLY, SILENT}); acwing::Drone n(acwing::open_serial(d.port)); CHECK(error<acwing::LinkLost>([&] { n.forward(1); }) == 0); }
    { FakeDrone d({FLY}); acwing::Drone n(acwing::open_serial(d.port)); n.land(); CHECK(!n.link().state().in_air && d.holds == 0); CHECK(error<acwing::Ended>([&] { n.up(1); }) == 3); }
    CHECK(error<acwing::LinkLost>([] { acwing::open_serial("/nowhere"); }) == 0);
    FakeDrone d({FLY});
    acwing::Drone n(acwing::open_serial(d.port));
    for (double wrong : {0.0 / 0.0, 101.0}) { bool thrown = false; try { n.forward(wrong); } catch (const std::invalid_argument &) { thrown = true; } CHECK(thrown); }
    CHECK(d.asked == 0);
}

int main()
{
    words();
    speeds();
    lost_messages();
    errors();
    std::printf("acwing_cpp: %d failed\n", s_fail);
    return s_fail != 0;
}
