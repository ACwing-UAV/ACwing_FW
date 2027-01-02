/**
 * @file  serial.cpp
 * @brief One order at a time on the serial port, until the drone says how it ended. The same conversation as acwing/link.py, with the frames
 *        of the firmware itself (proto_v2.h).
 *
 * Lost messages: an order is sent again with its number; the drone does not fly a number twice, and says again that it is done.
 */
#include "acwing/drone.hpp"
#include "proto_v2.h"
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <netdb.h>
#include <mutex>
#include <poll.h>
#include <random>
#include <sys/socket.h>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace acwing {
namespace {
using Clock = std::chrono::steady_clock;
using Bytes = std::vector<uint8_t>;
constexpr std::chrono::milliseconds SILENCE{3000}, ANSWER{500};
constexpr int OTHER = PV2_GUIDED_OTHER;

uint16_t crc16(const uint8_t *p, size_t n)                           /* CRC-16/CCITT-FALSE, as tlm_crc16() */
{
    uint16_t c = 0xFFFF;
    while (n--) {
        c = static_cast<uint16_t>(c ^ (*p++ << 8));
        for (int i = 0; i < 8; ++i) c = static_cast<uint16_t>(c & 0x8000 ? (c << 1) ^ 0x1021 : c << 1);
    }
    return c;
}
void put16(Bytes &b, long v) { b.push_back(static_cast<uint8_t>(v & 0xFF)); b.push_back(static_cast<uint8_t>((v >> 8) & 0xFF)); }
Bytes move_args(uint8_t id, const Order &o)
{
    Bytes b{id};
    for (double m : {o.forward, o.left, o.up}) put16(b, std::lround(m * 100));
    put16(b, std::lround(o.turn * 10));
    put16(b, std::lround(o.speed * 100));
    return b;
}
Bytes velocity_args(const Velocity &v)
{
    Bytes b;
    for (double m : {v.forward, v.left, v.up}) put16(b, std::lround(m * 100));
    put16(b, std::lround(v.turn * 10));
    return b;
}
template <typename T> bool read_as(T &t, const uint8_t *p, size_t n)
{
    if (n < sizeof t) return false;
    std::memcpy(&t, p, sizeof t);
    return true;
}

/** "127.0.0.1:5770"; -1 = nobody there */
int connect_to(const std::string &where)
{
    const size_t colon = where.rfind(':');
    addrinfo want{}, *found = nullptr;
    want.ai_socktype = SOCK_STREAM;
    if (colon == std::string::npos || getaddrinfo(where.substr(0, colon).c_str(), where.c_str() + colon + 1, &want, &found) != 0) { errno = EINVAL; return -1; }
    const int s = ::socket(found->ai_family, SOCK_STREAM | SOCK_CLOEXEC, 0);
    const bool ok = s >= 0 && ::connect(s, found->ai_addr, found->ai_addrlen) == 0;
    const int why = errno;
    freeaddrinfo(found);
    if (!ok && s >= 0) ::close(s);
    errno = why;
    return ok ? s : -1;
}

/** a serial port, or "tcp:" and the address of the simulator: bytes in and out */
class Port {
public:
    explicit Port(const std::string &path) : tcp_(path.rfind("tcp:", 0) == 0), fd_(tcp_ ? connect_to(path.substr(4)) : ::open(path.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC))
    {
        if (fd_ < 0) throw LinkLost(path + ": " + std::strerror(errno) + ". Is the simulator running?");
        if (tcp_) return;
        termios t{};
        if (tcgetattr(fd_, &t) == 0) { cfmakeraw(&t); cfsetspeed(&t, B921600); tcsetattr(fd_, TCSANOW, &t); }
        tcflush(fd_, TCIFLUSH);
    }
    ~Port() { ::close(fd_); }
    Port(const Port &) = delete;
    Port &operator=(const Port &) = delete;
    /** false: the port is gone */
    bool read(Bytes &to)
    {
        pollfd p{fd_, POLLIN, 0};
        if (::poll(&p, 1, 50) <= 0) return true;
        uint8_t b[512];
        const ssize_t n = ::read(fd_, b, sizeof b);
        if (n <= 0) return n < 0 && (errno == EINTR || errno == EAGAIN);
        to.insert(to.end(), b, b + n);
        return true;
    }
    bool write(const Bytes &b) 
    {
        const ssize_t n = tcp_ ? ::send(fd_, b.data(), b.size(), MSG_NOSIGNAL) : ::write(fd_, b.data(), b.size());
        return n == static_cast<ssize_t>(b.size());
    }

private:
    bool tcp_;
    int  fd_;
};

class SerialLink : public Link {
public:
    explicit SerialLink(const std::string &path) : port_(path), id_(static_cast<uint8_t>(std::random_device{}() % 255 + 1)), reader_([this] { listen(); }) {}
    ~SerialLink() override { stop_ = true; reader_.join(); }

    State state() override { Lock k(m_); return now(k); }

    void fly(const Order &o) override
    {
        const std::unique_lock<std::mutex> one(flying_, std::try_to_lock);
        if (!one) throw Refused(0, "another order is flying");
        state().need_permission();
        if (!known_) fly_one(Order{});      /* the number could be the last one of a program before this: then nothing would move */
        known_ = true;
        fly_one(o);
    }

    void velocity(const Velocity &v) override
    {
        const std::unique_lock<std::mutex> one(flying_, std::try_to_lock);
        if (!one) throw Refused(0, "another order is flying");
        Lock k(m_);
        now(k).need_permission();
        refusal(ask(k, PV2_OP_VELOCITY, velocity_args(v), std::chrono::milliseconds(200)));
    }

    void land() override
    {
        Lock k(m_);
        now(k).need_permission();
        for (auto again = Clock::now();;) {
            const State s = now(k);
            if (!s.in_air) return;
            if (!s.landing && !guided()) throw Ended(OTHER);                     /* somebody stopped the landing */
            if (!s.landing && Clock::now() >= again) { ask(k, PV2_OP_LAND); again = Clock::now() + std::chrono::seconds(1); }
            news_.wait_for(k, std::chrono::milliseconds(100));
        }
    }

    void hold() override
    {
        Lock k(m_);
        for (int i = 0; i < 5 && guided() && !ended_ && !broken_; ++i) {
            ask(k, PV2_OP_HOLD);
            news_.wait_for(k, ANSWER, [this] { return ended_ != 0; });
        }
    }

private:
    using Lock = std::unique_lock<std::mutex>;

    /* ---- orders ---- */
    void fly_one(const Order &o)
    {
        Lock k(m_);
        id_ = static_cast<uint8_t>(id_ % 255 + 1);
        done_ = 0;
        auto again = Clock::now(), lost = Clock::time_point::max();
        for (; done_ != id_; news_.wait_for(k, std::chrono::milliseconds(50))) {
            const State s = now(k);
            const auto t = Clock::now();
            if (!s.allowed) {                                                    /* the event says why; it may come a moment later */
                lost = std::min(lost, t);
                if (s.ended || t - lost > ANSWER) throw Ended(s.ended);
            } else if (t >= again) {
                const int r = ask(k, PV2_OP_MOVE, move_args(id_, o));
                refusal(r);
                again = Clock::now() + std::chrono::milliseconds(r == PV2_ACK_OK ? 2000 : 300);
                if (done_ == id_) return;
            }
        }
    }
    /** BUSY, no answer and "not allowed" are not errors here: the order is asked again, or the state says why */
    void refusal(int r) const
    {
        if (r > PV2_ACK_OK && r != PV2_ACK_BUSY && (reason_ || r > PV2_ACK_BUSY)) throw Refused(reason_, reason_ ? "" : "the firmware does not know it");
    }
    /** the answer, or -1 */
    int ask(Lock &k, uint8_t op, const Bytes &args = {}, std::chrono::milliseconds wait = ANSWER)
    {
        seq_ = static_cast<uint8_t>(seq_ % 255 + 1);
        result_ = -1;
        Bytes f{0xA5, 0x5A, PV2_FT_CMD, static_cast<uint8_t>(2 + args.size()), op, seq_};
        f.insert(f.end(), args.begin(), args.end());
        put16(f, crc16(f.data() + 2, f.size() - 2));
        if (!port_.write(f)) broken_ = true;
        news_.wait_for(k, wait, [this] { return result_ >= 0 || broken_; });
        return result_;
    }

    /* ---- what arrives ---- */
    bool guided() const { return flight_.arm == 1 && flight_.autom == PV2_AUTO_GUIDED; }
    State now(Lock &k)
    {
        check_interrupt();
        const auto known = [this] { return heard_ && battery_ >= 0; };          /* the battery too: a program may decide on it at once */
        if (!known()) news_.wait_for(k, SILENCE, [&] { return known() || broken_; });
        if (broken_) throw LinkLost("the drone is not connected any more");
        if (!known() || Clock::now() - when_ > SILENCE) throw LinkLost("the drone says nothing");
        State s;
        s.armed = flight_.arm == 1;
        s.in_air = s.armed && (flight_.flags & PV2_FF_IN_AIR);
        s.allowed = guided() && !ended_;
        s.landing = flight_.autom == PV2_AUTO_LAND || flight_.autom == PV2_AUTO_FAILSAFE;
        s.height = flight_.alt_rel_cm / 100.0;
        s.battery = battery_;
        s.ended = ended_;
        return s;
    }
    void listen()
    {
        Bytes in;
        while (!stop_ && !broken_) {
            const bool alive = port_.read(in);
            const Lock k(m_);
            size_t i = 0;
            while (i + 6 <= in.size()) {
                if (in[i] != 0xA5 || in[i + 1] != 0x5A) { ++i; continue; }
                const size_t n = in[i + 3];
                if (i + 6 + n > in.size()) break;
                const uint8_t *p = in.data() + i + 4;
                if (crc16(p - 2, n + 2) != pv2_rd_u16(p + n)) { ++i; continue; }
                take(in[i + 2], p, n);
                i += 6 + n;
            }
            in.erase(in.begin(), in.begin() + static_cast<std::ptrdiff_t>(i));
            if (!alive) broken_ = true;
            news_.notify_all();
        }
    }
    void take(uint8_t type, const uint8_t *p, size_t n)
    {
        pv2_power_t w;
        pv2_event_hdr_t e;
        pv2_ack_t a;
        if (type == PV2_FT_FLIGHT) {
            const bool before = guided();
            if (!read_as(flight_, p, n)) return;
            if (guided() && !before) ended_ = 0;
            heard_ = true;
            when_ = Clock::now();
        } else if (type == PV2_FT_POWER && read_as(w, p, n)) {
            battery_ = w.pct;
        } else if (type == PV2_FT_EVENT && read_as(e, p, n)) {
            if (e.code == PV2_E_GUIDED_DONE) done_ = e.arg;
            if (e.code == PV2_E_GUIDED_ENDED) ended_ = e.arg >> 8;
        } else if (type == PV2_FT_ACK && read_as(a, p, n) && a.seq == seq_) {
            result_ = a.result;
            reason_ = a.reason;
        }
    }

    Port                    port_;
    std::mutex              m_, flying_;
    std::condition_variable news_;
    pv2_flight_t            flight_{};
    Clock::time_point       when_{};
    bool                    heard_ = false, known_ = false;
    std::atomic<bool>       broken_{false}, stop_{false};
    int                     battery_ = -1, ended_ = 0, done_ = 0, result_ = -1, reason_ = 0;
    uint8_t                 seq_ = 0, id_;
    std::thread             reader_;                                             /* last: it uses everything above */
};
}  // namespace

std::unique_ptr<Link> open_serial(const std::string &port)
{
    const char *const set = std::getenv("ACWING_PORT");
    return std::make_unique<SerialLink>(!port.empty() ? port : set ? set : "tcp:127.0.0.1:5770");
}
}  // namespace acwing
