#include "aeb.hpp"
#include "brake_mpc.hpp"

#include <sys/neutrino.h>
#include <sys/slog2.h>
#include <sys/wait.h>
#include <unistd.h>
#include <signal.h>
#include <cerrno>
#include <array>
#include <chrono>
#include <cstdio>
#include <iomanip>
#include <iostream>
#include <string>
#include <sstream>
#include <cmath>
#include <thread>
#include <vector>

namespace {
using namespace safedrive;
using Clock = std::chrono::steady_clock;
using Ms = std::chrono::milliseconds;
using Ns = std::chrono::nanoseconds;
constexpr int cycles = 60;

struct Timing {
    long long release_ns;
    long long wake_ns;
    long long ipc_ns;
    long long decision_ns;
    long long command_ns;
    bool timeout;
};

void report_timing(const std::array<Timing, cycles>& rows, int skipped, bool details) {
    const auto budget_ns = Ns(Ms(step_ms)).count();
    int misses = 0;
    int timeouts = 0;
    long long max_response = 0;
    long long max_decision = 0;
    long long max_period_error = 0;
    long long max_ipc = 0;
    if (details)
        std::cout << "cycle,release_ns,wake_ns,ipc_ns,decision_ns,command_ns,timeout,deadline_miss\n";
    for (int i = 0; i < cycles; ++i) {
        const auto& row = rows[i];
        const auto response = row.command_ns - row.release_ns;
        const bool missed = response > budget_ns;
        misses += missed;
        timeouts += row.timeout;
        max_response = std::max(max_response, response);
        max_decision = std::max(max_decision, row.decision_ns);
        max_ipc = std::max(max_ipc, row.ipc_ns);
        if (i > 0) {
            const auto interval = row.wake_ns - rows[i - 1].wake_ns;
            max_period_error = std::max(max_period_error, std::abs(interval - budget_ns));
        }
        if (details)
            std::cout << i << ',' << row.release_ns << ',' << row.wake_ns << ',' << row.ipc_ns
                      << ',' << row.decision_ns << ',' << row.command_ns << ',' << row.timeout
                      << ',' << missed << '\n';
    }
    std::cout << std::fixed << std::setprecision(3)
              << "timing cycles=" << cycles << " budget_ms=" << step_ms
              << " command_deadline_misses=" << misses << " skipped_releases=" << skipped
              << " ipc_timeouts=" << timeouts << "\nmax_command_response_ms=" << max_response / 1e6
              << " max_period_error_ms=" << max_period_error / 1e6
              << " max_ipc_ms=" << max_ipc / 1e6 << " max_decision_us=" << max_decision / 1e3 << '\n';
}

// The controller owns vehicle motion so braking continues during a sensor outage.
struct Scene {
    int capture_ms;
    double speed;
    double position;
    double obstacle_position;
};

int sensor(int ready_fd, pid_t controller) {
    const int channel = ChannelCreate(0);
    if (channel < 0) { perror("ChannelCreate"); return 1; }
    if (write(ready_fd, &channel, sizeof(channel)) != sizeof(channel)) return 1;
    close(ready_fd);
    while (getppid() == controller) {
        Scene scene{};
        _msg_info info{};
        const uint64_t idle_ns = 2000000000;
        if (TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_RECEIVE, nullptr, &idle_ns, nullptr) < 0)
            break;
        const int id = MsgReceive(channel, &scene, sizeof(scene), &info);
        if (id < 0 && (errno == EINTR || errno == ETIMEDOUT)) continue;
        if (id < 0) break;
        if (id == 0) continue;
        if (info.pid != controller || info.srcmsglen != sizeof(scene)) {
            MsgError(id, EINVAL);
            continue;
        }
        const Sample observation{scene.capture_ms, scene.speed, scene.obstacle_position - scene.position};
        if (MsgReply(id, 0, &observation, sizeof(observation)) < 0 && errno != ESRCH)
            break;
    }
    ChannelDestroy(channel);
    return 0;
}

bool pause_sensor(pid_t child) {
    int status{};
    return kill(child, SIGSTOP) == 0 && waitpid(child, &status, WUNTRACED) == child && WIFSTOPPED(status);
}

bool run(int coid, pid_t child, bool outage, bool trace, bool timing_details) {
    const double obstacle = outage ? 250.0 : 60.0;
    double speed = initial_speed;
    double gap = obstacle;
    std::optional<Sample> latest;
    State previous = State::safe;
    std::vector<State> transitions;
    int paused_timeouts = 0;
    int fault_age = -1;
    int first_recovery = -1;
    std::array<Timing, cycles> timings{};
    int skipped = 0;
    std::cout << "controller_pid=" << getpid() << " sensor_pid=" << child
              << "\nguest_ms model_ms age_ms speed_m/s gap_m state brake_cmd ipc\n";
    const auto start = Clock::now();
    auto tick = start;
    auto elapsed = [&] { return static_cast<int>(std::chrono::duration_cast<Ms>(Clock::now() - start).count()); };
    for (int i = 0; i < cycles; ++i) {
        std::this_thread::sleep_until(tick);
        const auto wake = Clock::now();
        if (outage && i == 10) {
            if (!pause_sensor(child)) {
                std::cerr << "Sensor stop could not be confirmed\n";
                return false;
            }
            std::cout << "SIGSTOP confirmed\n";
        }
        if (outage && i == 18) {
            if (kill(child, SIGCONT) < 0) { perror("SIGCONT"); return false; }
            std::cout << "SIGCONT sent\n";
        }
        const Scene scene{elapsed(), speed, obstacle - gap, obstacle};
        Sample reply{};
        const uint64_t budget_ns = 25000000;
        const auto ipc_start = Clock::now();
        if (TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_SEND | _NTO_TIMEOUT_REPLY,
                         nullptr, &budget_ns, nullptr) < 0) { perror("TimerTimeout"); return false; }
        const int result = MsgSend(coid, &scene, sizeof(scene), &reply, sizeof(reply));
        if (result < 0 && errno != ETIMEDOUT) { perror("MsgSend"); return false; }
        const auto ipc_end = Clock::now();
        const bool paused = outage && i >= 10 && i < 18;
        if (result == 0) latest = reply;
        else if (paused) ++paused_timeouts;
        const int now = elapsed();
        const int age = latest ? now - latest->time_ms : -1;
        const auto decision_start = Clock::now();
        const State state = decide(now, latest, previous);
        const bool braking = state == State::fault || state == State::brake;
        const auto command = Clock::now();
        timings[i] = {Ns(tick - start).count(), Ns(wake - start).count(), Ns(ipc_end - ipc_start).count(),
                      Ns(command - decision_start).count(), Ns(command - start).count(), result != 0};
        const bool changed = transitions.empty() || state != previous;
        if (changed) transitions.push_back(state);
        if (paused && state == State::fault && fault_age < 0) fault_age = age;
        if (i >= 18 && result == 0 && state == State::safe && first_recovery < 0) first_recovery = now;
        if (changed || trace || paused) {
            std::cout << now << ' ' << i * step_ms << ' ' << age << ' ' << std::fixed
                      << std::setprecision(2) << speed << ' ' << gap << ' ' << label(state)
                      << ' ' << (braking ? "ON" : "OFF") << ' ' << (result == 0 ? "reply" : "timeout") << '\n';
        }
        advance(speed, gap, braking);
        previous = state;
        tick += Ms(step_ms);
        const auto finished = Clock::now();
        if (i + 1 < cycles && finished > tick) {
            const int expired = 1 + static_cast<int>((finished - tick) / Ms(step_ms));
            tick += Ms(step_ms) * expired;
            skipped += expired;
        }
    }
    bool passed;
    if (outage) {
        const std::vector<State> expected{State::safe, State::fault, State::safe};
        passed = transitions == expected && paused_timeouts == 8 && fault_age > max_age_ms &&
                 first_recovery >= 0 && speed < initial_speed && gap > 0;
    } else {
        const std::vector<State> expected{State::safe, State::warning, State::brake};
        passed = transitions == expected && speed == 0 && gap >= clearance;
    }
    std::cout << "end_speed_m/s=" << speed << " gap_m=" << gap
              << " check=" << (passed ? "PASS" : "FAIL") << '\n';
    report_timing(timings, skipped, timing_details);
    return passed;
}
// CARLA owns vehicle motion in this mode. Each line is one simulator frame.
bool carla_session(int coid, pid_t child, bool lidar_resume, bool mpc, bool outage_demo) {
    slog2_buffer_set_config_t config{};
    config.buffer_set_name = "safedrive";
    config.num_buffers = 1;
    config.buffer_config[0].buffer_name = "controller";
    config.buffer_config[0].num_pages = 4;
    config.verbosity_level = SLOG2_INFO;
    config.max_retries = 2;
    slog2_buffer_t log{};
    if (slog2_register(&config, &log, SLOG2_LIMIT_RETRIES) == 0) {
        slog2f(log, 0, SLOG2_INFO, "Drive started | controller PID %d | sensor PID %d", getpid(), child);
    } else {
        log = nullptr;
        perror("QNX live log unavailable");
    }
    const auto start = Clock::now();
    State previous = State::safe;
    std::optional<Sample> latest;
    std::cout << "READY " << getpid() << ' ' << child << '\n';
    std::string line;
    int expected_frame = 0;
    bool brake_hold = false;
    int first_clear_frame = -1;
    double previous_brake = 0;
    bool paused = false;
    while (std::getline(std::cin, line)) {
        if (line == "END") {
            if (log) slog2f(log, 0, SLOG2_INFO, "Drive ended | %d steps processed", expected_frame);
            return true;
        }
        if (outage_demo && line == "PAUSE_SENSOR") {
            if (paused || !pause_sensor(child)) return false;
            paused = true;
            if (log) slog2f(log, 0, SLOG2_INFO, "Sensor process paused | waiting for IPC timeout");
            std::cout << "SENSOR_PAUSED\n";
            continue;
        }
        std::istringstream input(line);
        int frame;
        double speed, gap;
        std::string extra;
        int corridor_hits = 0;
        if (!(input >> frame >> speed >> gap) || (lidar_resume && (!(input >> corridor_hits) || corridor_hits < 0)) ||
            (input >> extra) || frame != expected_frame++ ||
            !std::isfinite(speed) || speed < 0 || !std::isfinite(gap)) return false;
        auto now_ms = [&] { return static_cast<int>(std::chrono::duration_cast<Ms>(Clock::now() - start).count()); };
        const Scene scene{now_ms(), speed, 0.0, gap};
        Sample reply{};
        const uint64_t timeout_ns = 25000000;
        if (TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_SEND | _NTO_TIMEOUT_REPLY,
                         nullptr, &timeout_ns, nullptr) < 0) return false;
        const bool received = MsgSend(coid, &scene, sizeof(scene), &reply, sizeof(reply)) == 0;
        if (received) latest = reply;
        else if (errno != ETIMEDOUT) return false;
        const int now = now_ms();
        State state = decide(now, latest, lidar_resume ? State::safe : previous);
        if (lidar_resume) {
            brake_hold |= state == State::brake || state == State::fault ||
                          (mpc && corridor_hits > 0 && state == State::warning);
            const bool clear = brake_hold && received && state == State::safe &&
                               corridor_hits == 0 && reply.speed < 0.05;
            if (!clear) first_clear_frame = -1;
            else if (first_clear_frame < 0) first_clear_frame = frame;
            // Successive frame numbers are checked above. Each CARLA step is 100 ms.
            if (first_clear_frame >= 0 && frame - first_clear_frame >= 3000 / step_ms) {
                brake_hold = false;
                first_clear_frame = -1;
            }
            if (brake_hold && state != State::fault) state = State::brake;
        }
        double command = state == State::brake || state == State::fault ? 1.0 : 0.0;
        const char* mode = command ? "hold" : "cruise";
        long long solve_ns = 0;
        if (mpc && (!received || state == State::fault)) {
            state = State::fault;
            brake_hold = true;
            first_clear_frame = -1;
            command = 1.0;
            mode = "fault";
        } else if (mpc && brake_hold && corridor_hits > 0 && reply.speed >= 0.05) {
            const auto begin = Clock::now();
            const auto plan = plan_stop(reply.speed, reply.gap, previous_brake);
            solve_ns = Ns(Clock::now() - begin).count();
            command = plan.command;
            mode = plan.feasible ? "mpc" : "infeasible";
        }
        std::cout << frame << ' ' << label(state) << ' ' << command;
        if (mpc) std::cout << ' ' << mode << ' ' << solve_ns;
        if (outage_demo) std::cout << ' ' << (received ? "reply" : "timeout");
        std::cout << '\n';
        if (log && (frame % 10 == 0 || state != previous || command != previous_brake)) {
            slog2f(log, 1, SLOG2_INFO,
                   "step %d | %s | %.1f mph | input %.2f m | hits %d | brake %.0f%% | %s | IPC %s",
                   frame, label(state), speed / 0.44704, gap, corridor_hits, command * 100.0,
                   mode, received ? "reply" : "timeout");
        }
        previous_brake = command;
        previous = state;
    }
    return false;
}
} // namespace

int main(int argc, char** argv) {
    const std::string scenario = argc > 1 ? argv[1] : "stale";
    bool trace = false;
    bool timing_details = false;
    const bool outage_demo = scenario == "carla-mpc-outage";
    const bool mpc = scenario == "carla-mpc" || outage_demo;
    const bool carla_mode = scenario == "carla" || scenario == "carla-lidar" || mpc;
    bool valid_args = scenario == "approach" || scenario == "stale" || (carla_mode && argc == 2);
    for (int i = 2; i < argc; ++i) {
        const std::string flag = argv[i];
        if (flag == "--trace") trace = true;
        else if (flag == "--timing") timing_details = true;
        else valid_args = false;
    }
    if (!valid_args) {
        std::cerr << "Usage: safedrive_ipc [stale|approach] [--trace] [--timing] | carla | carla-lidar | carla-mpc | carla-mpc-outage\n";
        return 2;
    }
    std::cout << std::unitbuf;
    int ready[2];
    if (pipe(ready) < 0) { perror("pipe"); return 1; }
    const pid_t controller = getpid();
    const pid_t child = fork();
    if (child < 0) { perror("fork"); return 1; }
    if (child == 0) {
        close(ready[0]);
        _exit(sensor(ready[1], controller));
    }
    close(ready[1]);
    int channel = -1;
    const bool ready_ok = read(ready[0], &channel, sizeof(channel)) == sizeof(channel);
    close(ready[0]);
    bool passed = false;
    if (ready_ok) {
        const int coid = ConnectAttach(0, child, channel, _NTO_SIDE_CHANNEL, 0);
        if (coid >= 0) {
            passed = carla_mode ? carla_session(coid, child, scenario == "carla-lidar" || mpc, mpc, outage_demo)
                                         : run(coid, child, scenario == "stale", trace, timing_details);
            ConnectDetach(coid);
        } else perror("ConnectAttach");
    }
    // Reap our own simulator child even if an IPC error left it stopped.
    kill(child, SIGKILL);
    while (waitpid(child, nullptr, 0) < 0 && errno == EINTR) {}
    return passed ? 0 : 1;
}
