#include "dhdc.h"
#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <csignal>
#include <fcntl.h>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>
#include <unistd.h>

static volatile std::sig_atomic_t stop_requested = 0;

static void handle_stop(int) {
    stop_requested = 1;
}

static double sample_time() {
    using clock = std::chrono::steady_clock;
    return std::chrono::duration<double>(clock::now().time_since_epoch()).count();
}

int main(int argc, char** argv) {
    std::string mode = (argc == 2) ? argv[1] : "";

    if (mode == "--version") {
        std::cout << "Force Dimension SDK " << dhdGetSDKVersionStr() << " (sigma7 reader)\n";
        return 0;
    }

    bool gravity_only = (mode == "--gravity");
    if (!gravity_only && mode != "--stream") {
        std::cerr << "Usage: sdk_reader --version | --stream | --gravity\n";
        return 2;
    }

    std::signal(SIGINT, handle_stop);
    std::signal(SIGTERM, handle_stop);
    std::signal(SIGPIPE, SIG_IGN);

    if (fcntl(STDOUT_FILENO, F_SETFL, fcntl(STDOUT_FILENO, F_GETFL) | O_NONBLOCK) < 0) {
        return 1;
    }
    if (gravity_only && fcntl(STDIN_FILENO, F_SETFL, fcntl(STDIN_FILENO, F_GETFL) | O_NONBLOCK) < 0) {
        return 1;
    }

    // Open and verify Sigma.7 device
    int id = dhdOpen();
    if (id < 0) {
        std::cerr << dhdErrorGetLastStr() << '\n';
        return 1;
    }

    auto cleanup = [&] {
        dhdSetForceAndTorqueAndGripperForce(0, 0, 0, 0, 0, 0, 0, id);
        dhdEnableForce(DHD_OFF, id);
        dhdClose(id);
    };

    int type = dhdGetSystemType(id);
    if (type != DHD_DEVICE_SIGMA7_RIGHT && type != DHD_DEVICE_SIGMA7_LEFT) {
        std::cerr << "This reader expects a sigma.7 device.\n";
        cleanup();
        return 1;
    }

    if (dhdEnableForce(DHD_OFF, id) < 0) {
        std::cerr << dhdErrorGetLastStr() << '\n';
        cleanup();
        return 1;
    }

    if (gravity_only) {
        if (dhdSetGravityCompensation(DHD_ON, id) < 0
            || dhdSetMaxForce(6.0, id) < 0
            || dhdSetMaxTorque(0.1, id) < 0
            || dhdSetMaxGripperForce(0.0, id) < 0
            || dhdEnableForce(DHD_ON, id) < 0) {
            std::cerr << dhdErrorGetLastStr() << '\n';
            cleanup();
            return 1;
        }
    }

    std::string pending;
    bool forces = gravity_only;
    bool gravity = gravity_only;
    double target_f[3] = {};
    double applied_f[3] = {};
    double target_f_time = 0.0;
    double previous = sample_time();
    double last_output = 0.0;
    int result = 0;

    while (!stop_requested) {
        double now = sample_time();

        // Read target wall forces from Python stdin
        if (gravity_only) {
            char buffer[512];
            ssize_t count = read(STDIN_FILENO, buffer, sizeof(buffer));
            if (count == 0) break;
            if (count > 0) {
                pending.append(buffer, count);
                if (pending.size() > 4096) pending.clear();
                size_t end;
                while ((end = pending.find('\n')) != std::string::npos) {
                    std::istringstream in(pending.substr(0, end));
                    pending.erase(0, end + 1);
                    double fx = 0.0, fy = 0.0, fz = 0.0;
                    if ((in >> fx >> fy >> fz) && std::isfinite(fx) && std::isfinite(fy) && std::isfinite(fz)) {
                        target_f[0] = fx;
                        target_f[1] = fy;
                        target_f[2] = fz;
                        target_f_time = now;
                    }
                }
            }
        }

        double p[3];
        double R[3][3];
        int status[DHD_MAX_STATUS] = {};

        bool read_ok = dhdGetStatus(status, id) >= 0
            && status[DHD_STATUS_CONNECTED]
            && status[DHD_STATUS_POWER]
            && !status[DHD_STATUS_RESET]
            && !status[DHD_STATUS_ERROR]
            && status[DHD_STATUS_WRIST_INIT]
            && dhdGetPositionAndOrientationFrame(&p[0], &p[1], &p[2], R, id) >= 0;

        if (!read_ok) {
            std::cerr << "Device unavailable or uninitialized; close and check HapticInit.\n";
            result = 1;
            break;
        }

        bool finite = std::isfinite(p[0]) && std::isfinite(p[1]) && std::isfinite(p[2]);
        for (auto& row : R) {
            for (double x : row) finite = finite && std::isfinite(x);
        }
        if (!finite) {
            std::cerr << "Invalid device sample\n";
            result = 1;
            break;
        }

        now = sample_time();
        double dt = now - previous;
        previous = now;

        double f[3] = {};
        double wall_magnitude = 0.0;

        // Ramp haptic wall force smoothly and apply to handle
        if (gravity_only) {
            double goal[3] = {};
            if (now - target_f_time <= 0.20) {
                double mag = std::sqrt(target_f[0]*target_f[0] + target_f[1]*target_f[1] + target_f[2]*target_f[2]);
                double scale = (mag > 3.5) ? (3.5 / mag) : 1.0;
                for (int i = 0; i < 3; ++i) goal[i] = target_f[i] * scale;
            }
            double step_cap = 25.0 * std::clamp(dt, 0.0, 0.005);
            for (int i = 0; i < 3; ++i) {
                applied_f[i] += std::clamp(goal[i] - applied_f[i], -step_cap, step_cap);
                f[i] = applied_f[i];
            }
            wall_magnitude = std::sqrt(f[0]*f[0] + f[1]*f[1] + f[2]*f[2]);
        }

        if (forces && dhdSetForceAndTorqueAndGripperForce(f[0], f[1], f[2], 0, 0, 0, 0, id) < 0) {
            std::cerr << dhdErrorGetLastStr() << '\n';
            result = 1;
            break;
        }

        // Stream pose JSON to stdout at ~100 Hz
        if (now - last_output >= 0.01) {
            std::ostringstream out;
            out << std::setprecision(16)
                << "{\"time\":" << now
                << ",\"position\":[" << p[0] << ',' << p[1] << ',' << p[2] << "]"
                << ",\"rotation\":[";
            for (int i = 0; i < 9; ++i) {
                if (i > 0) out << ',';
                out << R[i / 3][i % 3];
            }
            out << "],\"wallForce\":" << wall_magnitude
                << ",\"gravity\":" << (gravity ? "true" : "false")
                << ",\"forces\":" << (forces ? "true" : "false") << "}\n";

            std::string packet = out.str();
            ssize_t n = write(STDOUT_FILENO, packet.data(), packet.size());
            if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
                break;
            }
            if (n >= 0 && size_t(n) != packet.size()) {
                result = 1;
                break;
            }
            last_output = now;
        }

        if (!forces) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }

    if (result) {
        std::cerr << "Haptic output stopped.\n";
    }
    cleanup();
    return result;
}
