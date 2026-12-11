#include "motion_level_control.h"
#include "mirrorme_robot_sdk_version.h"
#include "example_options.h"
#include "example_feedback.h"
#include <cmath>
#include <ctime>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#ifdef _WIN32
#define NOMINMAX
#include <winsock2.h>
#include <ws2tcpip.h>
using SocketHandle = SOCKET;
constexpr SocketHandle kInvalidSocket = INVALID_SOCKET;
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
using SocketHandle = int;
constexpr SocketHandle kInvalidSocket = -1;
#endif

namespace {

constexpr uint16_t kDefaultListenPort = 50051;

struct ServerOptions {
    mirrorme_robot_sdk::example::Options sdk;
    std::string listen_ip = "127.0.0.1";
    uint16_t listen_port = kDefaultListenPort;
};

void closeSocket(SocketHandle socket) {
    if (socket == kInvalidSocket) {
        return;
    }
#ifdef _WIN32
    closesocket(socket);
#else
    close(socket);
#endif
}

bool initializeSockets() {
#ifdef _WIN32
    WSADATA data{};
    return WSAStartup(MAKEWORD(2, 2), &data) == 0;
#else
    return true;
#endif
}

void cleanupSockets() {
#ifdef _WIN32
    WSACleanup();
#endif
}

void printVersion() {
    std::cout
        << MIRRORME_ROBOT_SDK_PROJECT_NAME
        << " version=" << MIRRORME_ROBOT_SDK_PROJECT_VERSION
        << std::endl;
}

void printRobotVersion(const mirrorme_robot_sdk::RequestRobotState& robot_state) {
    uint16_t robot_major = 0;
    uint16_t robot_minor = 0;
    uint16_t robot_patch = 0;
    uint32_t robot_commit = 0;
    uint32_t robot_build = 0;
    uint32_t robot_build_time = 0;
    if (robot_state.getRobotVersion(&robot_major, &robot_minor, &robot_patch,
                                    &robot_commit, &robot_build,
                                    &robot_build_time)) {
        std::cout << "robot version (queried on connect): "
                  << robot_major << "." << robot_minor << "." << robot_patch
                  << " commit=0x" << std::hex << robot_commit
                  << " build=" << std::dec << robot_build
                  << "T" << std::setw(6) << std::setfill('0') << robot_build_time
                  << std::setfill(' ') << std::endl;
    } else {
        std::cout << "robot version: unknown (not supported by robot)" << std::endl;
    }
}

void printUsage(const char* program) {
    std::cout
        << "Usage: " << program << " [options]\n"
        << "\n"
        << "SDK options:\n"
        << "  --robot-ip IP              Robot IP address (default: " << mirrorme_robot_sdk::DEFAULT_SERVER_IP << ")\n"
        << "  --state-port PORT          Local UDP port for robot state (default: "
        << mirrorme_robot_sdk::DEFAULT_CLIENT_ROBOT_STATE_UDP_PORT << ")\n"
        << "  --tcp-local-port PORT      Local TCP port, 0 for automatic selection (default: 0)\n"
        << "  --state-rate HZ            Requested robot state upload rate (default: 100)\n"
        << "\n"
        << "Server options:\n"
        << "  --listen-ip IP             Client listen IP (default: 127.0.0.1)\n"
        << "  --listen-port PORT         Client listen port (default: " << kDefaultListenPort << ")\n"
        << "  -h, --help                 Show this help\n"
        << "\n"
        << "Commands: zero, stand, stand-spin, tumbler, sit, charging-sit, carry on|off, damping, stop, status,\n"
        << "          velocity X Y YAW (requires Navigator), velocity-control on|off,\n"
        << "          gait walk|rough|trotrun|run|bipedal|inv_bipedal|pronk|pace|bound|left_flip|right_flip,\n"
        << "          jump up|front|back|left|right, quit\n";
}

bool parseOptions(int argc, char** argv, ServerOptions* options) {
    if (!options) {
        return false;
    }

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "-h" || arg == "--help") {
            printUsage(argv[0]);
            options->sdk.help_requested = true;
            return true;
        }
        if (arg == "--robot-ip") {
            if (!mirrorme_robot_sdk::example::requireValue(argc, argv, i)) return false;
            options->sdk.robot_ip = argv[++i];
            continue;
        }
        if (arg == "--state-port" || arg == "--robot-state-port") {
            if (!mirrorme_robot_sdk::example::requireValue(argc, argv, i) ||
                !mirrorme_robot_sdk::example::parseUint16(argv[++i], &options->sdk.robot_state_port)) {
                std::cerr << arg << " expects a port in range 0..65535" << std::endl;
                return false;
            }
            continue;
        }
        if (arg == "--tcp-local-port") {
            if (!mirrorme_robot_sdk::example::requireValue(argc, argv, i) ||
                !mirrorme_robot_sdk::example::parseUint16(argv[++i], &options->sdk.tcp_local_port)) {
                std::cerr << arg << " expects a port in range 0..65535" << std::endl;
                return false;
            }
            continue;
        }
        if (arg == "--state-rate") {
            if (!mirrorme_robot_sdk::example::requireValue(argc, argv, i) ||
                !mirrorme_robot_sdk::example::parseUint16(argv[++i], &options->sdk.state_rate_hz) ||
                options->sdk.state_rate_hz == 0) {
                std::cerr << arg << " expects a positive rate in range 1..65535" << std::endl;
                return false;
            }
            continue;
        }
        if (arg == "--listen-ip") {
            if (!mirrorme_robot_sdk::example::requireValue(argc, argv, i)) return false;
            options->listen_ip = argv[++i];
            continue;
        }
        if (arg == "--listen-port") {
            if (!mirrorme_robot_sdk::example::requireValue(argc, argv, i) ||
                !mirrorme_robot_sdk::example::parseUint16(argv[++i], &options->listen_port) ||
                options->listen_port == 0) {
                std::cerr << arg << " expects a positive port in range 1..65535" << std::endl;
                return false;
            }
            continue;
        }

        std::cerr << "Unknown option: " << arg << std::endl;
        printUsage(argv[0]);
        return false;
    }

    return true;
}

std::string trim(const std::string& text) {
    auto begin = std::find_if_not(text.begin(), text.end(), [](unsigned char ch) {
        return std::isspace(ch) != 0;
    });
    auto end = std::find_if_not(text.rbegin(), text.rend(), [](unsigned char ch) {
        return std::isspace(ch) != 0;
    }).base();
    if (begin >= end) {
        return {};
    }
    return std::string(begin, end);
}

std::vector<std::string> splitWords(const std::string& line) {
    std::istringstream input(line);
    std::vector<std::string> words;
    std::string word;
    while (input >> word) {
        words.push_back(word);
    }
    return words;
}

bool parseFloat(const std::string& text, float* value) {
    if (!value) {
        return false;
    }
    char* end = nullptr;
    const float parsed = std::strtof(text.c_str(), &end);
    if (end == text.c_str() || *end != '\0' || !std::isfinite(parsed)) {
        return false;
    }
    *value = parsed;
    return true;
}

bool sendAll(SocketHandle socket, const std::string& text) {
    const char* data = text.data();
    std::size_t remaining = text.size();
    while (remaining > 0) {
#ifdef _WIN32
        const int sent = send(socket, data, static_cast<int>(remaining), 0);
#else
        #ifdef MSG_NOSIGNAL
        const ssize_t sent = send(socket, data, remaining, MSG_NOSIGNAL);
#else
        const ssize_t sent = send(socket, data, remaining, 0);
#endif
#endif
        if (sent <= 0) {
            return false;
        }
        data += sent;
        remaining -= static_cast<std::size_t>(sent);
    }
    return true;
}

bool readLine(SocketHandle socket, std::string* line) {
    if (!line) {
        return false;
    }
    line->clear();
    char ch = '\0';
    while (true) {
#ifdef _WIN32
        const int received = recv(socket, &ch, 1, 0);
#else
        const ssize_t received = recv(socket, &ch, 1, 0);
#endif
        if (received <= 0) {
            return !line->empty();
        }
        if (ch == '\n') {
            return true;
        }
        if (ch != '\r') {
            line->push_back(ch);
        }
    }
}

SocketHandle createListenSocket(const std::string& listen_ip, uint16_t listen_port) {
    SocketHandle server = socket(AF_INET, SOCK_STREAM, 0);
    if (server == kInvalidSocket) {
        return kInvalidSocket;
    }

    int reuse = 1;
    setsockopt(server, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&reuse), sizeof(reuse));

    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(listen_port);
    if (inet_pton(AF_INET, listen_ip.c_str(), &address.sin_addr) != 1) {
        std::cerr << "invalid listen ip: " << listen_ip << std::endl;
        closeSocket(server);
        return kInvalidSocket;
    }

    if (bind(server, reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0) {
        closeSocket(server);
        return kInvalidSocket;
    }
    if (listen(server, 4) != 0) {
        closeSocket(server);
        return kInvalidSocket;
    }
    return server;
}

const char* motionStateName(uint8_t state) {
    switch (static_cast<mirrorme_robot_sdk::MotionState>(state)) {
        case mirrorme_robot_sdk::MotionState::LyingDown:
            return "LyingDown";
        case mirrorme_robot_sdk::MotionState::StandingUp:
            return "StandingUp";
        case mirrorme_robot_sdk::MotionState::Passive:
            return "Passive";
        case mirrorme_robot_sdk::MotionState::SitDown:
            return "SitDown";
        case mirrorme_robot_sdk::MotionState::Developing:
            return "Developing";
        case mirrorme_robot_sdk::MotionState::JointLocking:
            return "JointLocking";
        case mirrorme_robot_sdk::MotionState::ChargingSitDown:
            return "ChargingSitDown";
        case mirrorme_robot_sdk::MotionState::Motion:
            return "Motion";
    }
    return "Unknown";
}

const char* motionGaitName(uint8_t gait) {
    switch (static_cast<mirrorme_robot_sdk::MotionGait>(gait)) {
        case mirrorme_robot_sdk::MotionGait::Jump:
            return "Jump";
        case mirrorme_robot_sdk::MotionGait::Walk:
            return "Walk";
        case mirrorme_robot_sdk::MotionGait::TrotRun:
            return "TrotRun";
        case mirrorme_robot_sdk::MotionGait::Rough:
            return "Rough";
        case mirrorme_robot_sdk::MotionGait::Bipedal:
            return "Bipedal";
        case mirrorme_robot_sdk::MotionGait::Flip:
            return "Flip";
        case mirrorme_robot_sdk::MotionGait::WalkPhase:
            return "WalkPhase";
        case mirrorme_robot_sdk::MotionGait::PoseTracking:
            return "PoseTracking";
        case mirrorme_robot_sdk::MotionGait::Running:
            return "Running";
        case mirrorme_robot_sdk::MotionGait::Tumbler:
            return "Tumbler";
    }
    return "Unknown";
}

std::string statusLineUnlocked(mirrorme_robot_sdk::MotionLevelControl& motion) {
    const auto sn = motion.getRobotSerialNumberValue();
    const auto model = motion.getRobotModelValue();
    const char* model_name = "<unavailable>";
    if (model) {
        switch (*model) {
            case mirrorme_robot_sdk::RobotModel::BPX: model_name = "BPX"; break;
            case mirrorme_robot_sdk::RobotModel::BPXPro: model_name = "BPX-Pro"; break;
            case mirrorme_robot_sdk::RobotModel::BPW: model_name = "BPW"; break;
            default: model_name = "Unknown"; break;
        }
    }
    std::ostringstream output;
    output << "OK connected=" << motion.isConnected()
           << " SN=" << (sn ? *sn : "<unavailable>") << " model=" << model_name
           << " control_mode=" << mirrorme_robot_sdk::example::formatControlMode(motion);
    uint8_t state = 0, gait = 0;
    output << " motion_state=";
    if (motion.getCurrentMotionState(&state)) output << unsigned(state) << "(" << motionStateName(state) << ")";
    else output << "<unavailable>";
    output << " last_motion_state=";
    if (motion.getLastMotionState(&state)) output << unsigned(state) << "(" << motionStateName(state) << ")";
    else output << "<unavailable>";
    output << " gait=";
    if (motion.getCurrentGait(&gait)) output << unsigned(gait) << "(" << motionGaitName(gait) << ")";
    else output << "<unavailable>";
    float velocity[3]{};
    output << " max_vel=";
    if (motion.getMaxVelocity(velocity)) output << "(" << velocity[0] << "," << velocity[1] << "," << velocity[2] << ")";
    else output << "<unavailable>";
    output << " joint_count=" << mirrorme_robot_sdk::example::formatJointCount(motion);
    output << " " << mirrorme_robot_sdk::example::formatPowerState(motion);
    return output.str();
}

void printTelemetryLoop(mirrorme_robot_sdk::MotionLevelControl& motion,
                        std::mutex& sdk_mutex,
                        std::atomic<bool>& running) {
    while (running.load()) {
        {
            std::lock_guard<std::mutex> lock(sdk_mutex);
            const auto now = std::chrono::system_clock::now();
            const auto seconds = std::chrono::time_point_cast<std::chrono::seconds>(now);
            const auto millis = std::chrono::duration_cast<std::chrono::milliseconds>(now - seconds).count();
            const auto time = std::chrono::system_clock::to_time_t(seconds);
            std::tm local{};
#ifdef _WIN32
            localtime_s(&local, &time);
#else
            localtime_r(&time, &local);
#endif
            std::ostringstream output;
            output << "robot state: " << std::put_time(&local, "%Y-%m-%d %H:%M:%S")
                   << "." << std::setfill('0') << std::setw(3) << millis
                   << " " << statusLineUnlocked(motion).substr(3);
            std::cout << output.str() << std::endl;
        }
        for (int i = 0; i < 10 && running.load(); ++i)
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

class StandSpinAction {
public:
    StandSpinAction(mirrorme_robot_sdk::MotionLevelControl& motion, std::mutex& sdk_mutex)
        : motion_(motion), sdk_mutex_(sdk_mutex) {}

    bool start(std::string* error) {
        if (active_.load()) {
            *error = "stand-spin already in progress";
            return false;
        }
        if (!motion_.isConnected()) {
            *error = "stand-spin requires an active robot connection";
            return false;
        }
        const auto model = motion_.getRobotModelValue();
        if (!model || (*model != mirrorme_robot_sdk::RobotModel::BPX &&
                       *model != mirrorme_robot_sdk::RobotModel::BPXPro &&
                       *model != mirrorme_robot_sdk::RobotModel::BPW)) {
            *error = "stand-spin requires an identified robot model";
            return false;
        }
        uint32_t timestamp = 0;
        uint8_t state = 0;
        uint8_t gait = 0;
        if (!motion_.getMotionStateTimestamp(&timestamp) ||
            !motion_.getCurrentMotionState(&state) || !motion_.getCurrentGait(&gait)) {
            *error = "stand-spin requires motion state and gait feedback";
            return false;
        }
        if (worker_.joinable()) {
            worker_.join();
        }
        cancel_.store(false);
        active_.store(true);
        worker_ = std::thread(&StandSpinAction::run, this);
        return true;
    }

    bool isActive() const {
        return active_.load();
    }

    void cancel() {
        cancel_.store(true);
    }

    void finish() {
        cancel();
        if (worker_.joinable()) {
            worker_.join();
        }
    }

private:
    enum class Phase { kStandUp, kWalk, kYaw };

    void run() {
        using Clock = std::chrono::steady_clock;
        using namespace std::chrono_literals;
        Phase phase = Phase::kStandUp;
        auto phase_start = Clock::now();
        auto last_feedback_change = phase_start;
        Clock::time_point yaw_start{};
        uint32_t last_timestamp = 0;
        uint32_t phase_baseline = 0;
        bool initialized = false;
        bool phase_command_sent = false;
        bool yaw_started = false;
        bool velocity_phase = false;
        bool navigator_selected = false;
        bool completed = false;
        std::string failure;

        while (!cancel_.load()) {
            {
                std::lock_guard<std::mutex> lock(sdk_mutex_);
                const auto now = Clock::now();
                if (!motion_.isConnected()) {
                    failure = "connection lost";
                    break;
                }
                uint32_t timestamp = 0;
                uint8_t state = 0;
                uint8_t gait = 0;
                const bool has_timestamp = motion_.getMotionStateTimestamp(&timestamp);
                const bool has_state = motion_.getCurrentMotionState(&state);
                const bool has_gait = motion_.getCurrentGait(&gait);
                if (!has_timestamp || !has_state || !has_gait) {
                    failure = "motion feedback unavailable";
                    break;
                }
                if (!initialized) {
                    initialized = true;
                    last_timestamp = timestamp;
                    phase_baseline = timestamp;
                    const auto result = motion_.setControlMode(mirrorme_robot_sdk::ControlMode::Navigator);
                    if (result == mirrorme_robot_sdk::ControlModeSwitchResult::Success) {
                        navigator_selected = true;
                        std::cout << "stand-spin velocity source: Navigator" << std::endl;
                    } else {
                        failure = "Navigator velocity source request failed (result=" +
                            std::to_string(static_cast<unsigned>(result)) + ")";
                        break;
                    }
                    std::cout << "stand-spin phase: stand-up" << std::endl;
                }
                const bool motion_progressed = timestamp != last_timestamp;
                if (motion_progressed) {
                    last_timestamp = timestamp;
                    last_feedback_change = now;
                }
                if (now - last_feedback_change >= 1s) {
                    failure = "motion feedback timeout";
                    break;
                }
                const bool fresh = motion_progressed && phase_command_sent && timestamp != phase_baseline;
                const auto capture_command_baseline = [&] {
                    uint32_t current_timestamp = 0;
                    if (motion_.getMotionStateTimestamp(&current_timestamp)) {
                        phase_baseline = current_timestamp;
                    }
                    phase_command_sent = true;
                };
                const auto enter_phase = [&](Phase next) {
                    phase = next;
                    phase_start = now;
                    phase_baseline = timestamp;
                    phase_command_sent = false;
                };

                if (phase == Phase::kStandUp) {
                    if (now - phase_start >= 10s) {
                        failure = "stand-up timeout";
                        break;
                    }
                    if (!motion_.setStandUp()) {
                        failure = "failed to send stand-up command";
                        break;
                    }
                    if (!phase_command_sent) {
                        capture_command_baseline();
                    } else if (fresh && state == static_cast<uint8_t>(mirrorme_robot_sdk::MotionState::Motion)) {
                        velocity_phase = true;
                        enter_phase(Phase::kWalk);
                        std::cout << "stand-spin phase: walk; waiting for fresh Walk feedback" << std::endl;
                    }
                } else if (phase == Phase::kWalk) {
                    if (now - phase_start >= 10s) {
                        failure = "walk gait timeout";
                        break;
                    }
                    motion_.setWalk();
                    if (!motion_.setVelocity(0.0f, 0.0f, 0.0f)) {
                        failure = "failed to send walk zero velocity command";
                        break;
                    }
                    if (!phase_command_sent) {
                        capture_command_baseline();
                    } else if (fresh && state == static_cast<uint8_t>(mirrorme_robot_sdk::MotionState::Motion) &&
                               gait == static_cast<uint8_t>(mirrorme_robot_sdk::MotionGait::Walk)) {
                        enter_phase(Phase::kYaw);
                        std::cout << "stand-spin phase: yaw at 1.0 rad/s for 3 seconds" << std::endl;
                    }
                } else {
                    if (yaw_started && now - yaw_start >= 3s) {
                        if (!motion_.setVelocity(0.0f, 0.0f, 0.0f)) {
                            failure = "failed to send zero velocity command";
                            break;
                        }
                        completed = true;
                        break;
                    }
                    if (!motion_.setVelocity(0.0f, 0.0f, 1.0f)) {
                        failure = "failed to send yaw velocity command";
                        break;
                    }
                    if (!yaw_started) {
                        yaw_start = now;
                        yaw_started = true;
                    }
                }
            }
            std::this_thread::sleep_for(20ms);
        }

        {
            std::lock_guard<std::mutex> lock(sdk_mutex_);
            if (velocity_phase && motion_.isConnected()) {
                motion_.setVelocity(0.0f, 0.0f, 0.0f);
            }
            if (navigator_selected && motion_.isConnected()) {
                const auto result = motion_.setControlMode(mirrorme_robot_sdk::ControlMode::RemoteControl);
                if (result != mirrorme_robot_sdk::ControlModeSwitchResult::Success && failure.empty()) {
                    failure = "failed to restore RemoteControl velocity source (result=" +
                        std::to_string(static_cast<unsigned>(result)) + ")";
                }
            }
        }
        if (!failure.empty()) {
            std::cerr << "stand-spin: " << failure << std::endl;
        } else if (cancel_.load()) {
            std::cout << "stand-spin: stopped" << std::endl;
        } else if (completed) {
            std::cout << "stand-spin: completed; velocity zero" << std::endl;
        }
        active_.store(false);
    }

    mirrorme_robot_sdk::MotionLevelControl& motion_;
    std::mutex& sdk_mutex_;
    std::thread worker_;
    std::atomic<bool> active_{false};
    std::atomic<bool> cancel_{false};
};

mirrorme_robot_sdk::ControlModeSwitchResult selectControlMode(
    mirrorme_robot_sdk::MotionLevelControl& motion,
    mirrorme_robot_sdk::ControlMode mode) {
    // Request Navigator again so the robot can check its current interlocks.
    if (mode == mirrorme_robot_sdk::ControlMode::RemoteControl &&
        motion.getControlModeValue() == mode) {
        return mirrorme_robot_sdk::ControlModeSwitchResult::Success;
    }
    return motion.setControlMode(mode);
}

std::string velocitySourceError(mirrorme_robot_sdk::ControlMode mode,
                                mirrorme_robot_sdk::ControlModeSwitchResult result) {
    const char* name = mode == mirrorme_robot_sdk::ControlMode::Navigator
        ? "Navigator" : "RemoteControl";
    return "ERR " + std::string(name) + " velocity source request failed (result=" +
        std::to_string(static_cast<unsigned>(result)) + ")";
}

bool executeCommand(mirrorme_robot_sdk::MotionLevelControl& motion,
                    const std::string& raw_line,
                    std::mutex& sdk_mutex,
                    StandSpinAction& stand_spin,
                    std::string* response) {
    const std::string line = trim(raw_line);
    const std::vector<std::string> words = splitWords(line);
    if (!response) {
        return false;
    }
    if (words.empty()) {
        *response = "ERR empty command";
        return false;
    }

    const std::string& command = words[0];
    if (command == "help") {
        *response = "OK commands: zero, stand, stand-spin, tumbler, sit, charging-sit, carry on|off, damping, stop, status, velocity X Y YAW (requires Navigator), velocity-control on|off, gait walk|rough|trotrun|run|bipedal|inv_bipedal|pronk|pace|bound|left_flip|right_flip, jump up|front|back|left|right, help, quit|shutdown";
        return false;
    }

    if (command == "stop" || command == "quit" || command == "shutdown") {
        stand_spin.cancel();
    }

    std::lock_guard<std::mutex> lock(sdk_mutex);
    if (stand_spin.isActive() && command != "stop" && command != "status" &&
        command != "quit" && command != "shutdown") {
        *response = "ERR stand-spin in progress; use stop to cancel";
        return false;
    }
    const auto model = motion.getRobotModelValue();
    if (model && *model == mirrorme_robot_sdk::RobotModel::BPW &&
        (command == "zero" || command == "tumbler" || command == "charging-sit" ||
         command == "jump" || (command == "gait" && words.size() == 2 &&
                               words[1] != "walk" && words[1] != "rough"))) {
        *response = "ERR unsupported on BPW: " + line;
        return false;
    }
    if (command == "zero") {
        motion.setZeroPositionsFlag();
        *response = "OK zero-position flag sent";
        return false;
    }
    if (command == "stand") {
        *response = motion.setStandUp() ? "OK stand command sent" : "ERR stand command failed";
        return false;
    }
    if (command == "stand-spin") {
        if (words.size() != 1) {
            *response = "ERR usage: stand-spin";
            return false;
        }
        std::string error;
        *response = stand_spin.start(&error) ? "OK stand-spin started" : "ERR " + error;
        return false;
    }
    if (command == "tumbler") {
        *response = motion.setTumbler() ? "OK tumbler command sent" : "ERR tumbler command failed";
        return false;
    }
    if (command == "sit") {
        *response = motion.setSitDown() ? "OK sit command sent" : "ERR sit command failed";
        return false;
    }
    if (command == "charging-sit") {
        *response = motion.setChargingSitDown()
            ? "OK charging sit-down command sent" : "ERR charging sit-down command failed";
        return false;
    }
    if (command == "carry") {
        if (words.size() != 2 || (words[1] != "on" && words[1] != "off")) {
            *response = "ERR usage: carry on|off";
            return false;
        }
        const bool enabled = words[1] == "on";
        *response = motion.setCarryMode(enabled)
            ? "OK carry mode " + words[1] + " command sent"
            : "ERR carry mode " + words[1] + " command failed";
        return false;
    }
    if (command == "damping") {
        *response = motion.setDamping() ? "OK damping command sent" : "ERR damping command failed";
        return false;
    }
    if (command == "stop") {
        const bool sdk_inactive = motion.isConnected() &&
            motion.getControlModeValue() == mirrorme_robot_sdk::ControlMode::RemoteControl;
        const bool ok = sdk_inactive || motion.setVelocity(0.0f, 0.0f, 0.0f);
        const auto source_result = selectControlMode(motion, mirrorme_robot_sdk::ControlMode::RemoteControl);
        if (!ok) {
            *response = "ERR stop command failed";
        } else if (source_result != mirrorme_robot_sdk::ControlModeSwitchResult::Success) {
            *response = velocitySourceError(mirrorme_robot_sdk::ControlMode::RemoteControl, source_result);
        } else {
            *response = "OK velocity stopped";
        }
        return false;
    }
    if (command == "status") {
        *response = statusLineUnlocked(motion);
        return false;
    }
    if (command == "velocity") {
        if (words.size() != 4) {
            *response = "ERR usage: velocity X Y YAW";
            return false;
        }
        float x = 0.0f;
        float y = 0.0f;
        float yaw = 0.0f;
        if (!parseFloat(words[1], &x) || !parseFloat(words[2], &y) || !parseFloat(words[3], &yaw)) {
            *response = "ERR velocity values must be numbers";
            return false;
        }
        if (motion.getControlModeValue() != mirrorme_robot_sdk::ControlMode::Navigator) {
            *response = "ERR velocity requires Navigator; use velocity-control on";
            return false;
        }
        *response = motion.setVelocity(x, y, yaw) ? "OK velocity command sent" : "ERR velocity command failed";
        return false;
    }
    if (command == "velocity-control") {
        if (words.size() != 2 || (words[1] != "on" && words[1] != "off")) {
            *response = "ERR usage: velocity-control on|off";
            return false;
        }
        const auto mode = words[1] == "on" ? mirrorme_robot_sdk::ControlMode::Navigator
                                           : mirrorme_robot_sdk::ControlMode::RemoteControl;
        const auto source_result = selectControlMode(motion, mode);
        *response = source_result == mirrorme_robot_sdk::ControlModeSwitchResult::Success
            ? "OK velocity control " + words[1] : velocitySourceError(mode, source_result);
        return false;
    }
    if (command == "jump") {
        if (words.size() != 2) {
            *response = "ERR usage: jump up|front|back|left|right";
            return false;
        }
        if (words[1] == "up") motion.setUpJump();
        else if (words[1] == "front") motion.setFrontJump();
        else if (words[1] == "back") motion.setBackJump();
        else if (words[1] == "left") motion.setLeftJump();
        else if (words[1] == "right") motion.setRightJump();
        else {
            *response = "ERR usage: jump up|front|back|left|right";
            return false;
        }
        *response = "OK jump command sent";
        return false;
    }
    if (command == "gait") {
        if (words.size() != 2) {
            *response = "ERR usage: gait NAME";
            return false;
        }
        const std::string& gait = words[1];
        if (gait == "rough") {
            *response = motion.setRough() ? "OK gait command sent"
                : "ERR rough gait unsupported or not connected (BPW only)";
            return false;
        }
        if (gait == "walk") motion.setWalk();
        else if (gait == "trotrun") motion.setTrotRun();
        else if (gait == "run") motion.setRunning();
        else if (gait == "bipedal") motion.setBipedal();
        else if (gait == "inv_bipedal") motion.setInvBipedal();
        else if (gait == "pronk") motion.setPronk();
        else if (gait == "pace") motion.setPace();
        else if (gait == "bound") motion.setBound();
        else if (gait == "left_flip") motion.setLeftFlip();
        else if (gait == "right_flip") motion.setRightFlip();
        else {
            *response = "ERR unknown gait";
            return false;
        }
        *response = "OK gait command sent";
        return false;
    }
    if (command == "quit" || command == "shutdown") {
        *response = "OK server shutting down";
        return true;
    }

    *response = "ERR unknown command";
    return false;
}

bool serveClient(SocketHandle client, mirrorme_robot_sdk::MotionLevelControl& motion,
                 std::mutex& sdk_mutex, StandSpinAction& stand_spin) {
    if (!sendAll(client, "OK motion-level server ready\n")) return false;
    std::string line;
    while (readLine(client, &line)) {
        std::string response;
        const bool should_stop = executeCommand(motion, line, sdk_mutex, stand_spin, &response);
        const bool sent = sendAll(client, response + "\n");
        if (should_stop) {
            return true;
        }
        if (!sent) return false;
    }
    return false;
}

}  // namespace

int main(int argc, char** argv) {
    ServerOptions options;
    if (!parseOptions(argc, argv, &options)) {
        return 1;
    }
    if (options.sdk.help_requested) {
        return 0;
    }

    printVersion();

    mirrorme_robot_sdk::MotionLevelControl motion;
    motion.setRobotIp(options.sdk.robot_ip.c_str());
    motion.setRobotStateUploadPort(options.sdk.robot_state_port);
    motion.setTcpLocalPort(options.sdk.tcp_local_port);
    motion.setRobotStateUploadRate(options.sdk.state_rate_hz);
    motion.setMotionCommandRate(50);

    std::cout << "robot_ip=" << options.sdk.robot_ip
              << " state_port=" << options.sdk.robot_state_port
              << " tcp_local_port=" << options.sdk.tcp_local_port
              << " state_rate=" << options.sdk.state_rate_hz
              << std::endl;

    if (!motion.connect()) {
        std::cerr << "failed to connect motion level control" << std::endl;
        return 1;
    }
    printRobotVersion(motion);
    mirrorme_robot_sdk::example::printIdentityAvailability(motion);
    std::cout << "motion level control started" << std::endl;

    if (!initializeSockets()) {
        std::cerr << "failed to initialize sockets" << std::endl;
        motion.disconnect();
        return 1;
    }

    SocketHandle server = createListenSocket(options.listen_ip, options.listen_port);
    if (server == kInvalidSocket) {
        std::cerr << "failed to listen on " << options.listen_ip << ":" << options.listen_port << std::endl;
        cleanupSockets();
        motion.disconnect();
        return 1;
    }

    std::cout << "waiting for clients on " << options.listen_ip << ":" << options.listen_port << std::endl;
    std::mutex sdk_mutex;
    StandSpinAction stand_spin(motion, sdk_mutex);
    std::atomic<bool> telemetry_running{true};
    std::thread telemetry_thread(printTelemetryLoop,
                                 std::ref(motion),
                                 std::ref(sdk_mutex),
                                 std::ref(telemetry_running));

    bool should_stop = false;
    while (!should_stop) {
        sockaddr_in peer{};
#ifdef _WIN32
        int peer_len = sizeof(peer);
#else
        socklen_t peer_len = sizeof(peer);
#endif
        SocketHandle client = accept(server, reinterpret_cast<sockaddr*>(&peer), &peer_len);
        if (client == kInvalidSocket) {
            std::cerr << "accept failed" << std::endl;
            break;
        }
        std::cout << "client connected" << std::endl;
        should_stop = serveClient(client, motion, sdk_mutex, stand_spin);
        closeSocket(client);
        std::cout << "client disconnected" << std::endl;
    }

    stand_spin.finish();
    telemetry_running.store(false);
    telemetry_thread.join();
    closeSocket(server);
    cleanupSockets();
    {
        std::lock_guard<std::mutex> lock(sdk_mutex);
        motion.disconnect();
    }
    return should_stop ? 0 : 1;
}
