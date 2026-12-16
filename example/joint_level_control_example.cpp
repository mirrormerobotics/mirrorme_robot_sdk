#include "joint_level_control.h"
#include "mirrorme_robot_sdk_version.h"
#include "example_options.h"
#include "example_feedback.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>
#include <chrono>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <thread>

namespace {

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

void printRobotStatus(mirrorme_robot_sdk::JointLevelControl& joint_level_control) {
    uint8_t current_state = 0;
    uint8_t current_gait = 0;
    float joint_timestamp = 0.0f;
    uint32_t joint_seq = 0;
    std::array<float, 3> rpy{};
    std::array<float, 12> joint_pos{};
    std::array<float, 12> joint_vel{};
    std::array<float, 12> joint_tau{};

    const bool has_motion_state =
        joint_level_control.getCurrentMotionState(&current_state) &&
        joint_level_control.getCurrentGait(&current_gait);
    const bool has_joint_time =
        joint_level_control.getJointStateTimestampHighRate(&joint_timestamp) &&
        joint_level_control.getJointStateSeqHighRate(&joint_seq);
    const bool has_rpy = joint_level_control.getImuRpyHighRate(rpy.data());
    const bool has_joint =
        joint_level_control.getJointPositionHighRate(joint_pos.data()) &&
        joint_level_control.getJointVelocityHighRate(joint_vel.data()) &&
        joint_level_control.getJointTorqueHighRate(joint_tau.data());

    std::cout << std::fixed << std::setprecision(3);
    std::cout << "[state] control_mode="
              << mirrorme_robot_sdk::example::formatControlMode(joint_level_control)
              << " " << mirrorme_robot_sdk::example::formatPowerState(joint_level_control);
    if (has_motion_state) {
        std::cout << " motion=" << static_cast<int>(current_state)
                  << " gait=" << static_cast<int>(current_gait);
    }
    if (has_joint_time) {
        std::cout << " high_rate_seq=" << joint_seq
                  << " high_rate_t=" << joint_timestamp;
    }
    if (has_rpy) {
        std::cout << " rpy=(" << rpy[0] << ", " << rpy[1] << ", " << rpy[2] << ")";
    }
    if (has_joint) {
        std::cout << " q[0..5]=(";
        for (int i = 0; i < 6; ++i) {
            std::cout << (i == 0 ? "" : ", ") << joint_pos[i];
        }
        std::cout << ") dq[0..5]=(";
        for (int i = 0; i < 6; ++i) {
            std::cout << (i == 0 ? "" : ", ") << joint_vel[i];
        }
        std::cout << ") tau[0..5]=(";
        for (int i = 0; i < 6; ++i) {
            std::cout << (i == 0 ? "" : ", ") << joint_tau[i];
        }
        std::cout << ")";
    }
    std::cout << std::endl;
}

std::array<float, 12> makeLegTarget(float abad, float hip, float knee) {
    std::array<float, 12> target{};
    for (int leg = 0; leg < 4; ++leg) {
        target[3 * leg + 0] = abad;
        target[3 * leg + 1] = hip;
        target[3 * leg + 2] = knee;
    }
    return target;
}

bool sendPositionCommand(mirrorme_robot_sdk::JointLevelControl& joint_level_control,
                         const std::array<float, 12>& pos) {
    return joint_level_control.setJointPosition(pos);
}

bool runHoldStage(mirrorme_robot_sdk::JointLevelControl& joint_level_control,
                  const std::array<float, 12>& hold_pos,
                  std::chrono::duration<double> duration,
                  std::chrono::steady_clock::time_point& next_status_print) {
    const auto status_print_period = std::chrono::milliseconds(200);
    const auto start = std::chrono::steady_clock::now();

    while (std::chrono::steady_clock::now() - start < duration) {
        if (!sendPositionCommand(joint_level_control, hold_pos)) {
            std::cerr << "failed to send hold joint command" << std::endl;
            return false;
        }

        const auto now = std::chrono::steady_clock::now();
        if (now >= next_status_print) {
            printRobotStatus(joint_level_control);
            next_status_print = now + status_print_period;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    return true;
}

bool runMoveStage(mirrorme_robot_sdk::JointLevelControl& joint_level_control,
                  const std::array<float, 12>& start_pos,
                  const std::array<float, 12>& target_pos,
                  std::chrono::milliseconds duration,
                  std::chrono::steady_clock::time_point& next_status_print) {
    const auto status_print_period = std::chrono::milliseconds(200);
    const auto start = std::chrono::steady_clock::now();
    std::array<float, 12> cmd_pos{};

    while (true) {
        const auto elapsed = std::chrono::steady_clock::now() - start;
        float alpha = static_cast<float>(
            std::chrono::duration_cast<std::chrono::microseconds>(elapsed).count()) /
            static_cast<float>(std::chrono::duration_cast<std::chrono::microseconds>(duration).count());
        if (alpha > 1.0f) {
            alpha = 1.0f;
        }

        for (int i = 0; i < 12; ++i) {
            cmd_pos[i] = start_pos[i] + alpha * (target_pos[i] - start_pos[i]);
        }

        if (!sendPositionCommand(joint_level_control, cmd_pos)) {
            std::cerr << "failed to send moving joint command" << std::endl;
            return false;
        }

        const auto now = std::chrono::steady_clock::now();
        if (now >= next_status_print) {
            printRobotStatus(joint_level_control);
            next_status_print = now + status_print_period;
        }

        if (alpha >= 1.0f) {
            break;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    return true;
}

void runBpwStand(mirrorme_robot_sdk::JointLevelControl& robot, double hold_seconds) {
    using namespace std::chrono_literals;
    using Clock = std::chrono::steady_clock;
    std::vector<float> kp(16, 150.f), kd(16, 2.5f), zero(16), stand(16), target(16), folded;
    // Two 0.225 m links, with a nominal standing hip-to-wheel height of 0.36 m.
    const float hip = std::acos(0.36f / (2.f * 0.225f));
    for (int leg = 0; leg < 4; ++leg) {
        const int base = 4 * leg;
        stand[base + 1] = leg < 2 ? hip : -hip;
        stand[base + 2] = -2.f * stand[base + 1];
        kp[base + 3] = 0.f;
        kd[base + 3] = 1.f;
    }

    constexpr double rise_seconds = 3.0;
    constexpr double lower_seconds = 3.0;
    const double lower_start = rise_seconds + hold_seconds;
    const double lower_end = lower_start + lower_seconds;
    const double settle_end = lower_end + 0.5;
    const auto start = Clock::now();
    while (true) {
        mirrorme_robot_sdk::JointStates frame;
        const auto rpy = robot.getImuRpyArray();
        if (!robot.isConnected() || robot.getCurrentMotionStateEnum() != mirrorme_robot_sdk::MotionState::Developing ||
            !robot.getJointStates(&frame) || frame.age_ms > 100 || frame.joints.size() != 16 ||
            !rpy || !(std::abs((*rpy)[0]) < 0.6f && std::abs((*rpy)[1]) < 0.6f)) {
            throw std::runtime_error("BPW lost joint control, fresh feedback or upright attitude");
        }
        const double elapsed = std::chrono::duration<double>(Clock::now() - start).count();
        const double phase = std::clamp(
            std::min(elapsed / rise_seconds, (lower_end - elapsed) / lower_seconds), 0.0, 1.0);
        const float blend = static_cast<float>(phase * phase * (3.0 - 2.0 * phase));
        const bool first = folded.empty();
        const bool settled = (elapsed >= rise_seconds + 1.0 && elapsed <= lower_start) ||
                             elapsed >= settle_end;
        for (size_t i = 0; i < frame.joints.size(); ++i) {
            const auto& joint = frame.joints[i];
            if (joint.joint_id != i || !joint.position || !std::isfinite(*joint.position))
                throw std::runtime_error("Invalid BPW joint feedback");
            const float q = *joint.position;
            if (first) {
                constexpr float limits[] = {0.6108f, 2.6354f, 2.7314f, 0.f};
                if (i % 4 == 2) {
                    const float knee = i < 8 ? -q : q;
                    if (knee <= 1.9f || knee >= 2.88f)
                        throw std::runtime_error("Start the BPW stand demo in its folded resting pose");
                }
                folded.push_back(std::clamp(q, -limits[i % 4], limits[i % 4]));
            }
            target[i] = folded[i] + blend * (stand[i] - folded[i]);
            if (i % 4 != 3 && std::abs(target[i] - q) > (settled ? 0.2f : 0.45f))
                throw std::runtime_error("BPW legs did not track the requested pose");
        }
        if (first) std::cout << "BPW: standing up, holding for " << hold_seconds << " s, then lowering" << std::endl;
        if (!robot.setJointCommand(kp, target, kd, zero, zero)) throw std::runtime_error("Failed to send BPW joint frame");
        if (elapsed >= settle_end) break;
        std::this_thread::sleep_for(10ms);
    }
    if (!robot.setZeroJointCommand()) throw std::runtime_error("Failed to release BPW joint control");
}

}  // namespace

int main(int argc, char** argv) {
    mirrorme_robot_sdk::example::Options options;
    if (!mirrorme_robot_sdk::example::parseOptions(argc, argv, true, &options)) {
        return 1;
    }
    if (options.help_requested) {
        return 0;
    }

    printVersion();

    mirrorme_robot_sdk::JointLevelControl joint_level_control;

    // Set the robot address.
    joint_level_control.setRobotIp(options.robot_ip.c_str());

    // Set the local state receiving port.
    joint_level_control.setRobotStateUploadPort(options.robot_state_port);
    joint_level_control.setJointStateUploadPort(options.joint_state_port);

    // Use 0 to let the system choose the local connection port automatically.
    joint_level_control.setTcpLocalPort(options.tcp_local_port);

    // Set the requested robot state upload rate.
    joint_level_control.setRobotStateUploadRate(options.state_rate_hz);

    std::cout << "robot_ip=" << options.robot_ip
              << " state_port=" << options.robot_state_port
              << " joint_state_port=" << options.joint_state_port
              << " tcp_local_port=" << options.tcp_local_port
              << " state_rate=" << options.state_rate_hz
              << std::endl;

    if (!joint_level_control.connect()) {
        std::cerr << "failed to start joint control" << std::endl;
        return 1;
    }

    printRobotVersion(joint_level_control);
    mirrorme_robot_sdk::example::printIdentityAvailability(joint_level_control);

    std::cout << "waiting for TCP control connection..." << std::endl;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!joint_level_control.isConnected()) {
        if (std::chrono::steady_clock::now() >= deadline) {
            std::cerr << "Joint control connection timed out" << std::endl;
            return 1;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    if (!joint_level_control.recoverJointControl()) {
        std::cerr << "Could not establish the joint control zero baseline. "
                     "If the charger is connected, unplug it, wait for Idle, and rerun this example."
                  << std::endl;
        return 1;
    }
    if (mirrorme_robot_sdk::example::isBpw(joint_level_control)) {
        try {
            runBpwStand(joint_level_control, options.hold_seconds.value_or(2.0));
            return 0;
        } catch (const std::exception& error) {
            std::cerr << error.what() << std::endl;
            return 1;
        }
    }

    std::array<float, 12> init_pos{};
    std::cout << "waiting for initial high-rate joint position..." << std::endl;
    while (!joint_level_control.getJointPositionHighRate(init_pos.data())) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    const auto first_target_pos = makeLegTarget(0.0f, 0.8f, -1.8f);
    const auto second_target_pos = makeLegTarget(0.0f, 1.2f, -2.7f);

    std::array<float, 12> kp{};
    std::array<float, 12> kd{};
    kp.fill(100.0f);
    kd.fill(2.0f);
    std::array<float, 12> vel{};
    std::array<float, 12> tff{};
    if (!joint_level_control.setJointCommand(kp, init_pos, kd, vel, tff)) {
        std::cerr << "failed to set initial joint gains" << std::endl;
        joint_level_control.disconnect();
        return 1;
    }

    auto next_status_print = std::chrono::steady_clock::now();
    const auto hold_duration = std::chrono::seconds(1);
    const auto stand_hold_duration = std::chrono::duration<double>(options.hold_seconds.value_or(1.0));
    const auto move_duration = std::chrono::seconds(2);

    std::cout << "hold current joint position for 1s" << std::endl;
    if (!runHoldStage(joint_level_control, init_pos, hold_duration, next_status_print)) {
        joint_level_control.disconnect();
        return 1;
    }

    std::cout << "move to first target position in 2s" << std::endl;
    if (!runMoveStage(joint_level_control, init_pos, first_target_pos, move_duration, next_status_print)) {
        joint_level_control.disconnect();
        return 1;
    }

    std::cout << "hold first target position for " << stand_hold_duration.count() << " s" << std::endl;
    if (!runHoldStage(joint_level_control, first_target_pos, stand_hold_duration, next_status_print)) {
        joint_level_control.disconnect();
        return 1;
    }

    std::cout << "move every leg to (0, 1.2, -2.7) in 2s" << std::endl;
    if (!runMoveStage(joint_level_control, first_target_pos, second_target_pos, move_duration, next_status_print)) {
        joint_level_control.disconnect();
        return 1;
    }

    std::cout << "hold final target position for 1s" << std::endl;
    if (!runHoldStage(joint_level_control, second_target_pos, hold_duration, next_status_print)) {
        joint_level_control.disconnect();
        return 1;
    }

    joint_level_control.setZeroJointCommand();
    joint_level_control.disconnect();
    return 0;
}
