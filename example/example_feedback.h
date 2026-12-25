#ifndef MIRRORME_ROBOT_SDK_EXAMPLE_FEEDBACK_H_
#define MIRRORME_ROBOT_SDK_EXAMPLE_FEEDBACK_H_

#include "request_robot_state.h"

#include <cstdint>
#include <ctime>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <sstream>
#include <string>

namespace mirrorme_robot_sdk::example {

inline constexpr bool isBpw(RobotModel model) {
    return model == RobotModel::BPW || model == RobotModel::BPWAuto;
}

inline bool isBpw(const RequestRobotState& robot) {
    const auto model = robot.getRobotModelValue();
    return model && isBpw(*model);
}

inline constexpr bool isKnownModel(RobotModel model) {
    return model == RobotModel::BPX || model == RobotModel::BPXPro || isBpw(model);
}

inline constexpr const char* modelName(RobotModel model) {
    switch (model) {
        case RobotModel::BPX: return "BPX";
        case RobotModel::BPXPro: return "BPX-Pro";
        case RobotModel::BPW: return "BPW";
        case RobotModel::BPWAuto: return "BPW-Auto";
        default: return "Unknown";
    }
}

inline void printIdentityAvailability(const RequestRobotState& robot, bool show_identity = false) {
    const auto sn = robot.getRobotSerialNumberValue();
    const auto model = robot.getRobotModelValue();
    // Other examples keep relying on the SDK's identity log on connect().
    if (show_identity) {
        std::cout << "robot identity: serial_number="
                  << (sn ? (sn->empty() ? "<empty>" : *sn) : "<unavailable>") << " model=";
        if (model) std::cout << modelName(*model) << " (" << static_cast<unsigned>(*model) << ')';
        else std::cout << "<unavailable>";
        std::cout << std::endl;
    } else if (!sn || !model) {
        std::cout << "robot identity: <unavailable>" << std::endl;
    }
    if (model && isBpw(*model)) {
        std::cout << modelName(*model) << ": basic state and motion (walk) supported; "
                     "fixed 12-joint state/temperature, leg odometry and 12-axis high-rate feedback unsupported; dynamic joint state/temperature feedback is negotiated automatically."
                  << std::endl;
    }
}

inline std::string formatControlMode(const RequestRobotState& robot) {
    ControlMode mode;
    if (!robot.getControlMode(&mode)) return "<unavailable>";
    const char* name = "Unknown";
    switch (mode) {
        case ControlMode::RemoteControl: name = "RemoteControl"; break;
        case ControlMode::Navigator: name = "Navigator"; break;
        case ControlMode::Unknown: break;
    }
    return std::string(name) + " (" + std::to_string(static_cast<unsigned>(mode)) + ")";
}

inline std::string formatWifiSampleTime(const std::optional<uint64_t>& unix_ms) {
    if (!unix_ms) return "<unavailable>";
    const auto seconds = *unix_ms / 1000;
    if (seconds > (std::numeric_limits<std::time_t>::max)()) return "<unavailable>";
    const auto timestamp = static_cast<std::time_t>(seconds);
    std::tm local{};
#ifdef _WIN32
    if (localtime_s(&local, &timestamp) != 0) return "<unavailable>";
#else
    if (!localtime_r(&timestamp, &local)) return "<unavailable>";
#endif
    if (local.tm_year > 9999 - 1900) return "<unavailable>";

    std::ostringstream out;
    out << '"' << std::put_time(&local, "%Y-%m-%d %H:%M:%S") << '.'
        << std::setw(3) << std::setfill('0') << (*unix_ms % 1000)
        << std::put_time(&local, " %z") << '"';
    return out.str();
}

inline std::string formatWifiStatus(const RequestRobotState& robot) {
    const auto wifi = robot.getWifiStatusValue();
    if (!wifi) return "wifi=<unavailable>";
    std::ostringstream out;
    out << "wifi_connected=" << (wifi->connected ? (*wifi->connected ? "true" : "false") : "<unavailable>")
        << " signal_quality=" << (wifi->signal_quality ? std::to_string(*wifi->signal_quality) + "%" : "<unavailable>")
        << " rssi=" << (wifi->rssi_dbm ? std::to_string(*wifi->rssi_dbm) + " dBm" : "<unavailable>")
        << " monotonic_timestamp_ms=" << wifi->monotonic_timestamp_ms << " age_ms=" << wifi->age_ms
        << " unix_timestamp_ms=" << (wifi->unix_timestamp_ms ? std::to_string(*wifi->unix_timestamp_ms) : "<unavailable>")
        << " sample_time_local=" << formatWifiSampleTime(wifi->unix_timestamp_ms)
        << " ipv4_address=" << wifi->ipv4_address.value_or("<unavailable>") << " ssid=";
    if (wifi->ssid) {
        // Keep arbitrary SSIDs on one line.
        std::string name = *wifi->ssid;
        for (char& ch : name) {
            if (static_cast<unsigned char>(ch) < 32 || ch == 127) ch = '?';
        }
        out << std::quoted(name);
    } else {
        out << "<unavailable>";
    }
    return out.str();
}

inline std::string formatJointCount(const RequestRobotState& robot) {
    JointStates states;
    if (robot.getJointStates(&states)) return std::to_string(states.joints.size());
    JointTemperatures temperatures;
    return robot.getJointTemperatures(&temperatures) ? std::to_string(temperatures.joints.size()) : "unknown";
}

inline void printJointStates(const RequestRobotState& robot) {
    JointStates snapshot;
    if (!robot.getJointStates(&snapshot)) {
        std::cout << "  joint_states=<unavailable>" << std::endl;
        return;
    }
    std::cout << "  joint_states count=" << snapshot.joints.size()
              << " timestamp_ms=" << snapshot.timestamp_ms << " age_ms=" << snapshot.age_ms
              << " sequence=" << snapshot.sequence << " topology_revision=" << snapshot.topology_revision
              << std::endl;
    for (const auto& joint : snapshot.joints) {
        std::cout << "    joint_id=" << joint.joint_id << " position=";
        if (joint.position) std::cout << *joint.position; else std::cout << "<unavailable>";
        std::cout << " velocity=";
        if (joint.velocity) std::cout << *joint.velocity; else std::cout << "<unavailable>";
        std::cout << " torque=";
        if (joint.torque) std::cout << *joint.torque; else std::cout << "<unavailable>";
        std::cout << std::endl;
    }
}

inline void printJointTemperatures(const RequestRobotState& robot) {
    JointTemperatures snapshot;
    if (!robot.getJointTemperatures(&snapshot)) {
        std::cout << "  joint_temperatures=<unavailable>" << std::endl;
        return;
    }
    std::cout << "  joint_temperatures count=" << snapshot.joints.size()
              << " timestamp_ms=" << snapshot.timestamp_ms << " age_ms=" << snapshot.age_ms
              << " sequence=" << snapshot.sequence << " topology_revision=" << snapshot.topology_revision
              << std::endl;
    for (const auto& joint : snapshot.joints) {
        std::cout << "    joint_id=" << joint.joint_id << " motor_celsius=";
        if (joint.motor_celsius) std::cout << *joint.motor_celsius;
        else std::cout << "<unavailable>";
        std::cout << " driver_celsius=";
        if (joint.driver_celsius) std::cout << *joint.driver_celsius;
        else std::cout << "<unavailable>";
        std::cout << std::endl;
    }
}

inline void printFaultDetails(const RequestRobotState& robot) {
    RobotFaultState state;
    if (!robot.getFaultState(&state)) {
        std::cout << "  fault_details=<unavailable>" << std::endl;
        return;
    }
    std::cout << "  fault_details count=" << state.entry_count
              << " truncated=" << (state.truncated ? "true" : "false") << std::endl;
    for (size_t index = 0; index < state.entry_count && index < state.entries.size(); ++index) {
        std::cout << "    fault index=" << index << " code=0x" << std::hex << state.entries[index].code
                  << std::dec << " occurred_t_ms=" << state.entries[index].occurred_t_ms << std::endl;
    }
}

inline std::string formatPowerState(const RequestRobotState& robot) {
    const auto level = robot.getBatteryLevelValue();
    const auto current = robot.getBatteryCurrentValue();
    const auto in1 = robot.getChargerIn1Value();
    const auto in2 = robot.getChargerIn2Value();
    const auto hard_estop = robot.getHardEstopValue();
    const auto fault_state = robot.getFaultStateValue();
    std::ostringstream output;
    output << "battery_level=" << (level ? std::to_string(*level) + "%" : "<unavailable>")
           << " battery_current=";
    if (current) output << std::fixed << std::setprecision(3) << *current;
    else output << "<unavailable>";
    output << " charger_in1=" << (in1 ? std::to_string(*in1) : "<unavailable>")
           << " charger_in2=" << (in2 ? std::to_string(*in2) : "<unavailable>")
           << " hard_estop=" << (hard_estop ? std::to_string(*hard_estop) : "<unavailable>");
    if (fault_state) {
        output << " faults=" << fault_state->entry_count
               << (fault_state->truncated ? "+truncated" : "");
        if (fault_state->entry_count > 0) {
            output << " top=0x" << std::hex << fault_state->entries[0].code << std::dec;
        }
    } else {
        output << " faults=<unavailable>";
    }
    return output.str();
}

}  // namespace mirrorme_robot_sdk::example
#endif
