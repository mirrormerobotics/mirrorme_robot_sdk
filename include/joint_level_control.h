#ifndef MIRRORME_ROBOT_SDK_JOINT_LEVEL_CONTROL_H_
#define MIRRORME_ROBOT_SDK_JOINT_LEVEL_CONTROL_H_

#include "request_robot_state.h"

#include <array>
#include <memory>
#include <vector>

namespace mirrorme_robot_sdk {

// Identifies the robot on each joint subscription. BPX/BPX-Pro support 12
// slots and high-rate feedback. BPW requires a negotiated 16-slot session.
class JointLevelControl : public RequestRobotState {
public:
    JointLevelControl();
    ~JointLevelControl() override;

    bool connect() override;
    void disconnect() override;
    void setJointStateUploadPort(uint16_t port) override;

    // Zero until the control session is ready. Send complete frames in native slot order.
    std::size_t getJointCount() const;
    // Deduce vectors so existing 12-axis calls using braced arrays stay unambiguous.
    template <class Allocator>
    bool setJointCommand(const std::vector<float, Allocator>& kp, const std::vector<float, Allocator>& pos,
                         const std::vector<float, Allocator>& kd, const std::vector<float, Allocator>& vel,
                         const std::vector<float, Allocator>& tff) {
        const auto n = kp.size();
        return pos.size() == n && kd.size() == n && vel.size() == n && tff.size() == n &&
               sendJointFrame(n, kp.data(), pos.data(), kd.data(), vel.data(), tff.data());
    }
    // Fixed 12-axis operations and high-rate getters apply to BPX/BPX-Pro.
    bool setJointCommand(const std::array<float, 12>& kp,
                         const std::array<float, 12>& pos,
                         const std::array<float, 12>& kd,
                         const std::array<float, 12>& vel,
                         const std::array<float, 12>& tff);
    bool setJointKp(const std::array<float, 12>& kp);
    bool setJointPosition(const std::array<float, 12>& pos);
    bool setJointKd(const std::array<float, 12>& kd);
    bool setJointVelocity(const std::array<float, 12>& vel);
    bool setJointTorqueFeedForward(const std::array<float, 12>& tff);
    bool setZeroJointCommand();

    // On a connected joint client, wait for fresh Developing feedback and send
    // a zero frame. Stop the command producer and call after a joint UDP timeout
    // or automatic reconnect. Recovery renews the subscription in Idle if needed.
    bool recoverJointControl(int timeout_ms = 6000);

    bool getJointPositionHighRate(float joint_pos[12]) const;
    bool getJointVelocityHighRate(float joint_vel[12]) const;
    bool getJointTorqueHighRate(float joint_tau[12]) const;
    bool getImuRpyHighRate(float rpy[3]) const;
    bool getImuQuatHighRate(float quat[4]) const;
    bool getImuAccHighRate(float acc[3]) const;
    bool getImuOmegaHighRate(float omega[3]) const;
    bool getJointStateTimestampHighRate(float* time_stamp) const;
    bool getJointStateSeqHighRate(uint32_t* seq) const;

private:
    bool sendJointFrame(std::size_t count, const float* kp, const float* pos, const float* kd,
                        const float* vel, const float* tff);
    uint8_t hostServerMode() const override;
    void onStateConnectionChanged(bool connected) override;
    bool prepareStateConnection() override;

    class Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace mirrorme_robot_sdk

#endif  // MIRRORME_ROBOT_SDK_JOINT_LEVEL_CONTROL_H_
