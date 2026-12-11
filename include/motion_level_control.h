#ifndef MIRRORME_ROBOT_SDK_MOTION_LEVEL_CONTROL_H_
#define MIRRORME_ROBOT_SDK_MOTION_LEVEL_CONTROL_H_

#include "request_robot_state.h"

#include <memory>

namespace mirrorme_robot_sdk {

// BPW supports Walk/Rough, velocity, stand-up, sit-down, carry mode and damping only.
// Other motion actions are rejected with an English stderr diagnostic.
class MotionLevelControl : public RequestRobotState {
public:
    MotionLevelControl();
    ~MotionLevelControl() override;

    bool connect() override;
    void disconnect() override;

    // Wait for the robot to acknowledge the requested velocity source on the
    // active motion connection. Timeout means the outcome may be unknown.
    // When selecting Navigator, send a new setVelocity() or setPose() after success.
    ControlModeSwitchResult setControlMode(ControlMode mode);

    void setMotionCommandRate(uint16_t rate_hz);
    [[deprecated("Use setControlMode(ControlMode::Navigator or ControlMode::RemoteControl) instead")]]
    void setVelocityControlFlag(bool enabled);
    void setZeroPositionsFlag();  // Unsupported on BPW.
    void setWalk();  // BPW flat-terrain gait; sends zero axes on BPW.
    // BPW only; sends zero axes to select rough terrain.
    // Returns false without changing the command on other models
    // or when a connected control session is unavailable.
    bool setRough();
    void setRunning();
    void setTrotRun();  // BPX-Pro medium-speed gait.
    // BPX/BPX-Pro self-righting request; sends six zero axes and sub-gait 0.
    // In LyingDown, each call requests recovery; periodic resends do not retrigger.
    // True means sent, not completed; robot-side safety checks still apply.
    bool setTumbler();
    // Request pose tracking with all six axes zero. True means sent, not entered;
    // wait for MotionGait::PoseTracking feedback before sending nonzero axes.
    bool setPoseTracking();
    // Four normalized inputs in x, y, z, r order; r is the yaw input.
    // Sends [x, y, r, z, 0, 0] to the controller; unused channels stay zero.
    // Each value must be finite and in [-1, 1]; these are not SI pose values.
    // The robot applies its pose-axis mapping (including X/Y swap and X inversion).
    // Requires setPoseTracking() in the current connection, and Navigator
    // control when explicit velocity-source switching is active; returns false
    // on invalid input, an unavailable session, inactive Navigator control,
    // another selected gait, or send failure.
    // Uses normalized control; setVelocity() always uses absolute velocity values.
    bool setPose(float x, float y, float z, float r);
    // Jump/flip calls immediately send one zero-axis motion request. Repeated
    // sends of that request do not create another action. Ordinary velocity,
    // gait and zero-position updates retire Jump/Flip to Walk;
    // continuous gaits (Running, Bipedal, Pronk/Pace/Bound) stay selected.
    // Requires an established control session; requests are not completion ACKs.
    void setLeftFlip();
    void setRightFlip();
    // BPX only; BPX-Pro ignores bipedal commands.
    void setBipedal();
    void setInvBipedal();
    // BPX jump actions; each explicit call requests one jump (see flip contract).
    void setUpJump();
    void setFrontJump();
    void setBackJump();
    void setLeftJump();
    void setRightJump();
    void setPronk();
    void setPace();
    void setBound();
    bool setVelocity(float x, float y, float yaw);
    bool setStandUp();
    bool setSitDown();
    // Request charging sit-down. A successful send does not mean completion;
    // observe MotionState::ChargingSitDown through the motion-state getters.
    bool setChargingSitDown();
    // Enable or disable carry mode (joint locking) on BPX, BPX-Pro, and BPW.
    // Requires robot firmware advertising carry mode support; on unsupported
    // firmware, returns false with a stderr diagnostic without sending UDP
    // packets or altering the active command.
    // True means the request was sent, not entered or released; observe
    // MotionState::JointLocking through the motion-state getters.
    // Disconnecting keeps an active carry-mode lock until explicitly disabled,
    // released by App/keyboard, or interrupted by safety/damping.
    bool setCarryMode(bool enabled);
    bool setDamping();

private:
    uint8_t hostServerMode() const override;
    void onStateConnectionChanged(bool connected) override;

    class Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace mirrorme_robot_sdk

#endif  // MIRRORME_ROBOT_SDK_MOTION_LEVEL_CONTROL_H_
