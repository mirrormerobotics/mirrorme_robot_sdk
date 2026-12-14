"""Verify the installed wheel exposes the public Python robot APIs."""
import warnings

import mirrorme_robot_sdk

assert isinstance(mirrorme_robot_sdk.__version__, str) and mirrorme_robot_sdk.__version__
assert [(model.name, model.value) for model in mirrorme_robot_sdk.RobotModel] == [
    ("Unknown", 0), ("BPX", 1), ("BPXPro", 2), ("BPW", 3)]
assert [(mode.name, mode.value) for mode in mirrorme_robot_sdk.ControlMode] == [
    ("Unknown", 0), ("RemoteControl", 1), ("Navigator", 2)]
assert mirrorme_robot_sdk.MotionGait.PoseTracking == 7
assert mirrorme_robot_sdk.MotionGait.Tumbler == 11
assert mirrorme_robot_sdk.MotionGait.Jump == 12
assert mirrorme_robot_sdk.MotionGait.TrotRun == 15
assert not hasattr(mirrorme_robot_sdk.MotionGait, "Rough")
assert mirrorme_robot_sdk.MotionState.Developing == 7
assert mirrorme_robot_sdk.MotionState.JointLocking == 8
assert mirrorme_robot_sdk.MotionState.ChargingSitDown == 24

for kind in (
    mirrorme_robot_sdk.RequestRobotState,
    mirrorme_robot_sdk.MotionLevelControl,
    mirrorme_robot_sdk.JointLevelControl,
):
    robot = kind()
    assert robot.getRobotSerialNumber() is None
    assert robot.getRobotModel() is None
    assert robot.getJointStates() is None
    assert robot.getJointPosition() is None
    assert robot.getJointVelocity() is None
    assert robot.getJointTorque() is None
    assert robot.getJointStateTimestamp() is None
    assert robot.getJointTemperatures() is None
    assert robot.getMotorTemperature() is None
    assert robot.getDriverTemperature() is None
    assert robot.getControlMode() is None
    assert robot.getChargerIn1() is None
    assert robot.getChargerIn2() is None

for name in ("JointState", "JointStates", "JointTemperature", "JointTemperatures"):
    assert hasattr(mirrorme_robot_sdk, name)

motion = mirrorme_robot_sdk.MotionLevelControl()
assert not hasattr(motion, "setUpright")
assert not hasattr(motion, "setRough")
assert (
    motion.setControlMode(mirrorme_robot_sdk.ControlMode.Unknown)
    is mirrorme_robot_sdk.ControlModeSwitchResult.InvalidMode
)
assert (
    motion.setControlMode(mirrorme_robot_sdk.ControlMode.Navigator)
    is mirrorme_robot_sdk.ControlModeSwitchResult.NotConnected
)
with warnings.catch_warnings(record=True) as caught:
    warnings.simplefilter("always")
    assert motion.setVelocityControlFlag(True) is None
assert len(caught) == 1 and caught[0].category is DeprecationWarning
assert "Deprecated" in motion.setVelocityControlFlag.__doc__
assert motion.setTumbler() is False
assert motion.setPoseTracking() is False
assert motion.setPose(0.0, 0.0, 0.0, 0.0) is False
assert motion.setChargingSitDown() is False
assert motion.setCarryMode(True) is False
assert motion.setCarryMode(False) is False
for name in ("setUpJump", "setFrontJump", "setBackJump", "setLeftJump", "setRightJump"):
    assert callable(getattr(motion, name))
assert callable(motion.setTrotRun)

joint = mirrorme_robot_sdk.JointLevelControl()
assert joint.getJointCount() == 0
assert joint.recoverJointControl(10) is False
assert joint.setZeroJointCommand() is False
for count in (0, 12, 16):
    zeros = [0.0] * count
    assert joint.setJointCommand(zeros, zeros, zeros, zeros, zeros) is False

print("Python SDK API smoke test passed")
