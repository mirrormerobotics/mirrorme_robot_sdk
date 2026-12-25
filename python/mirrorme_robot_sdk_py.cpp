#define PY_SSIZE_T_CLEAN
#include <Python.h>

#include "mirrorme_robot_sdk_config.h"
#include "mirrorme_robot_sdk_version.h"
#include "joint_level_control.h"
#include "motion_level_control.h"
#include "motion_types.h"
#include "request_robot_state.h"
#include "joint_temperatures.h"
#include "joint_states.h"
#include "wifi_status.h"

#include <array>
#include <cstdint>
#include <exception>
#include <memory>
#include <string>
#include <type_traits>
#include <vector>

namespace {

using mirrorme_robot_sdk::ControlMode;
using mirrorme_robot_sdk::ControlModeSwitchResult;
using mirrorme_robot_sdk::JointLevelControl;
using mirrorme_robot_sdk::LegOdom;
using mirrorme_robot_sdk::MotionLevelControl;
using mirrorme_robot_sdk::RequestRobotState;
using mirrorme_robot_sdk::RobotFaultEntry;
using mirrorme_robot_sdk::RobotFaultState;

struct RequestRobotStateObject {
    PyObject_HEAD
    RequestRobotState* cpp;
};

struct MotionLevelControlObject {
    PyObject_HEAD
    MotionLevelControl* cpp;
    unsigned int active_control_mode_calls;
};

struct JointLevelControlObject {
    PyObject_HEAD
    JointLevelControl* cpp;
    bool recovering;
};

PyTypeObject RequestRobotStateType = {PyVarObject_HEAD_INIT(nullptr, 0)};
PyTypeObject MotionLevelControlType = {PyVarObject_HEAD_INIT(nullptr, 0)};
PyTypeObject JointLevelControlType = {PyVarObject_HEAD_INIT(nullptr, 0)};

RequestRobotState* state_cpp(PyObject* self) {
    if (PyObject_TypeCheck(self, &MotionLevelControlType)) {
        return reinterpret_cast<MotionLevelControlObject*>(self)->cpp;
    }
    if (PyObject_TypeCheck(self, &JointLevelControlType)) {
        return reinterpret_cast<JointLevelControlObject*>(self)->cpp;
    }
    if (PyObject_TypeCheck(self, &RequestRobotStateType)) {
        return reinterpret_cast<RequestRobotStateObject*>(self)->cpp;
    }
    PyErr_SetString(PyExc_TypeError, "expected a MirrorMe Robot SDK object");
    return nullptr;
}

MotionLevelControl* motion_cpp(PyObject* self) {
    if (!PyObject_TypeCheck(self, &MotionLevelControlType)) {
        PyErr_SetString(PyExc_TypeError, "expected MotionLevelControl");
        return nullptr;
    }
    return reinterpret_cast<MotionLevelControlObject*>(self)->cpp;
}

JointLevelControl* joint_cpp(PyObject* self) {
    if (!PyObject_TypeCheck(self, &JointLevelControlType)) {
        PyErr_SetString(PyExc_TypeError, "expected JointLevelControl");
        return nullptr;
    }
    auto* client = reinterpret_cast<JointLevelControlObject*>(self)->cpp;
    if (!client) PyErr_SetString(PyExc_RuntimeError, "JointLevelControl has not been initialized");
    return client;
}

PyObject* py_bool(bool value) {
    return PyBool_FromLong(value ? 1 : 0);
}

bool parse_u16(PyObject* args, const char* name, uint16_t* out) {
    PyObject* value = nullptr;
    if (!PyArg_ParseTuple(args, "O", &value)) {
        return false;
    }
    const unsigned long parsed = PyLong_AsUnsignedLong(value);
    if (PyErr_Occurred()) {
        return false;
    }
    if (parsed > 65535UL) {
        PyErr_Format(PyExc_ValueError, "%s must be in range 0..65535", name);
        return false;
    }
    *out = static_cast<uint16_t>(parsed);
    return true;
}

template <class Values>
bool sequence_to_joint_array(PyObject* object, const char* name, Values* out, bool report_size = true) {
    PyObject* seq = PySequence_Tuple(object);
    if (!seq) {
        return false;
    }
    const Py_ssize_t size = PyTuple_GET_SIZE(seq);
    if (static_cast<size_t>(size) != out->size()) {
        Py_DECREF(seq);
        if (report_size) PyErr_Format(PyExc_ValueError, "%s must contain exactly %zu numbers", name, out->size());
        return false;
    }

    for (Py_ssize_t i = 0; i < size; ++i) {
        const double value = PyFloat_AsDouble(PyTuple_GET_ITEM(seq, i));
        if (PyErr_Occurred()) {
            Py_DECREF(seq);
            return false;
        }
        (*out)[static_cast<size_t>(i)] = static_cast<float>(value);
    }
    Py_DECREF(seq);
    return true;
}

PyObject* float_array_to_list(const float* values, size_t size) {
    PyObject* list = PyList_New(static_cast<Py_ssize_t>(size));
    if (!list) {
        return nullptr;
    }
    for (size_t i = 0; i < size; ++i) {
        PyObject* item = PyFloat_FromDouble(values[i]);
        if (!item) {
            Py_DECREF(list);
            return nullptr;
        }
        PyList_SET_ITEM(list, static_cast<Py_ssize_t>(i), item);
    }
    return list;
}

int dict_set_float_array(PyObject* dict, const char* name, const float* values, size_t size) {
    PyObject* list = float_array_to_list(values, size);
    if (!list) {
        return -1;
    }
    const int result = PyDict_SetItemString(dict, name, list);
    Py_DECREF(list);
    return result;
}

PyObject* leg_odom_to_dict(const LegOdom& leg_odom) {
    PyObject* dict = PyDict_New();
    if (!dict) {
        return nullptr;
    }
    if (dict_set_float_array(dict, "velocity_body", leg_odom.velocity_body, 3) < 0 ||
        dict_set_float_array(dict, "position", leg_odom.position, 3) < 0 ||
        dict_set_float_array(dict, "orientation", leg_odom.orientation, 4) < 0 ||
        dict_set_float_array(dict, "angular_velocity", leg_odom.angular_velocity, 3) < 0) {
        Py_DECREF(dict);
        return nullptr;
    }
    return dict;
}

PyObject* fault_entry_to_dict(const RobotFaultEntry& entry) {
    PyObject* dict = PyDict_New();
    if (!dict) {
        return nullptr;
    }
    PyObject* code = PyLong_FromUnsignedLongLong(entry.code);
    PyObject* occurred = PyLong_FromUnsignedLongLong(entry.occurred_t_ms);
    if (!code || !occurred ||
        PyDict_SetItemString(dict, "code", code) < 0 ||
        PyDict_SetItemString(dict, "occurred_t_ms", occurred) < 0) {
        Py_XDECREF(code);
        Py_XDECREF(occurred);
        Py_DECREF(dict);
        return nullptr;
    }
    Py_DECREF(code);
    Py_DECREF(occurred);
    return dict;
}

PyObject* fault_state_to_dict(const RobotFaultState& fault_state) {
    PyObject* dict = PyDict_New();
    if (!dict) {
        return nullptr;
    }
    PyObject* entries = PyList_New(0);
    if (!entries) {
        Py_DECREF(dict);
        return nullptr;
    }
    for (uint32_t i = 0; i < fault_state.entry_count; ++i) {
        PyObject* entry = fault_entry_to_dict(fault_state.entries[i]);
        if (!entry || PyList_Append(entries, entry) < 0) {
            Py_XDECREF(entry);
            Py_DECREF(entries);
            Py_DECREF(dict);
            return nullptr;
        }
        Py_DECREF(entry);
    }
    PyObject* count = PyLong_FromUnsignedLong(fault_state.entry_count);
    PyObject* truncated = fault_state.truncated ? Py_True : Py_False;
    if (!count ||
        PyDict_SetItemString(dict, "entry_count", count) < 0 ||
        PyDict_SetItemString(dict, "truncated", truncated) < 0 ||
        PyDict_SetItemString(dict, "entries", entries) < 0) {
        Py_XDECREF(count);
        Py_DECREF(entries);
        Py_DECREF(dict);
        return nullptr;
    }
    Py_DECREF(count);
    Py_DECREF(entries);
    return dict;
}

PyObject* state_float_array(PyObject* self,
                            bool (RequestRobotState::*getter)(float*) const,
                            size_t size) {
    RequestRobotState* cpp = state_cpp(self);
    if (!cpp) {
        return nullptr;
    }
    std::array<float, 12> values{};
    if (!(cpp->*getter)(values.data())) {
        Py_RETURN_NONE;
    }
    return float_array_to_list(values.data(), size);
}

PyObject* joint_float_array(PyObject* self,
                            bool (JointLevelControl::*getter)(float*) const,
                            size_t size) {
    JointLevelControl* cpp = joint_cpp(self);
    if (!cpp) {
        return nullptr;
    }
    std::array<float, 12> values{};
    if (!(cpp->*getter)(values.data())) {
        Py_RETURN_NONE;
    }
    return float_array_to_list(values.data(), size);
}

PyObject* state_u8(PyObject* self, bool (RequestRobotState::*getter)(uint8_t*) const) {
    RequestRobotState* cpp = state_cpp(self);
    if (!cpp) {
        return nullptr;
    }
    uint8_t value = 0;
    if (!(cpp->*getter)(&value)) {
        Py_RETURN_NONE;
    }
    return PyLong_FromUnsignedLong(value);
}

PyObject* state_u32(PyObject* self, bool (RequestRobotState::*getter)(uint32_t*) const) {
    RequestRobotState* cpp = state_cpp(self);
    if (!cpp) {
        return nullptr;
    }
    uint32_t value = 0;
    if (!(cpp->*getter)(&value)) {
        Py_RETURN_NONE;
    }
    return PyLong_FromUnsignedLong(value);
}

PyObject* state_float(PyObject* self, bool (RequestRobotState::*getter)(float*) const) {
    RequestRobotState* cpp = state_cpp(self);
    if (!cpp) {
        return nullptr;
    }
    float value = 0.0f;
    if (!(cpp->*getter)(&value)) {
        Py_RETURN_NONE;
    }
    return PyFloat_FromDouble(value);
}

PyObject* state_get_robot_version(PyObject* self, PyObject*) {
    RequestRobotState* cpp = state_cpp(self);
    if (!cpp) {
        return nullptr;
    }
    uint16_t major = 0;
    uint16_t minor = 0;
    uint16_t patch = 0;
    uint32_t commit = 0;
    uint32_t build_date = 0;
    uint32_t build_time = 0;
    if (!cpp->getRobotVersion(&major, &minor, &patch, &commit, &build_date, &build_time)) {
        Py_RETURN_NONE;
    }

    PyObject* tuple = PyTuple_New(6);
    if (!tuple) {
        return nullptr;
    }
    PyObject* values[] = {
        PyLong_FromUnsignedLong(major),
        PyLong_FromUnsignedLong(minor),
        PyLong_FromUnsignedLong(patch),
        PyLong_FromUnsignedLong(commit),
        PyLong_FromUnsignedLong(build_date),
        PyLong_FromUnsignedLong(build_time),
    };
    for (Py_ssize_t i = 0; i < 6; ++i) {
        if (!values[i]) {
            for (Py_ssize_t j = 0; j < i; ++j) {
                Py_DECREF(values[j]);
            }
            Py_DECREF(tuple);
            return nullptr;
        }
        PyTuple_SET_ITEM(tuple, i, values[i]);
    }
    return tuple;
}

PyObject* request_new(PyTypeObject* type, PyObject*, PyObject*) {
    auto* self = reinterpret_cast<RequestRobotStateObject*>(type->tp_alloc(type, 0));
    if (self) {
        self->cpp = nullptr;
    }
    return reinterpret_cast<PyObject*>(self);
}

int request_init(RequestRobotStateObject* self, PyObject*, PyObject*) {
    try {
        delete self->cpp;
        self->cpp = new RequestRobotState();
        return 0;
    } catch (const std::exception& exc) {
        PyErr_SetString(PyExc_RuntimeError, exc.what());
        return -1;
    }
}

void request_dealloc(RequestRobotStateObject* self) {
    delete self->cpp;
    Py_TYPE(self)->tp_free(reinterpret_cast<PyObject*>(self));
}

PyObject* motion_new(PyTypeObject* type, PyObject*, PyObject*) {
    auto* self = reinterpret_cast<MotionLevelControlObject*>(type->tp_alloc(type, 0));
    if (self) {
        self->cpp = nullptr;
        self->active_control_mode_calls = 0;
    }
    return reinterpret_cast<PyObject*>(self);
}

int motion_init(MotionLevelControlObject* self, PyObject*, PyObject*) {
    if (self->active_control_mode_calls != 0) {
        PyErr_SetString(PyExc_RuntimeError, "a control mode request is in progress");
        return -1;
    }
    try {
        delete self->cpp;
        self->cpp = new MotionLevelControl();
        return 0;
    } catch (const std::exception& exc) {
        PyErr_SetString(PyExc_RuntimeError, exc.what());
        return -1;
    }
}

void motion_dealloc(MotionLevelControlObject* self) {
    delete self->cpp;
    Py_TYPE(self)->tp_free(reinterpret_cast<PyObject*>(self));
}

PyObject* joint_new(PyTypeObject* type, PyObject*, PyObject*) {
    auto* self = reinterpret_cast<JointLevelControlObject*>(type->tp_alloc(type, 0));
    if (self) {
        self->cpp = nullptr;
    }
    return reinterpret_cast<PyObject*>(self);
}

int joint_init(JointLevelControlObject* self, PyObject*, PyObject*) {
    if (self->recovering) {
        PyErr_SetString(PyExc_RuntimeError, "joint recovery is in progress");
        return -1;
    }
    try {
        auto* client = new JointLevelControl();
        delete self->cpp;
        self->cpp = client;
        return 0;
    } catch (const std::exception& exc) {
        PyErr_SetString(PyExc_RuntimeError, exc.what());
        return -1;
    }
}

void joint_dealloc(JointLevelControlObject* self) {
    delete self->cpp;
    Py_TYPE(self)->tp_free(reinterpret_cast<PyObject*>(self));
}

PyObject* state_enter(PyObject* self, PyObject*) {
    Py_INCREF(self);
    return self;
}

PyObject* state_exit(PyObject* self, PyObject*) {
    RequestRobotState* cpp = state_cpp(self);
    if (!cpp) {
        return nullptr;
    }
    cpp->disconnect();
    Py_RETURN_FALSE;
}

PyObject* state_connect(PyObject* self, PyObject*) {
    RequestRobotState* cpp = state_cpp(self);
    if (!cpp) {
        return nullptr;
    }
    return py_bool(cpp->connect());
}

PyObject* state_disconnect(PyObject* self, PyObject*) {
    RequestRobotState* cpp = state_cpp(self);
    if (!cpp) {
        return nullptr;
    }
    cpp->disconnect();
    Py_RETURN_NONE;
}

PyObject* state_is_connected(PyObject* self, PyObject*) {
    RequestRobotState* cpp = state_cpp(self);
    if (!cpp) {
        return nullptr;
    }
    return py_bool(cpp->isConnected());
}

PyObject* state_set_robot_ip(PyObject* self, PyObject* args) {
    RequestRobotState* cpp = state_cpp(self);
    if (!cpp) {
        return nullptr;
    }
    const char* ip = nullptr;
    if (!PyArg_ParseTuple(args, "s", &ip)) {
        return nullptr;
    }
    cpp->setRobotIp(ip);
    Py_RETURN_NONE;
}

PyObject* state_set_robot_state_upload_port(PyObject* self, PyObject* args) {
    RequestRobotState* cpp = state_cpp(self);
    uint16_t port = 0;
    if (!cpp || !parse_u16(args, "port", &port)) {
        return nullptr;
    }
    cpp->setRobotStateUploadPort(port);
    Py_RETURN_NONE;
}

PyObject* state_set_robot_state_upload_rate(PyObject* self, PyObject* args) {
    RequestRobotState* cpp = state_cpp(self);
    uint16_t rate = 0;
    if (!cpp || !parse_u16(args, "rate_hz", &rate)) {
        return nullptr;
    }
    cpp->setRobotStateUploadRate(rate);
    Py_RETURN_NONE;
}

PyObject* state_set_tcp_local_port(PyObject* self, PyObject* args) {
    RequestRobotState* cpp = state_cpp(self);
    uint16_t port = 0;
    if (!cpp || !parse_u16(args, "port", &port)) {
        return nullptr;
    }
    cpp->setTcpLocalPort(port);
    Py_RETURN_NONE;
}

PyObject* state_set_session_id(PyObject* self, PyObject* args) {
    RequestRobotState* cpp = state_cpp(self);
    uint16_t session_id = 0;
    if (!cpp || !parse_u16(args, "session_id", &session_id)) {
        return nullptr;
    }
    cpp->setSessionId(session_id);
    Py_RETURN_NONE;
}

PyObject* state_get_robot_serial_number(PyObject* self, PyObject*) {
    RequestRobotState* cpp = state_cpp(self);
    if (!cpp) return nullptr;
    try {
        std::string serial_number;
        if (!cpp->getRobotSerialNumber(&serial_number)) Py_RETURN_NONE;
        return PyUnicode_FromStringAndSize(serial_number.data(),
                                          static_cast<Py_ssize_t>(serial_number.size()));
    } catch (const std::exception& exc) {
        PyErr_SetString(PyExc_RuntimeError, exc.what());
        return nullptr;
    }
}

PyObject* state_get_control_mode(PyObject* self, PyObject*) {
    RequestRobotState* cpp = state_cpp(self);
    if (!cpp) return nullptr;
    mirrorme_robot_sdk::ControlMode mode = mirrorme_robot_sdk::ControlMode::Unknown;
    if (!cpp->getControlMode(&mode)) Py_RETURN_NONE;
    return PyLong_FromLong(static_cast<long>(mode));
}

PyObject* state_get_robot_model(PyObject* self, PyObject*) {
    RequestRobotState* cpp = state_cpp(self);
    if (!cpp) return nullptr;
    mirrorme_robot_sdk::RobotModel model = mirrorme_robot_sdk::RobotModel::Unknown;
    if (!cpp->getRobotModel(&model)) Py_RETURN_NONE;
    return PyLong_FromLong(static_cast<long>(model));
}

#define STATE_FLOAT_ARRAY_METHOD(py_name, cpp_name, count)           \
    PyObject* py_name(PyObject* self, PyObject*) {                   \
        return state_float_array(self, &RequestRobotState::cpp_name, count); \
    }

STATE_FLOAT_ARRAY_METHOD(state_get_imu_rpy, getImuRpy, 3)
STATE_FLOAT_ARRAY_METHOD(state_get_imu_quat, getImuQuat, 4)
STATE_FLOAT_ARRAY_METHOD(state_get_imu_acc, getImuAcc, 3)
STATE_FLOAT_ARRAY_METHOD(state_get_imu_omega, getImuOmega, 3)
STATE_FLOAT_ARRAY_METHOD(state_get_max_velocity, getMaxVelocity, 3)

PyObject* optional_joint_float(const std::optional<float>& value) {
    if (value) return PyFloat_FromDouble(*value);
    Py_INCREF(Py_None);
    return Py_None;
}

template <typename T>
PyObject* optional_integer(const std::optional<T>& value) {
    if (!value) Py_RETURN_NONE;
    if constexpr (std::is_unsigned_v<T>) {
        return PyLong_FromUnsignedLongLong(*value);
    } else {
        return PyLong_FromLongLong(*value);
    }
}

PyObject* state_get_wifi_status(PyObject* self, PyObject*) {
    RequestRobotState* cpp = state_cpp(self);
    if (!cpp) return nullptr;
    try {
        mirrorme_robot_sdk::WifiStatus wifi;
        if (!cpp->getWifiStatus(&wifi)) Py_RETURN_NONE;

        PyObject* connected = wifi.connected ? (*wifi.connected ? Py_True : Py_False) : Py_None;
        PyObject* quality = optional_integer(wifi.signal_quality);
        if (!quality) return nullptr;
        PyObject* rssi = optional_integer(wifi.rssi_dbm);
        if (!rssi) {
            Py_DECREF(quality);
            return nullptr;
        }
        PyObject* unix_timestamp = optional_integer(wifi.unix_timestamp_ms);
        if (!unix_timestamp) {
            Py_DECREF(quality);
            Py_DECREF(rssi);
            return nullptr;
        }
        PyObject* result = Py_BuildValue("{s:O,s:z#,s:z,s:O,s:O,s:K,s:K,s:O}",
            "connected", connected,
            "ssid", wifi.ssid ? wifi.ssid->data() : nullptr,
            static_cast<Py_ssize_t>(wifi.ssid ? wifi.ssid->size() : 0),
            "ipv4_address", wifi.ipv4_address ? wifi.ipv4_address->c_str() : nullptr,
            "signal_quality", quality,
            "rssi_dbm", rssi,
            "monotonic_timestamp_ms", static_cast<unsigned long long>(wifi.monotonic_timestamp_ms),
            "age_ms", static_cast<unsigned long long>(wifi.age_ms),
            "unix_timestamp_ms", unix_timestamp);
        Py_DECREF(quality);
        Py_DECREF(rssi);
        Py_DECREF(unix_timestamp);
        return result;
    } catch (const std::exception& exc) {
        PyErr_SetString(PyExc_RuntimeError, exc.what());
        return nullptr;
    }
}

PyObject* state_get_joint_states(PyObject* self, PyObject*) {
    RequestRobotState* cpp = state_cpp(self);
    if (!cpp) return nullptr;
    try {
        mirrorme_robot_sdk::JointStates value;
        if (!cpp->getJointStates(&value)) Py_RETURN_NONE;
        PyObject* joints = PyList_New(static_cast<Py_ssize_t>(value.joints.size()));
        if (!joints) return nullptr;
        for (size_t i = 0; i < value.joints.size(); ++i) {
            const auto& joint = value.joints[i];
            PyObject* position = optional_joint_float(joint.position);
            PyObject* velocity = optional_joint_float(joint.velocity);
            PyObject* torque = optional_joint_float(joint.torque);
            if (!position || !velocity || !torque) {
                Py_XDECREF(position); Py_XDECREF(velocity); Py_XDECREF(torque); Py_DECREF(joints); return nullptr;
            }
            PyObject* item = Py_BuildValue("{s:I,s:O,s:O,s:O}", "joint_id", joint.joint_id,
                "position", position, "velocity", velocity, "torque", torque);
            Py_DECREF(position); Py_DECREF(velocity); Py_DECREF(torque);
            if (!item) { Py_DECREF(joints); return nullptr; }
            PyList_SET_ITEM(joints, static_cast<Py_ssize_t>(i), item);
        }
        PyObject* result = Py_BuildValue("{s:K,s:K,s:I,s:I,s:O}",
            "timestamp_ms", static_cast<unsigned long long>(value.timestamp_ms),
            "age_ms", static_cast<unsigned long long>(value.age_ms), "sequence", value.sequence,
            "topology_revision", value.topology_revision, "joints", joints);
        Py_DECREF(joints);
        return result;
    } catch (const std::exception& exc) {
        PyErr_SetString(PyExc_RuntimeError, exc.what()); return nullptr;
    }
}

#define STATE_FLOAT_VECTOR_METHOD(py_name, cpp_name)                 \
    PyObject* py_name(PyObject* self, PyObject*) {                    \
        RequestRobotState* cpp = state_cpp(self);                    \
        if (!cpp) return nullptr;                                   \
        try {                                                       \
            std::vector<float> values;                              \
            if (!cpp->cpp_name(values)) Py_RETURN_NONE;               \
            return float_array_to_list(values.data(), values.size());\
        } catch (const std::exception& exc) {                        \
            PyErr_SetString(PyExc_RuntimeError, exc.what());          \
            return nullptr;                                         \
        }                                                           \
    }

STATE_FLOAT_VECTOR_METHOD(state_get_joint_position, getJointPosition)
STATE_FLOAT_VECTOR_METHOD(state_get_joint_velocity, getJointVelocity)
STATE_FLOAT_VECTOR_METHOD(state_get_joint_torque, getJointTorque)

PyObject* state_get_joint_temperatures(PyObject* self, PyObject*) {
    RequestRobotState* cpp = state_cpp(self);
    if (!cpp) return nullptr;
    try {
        mirrorme_robot_sdk::JointTemperatures value;
        if (!cpp->getJointTemperatures(&value)) Py_RETURN_NONE;
        PyObject* joints = PyList_New(static_cast<Py_ssize_t>(value.joints.size()));
        if (!joints) return nullptr;
        for (size_t i = 0; i < value.joints.size(); ++i) {
            const auto& joint = value.joints[i];
            PyObject* motor = joint.motor_celsius ? PyFloat_FromDouble(*joint.motor_celsius) : Py_None;
            PyObject* driver = joint.driver_celsius ? PyFloat_FromDouble(*joint.driver_celsius) : Py_None;
            if (!joint.motor_celsius) Py_INCREF(motor);
            if (!joint.driver_celsius) Py_INCREF(driver);
            if (!motor || !driver) { Py_XDECREF(motor); Py_XDECREF(driver); Py_DECREF(joints); return nullptr; }
            PyObject* item = Py_BuildValue("{s:I,s:O,s:O}", "joint_id", joint.joint_id,
                "motor_celsius", motor, "driver_celsius", driver);
            Py_DECREF(motor); Py_DECREF(driver);
            if (!item) { Py_DECREF(joints); return nullptr; }
            PyList_SET_ITEM(joints, static_cast<Py_ssize_t>(i), item);
        }
        PyObject* result = Py_BuildValue("{s:K,s:K,s:I,s:I,s:O}",
            "timestamp_ms", static_cast<unsigned long long>(value.timestamp_ms),
            "age_ms", static_cast<unsigned long long>(value.age_ms), "sequence", value.sequence,
            "topology_revision", value.topology_revision, "joints", joints);
        Py_DECREF(joints);
        return result;
    } catch (const std::exception& exc) {
        PyErr_SetString(PyExc_RuntimeError, exc.what()); return nullptr;
    }
}

PyObject* state_get_motor_temperature(PyObject* self, PyObject*) {
    RequestRobotState* cpp = state_cpp(self);
    if (!cpp) return nullptr;
    try {
        std::vector<float> values;
        if (!cpp->getMotorTemperature(values)) Py_RETURN_NONE;
        return float_array_to_list(values.data(), values.size());
    } catch (const std::exception& exc) {
        PyErr_SetString(PyExc_RuntimeError, exc.what()); return nullptr;
    }
}

PyObject* state_get_driver_temperature(PyObject* self, PyObject*) {
    RequestRobotState* cpp = state_cpp(self);
    if (!cpp) return nullptr;
    try {
        std::vector<float> values;
        if (!cpp->getDriverTemperature(values)) Py_RETURN_NONE;
        return float_array_to_list(values.data(), values.size());
    } catch (const std::exception& exc) {
        PyErr_SetString(PyExc_RuntimeError, exc.what()); return nullptr;
    }
}

PyObject* state_get_leg_odom(PyObject* self, PyObject*) {
    RequestRobotState* cpp = state_cpp(self);
    if (!cpp) {
        return nullptr;
    }
    LegOdom leg_odom{};
    if (!cpp->getLegOdom(&leg_odom)) {
        Py_RETURN_NONE;
    }
    return leg_odom_to_dict(leg_odom);
}

PyObject* state_get_fault_state(PyObject* self, PyObject*) {
    RequestRobotState* cpp = state_cpp(self);
    if (!cpp) {
        return nullptr;
    }
    RobotFaultState fault_state{};
    if (!cpp->getFaultState(&fault_state)) {
        Py_RETURN_NONE;
    }
    return fault_state_to_dict(fault_state);
}

#define STATE_U8_METHOD(py_name, cpp_name)                           \
    PyObject* py_name(PyObject* self, PyObject*) {                   \
        return state_u8(self, static_cast<bool (RequestRobotState::*)(uint8_t*) const>(&RequestRobotState::cpp_name)); \
    }

STATE_U8_METHOD(state_get_current_motion_state, getCurrentMotionState)
STATE_U8_METHOD(state_get_current_gait, getCurrentGait)
STATE_U8_METHOD(state_get_last_motion_state, getLastMotionState)
STATE_U8_METHOD(state_get_last_gait, getLastGait)
STATE_U8_METHOD(state_get_sub_gait, getSubGait)
STATE_U8_METHOD(state_get_battery_level, getBatteryLevel)
STATE_U8_METHOD(state_get_charger_in1, getChargerIn1)
STATE_U8_METHOD(state_get_charger_in2, getChargerIn2)
STATE_U8_METHOD(state_get_hard_estop, getHardEstop)

PyObject* state_get_battery_current(PyObject* self, PyObject*) {
    return state_float(self, &RequestRobotState::getBatteryCurrent);
}

#define STATE_U32_METHOD(py_name, cpp_name)                          \
    PyObject* py_name(PyObject* self, PyObject*) {                   \
        return state_u32(self, &RequestRobotState::cpp_name);        \
    }

STATE_U32_METHOD(state_get_joint_state_timestamp, getJointStateTimestamp)
STATE_U32_METHOD(state_get_imu_timestamp, getImuTimestamp)
STATE_U32_METHOD(state_get_odometry_timestamp, getOdometryTimestamp)
STATE_U32_METHOD(state_get_motion_state_timestamp, getMotionStateTimestamp)
STATE_U32_METHOD(state_get_battery_timestamp, getBatteryTimestamp)
STATE_U32_METHOD(state_get_fault_timestamp, getFaultTimestamp)

PyObject* motion_set_motion_command_rate(PyObject* self, PyObject* args) {
    MotionLevelControl* cpp = motion_cpp(self);
    uint16_t rate = 0;
    if (!cpp || !parse_u16(args, "rate_hz", &rate)) {
        return nullptr;
    }
    cpp->setMotionCommandRate(rate);
    Py_RETURN_NONE;
}

PyObject* motion_set_control_mode(PyObject* self, PyObject* mode) {
    MotionLevelControl* cpp = motion_cpp(self);
    if (!cpp) return nullptr;
    if (!PyLong_Check(mode) || PyBool_Check(mode)) {
        PyErr_SetString(PyExc_TypeError, "expected a ControlMode integer");
        return nullptr;
    }

    int overflow = 0;
    const long value = PyLong_AsLongAndOverflow(mode, &overflow);
    if (PyErr_Occurred()) return nullptr;
    auto result = ControlModeSwitchResult::InvalidMode;
    if (!overflow && (value == static_cast<long>(ControlMode::RemoteControl) ||
                      value == static_cast<long>(ControlMode::Navigator))) {
        auto* motion = reinterpret_cast<MotionLevelControlObject*>(self);
        bool failed = false;
        ++motion->active_control_mode_calls;
        Py_BEGIN_ALLOW_THREADS
        try {
            result = cpp->setControlMode(static_cast<ControlMode>(value));
        } catch (...) {
            failed = true;
        }
        Py_END_ALLOW_THREADS
        --motion->active_control_mode_calls;
        if (failed) {
            PyErr_SetString(PyExc_RuntimeError, "control mode request failed");
            return nullptr;
        }
    }

    PyObject* module = PyImport_AddModule("mirrorme_robot_sdk");
    if (!module) return nullptr;
    PyObject* result_type = PyObject_GetAttrString(module, "ControlModeSwitchResult");
    if (!result_type) return nullptr;
    PyObject* enum_value = PyObject_CallFunction(result_type, "i", static_cast<int>(result));
    Py_DECREF(result_type);
    return enum_value;
}

PyObject* motion_set_velocity_control_flag(PyObject* self, PyObject* args) {
    MotionLevelControl* cpp = motion_cpp(self);
    if (!cpp) {
        return nullptr;
    }
    PyObject* enabled = nullptr;
    if (!PyArg_ParseTuple(args, "O", &enabled)) {
        return nullptr;
    }
    const int truth = PyObject_IsTrue(enabled);
    if (truth < 0) {
        return nullptr;
    }
    if (PyErr_WarnEx(PyExc_DeprecationWarning,
                     "setVelocityControlFlag() is deprecated; use setControlMode("
                     "ControlMode.Navigator or ControlMode.RemoteControl) instead", 1) < 0) {
        return nullptr;
    }
    PyObject* mode = PyLong_FromLong(static_cast<long>(truth != 0 ? ControlMode::Navigator
                                                                  : ControlMode::RemoteControl));
    if (!mode) return nullptr;
    PyObject* result = motion_set_control_mode(self, mode);
    Py_DECREF(mode);
    if (!result) return nullptr;
    Py_DECREF(result);
    Py_RETURN_NONE;
}

PyObject* motion_set_zero_positions_flag(PyObject* self, PyObject*) {
    MotionLevelControl* cpp = motion_cpp(self);
    if (!cpp) {
        return nullptr;
    }
    cpp->setZeroPositionsFlag();
    Py_RETURN_NONE;
}

#define MOTION_VOID_METHOD(py_name, cpp_name)                        \
    PyObject* py_name(PyObject* self, PyObject*) {                   \
        MotionLevelControl* cpp = motion_cpp(self);                  \
        if (!cpp) {                                                  \
            return nullptr;                                          \
        }                                                            \
        cpp->cpp_name();                                             \
        Py_RETURN_NONE;                                              \
    }

MOTION_VOID_METHOD(motion_set_walk, setWalk)
MOTION_VOID_METHOD(motion_set_trot_run, setTrotRun)
MOTION_VOID_METHOD(motion_set_running, setRunning)
MOTION_VOID_METHOD(motion_set_left_flip, setLeftFlip)
MOTION_VOID_METHOD(motion_set_right_flip, setRightFlip)
MOTION_VOID_METHOD(motion_set_up_jump, setUpJump)
MOTION_VOID_METHOD(motion_set_front_jump, setFrontJump)
MOTION_VOID_METHOD(motion_set_back_jump, setBackJump)
MOTION_VOID_METHOD(motion_set_left_jump, setLeftJump)
MOTION_VOID_METHOD(motion_set_right_jump, setRightJump)
MOTION_VOID_METHOD(motion_set_bipedal, setBipedal)
MOTION_VOID_METHOD(motion_set_inv_bipedal, setInvBipedal)
MOTION_VOID_METHOD(motion_set_pronk, setPronk)
MOTION_VOID_METHOD(motion_set_pace, setPace)
MOTION_VOID_METHOD(motion_set_bound, setBound)

PyObject* motion_set_velocity(PyObject* self, PyObject* args) {
    MotionLevelControl* cpp = motion_cpp(self);
    if (!cpp) {
        return nullptr;
    }
    float x = 0.0f;
    float y = 0.0f;
    float yaw = 0.0f;
    if (!PyArg_ParseTuple(args, "fff", &x, &y, &yaw)) {
        return nullptr;
    }
    return py_bool(cpp->setVelocity(x, y, yaw));
}

PyObject* motion_set_pose(PyObject* self, PyObject* args) {
    MotionLevelControl* cpp = motion_cpp(self);
    if (!cpp) return nullptr;
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float r = 0.0f;
    if (!PyArg_ParseTuple(args, "ffff", &x, &y, &z, &r)) return nullptr;
    return py_bool(cpp->setPose(x, y, z, r));
}

#define MOTION_BOOL_METHOD(py_name, cpp_name)                        \
    PyObject* py_name(PyObject* self, PyObject*) {                   \
        MotionLevelControl* cpp = motion_cpp(self);                  \
        if (!cpp) {                                                  \
            return nullptr;                                          \
        }                                                            \
        return py_bool(cpp->cpp_name());                             \
    }

MOTION_BOOL_METHOD(motion_set_stand_up, setStandUp)
MOTION_BOOL_METHOD(motion_set_tumbler, setTumbler)
MOTION_BOOL_METHOD(motion_set_pose_tracking, setPoseTracking)
MOTION_BOOL_METHOD(motion_set_sit_down, setSitDown)
MOTION_BOOL_METHOD(motion_set_charging_sit_down, setChargingSitDown)
MOTION_BOOL_METHOD(motion_set_damping, setDamping)

PyObject* motion_set_carry_mode(PyObject* self, PyObject* args) {
    MotionLevelControl* cpp = motion_cpp(self);
    if (!cpp) {
        return nullptr;
    }
    PyObject* enabled = nullptr;
    if (!PyArg_ParseTuple(args, "O", &enabled)) {
        return nullptr;
    }
    const int truth = PyObject_IsTrue(enabled);
    if (truth < 0) {
        return nullptr;
    }
    return py_bool(cpp->setCarryMode(truth != 0));
}

PyObject* joint_recover_control(PyObject* self, PyObject* args) {
    int timeout_ms = 6000;
    if (!PyArg_ParseTuple(args, "|i:recoverJointControl", &timeout_ms)) return nullptr;
    auto* cpp = joint_cpp(self);
    if (!cpp) return nullptr;
    auto* joint = reinterpret_cast<JointLevelControlObject*>(self);
    if (joint->recovering) {
        PySys_WriteStderr("Joint control recovery failed: another recovery is in progress (timeout_ms=%d)\n",
                          timeout_ms);
        Py_RETURN_FALSE;
    }
    joint->recovering = true;
    bool result = false;
    bool failed = false;
    Py_BEGIN_ALLOW_THREADS
    try {
        result = cpp->recoverJointControl(timeout_ms);
    } catch (...) {
        failed = true;
    }
    Py_END_ALLOW_THREADS
    joint->recovering = false;
    if (failed) {
        PyErr_SetString(PyExc_RuntimeError, "joint recovery failed");
        return nullptr;
    }
    return py_bool(result);
}

PyObject* joint_count(PyObject* self, PyObject*) {
    auto* client = joint_cpp(self);
    return client ? PyLong_FromSize_t(client->getJointCount()) : nullptr;
}

PyObject* joint_set_joint_command(PyObject* self, PyObject* args) {
    PyObject* objects[5];
    if (!PyArg_ParseTuple(args, "OOOOO", &objects[0], &objects[1], &objects[2], &objects[3], &objects[4])) {
        return nullptr;
    }
    auto* client = joint_cpp(self);
    if (!client) return nullptr;
    const auto count = client->getJointCount();
    std::vector<float> values[5];
    try {
        for (auto& field : values) field.resize(count);
    } catch (const std::bad_alloc&) {
        return PyErr_NoMemory();
    }
    constexpr bool report_size = false;
    constexpr const char* names[] = {"kp", "pos", "kd", "vel", "tff"};
    for (size_t i = 0; i < 5; ++i) {
        if (!sequence_to_joint_array(objects[i], names[i], &values[i], report_size)) {
            if (PyErr_Occurred()) return nullptr;
            Py_RETURN_FALSE;
        }
    }
    // Converting a Python number can reinitialize this SDK object.
    auto* cpp = joint_cpp(self);
    return cpp ? py_bool(cpp->setJointCommand(values[0], values[1], values[2], values[3], values[4])) : nullptr;
}

PyObject* joint_set_array(PyObject* self,
                          PyObject* args,
                          const char* name,
                          bool (JointLevelControl::*setter)(const std::array<float, 12>&)) {
    PyObject* values_obj = nullptr;
    if (!PyArg_ParseTuple(args, "O", &values_obj)) {
        return nullptr;
    }
    std::array<float, 12> values{};
    if (!sequence_to_joint_array(values_obj, name, &values)) {
        return nullptr;
    }
    auto* cpp = joint_cpp(self);
    return cpp ? py_bool((cpp->*setter)(values)) : nullptr;
}

PyObject* joint_set_joint_state_upload_port(PyObject* self, PyObject* args) {
    uint16_t port = 0;
    if (!parse_u16(args, "port", &port)) return nullptr;
    auto* cpp = joint_cpp(self);
    if (!cpp) return nullptr;
    cpp->setJointStateUploadPort(port);
    Py_RETURN_NONE;
}

PyObject* joint_set_joint_kp(PyObject* self, PyObject* args) {
    return joint_set_array(self, args, "kp", &JointLevelControl::setJointKp);
}

PyObject* joint_set_joint_position(PyObject* self, PyObject* args) {
    return joint_set_array(self, args, "pos", &JointLevelControl::setJointPosition);
}

PyObject* joint_set_joint_kd(PyObject* self, PyObject* args) {
    return joint_set_array(self, args, "kd", &JointLevelControl::setJointKd);
}

PyObject* joint_set_joint_velocity(PyObject* self, PyObject* args) {
    return joint_set_array(self, args, "vel", &JointLevelControl::setJointVelocity);
}

PyObject* joint_set_joint_torque_feed_forward(PyObject* self, PyObject* args) {
    return joint_set_array(self, args, "tff", &JointLevelControl::setJointTorqueFeedForward);
}

PyObject* joint_set_zero_joint_command(PyObject* self, PyObject*) {
    JointLevelControl* cpp = joint_cpp(self);
    if (!cpp) {
        return nullptr;
    }
    return py_bool(cpp->setZeroJointCommand());
}

#define JOINT_FLOAT_ARRAY_METHOD(py_name, cpp_name, count)           \
    PyObject* py_name(PyObject* self, PyObject*) {                   \
        return joint_float_array(self, &JointLevelControl::cpp_name, count); \
    }

JOINT_FLOAT_ARRAY_METHOD(joint_get_joint_position_high_rate, getJointPositionHighRate, 12)
JOINT_FLOAT_ARRAY_METHOD(joint_get_joint_velocity_high_rate, getJointVelocityHighRate, 12)
JOINT_FLOAT_ARRAY_METHOD(joint_get_joint_torque_high_rate, getJointTorqueHighRate, 12)
JOINT_FLOAT_ARRAY_METHOD(joint_get_imu_rpy_high_rate, getImuRpyHighRate, 3)
JOINT_FLOAT_ARRAY_METHOD(joint_get_imu_quat_high_rate, getImuQuatHighRate, 4)
JOINT_FLOAT_ARRAY_METHOD(joint_get_imu_acc_high_rate, getImuAccHighRate, 3)
JOINT_FLOAT_ARRAY_METHOD(joint_get_imu_omega_high_rate, getImuOmegaHighRate, 3)

PyObject* joint_get_joint_state_timestamp_high_rate(PyObject* self, PyObject*) {
    JointLevelControl* cpp = joint_cpp(self);
    if (!cpp) {
        return nullptr;
    }
    float value = 0.0f;
    if (!cpp->getJointStateTimestampHighRate(&value)) {
        Py_RETURN_NONE;
    }
    return PyFloat_FromDouble(value);
}

PyObject* joint_get_joint_state_seq_high_rate(PyObject* self, PyObject*) {
    JointLevelControl* cpp = joint_cpp(self);
    if (!cpp) {
        return nullptr;
    }
    uint32_t value = 0;
    if (!cpp->getJointStateSeqHighRate(&value)) {
        Py_RETURN_NONE;
    }
    return PyLong_FromUnsignedLong(value);
}

#define METHOD(name, func, flags, doc) \
    {name, reinterpret_cast<PyCFunction>(func), flags, doc}

PyMethodDef StateMethods[] = {
    {"__enter__", reinterpret_cast<PyCFunction>(state_enter), METH_NOARGS, nullptr},
    {"__exit__", reinterpret_cast<PyCFunction>(state_exit), METH_VARARGS, nullptr},
    {"connect", reinterpret_cast<PyCFunction>(state_connect), METH_NOARGS, nullptr},
    {"disconnect", reinterpret_cast<PyCFunction>(state_disconnect), METH_NOARGS, nullptr},
    {"isConnected", reinterpret_cast<PyCFunction>(state_is_connected), METH_NOARGS, nullptr},
    METHOD("setRobotIp", state_set_robot_ip, METH_VARARGS, nullptr),
    METHOD("setRobotStateUploadPort", state_set_robot_state_upload_port, METH_VARARGS, nullptr),
    METHOD("setRobotStateUploadRate", state_set_robot_state_upload_rate, METH_VARARGS, nullptr),
    METHOD("setTcpLocalPort", state_set_tcp_local_port, METH_VARARGS, nullptr),
    METHOD("setSessionId", state_set_session_id, METH_VARARGS, nullptr),
    METHOD("getRobotVersion", state_get_robot_version, METH_NOARGS, nullptr),
    METHOD("getRobotSerialNumber", state_get_robot_serial_number, METH_NOARGS, "Return the whole-robot SN, or None before identity is available."),
    METHOD("getControlMode", state_get_control_mode, METH_NOARGS, "Return a ControlMode integer, or None when feedback is unavailable."),
    METHOD("getRobotModel", state_get_robot_model, METH_NOARGS, "Return a RobotModel integer, or None before identity is available."),
    METHOD("getWifiStatus", state_get_wifi_status, METH_NOARGS, "Return the latest 1 Hz robot wlan0 snapshot, or None when unavailable or at least 3 seconds old. monotonic_timestamp_ms is the robot sample time. Signal quality (%), RSSI (dBm) and unix_timestamp_ms are optional."),
    METHOD("getJointStates", state_get_joint_states, METH_NOARGS, "Return a fresh N-axis joint snapshot with IDs and optional position/velocity/torque, or None."),
    METHOD("getJointTemperatures", state_get_joint_temperatures, METH_NOARGS, "Return a fresh dynamic temperature snapshot with joint IDs and optional Celsius readings, or None when unavailable or stale."),
    METHOD("getJointPosition", state_get_joint_position, METH_NOARGS, nullptr),
    METHOD("getJointVelocity", state_get_joint_velocity, METH_NOARGS, nullptr),
    METHOD("getJointTorque", state_get_joint_torque, METH_NOARGS, nullptr),
    METHOD("getImuRpy", state_get_imu_rpy, METH_NOARGS, nullptr),
    METHOD("getImuQuat", state_get_imu_quat, METH_NOARGS, nullptr),
    METHOD("getImuAcc", state_get_imu_acc, METH_NOARGS, nullptr),
    METHOD("getImuOmega", state_get_imu_omega, METH_NOARGS, nullptr),
    METHOD("getLegOdom", state_get_leg_odom, METH_NOARGS, nullptr),
    METHOD("getMotorTemperature", state_get_motor_temperature, METH_NOARGS, nullptr),
    METHOD("getDriverTemperature", state_get_driver_temperature, METH_NOARGS, nullptr),
    METHOD("getCurrentMotionState", state_get_current_motion_state, METH_NOARGS, nullptr),
    METHOD("getCurrentGait", state_get_current_gait, METH_NOARGS, nullptr),
    METHOD("getLastMotionState", state_get_last_motion_state, METH_NOARGS, nullptr),
    METHOD("getLastGait", state_get_last_gait, METH_NOARGS, nullptr),
    METHOD("getSubGait", state_get_sub_gait, METH_NOARGS, nullptr),
    METHOD("getMaxVelocity", state_get_max_velocity, METH_NOARGS, nullptr),
    METHOD("getBatteryLevel", state_get_battery_level, METH_NOARGS, nullptr),
    METHOD("getChargerIn1", state_get_charger_in1, METH_NOARGS, "Return 0 (removed), 1 (inserted), or None before feedback arrives."),
    METHOD("getChargerIn2", state_get_charger_in2, METH_NOARGS, "Return 0 (removed), 1 (inserted), or None before feedback arrives."),
    METHOD("getHardEstop", state_get_hard_estop, METH_NOARGS, "Return 1 while the hard estop switch is pressed (all joints unpowered), 0 when released, or None before feedback arrives."),
    METHOD("getFaultState", state_get_fault_state, METH_NOARGS, "Return the full active-fault snapshot from the 1 Hz fault channel as {'entry_count': int, 'truncated': bool, 'entries': [{'code': int, 'occurred_t_ms': int}]}, or None before the robot sends a fault packet. entries are sorted severity-descending, entries[0] being the top-priority fault. Requires robot firmware that publishes the channel; count=0 snapshots arrive while fault-free."),
    METHOD("getBatteryCurrent", state_get_battery_current, METH_NOARGS, nullptr),
    METHOD("getJointStateTimestamp", state_get_joint_state_timestamp, METH_NOARGS, nullptr),
    METHOD("getImuTimestamp", state_get_imu_timestamp, METH_NOARGS, nullptr),
    METHOD("getOdometryTimestamp", state_get_odometry_timestamp, METH_NOARGS, nullptr),
    METHOD("getMotionStateTimestamp", state_get_motion_state_timestamp, METH_NOARGS, nullptr),
    METHOD("getBatteryTimestamp", state_get_battery_timestamp, METH_NOARGS, nullptr),
    METHOD("getFaultTimestamp", state_get_fault_timestamp, METH_NOARGS, nullptr),
    {nullptr, nullptr, 0, nullptr},
};

PyMethodDef MotionMethods[] = {
    {"__enter__", reinterpret_cast<PyCFunction>(state_enter), METH_NOARGS, nullptr},
    {"__exit__", reinterpret_cast<PyCFunction>(state_exit), METH_VARARGS, nullptr},
    {"connect", reinterpret_cast<PyCFunction>(state_connect), METH_NOARGS, nullptr},
    {"disconnect", reinterpret_cast<PyCFunction>(state_disconnect), METH_NOARGS, nullptr},
    {"isConnected", reinterpret_cast<PyCFunction>(state_is_connected), METH_NOARGS, nullptr},
    METHOD("setRobotIp", state_set_robot_ip, METH_VARARGS, nullptr),
    METHOD("setRobotStateUploadPort", state_set_robot_state_upload_port, METH_VARARGS, nullptr),
    METHOD("setRobotStateUploadRate", state_set_robot_state_upload_rate, METH_VARARGS, nullptr),
    METHOD("setTcpLocalPort", state_set_tcp_local_port, METH_VARARGS, nullptr),
    METHOD("setSessionId", state_set_session_id, METH_VARARGS, nullptr),
    METHOD("getRobotVersion", state_get_robot_version, METH_NOARGS, nullptr),
    METHOD("getRobotSerialNumber", state_get_robot_serial_number, METH_NOARGS, "Return the whole-robot SN, or None before identity is available."),
    METHOD("getControlMode", state_get_control_mode, METH_NOARGS, "Return a ControlMode integer, or None when feedback is unavailable."),
    METHOD("getRobotModel", state_get_robot_model, METH_NOARGS, "Return a RobotModel integer, or None before identity is available."),
    METHOD("getWifiStatus", state_get_wifi_status, METH_NOARGS, "Return the latest 1 Hz robot wlan0 snapshot, or None when unavailable or at least 3 seconds old. monotonic_timestamp_ms is the robot sample time. Signal quality (%), RSSI (dBm) and unix_timestamp_ms are optional."),
    METHOD("getJointStates", state_get_joint_states, METH_NOARGS, "Return a fresh N-axis joint snapshot with IDs and optional position/velocity/torque, or None."),
    METHOD("getJointTemperatures", state_get_joint_temperatures, METH_NOARGS, "Return a fresh dynamic temperature snapshot with joint IDs and optional Celsius readings, or None when unavailable or stale."),
    METHOD("getJointPosition", state_get_joint_position, METH_NOARGS, nullptr),
    METHOD("getJointVelocity", state_get_joint_velocity, METH_NOARGS, nullptr),
    METHOD("getJointTorque", state_get_joint_torque, METH_NOARGS, nullptr),
    METHOD("getImuRpy", state_get_imu_rpy, METH_NOARGS, nullptr),
    METHOD("getImuQuat", state_get_imu_quat, METH_NOARGS, nullptr),
    METHOD("getImuAcc", state_get_imu_acc, METH_NOARGS, nullptr),
    METHOD("getImuOmega", state_get_imu_omega, METH_NOARGS, nullptr),
    METHOD("getLegOdom", state_get_leg_odom, METH_NOARGS, nullptr),
    METHOD("getMotorTemperature", state_get_motor_temperature, METH_NOARGS, nullptr),
    METHOD("getDriverTemperature", state_get_driver_temperature, METH_NOARGS, nullptr),
    METHOD("getCurrentMotionState", state_get_current_motion_state, METH_NOARGS, nullptr),
    METHOD("getCurrentGait", state_get_current_gait, METH_NOARGS, nullptr),
    METHOD("getLastMotionState", state_get_last_motion_state, METH_NOARGS, nullptr),
    METHOD("getLastGait", state_get_last_gait, METH_NOARGS, nullptr),
    METHOD("getSubGait", state_get_sub_gait, METH_NOARGS, nullptr),
    METHOD("getMaxVelocity", state_get_max_velocity, METH_NOARGS, nullptr),
    METHOD("getBatteryLevel", state_get_battery_level, METH_NOARGS, nullptr),
    METHOD("getChargerIn1", state_get_charger_in1, METH_NOARGS, "Return 0 (removed), 1 (inserted), or None before feedback arrives."),
    METHOD("getChargerIn2", state_get_charger_in2, METH_NOARGS, "Return 0 (removed), 1 (inserted), or None before feedback arrives."),
    METHOD("getHardEstop", state_get_hard_estop, METH_NOARGS, "Return 1 while the hard estop switch is pressed (all joints unpowered), 0 when released, or None before feedback arrives."),
    METHOD("getFaultState", state_get_fault_state, METH_NOARGS, "Return the full active-fault snapshot from the 1 Hz fault channel as {'entry_count': int, 'truncated': bool, 'entries': [{'code': int, 'occurred_t_ms': int}]}, or None before the robot sends a fault packet. entries are sorted severity-descending, entries[0] being the top-priority fault. Requires robot firmware that publishes the channel; count=0 snapshots arrive while fault-free."),
    METHOD("getBatteryCurrent", state_get_battery_current, METH_NOARGS, nullptr),
    METHOD("getJointStateTimestamp", state_get_joint_state_timestamp, METH_NOARGS, nullptr),
    METHOD("getImuTimestamp", state_get_imu_timestamp, METH_NOARGS, nullptr),
    METHOD("getOdometryTimestamp", state_get_odometry_timestamp, METH_NOARGS, nullptr),
    METHOD("getMotionStateTimestamp", state_get_motion_state_timestamp, METH_NOARGS, nullptr),
    METHOD("getBatteryTimestamp", state_get_battery_timestamp, METH_NOARGS, nullptr),
    METHOD("getFaultTimestamp", state_get_fault_timestamp, METH_NOARGS, nullptr),
    METHOD("setMotionCommandRate", motion_set_motion_command_rate, METH_VARARGS, nullptr),
    METHOD("setControlMode", motion_set_control_mode, METH_O,
           "Request a velocity source for the active motion session and return the device-confirmed result."),
    METHOD("setVelocityControlFlag", motion_set_velocity_control_flag, METH_VARARGS,
           "Deprecated: use setControlMode(ControlMode.Navigator or ControlMode.RemoteControl)."),
    METHOD("setZeroPositionsFlag", motion_set_zero_positions_flag, METH_NOARGS, nullptr),
    METHOD("setWalk", motion_set_walk, METH_NOARGS, nullptr),
    METHOD("setTrotRun", motion_set_trot_run, METH_NOARGS, "Select BPX-Pro medium-speed gait (15); unsupported on BPW and BPW-Auto."),
    METHOD("setRunning", motion_set_running, METH_NOARGS, nullptr),
    METHOD("setTumbler", motion_set_tumbler, METH_NOARGS,
           "BPX/BPX-Pro self-righting request from LyingDown; True means sent, not completed."),
    METHOD("setPoseTracking", motion_set_pose_tracking, METH_NOARGS,
           "Request pose tracking with zero axes; True means sent. Wait for gait feedback before nonzero input."),
    METHOD("setPose", motion_set_pose, METH_VARARGS,
           "Send four normalized inputs (x, y, z, r), each in [-1, 1]; r is yaw. Requires setPoseTracking()."),
    METHOD("setLeftFlip", motion_set_left_flip, METH_NOARGS, nullptr),
    METHOD("setRightFlip", motion_set_right_flip, METH_NOARGS, nullptr),
    METHOD("setUpJump", motion_set_up_jump, METH_NOARGS, "Request one BPX jump."),
    METHOD("setFrontJump", motion_set_front_jump, METH_NOARGS, "Request one BPX jump."),
    METHOD("setBackJump", motion_set_back_jump, METH_NOARGS, "Request one BPX jump."),
    METHOD("setLeftJump", motion_set_left_jump, METH_NOARGS, "Request one BPX jump."),
    METHOD("setRightJump", motion_set_right_jump, METH_NOARGS, "Request one BPX jump."),
    METHOD("setBipedal", motion_set_bipedal, METH_NOARGS, nullptr),
    METHOD("setInvBipedal", motion_set_inv_bipedal, METH_NOARGS, nullptr),
    METHOD("setPronk", motion_set_pronk, METH_NOARGS, nullptr),
    METHOD("setPace", motion_set_pace, METH_NOARGS, nullptr),
    METHOD("setBound", motion_set_bound, METH_NOARGS, nullptr),
    METHOD("setVelocity", motion_set_velocity, METH_VARARGS, nullptr),
    METHOD("setStandUp", motion_set_stand_up, METH_NOARGS, nullptr),
    METHOD("setSitDown", motion_set_sit_down, METH_NOARGS, nullptr),
    METHOD("setChargingSitDown", motion_set_charging_sit_down, METH_NOARGS,
           "Request charging sit-down; True means sent, not completed. Read motion-state feedback for progress."),
    METHOD("setCarryMode", motion_set_carry_mode, METH_VARARGS,
           "Enable or disable carry mode (joint locking) on BPX, BPX-Pro, BPW, and BPW-Auto; False when disconnected or unsupported by robot firmware, True means sent."),
    METHOD("setDamping", motion_set_damping, METH_NOARGS, nullptr),
    {nullptr, nullptr, 0, nullptr},
};

PyMethodDef JointMethods[] = {
    {"__enter__", reinterpret_cast<PyCFunction>(state_enter), METH_NOARGS, nullptr},
    {"__exit__", reinterpret_cast<PyCFunction>(state_exit), METH_VARARGS, nullptr},
    {"connect", reinterpret_cast<PyCFunction>(state_connect), METH_NOARGS, nullptr},
    {"disconnect", reinterpret_cast<PyCFunction>(state_disconnect), METH_NOARGS, nullptr},
    {"isConnected", reinterpret_cast<PyCFunction>(state_is_connected), METH_NOARGS, nullptr},
    METHOD("setRobotIp", state_set_robot_ip, METH_VARARGS, nullptr),
    METHOD("setRobotStateUploadPort", state_set_robot_state_upload_port, METH_VARARGS, nullptr),
    METHOD("setRobotStateUploadRate", state_set_robot_state_upload_rate, METH_VARARGS, nullptr),
    METHOD("setTcpLocalPort", state_set_tcp_local_port, METH_VARARGS, nullptr),
    METHOD("setSessionId", state_set_session_id, METH_VARARGS, nullptr),
    METHOD("getRobotVersion", state_get_robot_version, METH_NOARGS, nullptr),
    METHOD("getRobotSerialNumber", state_get_robot_serial_number, METH_NOARGS, "Return the whole-robot SN, or None before identity is available."),
    METHOD("getControlMode", state_get_control_mode, METH_NOARGS, "Return a ControlMode integer, or None when feedback is unavailable."),
    METHOD("getRobotModel", state_get_robot_model, METH_NOARGS, "Return a RobotModel integer, or None before identity is available."),
    METHOD("getWifiStatus", state_get_wifi_status, METH_NOARGS, "Return the latest 1 Hz robot wlan0 snapshot, or None when unavailable or at least 3 seconds old. monotonic_timestamp_ms is the robot sample time. Signal quality (%), RSSI (dBm) and unix_timestamp_ms are optional."),
    METHOD("getJointStates", state_get_joint_states, METH_NOARGS, "Return a fresh N-axis joint snapshot with IDs and optional position/velocity/torque, or None."),
    METHOD("getJointTemperatures", state_get_joint_temperatures, METH_NOARGS, "Return a fresh dynamic temperature snapshot with joint IDs and optional Celsius readings, or None when unavailable or stale."),
    METHOD("getJointPosition", state_get_joint_position, METH_NOARGS, nullptr),
    METHOD("getJointVelocity", state_get_joint_velocity, METH_NOARGS, nullptr),
    METHOD("getJointTorque", state_get_joint_torque, METH_NOARGS, nullptr),
    METHOD("getImuRpy", state_get_imu_rpy, METH_NOARGS, nullptr),
    METHOD("getImuQuat", state_get_imu_quat, METH_NOARGS, nullptr),
    METHOD("getImuAcc", state_get_imu_acc, METH_NOARGS, nullptr),
    METHOD("getImuOmega", state_get_imu_omega, METH_NOARGS, nullptr),
    METHOD("getLegOdom", state_get_leg_odom, METH_NOARGS, nullptr),
    METHOD("getMotorTemperature", state_get_motor_temperature, METH_NOARGS, nullptr),
    METHOD("getDriverTemperature", state_get_driver_temperature, METH_NOARGS, nullptr),
    METHOD("getCurrentMotionState", state_get_current_motion_state, METH_NOARGS, nullptr),
    METHOD("getCurrentGait", state_get_current_gait, METH_NOARGS, nullptr),
    METHOD("getLastMotionState", state_get_last_motion_state, METH_NOARGS, nullptr),
    METHOD("getLastGait", state_get_last_gait, METH_NOARGS, nullptr),
    METHOD("getSubGait", state_get_sub_gait, METH_NOARGS, nullptr),
    METHOD("getMaxVelocity", state_get_max_velocity, METH_NOARGS, nullptr),
    METHOD("getBatteryLevel", state_get_battery_level, METH_NOARGS, nullptr),
    METHOD("getChargerIn1", state_get_charger_in1, METH_NOARGS, "Return 0 (removed), 1 (inserted), or None before feedback arrives."),
    METHOD("getChargerIn2", state_get_charger_in2, METH_NOARGS, "Return 0 (removed), 1 (inserted), or None before feedback arrives."),
    METHOD("getHardEstop", state_get_hard_estop, METH_NOARGS, "Return 1 while the hard estop switch is pressed (all joints unpowered), 0 when released, or None before feedback arrives."),
    METHOD("getFaultState", state_get_fault_state, METH_NOARGS, "Return the full active-fault snapshot from the 1 Hz fault channel as {'entry_count': int, 'truncated': bool, 'entries': [{'code': int, 'occurred_t_ms': int}]}, or None before the robot sends a fault packet. entries are sorted severity-descending, entries[0] being the top-priority fault. Requires robot firmware that publishes the channel; count=0 snapshots arrive while fault-free."),
    METHOD("getBatteryCurrent", state_get_battery_current, METH_NOARGS, nullptr),
    METHOD("getJointStateTimestamp", state_get_joint_state_timestamp, METH_NOARGS, nullptr),
    METHOD("getImuTimestamp", state_get_imu_timestamp, METH_NOARGS, nullptr),
    METHOD("getOdometryTimestamp", state_get_odometry_timestamp, METH_NOARGS, nullptr),
    METHOD("getMotionStateTimestamp", state_get_motion_state_timestamp, METH_NOARGS, nullptr),
    METHOD("getBatteryTimestamp", state_get_battery_timestamp, METH_NOARGS, nullptr),
    METHOD("getFaultTimestamp", state_get_fault_timestamp, METH_NOARGS, nullptr),
    METHOD("setJointStateUploadPort", joint_set_joint_state_upload_port, METH_VARARGS, nullptr),
    METHOD("recoverJointControl", joint_recover_control, METH_VARARGS, "Wait for fresh Developing feedback and send a zero frame."),
    METHOD("getJointCount", joint_count, METH_NOARGS, "Number of ready command slots, or zero."),
    METHOD("setJointCommand", joint_set_joint_command, METH_VARARGS, nullptr),
    METHOD("setJointKp", joint_set_joint_kp, METH_VARARGS, nullptr),
    METHOD("setJointPosition", joint_set_joint_position, METH_VARARGS, nullptr),
    METHOD("setJointKd", joint_set_joint_kd, METH_VARARGS, nullptr),
    METHOD("setJointVelocity", joint_set_joint_velocity, METH_VARARGS, nullptr),
    METHOD("setJointTorqueFeedForward", joint_set_joint_torque_feed_forward, METH_VARARGS, nullptr),
    METHOD("setZeroJointCommand", joint_set_zero_joint_command, METH_NOARGS, nullptr),
    METHOD("getJointPositionHighRate", joint_get_joint_position_high_rate, METH_NOARGS, nullptr),
    METHOD("getJointVelocityHighRate", joint_get_joint_velocity_high_rate, METH_NOARGS, nullptr),
    METHOD("getJointTorqueHighRate", joint_get_joint_torque_high_rate, METH_NOARGS, nullptr),
    METHOD("getImuRpyHighRate", joint_get_imu_rpy_high_rate, METH_NOARGS, nullptr),
    METHOD("getImuQuatHighRate", joint_get_imu_quat_high_rate, METH_NOARGS, nullptr),
    METHOD("getImuAccHighRate", joint_get_imu_acc_high_rate, METH_NOARGS, nullptr),
    METHOD("getImuOmegaHighRate", joint_get_imu_omega_high_rate, METH_NOARGS, nullptr),
    METHOD("getJointStateTimestampHighRate", joint_get_joint_state_timestamp_high_rate, METH_NOARGS, nullptr),
    METHOD("getJointStateSeqHighRate", joint_get_joint_state_seq_high_rate, METH_NOARGS, nullptr),
    {nullptr, nullptr, 0, nullptr},
};

int ready_type(PyTypeObject* type,
               const char* name,
               Py_ssize_t basicsize,
               destructor dealloc,
               initproc init,
               newfunc new_func,
               PyMethodDef* methods,
               const char* doc) {
    type->tp_name = name;
    type->tp_basicsize = basicsize;
    type->tp_itemsize = 0;
    type->tp_dealloc = dealloc;
    type->tp_flags = Py_TPFLAGS_DEFAULT;
    type->tp_doc = doc;
    type->tp_methods = methods;
    type->tp_init = init;
    type->tp_new = new_func;
    return PyType_Ready(type);
}

int add_int_constant(PyObject* module, const char* name, long value) {
    return PyModule_AddIntConstant(module, name, value);
}

PyModuleDef ModuleDef = {
    PyModuleDef_HEAD_INIT,
    "_mirrorme_robot_sdk",
    "Python bindings for MirrorMe Robot SDK.",
    -1,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
};

}  // namespace

PyMODINIT_FUNC PyInit__mirrorme_robot_sdk() {
    if (ready_type(&RequestRobotStateType,
                   "mirrorme_robot_sdk.RequestRobotState",
                   sizeof(RequestRobotStateObject),
                   reinterpret_cast<destructor>(request_dealloc),
                   reinterpret_cast<initproc>(request_init),
                   request_new,
                   StateMethods,
                   "BPX robot state query client") < 0) {
        return nullptr;
    }
    MotionLevelControlType.tp_base = &RequestRobotStateType;
    if (ready_type(&MotionLevelControlType,
                   "mirrorme_robot_sdk.MotionLevelControl",
                   sizeof(MotionLevelControlObject),
                   reinterpret_cast<destructor>(motion_dealloc),
                   reinterpret_cast<initproc>(motion_init),
                   motion_new,
                   MotionMethods,
                   "BPX motion-level control client") < 0) {
        return nullptr;
    }
    JointLevelControlType.tp_base = &RequestRobotStateType;
    if (ready_type(&JointLevelControlType,
                   "mirrorme_robot_sdk.JointLevelControl",
                   sizeof(JointLevelControlObject),
                   reinterpret_cast<destructor>(joint_dealloc),
                   reinterpret_cast<initproc>(joint_init),
                   joint_new,
                   JointMethods,
                   "BPX joint-level control client") < 0) {
        return nullptr;
    }

    PyObject* module = PyModule_Create(&ModuleDef);
    if (!module) {
        return nullptr;
    }

    Py_INCREF(&RequestRobotStateType);
    Py_INCREF(&MotionLevelControlType);
    Py_INCREF(&JointLevelControlType);
    if (PyModule_AddObject(module, "RequestRobotState", reinterpret_cast<PyObject*>(&RequestRobotStateType)) < 0 ||
        PyModule_AddObject(module, "MotionLevelControl", reinterpret_cast<PyObject*>(&MotionLevelControlType)) < 0 ||
        PyModule_AddObject(module, "JointLevelControl", reinterpret_cast<PyObject*>(&JointLevelControlType)) < 0) {
        Py_DECREF(module);
        return nullptr;
    }

    PyModule_AddStringConstant(module, "__version__", MIRRORME_ROBOT_SDK_PROJECT_VERSION);
    PyModule_AddStringConstant(module, "DEFAULT_SERVER_IP", mirrorme_robot_sdk::DEFAULT_SERVER_IP);
    add_int_constant(module, "DEFAULT_CLIENT_ROBOT_STATE_UDP_PORT", mirrorme_robot_sdk::DEFAULT_CLIENT_ROBOT_STATE_UDP_PORT);
    add_int_constant(module, "DEFAULT_CLIENT_JOINT_STATE_UDP_PORT", mirrorme_robot_sdk::DEFAULT_CLIENT_JOINT_STATE_UDP_PORT);
    add_int_constant(module, "JOINT_COUNT", mirrorme_robot_sdk::kJointCount);

    add_int_constant(module, "MOTION_STATE_LYING_DOWN", static_cast<long>(mirrorme_robot_sdk::MotionState::LyingDown));
    add_int_constant(module, "MOTION_STATE_STANDING_UP", static_cast<long>(mirrorme_robot_sdk::MotionState::StandingUp));
    add_int_constant(module, "MOTION_STATE_PASSIVE", static_cast<long>(mirrorme_robot_sdk::MotionState::Passive));
    add_int_constant(module, "MOTION_STATE_SIT_DOWN", static_cast<long>(mirrorme_robot_sdk::MotionState::SitDown));
    add_int_constant(module, "MOTION_STATE_JOINT_LOCKING", static_cast<long>(mirrorme_robot_sdk::MotionState::JointLocking));
    add_int_constant(module, "MOTION_STATE_CHARGING_SIT_DOWN", static_cast<long>(mirrorme_robot_sdk::MotionState::ChargingSitDown));
    add_int_constant(module, "MOTION_STATE_DEVELOPING", static_cast<long>(mirrorme_robot_sdk::MotionState::Developing));
    add_int_constant(module, "MOTION_STATE_MOTION", static_cast<long>(mirrorme_robot_sdk::MotionState::Motion));

    add_int_constant(module, "MOTION_GAIT_WALK", static_cast<long>(mirrorme_robot_sdk::MotionGait::Walk));
    add_int_constant(module, "MOTION_GAIT_TROT_RUN", static_cast<long>(mirrorme_robot_sdk::MotionGait::TrotRun));
    add_int_constant(module, "MOTION_GAIT_BIPEDAL", static_cast<long>(mirrorme_robot_sdk::MotionGait::Bipedal));
    add_int_constant(module, "MOTION_GAIT_FLIP", static_cast<long>(mirrorme_robot_sdk::MotionGait::Flip));
    add_int_constant(module, "MOTION_GAIT_WALK_PHASE", static_cast<long>(mirrorme_robot_sdk::MotionGait::WalkPhase));
    add_int_constant(module, "MOTION_GAIT_POSE_TRACKING", static_cast<long>(mirrorme_robot_sdk::MotionGait::PoseTracking));
    add_int_constant(module, "MOTION_GAIT_RUNNING", static_cast<long>(mirrorme_robot_sdk::MotionGait::Running));
    add_int_constant(module, "MOTION_GAIT_TUMBLER", static_cast<long>(mirrorme_robot_sdk::MotionGait::Tumbler));
    add_int_constant(module, "MOTION_GAIT_JUMP", static_cast<long>(mirrorme_robot_sdk::MotionGait::Jump));
    add_int_constant(module, "CONTROL_MODE_UNKNOWN", static_cast<long>(mirrorme_robot_sdk::ControlMode::Unknown));
    add_int_constant(module, "CONTROL_MODE_REMOTE_CONTROL", static_cast<long>(mirrorme_robot_sdk::ControlMode::RemoteControl));
    add_int_constant(module, "CONTROL_MODE_NAVIGATOR", static_cast<long>(mirrorme_robot_sdk::ControlMode::Navigator));
    add_int_constant(module, "CONTROL_MODE_SWITCH_SUCCESS",
                     static_cast<long>(ControlModeSwitchResult::Success));
    add_int_constant(module, "CONTROL_MODE_SWITCH_UNSUPPORTED",
                     static_cast<long>(ControlModeSwitchResult::Unsupported));
    add_int_constant(module, "CONTROL_MODE_SWITCH_INVALID_MODE",
                     static_cast<long>(ControlModeSwitchResult::InvalidMode));
    add_int_constant(module, "CONTROL_MODE_SWITCH_NOT_CONNECTED",
                     static_cast<long>(ControlModeSwitchResult::NotConnected));
    add_int_constant(module, "CONTROL_MODE_SWITCH_REJECTED",
                     static_cast<long>(ControlModeSwitchResult::Rejected));
    add_int_constant(module, "CONTROL_MODE_SWITCH_TIMEOUT",
                     static_cast<long>(ControlModeSwitchResult::Timeout));
    add_int_constant(module, "CONTROL_MODE_SWITCH_BUSY",
                     static_cast<long>(ControlModeSwitchResult::Busy));
    add_int_constant(module, "ROBOT_MODEL_UNKNOWN", static_cast<long>(mirrorme_robot_sdk::RobotModel::Unknown));
    add_int_constant(module, "ROBOT_MODEL_BPX", static_cast<long>(mirrorme_robot_sdk::RobotModel::BPX));
    add_int_constant(module, "ROBOT_MODEL_BPX_PRO", static_cast<long>(mirrorme_robot_sdk::RobotModel::BPXPro));
    add_int_constant(module, "ROBOT_MODEL_BPW", static_cast<long>(mirrorme_robot_sdk::RobotModel::BPW));
    add_int_constant(module, "ROBOT_MODEL_BPW_AUTO", static_cast<long>(mirrorme_robot_sdk::RobotModel::BPWAuto));


    return module;
}
