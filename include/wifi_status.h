#pragma once

#include <cstdint>
#include <optional>
#include <string>

namespace mirrorme_robot_sdk {

// Current Wi-Fi station (wlan0) on the robot, independent of the SDK link.
struct WifiStatus {
    // Unknown when the connection state could not be read.
    std::optional<bool> connected;
    std::optional<std::string> ssid;           // Current network, UTF-8.
    std::optional<std::string> ipv4_address;   // First interface IPv4, even if disconnected.
    std::optional<uint8_t> signal_quality;     // Percent, 0..100.
    std::optional<int16_t> rssi_dbm;           // Driver-reported RSSI in dBm, when available.
    uint64_t monotonic_timestamp_ms = 0;       // Robot monotonic sample time.
    uint64_t age_ms = 0;                       // SDK monotonic time since receipt.
    // Robot wall clock at sampling, milliseconds since 1970-01-01 UTC.
    // May jump on clock corrections. Absent with older firmware or no clock reading.
    std::optional<uint64_t> unix_timestamp_ms;
};

}  // namespace mirrorme_robot_sdk
