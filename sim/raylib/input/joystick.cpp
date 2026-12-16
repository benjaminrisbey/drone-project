#include "input/joystick.hpp"

#include <sim/radio.hpp>

#include <raylib.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <string_view>

namespace sim {

namespace {

constexpr int kMaxGamepads = 4;
constexpr int kMaxAxes = 8;

// Which axis is which stick or switch: the Boxer's over USB, with axes 0-3 the sticks (roll,
// pitch, throttle, yaw), 4 ARM (switch SA) and 5 MODE (switch SB). The Bluetooth line in
// kBoxerMapping puts that joystick's axes in the same order.
constexpr AxisLayout kLayout{};

// raylib only reports joysticks it has an SDL-style "gamepad mapping" for, and the Boxer is
// not in its built-in list (without one every axis reads 0, and axes 4 and 5 read -1).
// This maps the radio's raw axes straight through, so raylib axis N is radio axis N.
// The first field is the joystick's GUID: bus, vendor 0x1209, product 0x4f54 and
// version 0x0111, each little-endian. The version tracks the EdgeTX firmware, so a
// firmware update can change it; check `cat /proc/bus/input/devices` if axes go dead again.
//
// The second line is the same radio over Bluetooth, through its ExpressLRS module's BLE
// Joystick mode: bus 0x0005, vendor 0xe502, product 0xbbab, version 0x1001 (the ExpressLRS
// firmware's). Its axes come in another order (roll, pitch, ARM, throttle, yaw, MODE), so the
// line puts them back in the USB order and the same layout works for both.
constexpr const char* kBoxerMapping =
    "0300000009120000544f000011010000,RadioMaster Boxer,"
    "leftx:a0,lefty:a1,rightx:a2,righty:a3,lefttrigger:a4,righttrigger:a5,platform:Linux,\n"
    "0500000002e50000abbb000001100000,ExpressLRS Joystick,"
    "leftx:a0,lefty:a1,rightx:a3,righty:a4,lefttrigger:a2,righttrigger:a5,platform:Linux,";

// True for a "joystick" that is really part of the laptop. raylib lists some keyboards' media keys
// and some touchpads as gamepads: on the HP OMEN, "PRiMAX HP OMEN 17 KBM Consumer Control" comes
// first and an ELAN "Touchpad" second, so the radio comes after them and was never read.
bool is_laptop_input(const char* name) {
    if (name == nullptr) {
        return false;
    }
    const std::string_view n{name};
    constexpr std::array<std::string_view, 7> kWords{
        "Consumer Control", "System Control", "Wireless Radio Control",
        "Keyboard",         "Keypad",         "Mouse",
        "Touchpad"};
    return std::ranges::any_of(
        kWords, [n](std::string_view word) { return n.find(word) != std::string_view::npos; });
}

// True for a joystick whose name says it's the radio: the Boxer over USB, or its ExpressLRS
// module's Bluetooth joystick.
bool is_radio(const char* name) {
    if (name == nullptr) {
        return false;
    }
    const std::string_view n{name};
    constexpr std::array<std::string_view, 3> kWords{"Boxer", "RadioMaster", "ExpressLRS"};
    return std::ranges::any_of(
        kWords, [n](std::string_view word) { return n.find(word) != std::string_view::npos; });
}

// The index of the joystick to read, or -1 if there is none: the radio if one is connected,
// otherwise the first that isn't part of the laptop (another radio, with a name we don't know).
// The radio comes first because is_laptop_input can't know every laptop: a touchscreen named only
// by its chip ("HIMX3132:00 4858:13FD") gets past it, and was read instead of a radio that
// connected after it.
int first_gamepad() {
    for (int i = 0; i < kMaxGamepads; ++i) {
        if (IsGamepadAvailable(i) && is_radio(GetGamepadName(i))) {
            return i;
        }
    }
    for (int i = 0; i < kMaxGamepads; ++i) {
        if (IsGamepadAvailable(i) && !is_laptop_input(GetGamepadName(i))) {
            return i;
        }
    }
    return -1;
}

// The joystick's axes, -1 .. +1; any it doesn't have read 0.
std::array<float, kMaxAxes> read_axes(int gamepad) {
    std::array<float, kMaxAxes> axes{};
    const int count = std::min(GetGamepadAxisCount(gamepad), kMaxAxes);
    for (int i = 0; i < count; ++i) {
        axes[static_cast<std::size_t>(i)] = GetGamepadAxisMovement(gamepad, i);
    }
    return axes;
}

float axis(const std::array<float, kMaxAxes>& axes, int index) {
    return index >= 0 && index < kMaxAxes ? axes[static_cast<std::size_t>(index)] : 0.0F;
}

} // namespace

void set_up_joystick() {
    SetGamepadMappings(kBoxerMapping);
}

RadioReading read_radio() {
    RadioReading reading;
    const int gamepad = first_gamepad();
    if (gamepad < 0) {
        return reading; // no radio: everything at rest, and the link lost
    }
    const std::array<float, kMaxAxes> axes = read_axes(gamepad);
    reading.rc = rc_input_from_axes(axes, kLayout);
    reading.sticks = {.roll = axis(axes, kLayout.roll),
                      .pitch = axis(axes, kLayout.pitch),
                      .yaw = axis(axes, kLayout.yaw),
                      .throttle = axis(axes, kLayout.throttle)};
    const char* name = GetGamepadName(gamepad);
    const bool bluetooth =
        name != nullptr && std::string_view{name}.find("ExpressLRS") != std::string_view::npos;
    reading.link = bluetooth ? "ble" : "usb";
    return reading;
}

} // namespace sim
