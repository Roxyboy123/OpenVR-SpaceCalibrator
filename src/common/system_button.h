#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>

// Recognises taps of controllers' system buttons from the input the drivers report. Drivers report from several threads
namespace system_button {
constexpr const char* k_COMPONENT_NAME = "/input/system/click";
constexpr const char* k_TRIGGER_COMPONENT_NAME = "/input/trigger/click";
constexpr uint32_t k_MAX_BUTTONS = 16;
constexpr std::chrono::milliseconds k_MAX_TAP_TIME { 500 }; // SteamVR recenters when it's held for longer

class TapDetector {
public:
    using TimePoint = std::chrono::steady_clock::time_point;

    // a controller announced its button. it can do so again with another handle when it reconnects
    bool add(uint64_t controller, uint64_t handle)
    {
        std::lock_guard lock(m_mutex);
        const uint32_t count = m_count.load();
        for (uint32_t i = 0; i < count; i++) {
            if (m_buttons[i].controller == controller) {
                m_buttons[i].pressed = false;
                m_buttons[i].handle = handle;
                return true;
            }
        }
        if (count >= k_MAX_BUTTONS)
            return false;
        m_buttons[count].controller = controller;
        m_buttons[count].handle = handle;
        m_count = count + 1;
        return true;
    }

    // returns the controller if this ended a tap, otherwise 0. most calls are for other inputs, so those take no lock
    uint64_t update(uint64_t handle, bool pressed, TimePoint now)
    {
        const uint32_t count = m_count.load(std::memory_order_acquire);
        for (uint32_t i = 0; i < count; i++) {
            auto& button = m_buttons[i];
            if (button.handle.load(std::memory_order_relaxed) != handle)
                continue;
            std::lock_guard lock(m_mutex);
            if (button.pressed == pressed)
                return 0;
            button.pressed = pressed;
            if (pressed) {
                button.pressedAt = now;
                return 0;
            }
            return now - button.pressedAt <= k_MAX_TAP_TIME ? button.controller : 0;
        }
        return 0;
    }

    // for buttons where every change matters. returns the controller if it changed, otherwise 0
    uint64_t change(uint64_t handle, bool pressed)
    {
        const uint32_t count = m_count.load(std::memory_order_acquire);
        for (uint32_t i = 0; i < count; i++) {
            auto& button = m_buttons[i];
            if (button.handle.load(std::memory_order_relaxed) != handle)
                continue;
            std::lock_guard lock(m_mutex);
            if (button.pressed == pressed)
                return 0;
            button.pressed = pressed;
            return button.controller;
        }
        return 0;
    }

private:
    struct Button {
        std::atomic<uint64_t> handle { 0 };
        uint64_t controller = 0;
        bool pressed = false;
        TimePoint pressedAt {};
    };
    Button m_buttons[k_MAX_BUTTONS];
    std::atomic<uint32_t> m_count { 0 };
    std::mutex m_mutex;
};
}
