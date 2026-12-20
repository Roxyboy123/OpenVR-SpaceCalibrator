#pragma once

#include <cmath>
#include <cstdint>

namespace spacecal {
// Turns where a controller points and its trigger into mouse moves and clicks. It only decides, so it can be tested
class PointerClick {
public:
    // in parts of the screen, from its top left corner
    struct Action {
        bool move = false;
        bool down = false;
        bool up = false;
        float x = 0.0f;
        float y = 0.0f;
    };

    // aiming: whether it points at the screen. presses: how often the trigger was pressed so far
    Action update(bool aiming, float x, float y, uint32_t presses, bool held)
    {
        Action action;
        const bool pressed = m_hasPresses && presses != m_presses;
        m_presses = presses;
        m_hasPresses = true;

        if (!aiming) {
            action.up = m_down;
            m_down = m_aiming = false;
            return action;
        }
        if (!m_aiming) {
            m_x = x;
            m_y = y;
            m_hasSent = false;
        }
        m_aiming = true;
        // hands shake, so follow them with a short delay
        m_x += (x - m_x) * k_FOLLOW;
        m_y += (y - m_y) * k_FOLLOW;

        if (m_down && !m_dragging)
            m_dragging = std::hypot(m_x - m_downX, m_y - m_downY) > k_DRAG_DISTANCE;
        // pulling the trigger moves the controller a little, which shouldn't turn a click into a drag
        const bool still = m_down && !m_dragging;
        if (!still && (!m_hasSent || std::hypot(m_x - m_sentX, m_y - m_sentY) > k_MIN_MOVE)) {
            action.move = true;
            m_sentX = m_x;
            m_sentY = m_y;
            m_hasSent = true;
        }
        action.x = m_sentX;
        action.y = m_sentY;

        if (pressed && !m_down) {
            action.down = m_down = true;
            m_dragging = false;
            m_downX = m_x;
            m_downY = m_y;
            // a press that was already let go between two updates is still a click
            if (!held) {
                action.up = true;
                m_down = false;
            }
        } else if (m_down && !held) {
            action.up = true;
            m_down = false;
        }
        return action;
    }

    // the other hand took over, or it was turned off. returns whether the button has to be let go
    bool reset()
    {
        const bool wasDown = m_down;
        *this = PointerClick();
        return wasDown;
    }

    [[nodiscard]] bool isDown() const { return m_down; }
    [[nodiscard]] float x() const { return m_x; }
    [[nodiscard]] float y() const { return m_y; }

    static constexpr float k_FOLLOW = 0.5f;
    static constexpr float k_MIN_MOVE = 0.001f; // about 2 pixels. smaller ones would keep taking the mouse from someone using it
    static constexpr float k_DRAG_DISTANCE = 0.015f;

private:
    uint32_t m_presses = 0;
    bool m_hasPresses = false; // presses from before it was watching don't count
    bool m_aiming = false;
    bool m_down = false;
    bool m_dragging = false;
    bool m_hasSent = false;
    float m_x = 0.0f, m_y = 0.0f;
    float m_sentX = 0.0f, m_sentY = 0.0f;
    float m_downX = 0.0f, m_downY = 0.0f;
};
}