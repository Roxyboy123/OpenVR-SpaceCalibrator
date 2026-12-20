#pragma once

#include "platform.h"

#include "mouse_guard.h"
#include "pointer_click.h"
#include "protocol.h"
#include <array>
#include <openvr.h>
#include <vector>

namespace spacecal {
// With a Steam Frame, the headset draws the laser pointer of the SteamVR menu, and it doesn't do that for Index
// controllers. This points at the desktops in the menu and clicks on them with the Windows mouse instead. The buttons
// around them are drawn by the headset, so it can't reach those
class DesktopPointer {
public:
    ~DesktopPointer();
    void tick();
    // whether it needs to update often, which is only while the menu shows a desktop
    [[nodiscard]] bool isActive() const { return m_active; }

private:
    struct Monitor {
        vr::VROverlayHandle_t overlay = vr::k_ulOverlayHandleInvalid;
        long left = 0, top = 0, right = 0, bottom = 0;
    };
    struct Hand {
        vr::TrackedDeviceIndex_t device = vr::k_unTrackedDeviceIndexInvalid;
        bool hit = false;
        vr::HmdMatrix34_t pose = {};
        vr::HmdVector3_t from = {};
        vr::VROverlayIntersectionResults_t at = {};
    };

    void menuOpened();
    void stop();
    void show(const Hand& hand, bool pressed);
    void hide();
    bool createOverlays();
    void hideSteamVrCursor(bool hidden);

    bool m_menuOpen = false;
    bool m_usable = false; // whether this headset needs it, checked when the menu opens
    bool m_active = false;
    bool m_visible = false;
    bool m_hasPresses = false;
    std::vector<Monitor> m_monitors;
    vr::TrackedDeviceIndex_t m_hand = vr::k_unTrackedDeviceIndexInvalid; // the one that's pointing
    vr::VROverlayHandle_t m_monitor = vr::k_ulOverlayHandleInvalid; // the one it's pointing at
    std::array<uint32_t, vr::k_unMaxTrackedDeviceCount> m_presses = {};
    PointerClick m_click;
#if OS_WINDOWS
    MouseGuard m_guard;
#endif
    vr::VROverlayHandle_t m_dot = vr::k_ulOverlayHandleInvalid;
    vr::VROverlayHandle_t m_beam = vr::k_ulOverlayHandleInvalid;
    vr::VROverlayHandle_t m_steamVrCursor = vr::k_ulOverlayHandleInvalid; // while it's hidden
    float m_steamVrCursorAlpha = 1.0f;
};

// Turns on the fixes for Index controllers the first time they're used with a Steam Frame. Only once, so they stay off
// when someone turns them off. It only looks when SteamVR reports that a device changed
void setUpIndexFixes();
}