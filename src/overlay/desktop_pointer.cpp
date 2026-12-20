#include "desktop_pointer.h"
#include "calibration.h"
#include "configuration.h"
#include "log.h"
#include "platform.h"
#include "vr_core.h"

#include <Eigen/Geometry>
#include <fmt/format.h>

#if OS_WINDOWS
#include <windows.h>
#endif

namespace spacecal {
static constexpr float k_BEAM_WIDTH = 0.0025f;
static constexpr float k_DOT_WIDTH = 0.007f; // per meter away, so it always looks the same size
static constexpr uint32_t k_SORT_ORDER = 1000; // over the menu

using Transform = Eigen::Transform<float, 3, Eigen::AffineCompact>;

static Transform toEigen(const vr::HmdMatrix34_t& matrix)
{
    Transform transform;
    for (int row = 0; row < 3; row++)
        for (int column = 0; column < 4; column++)
            transform(row, column) = matrix.m[row][column];
    return transform;
}

static vr::HmdMatrix34_t toOpenVr(const Transform& transform)
{
    vr::HmdMatrix34_t matrix;
    for (int row = 0; row < 3; row++)
        for (int column = 0; column < 4; column++)
            matrix.m[row][column] = transform(row, column);
    return matrix;
}

static Eigen::Vector3f toEigen(const vr::HmdVector3_t& vector) { return { vector.v[0], vector.v[1], vector.v[2] }; }

static bool isSteamFrame()
{
    std::string headset;
    VRState::getInstance()->getSteamVrPropString(vr::k_unTrackedDeviceIndex_Hmd, vr::Prop_ControllerType_String, headset);
    return headset == "frame_hmd";
}

static bool hasIndexControllers()
{
    for (vr::TrackedDeviceIndex_t i = 0; i < vr::k_unMaxTrackedDeviceCount; i++) {
        if (VRState::getInstance()->isIndexController(i))
            return true;
    }
    return false;
}

void setUpIndexFixes()
{
#if OS_WINDOWS
    auto* pConfig = ConfigurationManager::getInstance()->getConfiguration();
    static uint32_t s_checked = 0;
    const uint32_t changes = VRState::getInstance()->getDeviceChanges();
    if (pConfig->index_fixes_set_up || changes == s_checked)
        return;
    s_checked = changes;
    if (!VRState::getInstance()->isSteamVrAvailable() || !isSteamFrame() || !hasIndexControllers())
        return;
    LOG_OPENVR_INFO("Index controllers with a Steam Frame, turned on the fixes for them");
    pConfig->system_button_opens_menu = pConfig->desktop_pointer = true;
    pConfig->index_fixes_set_up = pConfig->index_notice = true;
    ConfigurationManager::getInstance()->saveConfiguration();
#endif
}

#if OS_WINDOWS
static void sendMouse(const DWORD flags, const LONG x = 0, const LONG y = 0)
{
    INPUT input = {};
    input.type = INPUT_MOUSE;
    input.mi.dx = x;
    input.mi.dy = y;
    input.mi.dwFlags = flags;
    input.mi.dwExtraInfo = MouseGuard::k_OURS;
    SendInput(1, &input, sizeof(input));
}

static void moveMouse(const long x, const long y)
{
    // it takes the position in 65536ths of all the monitors together
    const int left = GetSystemMetrics(SM_XVIRTUALSCREEN), top = GetSystemMetrics(SM_YVIRTUALSCREEN);
    const int width = GetSystemMetrics(SM_CXVIRTUALSCREEN), height = GetSystemMetrics(SM_CYVIRTUALSCREEN);
    if (width <= 0 || height <= 0)
        return;
    sendMouse(MOUSEEVENTF_MOVE | MOUSEEVENTF_ABSOLUTE | MOUSEEVENTF_VIRTUALDESK,
        static_cast<LONG>(((x - left) * 65536ll + 32768) / width), static_cast<LONG>(((y - top) * 65536ll + 32768) / height));
}

static void pressMouse(const bool down)
{
    // with the buttons swapped in Windows, the right one is the main one
    if (GetSystemMetrics(SM_SWAPBUTTON))
        sendMouse(down ? MOUSEEVENTF_RIGHTDOWN : MOUSEEVENTF_RIGHTUP);
    else
        sendMouse(down ? MOUSEEVENTF_LEFTDOWN : MOUSEEVENTF_LEFTUP);
}
#endif

DesktopPointer::~DesktopPointer()
{
    stop();
    if (!vr::VROverlay())
        return;
    if (m_dot != vr::k_ulOverlayHandleInvalid)
        vr::VROverlay()->DestroyOverlay(m_dot);
    if (m_beam != vr::k_ulOverlayHandleInvalid)
        vr::VROverlay()->DestroyOverlay(m_beam);
}

void DesktopPointer::stop()
{
#if OS_WINDOWS
    if (m_click.reset())
        pressMouse(false);
    m_guard.stop();
#endif
    m_hand = vr::k_unTrackedDeviceIndexInvalid;
    m_monitor = vr::k_ulOverlayHandleInvalid;
    m_hasPresses = false;
    m_active = false;
    hide();
}

void DesktopPointer::menuOpened()
{
    m_monitors.clear();
    m_usable = isSteamFrame();
    if (!m_usable)
        return;
#if OS_WINDOWS
    // SteamVR numbers the desktops in the same order
    EnumDisplayMonitors(nullptr, nullptr, [](HMONITOR, HDC, LPRECT rect, LPARAM self) -> BOOL {
        auto& monitors = reinterpret_cast<DesktopPointer*>(self)->m_monitors;
        monitors.push_back({ .left = rect->left, .top = rect->top, .right = rect->right, .bottom = rect->bottom });
        return TRUE; }, reinterpret_cast<LPARAM>(this));
#endif
    for (size_t i = 0; i < m_monitors.size(); i++)
        vr::VROverlay()->FindOverlay(fmt::format("system.desktop.{}", i + 1).c_str(), &m_monitors[i].overlay);
}

void DesktopPointer::tick()
{
#if OS_WINDOWS
    if (!ConfigurationManager::getInstance()->getConfiguration()->desktop_pointer || !VRState::getInstance()->isMenuOpen()) {
        if (m_menuOpen)
            stop();
        m_menuOpen = false;
        return;
    }
    if (!m_menuOpen) {
        m_menuOpen = true;
        menuOpened();
        if (m_usable)
            LOG_OPENVR_INFO("The SteamVR menu opened, ready to point at {} desktops", m_monitors.size());
    }
    if (!m_usable)
        return;

    const Monitor* monitor = nullptr;
    for (const Monitor& candidate : m_monitors) {
        if (candidate.overlay != vr::k_ulOverlayHandleInvalid && vr::VROverlay()->IsOverlayVisible(candidate.overlay)) {
            monitor = &candidate;
            break;
        }
    }
    ipc::protocol::SharedData_SystemButton buttons = {};
    if (!monitor || !hasIndexControllers() || !CalibrationManager::getInstance()->getIpcClient().PollSystemButton(buttons)) {
        if (m_active)
            stop();
        return;
    }
    if (monitor->overlay != m_monitor)
        stop(); // another desktop is showing
    m_monitor = monitor->overlay;
    m_active = true;

    vr::TrackedDevicePose_t poses[vr::k_unMaxTrackedDeviceCount];
    vr::VRSystem()->GetDeviceToAbsoluteTrackingPose(vr::TrackingUniverseStanding, 0.0f, poses, vr::k_unMaxTrackedDeviceCount);
    Hand current, other;
    bool otherPressed = false;
    for (vr::TrackedDeviceIndex_t i = 0; i < vr::k_unMaxTrackedDeviceCount; i++) {
        // others, such as the Frame's own, already have a pointer
        if (!VRState::getInstance()->isIndexController(i))
            continue;
        const bool pressed = m_hasPresses && buttons.unTriggerPresses[i] != m_presses[i];
        if (!poses[i].bDeviceIsConnected || !poses[i].bPoseIsValid)
            continue;

        // controllers say which way their pointer goes
        Hand hand { .device = i, .pose = poses[i].mDeviceToAbsoluteTracking };
        Transform tip = toEigen(hand.pose);
        std::string model;
        VRState::getInstance()->getSteamVrPropString(i, vr::Prop_RenderModelName_String, model);
        const vr::VRControllerState_t state = {};
        const vr::RenderModel_ControllerMode_State_t mode = {};
        vr::RenderModel_ComponentState_t component = {};
        if (vr::VRRenderModels()->GetComponentState(model.c_str(), vr::k_pch_Controller_Component_Tip, &state, &mode, &component))
            tip = tip * toEigen(component.mTrackingToComponentLocal);

        vr::VROverlayIntersectionParams_t ray = {};
        ray.eOrigin = vr::TrackingUniverseStanding;
        for (int axis = 0; axis < 3; axis++) {
            ray.vSource.v[axis] = tip(axis, 3);
            ray.vDirection.v[axis] = -tip(axis, 2);
        }
        hand.from = ray.vSource;
        hand.hit = vr::VROverlay()->ComputeOverlayIntersection(monitor->overlay, &ray, &hand.at);
        if (i == m_hand) {
            current = hand;
        } else if (hand.hit && (pressed || (!otherPressed && other.device == vr::k_unTrackedDeviceIndexInvalid))) {
            other = hand;
            otherPressed = pressed;
        }
    }
    // the other hand takes over when its trigger is pulled, or when this one points somewhere else
    if (other.hit && !m_click.isDown() && (!current.hit || otherPressed)) {
        m_click.reset();
        m_hand = other.device;
        current = other;
        // so that the pull that made it take over also clicks
        m_click.update(false, 0.0f, 0.0f, m_hasPresses ? m_presses[m_hand] : buttons.unTriggerPresses[m_hand], false);
    }
    std::copy(std::begin(buttons.unTriggerPresses), std::end(buttons.unTriggerPresses), m_presses.begin());
    m_hasPresses = true;
    if (m_hand == vr::k_unTrackedDeviceIndexInvalid)
        return;

    // another overlay with a pointer can be in front of the desktop
    if (MouseGuard::isOtherProgramUsingIt())
        current.hit = false;
    m_guard.setAiming(current.hit);
    // SteamVR counts from the bottom, Windows from the top
    const auto action = m_click.update(current.hit, current.at.vUVs.v[0], 1.0f - current.at.vUVs.v[1],
        buttons.unTriggerPresses[m_hand], buttons.bTriggerHeld[m_hand] != 0);
    if (action.move) {
        const long width = monitor->right - monitor->left, height = monitor->bottom - monitor->top;
        moveMouse(std::clamp(monitor->left + std::lround(action.x * width), monitor->left, monitor->right - 1),
            std::clamp(monitor->top + std::lround(action.y * height), monitor->top, monitor->bottom - 1));
    }
    if (action.down) {
        LOG_OPENVR_INFO("Clicked on desktop {} at {:.3f}, {:.3f}", monitor - m_monitors.data() + 1, action.x, action.y);
        pressMouse(true);
    }
    if (action.up)
        pressMouse(false);
    if (current.hit)
        show(current, m_click.isDown());
    else
        hide();
#endif
}

bool DesktopPointer::createOverlays()
{
    if (m_dot != vr::k_ulOverlayHandleInvalid && m_beam != vr::k_ulOverlayHandleInvalid)
        return true;
    auto create = [](const char* key, vr::VROverlayHandle_t& handle, std::vector<uint8_t>& pixels, const uint32_t size) {
        if (handle != vr::k_ulOverlayHandleInvalid)
            return true;
        if (vr::VROverlay()->CreateOverlay(key, "Space Calibrator pointer", &handle) != vr::VROverlayError_None) {
            handle = vr::k_ulOverlayHandleInvalid;
            return false;
        }
        vr::VROverlay()->SetOverlayRaw(handle, pixels.data(), size, size, 4);
        vr::VROverlay()->SetOverlaySortOrder(handle, k_SORT_ORDER);
        return true;
    };
    constexpr uint32_t k_DOT_SIZE = 64;
    std::vector<uint8_t> dot(k_DOT_SIZE * k_DOT_SIZE * 4, 255);
    for (uint32_t y = 0; y < k_DOT_SIZE; y++) {
        for (uint32_t x = 0; x < k_DOT_SIZE; x++) {
            const float distance = std::hypot(x + 0.5f - k_DOT_SIZE / 2.0f, y + 0.5f - k_DOT_SIZE / 2.0f);
            dot[(y * k_DOT_SIZE + x) * 4 + 3] = static_cast<uint8_t>(255.0f * std::clamp(k_DOT_SIZE / 2.0f - distance, 0.0f, 1.0f));
        }
    }
    std::vector<uint8_t> beam(8 * 8 * 4, 255);
    if (!create("spacecalibrator.pointer.dot", m_dot, dot, k_DOT_SIZE) || !create("spacecalibrator.pointer.beam", m_beam, beam, 8)) {
        LOG_OPENVR_WARN("Couldn't create the pointer's overlays");
        return false;
    }
    vr::VROverlay()->SetOverlayWidthInMeters(m_beam, k_BEAM_WIDTH);
    vr::VROverlay()->SetOverlayAlpha(m_beam, 0.6f);
    return true;
}

void DesktopPointer::show(const Hand& hand, const bool pressed)
{
    if (!createOverlays())
        return;
    vr::TrackedDevicePose_t head;
    vr::VRSystem()->GetDeviceToAbsoluteTrackingPose(vr::TrackingUniverseStanding, 0.0f, &head, 1);
    const Eigen::Vector3f eyes = toEigen(head.mDeviceToAbsoluteTracking).translation();
    const Eigen::Vector3f from = toEigen(hand.from), to = toEigen(hand.at.vPoint);
    const float length = (to - from).norm();
    if (length < 0.01f) {
        hide();
        return;
    }

    // a flat strip from the controller to the screen that's turned towards the eyes
    const Eigen::Vector3f along = (to - from) / length, middle = (from + to) / 2.0f;
    Eigen::Vector3f side = along.cross(eyes - middle);
    if (side.norm() < 1e-4f)
        side = along.unitOrthogonal();
    Transform beam;
    beam.linear().col(0) = side.normalized();
    beam.linear().col(1) = along;
    beam.linear().col(2) = side.normalized().cross(along);
    beam.translation() = middle;
    // following the controller itself keeps it steady between updates
    const vr::HmdMatrix34_t relative = toOpenVr(Transform(toEigen(hand.pose).inverse(Eigen::Isometry) * beam));
    vr::VROverlay()->SetOverlayTexelAspect(m_beam, k_BEAM_WIDTH / length);
    vr::VROverlay()->SetOverlayTransformTrackedDeviceRelative(m_beam, hand.device, &relative);

    const Eigen::Vector3f towardsEyes = (eyes - to).normalized();
    Transform dot;
    dot.linear() = Eigen::Quaternionf::FromTwoVectors(Eigen::Vector3f::UnitZ(), towardsEyes).toRotationMatrix();
    dot.translation() = to + towardsEyes * 0.01f;
    const vr::HmdMatrix34_t absolute = toOpenVr(dot);
    vr::VROverlay()->SetOverlayWidthInMeters(m_dot, k_DOT_WIDTH * (eyes - to).norm() * (pressed ? 0.7f : 1.0f));
    vr::VROverlay()->SetOverlayTransformAbsolute(m_dot, vr::TrackingUniverseStanding, &absolute);
    if (!m_visible) {
        vr::VROverlay()->ShowOverlay(m_dot);
        vr::VROverlay()->ShowOverlay(m_beam);
        hideSteamVrCursor(true);
        m_visible = true;
    }
}

// SteamVR puts its own picture of the mouse over the desktop, and it can get stuck on the loading ring while Windows
// shows an arrow. The desktop already has the mouse in it, so this one isn't needed while the dot is there
void DesktopPointer::hideSteamVrCursor(const bool hidden)
{
    if (!hidden) {
        if (m_steamVrCursor != vr::k_ulOverlayHandleInvalid)
            vr::VROverlay()->SetOverlayAlpha(m_steamVrCursor, m_steamVrCursorAlpha);
        m_steamVrCursor = vr::k_ulOverlayHandleInvalid;
        return;
    }
    vr::VROverlayHandle_t cursor = vr::k_ulOverlayHandleInvalid;
    float alpha = 1.0f;
    if (vr::VROverlay()->FindOverlay("system.desktop.pointer", &cursor) != vr::VROverlayError_None
        || vr::VROverlay()->GetOverlayAlpha(cursor, &alpha) != vr::VROverlayError_None)
        return;
    m_steamVrCursor = cursor;
    // still hidden from before when Space Calibrator closed while pointing
    m_steamVrCursorAlpha = alpha > 0.0f ? alpha : 1.0f;
    vr::VROverlay()->SetOverlayAlpha(cursor, 0.0f);
}

void DesktopPointer::hide()
{
    if (!m_visible || !vr::VROverlay())
        return;
    vr::VROverlay()->HideOverlay(m_dot);
    vr::VROverlay()->HideOverlay(m_beam);
    hideSteamVrCursor(false);
    m_visible = false;
}
}