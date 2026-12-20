#pragma once

#include "calibration.h"
#include "ipc_client.h"
#include "platform.h"

#if OS_WINDOWS
#define GLFW_EXPOSE_NATIVE_WIN32
#endif // OS_WINDOWS
#include <GLFW/glfw3.h>
#if OS_WINDOWS
#include <GLFW/glfw3native.h>
#endif // OS_WINDOWS

#include "renderer/renderer.h"

namespace spacecal {

// handles window creation, setting the icon, and initialising a renderer for UI, also handles connecting it to SteamVR as an overlay
// Shows the window for a moment when it opens, so it's clear that it did, then minimizes it once.
// Clicking in it first keeps it open.
class StartupMinimizer {
public:
    static constexpr double k_SHOW_SEC = 3.0;

    void arm() { m_armed = true; }
    // true when it should be minimized now
    bool update(const double time, const bool visible, const bool clicked)
    {
        if (!m_armed || !visible)
            return false;
        if (m_shownAt < 0.0)
            m_shownAt = time;
        if (!clicked && time - m_shownAt < k_SHOW_SEC)
            return false;
        m_armed = false;
        return !clicked;
    }

private:
    bool m_armed = false;
    double m_shownAt = -1.0;
};

class Window {
public:
    bool CreateNativeWindow(renderer::GraphicsBackend gfxApi);
    void SetupImGuiStyle();
    void Shutdown();
    void RunLoop();

private:
    renderer::GraphicsBackend m_desiredGraphicsBackend = renderer::GraphicsBackend::OpenGL;
    renderer::IRenderContext* m_graphicsContext = nullptr;

    GLFWwindow* m_glfwWindow = nullptr;
    int m_windowWidth = 1580;
    int m_windowHeight = 950;

    bool m_isYFlipped = false;
    StartupMinimizer m_startupMinimizer;

    const float k_MINIMIZED_MAX_FPS = 60.0f;
};
}
