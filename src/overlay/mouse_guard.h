#pragma once

#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <atomic>
#include <thread>
#include <windows.h>

namespace spacecal {
// While a controller points at a desktop, SteamVR can still be moving the same mouse with the headset's pointer, and
// the mouse jumps between the two. This ignores SteamVR's pointer while the controller is aiming. A real mouse and other
// programs, such as desktop overlays with their own pointer, still work. Windows calls it when the mouse moves, so it
// does nothing in between
class MouseGuard {
public:
    // marks our own moves and clicks
    static constexpr ULONG_PTR k_OURS = 0x53434e50;
    // how vrdesktop.dll marks SteamVR's. If that ever changes, both move the mouse again for a moment
    static constexpr ULONG_PTR k_STEAMVR = 0x17ed4;
    static constexpr ULONGLONG k_OTHER_PROGRAM_MS = 1000;

    ~MouseGuard() { stop(); }

    void setAiming(const bool aiming)
    {
        s_aiming = aiming;
        if (aiming && !m_thread.joinable())
            start();
    }

    // another program is moving or clicking the mouse, such as an overlay with a pointer of its own
    [[nodiscard]] static bool isOtherProgramUsingIt()
    {
        const ULONGLONG at = s_otherProgram;
        return at != 0 && GetTickCount64() - at < k_OTHER_PROGRAM_MS;
    }

    void stop()
    {
        s_aiming = false;
        if (!m_thread.joinable())
            return;
        PostThreadMessageW(m_threadId, WM_QUIT, 0, 0);
        m_thread.join();
    }

private:
    void start()
    {
        // on its own thread, because Windows holds back the mouse until this answers
        std::atomic<bool> ready = false;
        m_thread = std::thread([this, &ready] {
            MSG message;
            PeekMessageW(&message, nullptr, WM_USER, WM_USER, PM_NOREMOVE); // so that it can be told to stop
            m_threadId = GetCurrentThreadId();
            s_blockedButtons = 0;
            const HHOOK hook = SetWindowsHookExW(WH_MOUSE_LL, onMouse, GetModuleHandleW(nullptr), 0);
            ready = true;
            ready.notify_one();
            while (GetMessageW(&message, nullptr, 0, 0) > 0) { }
            if (hook)
                UnhookWindowsHookEx(hook);
        });
        ready.wait(false);
    }

    static LRESULT CALLBACK onMouse(const int code, const WPARAM message, const LPARAM data)
    {
        if (code == HC_ACTION) {
            const auto* event = reinterpret_cast<const MSLLHOOKSTRUCT*>(data);
            if (event->flags & LLMHF_INJECTED) {
                if (event->dwExtraInfo == k_STEAMVR) {
                    if (shouldBlock(message))
                        return 1;
                } else if (event->dwExtraInfo != k_OURS) {
                    s_otherProgram = GetTickCount64();
                }
            }
        }
        return CallNextHookEx(nullptr, code, message, data);
    }

    static bool shouldBlock(const WPARAM message)
    {
        switch (message) {
        case WM_MOUSEMOVE:
            return s_aiming;
        case WM_LBUTTONDOWN:
        case WM_RBUTTONDOWN: {
            // it would click where the controller points
            const int button = message == WM_LBUTTONDOWN ? 1 : 2;
            if (s_aiming)
                s_blockedButtons |= button;
            return s_aiming;
        }
        case WM_LBUTTONUP:
        case WM_RBUTTONUP: {
            // only when the press was ignored too, so that no button stays down
            const int button = message == WM_LBUTTONUP ? 1 : 2;
            const bool blocked = s_blockedButtons & button;
            s_blockedButtons &= ~button;
            return blocked;
        }
        default:
            return false;
        }
    }

    static inline std::atomic<bool> s_aiming = false;
    static inline std::atomic<ULONGLONG> s_otherProgram = 0;
    static inline int s_blockedButtons = 0; // only used on the thread
    std::thread m_thread;
    DWORD m_threadId = 0;
};
}
#endif
