#pragma once

#include "protocol.h"
#include <cstdint>

namespace spacecal {
// With a Steam Frame, the headset draws the SteamVR menu, and SteamVR doesn't open or close it when the system button of
// an Index controller is tapped. This does it instead
class SystemButtonFix {
public:
    void tick();

private:
    bool toggleMenu();

    bool m_hasTaps = false; // whether m_taps is up to date, so taps from while it was off don't count
    ipc::protocol::SharedData_SystemButton m_taps = {};
    uint64_t m_mailbox = 0;
};
}
