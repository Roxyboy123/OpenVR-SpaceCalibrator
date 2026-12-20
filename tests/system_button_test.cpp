#include "system_button.h"
#include <cstdio>

static int g_failed = 0;
#define CHECK(x)                                        \
    do {                                                \
        if (!(x)) {                                     \
            printf("FAILED line %d: %s\n", __LINE__, #x); \
            g_failed++;                                 \
        }                                               \
    } while (0)

int main()
{
    using namespace std::chrono_literals;
    const auto t = system_button::TapDetector::TimePoint {} + 1h;

    system_button::TapDetector taps;
    CHECK(taps.update(10, true, t) == 0); // nothing announced yet
    CHECK(taps.update(10, false, t + 100ms) == 0);
    CHECK(taps.add(1, 10));
    CHECK(taps.add(2, 20));

    // a tap counts when it's let go, for the right controller. drivers may repeat the same state
    CHECK(taps.update(10, false, t) == 0);
    CHECK(taps.update(10, true, t) == 0);
    CHECK(taps.update(10, true, t + 50ms) == 0);
    CHECK(taps.update(20, true, t + 60ms) == 0);
    CHECK(taps.update(10, false, t + 200ms) == 1);
    CHECK(taps.update(10, false, t + 210ms) == 0);
    CHECK(taps.update(20, false, t + 300ms) == 2);

    // holding it is for recentering
    CHECK(taps.update(10, true, t + 1s) == 0);
    CHECK(taps.update(10, false, t + 3s) == 0);

    // other inputs
    CHECK(taps.update(11, true, t + 4s) == 0);
    CHECK(taps.update(11, false, t + 4s) == 0);

    // reconnected while pressed, with a new handle
    CHECK(taps.update(10, true, t + 5s) == 0);
    CHECK(taps.add(1, 30));
    CHECK(taps.update(10, false, t + 5100ms) == 0);
    CHECK(taps.update(30, false, t + 5100ms) == 0);
    CHECK(taps.update(30, true, t + 6s) == 0);
    CHECK(taps.update(30, false, t + 6100ms) == 1);

    // full
    for (uint64_t i = 3; i <= system_button::k_MAX_BUTTONS; i++)
        CHECK(taps.add(i, i * 100));
    CHECK(!taps.add(99, 9900));
    CHECK(taps.add(2, 21));

    // triggers, where both ends count
    system_button::TapDetector triggers;
    CHECK(triggers.add(1, 10));
    CHECK(triggers.change(10, false) == 0);
    CHECK(triggers.change(10, true) == 1);
    CHECK(triggers.change(10, true) == 0);
    CHECK(triggers.change(11, true) == 0);
    CHECK(triggers.change(10, false) == 1);

    printf("%d failed\n", g_failed);
    return g_failed != 0;
}
