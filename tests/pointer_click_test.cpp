#include "pointer_click.h"
#include <cstdio>

static int g_failed = 0;
#define CHECK(x)                                        \
    do {                                                \
        if (!(x)) {                                     \
            printf("FAILED line %d: %s\n", __LINE__, #x); \
            g_failed++;                                 \
        }                                               \
    } while (0)

using spacecal::PointerClick;

int main()
{
    // presses from before it was pointing don't count
    PointerClick p;
    auto a = p.update(false, 0, 0, 7, true);
    CHECK(!a.move && !a.down && !a.up);
    a = p.update(true, 0.5f, 0.5f, 7, true);
    CHECK(a.move && !a.down && a.x == 0.5f && a.y == 0.5f);
    // a still hand leaves the mouse alone, also when it shakes a little
    a = p.update(true, 0.5f, 0.5f, 7, false);
    CHECK(!a.move);
    a = p.update(true, 0.5005f, 0.5f, 7, false);
    CHECK(!a.move);
    a = p.update(true, 0.6f, 0.5f, 7, false);
    CHECK(a.move && a.x > 0.5f && a.x < 0.6f);
    for (int i = 0; i < 20; i++)
        a = p.update(true, 0.6f, 0.5f, 7, false);
    CHECK(std::abs(p.x() - 0.6f) < 0.001f);

    // a click stays in place while the trigger moves the hand a little
    a = p.update(true, 0.6f, 0.5f, 8, true);
    CHECK(a.down && !a.up && p.isDown());
    for (int i = 0; i < 10; i++) {
        a = p.update(true, 0.608f, 0.5f, 8, true);
        CHECK(!a.move && !a.down && !a.up);
    }
    a = p.update(true, 0.608f, 0.5f, 8, false);
    CHECK(a.up && !a.move && !p.isDown());
    a = p.update(true, 0.608f, 0.5f, 8, false);
    CHECK(!a.up && a.move);

    // moving further drags
    a = p.update(true, 0.6f, 0.5f, 9, true);
    CHECK(a.down);
    for (int i = 0; i < 10; i++)
        a = p.update(true, 0.7f, 0.5f, 9, true);
    CHECK(p.isDown() && a.x > 0.69f);

    // pointing away lets go, and it doesn't press again by itself
    a = p.update(false, 0, 0, 9, true);
    CHECK(a.up && !p.isDown());
    a = p.update(false, 0, 0, 9, true);
    CHECK(!a.up);
    a = p.update(true, 0.2f, 0.2f, 9, true);
    CHECK(a.move && a.x == 0.2f && !a.down);

    // a press outside the screen doesn't click on it later
    a = p.update(false, 0, 0, 10, true);
    a = p.update(true, 0.2f, 0.2f, 10, true);
    CHECK(!a.down);

    // pressed and let go between two updates
    a = p.update(true, 0.2f, 0.2f, 11, false);
    CHECK(a.down && a.up && !p.isDown());

    // turned off while pressed
    a = p.update(true, 0.2f, 0.2f, 12, true);
    CHECK(a.down);
    CHECK(p.reset());
    CHECK(!p.reset());

    printf("%d failed\n", g_failed);
    return g_failed != 0;
}