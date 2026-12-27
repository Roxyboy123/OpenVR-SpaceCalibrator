#include "locale_format.h"

#include <cstdio>

static int g_failed = 0;
#define CHECK(x)                                          \
    do {                                                  \
        if (!(x)) {                                       \
            printf("FAILED line %d: %s\n", __LINE__, #x); \
            g_failed++;                                   \
        }                                                 \
    } while (0)

using spacecal::formatOrAsWritten;

int main()
{
    // what the app's own texts use
    CHECK(formatOrAsWritten("Space Calibrator {}", std::string("v1")) == "Space Calibrator v1");
    CHECK(formatOrAsWritten("{0} of {1}", 2, 5) == "2 of 5");
    CHECK(formatOrAsWritten("{1} before {0}", "a", "b") == "b before a");
    CHECK(formatOrAsWritten("{:.1f} cm", 2.54) == "2.5 cm");
    CHECK(formatOrAsWritten("100 %", 1) == "100 %");
    CHECK(formatOrAsWritten("{{}} stays", 1) == "{} stays");
    CHECK(formatOrAsWritten("", 1).empty());
    // a translation that leaves a value out is fine
    CHECK(formatOrAsWritten("no value shown", 1, 2) == "no value shown");

    // what a translation can get wrong: shown as written, and the app carries on
    CHECK(formatOrAsWritten("one too many {} {}", 1) == "one too many {} {}");
    CHECK(formatOrAsWritten("wrong number {2}", 1) == "wrong number {2}");
    CHECK(formatOrAsWritten("not closed {", 1) == "not closed {");
    CHECK(formatOrAsWritten("not opened }", 1) == "not opened }");
    CHECK(formatOrAsWritten("a name {count}", 1) == "a name {count}");
    CHECK(formatOrAsWritten("a number format for text {:d}", "x") == "a number format for text {:d}");
    CHECK(formatOrAsWritten("mixed {} and {0}", 1) == "mixed {} and {0}");
    CHECK(formatOrAsWritten("\xE6\x97\xA5\xE6\x9C\xAC {", 1) == "\xE6\x97\xA5\xE6\x9C\xAC {");

    printf("%d failed\n", g_failed);
    return g_failed == 0 ? 0 : 1;
}
