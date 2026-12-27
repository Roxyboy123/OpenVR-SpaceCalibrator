#include "util.h"

#include <chrono>
#include <cstdio>
#include <string>

static int g_failed = 0;
#define CHECK(x)                                          \
    do {                                                  \
        if (!(x)) {                                       \
            printf("FAILED line %d: %s\n", __LINE__, #x); \
            g_failed++;                                   \
        }                                                 \
    } while (0)

namespace fs = std::filesystem;

int main()
{
    // a folder like a Windows user name or Steam library can have: an umlaut, Japanese, and a snowman that no
    // Windows code page has
    const std::string name = "spacecal test \xC3\xBC \xE6\x97\xA5\xE6\x9C\xAC \xE2\x98\x83";
    CHECK(util::toUtf8(util::fromUtf8(name)) == name);
    CHECK(util::toUtf8(util::fromUtf8("")).empty());
    CHECK(util::toUtf8(util::fromUtf8("plain") / util::fromUtf8(name)).size() == name.size() + 6);

    std::error_code ec;
    const fs::path dir = fs::temp_directory_path(ec) / util::fromUtf8(name + " " + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directories(dir, ec);
    CHECK(!ec);
    if (ec) {
        printf("no temp folder to test in\n");
        return 1;
    }

    // a new file, then replaced by a longer and by a shorter one
    const fs::path file = dir / util::fromUtf8("config \xE2\x98\x83.json");
    fs::path leftover = file;
    leftover += ".new";
    CHECK(!util::readFile(file).has_value());
    CHECK(util::replaceFile(file, "one"));
    CHECK(util::readFile(file).value_or("") == "one");
    const std::string longer(200 * 1024, 'x');
    CHECK(util::replaceFile(file, longer));
    CHECK(util::readFile(file).value_or("") == longer);
    CHECK(util::replaceFile(file, "two"));
    CHECK(util::readFile(file).value_or("") == "two");
    CHECK(!fs::exists(leftover, ec));

    // exactly what was given: no changed line ends, nothing cut off at a zero
    const std::string bytes("a\r\nb\nc\0d\xFF", 9);
    CHECK(util::replaceFile(file, bytes));
    CHECK(util::readFile(file).value_or("") == bytes);
    CHECK(util::replaceFile(file, ""));
    CHECK(util::readFile(file).has_value() && util::readFile(file)->empty());

    // what can't work says so, and leaves nothing behind
    CHECK(!util::replaceFile(dir / "missing folder" / "file.txt", "x"));
    CHECK(!util::readFile(dir).has_value());
    CHECK(!util::readFile(dir / "missing.txt").has_value());

    // openFile opens the same file as the path, whatever its name
    if (FILE* pFile = util::openFile(file, "ab")) {
        fputs("more", pFile);
        fclose(pFile);
    } else {
        CHECK(false);
    }
    CHECK(util::readFile(file).value_or("") == "more");
    CHECK(fs::file_size(file, ec) == 4);

    fs::remove_all(dir, ec);
    printf("%d failed\n", g_failed);
    return g_failed == 0 ? 0 : 1;
}
