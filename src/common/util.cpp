#include "util.h"
#include "platform.h"
#if _DEBUG
#include <cassert>
#endif
#include <chrono>
#include <cstdio>
#include <cstring>
#include <thread>
#if OS_WINDOWS
#include <io.h>
#include <windows.h>
#elif OS_LINUX
#include <limits.h>
#include <unistd.h>

#else
#error "Unsupported platform"
#endif

namespace util {

namespace fs = ::std::filesystem;

constexpr const char* k_szSpaceCalibratorDirName = "space-calibrator";

fs::path k_spaceCalibratorInstallDirectory {};
fs::path k_spaceCalibratorLangsDirectory {};
fs::path k_spaceCalibratorImagesDir {};
fs::path k_spaceCalibratorConfigDirectory {};
fs::path k_spaceCalibratorLogsDirectory {};
fs::path k_spaceCalibratorDumpsDirectory {};

fs::path k_spaceCalibratorConfigFile {};

void init()
{
    initIn(platform::getUserConfigDir() / k_szSpaceCalibratorDirName);
}

void initIn(const fs::path& configDirectory)
{
    k_spaceCalibratorInstallDirectory = platform::getExeDir();
    k_spaceCalibratorConfigDirectory = configDirectory;
    k_spaceCalibratorConfigFile = k_spaceCalibratorConfigDirectory / "config.json";
    k_spaceCalibratorLogsDirectory = k_spaceCalibratorConfigDirectory / "logs";
    k_spaceCalibratorDumpsDirectory = k_spaceCalibratorConfigDirectory / "dumps";

    k_spaceCalibratorLangsDirectory = k_spaceCalibratorInstallDirectory / "assets" / "lang";
    k_spaceCalibratorImagesDir = k_spaceCalibratorInstallDirectory / "assets" / "images";

    // create dirs if they dont exist. Without errors that end the program: the driver does this inside SteamVR, and a
    // folder that can't be made (no rights, a network or cloud folder that's away) only means no settings and no logs
    for (const fs::path* pDirectory : { &k_spaceCalibratorConfigDirectory, &k_spaceCalibratorLogsDirectory, &k_spaceCalibratorDumpsDirectory }) {
        std::error_code error;
        if (!fs::is_directory(*pDirectory, error))
            fs::create_directories(*pDirectory, error);
    }
}

std::string toUtf8(const fs::path& path)
{
#if OS_WINDOWS
    const std::wstring& wide = path.native();
    const int size = wide.empty() ? 0 : WideCharToMultiByte(CP_UTF8, 0, wide.data(), (int)wide.size(), nullptr, 0, nullptr, nullptr);
    if (size <= 0)
        return {};
    std::string text((size_t)size, '\0');
    WideCharToMultiByte(CP_UTF8, 0, wide.data(), (int)wide.size(), text.data(), size, nullptr, nullptr);
    return text;
#else
    return path.string();
#endif
}

fs::path fromUtf8(const std::string& text)
{
#if OS_WINDOWS
    const int size = text.empty() ? 0 : MultiByteToWideChar(CP_UTF8, 0, text.data(), (int)text.size(), nullptr, 0);
    if (size <= 0)
        return {};
    std::wstring wide((size_t)size, L'\0');
    MultiByteToWideChar(CP_UTF8, 0, text.data(), (int)text.size(), wide.data(), size);
    return fs::path(wide);
#else
    return fs::path(text);
#endif
}

FILE* openFile(const fs::path& path, const char* mode)
{
#if OS_WINDOWS
    const std::wstring wideMode(mode, mode + strlen(mode));
    return _wfopen(path.c_str(), wideMode.c_str());
#else
    return fopen(path.c_str(), mode);
#endif
}

std::optional<std::string> readFile(const fs::path& path)
{
    std::error_code ec;
    for (int attempt = 0; attempt < 10 && fs::is_regular_file(path, ec); attempt++) {
        if (attempt > 0)
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        FILE* pFile = openFile(path, "rb");
        if (!pFile)
            continue;
        std::string content;
        char buffer[64 * 1024];
        for (size_t count = 0; (count = fread(buffer, 1, sizeof(buffer), pFile)) > 0;)
            content.append(buffer, count);
        const bool ok = ferror(pFile) == 0;
        fclose(pFile);
        if (ok)
            return content;
    }
    return std::nullopt;
}

bool replaceFile(const fs::path& path, const std::string& content)
{
    fs::path newPath = path;
    newPath += ".new";
    FILE* pFile = openFile(newPath, "wb");
    if (!pFile)
        return false;
    bool written = fwrite(content.data(), 1, content.size(), pFile) == content.size() && fflush(pFile) == 0;
#if OS_WINDOWS
    written = written && _commit(_fileno(pFile)) == 0;
#else
    written = written && fsync(fileno(pFile)) == 0;
#endif
    written = fclose(pFile) == 0 && written;

    // another program, such as a virus scanner or a backup, can have the old file open for a moment
    std::error_code error;
    for (int attempt = 0; written && attempt < 5; attempt++) {
        if (attempt > 0)
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        fs::rename(newPath, path, error);
        if (!error)
            return true;
    }
    std::error_code ignored;
    fs::remove(newPath, ignored);
    return false;
}

const fs::path& getSpaceCalibratorInstallDir()
{
#if _DEBUG
    assert(!k_spaceCalibratorInstallDirectory.empty());
#endif
    return k_spaceCalibratorInstallDirectory;
}

const fs::path& getSpaceCalibratorLangsDir()
{
#if _DEBUG
    assert(!k_spaceCalibratorLangsDirectory.empty());
#endif
    return k_spaceCalibratorLangsDirectory;
}

const fs::path& getSpaceCalibratorImagesDir()
{
#if _DEBUG
    assert(!k_spaceCalibratorImagesDir.empty());
#endif
    return k_spaceCalibratorImagesDir;
}

const fs::path& getSpaceCalibratorConfigDir()
{
#if _DEBUG
    assert(!k_spaceCalibratorConfigDirectory.empty());
#endif
    return k_spaceCalibratorConfigDirectory;
}

const fs::path& getSpaceCalibratorConfigPath()
{
#if _DEBUG
    assert(!k_spaceCalibratorConfigFile.empty());
#endif
    return k_spaceCalibratorConfigFile;
}

const fs::path& getSpaceCalibratorLogsDir()
{
#if _DEBUG
    assert(!k_spaceCalibratorLogsDirectory.empty());
#endif
    return k_spaceCalibratorLogsDirectory;
}

const fs::path& getSpaceCalibratorDumpsDir()
{
#if _DEBUG
    assert(!k_spaceCalibratorDumpsDirectory.empty());
#endif
    return k_spaceCalibratorDumpsDirectory;
}
}
