#include "util.h"
#include "platform.h"

#if OS_WINDOWS
#include "constants.h"
#include "log.h"
#include <filesystem>

#define WIN32_LEAN_AND_MEAN
#include <combaseapi.h>
#include <knownfolders.h>
#include <shellapi.h>
#include <shlobj.h>
#include <windows.h>

namespace platform {
std::filesystem::path getUserConfigDir()
{
    PWSTR path_pwstr = NULL;
    HRESULT hr = SHGetKnownFolderPath(FOLDERID_RoamingAppData, 0, NULL, &path_pwstr);

    if (SUCCEEDED(hr)) {
        auto thePath = std::filesystem::path(path_pwstr);
        CoTaskMemFree(path_pwstr);
        return thePath;
    }

    return std::filesystem::path();
}

std::filesystem::path getExeDir()
{
    wchar_t path_buf[MAX_PATH] = {};
    DWORD size = GetModuleFileNameW(NULL, path_buf, MAX_PATH);
    if (size > 0 && size <= MAX_PATH) {
        return std::filesystem::path(path_buf).parent_path();
    }

    return std::filesystem::path();
}

// %LOCALAPPDATA%/openvr/openvrpaths.vrpath
std::filesystem::path getSteamvrVrPathsPath()
{

    PWSTR path_pwstr = NULL;
    HRESULT hr = SHGetKnownFolderPath(FOLDERID_LocalAppData, 0, NULL, &path_pwstr);
    if (SUCCEEDED(hr)) {
        auto thePath = std::filesystem::path(path_pwstr) / "openvr" / "openvrpaths.vrpath";
        CoTaskMemFree(path_pwstr);
        return thePath;
    }

    return std::filesystem::path();
}

std::string getEnvVariable(const std::string& szEnvVarName)
{
    char szStringBuffer[256] = {};
    DWORD result = GetEnvironmentVariableA(szEnvVarName.c_str(), szStringBuffer, sizeof(szStringBuffer));
    if (result > 0 && szStringBuffer[0] != 0) {
        return szStringBuffer;
    }
    return "";
}

constexpr const char* s_STEAM_MUTEX_KEY = "Global\\MUTEX__SpaceCalibrator_Steam";
HANDLE s_hSteamMutex = INVALID_HANDLE_VALUE;
bool s_isGitHubVersionInstalled = false;

bool isAnotherInstanceRunning(bool& bIsRunningViaSteam)
{

    bIsRunningViaSteam = false;
    std::string szSteamAppIdEnv = getEnvVariable("SteamAppId");
    if (spacecal::c_SPACE_CALIBRATOR_STEAM_APP_ID == szSteamAppIdEnv || spacecal::c_STEAMVR_STEAM_APP_ID == szSteamAppIdEnv) {
        // We got launched via the Steam client UI.
        s_hSteamMutex = CreateMutexA(NULL, FALSE, s_STEAM_MUTEX_KEY);
        bIsRunningViaSteam = true;
        if (s_hSteamMutex == nullptr) {
            s_hSteamMutex = INVALID_HANDLE_VALUE;
        } else {
            // mutex opened, check if we opened one, if so exit
            if (GetLastError() == ERROR_ALREADY_EXISTS) {
                CloseHandle(s_hSteamMutex);
                s_hSteamMutex = INVALID_HANDLE_VALUE;
                return true;
            }
        }
        return false;
    }

    return false;
}
void shutdownCurrentInstance()
{
    if (s_hSteamMutex != INVALID_HANDLE_VALUE && s_hSteamMutex != nullptr) {
        CloseHandle(s_hSteamMutex);
        s_hSteamMutex = nullptr;
    }
}

void showMessageDialog(const std::string& title, const std::string& message)
{
    LOG_INFO("displaying dialog [{}]: {}", title, message);
    MessageBoxA(nullptr, message.c_str(), title.c_str(), 0);
}

std::filesystem::path getDesktopDir()
{
    PWSTR path_pwstr = NULL;
    std::filesystem::path thePath;
    if (SUCCEEDED(SHGetKnownFolderPath(FOLDERID_Desktop, 0, NULL, &path_pwstr)))
        thePath = path_pwstr;
    CoTaskMemFree(path_pwstr);
    return thePath;
}

std::filesystem::path compressFolder(const std::filesystem::path& parent, const std::string& name)
{
    // comes with Windows 10 and later, and can write zip files
    wchar_t system[MAX_PATH] = {};
    if (GetSystemDirectoryW(system, MAX_PATH) == 0)
        return {};
    const std::filesystem::path tar = std::filesystem::path(system) / "tar.exe";
    const std::filesystem::path archive = parent / (name + ".zip");
    const std::wstring folder = std::filesystem::path(name).wstring();
    std::wstring command = L"tar.exe -a -c -f \"" + folder + L".zip\" \"" + folder + L"\"";

    STARTUPINFOW startup = { .cb = sizeof(STARTUPINFOW) };
    PROCESS_INFORMATION process = {};
    if (!CreateProcessW(tar.c_str(), command.data(), NULL, NULL, FALSE, CREATE_NO_WINDOW | BELOW_NORMAL_PRIORITY_CLASS, NULL, parent.c_str(), &startup, &process)) {
        LOG_ERROR("Couldn't start {}, error {}", util::toUtf8(tar), GetLastError());
        return {};
    }
    DWORD exitCode = 1;
    if (WaitForSingleObject(process.hProcess, 120 * 1000) == WAIT_OBJECT_0)
        GetExitCodeProcess(process.hProcess, &exitCode);
    else
        TerminateProcess(process.hProcess, 1);
    CloseHandle(process.hThread);
    CloseHandle(process.hProcess);
    return exitCode == 0 ? archive : std::filesystem::path {};
}

bool openLighthouseConsole(const std::filesystem::path& steamvr, const std::string& receiver, std::stop_token stop)
{
    const std::filesystem::path tool = steamvr / "tools" / "lighthouse" / "bin" / "win64" / "lighthouse_console.exe";
    std::error_code ec;
    if (!std::filesystem::exists(tool, ec)) {
        LOG_ERROR("Couldn't find {}", util::toUtf8(tool));
        return false;
    }

    SECURITY_ATTRIBUTES inherit = { sizeof(SECURITY_ATTRIBUTES), NULL, TRUE };
    HANDLE inRead = NULL, inWrite = NULL, outRead = NULL, outWrite = NULL;
    // it prints about 1 KB, so with this much room it never has to wait for someone to read it
    if (!CreatePipe(&inRead, &inWrite, &inherit, 0) || !CreatePipe(&outRead, &outWrite, &inherit, 256 * 1024)) {
        LOG_ERROR("Couldn't make a pipe, error {}", GetLastError());
        if (inRead) {
            CloseHandle(inRead);
            CloseHandle(inWrite);
        }
        return false;
    }
    SetHandleInformation(inWrite, HANDLE_FLAG_INHERIT, 0);
    SetHandleInformation(outRead, HANDLE_FLAG_INHERIT, 0);

    // so it can't stay open and hold on to the receiver if this app is closed or crashes
    HANDLE job = CreateJobObjectW(NULL, NULL);
    JOBOBJECT_EXTENDED_LIMIT_INFORMATION limits = {};
    limits.BasicLimitInformation.LimitFlags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;
    bool ok = job && SetInformationJobObject(job, JobObjectExtendedLimitInformation, &limits, sizeof(limits));

    STARTUPINFOW startup = { .cb = sizeof(STARTUPINFOW) };
    startup.dwFlags = STARTF_USESTDHANDLES;
    startup.hStdInput = inRead;
    startup.hStdOutput = startup.hStdError = outWrite;
    PROCESS_INFORMATION process = {};
    std::wstring command = L"lighthouse_console.exe /serial " + std::wstring(receiver.begin(), receiver.end());
    ok = ok && CreateProcessW(tool.c_str(), command.data(), NULL, NULL, TRUE, CREATE_NO_WINDOW | CREATE_SUSPENDED, NULL, std::filesystem::temp_directory_path(ec).c_str(), &startup, &process);
    if (!ok)
        LOG_ERROR("Couldn't start {}, error {}", util::toUtf8(tool), GetLastError());
    CloseHandle(inRead);
    CloseHandle(outWrite);

    std::string output;
    if (ok) {
        if (AssignProcessToJobObject(job, process.hProcess)) {
            ResumeThread(process.hThread);
            for (int i = 0; i < 40 && !stop.stop_requested(); i++) {
                if (WaitForSingleObject(process.hProcess, 100) == WAIT_OBJECT_0)
                    break;
            }
            DWORD count = 0;
            WriteFile(inWrite, "quit\r\n", 6, &count, NULL);
            ok = WaitForSingleObject(process.hProcess, 5000) == WAIT_OBJECT_0;
            DWORD available = 0;
            if (PeekNamedPipe(outRead, NULL, 0, NULL, &available, NULL) && available > 0) {
                output.resize(available);
                if (!ReadFile(outRead, output.data(), available, &count, NULL))
                    count = 0;
                output.resize(count);
            }
        } else {
            ok = false;
        }
        if (!ok)
            TerminateProcess(process.hProcess, 1);
        CloseHandle(process.hThread);
        CloseHandle(process.hProcess);
    }
    CloseHandle(inWrite);
    CloseHandle(outRead);
    if (job)
        CloseHandle(job);
    return ok && output.find("Connected to receiver " + receiver) != std::string::npos;
}

void showFileInFileBrowser(const std::filesystem::path& file)
{
    PIDLIST_ABSOLUTE item = ILCreateFromPathW(file.c_str());
    if (!item)
        return;
    if (FAILED(SHOpenFolderAndSelectItems(item, 0, nullptr, 0)))
        ShellExecuteW(NULL, L"open", L"explorer.exe", (L"/select,\"" + file.wstring() + L"\"").c_str(), NULL, SW_SHOWNORMAL);
    ILFree(item);
}

void launchDirInFileBrowser(const std::filesystem::path& szDirectory)
{
    PIDLIST_ABSOLUTE nativeFolder = ILCreateFromPathW(szDirectory.c_str());
    if (!nativeFolder) {
        return;
    }

    PCUITEMID_CHILD_ARRAY fileArray = (PCUITEMID_CHILD_ARRAY)&nativeFolder;
    HRESULT hr = SHOpenFolderAndSelectItems(nativeFolder, 1, fileArray, 0);

    if (FAILED(hr)) {
        ShellExecuteW(NULL, L"open", L"explorer.exe", szDirectory.c_str(), NULL, SW_SHOWNORMAL);
    }

    CoTaskMemFree(nativeFolder);
}

void launchWebpage(const std::string& szUrl)
{
    // https://www.betaarchive.com/wiki/index.php/Microsoft_KB_Archive/224816#How_ShellExecute_Interprets_the_URL_Passed
    ShellExecuteA(NULL, "open", szUrl.c_str(), NULL, NULL, SW_SHOWNORMAL);
}

void setThreadName(const std::string& threadName)
{
    std::wstring szWinThreadName(threadName.size(), L' ');
    szWinThreadName.resize(std::mbstowcs(&szWinThreadName[0], threadName.c_str(), threadName.size()));
    SetThreadDescription(GetCurrentThread(), szWinThreadName.c_str());
}
}
#endif
