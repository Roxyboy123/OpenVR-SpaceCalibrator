#include "debug_report.h"

#include "constants.h"
#include "log.h"
#include "platform.h"
#include "util.h"
#include "vr_core.h"

#include <atomic>
#include <ctime>
#include <future>
#include <sstream>

namespace spacecal::debug_report {

namespace fs = std::filesystem;

namespace {
    std::atomic<Status> s_status = Status::Idle;
    fs::path s_result; // written before s_status becomes Done
    std::future<void> s_work; // waits for the work when the app closes

    std::string timestamp()
    {
        const std::time_t now = std::time(nullptr);
        char buf[64] = {};
        std::strftime(buf, sizeof(buf), "%Y-%m-%d_%H-%M-%S", std::localtime(&now));
        return buf;
    }

    std::string describe()
    {
        std::ostringstream out;
        out << "Space Calibrator Nova " << SPACECAL_VERSION_STRING << " debug report, " << timestamp() << " (local time)\n\n";
        out << "config.json: settings, the calibration and the room boundary\n";
        out << "logs: what Space Calibrator and its driver did\n";
        out << "recordings: how everything moved, if that was recorded. Only the end of long recordings.\n\n";
        out << "Devices:\n";
        for (vr::TrackedDeviceIndex_t i = 0; i < vr::k_unMaxTrackedDeviceCount; i++) {
            const auto& device = VRState::getInstance()->getVrDevice(i);
            if (device.szModel.empty() && device.szSerial.empty())
                continue;
            out << i << ": class " << (int)device.eDeviceClass << ", " << device.szTrackingSystemId << ", " << device.szModel << ", " << device.szSerial << (device.bIsConnected ? "" : ", off") << "\n";
        }
        return out.str();
    }

    fs::path make(const Sources& sources)
    {
        const std::string name = "SpaceCalibrator-report-" + timestamp();
        const fs::path work = fs::temp_directory_path() / (name + "-files");
        fs::path target;
        std::error_code ec;
        if (!collect(sources, work / name)) {
            LOG_ERROR("Debug report: couldn't copy the files");
        } else if (const fs::path archive = platform::compressFolder(work, name); archive.empty()) {
            LOG_ERROR("Debug report: couldn't compress the files");
        } else {
            target = platform::getDesktopDir() / archive.filename();
            fs::copy_file(archive, target, ec);
            if (ec) {
                LOG_ERROR("Debug report: couldn't save it to the desktop: {}", ec.message());
                target.clear();
            }
        }
        fs::remove_all(work, ec);
        return target;
    }
}

void start()
{
    if (s_status == Status::Working)
        return;
    s_status = Status::Working;

    Sources sources;
    sources.configDir = util::getSpaceCalibratorConfigDir();
    sources.logsDir = util::getSpaceCalibratorLogsDir();
    sources.about = describe();
#if OS_WINDOWS
    // as UTF-8, like the files it's taken out of. the code page version can't hold every name
    const wchar_t* home = _wgetenv(L"USERPROFILE");
    sources.home = home ? util::toUtf8(std::filesystem::path(home)) : std::string {};
#else
    sources.home = platform::getEnvVariable("HOME");
#endif

    s_work = std::async(std::launch::async, [sources] {
        platform::setThreadName("DebugReport");
        fs::path target;
        try {
            target = make(sources);
        } catch (const std::exception& e) {
            LOG_ERROR("Debug report: {}", e.what());
        }
        s_result = target;
        s_status = target.empty() ? Status::Failed : Status::Done;
        if (!target.empty())
            LOG_INFO("Debug report saved");
    });
}

Status status()
{
    return s_status;
}

fs::path result()
{
    return s_status == Status::Done ? s_result : fs::path {};
}

}