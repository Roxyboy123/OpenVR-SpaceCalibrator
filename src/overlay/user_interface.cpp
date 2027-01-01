#include "user_interface.h"
#include "base_station_management.h"
#include "calibration.h"
#include "configuration.h"
#include "constants.h"
#include "debug_report.h"
#include "imgui.h"
#include "imgui_extensions.h"
#include "localisation.h"
#include "reentry_logger.h"
#include "log.h"
#include "platform.h"
#include "util.h"

namespace spacecal {

std::string g_licenses_text;
UserInterfaceState_t g_state = {};

namespace Colors {
    ImVec4 Amber(0.82f, 0.53f, 0.44f, 1.0f);
    ImVec4 Yellow(0.92f, 0.8f, 0.55f, 1.0f);
    ImVec4 Green(0.64f, 0.75f, 0.55f, 1.0f);
    ImVec4 Purple(0.71f, 0.56f, 0.68f, 1.0f);
    ImVec4 Gray(0.37f, 0.51f, 0.67f, 1.0f);
}

inline std::string getTrackingSystemFriendlyName(const std::string& szTrackingSystemName)
{

    // maps tracking system name to a unique entry per tracking device
    if (szTrackingSystemName == "lighthouse") {
        return "SteamVR Tracking"; // @NOTE: should this be localised?
    }
    if (szTrackingSystemName == "vrlink") {
        return "Steam Link"; // @NOTE: should this be localised?
    }
    if (szTrackingSystemName == "cv") {
        return "Steam Frame"; // @NOTE: should this be localised?
    }
    if (szTrackingSystemName == "oculus") {
        // @TODO: if vd then set as virtual desktop
        // return "Virtual Desktop"; // @NOTE: should this be localised?
    }

    return szTrackingSystemName;
}

inline void buildVersionInfo()
{
    ImGui::SetNextWindowPos(ImVec2(10.0f, ImGui::GetWindowHeight() - ImGui::GetFrameHeightWithSpacing()));
    ImGui::BeginChild("spacecal_version_box", ImVec2(ImGui::GetWindowWidth() - 20.0f, ImGui::GetFrameHeightWithSpacing() * 2), ImGuiChildFlags_None);
    if (g_state.bIsRunningInOverlay) {
        ImGui::TextUnformatted(LOCALE_FORMAT("app_title_vr", "Space Calibrator Nova", SPACECAL_VERSION_STRING).c_str()); // Space Calibrator 2.0.0 - close VR overlay to use mouse
    } else {
        ImGui::TextUnformatted(LOCALE_FORMAT("app_title", "Space Calibrator Nova", SPACECAL_VERSION_STRING).c_str()); // Space Calibrator 2.0.0
    }
    ImGui::EndChild();
}

inline void buildDeviceSelection(spacecal::TrackingSystemCalibration& calibration, spacecal::CalibrationDevice& device)
{
    vr::TrackedDeviceIndex_t selected = device.deviceId;

    // check if the selected device was disconnected or is not present
    if (selected != vr::k_unTrackedDeviceIndexInvalid) {
        bool matched = false;
        for (size_t i = 0; i < vr::k_unMaxTrackedDeviceCount; i++) {
            const auto& vrDevice = VRState::getInstance()->getVrDevice(i);
            if (!vrDevice.bIsConnected)
                continue;
            if (vrDevice.szTrackingSystemId != device.trackingSystem)
                continue;
            if (vrDevice.eDeviceClass == vr::ETrackedDeviceClass::TrackedDeviceClass_TrackingReference)
                continue;
            if (vrDevice.eDeviceClass == vr::ETrackedDeviceClass::TrackedDeviceClass_DisplayRedirect)
                continue;

            if (selected == vrDevice.dwDeviceIndex) {
                matched = true;
                break;
            }
        }

        if (!matched) {
            // Device is no longer present.
            selected = vr::k_unTrackedDeviceIndexInvalid;
        }
    }

    bool standby = calibration.isContinuousCalibration();

    // select the left controller, or the first device that makes sense to select
    if (selected == vr::k_unTrackedDeviceIndexInvalid && !standby) {
        for (size_t i = 0; i < vr::k_unMaxTrackedDeviceCount; i++) {
            const auto& vrDevice = VRState::getInstance()->getVrDevice(i);
            if (!vrDevice.bIsConnected)
                continue;
            if (vrDevice.szTrackingSystemId != device.trackingSystem)
                continue;
            if (vrDevice.eDeviceClass == vr::ETrackedDeviceClass::TrackedDeviceClass_TrackingReference)
                continue;
            if (vrDevice.eDeviceClass == vr::ETrackedDeviceClass::TrackedDeviceClass_DisplayRedirect)
                continue;

            if (vrDevice.eControllerRole == vr::ETrackedControllerRole::TrackedControllerRole_LeftHand) {
                selected = vrDevice.dwDeviceIndex;
                break;
            }
        }

        if (selected == vr::k_unTrackedDeviceIndexInvalid) {
            for (size_t i = 0; i < vr::k_unMaxTrackedDeviceCount; i++) {
                const auto& vrDevice = VRState::getInstance()->getVrDevice(i);
                if (!vrDevice.bIsConnected)
                    continue;
                if (vrDevice.szTrackingSystemId != device.trackingSystem)
                    continue;
                if (vrDevice.eDeviceClass == vr::ETrackedDeviceClass::TrackedDeviceClass_Invalid)
                    continue;
                if (vrDevice.eDeviceClass == vr::ETrackedDeviceClass::TrackedDeviceClass_TrackingReference)
                    continue;
                if (vrDevice.eDeviceClass == vr::ETrackedDeviceClass::TrackedDeviceClass_DisplayRedirect)
                    continue;

                selected = vrDevice.dwDeviceIndex;
                break;
            }
        }
    }

    uint64_t iterator = 0;
    if (selected == vr::k_unTrackedDeviceIndexInvalid && standby) {
        bool present = false;
        for (size_t i = 0; i < vr::k_unMaxTrackedDeviceCount; i++) {
            const auto& vrDevice = VRState::getInstance()->getVrDevice(i);
            if (!vrDevice.bIsConnected)
                continue;
            if (vrDevice.szTrackingSystemId != device.trackingSystem)
                continue;
            if (vrDevice.eDeviceClass == vr::ETrackedDeviceClass::TrackedDeviceClass_TrackingReference)
                continue;
            if (vrDevice.eDeviceClass == vr::ETrackedDeviceClass::TrackedDeviceClass_DisplayRedirect)
                continue;

            if (device.deviceModel != vrDevice.szModel)
                continue;
            if (device.deviceSerialNumber != vrDevice.szSerial)
                continue;

            present = true;
            break;
        }

        if (!present) {
            auto ghostLabel = fmt::format("< {} | {} >", device.deviceModel, device.deviceSerialNumber);
            std::string uniqueId = fmt::format("{}_pass0_{}", ghostLabel, iterator);
            iterator++;
            ImGui::BeginDisabled();
            ImGui::PushStyleColor(ImGuiCol_Header, ImVec4(0.75f, 0.38f, 0.42f, 0.20f));
            ImGui::PushID(uniqueId.c_str());
            ImGui::Selectable(ghostLabel.c_str(), true);
            ImGui::PopID();
            ImGui::PopStyleColor();
            ImGui::EndDisabled();
        }
    }

    iterator = 0;

    for (size_t i = 0; i < vr::k_unMaxTrackedDeviceCount; i++) {
        const auto& vrDevice = VRState::getInstance()->getVrDevice(i);
        if (!vrDevice.bIsConnected)
            continue;
        if (vrDevice.szTrackingSystemId != device.trackingSystem)
            continue;
        if (vrDevice.eDeviceClass == vr::ETrackedDeviceClass::TrackedDeviceClass_TrackingReference)
            continue;
        if (vrDevice.eDeviceClass == vr::ETrackedDeviceClass::TrackedDeviceClass_DisplayRedirect)
            continue;

        auto label = fmt::format("{} | {}", vrDevice.szModel, vrDevice.szSerial);
        std::string uniqueId = fmt::format("{}_pass1_{}", label, iterator);
        iterator++;
        ImGui::PushID(uniqueId.c_str());
        // @TODO: somehow i need to add icons to this
        if (ImGui::Selectable(label.c_str(), selected == vrDevice.dwDeviceIndex)) {
            selected = vrDevice.dwDeviceIndex;
        }
        ImGui::PopID();
    }

    if (selected != device.deviceId && selected < vr::k_unMaxTrackedDeviceCount) {
        const auto& vrDevice = VRState::getInstance()->getVrDevice(selected);
        device.deviceId = selected;
        device.trackingSystem = vrDevice.szTrackingSystemId;
        device.deviceModel = vrDevice.szModel;
        device.deviceSerialNumber = vrDevice.szSerial;
    }
}

inline void buildDeviceSelection(spacecal::TrackingSystemCalibration& calibration)
{
    if (VRState::getInstance()->getTrackingSystemCount() == 0) {
        ImGui::TextWrapped("%s", LOCALE_GET("tracking_system_no_systems").c_str()); // No tracked devices present. Please turn on a device to continue.
        return;
    }

    ImGuiStyle& style = ImGui::GetStyle();
    ImVec2 paneSize(
        (ImGui::GetContentRegionAvail().x - style.ItemSpacing.x) / 2.0f,
        ImGui::GetTextLineHeightWithSpacing() * 5.0f + style.ItemSpacing.y * 8.0f + ImGui::GetTextLineHeight() * 3.0f + style.FramePadding.y * 2.0f);
    float textWrapWidth = paneSize.x - (style.WindowPadding.x * 2.0f);
    std::string refDesc = LOCALE_GET("reference_device_description");
    std::string targetDesc = LOCALE_GET("target_device_description");

    float refDescHeight = ImGui::CalcTextSize(refDesc.c_str(), nullptr, false, textWrapWidth).y;
    float targetDescHeight = ImGui::CalcTextSize(targetDesc.c_str(), nullptr, false, textWrapWidth).y;
    float maxDescHeight = std::max(refDescHeight, targetDescHeight);

    ImGui::BeginCard("left device pane", paneSize, ImGuiChildFlags_Borders);
    {
        ImGui::TextHeading("%s", LOCALE_GET("reference_device").c_str());
        float descStartY = ImGui::GetCursorPosY();
        ImGui::TextWrappedDisabled(refDesc.c_str());
        ImGui::SetCursorPosY(descStartY + maxDescHeight + style.ItemSpacing.y);

        ImGui::PushItemWidth(ImGui::GetContentRegionAvail().x);
        std::string refPreview = calibration.referenceDevice.trackingSystem.empty() ? LOCALE_GET("select_reference_device") : getTrackingSystemFriendlyName(calibration.referenceDevice.trackingSystem);
        if (ImGui::BeginCombo("##ReferenceTrackingSystem", refPreview.c_str())) {
            for (size_t i = 0; i < VRState::getInstance()->getTrackingSystemCount(); i++) {
                const std::string& szTrackingSystemName = VRState::getInstance()->getTrackingSystem(i);
                const std::string szFriendlyName = getTrackingSystemFriendlyName(szTrackingSystemName);

                bool isSelected = (calibration.referenceDevice.trackingSystem == szTrackingSystemName);
                if (ImGui::Selectable(szFriendlyName.c_str(), isSelected)) {
                    calibration.referenceDevice.trackingSystem = szTrackingSystemName;
                    // if ref space is now the target space, target should be unset
                    // @TODO: should we pick the first tracking system that makes sense instead?
                    if (calibration.referenceDevice.trackingSystem == calibration.targetDevice.trackingSystem)
                        calibration.targetDevice.trackingSystem = "";
                }

                if (isSelected)
                    ImGui::SetItemDefaultFocus();
            }
            ImGui::EndCombo();
        }

        buildDeviceSelection(calibration, calibration.referenceDevice);
        ImGui::PopItemWidth();
    }
    ImGui::EndCard();

    ImGui::SameLine();

    ImGui::BeginCard("right device pane", paneSize, ImGuiChildFlags_Borders);
    {
        ImGui::TextHeading("%s", LOCALE_GET("target_device").c_str());
        float descStartY = ImGui::GetCursorPosY();
        ImGui::TextWrappedDisabled(targetDesc.c_str());
        ImGui::SetCursorPosY(descStartY + maxDescHeight + style.ItemSpacing.y);

        ImGui::PushItemWidth(ImGui::GetContentRegionAvail().x);
        // target tracking system list is tracking system list EXCLUDING reference tracking system. one may NOT calibrate two devices of the same tracking system!
        std::string targetPreview = calibration.targetDevice.trackingSystem.empty() ? LOCALE_GET("select_target_device") : getTrackingSystemFriendlyName(calibration.targetDevice.trackingSystem);
        if (ImGui::BeginCombo("##TargetTrackingSystem", targetPreview.c_str())) {
            for (size_t i = 0; i < VRState::getInstance()->getTrackingSystemCount(); i++) {
                const std::string& szTrackingSystemName = VRState::getInstance()->getTrackingSystem(i);

                // target cannot be the reference space
                if (szTrackingSystemName == calibration.referenceDevice.trackingSystem)
                    continue;

                const std::string szFriendlyName = getTrackingSystemFriendlyName(szTrackingSystemName);
                bool isSelected = (calibration.targetDevice.trackingSystem == szTrackingSystemName);

                if (ImGui::Selectable(szFriendlyName.c_str(), isSelected)) {
                    calibration.targetDevice.trackingSystem = szTrackingSystemName;
                }

                if (isSelected)
                    ImGui::SetItemDefaultFocus();
            }
            ImGui::EndCombo();
        }

        buildDeviceSelection(calibration, calibration.targetDevice);
        ImGui::PopItemWidth();
    }
    ImGui::EndCard();

    if (ImGui::Button(LOCALE_GET("identify_selected_devices").c_str(), ImVec2(paneSize.x, ImGui::GetTextLineHeightWithSpacing() + 4.0f))) {
        // @TODO: non-blocking ; blocks for 500ms rn :(
        for (size_t i = 0; i < 100; ++i) {
            VRState::getInstance()->identifyDevice(calibration.targetDevice.deviceId);
            VRState::getInstance()->identifyDevice(calibration.referenceDevice.deviceId);
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        // trackers can't vibrate, and only SteamVR itself can make them blink
        const auto isTracker = [](const vr::TrackedDeviceIndex_t device) {
            return device < vr::k_unMaxTrackedDeviceCount && vr::VRSystem()
                && vr::VRSystem()->GetTrackedDeviceClass(device) == vr::TrackedDeviceClass_GenericTracker;
        };
        if (isTracker(calibration.targetDevice.deviceId) || isTracker(calibration.referenceDevice.deviceId))
            ImGui::OpenPopup("identify_tracker");
    }
    if (ImGui::BeginPopup("identify_tracker")) {
        ImGui::TextUnformatted("Controllers buzz, but trackers can't.");
        ImGui::TextUnformatted("To make a tracker's light blink, open Manage Trackers in SteamVR's settings and click Identify Tracker.");
        if (ImGui::Button("Got it"))
            ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }

    ImGui::SameLine();

    if (ImGui::Button(LOCALE_GET("identify_auto_detect_devices").c_str(), ImVec2(paneSize.x, ImGui::GetTextLineHeightWithSpacing() + 4.0f))) {
        calibration.autoDetectDevices();
    }
}

inline bool isSpacecalRunningStateOk()
{
    return VRState::getInstance()->isSteamVrAvailable() && CalibrationManager::getInstance()->getIpcClient().IsConnected();
}

inline void buildCalibrationCommonControls(spacecal::TrackingSystemCalibration& calibration)
{
    auto& io = ImGui::GetIO();
    ImGuiStyle& style = ImGui::GetStyle();
    ImGui::NewLine();

    float width = ImGui::GetContentRegionAvail().x - style.FramePadding.x * 2.0f;
    float scale = 1.0f / 2.0f;
    if (calibration.isValidCalibration()) {
        width -= style.FramePadding.x * 2.0f;
        scale = (1.0f / 4.0f);
    }

    ImGui::BeginDisabled(!calibration.devicesAreValid());

    if (ImGui::IconButton(ICON_MS_PLAY_ARROW, LOCALE_GET("calibration_action_start").c_str(), ImVec2(width * scale, ImGui::GetTextLineHeight() * 2))) {
        calibration.start();
    }

    // continuous calibration would pause these and throw away the base station poses they hold on to
    const bool bAutoCalibration = calibration.holdBaseStations || calibration.movesTrackersBack();

    ImGui::SameLine();
    ImGui::BeginDisabled(bAutoCalibration);
    if (ImGui::IconButton(ICON_MS_SYNC, LOCALE_GET("calibration_action_continuous").c_str(), ImVec2(width * scale, ImGui::GetTextLineHeight() * 2))) {
        calibration.startContinuous();
    }
    ImGui::EndDisabled();

    ImGui::EndDisabled();

    if (calibration.isValidCalibration()) {
        ImGui::SameLine();
        if (ImGui::IconButton(ICON_MS_CLOSE, LOCALE_GET("calibration_action_clear").c_str(), ImVec2(width * scale, ImGui::GetTextLineHeight() * 2))) {
            calibration.clearCurrentCalibration();
            calibration.reset();
        }

        ImGui::SameLine();
        if (ImGui::IconButton(ICON_MS_EDIT, LOCALE_GET("calibration_action_edit").c_str(), ImVec2(width * scale, ImGui::GetTextLineHeight() * 2))) {
            calibration.state = CalibrationState::EDITING;

            // decompose the quaternion to degrees ONCE to prevent the ui from freaking out
            Eigen::Vector3d calibratedRotationEuler = calibration.calibratedRotation.toRotationMatrix().canonicalEulerAngles(2, 1, 0) * (180.0 / EIGEN_PI);
            calibration.editingRotationYawDeg = calibratedRotationEuler(0);
            calibration.editingRotationPitchDeg = calibratedRotationEuler(1);
            calibration.editingRotationRollDeg = calibratedRotationEuler(2);
        }
    }

    ImGui::NewLine();
    auto speed = calibration.calibrationSpeed;

    ImGui::PushStyleVar(ImGuiStyleVar_CellPadding, ImVec2(ImGui::GetStyle().CellPadding.x + ImGui::GetStyle().ItemSpacing.x, ImGui::GetStyle().CellPadding.y));
    if (ImGui::BeginTable("SpeedSelectionTable", 4, ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_PadOuterX)) {
        ImGui::TableSetupColumn("Label", ImGuiTableColumnFlags_WidthStretch);
        ImGui::TableSetupColumn("Fast", ImGuiTableColumnFlags_WidthFixed);
        ImGui::TableSetupColumn("Slow", ImGuiTableColumnFlags_WidthFixed);
        ImGui::TableSetupColumn("VerySlow", ImGuiTableColumnFlags_WidthFixed);

        ImGui::TableNextRow();

        ImGui::TableNextColumn();
        ImGui::TextUnformatted(LOCALE_GET("calibration_speed").c_str());
        ImGui::TextWrappedDisabled(LOCALE_GET("calibration_speed_description").c_str());

        ImGui::TableNextColumn();
        if (ImGui::RadioButton(LOCALE_GET("calibration_speed_fast").c_str(), speed == CalibrationSpeed::FAST)) {
            calibration.calibrationSpeed = CalibrationSpeed::FAST;
            calibration.clearSamples();
        }

        ImGui::TableNextColumn();
        if (ImGui::RadioButton(LOCALE_GET("calibration_speed_slow").c_str(), speed == CalibrationSpeed::SLOW)) {
            calibration.calibrationSpeed = CalibrationSpeed::SLOW;
            calibration.clearSamples();
        }

        ImGui::TableNextColumn();
        if (ImGui::RadioButton(LOCALE_GET("calibration_speed_very_slow").c_str(), speed == CalibrationSpeed::VERY_SLOW)) {
            calibration.calibrationSpeed = CalibrationSpeed::VERY_SLOW;
            calibration.clearSamples();
        }

        ImGui::EndTable();
    }
    ImGui::PopStyleVar();
    if (bAutoCalibration && !calibration.isContinuousCalibration()) {
        ImGui::TextWrappedDisabled(LOCALE_GET("continuous_disabled").c_str());
    }
    ImGui::NewLine();

    // continuous settings
    if (calibration.isContinuousCalibration()) {
        if (ImGui::Checkbox(LOCALE_GET("continuous_hide_tracker").c_str(), &calibration.hideContinuousTracker)) {
            CalibrationManager::getInstance()->saveConfig();
        }

        if (g_state.bIsSettingsAdvanced) {
            if (ImGui::CheckboxWithDescription(LOCALE_GET("continuous_relative_calibration").c_str(), &calibration.isRelativeCalibration, LOCALE_GET("continuous_relative_calibration_description").c_str())) {
                calibration.forceNextCalibration();
            }
        }
    }
    if (g_state.bIsSettingsAdvanced) {
        ImGui::CheckboxWithDescription(LOCALE_GET("settings_autofix_playspace_jumps").c_str(), &calibration.autoFixPlayspaceJumps, LOCALE_GET("settings_autofix_playspace_jumps_description").c_str());
        ImGui::CheckboxWithDescription(LOCALE_GET("settings_enforce_minimum_rotation_variance").c_str(), &calibration.enforceMinimumRotationVariance, LOCALE_GET("settings_enforce_minimum_rotation_variance_description").c_str());
    }
}

inline void drawTroubleshootView()
{
    if (!VRState::getInstance()->isSteamVrAvailable()) {
        ImGui::TextWrapped("%s", LOCALE_GET("steamvr_unavailable").c_str());
        vr::EVRInitError eVrErr = VRState::getInstance()->getVrInitError();
        switch (eVrErr) {
        case vr::EVRInitError::VRInitError_Driver_WirelessHmdNotConnected:
            ImGui::TextWrapped("%s", LOCALE_GET("vr_troubleshooting_connect_steamlink").c_str());
            break;
        case vr::EVRInitError::VRInitError_Init_HmdNotFound:
            ImGui::TextWrapped("%s", LOCALE_GET("vr_troubleshooting_hmd_not_found").c_str());
            break;
        default:
            // need to pass by ref, cant pass as literal value
            uint32_t dwVrErr = (uint32_t)eVrErr;
            ImGui::TextWrapped("%s", LOCALE_FORMAT("vr_troubleshooting_generic", dwVrErr, eVrErr).c_str());
            break;
        }
    } else if (!CalibrationManager::getInstance()->getIpcClient().IsConnected()) {
        ImGui::TextWrapped("%s", LOCALE_GET("ipc_unavailable").c_str());

        // looks through SteamVR's folders, so only once
        static const bool s_hasConflict = VRState::getInstance()->isSpaceCalibratorDriverAvailable() && VRState::getInstance()->isConflictingDriverInstalled();
        if (s_hasConflict) {
            if (ImGui::Button(fmt::format("{} {}", ICON_MS_CONSTRUCTION, LOCALE_GET("ipc_unvailable_auto_fix")).c_str())) {
                VRState::getInstance()->removeConflictingDrivers();
                VRState::getInstance()->registerSpaceCalibratorDriver();
            }
        }

        ImGui::TextWrappedDisabled(LOCALE_GET("ipc_unvailable_auto_fix_note_reboot").c_str());

    } else {
        ImGui::TextWrapped("%s", LOCALE_GET("error_unknown_catastrophic").c_str());
    }
}

inline void buildLocaleSelector()
{
    ImGui::TextUnformatted(LOCALE_GET("settings_locale").c_str());
    ImGui::SameLine();

    std::string& szLocale = ConfigurationManager::getInstance()->getConfiguration()->ui_locale;
    Locale eLocale = LocalisationManager::getInstance()->getLocaleFromRegionString(szLocale);
    std::string selectedLocaleNativeName = LocalisationManager::getInstance()->getNativeTongueLocaleName(eLocale);

    std::string selectedLocale = fmt::format("languages_{}", szLocale);
    std::string displaySelectedLocaleName = fmt::format("{} ({})", LOCALE_GET(selectedLocale), selectedLocaleNativeName);

    if (ImGui::BeginCombo("##LocalePicker", displaySelectedLocaleName.c_str())) {
        for (size_t i = 0; i < (size_t)Locale::Count; i++) {
            const Locale eThisLocale = (Locale)i;
            std::string thisLocaleId = LocalisationManager::getInstance()->getLocaleAsRegionString(eThisLocale);
            std::string thisLocaleString = fmt::format("languages_{}", thisLocaleId);

            std::string friendlyLocaleString = LOCALE_GET(thisLocaleString);
            std::string localeNativeName = LocalisationManager::getInstance()->getNativeTongueLocaleName(eThisLocale);

            // German (Deustche)
            std::string displayLocaleName = fmt::format("{} ({})", friendlyLocaleString, localeNativeName);

            bool isSelected = (eLocale == eThisLocale);

            if (ImGui::Selectable(displayLocaleName.c_str(), isSelected)) {
                szLocale = thisLocaleId;
                // apply locale to UI
                LocalisationManager::getInstance()->setLocale(eThisLocale);
                ConfigurationManager::getInstance()->saveConfiguration();
            }

            if (isSelected)
                ImGui::SetItemDefaultFocus();
        }
        ImGui::EndCombo();
    }
}

struct PlotUiState {
    double referenceTime = 0.0;
    bool wasHoveredThisFrame = false;

    std::vector<double> calAppliedTimeBuffer;
    std::vector<double> calByRelPoseTimeBuffer;
    std::vector<int> currentGraphIndexes;
    ImPlotColormap axisVarianceColormap = 0;
    bool colormapInitialized = false;
};

PlotUiState g_PlotUiState;

constexpr size_t k_INVALID_OFFSET = (size_t)(-1);

enum class SeriesType {
    Scalar,
    Vector3d,
    CustomFunc
};

struct GraphConfig {
    const char* menuName = nullptr;
    const char* menuId = nullptr;
    const char* szAxisUnits = nullptr;
    SeriesType type = SeriesType::Scalar;
    size_t offset = k_INVALID_OFFSET;
    /**
     * weird graph rendering (eg fills or a constant line). this renders inside an active implot context so dont call implot::begin or end
     *
     * @param render_sample_count   the amount of samples we are rendering for this graph
     * @param baseSpec              implot rendering params
     */
    void (*customRenderFunc)(const CalibrationErrorMetrics& metrics, int render_sample_count, const ImPlotSpec& baseSpec) = nullptr;
    double yLimit = 0.0;
    double xScale = 1.0; // used for eg zooming in to specific graphs like velocity
    ImPlotAxisFlags yFlags = ImPlotAxisFlags_AutoFit | ImPlotAxisFlags_RangeFit;

    // ptr to next graph config to draw in the same plot
    const GraphConfig* pNext = nullptr;
};

void addApplyTicks()
{
    ImPlotSpec defaultSpec;

    if (g_PlotUiState.calAppliedTimeBuffer.empty()) {
        double x = -HUGE_VAL;
        ImPlot::PlotInfLines("##CalibrationAppliedTime", &x, 1, defaultSpec);
    } else {
        ImPlot::PlotInfLines("##CalibrationAppliedTime", g_PlotUiState.calAppliedTimeBuffer.data(), static_cast<int>(g_PlotUiState.calAppliedTimeBuffer.size()), defaultSpec);
    }

    if (g_PlotUiState.calByRelPoseTimeBuffer.empty()) {
        double x = -HUGE_VAL;
        ImPlot::PlotInfLines("##CalibrationAppliedTimeByRelPose", &x, 1, defaultSpec);
    } else {
        ImPlot::PlotInfLines("##CalibrationAppliedTimeByRelPose", g_PlotUiState.calByRelPoseTimeBuffer.data(), static_cast<int>(g_PlotUiState.calByRelPoseTimeBuffer.size()), defaultSpec);
    }

    if (ImPlot::IsPlotHovered()) {

        ImPlotSpec tagSpec;
        tagSpec.LineColor = ImVec4(0.5f, 0.5f, 1.0f, 1.0f);
        double lastMouseX = ImPlot::GetPlotMousePos().x;
        ImPlot::PlotInfLines("##TagLine", &lastMouseX, 1, tagSpec);
        g_PlotUiState.wasHoveredThisFrame = true;
    }
}

void drawGraphSeriesChain(const GraphConfig* cfg, const char* pMetricsAddress, const CalibrationErrorMetrics& metrics, int count)
{
    ImPlotSpec spec;

    static thread_local std::vector<TimeSeries<double>::TimeSeriesSample> scalarScratch;
    static thread_local std::vector<TimeSeries<Eigen::Vector3d>::TimeSeriesSample> vec3Scratch;

    while (cfg != nullptr) {
        if (cfg->type == SeriesType::CustomFunc && cfg->customRenderFunc != nullptr) {
            cfg->customRenderFunc(metrics, count, spec);
        } else if (cfg->type == SeriesType::Scalar) {
            const auto& ts = *reinterpret_cast<const TimeSeries<double>*>(pMetricsAddress + cfg->offset);
            if (ts.size() > 0) {
                scalarScratch.clear();
                scalarScratch.reserve(ts.size());
                for (int i = 0; i < ts.size(); i++) {
                    scalarScratch.push_back({ g_PlotUiState.referenceTime - ts[i].time, ts[i].value });
                }
                spec.Stride = static_cast<int>(sizeof(scalarScratch[0]));
                ImPlot::PlotLine(cfg->menuName, &scalarScratch[0].time, &scalarScratch[0].value, static_cast<int>(scalarScratch.size()), spec);
            }
        } else if (cfg->type == SeriesType::Vector3d) {
            const auto& ts = *reinterpret_cast<const TimeSeries<Eigen::Vector3d>*>(pMetricsAddress + cfg->offset);
            if (ts.size() > 0) {
                vec3Scratch.clear();
                vec3Scratch.reserve(ts.size());
                for (int i = 0; i < ts.size(); i++) {
                    vec3Scratch.push_back({ g_PlotUiState.referenceTime - ts[i].time, ts[i].value });
                }
                spec.Stride = static_cast<int>(sizeof(vec3Scratch[0]));
                std::string labelX = fmt::format("{}.X", cfg->menuName);
                std::string labelY = fmt::format("{}.Y", cfg->menuName);
                std::string labelZ = fmt::format("{}.Z", cfg->menuName);

                ImPlot::PlotLine(labelX.c_str(), &vec3Scratch[0].time, &vec3Scratch[0].value.x(), static_cast<int>(vec3Scratch.size()), spec);
                ImPlot::PlotLine(labelY.c_str(), &vec3Scratch[0].time, &vec3Scratch[0].value.y(), static_cast<int>(vec3Scratch.size()), spec);
                ImPlot::PlotLine(labelZ.c_str(), &vec3Scratch[0].time, &vec3Scratch[0].value.z(), static_cast<int>(vec3Scratch.size()), spec);
            }
        }
        cfg = cfg->pNext;
    }
}

void drawComposedPlot(double timeSpan, const GraphConfig* rootCfg, const CalibrationErrorMetrics& metrics)
{
    if (ImPlot::BeginPlot(rootCfg->menuId, ImVec2(-1, 0), ImPlotFlags_None)) {
        ImPlot::SetupAxes(nullptr, rootCfg->szAxisUnits, 0, rootCfg->yFlags);
        ImPlot::SetupAxisLimits(ImAxis_X1, timeSpan * rootCfg->xScale, 0, ImGuiCond_Always);
        ImPlot::SetupAxisLimits(ImAxis_Y1, 0, rootCfg->yLimit, ImGuiCond_Appearing);

        addApplyTicks();

        const char* pMetricsAddress = reinterpret_cast<const char*>(&metrics);
        int maxCount = metrics.axisIndependence.size();

        drawGraphSeriesChain(rootCfg, pMetricsAddress, metrics, maxCount);

        ImPlot::EndPlot();
    }
}

void drawAxisVariancePlot(const CalibrationErrorMetrics& metrics, int render_sample_count, const ImPlotSpec& baseSpec)
{
    if (!g_PlotUiState.colormapInitialized) {
        g_PlotUiState.colormapInitialized = true;
        ImVec4 colors[] = { ImPlot::GetColormapColor(0), ImPlot::GetColormapColor(1), { 1, 0, 0, 1 }, { 0, 1, 0, 1 }, { 0.5, 0.5, 0.5, 1 } };
        g_PlotUiState.axisVarianceColormap = ImPlot::AddColormap("AxisVarianceColormap", colors, std::size(colors));
    }

    const auto& ts = metrics.axisIndependence;
    if (ts.size() <= 0)
        return;

    static thread_local std::vector<TimeSeries<double>::TimeSeriesSample> scratch;
    scratch.clear();
    scratch.reserve(ts.size());
    for (int i = 0; i < ts.size(); i++) {
        scratch.push_back({ g_PlotUiState.referenceTime - ts[i].time, ts[i].value });
    }

    ImPlot::PushColormap(g_PlotUiState.axisVarianceColormap);
    const auto& rawData = ts.data();
    int stride = (int)(sizeof(scratch[0]));

    std::vector<double> threshLine(render_sample_count, k_MAX_AXIS_VARIANCE_THRESHOLD);
    std::vector<double> zeroLine(render_sample_count, 0.0);

    ImPlotSpec lowSpec = baseSpec;
    lowSpec.LineColor = ImVec4(1, 0, 0, 1);
    lowSpec.FillAlpha = 0.5f;
    lowSpec.Stride = stride;

    ImPlotSpec highSpec = baseSpec;
    highSpec.LineColor = ImVec4(0, 1, 0, 1);
    highSpec.FillAlpha = 0.5f;
    highSpec.Stride = stride;

    ImPlot::PlotShaded("##VarianceLow", &scratch[0].time, &scratch[0].value, zeroLine.data(), (int)zeroLine.size(), lowSpec);
    ImPlot::PlotShaded("##VarianceHigh", &scratch[0].time, &scratch[0].value, threshLine.data(), (int)threshLine.size(), highSpec);
    ImPlot::PopColormap(1);
}

// these are defomed outside the array for the linked list to work

// axis variance needs custom func for the draw line
static const GraphConfig g_varLineNode { "Datapoint", "##Axis variance", nullptr, SeriesType::Scalar, offsetof(CalibrationErrorMetrics, axisIndependence), nullptr, 0.003, 1.0, ImPlotAxisFlags_AutoFit | ImPlotAxisFlags_RangeFit, /* .pNext = */ nullptr };
static const GraphConfig g_varianceRoot { "Axis Variance", "##Axis variance", nullptr, SeriesType::CustomFunc, 0, drawAxisVariancePlot, 0.003, 1.0, ImPlotAxisFlags_AutoFit | ImPlotAxisFlags_RangeFit, /* .pNext = */ &g_varLineNode };

// temp for seeing how bad latency really is
static const GraphConfig g_referencePoseVelocity { "Reference Velocity", "##hmdVelocity", "m/s", SeriesType::Scalar, offsetof(CalibrationErrorMetrics, pose_ref_velocity_mag), nullptr, 0.003, 0.05, ImPlotAxisFlags_AutoFit | ImPlotAxisFlags_RangeFit, /* .pNext = */ nullptr };
static const GraphConfig g_targetPoseVelocity { "Target Velocity", "##targetVelocity", "m/s", SeriesType::Scalar, offsetof(CalibrationErrorMetrics, pose_tgt_velocity_mag), nullptr, 0.003, 0.05, ImPlotAxisFlags_AutoFit | ImPlotAxisFlags_RangeFit, /* .pNext = */ &g_referencePoseVelocity };

const GraphConfig g_graph_data[] = {
    g_varianceRoot,
    g_targetPoseVelocity,
    { "Offset: Raw Computed", "##posOffsetRawComputed", "mm", SeriesType::Vector3d, offsetof(CalibrationErrorMetrics, posOffset_rawComputed), nullptr, 200.0 },
    { "Offset: Current Calibration", "##posOffsetCurrentCal", "mm", SeriesType::Vector3d, offsetof(CalibrationErrorMetrics, posOffset_currentCal), nullptr, 200.0 },
    { "Offset: RMS error", "##posOffsetRMSError", "mm", SeriesType::Vector3d, offsetof(CalibrationErrorMetrics, posOffset_rmsError), nullptr, 200.0 },
    { "Retargeting RMS Error", "##rmsError", "ms", SeriesType::Scalar, offsetof(CalibrationErrorMetrics, rmsError), nullptr, 200.0 },
    { "Processing time", "##Computation Time", "ms", SeriesType::Scalar, offsetof(CalibrationErrorMetrics, computationTime), nullptr, 200.0 },
};

constexpr size_t k_NUM_GRAPHS = ARRAY_SIZE(g_graph_data);

void draw_error_graphs(const std::string& targetDeviceName, double timeSpan, double currentTimestamp, const CalibrationErrorMetrics& metrics)
{
    constexpr int k_ROWS = 2;
    constexpr int k_COLS = (k_NUM_GRAPHS + k_ROWS - 1) / k_ROWS;
    constexpr int k_TOTAL_PLOTS = k_ROWS * k_COLS;

    if (g_PlotUiState.currentGraphIndexes.size() < k_TOTAL_PLOTS) {
        while (g_PlotUiState.currentGraphIndexes.size() < k_TOTAL_PLOTS) {
            g_PlotUiState.currentGraphIndexes.push_back(static_cast<int>(g_PlotUiState.currentGraphIndexes.size()) % (int)k_NUM_GRAPHS);
        }
    }

    g_PlotUiState.wasHoveredThisFrame = false;
    auto avail = ImGui::GetContentRegionAvail();

    ImGui::PushStyleColor(ImGuiCol_TableRowBg, ImVec4(0, 0, 0, 0));
    ImGui::PushStyleColor(ImGuiCol_TableRowBgAlt, ImVec4(0, 0, 0, 0));
    ImPlot::PushStyleColor(ImPlotCol_FrameBg, ImVec4(0, 0, 0, 0));

    std::string childId = fmt::format("##MetricsPanel_{}", targetDeviceName);
    if (!ImGui::BeginChild(childId.c_str(), avail, false, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoFocusOnAppearing)) {
        ImGui::EndChild();
        ImPlot::PopStyleColor(1);
        ImGui::PopStyleColor(2);
        return;
    }

    std::string tableId = fmt::format("##MetricsTable_{}", targetDeviceName);
    if (!ImGui::BeginTable(tableId.c_str(), k_COLS, ImGuiTableFlags_RowBg)) {
        ImGui::EndChild();
        ImPlot::PopStyleColor(1);
        ImGui::PopStyleColor(2);
        return;
    }

    g_PlotUiState.referenceTime = currentTimestamp;

    g_PlotUiState.calAppliedTimeBuffer.clear();
    g_PlotUiState.calByRelPoseTimeBuffer.clear();
    for (const auto& sample : metrics.calibrationApplied.data()) {
        if (sample.value)
            g_PlotUiState.calAppliedTimeBuffer.push_back(g_PlotUiState.referenceTime - sample.time);
        else
            g_PlotUiState.calByRelPoseTimeBuffer.push_back(g_PlotUiState.referenceTime - sample.time);
    }

    const char* pMetricsAddress = reinterpret_cast<const char*>(&metrics);

    for (int r = 0; r < k_ROWS; r++) {
        ImGui::TableNextRow();
        for (int c = 0; c < k_COLS; c++) {
            int idx = r * k_COLS + c;
            if (idx >= k_NUM_GRAPHS) {
                continue;
            }

            ImGui::TableSetColumnIndex(c);
            ImGui::PushID(idx);

            ImGui::SetNextItemWidth(ImGui::GetColumnWidth());
            if (ImGui::BeginCombo("", g_graph_data[g_PlotUiState.currentGraphIndexes[idx]].menuName, 0)) {
                for (int j = 0; j < k_NUM_GRAPHS; j++) {
                    bool isSelected = (j == g_PlotUiState.currentGraphIndexes[idx]);
                    if (ImGui::Selectable(g_graph_data[j].menuName, isSelected)) {
                        g_PlotUiState.currentGraphIndexes[idx] = j;
                    }
                    if (isSelected)
                        ImGui::SetItemDefaultFocus();
                }
                ImGui::EndCombo();
            }

            const auto& rootCfg = g_graph_data[g_PlotUiState.currentGraphIndexes[idx]];
            drawComposedPlot(timeSpan, &rootCfg, metrics);

            ImGui::PopID();
        }
    }

    ImGui::EndTable();
    ImGui::EndChild();

    ImPlot::PopStyleColor(1);
    ImGui::PopStyleColor(2);
}

void page_calibration(double currentTime)
{
    ImGui::TextTitle("%s", LOCALE_GET("calibration_title").c_str());
    ImGui::Separator();

    if (!isSpacecalRunningStateOk()) {
        drawTroubleshootView();
    } else {
        const size_t dwNumCalibrations = spacecal::CalibrationManager::getInstance()->getCalibrationCount();

        if (dwNumCalibrations == 0) {
            // @TODO: no calibrations edge case handling
            ImGui::TextTitle("%s", LOCALE_GET("calibration_count_none").c_str());
        }

        for (size_t i = 0; i < dwNumCalibrations; i++) {
            spacecal::TrackingSystemCalibration& calibration = spacecal::CalibrationManager::getInstance()->getCalibration(i);
            ImGui::PushID(fmt::format("calibration_id__{}", i).c_str());

            // only a warning. it goes away with the next calibration
            if (calibration.stationMoved && ConfigurationManager::getInstance()->getConfiguration()->warn_station_moves) {
                ImGui::BeginCard("station_moved");
                ImGui::TextWrappedColored(Colors::Yellow, "Base station move detected. Recalibration recommended.");
                ImGui::TextWrappedDisabled("All your trackers moved together while your headset didn't, which is what happens when a base station gets bumped. SteamVR doesn't correct that by itself. Calibrate again to put them back.");
                if (ImGui::Button("Dismiss"))
                    calibration.stationMoved = false;
                ImGui::EndCard();
            }

            // with these on, it only has to be calibrated once. holding the base stations starts with the next calibration
            const bool bFixesOn = calibration.holdBaseStations && calibration.realignAfterSleep && calibration.realignAfterRestart;
            const bool bStaysCalibrated = bFixesOn && !calibration.stationReferences.empty();

            std::string szCalibrationStatusIcon = "";
            std::string szCalibrationStatusMessage = "";
            std::string szCalibrationStatusDescription = "";
            switch (calibration.state) {
            default:
            case CalibrationState::NONE:
                if (calibration.isValidCalibration()) {
                    szCalibrationStatusIcon = ICON_MS_TASK_ALT;
                    szCalibrationStatusMessage = bStaysCalibrated ? "calibration_status_auto" : "calibration_status_standard";
                    szCalibrationStatusDescription = bStaysCalibrated ? "calibration_status_auto_description" : "calibration_status_standard_description";
                } else {
                    szCalibrationStatusIcon = ICON_MS_HELP;
                    szCalibrationStatusMessage = "calibration_status_none";
                    szCalibrationStatusDescription = bFixesOn ? "calibration_status_none_auto_description" : "calibration_status_none_description";
                }
                break;
            case CalibrationState::EDITING:
                szCalibrationStatusIcon = ICON_MS_EDIT;
                szCalibrationStatusMessage = "calibration_status_edit";
                szCalibrationStatusDescription = "calibration_status_edit_description";
                break;
            case CalibrationState::CONTINUOUS:
            case CalibrationState::CONTINUOUS_IDLE:
            case CalibrationState::AUTO_DETECT_DEVICES_CONTINUOUS:
                szCalibrationStatusIcon = ICON_MS_SYNC;
                szCalibrationStatusMessage = "calibration_status_continuous";
                szCalibrationStatusDescription = "calibration_status_continuous_description";
                break;
            case CalibrationState::AUTO_DETECT_DEVICES_STANDARD:
            case CalibrationState::SAMPLE:
            case CalibrationState::START:
                szCalibrationStatusIcon = ICON_MS_TASK_ALT;
                szCalibrationStatusMessage = "calibration_status_standard";
                szCalibrationStatusDescription = "calibration_status_standard_description";
                break;
            }

            // status card drawing
            {
                ImGui::BeginCard(fmt::format("calibration_status__{}", i).c_str());

                ImGui::TextHeading("%s", fmt::format("{} {}", szCalibrationStatusIcon, LOCALE_GET(szCalibrationStatusMessage)).c_str());
                ImGui::TextWrappedDisabled(LOCALE_GET(szCalibrationStatusDescription).c_str());

                if (calibration.isContinuousCalibration()) {
                    // continuous is an indeterminate calibration, ie we cant compute a "percentage" for it
                    ImGui::AlignTextToFramePadding();
                    ImGui::TextHeading("%s", LOCALE_GET("calibration_progress").c_str());
                    ImGui::SameLine();
                    ImGui::ProgressBar(-0.25f * (float)ImGui::GetTime(), ImVec2(-FLT_MIN, 0.0f), "");
                } else if (calibration.isCalibrating()) {
                    // standard calibration
                    ImGui::TextWrappedDisabled(LOCALE_GET("calibration_info_move_around_insufficient_samples").c_str());
                    float fCalibrationProgressPercent = calibration.getCalibrationProgress() * 100.0f;
                    ImGui::AlignTextToFramePadding();
                    ImGui::TextHeading("%s", LOCALE_GET("calibration_progress").c_str());
                    ImGui::SameLine();
                    ImGui::ProgressBar(calibration.getCalibrationProgress(), ImVec2(-FLT_MIN, 0), fmt::format("{:.2f}%", fCalibrationProgressPercent).c_str());
                }

                ImGui::EndCard();
            }

            if (calibration.state == CalibrationState::AUTO_DETECT_DEVICES_STANDARD || calibration.state == CalibrationState::AUTO_DETECT_DEVICES_CONTINUOUS) {
                ImGui::BeginCard("auto_detecting");
                ImGui::TextWrapped("%s", LOCALE_GET("auto_detect_running").c_str());
                ImGui::EndCard();
            }

            if ((calibration.state == CalibrationState::NONE || calibration.state == CalibrationState::CONTINUOUS_IDLE) && calibration.stopReason != CalibrationStopReason::None) {
                ImGui::BeginCardDanger("calibration_stopped");
                const char* szReason = "";
                bool bFailed = true; // as opposed to stopped early
                switch (calibration.stopReason) {
                case CalibrationStopReason::TargetNotTracking:
                    szReason = "calibration_stopped_target_not_tracking";
                    bFailed = false;
                    break;
                case CalibrationStopReason::ReferenceNotTracking:
                    szReason = "calibration_stopped_reference_not_tracking";
                    bFailed = false;
                    break;
                case CalibrationStopReason::TargetNotMoving:
                    szReason = "calibration_failed_target_not_moving";
                    break;
                case CalibrationStopReason::ReferenceNotMoving:
                    szReason = "calibration_failed_reference_not_moving";
                    break;
                case CalibrationStopReason::NotMovingTogether:
                    szReason = "calibration_failed_not_together";
                    break;
                case CalibrationStopReason::NothingDetected:
                    szReason = "auto_detect_failed";
                    bFailed = false;
                    break;
                default:
                    szReason = "calibration_failed_not_enough_turning";
                    break;
                }
                ImGui::TextWrapped("%s", LOCALE_GET(szReason).c_str());
                if (bFailed && calibration.isValidCalibration())
                    ImGui::TextWrapped("%s", LOCALE_GET("calibration_failed_kept_previous").c_str());
                ImGui::EndCardDanger();
            }

            auto hmdMeta = VRState::getInstance()->getHmdMeta();
            if ((g_state.bIsSettingsAdvanced && !g_state.bIgnoreStageTrackingWarning) && hmdMeta.isVirtualDesktopAvailable && /* VRState::getInstance()->isHmdVirtualDesktop() && */ !hmdMeta.VD_stageTrackingEnabled) {
                // clang-format off
                if (hmdMeta.VD_hmdModel == ipc::protocol::VD_HmdModel_OculusGo || hmdMeta.VD_hmdModel == ipc::protocol::VD_HmdModel_OculusQuest || hmdMeta.VD_hmdModel == ipc::protocol::VD_HmdModel_OculusQuest2 ||
                    hmdMeta.VD_hmdModel == ipc::protocol::VD_HmdModel_MetaQuestPro || hmdMeta.VD_hmdModel == ipc::protocol::VD_HmdModel_MetaQuest3 || hmdMeta.VD_hmdModel == ipc::protocol::VD_HmdModel_MetaQuest3S ||
                    hmdMeta.VD_hmdModel == ipc::protocol::VD_HmdModel_SamsungMoohan) {
                // clang-format on

                    ImGui::BeginCardDanger("calibration_no_stage_tracking");
                    ImGui::TextWrapped("%s", LOCALE_GET("calibration_warning_stage_tracking_disabled").c_str());

                    if (g_state.bIsSettingsAdvanced) {
                        if (ImGui::IconButton(ICON_MS_VISIBILITY_OFF, LOCALE_GET("calibration_warning_stage_tracking_disabled_ignore_button").c_str())) {
                            ConfigurationManager::getInstance()->getConfiguration()->ignore_stage_tracking_warning = true;
                            ConfigurationManager::getInstance()->saveConfiguration();
                        }
                    }

                    ImGui::EndCardDanger();
                }
            }

            if (calibration.state == CalibrationState::EDITING) {
                ImGuiStyle& style = ImGui::GetStyle();
                float width = ImGui::GetContentRegionAvail().x / 3.0f - style.FramePadding.x;
                float widthF = width - style.FramePadding.x;

                bool bNeedsToUpdateCalibration = false;

                // to go back to when something that isn't a number is typed in
                const Eigen::Quaterniond rotationBefore = calibration.calibratedRotation;
                const Eigen::Vector3d translationBefore = calibration.calibratedTranslation;
                const Eigen::Vector3d degreesBefore(calibration.editingRotationYawDeg, calibration.editingRotationPitchDeg, calibration.editingRotationRollDeg);
                const double scaleBefore = calibration.calibratedScale;

                ImGui::BeginDisabled(calibration.isContinuousCalibration());

                ImGui::TextHeading("%s", LOCALE_GET("edit_calibration_rotation").c_str());

                ImGui::TextWithWidth(LOCALE_GET("edit_calibration_yaw").c_str(), width);
                ImGui::SameLine();
                ImGui::TextWithWidth(LOCALE_GET("edit_calibration_pitch").c_str(), width);
                ImGui::SameLine();
                ImGui::TextWithWidth(LOCALE_GET("edit_calibration_roll").c_str(), width);

                ImGui::PushItemWidth(widthF);
                bNeedsToUpdateCalibration |= ImGui::InputDouble("##Yaw", &calibration.editingRotationYawDeg, 0.1, 1.0, "%.8f");
                ImGui::SameLine();
                bNeedsToUpdateCalibration |= ImGui::InputDouble("##Pitch", &calibration.editingRotationPitchDeg, 0.1, 1.0, "%.8f");
                ImGui::SameLine();
                bNeedsToUpdateCalibration |= ImGui::InputDouble("##Roll", &calibration.editingRotationRollDeg, 0.1, 1.0, "%.8f");

                if (bNeedsToUpdateCalibration) {
                    // convert back to radians and commit the quaternion back
                    double yawRad = calibration.editingRotationYawDeg * (EIGEN_PI / 180.0);
                    double pitchRad = calibration.editingRotationPitchDeg * (EIGEN_PI / 180.0);
                    double rollRad = calibration.editingRotationRollDeg * (EIGEN_PI / 180.0);

                    // clang-format off
                    calibration.calibratedRotation =
                        (Eigen::AngleAxisd(yawRad, Eigen::Vector3d::UnitZ()) *
                        Eigen::AngleAxisd(pitchRad, Eigen::Vector3d::UnitY()) *
                        Eigen::AngleAxisd(rollRad, Eigen::Vector3d::UnitX())
                    ).normalized();
                    // clang-format on
                }

                ImGui::TextHeading("%s", LOCALE_GET("edit_calibration_position").c_str());

                ImGui::TextWithWidth(LOCALE_GET("edit_calibration_x").c_str(), width);
                ImGui::SameLine();
                ImGui::TextWithWidth(LOCALE_GET("edit_calibration_y").c_str(), width);
                ImGui::SameLine();
                ImGui::TextWithWidth(LOCALE_GET("edit_calibration_z").c_str(), width);

                bNeedsToUpdateCalibration |= ImGui::InputDouble("##X", &calibration.calibratedTranslation(0), 1.0, 10.0, "%.8f");
                ImGui::SameLine();
                bNeedsToUpdateCalibration |= ImGui::InputDouble("##Y", &calibration.calibratedTranslation(1), 1.0, 10.0, "%.8f");
                ImGui::SameLine();
                bNeedsToUpdateCalibration |= ImGui::InputDouble("##Z", &calibration.calibratedTranslation(2), 1.0, 10.0, "%.8f");

                ImGui::EndDisabled();
                ImGui::PopItemWidth();

                ImGui::TextHeading("%s", LOCALE_GET("edit_calibration_scale").c_str());

                bNeedsToUpdateCalibration |= ImGui::InputDouble("##Scale", &calibration.calibratedScale, 0.0001, 0.01, "%.8f");

                // "nan" and "inf" are numbers to the text boxes, and a scale of 0 puts every tracker in one spot
                const bool bUsable = calibration.calibratedRotation.coeffs().allFinite() && calibration.calibratedTranslation.allFinite()
                    && std::isfinite(calibration.calibratedScale) && calibration.calibratedScale > 0.0;
                if (!bUsable) {
                    calibration.calibratedRotation = rotationBefore;
                    calibration.calibratedTranslation = translationBefore;
                    calibration.calibratedScale = scaleBefore;
                    calibration.editingRotationYawDeg = degreesBefore(0);
                    calibration.editingRotationPitchDeg = degreesBefore(1);
                    calibration.editingRotationRollDeg = degreesBefore(2);
                    bNeedsToUpdateCalibration = false;
                }

                // update instantly to show the user the edited calibration
                if (bNeedsToUpdateCalibration) {
                    calibration.apply();
                }

                if (ImGui::Button(LOCALE_GET("save_calibration_profile").c_str(), ImVec2(ImGui::GetContentRegionAvail().x, ImGui::GetTextLineHeight() * 2))) {
                    calibration.state = CalibrationState::NONE;
                    calibration.apply();
                    ConfigurationManager::getInstance()->saveConfiguration();
                }
            } else {

                if (calibration.isValidCalibration() && !calibration.isActive && !calibration.devicesAreValid()) {
                    ImGui::BeginCardDanger("calibration_invalid");
                    std::string szTrackingSystemUiName = getTrackingSystemFriendlyName(calibration.referenceDevice.trackingSystem);
                    ImGui::TextWrapped("%s", LOCALE_FORMAT("calibration_error_reference_hmd_missing", szTrackingSystemUiName).c_str());
                    ImGui::EndCardDanger();
                }

                buildDeviceSelection(calibration);
                buildCalibrationCommonControls(calibration);
            }

            ImGui::PopID();
        }
    }
}

void page_graphs(double currentTime)
{
    ImGui::TextTitle("%s", LOCALE_GET("graphs_title").c_str());

    // @TODO: numbering or smth
    spacecal::TrackingSystemCalibration& calibration = spacecal::CalibrationManager::getInstance()->getCalibration(0);
    draw_error_graphs(calibration.referenceDevice.trackingSystem, k_METRIC_HISTORY_TIMESPAN, currentTime, calibration.errorMetrics);
}

void page_settings(double currentTime)
{
    ImGui::TextTitle("%s", LOCALE_GET("settings_title").c_str());

    // advanced settings
    if (ImGui::CheckboxWithDescription(LOCALE_GET("settings_advanced").c_str(), &g_state.bIsSettingsAdvanced, LOCALE_GET("settings_advanced_description").c_str())) {
        ConfigurationManager::getInstance()->getConfiguration()->advanced_settings = g_state.bIsSettingsAdvanced;
        ConfigurationManager::getInstance()->saveConfiguration();
    }

    buildLocaleSelector();

    // base station power management
    ImGui::BeginCard("base_station_power_management");
    {
        ImGui::TextHeading("%s", LOCALE_GET("base_station_power_management").c_str());

        const float fCheckboxTextIndent = ImGui::GetFrameHeight() + ImGui::GetStyle().ItemSpacing.x;
        const char* bsPowerEnableDescKey = g_state.bBaseStationPowerManagementOffModeIsSleep
            ? "base_stations_power_mgmt_enable_description_sleep"
            : "base_stations_power_mgmt_enable_description_standby";

        if (ImGui::CheckboxWithDescription(LOCALE_GET("base_stations_power_mgmt_enable").c_str(), &g_state.bBaseStationPowerManagementEnabled, LOCALE_GET(bsPowerEnableDescKey).c_str())) {
            ConfigurationManager::getInstance()->getConfiguration()->base_stations.auto_power_management_enabled = g_state.bBaseStationPowerManagementEnabled;
            ConfigurationManager::getInstance()->saveConfiguration();
        }

        ImGui::BeginDisabled(!g_state.bBaseStationPowerManagementEnabled);
        ImGui::Indent(fCheckboxTextIndent);
        if (ImGui::CheckboxWithDescription(LOCALE_GET("base_stations_power_mgmt_on_startup").c_str(), &g_state.bBaseStationPowerManagementOnStartup, LOCALE_GET("base_stations_power_mgmt_on_startup_description").c_str())) {
            ConfigurationManager::getInstance()->getConfiguration()->base_stations.auto_turn_on_during_startup = g_state.bBaseStationPowerManagementOnStartup;
            ConfigurationManager::getInstance()->saveConfiguration();
        }

        if (ImGui::CheckboxWithDescription(LOCALE_GET("base_stations_power_mgmt_on_shutdown").c_str(), &g_state.bBaseStationPowerManagementOnShutdown, LOCALE_GET("base_stations_power_mgmt_on_shutdown_description").c_str())) {
            ConfigurationManager::getInstance()->getConfiguration()->base_stations.auto_turn_off_during_shutdown = g_state.bBaseStationPowerManagementOnShutdown;
            ConfigurationManager::getInstance()->saveConfiguration();
        }

        if (g_state.bIsSettingsAdvanced) {
            ImGui::Indent(fCheckboxTextIndent);
            if (ImGui::RadioButtonWithDescription(LOCALE_GET("base_stations_power_mgmt_standby").c_str(), !g_state.bBaseStationPowerManagementOffModeIsSleep, LOCALE_GET("base_stations_power_mgmt_standby_description").c_str())) {
                ConfigurationManager::getInstance()->getConfiguration()->base_stations.off_should_use_standby = true;
                ConfigurationManager::getInstance()->saveConfiguration();
            }

            if (ImGui::RadioButtonWithDescription(LOCALE_GET("base_stations_power_mgmt_sleep").c_str(), g_state.bBaseStationPowerManagementOffModeIsSleep, LOCALE_GET("base_stations_power_mgmt_sleep_description").c_str())) {
                ConfigurationManager::getInstance()->getConfiguration()->base_stations.off_should_use_standby = false;
                ConfigurationManager::getInstance()->saveConfiguration();
            }
            ImGui::Unindent(fCheckboxTextIndent);
        }
        ImGui::Unindent(fCheckboxTextIndent);
        ImGui::EndDisabled();

        ImGui::TextWrapped("%s", LOCALE_GET("base_stations_power_mgmt_warning").c_str());
    }
    ImGui::EndCard();

    if (g_state.bIsSettingsAdvanced) {
        ImGui::BeginCardDanger("settings_reset");
        ImGui::TextWrappedDisabled(LOCALE_GET("settings_reset_description").c_str());
        bool bDoShowPopup = ImGui::IconButton(ICON_MS_RESET_SETTINGS, LOCALE_GET("settings_reset").c_str());
        ImGui::EndCardDanger();
        if (bDoShowPopup) {
            ImGui::OpenPopup("##settings_reset_modal");
        }
    }

    ImVec2 center = ImGui::GetMainViewport()->GetCenter();
    ImGui::SetNextWindowPos(center, ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
    ImGui::SetNextWindowSize(ImVec2(450.0f, 220.0f), ImGuiCond_Appearing);
    if (ImGui::BeginPopupModal("##settings_reset_modal", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove)) {
        ImGui::TextTitle("%s", LOCALE_GET("settings_reset").c_str());
        ImGui::TextWrappedDisabled(LOCALE_GET("settings_reset_confirm").c_str());

        // anchor to bottom
        float buttonHeight = ImGui::GetFrameHeight();
        float targetY = ImGui::GetWindowHeight() - buttonHeight - ImGui::GetStyle().WindowPadding.y;
        ImGui::SetCursorPosY(targetY);

        // center the buttons
        std::string yesLabel = fmt::format("{} {}", ICON_MS_DELETE_FOREVER, LOCALE_GET("settings_reset_yes"));
        std::string noLabel = fmt::format("{} {}", ICON_MS_CLOSE, LOCALE_GET("settings_reset_no"));

        float paddingX = ImGui::GetStyle().FramePadding.x * 2.0f;
        float btn1Width = ImGui::CalcTextSize(yesLabel.c_str()).x + paddingX;
        float btn2Width = ImGui::CalcTextSize(noLabel.c_str()).x + paddingX;
        float totalWidth = btn1Width + btn2Width + ImGui::GetStyle().ItemSpacing.x;
        float startX = (ImGui::GetWindowWidth() - totalWidth) * 0.5f;
        if (startX > 0.0f) {
            ImGui::SetCursorPosX(startX);
        }

        // danger button
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.68f, 0.28f, 0.32f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(0.75f, 0.38f, 0.42f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.72f, 0.32f, 0.36f, 1.0f));
        if (ImGui::IconButton(ICON_MS_DELETE_FOREVER, LOCALE_GET("settings_reset_yes").c_str())) {
            // What's in use has to go too. It stayed, so the trackers kept the old calibration, and the next thing that
            // got saved wrote that calibration and its switches back into the file
            auto* pManager = CalibrationManager::getInstance();
            for (size_t i = 0; i < pManager->getCalibrationCount(); i++) {
                auto& calibration = pManager->getCalibration(i);
                calibration.state = CalibrationState::NONE;
                calibration.wantedUpdateInterval = 1.0;
                calibration.clearCurrentCalibration();
                calibration.reset();
            }
            ConfigurationManager::getInstance()->resetConfiguration();
            pManager->loadConfig();
            for (auto& baseStation : g_state.aBaseStations) {
                baseStation.bIsEditing = false;
                baseStation.szNickname.assign(512, '\0');
            }
            ConfigurationManager::getInstance()->saveConfiguration();
            ImGui::CloseCurrentPopup();
        }
        ImGui::PopStyleColor(3);

        ImGui::SameLine();
        if (ImGui::IconButton(ICON_MS_CLOSE, LOCALE_GET("settings_reset_no").c_str())) {
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndPopup();
    }
}

static void buildBaseStationRescanButton(double currentTime)
{
    // scanning takes a moment, so show that the press did something
    constexpr double k_RESCAN_FEEDBACK_SEC = 4.0;
    static double s_lastRescanTime = -INFINITY;

    const bool bChecking = currentTime - s_lastRescanTime < k_RESCAN_FEEDBACK_SEC;
    ImGui::BeginDisabled(bChecking);
    if (ImGui::IconButton(ICON_MS_SYNC, LOCALE_GET(bChecking ? "base_stations_checking" : "base_stations_action_check_again").c_str())) {
        bluetooth::request_base_station_rescan();
        s_lastRescanTime = currentTime;
    }
    ImGui::EndDisabled();
}

void page_base_station_management(double currentTime)
{
    ImGui::TextTitle("%s", LOCALE_GET("base_stations_title").c_str());

    if (!bluetooth::is_bluetooth_available()) {
        ImGui::TextDisabled(ICON_MS_BLUETOOTH_DISABLED "  ");
        ImGui::SameLine();
        ImGui::TextDisabled("%s", LOCALE_GET("base_stations_no_bluetooth").c_str());
        buildBaseStationRescanButton(currentTime);
        return;
    }

    // bt avail
    size_t dwBaseStationCount = bluetooth::get_base_station_count();

    if (dwBaseStationCount > 0) {
        if (bluetooth::do_base_station_channels_collide()) {
            ImGui::BeginCardDanger("base_station_collision");
            ImGui::TextWrapped("%s", LOCALE_GET("base_stations_warning_collision").c_str());

            if (ImGui::IconButton(ICON_MS_HANDYMAN, LOCALE_GET("base_stations_action_fix_collisions").c_str())) {
                bluetooth::auto_assign_base_station_channels();
            }
            ImGui::EndCardDanger();
        }

        if (ImGui::IconButton(ICON_MS_MODE_OFF_ON, LOCALE_GET("base_stations_action_wake_all").c_str())) {
            bluetooth::set_all_base_station_power_state(bluetooth::PowerState_Awake_From_Standby);
        }
        ImGui::SameLine();
        if (ImGui::IconButton(ICON_MS_LIGHT_OFF, LOCALE_GET("base_stations_action_sleep_all").c_str())) {
            bluetooth::set_all_base_station_power_state(bluetooth::PowerState_Sleep);
        }
        ImGui::SameLine();
        buildBaseStationRescanButton(currentTime);

        ImGui::Spacing();
        ImGui::Separator();
        ImGui::Spacing();
    }

    if (dwBaseStationCount < 1) {
        ImGui::TextDisabled("%s", LOCALE_GET("base_stations_none_found").c_str());
        buildBaseStationRescanButton(currentTime);
    } else {
        uint16_t activeChannelsMask = 0; // bitwise mask; we have 16 channels on 2.0s so only up to 16 unique bits (slots) to use

        // build a bitwise mask of the occupied channels, if one is set more than once
        for (size_t i = 0; i < dwBaseStationCount; i++) {
            auto base_station = bluetooth::get_base_station(i);
            if (base_station.eType == bluetooth::BaseStationType_20) {
                auto channel = base_station.channel;
                if (IS_BASE_STATION_20_CHANNEL_VALID(channel)) {
                    uint16_t channelBit = (1U << (channel - 1));
                    activeChannelsMask |= channelBit;
                }
            }
        }

        if (ImGui::BeginTable("base_stations_grid", 2, ImGuiTableFlags_SizingStretchSame)) {
            for (size_t i = 0; i < dwBaseStationCount; i++) {
                auto base_station = bluetooth::get_base_station(i);

                ImGui::TableNextColumn();
                ImGui::BeginCard(fmt::format("card_base_station__{}", i).c_str());

                int baseStationIdx = -1;
                for (size_t i = 0; i < g_state.aBaseStations.size(); i++) {
                    if (g_state.aBaseStations[i].szBaseStationId == base_station.szSerialNumber) {
                        baseStationIdx = (int)i;
                        break;
                    }
                }

                if (baseStationIdx == -1) {
                    // new entry; add and reserve 512 bytes for nickname
                    UserInterface_BaseStationState_t& entry = g_state.aBaseStations.emplace_back(UserInterface_BaseStationState_t {
                        .bIsEditing = false,
                        .szBaseStationId = base_station.szSerialNumber,
                        .szNickname = "",
                    });
                    baseStationIdx = (int)g_state.aBaseStations.size() - 1;
                    g_state.aBaseStations[baseStationIdx].szNickname.resize(512, '\0');
                }

                const char* typeStr = (base_station.eType == bluetooth::BaseStationType_10) ? "1.0" : "2.0";
                bool hasNickname = g_state.aBaseStations[baseStationIdx].szNickname[0] != '\0';
                std::string szBaseStationName = hasNickname ? g_state.aBaseStations[baseStationIdx].szNickname.c_str() : base_station.szSerialNumber;
                std::string headerText = LOCALE_FORMAT("base_stations_header_info", szBaseStationName);

                if (g_state.aBaseStations[baseStationIdx].bIsEditing) {
                    const float lineStartY = ImGui::GetCursorPosY();
                    const float pillHeight = ImGui::GetFontSize() + (ImGui::k_PILL_PADDING_Y * 2.0f);
                    const float textOffsetY = (pillHeight - ImGui::GetFontSize()) * 0.5f;
                    ImGui::SetCursorPosY(ImGui::GetCursorPosY() + textOffsetY);
                    ImGui::AlignTextToFramePadding();
                    ImGui::TextHeading("%s", LOCALE_GET("base_stations_nickname").c_str());
                    ImGui::SameLine();
                    ImGui::InputTextEx(
                        fmt::format("##Heading__{}", base_station.szSerialNumber).c_str(),
                        base_station.szSerialNumber.c_str(),
                        g_state.aBaseStations[baseStationIdx].szNickname.data(), (int)g_state.aBaseStations[baseStationIdx].szNickname.size(),
                        ImVec2(0, 0),
                        ImGuiInputTextFlags_None);
                    ImGui::SetCursorPosY(lineStartY);
                } else {
                    const float lineStartY = ImGui::GetCursorPosY();
                    const float pillHeight = ImGui::GetFontSize() + (ImGui::k_PILL_PADDING_Y * 2.0f);
                    const float textOffsetY = (pillHeight - ImGui::GetFontSize()) * 0.5f;
                    ImGui::SetCursorPosY(lineStartY + textOffsetY);
                    ImGui::TextHeading("%s", headerText.c_str());
                    ImGui::SameLine();
                    ImGui::SetCursorPosY(lineStartY);
                    ImGui::PillText(typeStr, Colors::Gray);
                }

                std::string statusStr;
                ImVec4 statusBgColor;
                switch (base_station.powerState) {
                case bluetooth::PowerState_Sleep:
                    statusStr = LOCALE_GET("base_stations_state_sleep");
                    statusBgColor = Colors::Amber;
                    break;
                case bluetooth::PowerState_Standby:
                    statusStr = LOCALE_GET("base_stations_state_standby");
                    statusBgColor = Colors::Yellow;
                    break;
                case bluetooth::PowerState_Awake_From_Sleep:
                case bluetooth::PowerState_Awake_From_Standby:
                case bluetooth::PowerState_Awake_TooOldFirmware:
                    statusStr = LOCALE_GET("base_stations_state_active");
                    statusBgColor = Colors::Green;
                    break;
                default:
                    statusStr = LOCALE_GET("base_stations_state_unknown");
                    statusBgColor = Colors::Purple;
                    break;
                }

                if (base_station.isFirmwareCooked) {
                    statusStr = LOCALE_GET("base_stations_state_faulty");
                    statusBgColor = Colors::Purple;
                }

                float pillWidth = ImGui::CalcTextSize(statusStr.c_str()).x + ImGui::k_PILL_PADDING_X * 2.0f;
                ImGui::SameLine(ImGui::GetContentRegionAvail().x - pillWidth);
                ImGui::PushFont(ImGui::fonts::pHeading);
                ImGui::PillText(statusStr.c_str(), statusBgColor, ImVec4(0.23f, 0.26f, 0.32f, 1.0f));
                ImGui::PopFont();

                ImGui::Spacing();

                // channels are only know on 2.0s
                if (base_station.eType == bluetooth::BaseStationType_20) {
                    if (!g_state.aBaseStations[baseStationIdx].bIsEditing) {
                        // show channel
                        if (g_state.bIsSettingsAdvanced) {
                            float currY = ImGui::GetCursorPosY();
                            ImGui::SetCursorPosY(currY - ImGui::GetStyle().ItemSpacing.y - ImGui::GetStyle().FramePadding.y - ImGui::k_PILL_PADDING_Y * 1.5f);
                            ImGui::Text("%s", LOCALE_FORMAT("base_stations_active_channel", base_station.channel).c_str());
                        }
                    } else {
                        // edit channels view
                        ImGui::Text("%s", LOCALE_GET("base_stations_channel_select_label").c_str());

                        ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 24.0f);
                        ImVec2 buttonSize = ImVec2(48.0f, 48.0f);

                        const float itemSpacingX = ImGui::GetStyle().ItemSpacing.x;
                        float totalGridWidth = (buttonSize.x * 8) + (itemSpacingX * 7);

                        float startX = (ImGui::GetContentRegionAvail().x - totalGridWidth) * 0.5f;
                        if (startX < ImGui::GetCursorPosX()) {
                            startX = ImGui::GetCursorPosX();
                        }

                        for (int row = 0; row < 2; ++row) {
                            ImGui::SetCursorPosX(startX);

                            for (int col = 0; col < 8; ++col) {
                                uint8_t targetChannel = static_cast<uint8_t>((row * 8) + col + 1);

                                std::string channelBtnLabel = fmt::format("{}", targetChannel);

                                uint16_t channelBit = (1U << (targetChannel - 1));
                                bool isOccupied = (activeChannelsMask & channelBit) == channelBit;
                                bool isCurrent = (base_station.channel == targetChannel);

                                if (isCurrent) {
                                    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.55f, 0.66f, 0.46f, 1.0f));
                                    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.64f, 0.75f, 0.55f, 1.0f));
                                } else if (isOccupied) {
                                    // if the channel is used by another station make it appear disabled!
                                    ImGui::PushStyleColor(ImGuiCol_Button, ImGui::GetStyle().Colors[ImGuiCol_Button] * ImGui::GetStyle().DisabledAlpha);
                                    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImGui::GetStyle().Colors[ImGuiCol_ButtonHovered] * ImGui::GetStyle().DisabledAlpha);
                                } else {
                                    ImGui::PushStyleColor(ImGuiCol_Button, ImGui::GetStyle().Colors[ImGuiCol_Button]);
                                    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImGui::GetStyle().Colors[ImGuiCol_ButtonHovered]);
                                }

                                if (!isCurrent && !isOccupied) {
                                    ImGui::PushStyleColor(ImGuiCol_Border, ImVec4(0.30f, 0.33f, 0.42f, 0.40f));
                                    ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, ImGui::k_BORDER_WIDTH);
                                }
                                if (ImGui::Button(channelBtnLabel.c_str(), buttonSize)) {
                                    bluetooth::set_base_station_channel(i, targetChannel);
                                }
                                if (!isCurrent && !isOccupied) {
                                    ImGui::PopStyleVar();
                                    ImGui::PopStyleColor();
                                }

                                ImGui::PopStyleColor(2);

                                if (col < 7) {
                                    ImGui::SameLine();
                                }
                            }
                        }
                        ImGui::PopStyleVar();
                        ImGui::Spacing();
                    }
                }

                if (!g_state.aBaseStations[baseStationIdx].bIsEditing) {
                    if (ImGui::IconButton(ICON_MS_MODE_OFF_ON, LOCALE_GET("base_stations_btn_wake").c_str())) {
                        bluetooth::set_base_station_power_state(i, bluetooth::PowerState_Awake_From_Standby);
                    }
                    if (g_state.bIsSettingsAdvanced) {
                        // standby is unsupported on 1.0s
                        if (base_station.eType == bluetooth::BaseStationType_20) {
                            ImGui::SameLine();
                            // if we know the base station is on old firmware, disable standby, as it's an unsupported operation anyway
                            ImGui::BeginDisabled(base_station.firmwareSupportsStandby == bluetooth::EBaseStation20_StandbySupport_t::StandbySupport_Unavailable);
                            if (ImGui::IconButton(ICON_MS_ENERGY_SAVINGS_LEAF, LOCALE_GET("base_stations_btn_standby").c_str())) {
                                bluetooth::set_base_station_power_state(i, bluetooth::PowerState_Standby);
                            }
                            ImGui::EndDisabled();
                        }
                    }
                    ImGui::SameLine();
                    if (ImGui::IconButton(ICON_MS_LIGHT_OFF, LOCALE_GET("base_stations_btn_sleep").c_str())) {
                        bluetooth::set_base_station_power_state(i, bluetooth::PowerState_Sleep);
                    }
                }

                if (g_state.aBaseStations[baseStationIdx].bIsEditing) {
                    if (ImGui::IconButton(ICON_MS_SAVE, LOCALE_GET("base_stations_btn_save").c_str())) {
                        // @HACK: remove null bytes from nickname before writing to disk; should we use strlen or something similar?
                        std::string cleanedNickname = g_state.aBaseStations[baseStationIdx].szNickname.c_str();
                        ConfigurationManager::getInstance()->getConfiguration()->base_stations.nicknames[base_station.szSerialNumber] = cleanedNickname;
                        ConfigurationManager::getInstance()->saveConfiguration();

                        g_state.aBaseStations[baseStationIdx].bIsEditing = false;
                    }
                } else {
                    std::string editButtonTxt = LOCALE_GET("base_stations_btn_edit");
                    float editBtnWidth = ImGui::CalcTextSize(editButtonTxt.c_str()).x + ImGui::GetStyle().FramePadding.x * 2.0f + ImGui::CalcTextSize(ICON_MS_EDIT).x;

                    ImGui::SameLine(ImGui::GetContentRegionAvail().x - editBtnWidth);
                    if (ImGui::IconButton(ICON_MS_EDIT, editButtonTxt.c_str())) {
                        g_state.aBaseStations[baseStationIdx].bIsEditing = true;
                    }
                }

                ImGui::EndCard();

                if (i < dwBaseStationCount - 1) {
                    ImGui::Spacing();
                }
            }
            ImGui::EndTable();
        }
    }
}

inline const char* get_tracking_result_name(vr::ETrackingResult result)
{
    switch (result) {
    case vr::TrackingResult_Uninitialized:
        return "Uninitialized";
    case vr::TrackingResult_Calibrating_InProgress:
        return "Calibrating (In Progress)";
    case vr::TrackingResult_Calibrating_OutOfRange:
        return "Calibrating (Out of Range)";
    case vr::TrackingResult_Running_OK:
        return "Running (OK)";
    case vr::TrackingResult_Running_OutOfRange:
        return "Running (Out of Range)";
    case vr::TrackingResult_Fallback_RotationOnly:
        return "Fallback (Rotation Only)";
    default:
        return "Unknown";
    }
}

inline void debug_driver_pose_viewer(const char* label, const vr::DriverPose_t& pose)
{

#define SHOW_BOOL_STATUS(label, value)              \
    ImGui::Text(label ":");                         \
    ImGui::SameLine();                              \
    if (value) {                                    \
        ImGui::TextColored(Colors::Green, "TRUE");  \
    } else {                                        \
        ImGui::TextColored(Colors::Amber, "FALSE"); \
    }

    if (ImGui::CollapsingHeader(label, ImGuiTreeNodeFlags_DefaultOpen)) {
        ImGui::Indent();
        ImGui::PushID(label);
        if (ImGui::CollapsingHeader("Metadata", ImGuiTreeNodeFlags_DefaultOpen)) {
            SHOW_BOOL_STATUS("Device Connected", pose.deviceIsConnected);
            SHOW_BOOL_STATUS("Pose Is Valid", pose.poseIsValid);
            SHOW_BOOL_STATUS("Will Drift In Yaw", pose.willDriftInYaw);
            SHOW_BOOL_STATUS("Should Apply Head", pose.shouldApplyHeadModel);

            ImGui::Separator();

            ImGui::Text("Tracking Result:");
            ImGui::SameLine();
            if (pose.result == vr::TrackingResult_Running_OK) {
                ImGui::TextColored(ImVec4(0.0f, 0.8f, 1.0f, 1.0f), "%s", get_tracking_result_name(pose.result));
            } else {
                ImGui::TextColored(ImVec4(1.0f, 0.6f, 0.0f, 1.0f), "%s", get_tracking_result_name(pose.result));
            }

            ImGui::Text("Prediction Time: %f s", pose.poseTimeOffset);
        }
        if (ImGui::CollapsingHeader("Motion data")) {
            ImGui::Text("Position:     %.4f, %.4f, %.4f", pose.vecPosition[0], pose.vecPosition[1], pose.vecPosition[2]);
            ImGui::Text("Velocity:     %.4f, %.4f, %.4f", pose.vecVelocity[0], pose.vecVelocity[1], pose.vecVelocity[2]);
            ImGui::Text("Accel:        %.4f, %.4f, %.4f", pose.vecAcceleration[0], pose.vecAcceleration[1], pose.vecAcceleration[2]);
            ImGui::Separator();
            ImGui::Text("Ang Velocity: %.4f, %.4f, %.4f", pose.vecAngularVelocity[0], pose.vecAngularVelocity[1], pose.vecAngularVelocity[2]);
            ImGui::Text("Ang Accel:    %.4f, %.4f, %.4f", pose.vecAngularAcceleration[0], pose.vecAngularAcceleration[1], pose.vecAngularAcceleration[2]);
            ImGui::Separator();
            ImGui::Text("Quat (WXYZ):  %.4f, %.4f, %.4f, %.4f", pose.qRotation.w, pose.qRotation.x, pose.qRotation.y, pose.qRotation.z);
        }
        if (ImGui::CollapsingHeader("Coordinate Transforms")) {
            ImGui::TextDisabled("World From Driver-Space");
            ImGui::Text("Translation:  %.4f, %.4f, %.4f", pose.vecWorldFromDriverTranslation[0], pose.vecWorldFromDriverTranslation[1], pose.vecWorldFromDriverTranslation[2]);
            ImGui::Text("Quat (WXYZ):  %.4f, %.4f, %.4f, %.4f", pose.qWorldFromDriverRotation.w, pose.qWorldFromDriverRotation.x, pose.qWorldFromDriverRotation.y, pose.qWorldFromDriverRotation.z);

            ImGui::Separator();

            ImGui::TextDisabled("Driver From Head-Space");
            ImGui::Text("Translation:  %.4f, %.4f, %.4f", pose.vecDriverFromHeadTranslation[0], pose.vecDriverFromHeadTranslation[1], pose.vecDriverFromHeadTranslation[2]);
            ImGui::Text("Quat (WXYZ):  %.4f, %.4f, %.4f, %.4f", pose.qDriverFromHeadRotation.w, pose.qDriverFromHeadRotation.x, pose.qDriverFromHeadRotation.y, pose.qDriverFromHeadRotation.z);
        }
        ImGui::PopID();
        ImGui::Unindent();
    }
#undef SHOW_BOOL_STATUS
}

void plot_sample_rotations_on_unit_sphere(const std::vector<Sample_t>& samples)
{
    if (samples.empty())
        return;

    constexpr int kRingSegments = 32;
    constexpr int kRingPoints = kRingSegments + 1;

    const size_t ring_offset_x = 0;
    const size_t ring_offset_y = ring_offset_x + kRingPoints;
    const size_t ring_offset_z = ring_offset_y + kRingPoints;

    const size_t ref_offset_x = ring_offset_z + kRingPoints;
    const size_t ref_offset_y = ref_offset_x + samples.size();
    const size_t ref_offset_z = ref_offset_y + samples.size();

    const size_t tgt_offset_x = ref_offset_z + samples.size();
    const size_t tgt_offset_y = tgt_offset_x + samples.size();
    const size_t tgt_offset_z = tgt_offset_y + samples.size();

    const size_t total_floats = tgt_offset_z + samples.size();

    std::vector<float> buffer(total_floats, 0.0f);

    for (int i = 0; i <= kRingSegments; ++i) {
        float theta = (2.0f * static_cast<float>(M_PI) * i) / kRingSegments;
        buffer[ring_offset_x + i] = cos(theta);
        buffer[ring_offset_y + i] = sin(theta);
        buffer[ring_offset_z + i] = 0.0f;
    }

    int valid_sample_count = 0;
    for (const auto& sample : samples) {
        if (!sample.isPoseValid)
            continue; // should be a no-op

        Eigen::Vector3d ref_fwd = -sample.reference.rot.col(2);
        Eigen::Vector3d tgt_fwd = -sample.target.rot.col(2);

        buffer[ref_offset_x + valid_sample_count] = (float)ref_fwd.x();
        buffer[ref_offset_y + valid_sample_count] = (float)-ref_fwd.z();
        buffer[ref_offset_z + valid_sample_count] = (float)ref_fwd.y();

        buffer[tgt_offset_x + valid_sample_count] = (float)tgt_fwd.x();
        buffer[tgt_offset_y + valid_sample_count] = (float)-tgt_fwd.z();
        buffer[tgt_offset_z + valid_sample_count] = (float)tgt_fwd.y();

        valid_sample_count++;
    }

    if (valid_sample_count == 0)
        return;

    if (ImPlot3D::BeginPlot("Sampled Rotations", ImVec2(-1, 500), ImPlot3DFlags_NoPan | ImPlot3DFlags_NoMenus)) {
        ImPlot3D::SetupAxesLimits(-1.1f, 1.1f, -1.1f, 1.1f, -1.1f, 1.1f, ImPlot3DCond_Always);
        ImPlot3D::SetupAxes("X", "Z", "Y");

        ImPlot3DSpec ringSpec;
        ringSpec.LineColor = ImVec4(0.3f, 0.3f, 0.3f, 0.5f);
        ringSpec.LineWeight = 1.0f;
        ImPlot3D::PlotLine("Equator Ring", buffer.data() + ring_offset_x, buffer.data() + ring_offset_y, buffer.data() + ring_offset_z, kRingPoints, ringSpec);

        ImPlot3DSpec refSpec;
        refSpec.Marker = ImPlot3DMarker_Circle;
        refSpec.MarkerSize = 4.0f;
        refSpec.MarkerFillColor = ImVec4(0.0f, 1.0f, 0.2f, 0.8f);
        refSpec.MarkerLineColor = ImVec4(0.0f, 1.0f, 0.2f, 0.8f);
        ImPlot3D::PlotScatter("Reference Forward", buffer.data() + ref_offset_x, buffer.data() + ref_offset_y, buffer.data() + ref_offset_z, valid_sample_count, refSpec);

        ImPlot3DSpec tgtSpec;
        tgtSpec.Marker = ImPlot3DMarker_Circle;
        tgtSpec.MarkerSize = 4.0f;
        tgtSpec.MarkerFillColor = ImVec4(1.0f, 0.2f, 0.2f, 0.8f);
        tgtSpec.MarkerLineColor = ImVec4(1.0f, 0.2f, 0.2f, 0.8f);
        ImPlot3D::PlotScatter("Target Forward", buffer.data() + tgt_offset_x, buffer.data() + tgt_offset_y, buffer.data() + tgt_offset_z, valid_sample_count, tgtSpec);

        ImPlot3D::EndPlot();
    }
}

void page_debug(double currentTime)
{
    ImGui::TextTitle("%s", LOCALE_GET("tab_page_debug").c_str());

    spacecal::TrackingSystemCalibration& calibration = spacecal::CalibrationManager::getInstance()->getCalibration(g_state.dwSelectedCalibrationIndex);
    if (calibration.referenceDevice.deviceId < vr::k_unMaxTrackedDeviceCount) {
        debug_driver_pose_viewer("Reference device DriverPose_t", CalibrationManager::getInstance()->m_poses[calibration.referenceDevice.deviceId]);
    }
    if (calibration.targetDevice.deviceId < vr::k_unMaxTrackedDeviceCount) {
        debug_driver_pose_viewer("Target device DriverPose_t", CalibrationManager::getInstance()->m_poses[calibration.targetDevice.deviceId]);
    }

    // @HACK: purely for visualisation to see if this shit even works
    plot_sample_rotations_on_unit_sphere(calibration.m_samples);
}

// quick fixes for what the tracking fixes can cause, and which of them can't be the reason
static void buildSelfHelpGuide(const bool open)
{
    struct Entry {
        const char* problem;
        const char* fix;
    };
    static constexpr Entry k_PROBLEMS[] = {
        { "Everything is off after the headset slept", "Put on your trackers or pick up your controllers, then stand upright for a few seconds. The controllers buzz when everything was moved back. Still off? Calibrate again. If it keeps happening, turn off \"Fix the trackers after the headset sleeps\"." },
        { "Everything is off or turned after SteamVR restarted", "Stand upright for a few seconds and wait for the buzz. If you redrew your room boundary, calibrate again. If it keeps happening, turn off \"Fix the trackers after SteamVR restarts\"." },
        { "Trackers drift or hop while you play", "Check that \"Hold base stations still\" is on and says that it's holding your base stations. If it says that it isn't working yet, do what it says there." },
        { "Trackers are all off to one side after a walk-out or after SteamVR starts", "Stand upright and look ahead for about 30 seconds, and they get moved back. Turn a bit while you do. If that doesn't help, touch your waist tracker on both sides with your controllers, or step out and back in and hold a T-pose, if you turned on \"Fix them yourself with a T-pose\". Or calibrate again. If it moves them to the wrong place, turn off \"Fix the trackers after a walk-out\", or \"Remember how you wear them\" if it happened after SteamVR started." },
        { "Trackers are all a bit too high or too low", "Check that \"Fix their height too\" is on. Then stand straight and look ahead for about 30 seconds after your headset wakes up or SteamVR starts. It only knows your height from after your last calibration, so if they were already off before you turned it on, calibrate once. If it moves them to the wrong height, turn it off." },
        { "Trackers are turned around me, feet point the wrong way", "Your headset started in a room it didn't recognize. Check that \"Fix a big turn when you take a few steps\" is on. Then, within ten minutes after SteamVR starts or your headset wakes up, walk two or three steps and back with your trackers on, and wait for the buzz. If you missed the ten minutes, take your headset off for ten seconds and put it back on. If they're still off after that, calibrate again." },
        { "Trackers moved when I held my arms out", "Turn off \"Also fix them with a T-pose\" and \"Fix them yourself with a T-pose\", then calibrate again." },
        { "Touching my trackers does nothing, or moves them to the wrong place", "Hold one controller against each side of your waist tracker, not both in front of it. Or put one on top of each foot tracker, not against its side. Keep them still for three seconds on your waist, or two on your feet. There's a long buzz when they were moved, and a short tick if they're about right. It can't work with Index controllers or others that your base stations track. If it keeps moving them to the wrong place, turn off \"Fix them yourself by touching them\" and calibrate again." },
        { "A calibration stops after 30 seconds", "A device isn't tracking, and the message says which one. Turn it on or move it into view, then calibrate again. Your previous calibration is kept." },
        { "Identify does nothing on a tracker", "Identify makes devices buzz, and trackers can't. To make a tracker's light blink, open Manage Trackers in SteamVR's settings and click Identify Tracker. Controllers do buzz." },
        { "The floor is too high or too low", "Adjust the floor height in your headset's play area settings. The tracking fixes don't change it." },
        { "The SteamVR menu opens and closes right away", "Turn off \"Index system button with a Steam Frame\". SteamVR probably fixed the button itself." },
#if OS_WINDOWS
        { "The mouse moves or clicks by itself in the SteamVR menu", "Turn off \"Index pointer for the desktops in the SteamVR menu\"." },
        { "The Index pointer is missing or clicks in the wrong place", "It only works on your desktops, not on the buttons around them. If you connected or moved a monitor, restart SteamVR. If it still clicks in the wrong place, turn it off and send a debug report." },
#endif
        { "All my trackers are off the same way after a base station got moved or bumped", "Calibrate again, you don't need to turn anything off. SteamVR doesn't notice a moved base station, so the trackers stay off until you do. With \"Warn if a base station gets moved\" on, Space Calibrator lights up in the taskbar when it happens." },
        { "Something stopped working after I changed my devices", "Restart SteamVR. If your trackers are off after that, calibrate again." },
        { "The window disappears after a few seconds", "It's in the taskbar. Turn off \"Start minimized\" to keep it open." },
    };
    const char* k_POPUP = "##self_help_modal";
    if (open)
        ImGui::OpenPopup(k_POPUP);
    ImGui::SetNextWindowPos(ImGui::GetMainViewport()->GetCenter(), ImGuiCond_Always, ImVec2(0.5f, 0.5f));
    ImGui::SetNextWindowSize(ImVec2(760.0f, 680.0f), ImGuiCond_Always);
    ImGui::SetNextWindowBgAlpha(1.0f); // there's a lot of text behind it
    if (!ImGui::BeginPopupModal(k_POPUP, nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove))
        return;
    ImGui::TextTitle("Self help guide");
    ImGui::TextWrapped("What's going wrong? Click it to see what to do. The tracking switches are on the Tracking Fixes page, and all the others are on Other Fixes.");
    const float footer = ImGui::GetFrameHeightWithSpacing() + ImGui::GetStyle().ItemSpacing.y;
    if (ImGui::BeginChild("self_help_list", ImVec2(0.0f, -footer))) {
        for (const Entry& entry : k_PROBLEMS) {
            if (ImGui::CollapsingHeader(entry.problem))
                ImGui::TextWrapped("%s", entry.fix);
        }
        ImGui::Spacing();
        ImGui::TextHeading("Still not right?");
        ImGui::TextWrapped("Click \"Turn everything off\" and calibrate again. It turns off the tracking fixes and the other fixes. If the problem is still there, they aren't causing it. Either way, a debug report helps to find it.");
        ImGui::Spacing();
        ImGui::TextHeading("Fine to leave on");
        ImGui::TextWrapped("Everything on the Other Fixes page. It doesn't move your trackers, so turning it off won't fix your tracking.");
    }
    ImGui::EndChild();
    if (ImGui::Button("Close") || ImGui::IsKeyPressed(ImGuiKey_Escape))
        ImGui::CloseCurrentPopup();
    ImGui::EndPopup();
}

static void buildDebugReportCard()
{
    static bool s_wasWorking = false;
    const auto status = debug_report::status();
    const bool working = status == debug_report::Status::Working;

    ImGui::BeginCard("extras_report");
    ImGui::TextHeading("Something not working?");
    ImGui::TextWrapped("If something isn't working, you can send a debug report so the problem can be found and patched.");
    ImGui::TextWrapped("1. Click Save debug report after the problem happens. This saves a single file to your desktop with everything needed to look into it.");
    ImGui::TextWrapped("2. Open a new issue on this version's GitHub page, then describe what went wrong and roughly when it happened.");
    ImGui::TextWrapped("3. Drag the file from your desktop into the issue and submit it.");
    ImGui::TextWrappedDisabled("Nothing is sent automatically. The file includes your settings, logs, device serial numbers, the shape of your play area and how you moved while debugging was on. Your user name is left out. Anyone can see what you attach to a GitHub issue.");
    ImGui::BeginDisabled(working);
    if (ImGui::Button(working ? "Saving..." : "Save debug report"))
        debug_report::start();
    ImGui::EndDisabled();
    ImGui::SameLine();
    const bool openGuide = ImGui::Button("Self help guide");
    if constexpr (sizeof(SPACECAL_FORK_ISSUES_URL) > 1) {
        ImGui::SameLine();
        if (ImGui::Button("Open GitHub"))
            platform::launchWebpage(SPACECAL_FORK_ISSUES_URL);
    }
    if (status == debug_report::Status::Done) {
        ImGui::TextWrapped("Saved to your desktop: %s", util::toUtf8(debug_report::result().filename()).c_str());
        if (s_wasWorking && !g_state.bIsRunningInOverlay)
            platform::showFileInFileBrowser(debug_report::result());
    } else if (status == debug_report::Status::Failed) {
        ImGui::TextWrappedColored(Colors::Yellow, "Couldn't save the report. The files are in the space-calibrator folder, see the log there for what went wrong.");
    }
    s_wasWorking = working;
    ImGui::EndCard();
    buildSelfHelpGuide(openGuide);
}

static void turnOffTrackingFixes(TrackingSystemCalibration& c)
{
    c.holdBaseStations = c.realignAfterSleep = c.realignAfterRestart = c.realignWithTPose = c.realignAnyTimeTPose = c.realignHeight = c.realignTurnFromWalk = c.realignManualTPose = c.realignWithTouch = c.rememberWornTrackers = c.undoHeadsetJumps = c.restartStuckTrackers = false;
}

// shown once, as ConfigurationManager::turnOnTrackingFixes turned them on
static void buildTrackingFixesNotice()
{
    auto* pConfig = ConfigurationManager::getInstance()->getConfiguration();
    auto* pManager = CalibrationManager::getInstance();
    const char* k_POPUP = "##experimental_modal";
    if (!pConfig->experimental_offered && pManager->getCalibrationCount() > 0 && !ImGui::IsPopupOpen(k_POPUP))
        ImGui::OpenPopup(k_POPUP);

    ImGui::SetNextWindowPos(ImGui::GetMainViewport()->GetCenter(), ImGuiCond_Always, ImVec2(0.5f, 0.5f));
    ImGui::SetNextWindowSize(ImVec2(560.0f, 0.0f), ImGuiCond_Always);
    if (!ImGui::BeginPopupModal(k_POPUP, nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_AlwaysAutoResize))
        return;
    ImGui::TextTitle("The tracking fixes are on");
    ImGui::TextWrapped("They keep your trackers lined up without continuous calibration: by holding the base stations still, and by moving the trackers back after your headset sleeps, SteamVR restarts, or you walk out and back in. They also tell you when a base station gets bumped. They start working after your next calibration.");
    ImGui::TextWrappedDisabled("Please know that they've only been tested on one setup so far: a Steam Frame with Vive Trackers. Yours may behave differently. If one causes problems, you can turn off just that one on the Tracking Fixes page. To use continuous calibration, turn them all off.");
    ImGui::Spacing();
    const bool keep = ImGui::Button("Got it");
    ImGui::SameLine();
    const bool off = ImGui::Button("Turn them off");
    if (keep || off) {
        if (off) {
            turnOffTrackingFixes(pManager->getCalibration(0));
            pConfig->warn_station_moves = false;
        }
        pConfig->experimental_offered = true;
        pManager->saveConfig();
        ImGui::CloseCurrentPopup();
    }
    ImGui::EndPopup();
}

// shown once, after setUpIndexFixes turned them on
static void buildIndexNotice()
{
    auto* pConfig = ConfigurationManager::getInstance()->getConfiguration();
    const char* k_POPUP = "##index_modal";
    if (!pConfig->index_notice)
        return;
    if (!ImGui::IsPopupOpen("", ImGuiPopupFlags_AnyPopup))
        ImGui::OpenPopup(k_POPUP);

    ImGui::SetNextWindowPos(ImGui::GetMainViewport()->GetCenter(), ImGuiCond_Always, ImVec2(0.5f, 0.5f));
    ImGui::SetNextWindowSize(ImVec2(560.0f, 0.0f), ImGuiCond_Always);
    if (!ImGui::BeginPopupModal(k_POPUP, nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_AlwaysAutoResize))
        return;
    ImGui::TextTitle("We see you're using Index controllers!");
    ImGui::TextWrapped("We went ahead and turned on the fixes that let you use them in the SteamVR menu with your Steam Frame. Tap the system button to open the menu, then point at one of your desktops and pull the trigger to click.");
    ImGui::TextWrapped("If they cause any problems, please turn them off on the Other Fixes page. Otherwise, enjoy!");
    ImGui::TextWrappedDisabled("The pointer can't reach the buttons around the desktop, because the headset draws those.");
    ImGui::Spacing();
    const bool keep = ImGui::Button("Got it");
    ImGui::SameLine();
    const bool off = ImGui::Button("Turn them off");
    if (keep || off) {
        if (off)
            pConfig->system_button_opens_menu = pConfig->desktop_pointer = false;
        pConfig->index_notice = false;
        ConfigurationManager::getInstance()->saveConfiguration();
        ImGui::CloseCurrentPopup();
    }
    ImGui::EndPopup();
}

static int s_autoLaunchFrame = -1; // when it was last read from SteamVR. it's read again each time the page is opened

// for both pages. with all of it off it behaves like the original
static void buildTurnEverythingOff()
{
    auto* pManager = CalibrationManager::getInstance();
    auto* pLogger = reentry::ReentryLogger::getInstance();
    auto* pConfig = ConfigurationManager::getInstance()->getConfiguration();
    if (pManager->getCalibrationCount() == 0)
        return;
    auto& c = pManager->getCalibration(0);
    ImGui::BeginDisabled(c.isCalibrating());
    if (ImGui::Button("Turn everything off")) {
        turnOffTrackingFixes(c);
        pConfig->stop_stuck_calibrations = pConfig->ignore_boundary_reloads = pConfig->wait_for_late_devices = pConfig->start_minimized = pConfig->system_button_opens_menu = pConfig->desktop_pointer = pConfig->warn_station_moves = false;
        pConfig->auto_launch_set_up = pConfig->index_fixes_set_up = true;
        if (VRState::getInstance()->isAutoLaunchEnabled())
            VRState::getInstance()->setAutoLaunch(false);
        s_autoLaunchFrame = -1;
        if (pLogger) {
            pLogger->settings.autoStart = false;
            pLogger->saveSettings();
            pLogger->stopRecording();
        }
        pManager->saveConfig();
    }
    ImGui::EndDisabled();
}

// What this fork adds for tracking, each with its own switch
void page_extras(double currentTime)
{
    auto* pManager = CalibrationManager::getInstance();
    const ImVec4 warning(0.92f, 0.8f, 0.55f, 1.0f);

    ImGui::PushFont(ImGui::fonts::pHeading, ImGui::k_TITLE_FONT_SIZE * 1.3f);
    ImGui::TextUnformatted("Tracking Fixes");
    ImGui::PopFont();
    ImGui::TextWrapped("These keep your trackers lined up after you calibrate, so you don't need continuous calibration. They hold your base stations still, and move your trackers back after your headset sleeps or SteamVR restarts. Everything that isn't about tracking is on the Other Fixes page.");
    ImGui::TextWrapped("Each fix has its own switch, so if one causes problems, you can turn off just that one here. \"Turn everything off\" turns off all of these and the other fixes, and then it works like the original Space Calibrator.");

    buildDebugReportCard();
    buildTurnEverythingOff();

    if (pManager->getCalibrationCount() > 0) {
        auto& c = pManager->getCalibration(0);
        ImGui::BeginDisabled(c.isCalibrating());
        ImGui::BeginCard("extras_tracking");
        ImGui::TextHeading("Tracking (experimental)");
        ImGui::TextWrappedDisabled("Only tested on one setup so far: a Steam Frame with Vive Trackers. If your trackers end up in the wrong place, turn these off and calibrate again.");

        if (ImGui::CheckboxWithDescription("Hold base stations still", &c.holdBaseStations, "This fixes trackers that drift or hop while you play. It happens because SteamVR keeps changing its mind about where your base stations are. This keeps them where they were when you calibrated. If you move a base station, calibrate again. It replaces the automatic playspace jump fix while it's on."))
            pManager->saveConfig();
        ImGui::EndDisabled();
        if (c.holdBaseStations) {
            if (c.isContinuousCalibration())
                ImGui::TextWrappedColored(warning, "Not working yet: turn off continuous calibration, then calibrate once.");
            else if (c.stationReferences.empty())
                ImGui::TextWrappedColored(warning, "Not working yet: calibrate once to start it.");
            else
                ImGui::Text("Holding %d base station(s).", (int)c.stationReferences.size());
        }

        auto* pConfig = ConfigurationManager::getInstance()->getConfiguration();
        if (ImGui::CheckboxWithDescription("Warn if a base station gets moved", &pConfig->warn_station_moves, "This tells you when a base station was bumped or moved, which leaves all your trackers off by the same amount until you calibrate again. Space Calibrator's taskbar button lights up, and the Calibration page says to calibrate again. It's silent, never jumps in front of other windows, and doesn't change your tracking. It notices it when your trackers and headset hold still for a moment after the bump. It needs at least three trackers or base station controllers."))
            ConfigurationManager::getInstance()->saveConfiguration();
        if (pConfig->warn_station_moves && c.stationMoved)
            ImGui::TextWrappedColored(warning, "A base station looks moved. Calibrate again to fix your trackers.");

        bool changed = ImGui::CheckboxWithDescription("Fix the trackers after the headset sleeps", &c.realignAfterSleep, "This fixes all your trackers being in the wrong place after your headset sleeps. The headset can lose its place in the room, which moves everything by the same amount. Put it back on and stand upright for a few seconds, and your trackers move back. It also works if you only use controllers with your headset, like Index controllers.");
        changed |= ImGui::CheckboxWithDescription("Fix the trackers after SteamVR restarts", &c.realignAfterRestart, "This fixes having to calibrate again every time you start SteamVR. The headset can come back with a different idea of where your room is, which leaves your trackers turned or off to the side. This compares your room boundary with last time and moves the trackers back by the same amount. Put your trackers on and stand upright for a few seconds.");
        ImGui::BeginDisabled(!c.realignAfterSleep);
        changed |= ImGui::CheckboxWithDescription("Also fix them with a T-pose", &c.realignWithTPose, "This fixes trackers that are still off after a headset sleep, when the room boundary couldn't be used to move them back. Look straight ahead and hold a T-pose for two seconds to line them up with your body. It needs the headset sleep fix above.");
        ImGui::EndDisabled();
        changed |= ImGui::CheckboxWithDescription("Fix the trackers after a walk-out", &c.realignAnyTimeTPose, "This fixes trackers that come back all off to one side after you walk out of your base stations' view, or after you take your headset off and put it back on. You don't have to do anything. The next time you've stood upright for 20 seconds, it compares where your trackers are with where you usually wear them. If they're about 3.5 inches or more off, it keeps looking until it's sure, and then moves them back once. It can only be sure once you've turned a bit, because leaning on something looks the same until then. It doesn't check while you sit or lie down, it waits until you stand up. It needs a tracker on your waist or hip and one on each foot, more are fine, and about two minutes of standing and moving around first. It fixes them sideways, not height or turn.");
        changed |= ImGui::CheckboxWithDescription("Remember how you wear them", &c.rememberWornTrackers, "This fixes trackers that are all off to one side right after SteamVR starts. It remembers where you wear them and does the same check as above once, the first time you stand. It needs the same trackers, and it starts over when you calibrate.");
        ImGui::BeginDisabled(!c.realignAnyTimeTPose && !c.rememberWornTrackers);
        changed |= ImGui::CheckboxWithDescription("Fix their height too", &c.realignHeight, "This fixes trackers that are all a bit too high or too low, like feet that float or sink into the floor, after your headset slept or SteamVR restarted. The two checks above then also compare how far your trackers are below your head while you stand straight, which doesn't depend on where your headset thinks the floor is. If they're about an inch too low, or two inches too high, they get moved up or down once. Slouching or bending your knees doesn't set it off. It needs one of the two fixes above, a tracker on your waist or hip and one on each foot.");
        ImGui::EndDisabled();
        changed |= ImGui::CheckboxWithDescription("Fix a big turn when you take a few steps", &c.realignTurnFromWalk, "This fixes trackers that are turned around you, like feet that point the wrong way or legs that go off to the side when you step forward. That happens when your headset starts in a room it doesn't recognize. Walk two or three steps in any direction and back, with your trackers on. Your headset and your trackers cross the room together, so the two paths show how far they're turned, and they get turned back once, to within about 2 degrees. It only listens for ten minutes after SteamVR starts or your headset wakes up, and it only acts on a turn of about 12 degrees or more. It works with any trackers, however you wear them. With \"Remember how you wear them\" on, it also puts them back in the right spot.");
        changed |= ImGui::CheckboxWithDescription("Fix them yourself with a T-pose", &c.realignManualTPose, "This is for when you can see that your trackers are off. Stand upright, look straight ahead, and hold a T-pose for about three seconds. If they're about 3 inches or more off, they get moved back at once. It only listens for five minutes after something that can move your trackers: walking back in, putting your headset on, SteamVR starting, or your room moving. If you missed that, step out of your base stations' view and back in. It needs a tracker on your waist or hip and one on each foot, and about two minutes of standing and moving around first. A T-pose you do for something else in that time, like calibrating in VRChat, counts too. It fixes them sideways and in height, not turn.");
        changed |= ImGui::CheckboxWithDescription("Fix them yourself by touching them", &c.realignWithTouch, "This is for when you can see that your trackers are off. Hold your controllers against your waist tracker, one on its left side and one on its right side, and keep them still for about three seconds. Or use your feet: put the left controller on top of your left foot tracker and the right one on top of the right, both at once and with your feet a bit apart, for about two seconds. Go by where the trackers really are, not by where you see them in VR. It works standing, sitting or lying down, whenever you like. If your trackers are about 2 inches or more off, they all get moved back at once. It fixes them sideways, height only when that's about 4 inches or more off, and not turn. It doesn't do anything when they're more than a foot off. It needs controllers that your headset tracks itself: Index controllers are off by as much as the trackers are, so they can't tell. It also needs to know which trackers are your waist and feet, which takes about a minute of standing and moving around after you calibrate.");
        changed |= ImGui::CheckboxWithDescription("Undo jumps when the headset loses its place", &c.undoHeadsetJumps, "This fixes all your trackers ending up in the wrong place, like below the floor, after your headset loses track of the room for a moment, for example while you're in another room. When the headset jumps and SteamVR moves your room at the same time, your trackers get moved by exactly as much. You don't have to do anything. Resetting your floor or your room yourself doesn't set it off.");
#if OS_WINDOWS
        changed |= ImGui::CheckboxWithDescription("Restart a tracker that comes back below the floor", &c.restartStuckTrackers, "This fixes one tracker ending up below the floor after you walk out of your base stations' view and back, while the others are fine. You don't have to do anything. Once it has been more than 2 inches below the floor for 10 seconds, SteamVR works out again where it is. Stand still while it does if you can. That tracker is gone for about 12 seconds and then comes back by itself. It tries twice at most. It can't tell when a tracker is wrong but above the floor, and it does nothing when several are below it. It only works with trackers that have their own wireless receiver, like Vive Trackers.");
#endif
        if (changed)
            pManager->saveConfig();
        if (c.movesTrackersBack()) {
            ImGui::TextWrappedDisabled("The controllers buzz when the trackers were moved, and give a short tick if nothing needed fixing.");
            if (c.isContinuousCalibration()) {
                ImGui::TextDisabled("Not needed while continuous calibration is on.");
            } else if (c.calibrationError != CalibrationError::None) {
                ImGui::TextWrappedColored(warning, "Not working yet: calibrate once to start it.");
            } else if (c.realigner.isStartingUp()) {
                ImGui::TextWrapped("Comparing the room with last time. Put your trackers on, or pick up your controllers, and stand upright for a few seconds.");
            } else {
                switch (c.realigner.state()) {
                case wake::State::Learning:
                    if (c.realigner.gaveUp())
                        ImGui::TextWrappedColored(warning, "Couldn't tell whether your trackers or controllers moved the last time. If they're off, calibrate again.");
                    if (!c.realignAfterSleep || c.realigner.hasLearnedEnough())
                        ImGui::TextWrapped("Ready.");
                    else if (!c.realigner.room().empty())
                        ImGui::TextWrapped(c.realignWithTPose ? "Ready. The T-pose needs Vive Trackers, and about two minutes of standing and moving around with them on." : "Ready.");
                    else
                        ImGui::TextWrapped("Learning where you wear your trackers, this takes about two minutes of standing and moving around.");
                    break;
                case wake::State::Asleep:
                    ImGui::TextWrapped(c.realignAfterSleep ? "The headset is asleep." : "The headset slept, so the trackers may be off until SteamVR restarts.");
                    break;
                case wake::State::WaitingForPose:
                    if (!c.realigner.hasLearnedEnough())
                        ImGui::TextWrapped("Stand upright for a few seconds with your controllers in your hands.");
                    else
                        ImGui::TextWrapped(c.realignWithTPose ? "Stand upright. If the trackers are still off, look straight ahead and hold a T-pose for two seconds." : "Stand upright for a few seconds.");
                    break;
                case wake::State::Refining:
                    ImGui::TextWrapped("Moved the trackers back, fine-tuning while you move around.");
                    break;
                }
            }
        }
        ImGui::EndCard();
    }
}

// Everything else this fork changes, each with its own switch
void page_fixes(double currentTime)
{
    auto* pLogger = reentry::ReentryLogger::getInstance();
    auto* pConfig = ConfigurationManager::getInstance()->getConfiguration();

    // SteamVR keeps this one, and it can also be changed there
    static bool canAutoLaunch = false, autoLaunch = false;
    const int frame = ImGui::GetFrameCount();
    const bool opened = s_autoLaunchFrame < 0 || s_autoLaunchFrame < frame - 1;
    s_autoLaunchFrame = frame;
    if (opened) {
        canAutoLaunch = VRState::getInstance()->canAutoLaunch();
        autoLaunch = VRState::getInstance()->isAutoLaunchEnabled();
    }

    ImGui::PushFont(ImGui::fonts::pHeading, ImGui::k_TITLE_FONT_SIZE * 1.3f);
    ImGui::TextUnformatted("Other Fixes");
    ImGui::PopFont();
    ImGui::TextWrapped("Small fixes that make Space Calibrator and SteamVR nicer to use, such as calibrations that get stuck, Index controllers in the SteamVR menu, and how Space Calibrator starts. They don't move your trackers. What does is on the Tracking Fixes page.");
    ImGui::TextWrapped("Each fix has its own switch, so if one causes problems, you can turn off just that one here. \"Turn everything off\" turns off all of these and the tracking fixes, and then it works like the original Space Calibrator.");

    buildDebugReportCard();
    buildTurnEverythingOff();

    bool changed = false;
    ImGui::BeginCard("extras_calibration");
    ImGui::TextHeading("Calibrating");
    changed |= ImGui::CheckboxWithDescription("Stop calibrations that are stuck", &pConfig->stop_stuck_calibrations, "This fixes calibrations that never finish because a device isn't tracking. It stops after 30 seconds and tells you which device is the problem. Your previous calibration is kept.");
    changed |= ImGui::CheckboxWithDescription("Progress bar fix", &pConfig->ignore_boundary_reloads, "SteamVR sometimes refreshes the room boundary partway through a calibration, and the original Space Calibrator took that as a reason to start over. With this on, it ignores the refresh and carries on.");
    changed |= ImGui::CheckboxWithDescription("Wait for devices that turn on late", &pConfig->wait_for_late_devices, "This fixes your calibration not being used when the headset, controller or tracker turns on after Space Calibrator opens. It's applied as soon as the headset and any tracker are tracking, even if you calibrated with other devices, and stays saved while they're off.");
    ImGui::EndCard();

    ImGui::BeginCard("extras_headset");
    ImGui::TextHeading("Headset fixes (experimental)");
    changed |= ImGui::CheckboxWithDescription("Index system button with a Steam Frame", &pConfig->system_button_opens_menu, "This fixes the system button on Index controllers doing nothing when you use them with a Steam Frame. Tap it to open or close the SteamVR menu. It does nothing with other headsets. If a SteamVR update fixes the button and the menu opens and closes right away, turn this off.");
#if OS_WINDOWS
    changed |= ImGui::CheckboxWithDescription("Index pointer for the desktops in the SteamVR menu", &pConfig->desktop_pointer, "This fixes Index controllers not having a pointer in the SteamVR menu when you use them with a Steam Frame. Open one of your desktops in the menu, point at it and pull the trigger to click, or hold it to drag. It moves your Windows mouse. It can't reach the buttons around the desktop, because the headset draws those.");
#endif
    ImGui::EndCard();

    ImGui::BeginCard("extras_app");
    ImGui::TextHeading("%s", LOCALE_GET("settings_startup").c_str());
    ImGui::BeginDisabled(!canAutoLaunch);
    if (ImGui::CheckboxWithDescription(LOCALE_GET("settings_auto_launch").c_str(), &autoLaunch, LOCALE_GET("settings_auto_launch_description").c_str())) {
        VRState::getInstance()->setAutoLaunch(autoLaunch);
        s_autoLaunchFrame = -1;
    }
    ImGui::EndDisabled();
    changed |= ImGui::CheckboxWithDescription(LOCALE_GET("settings_start_minimized").c_str(), &pConfig->start_minimized, LOCALE_GET("settings_start_minimized_description").c_str());
    ImGui::EndCard();

    ImGui::BeginCard("extras_other");
    ImGui::TextHeading("Advanced features");
    if (pLogger && ImGui::CheckboxWithDescription("Toggle debugging", &pLogger->settings.autoStart, "This helps fix tracking problems by recording how everything moves to files on this PC. Turning it off stops the recording, and after two days the old files are deleted if file deletion is on.")) {
        pLogger->onDebuggingToggled(currentTime);
    }
    if (pLogger && ImGui::CheckboxWithDescription("Toggle debug file deletion", &pLogger->settings.deleteOld, "This fixes debug files filling up your disk. Only the last two recordings are kept. Turn it off to keep the last ten. Recordings from before you had this feature are always kept."))
        pLogger->saveSettings();
    ImGui::EndCard();

    if (changed)
        ConfigurationManager::getInstance()->saveConfiguration();
}

void page_about(double currentTime)
{
    const float k_SPACING = ImGui::GetStyle().ItemSpacing.y * 1.0f;

    ImGui::TextTitle("%s", LOCALE_GET("about_title").c_str());

    ImGui::Text("%s", LOCALE_GET("about_description").c_str());
    ImGui::TextWrapped("%s", LOCALE_GET("about_view_source_info").c_str());

    ImGui::Dummy(ImVec2(0, k_SPACING));

    ImGui::TextHeading("%s", LOCALE_GET("about_contributors_title").c_str());
    ImGui::TextWrapped("%s", LOCALE_GET("about_contributors_description").c_str());
    ImGui::BulletText("pushrax");
    ImGui::BulletText("bd_");
    ImGui::BulletText("ArticFox");
    ImGui::BulletText("hekky");
    ImGui::BulletText("pimaker");
    ImGui::BulletText("Roxyboy123");

    ImGui::Dummy(ImVec2(0, k_SPACING));

    ImGui::TextHeading("%s", LOCALE_GET("about_translators_title").c_str());
    ImGui::TextWrapped("%s", LOCALE_GET("about_translators_description").c_str());

    if (ImGui::BeginTable("credits_table", 2, ImGuiTableFlags_None)) {
        ImGui::TableNextColumn();
        ImGui::BulletText("hekky");
        ImGui::BulletText("Hash");
        ImGui::BulletText("lenr");
        ImGui::BulletText("CucumberWorks");
        ImGui::BulletText("shau");
        ImGui::BulletText("nym (qqq10)");
        ImGui::BulletText("m3gagluk");

        ImGui::TableNextColumn();
        ImGui::BulletText("Flippy");
        ImGui::BulletText("Nara");
        ImGui::BulletText("C'Ya");
        ImGui::BulletText("Dem01nS");
        ImGui::BulletText("Lorcy");
        ImGui::BulletText("KaiaKiuti");
    }
    ImGui::EndTable();

    ImGui::Dummy(ImVec2(0, k_SPACING));

    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(8.0f, 8.0f));

    if (ImGui::IconButton(ICON_MS_OPEN_IN_BROWSER, LOCALE_GET("about_link_github").c_str())) {
        platform::launchWebpage("https://github.com/hyblocker/OpenVR-SpaceCalibrator");
    }

    ImGui::SameLine();

    if (ImGui::IconButton(ICON_MS_OPEN_IN_BROWSER, LOCALE_GET("about_link_discord").c_str())) {
        platform::launchWebpage("https://discord.gg/YWN7Z9T8DP");
    }

    ImGui::SameLine();

    if (ImGui::IconButton(ICON_MS_FOLDER_OPEN, LOCALE_GET("about_link_logs_dir").c_str())) {
        platform::launchDirInFileBrowser(util::getSpaceCalibratorLogsDir());
    }

    ImGui::PopStyleVar();
    ImGui::Dummy(ImVec2(0, k_SPACING));

    ImGui::TextHeading("%s", LOCALE_GET("about_licenses_title").c_str());
    ImGui::TextWrapped("%s", LOCALE_GET("about_licenses_description").c_str());

    // throw it in a child container for funny box to make it clear this is a massive read-only block of text
    if (ImGui::BeginChild("##licenses_box", ImVec2(ImGui::GetContentRegionAvail().x - ImGui::GetStyle().WindowPadding.x, 0.0f), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY)) {
        ImGui::TextUnformatted(g_licenses_text.data(), g_licenses_text.data() + g_licenses_text.size());
    }
    ImGui::EndChild();
}

// a picture that didn't load gives a card without one: drawing it crashed
static ImTextureID previewTexture(const size_t idx)
{
    const renderer::TextureHandle_t hTexture = g_state.textures[idx].hTexture;
    return hTexture == renderer::k_INVALID_TEXTURE_HANDLE ? ImTextureID {} : (ImTextureID)hTexture;
}

// tutorial page
void page_tutorial(double currentTime)
{
    ImGui::TextTitle("%s", LOCALE_GET("learn_title").c_str());

#define DRAW_IMAGE(label, idx)                                                                                                                              \
    do {                                                                                                                                                    \
        /* one that didn't load is left out: drawing it crashed */                                                                                          \
        if (g_state.textures[idx].hTexture == renderer::k_INVALID_TEXTURE_HANDLE)                                                                           \
            break;                                                                                                                                          \
        if (ImGui::BeginChild((label), ImVec2(-1.0f, (float)g_state.textures[idx].dwHeight))) {                                                             \
            ImVec2 avail = ImGui::GetContentRegionAvail();                                                                                                  \
            ImGui::SetCursorPos(ImVec2((avail.x - (float)g_state.textures[idx].dwWidth) * 0.5f, (avail.y - (float)g_state.textures[idx].dwHeight) * 0.5f)); \
            ImGui::Image(g_state.textures[idx].hTexture, ImVec2((float)g_state.textures[idx].dwWidth, (float)g_state.textures[idx].dwHeight));              \
        }                                                                                                                                                   \
        ImGui::EndChild();                                                                                                                                  \
        ImGui::Spacing();                                                                                                                                   \
    } while (0)

    switch (g_state.dwSelectedLearnPage) {
    default:
    case LearnPage_Home: {
        constexpr float k_PREVIEW_IMAGE_SIZE_PIXELS = 140.0f;
        constexpr float k_CELL_PADDING = 4.0f;

        ImGui::PushStyleVar(ImGuiStyleVar_CellPadding, ImVec2(k_CELL_PADDING, k_CELL_PADDING));
        ImGui::BeginTable("ui_learn_toc_cards", 2, ImGuiTableFlags_None);

        ImGui::TableNextColumn();
        if (ImGui::InformationButton(ICON_MS_TARGET,
                LOCALE_GET("learn_card_standard_calibration").c_str(),
                LOCALE_GET("learn_card_standard_calibration_description").c_str(),
                previewTexture(EImageId_Learn_Preview_Standard),
                ImVec2(k_PREVIEW_IMAGE_SIZE_PIXELS, k_PREVIEW_IMAGE_SIZE_PIXELS))) {
            g_state.dwSelectedLearnPage = LearnPage_Standard;
        }

        ImGui::TableNextColumn();
        if (ImGui::InformationButton(ICON_MS_CYCLE,
                LOCALE_GET("learn_card_continuous_calibration").c_str(),
                LOCALE_GET("learn_card_continuous_calibration_description").c_str(),
                previewTexture(EImageId_Learn_Preview_Continuous),
                ImVec2(k_PREVIEW_IMAGE_SIZE_PIXELS, k_PREVIEW_IMAGE_SIZE_PIXELS))) {
            g_state.dwSelectedLearnPage = LearnPage_Continuous;
        }

        ImGui::TableNextColumn();
        if (ImGui::InformationButton(ICON_MS_SENSORS,
                LOCALE_GET("learn_card_base_station_management").c_str(),
                LOCALE_GET("learn_card_base_station_management_description").c_str(),
                previewTexture(EImageId_Learn_Preview_BaseStations),
                ImVec2(k_PREVIEW_IMAGE_SIZE_PIXELS, k_PREVIEW_IMAGE_SIZE_PIXELS))) {
            g_state.dwSelectedLearnPage = LearnPage_BaseStations;
        }

        ImGui::TableNextColumn();
        if (ImGui::InformationButton(ICON_MS_HANDHELD_CONTROLLER,
                LOCALE_GET("learn_card_ui_tour").c_str(),
                LOCALE_GET("learn_card_ui_tour_description").c_str(),
                previewTexture(EImageId_Learn_Preview_UITour),
                ImVec2(k_PREVIEW_IMAGE_SIZE_PIXELS, k_PREVIEW_IMAGE_SIZE_PIXELS))) {
            g_state.dwSelectedLearnPage = LearnPage_UITour;
        }

        ImGui::PopStyleVar();
        ImGui::EndTable();

        break;
    }
    case LearnPage_Standard: {
        ImGui::TextHeading("%s", LOCALE_GET("learn_card_standard_calibration").c_str());
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_standard_desc").c_str());
        ImGui::Spacing();

        ImGui::TextHeading("%s", LOCALE_GET("learn_page_standard_select_devices_title").c_str());
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_standard_select_devices_desc").c_str());
        ImGui::Bullet();
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_standard_ref_device").c_str());
        ImGui::Bullet();
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_standard_target_device").c_str());
        ImGui::Spacing();

        ImGui::TextHeading("%s", LOCALE_GET("learn_page_standard_perform_title").c_str());
        ImGui::Bullet();
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_standard_perform_step1").c_str());
        ImGui::Bullet();
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_standard_perform_step2").c_str());
        ImGui::Bullet();
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_standard_perform_step3").c_str());
        ImGui::Spacing();

        // @TODO: video demonstrating calibration method
        DRAW_IMAGE("calibrate_diagram", EImageId_LearnStandard_CalibrateDiagram);

        ImGui::TextHeading("%s", LOCALE_GET("learn_page_standard_speeds_title").c_str());
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_standard_speeds_desc").c_str());
        ImGui::Bullet();
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_standard_speed_fast").c_str());
        ImGui::Bullet();
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_standard_speed_slow").c_str());

        ImGui::Spacing();
        ImGui::Spacing();

        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_standard_completion_note").c_str());
        ImGui::Spacing();

        ImGui::BeginCardDanger("learn_note_drift");
        ImGui::TextHeading("%s", LOCALE_GET("learn_page_standard_drift_title").c_str());
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_standard_drift_desc").c_str());
        ImGui::EndCardDanger();

        break;
    }
    case LearnPage_Continuous: {
        ImGui::TextHeading("%s", LOCALE_GET("learn_card_continuous_calibration").c_str());
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_continuous_desc1").c_str());
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_continuous_desc2").c_str());
        ImGui::BeginCardDanger("info_dedicated_tracker_cont_cal");
        ImGui::TextHeading("%s", LOCALE_GET("learn_page_continuous_note_title").c_str());
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_continuous_note_desc").c_str());
        ImGui::EndCardDanger();
        ImGui::Spacing();
        ImGui::Spacing();
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_continuous_desc3").c_str());
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_continuous_setup_instructions").c_str());

        // pic of tracker on virtual VR headset to illustrate mounting
        DRAW_IMAGE("continuous_mount", EImageId_LearnContinuous_Mounting);

        ImGui::TextHeading("%s", LOCALE_GET("learn_page_continuous_should_use_title").c_str());
        ImGui::Bullet();
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_continuous_should_use_standard").c_str());
        ImGui::Bullet();
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_continuous_should_use_continuous").c_str());
        ImGui::Spacing();
        ImGui::Spacing();

        ImGui::TextHeading("%s", LOCALE_GET("learn_page_continuous_physical_setup_title").c_str());
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_continuous_physical_setup_desc1").c_str());
        ImGui::Spacing();
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_continuous_physical_setup_desc2").c_str());
        ImGui::Spacing();
        ImGui::Spacing();
        break;
    }
    case LearnPage_BaseStations: {
        ImGui::TextHeading("%s", LOCALE_GET("learn_card_base_station_management").c_str());
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_basestation_desc").c_str());
        ImGui::Spacing();

        ImGui::TextHeading("%s", LOCALE_GET("learn_page_basestation_1_title").c_str());
        ImGui::Spacing();
        DRAW_IMAGE("basestation_image_10_front", EImageId_LearnBaseStation_10_Front);
        ImGui::Spacing();
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_basestation_1_desc").c_str());
        ImGui::Spacing();
        DRAW_IMAGE("basestation_image_10_channel", EImageId_LearnBaseStation_10_Channel);
        ImGui::Spacing();
        ImGui::TextHeading("%s", LOCALE_GET("learn_page_basestation_2_title").c_str());
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_basestation_2_desc1").c_str());
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_basestation_2_desc2").c_str());
        ImGui::Spacing();
        DRAW_IMAGE("basestation_image_20", EImageId_LearnBaseStation_20);
        ImGui::Spacing();
        ImGui::TextHeading("%s", LOCALE_GET("learn_page_basestation_auto_power_title").c_str());
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_basestation_auto_power_desc").c_str());

        break;
    }
    case LearnPage_UITour: {
        ImGui::TextHeading("%s", LOCALE_GET("learn_card_ui_tour").c_str());
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_ui_tour_desc").c_str());
        ImGui::Spacing();

        ImGui::TextHeading("%s", LOCALE_GET("learn_page_ui_tour_calibration_heading").c_str());
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_ui_tour_cal_desc1").c_str());
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_ui_tour_cal_desc2").c_str());
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_ui_tour_cal_desc3").c_str());
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_ui_tour_cal_desc4").c_str());
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_ui_tour_cal_desc5").c_str());

        DRAW_IMAGE("ui_tour_0", EImageId_LearnUI_Unk0);

        ImGui::TextHeading("%s", LOCALE_GET("learn_page_ui_tour_base_stations_heading").c_str());
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_ui_tour_bs_desc").c_str());
        ImGui::Spacing();

        DRAW_IMAGE("ui_tour_1", EImageId_LearnUI_Unk1);

        ImGui::TextHeading("%s", LOCALE_GET("learn_page_ui_tour_settings_heading").c_str());
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_ui_tour_settings_desc1").c_str());
        ImGui::Spacing();
        ImGui::TextWrapped("%s", LOCALE_GET("learn_page_ui_tour_settings_desc2").c_str());

        break;
    }
    }
    if (g_state.dwSelectedLearnPage != LearnPage_Home) {
        if (ImGui::IconButton(ICON_MS_ARROW_BACK, LOCALE_GET("learn_action_back").c_str())) {
            g_state.dwSelectedLearnPage = LearnPage_Home;
        }
    }

#undef DRAW_IMAGE
}

// UI CORE LAYOUT

SpaceCalibratorVerticalTab_t g_spaceCalUiTabs[] = {
    {
        .szLocaleKey = "tab_page_calibration",
        .szIcon = ICON_MS_TARGET,
        .fnDrawTab = page_calibration,
        .bIsAdvancedTab = false,
    },
    {
        .szLocaleKey = "tab_page_extras",
        .szIcon = ICON_MS_TOGGLE_ON,
        .fnDrawTab = page_extras,
        .bIsAdvancedTab = false,
    },
    {
        .szLocaleKey = "tab_page_graphs",
        .szIcon = ICON_MS_STACKED_LINE_CHART,
        .fnDrawTab = page_graphs,
        .bIsAdvancedTab = true,
    },
    {
        .szLocaleKey = "tab_page_base_station_management",
        .szIcon = ICON_MS_SENSORS,
        .fnDrawTab = page_base_station_management,
        .bIsAdvancedTab = false,
    }, // ICON_MS_CELL_TOWER
    {
        .szLocaleKey = "tab_page_fixes",
        .szIcon = ICON_MS_BUILD,
        .fnDrawTab = page_fixes,
        .bIsAdvancedTab = false,
    },
    {
        .szLocaleKey = "tab_page_settings",
        .szIcon = ICON_MS_SETTINGS,
        .fnDrawTab = page_settings,
        .bIsAdvancedTab = false,
    },
    {
        .szLocaleKey = "tab_page_debug",
        .szIcon = ICON_MS_TERMINAL,
        .fnDrawTab = page_debug,
        .bIsAdvancedTab = true,
    },
    {
        .szLocaleKey = "tab_page_learn",
        .szIcon = ICON_MS_SCHOOL,
        .fnDrawTab = page_tutorial,
        .bIsAdvancedTab = false,
    },
    {
        .szLocaleKey = "tab_page_about",
        .szIcon = ICON_MS_INFO,
        .fnDrawTab = page_about,
        .bIsAdvancedTab = false,
    },
};
constexpr size_t k_TAB_INDEX_LEARN = 7; // @NOTE: hardcoded- adjust if we add more
constexpr size_t k_SIZE_SPACECAL_UI_TABS = sizeof(g_spaceCalUiTabs) / sizeof(g_spaceCalUiTabs[0]);

inline bool verticalTab(const SpaceCalibratorVerticalTab_t& tabData, bool selected, const ImVec2& size)
{
    ImGuiWindow* window = ImGui::GetCurrentWindow();
    if (window->SkipItems)
        return false;

    ImGuiContext& g = *GImGui;
    const ImGuiStyle& style = g.Style;
    const ImGuiID id = window->GetID(tabData.szLocaleKey);

    ImVec2 pos = window->DC.CursorPos;
    const ImRect bb(pos, ImVec2(pos.x + size.x, pos.y + size.y));
    ImGui::ItemSize(size, style.FramePadding.y);
    if (!ImGui::ItemAdd(bb, id))
        return false;

    bool hovered, held;
    bool pressed = ImGui::ButtonBehavior(bb, id, &hovered, &held);

    constexpr ImU32 k_TRANSPARENT = IM_COL32(0, 0, 0, 0);
    constexpr float k_IndicatorWidth = 4.0f;
    constexpr float k_IconTextGap = 8.0f;
    const float k_LeftTextMargin = style.FramePadding.x * 2 + k_IndicatorWidth;

    if (selected || hovered) {
        ImU32 col_bg_max = k_TRANSPARENT;
        ImU32 col_bg_min = k_TRANSPARENT;
        if (selected) {
            col_bg_max = ImGui::GetColorU32(ImGuiCol_HeaderActive);
            col_bg_max = IM_COL32_SET_ALPHA(col_bg_max, 90); // 35% opacity
            col_bg_min = IM_COL32_SET_ALPHA(col_bg_max, 27); // 10% opacity
        } else if (hovered) {
            col_bg_max = ImGui::GetColorU32(ImGuiCol_HeaderHovered);
            col_bg_max = IM_COL32_SET_ALPHA(col_bg_max, 45); // 17.5% opacity
            col_bg_min = IM_COL32_SET_ALPHA(col_bg_max, 14); // 5% opacity
        }

        ImVec2 startPos = bb.Min;
        if (selected) {
            startPos.x += k_IndicatorWidth;
        }
        window->DrawList->AddRectFilledMultiColor(startPos, bb.Max, col_bg_max, col_bg_min, col_bg_min, col_bg_max);
    }

    if (selected) {
        ImVec2 line_min = bb.Min;
        ImVec2 line_max = ImVec2(bb.Min.x + k_IndicatorWidth, bb.Max.y);
        ImU32 col_line = ImGui::GetColorU32(ImGuiCol_SliderGrab);

        window->DrawList->AddRectFilled(line_min, line_max, col_line, style.FrameRounding, ImDrawFlags_RoundCornersLeft);
    }

    if (selected && hovered) {
        g_state.bCursorOverriddenThisFrame = true;
    }

    float final_text_offset_x = k_LeftTextMargin;

    // icon rendering
    ImVec2 iconSize = ImGui::CalcTextSize(tabData.szIcon, nullptr, true);
    float icon_y_offset = (size.y - iconSize.y) * 0.5f;
    ImVec2 icon_pos = ImVec2(bb.Min.x + final_text_offset_x, bb.Min.y + icon_y_offset);
    ImGui::RenderText(icon_pos, tabData.szIcon);
    final_text_offset_x += iconSize.x + k_IconTextGap;

    // text rendering
    std::string textStr = LOCALE_GET(tabData.szLocaleKey);
    ImVec2 textSize = ImGui::CalcTextSize(textStr.c_str(), nullptr, true);
    float text_y_offset = (size.y - textSize.y) * 0.5f;
    ImVec2 text_pos = ImVec2(bb.Min.x + final_text_offset_x, bb.Min.y + text_y_offset);
    ImGui::RenderText(text_pos, textStr.c_str());

    return pressed;
}

inline void drawMainView(double currentTime)
{
    // @TODO: temp hardcode, move to header or some ui_config.h idk
    const float k_SIDEBAR_WIDTH = 220.0f;
    const float k_SIDEBAR_TAB_HEIGHT = 48.0f;
    const float k_CONTENT_AREA_PADDING = 5.0f;

    size_t lastSelectedPage = g_state.dwSelectedUiPage;

    // sidebar
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(0.0f, 0.0f));
    ImGui::BeginChild("Sidebar", ImVec2(k_SIDEBAR_WIDTH, 0), ImGuiChildFlags_None);
    ImGui::Spacing();

    for (size_t i = 0; i < k_SIZE_SPACECAL_UI_TABS; ++i) {
        if (g_spaceCalUiTabs[i].bIsAdvancedTab && !g_state.bIsSettingsAdvanced) {
            continue;
        }
        ImGui::PushID((int)i);

        float itemWidth = ImGui::GetContentRegionAvail().x - ImGui::GetStyle().FramePadding.x;

        if (verticalTab(g_spaceCalUiTabs[i], g_state.dwSelectedUiPage == i, ImVec2(itemWidth, k_SIDEBAR_TAB_HEIGHT))) {
            g_state.dwSelectedUiPage = i;
        }

        ImGui::PopID();
        ImGui::Spacing();
    }
    ImGui::EndChild();
    ImGui::PopStyleVar(2);

    ImGui::SameLine();

    // content
    ImGui::BeginChild("ContentArea", ImVec2(0, ImGui::GetFrameHeightWithSpacing() * -2.0f), ImGuiChildFlags_None);

    // reset scroll pos on page change
    if (lastSelectedPage != g_state.dwSelectedUiPage) {
        ImGui::SetScrollY(0.0f);
    }

    ImGui::Dummy(ImVec2(0, k_CONTENT_AREA_PADDING));
    ImGui::Indent(k_CONTENT_AREA_PADDING);

    if (g_state.dwSelectedUiPage < k_SIZE_SPACECAL_UI_TABS) {
        g_spaceCalUiTabs[g_state.dwSelectedUiPage].fnDrawTab(currentTime);
    }

    ImGui::Unindent(k_CONTENT_AREA_PADDING);
    ImGui::EndChild();
}

// UI ENTRY POINT

void drawInterface(bool isOverlay, double currentTime)
{
    g_state.bIsRunningInOverlay = isOverlay;
    g_state.bIsSettingsAdvanced = ConfigurationManager::getInstance()->getConfiguration()->advanced_settings;
    g_state.bIgnoreStageTrackingWarning = ConfigurationManager::getInstance()->getConfiguration()->ignore_stage_tracking_warning;
    g_state.bCursorOverriddenThisFrame = false;
    g_state.bBaseStationPowerManagementEnabled = ConfigurationManager::getInstance()->getConfiguration()->base_stations.auto_power_management_enabled;
    g_state.bBaseStationPowerManagementOnStartup = ConfigurationManager::getInstance()->getConfiguration()->base_stations.auto_turn_on_during_startup;
    g_state.bBaseStationPowerManagementOnShutdown = ConfigurationManager::getInstance()->getConfiguration()->base_stations.auto_turn_off_during_shutdown;
    g_state.bBaseStationPowerManagementOffModeIsSleep = !ConfigurationManager::getInstance()->getConfiguration()->base_stations.off_should_use_standby;
    // reset learn page index to home if we're not in the learn page
    if (g_state.dwSelectedUiPage != k_TAB_INDEX_LEARN) {
        g_state.dwSelectedLearnPage = LearnPage_Home;
    }

    // load base station nicknames from config
    if (!g_state.bNicknamesLoaded) {
        g_state.textures[EImageId_LearnStandard_CalibrateDiagram] = renderer::getRenderContext(renderer::GraphicsBackend::OpenGL)->loadTexture(util::getSpaceCalibratorImagesDir() / "img_learn_calibrate_diagram.png");
        g_state.textures[EImageId_LearnContinuous_Mounting] = renderer::getRenderContext(renderer::GraphicsBackend::OpenGL)->loadTexture(util::getSpaceCalibratorImagesDir() / "img_learn_continuous_mount.png");
        g_state.textures[EImageId_LearnBaseStation_10_Front] = renderer::getRenderContext(renderer::GraphicsBackend::OpenGL)->loadTexture(util::getSpaceCalibratorImagesDir() / "img_learn_basestation_10_front.png");
        g_state.textures[EImageId_LearnBaseStation_10_Channel] = renderer::getRenderContext(renderer::GraphicsBackend::OpenGL)->loadTexture(util::getSpaceCalibratorImagesDir() / "img_learn_basestation_10_channel.png");
        g_state.textures[EImageId_LearnBaseStation_20] = renderer::getRenderContext(renderer::GraphicsBackend::OpenGL)->loadTexture(util::getSpaceCalibratorImagesDir() / "img_learn_basestation_20.png");
        g_state.textures[EImageId_LearnUI_Unk0] = renderer::getRenderContext(renderer::GraphicsBackend::OpenGL)->loadTexture(util::getSpaceCalibratorImagesDir() / "img_learn_ui_0.png");
        g_state.textures[EImageId_LearnUI_Unk1] = renderer::getRenderContext(renderer::GraphicsBackend::OpenGL)->loadTexture(util::getSpaceCalibratorImagesDir() / "img_learn_ui_1.png");

        g_state.textures[EImageId_Learn_Preview_Standard] = renderer::getRenderContext(renderer::GraphicsBackend::OpenGL)->loadTexture(util::getSpaceCalibratorImagesDir() / "img_learn_preview_standard.png");
        g_state.textures[EImageId_Learn_Preview_Continuous] = renderer::getRenderContext(renderer::GraphicsBackend::OpenGL)->loadTexture(util::getSpaceCalibratorImagesDir() / "img_learn_preview_continuous.png");
        g_state.textures[EImageId_Learn_Preview_BaseStations] = renderer::getRenderContext(renderer::GraphicsBackend::OpenGL)->loadTexture(util::getSpaceCalibratorImagesDir() / "img_learn_preview_basestations.png");
        g_state.textures[EImageId_Learn_Preview_UITour] = renderer::getRenderContext(renderer::GraphicsBackend::OpenGL)->loadTexture(util::getSpaceCalibratorImagesDir() / "img_learn_preview_uitour.png");

        if (g_state.aBaseStations.capacity() == 0) {
            g_state.aBaseStations.reserve(64);
        }

        const auto& nicknames = ConfigurationManager::getInstance()->getConfiguration()->base_stations.nicknames;
        for (const auto& pair : nicknames) {
            const std::string& serial = pair.first;
            const std::string& nickname = pair.second;

            int baseStationIdx = -1;
            for (size_t i = 0; i < g_state.aBaseStations.size(); i++) {
                if (g_state.aBaseStations[i].szBaseStationId == serial) {
                    baseStationIdx = (int)i;
                    break;
                }
            }

            // station somehow exists already on frame one
            if (baseStationIdx != -1) {
                g_state.aBaseStations[baseStationIdx].szNickname = nickname;
                if (g_state.aBaseStations[baseStationIdx].szNickname.size() < 512) {
                    g_state.aBaseStations[baseStationIdx].szNickname.resize(512, '\0');
                }
            } else {
                // add new entry
                UserInterface_BaseStationState_t& entry = g_state.aBaseStations.emplace_back(UserInterface_BaseStationState_t {
                    .bIsEditing = false,
                    .szBaseStationId = serial,
                    .szNickname = nickname,
                });
                entry.szNickname.resize(512, '\0');
            }
        }

        g_state.bNicknamesLoaded = true;
    }

    auto& io = ImGui::GetIO();

#if _DEBUG
#define IMGUI_USE_DEBUG_WINDOW
#endif

    // disable ctrl + tab, pointless in a VR overlay https://github.com/ocornut/imgui/issues/7987
#if !defined(IMGUI_USE_DEBUG_WINDOW)
    ImGui::Shortcut(ImGuiMod_Ctrl | ImGuiKey_Tab, ImGuiInputFlags_RouteGlobal);
#endif // IMGUI_USE_DEBUG_WINDOW

    constexpr ImGuiWindowFlags k_bareWindowFlags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse | ImGuiWindowFlags_NoCollapse
#if !defined(IMGUI_USE_DEBUG_WINDOW)
        | ImGuiWindowFlags_NoNavFocus
#endif // IMGUI_USE_DEBUG_WINDOW
        ;

    ImGui::SetNextWindowPos(ImVec2(0.0f, 0.0f), ImGuiCond_Always);
    ImGui::SetNextWindowSize(io.DisplaySize, ImGuiCond_Always);

    ImGui::Begin("Space Calibrator", nullptr, k_bareWindowFlags);

    drawMainView(currentTime);

    buildVersionInfo();
    buildTrackingFixesNotice();
#if OS_WINDOWS
    buildIndexNotice();
#endif
    ImGui::End();

    // mouse cursor
    if (ImGui::IsAnyItemHovered() && !g_state.bCursorOverriddenThisFrame) {
        ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
    }

#if defined(IMGUI_USE_DEBUG_WINDOW)
    ImGui::ShowDemoWindow();
#endif // IMGUI_USE_DEBUG_WINDOW
}

void cleanupInterface()
{
    for (size_t i = 0; i < EImageId_Count; i++) {
        renderer::getRenderContext(renderer::GraphicsBackend::OpenGL)->destroyTexture(g_state.textures[i]);
    }
}
}
