cmake_minimum_required (VERSION 3.8)

# Unit tests for code that doesn't need SteamVR. Enable with -DSPACECAL_BUILD_TESTS=ON.
add_executable(StationHoldTest ${CMAKE_SOURCE_DIR}/tests/station_hold_test.cpp)
set_target_properties(StationHoldTest PROPERTIES CXX_STANDARD 23 CXX_STANDARD_REQUIRED ON)
target_include_directories(StationHoldTest
    PRIVATE ${CMAKE_SOURCE_DIR}/src/common
    PRIVATE ${CMAKE_SOURCE_DIR}/vendor/eigen)
target_compile_definitions(StationHoldTest PRIVATE EIGEN_HAS_STD_RESULT_OF=0)
if (MSVC)
    target_compile_definitions(StationHoldTest PRIVATE _USE_MATH_DEFINES NOMINMAX)
endif()
add_test(NAME StationHoldTest COMMAND StationHoldTest)

add_executable(StationBumpTest ${CMAKE_SOURCE_DIR}/tests/station_bump_test.cpp)
set_target_properties(StationBumpTest PROPERTIES CXX_STANDARD 23 CXX_STANDARD_REQUIRED ON)
target_include_directories(StationBumpTest
    PRIVATE ${CMAKE_SOURCE_DIR}/src/common
    PRIVATE ${CMAKE_SOURCE_DIR}/vendor/eigen)
target_compile_definitions(StationBumpTest PRIVATE EIGEN_HAS_STD_RESULT_OF=0)
if (MSVC)
    target_compile_definitions(StationBumpTest PRIVATE _USE_MATH_DEFINES NOMINMAX)
endif()
add_test(NAME StationBumpTest COMMAND StationBumpTest)

add_executable(StuckTrackerTest ${CMAKE_SOURCE_DIR}/tests/stuck_tracker_test.cpp)
set_target_properties(StuckTrackerTest PROPERTIES CXX_STANDARD 23 CXX_STANDARD_REQUIRED ON)
target_include_directories(StuckTrackerTest
    PRIVATE ${CMAKE_SOURCE_DIR}/src/common
    PRIVATE ${CMAKE_SOURCE_DIR}/vendor/eigen)
target_compile_definitions(StuckTrackerTest PRIVATE EIGEN_HAS_STD_RESULT_OF=0)
if (MSVC)
    target_compile_definitions(StuckTrackerTest PRIVATE _USE_MATH_DEFINES NOMINMAX)
endif()
add_test(NAME StuckTrackerTest COMMAND StuckTrackerTest)

add_executable(WakeRealignTest
    ${CMAKE_SOURCE_DIR}/tests/wake_realign_test.cpp
    ${CMAKE_SOURCE_DIR}/src/overlay/wake_realign.cpp)
set_target_properties(WakeRealignTest PROPERTIES CXX_STANDARD 23 CXX_STANDARD_REQUIRED ON)
target_include_directories(WakeRealignTest
    PRIVATE ${CMAKE_SOURCE_DIR}/src/overlay
    PRIVATE ${CMAKE_SOURCE_DIR}/vendor/eigen)
target_compile_definitions(WakeRealignTest PRIVATE EIGEN_HAS_STD_RESULT_OF=0)
if (MSVC)
    target_compile_definitions(WakeRealignTest PRIVATE _USE_MATH_DEFINES NOMINMAX)
endif()
add_test(NAME WakeRealignTest COMMAND WakeRealignTest)

add_executable(DeviceMatchTest
    ${CMAKE_SOURCE_DIR}/tests/device_match_test.cpp
    ${CMAKE_SOURCE_DIR}/src/overlay/device_match.cpp)
set_target_properties(DeviceMatchTest PROPERTIES CXX_STANDARD 23 CXX_STANDARD_REQUIRED ON)
target_include_directories(DeviceMatchTest
    PRIVATE ${CMAKE_SOURCE_DIR}/src/overlay
    PRIVATE ${CMAKE_SOURCE_DIR}/vendor/eigen)
target_compile_definitions(DeviceMatchTest PRIVATE EIGEN_HAS_STD_RESULT_OF=0)
if (MSVC)
    target_compile_definitions(DeviceMatchTest PRIVATE _USE_MATH_DEFINES NOMINMAX)
endif()
add_test(NAME DeviceMatchTest COMMAND DeviceMatchTest)

add_executable(DebugReportTest
    ${CMAKE_SOURCE_DIR}/tests/debug_report_test.cpp
    ${CMAKE_SOURCE_DIR}/src/overlay/debug_report_files.cpp)
set_target_properties(DebugReportTest PROPERTIES CXX_STANDARD 23 CXX_STANDARD_REQUIRED ON)
target_include_directories(DebugReportTest PRIVATE ${CMAKE_SOURCE_DIR}/src/overlay)
add_test(NAME DebugReportTest COMMAND DebugReportTest)

add_executable(RecordingCleanupTest
    ${CMAKE_SOURCE_DIR}/tests/recording_cleanup_test.cpp
    ${CMAKE_SOURCE_DIR}/src/overlay/recording_cleanup.cpp)
set_target_properties(RecordingCleanupTest PROPERTIES CXX_STANDARD 23 CXX_STANDARD_REQUIRED ON)
target_include_directories(RecordingCleanupTest PRIVATE ${CMAKE_SOURCE_DIR}/src/overlay)
add_test(NAME RecordingCleanupTest COMMAND RecordingCleanupTest)

add_executable(SystemButtonTest ${CMAKE_SOURCE_DIR}/tests/system_button_test.cpp)
set_target_properties(SystemButtonTest PROPERTIES CXX_STANDARD 23 CXX_STANDARD_REQUIRED ON)
target_include_directories(SystemButtonTest PRIVATE ${CMAKE_SOURCE_DIR}/src/common)
add_test(NAME SystemButtonTest COMMAND SystemButtonTest)

add_executable(PointerClickTest ${CMAKE_SOURCE_DIR}/tests/pointer_click_test.cpp)
set_target_properties(PointerClickTest PROPERTIES CXX_STANDARD 23 CXX_STANDARD_REQUIRED ON)
target_include_directories(PointerClickTest PRIVATE ${CMAKE_SOURCE_DIR}/src/overlay)
add_test(NAME PointerClickTest COMMAND PointerClickTest)

add_executable(ConfigurationTextTest ${CMAKE_SOURCE_DIR}/tests/configuration_text_test.cpp)
set_target_properties(ConfigurationTextTest PROPERTIES CXX_STANDARD 23 CXX_STANDARD_REQUIRED ON)
target_include_directories(ConfigurationTextTest
    PRIVATE ${CMAKE_SOURCE_DIR}/src/overlay
    PRIVATE ${CMAKE_SOURCE_DIR}/src/common
    PRIVATE ${CMAKE_SOURCE_DIR}/vendor/glaze/include)
if (MSVC)
    target_compile_definitions(ConfigurationTextTest PRIVATE NOMINMAX)
    target_compile_options(ConfigurationTextTest PRIVATE /bigobj)
endif()
add_test(NAME ConfigurationTextTest COMMAND ConfigurationTextTest)

# the only test that needs the common library: reading and replacing files, and folder names in any language
add_executable(UtilFileTest ${CMAKE_SOURCE_DIR}/tests/util_file_test.cpp)
set_target_properties(UtilFileTest PROPERTIES CXX_STANDARD 23 CXX_STANDARD_REQUIRED ON)
target_include_directories(UtilFileTest PRIVATE ${CMAKE_SOURCE_DIR}/src/common)
target_link_libraries(UtilFileTest PRIVATE SpaceCalibratorCommon)
add_test(NAME UtilFileTest COMMAND UtilFileTest)

# log files in a folder with a name in any language, and clearing out the old ones
add_executable(LogFileTest ${CMAKE_SOURCE_DIR}/tests/log_file_test.cpp)
set_target_properties(LogFileTest PROPERTIES CXX_STANDARD 23 CXX_STANDARD_REQUIRED ON)
target_include_directories(LogFileTest PRIVATE ${CMAKE_SOURCE_DIR}/src/common)
target_compile_definitions(LogFileTest PRIVATE FMTQUILL_EXCEPTIONS=0)
target_link_libraries(LogFileTest PRIVATE SpaceCalibratorCommon quill)
add_test(NAME LogFileTest COMMAND LogFileTest)

# translated texts with placeholders, and what happens when a translation gets one wrong
add_executable(LocaleFormatTest ${CMAKE_SOURCE_DIR}/tests/locale_format_test.cpp)
set_target_properties(LocaleFormatTest PROPERTIES CXX_STANDARD 23 CXX_STANDARD_REQUIRED ON)
target_include_directories(LocaleFormatTest PRIVATE ${CMAKE_SOURCE_DIR}/src/overlay)
target_link_libraries(LocaleFormatTest PRIVATE fmt)
add_test(NAME LocaleFormatTest COMMAND LocaleFormatTest)

# Reading, upgrading and saving the settings file, with the real code and a settings folder of its own. One case
# per run, as the settings can only be started once per program
add_executable(ConfigurationTest
    ${CMAKE_SOURCE_DIR}/tests/configuration_test.cpp
    ${CMAKE_SOURCE_DIR}/src/overlay/configuration.cpp)
set_target_properties(ConfigurationTest PROPERTIES CXX_STANDARD 23 CXX_STANDARD_REQUIRED ON)
target_include_directories(ConfigurationTest
    PRIVATE ${CMAKE_SOURCE_DIR}
    PRIVATE ${CMAKE_SOURCE_DIR}/src/overlay
    PRIVATE ${CMAKE_SOURCE_DIR}/src/common
    PRIVATE ${CMAKE_SOURCE_DIR}/vendor/glaze/include
    PRIVATE ${CMAKE_SOURCE_DIR}/vendor/eigen)
target_compile_definitions(ConfigurationTest PRIVATE EIGEN_HAS_STD_RESULT_OF=0 IS_OVERLAY FMTQUILL_EXCEPTIONS=0)
if (MSVC)
    target_compile_definitions(ConfigurationTest PRIVATE _USE_MATH_DEFINES NOMINMAX UNICODE _CRT_SECURE_NO_WARNINGS)
    target_compile_options(ConfigurationTest PRIVATE /bigobj)
endif()
target_link_libraries(ConfigurationTest PRIVATE SpaceCalibratorCommon quill fmt Vulkan-Headers)
foreach(CASE missing corrupt empty roundtrip upgrade1 upgrade0 newer answered continuous unreadable held)
    add_test(NAME ConfigurationTest_${CASE} COMMAND ConfigurationTest ${CASE})
endforeach()

# the calibration maths on made-up samples where the right answer is known
add_executable(CalibrationSolveTest
    ${CMAKE_SOURCE_DIR}/tests/calibration_solve_test.cpp
    ${CMAKE_SOURCE_DIR}/src/overlay/calibration_solve.cpp)
set_target_properties(CalibrationSolveTest PROPERTIES CXX_STANDARD 23 CXX_STANDARD_REQUIRED ON)
target_include_directories(CalibrationSolveTest
    PRIVATE ${CMAKE_SOURCE_DIR}
    PRIVATE ${CMAKE_SOURCE_DIR}/src/overlay
    PRIVATE ${CMAKE_SOURCE_DIR}/src/common
    PRIVATE ${CMAKE_SOURCE_DIR}/vendor/glaze/include
    PRIVATE ${CMAKE_SOURCE_DIR}/vendor/eigen)
target_compile_definitions(CalibrationSolveTest PRIVATE EIGEN_HAS_STD_RESULT_OF=0 IS_OVERLAY FMTQUILL_EXCEPTIONS=0)
if (MSVC)
    target_compile_definitions(CalibrationSolveTest PRIVATE _USE_MATH_DEFINES NOMINMAX UNICODE _CRT_SECURE_NO_WARNINGS)
    target_compile_options(CalibrationSolveTest PRIVATE /bigobj)
endif()
target_link_libraries(CalibrationSolveTest PRIVATE SpaceCalibratorCommon quill fmt Vulkan-Headers)
add_test(NAME CalibrationSolveTest COMMAND CalibrationSolveTest)
