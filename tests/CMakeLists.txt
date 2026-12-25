cmake_minimum_required (VERSION 3.8)

# Unit tests for code that doesn't need SteamVR. Enable with -DSPACECAL_BUILD_TESTS=ON.
add_executable(ReentryAnalysisTest
    ${CMAKE_SOURCE_DIR}/tests/reentry_analysis_test.cpp
    ${CMAKE_SOURCE_DIR}/src/overlay/reentry_analysis.cpp)
set_target_properties(ReentryAnalysisTest PROPERTIES CXX_STANDARD 23 CXX_STANDARD_REQUIRED ON)
target_include_directories(ReentryAnalysisTest
    PRIVATE ${CMAKE_SOURCE_DIR}/src/overlay
    PRIVATE ${CMAKE_SOURCE_DIR}/vendor/eigen)
target_compile_definitions(ReentryAnalysisTest PRIVATE EIGEN_HAS_STD_RESULT_OF=0)
if (MSVC)
    target_compile_definitions(ReentryAnalysisTest PRIVATE _USE_MATH_DEFINES NOMINMAX)
endif()
add_test(NAME ReentryAnalysisTest COMMAND ReentryAnalysisTest)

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
