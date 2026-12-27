#include "base_station_management.h"
#include "log.h"
#include "platform.h"
#include "util.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <fmt/format.h>
#include <fmt/ranges.h>
#include <memory>
#include <mutex>
#include <simplecble/simplecble.h>
#include <string.h>
#include <thread>
#include <vector>

// use to dump hex data to log
// @NOTE: makes log files significantly larger!
// #define BLUETOOTH_LOGGING_VERBOSE

#if OS_WINDOWS
#include <objbase.h> // need COM for worker thread

#include <windows.h>

#endif // OS_WINDOWS

namespace spacecal {
namespace bluetooth {

    // how many times a job should be attempted for
    constexpr size_t k_MAX_OPERATION_ATTEMPTS = 8;
    constexpr size_t k_MAX_OPERATION_ATTEMPTS_ON_EXIT = 3;
    constexpr size_t k_RETRY_DELAY_MS = 1000;
    // finding them all takes a few seconds, and longer when Bluetooth is slow to start
    constexpr auto k_STARTUP_TURN_ON_TIME = std::chrono::minutes(2);

    enum EBleJobType_t : uint8_t {
        BleJob_SetChannel,
        BleJob_SetPower,
    };

    struct BleJob_t {
        EBleJobType_t type;
        std::string szSerialNumber; // not the index, as that changes when another base station is found
        uint8_t data; // channel id / power state enum
        size_t attempts = 0;
        std::chrono::steady_clock::time_point notBefore = {};
    };

    // simplecble allocates a handle for every advertisement it reports, and leaves it to us to release it
    using PeripheralHandle = std::shared_ptr<void>;

    // ---- BLE worker thread: owns the WinRT/COM apartment, executes jobs serially ----
    struct BleWorkerState_t {
        std::thread thread;
        std::mutex mutex;
        std::condition_variable cv;
        std::deque<BleJob_t> queue;
        std::atomic<bool> running = false;
    };

    BleWorkerState_t g_ble_worker;

    struct BaseStationInternal_t {
        BaseStation_t base_station;

        PeripheralHandle hBtDevice;
        bool isOldFirmware = false;
    };

    struct BaseStationManagementState_t {
        std::vector<simpleble_adapter_t> aAdapters;
        std::vector<BaseStationInternal_t> aTrackedBaseStations;
        std::chrono::steady_clock::time_point turnOnUntil = {}; // base stations found before this are turned on
        std::mutex mutexBaseStationList; // for the two above
        std::atomic<bool> bStationsChannelCollision = false;
        std::thread scannerThread;
        std::mutex mutexScanThread;
        std::condition_variable cvScanThread;
        std::atomic<bool> bScanThreadRunning = false;
        std::atomic<bool> bRescanRequested = false;
    };

    BaseStationManagementState_t g_base_station_state;

    // Base station 1.0 GATT characteristics
    constexpr simpleble_uuid_t BASE_STATION_1_POWER_SERVICE_UUID = { "0000cb00-0000-1000-8000-00805f9b34fb" };
    constexpr simpleble_uuid_t BASE_STATION_1_POWER_CHARACTERISTIC_UUID = { "0000cb01-0000-1000-8000-00805f9b34fb" };

    // Base station 2.0 GATT characteristics
    constexpr simpleble_uuid_t BASE_STATION_2_SERVICE_UUID = { "00001523-1212-efde-1523-785feabcd124" };
    constexpr simpleble_uuid_t BASE_STATION_2_MODE_CHARACTERISTIC_UUID = { "00001524-1212-efde-1523-785feabcd124" };
    constexpr simpleble_uuid_t BASE_STATION_2_IDENTIFY_CHARACTERISTIC_UUID = { "00008421-1212-efde-1523-785feabcd124" };
    constexpr simpleble_uuid_t BASE_STATION_2_POWER_CHARACTERISTIC_UUID = { "00001525-1212-efde-1523-785feabcd124" };

    constexpr uint8_t k_LIGHTHOUSE_10_PING_MAGIC = 0x12;
    const uint32_t k_LIGHTHOUSE_10_GENERIC_ID = 0xFFFFFFFF;


    // Should do something similar for BS 1.0s
    struct BaseStation20_InfoState {
        char header[2];
        uint8_t channel;
        uint8_t unk1;
        uint8_t power_state;
        uint8_t unk3;
        uint8_t is_faulty; // 1 => faulty (red light)
    };

    // to turn on from standby ->
    enum Lighthouse10Command_t : uint8_t {
        LH10Cmd_PowerOn = 0x00,
        LH10Cmd_Standby = 0x01,
        LH10Cmd_Wakeup = 0x02,
    };

    enum Lighthouse10Channel_t : uint8_t {
        LH10Chn_A = 0x00,
        LH10Chn_B = 0x01,
        LH10Chn_C = 0x02,
    };

    // 1.0 power packet
    struct Lighthouse10_PowerPacket_t {
        uint8_t magic = k_LIGHTHOUSE_10_PING_MAGIC;
        uint8_t command;

        uint16_t timeout; // big endian, seconds
        uint32_t id = k_LIGHTHOUSE_10_GENERIC_ID;

        uint8_t _tail[12];
    };

    // these return whether it worked, and can take several seconds
    bool set_base_station_10_power_state(const BaseStationInternal_t& station, EPowerState_t target_state);
    bool set_base_station_20_channel_state(const BaseStationInternal_t& station, uint8_t target_channel);
    bool set_base_station_20_power_state(const BaseStationInternal_t& station, EPowerState_t target_state);

    // only call this while holding mutexBaseStationList
    BaseStationInternal_t* find_base_station(const std::string& szSerialNumber)
    {
        for (auto& station : g_base_station_state.aTrackedBaseStations) {
            if (station.base_station.szSerialNumber == szSerialNumber)
                return &station;
        }
        return nullptr;
    }

    bool _ble_worker_run_job(const BleJob_t& job)
    {
        BaseStationInternal_t station;
        {
            std::lock_guard<std::mutex> lock(g_base_station_state.mutexBaseStationList);
            const auto* pStation = find_base_station(job.szSerialNumber);
            if (!pStation)
                return true;
            station = *pStation;
        }
        if (job.type == BleJob_SetChannel)
            return set_base_station_20_channel_state(station, job.data);
        if (station.base_station.eType == BaseStationType_10)
            return set_base_station_10_power_state(station, (EPowerState_t)job.data);
        return set_base_station_20_power_state(station, (EPowerState_t)job.data);
    }

    void _ble_worker_thread_main()
    {
        platform::setThreadName("BluetoothWorkerThread");

#if OS_WINDOWS
        // need COM to be intialised or BLE invocations from this thread wont succeed
        HRESULT hr = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
        bool comInitialized = SUCCEEDED(hr);
#endif

        for (;;) {
            BleJob_t job;
            {
                std::unique_lock<std::mutex> lock(g_ble_worker.mutex);
                g_ble_worker.cv.wait(lock, [] { return !g_ble_worker.queue.empty() || !g_ble_worker.running; });
                if (g_ble_worker.queue.empty())
                    break; // told to stop, and everything was sent

                // the one that's due first. a retry waits a moment, and the other base stations don't wait for it
                const auto next = std::min_element(g_ble_worker.queue.begin(), g_ble_worker.queue.end(), [](const BleJob_t& a, const BleJob_t& b) { return a.notBefore < b.notBefore; });
                if (next->notBefore > std::chrono::steady_clock::now()) {
                    // a new job or being told to stop ends this early, so look again after it
                    const auto due = next->notBefore;
                    g_ble_worker.cv.wait_until(lock, due);
                    continue;
                }
                job = *next;
                g_ble_worker.queue.erase(next);
            }

            if (_ble_worker_run_job(job))
                continue;

            std::lock_guard<std::mutex> lock(g_ble_worker.mutex);
            const bool isReplaced = std::any_of(g_ble_worker.queue.begin(), g_ble_worker.queue.end(), [&](const BleJob_t& other) { return other.type == job.type && other.szSerialNumber == job.szSerialNumber; });
            if (isReplaced)
                continue; // something else was asked for in the meantime
            // don't keep the app open for long when the base stations are turned off on exit
            const size_t maxAttempts = g_ble_worker.running ? k_MAX_OPERATION_ATTEMPTS : k_MAX_OPERATION_ATTEMPTS_ON_EXIT;
            if (++job.attempts >= maxAttempts) {
                LOG_BLUETOOTH_ERROR("Gave up on {} {} for base station {} after {} attempts", job.type == BleJob_SetChannel ? "SET_CHANNEL" : "SET_POWER", job.data, job.szSerialNumber, job.attempts);
                continue;
            }
            job.notBefore = std::chrono::steady_clock::now() + std::chrono::milliseconds(k_RETRY_DELAY_MS);
            g_ble_worker.queue.push_back(job);
        }

#if OS_WINDOWS
        if (comInitialized) {
            CoUninitialize();
        }
#endif
    }

    void ble_worker_start()
    {
        g_ble_worker.running = true;
        g_ble_worker.thread = std::thread(_ble_worker_thread_main);
    }

    void ble_worker_stop()
    {
        {
            std::lock_guard<std::mutex> lock(g_ble_worker.mutex);
            g_ble_worker.running = false;
        }
        g_ble_worker.cv.notify_all();
        if (g_ble_worker.thread.joinable()) {
            g_ble_worker.thread.join();
        }
    }

    void ble_worker_enqueue(BleJob_t job)
    {
        {
            std::lock_guard<std::mutex> lock(g_ble_worker.mutex);
            // only the last thing that was asked for counts
            std::erase_if(g_ble_worker.queue, [&](const BleJob_t& other) { return other.type == job.type && other.szSerialNumber == job.szSerialNumber; });
            g_ble_worker.queue.push_back(std::move(job));
        }
        g_ble_worker.cv.notify_one();
    }

    bool is_base_station_10(char* identifier)
    {
        if (!identifier) {
            return false;
        }
        size_t len = strlen(identifier);
        if (len >= 13) {
            if (strncmp(identifier, "HTC BS ", 7) != 0) {
                return false;
            }
            for (int i = 7; i < 13; ++i) {
                if (!isxdigit(identifier[i])) {
                    return false;
                }
            }
            // @NOTE: given 2.0s may enumerate as LHB-00000000 ; im going to assume 1.0s MAY do the same
            if (strncmp(identifier, "HTC BS 000000", 13) == 0) {
                return false;
            }
            return true;
        }
        return false;
    }

    bool is_base_station_20(char* identifier)
    {
        if (!identifier) {
            return false;
        }
        size_t len = strlen(identifier);
        if (len >= 12) {
            if (strncmp(identifier, "LHB-", 4) != 0) {
                return false;
            }
            for (int i = 4; i < 12; ++i) {
                if (!isxdigit(identifier[i])) {
                    return false;
                }
            }
            // @NOTE: we INTENTIONALLY check if the base station ID is LHB-00000000 ; a Base Station 2.0 may appear under that name during startup and mislead the user!
            if (strncmp(identifier, "LHB-00000000", 12) == 0) {
                return false;
            }
            return true;
        }
        return false;
    }

    // appends or updates an entry in g_base_station_state.aTrackedBaseStations. only call this while holding mutexBaseStationList
    void add_base_station_to_collection(const BaseStationInternal_t& baseStation)
    {

        bool foundStation = false;
        for (size_t i = 0; i < g_base_station_state.aTrackedBaseStations.size() && !foundStation; i++) {
            if (g_base_station_state.aTrackedBaseStations[i].base_station.szSerialNumber == baseStation.base_station.szSerialNumber) {
                // already present, update this and exit
                g_base_station_state.aTrackedBaseStations[i].hBtDevice = baseStation.hBtDevice;
                g_base_station_state.aTrackedBaseStations[i].isOldFirmware = baseStation.isOldFirmware;
                g_base_station_state.aTrackedBaseStations[i].base_station.szSerialNumber = baseStation.base_station.szSerialNumber;
                g_base_station_state.aTrackedBaseStations[i].base_station.szMacAddress = baseStation.base_station.szMacAddress;
                g_base_station_state.aTrackedBaseStations[i].base_station.channel = baseStation.base_station.channel;
                g_base_station_state.aTrackedBaseStations[i].base_station.eType = baseStation.base_station.eType;
                if (baseStation.base_station.eType == EBaseStationType_t::BaseStationType_20 || (baseStation.base_station.powerState != EPowerState_t::PowerState_Unknown) // prevent overwrite for 1.0s
                ) {
                    g_base_station_state.aTrackedBaseStations[i].base_station.powerState = baseStation.base_station.powerState;
                }
                g_base_station_state.aTrackedBaseStations[i].base_station.isConnected = baseStation.base_station.isConnected;
                g_base_station_state.aTrackedBaseStations[i].base_station.isFirmwareCooked = baseStation.base_station.isFirmwareCooked;
                if (baseStation.base_station.firmwareSupportsStandby != EBaseStation20_StandbySupport_t::StandbySupport_Unknown) {
                    g_base_station_state.aTrackedBaseStations[i].base_station.firmwareSupportsStandby = baseStation.base_station.firmwareSupportsStandby;
                }
                foundStation = true;
            }
        }

        if (!foundStation) {
            const auto& found = baseStation.base_station;
            const bool isAwake = found.powerState == PowerState_Awake_TooOldFirmware || found.powerState == PowerState_Awake_From_Sleep || found.powerState == PowerState_Awake_From_Standby;
            if (!isAwake && std::chrono::steady_clock::now() < g_base_station_state.turnOnUntil)
                ble_worker_enqueue({ BleJob_SetPower, found.szSerialNumber, PowerState_Awake_From_Sleep });
            g_base_station_state.aTrackedBaseStations.push_back(baseStation);

            // sort them by serial number so that they appear in the same order in the UI every time
            std::sort(
                g_base_station_state.aTrackedBaseStations.begin(),
                g_base_station_state.aTrackedBaseStations.end(),
                [](const BaseStationInternal_t& a, const BaseStationInternal_t& b) {
                    return a.base_station.szSerialNumber < b.base_station.szSerialNumber;
                });
        }

        // channels are unknown with 1.0 base stations, so this only matters for 2.0s
        bool bCollisionDetected = false;
        uint16_t activeChannelsMask = 0; // bitwise mask; we have 16 channels on 2.0s so only up to 16 unique bits (slots) to use

        // build a bitwise mask of the occupied channels, if one is set more than once
        for (const auto& tracked : g_base_station_state.aTrackedBaseStations) {
            if (tracked.base_station.eType == BaseStationType_20) {
                auto channel = tracked.base_station.channel;
                if (IS_BASE_STATION_20_CHANNEL_VALID(channel)) {
                    uint16_t channelBit = (1U << (channel - 1));
                    if (activeChannelsMask & channelBit) {
                        bCollisionDetected = true;
                        break;
                    }
                    activeChannelsMask |= channelBit;
                }
            }
        }
        g_base_station_state.bStationsChannelCollision = bCollisionDetected;
    }

    void _ble_callbackStart(simpleble_adapter_t adapter, void* userdata)
    {
        platform::setThreadName("BluetoothPollThread");
    }

    void _ble_callbackStop(simpleble_adapter_t adapter, void* userdata) { }

    void _ble_callbackDevUpdate(simpleble_adapter_t adapter, simpleble_peripheral_t peripheral, void* userdata)
    {
        // @NOTE: this runs on bt thread
        const PeripheralHandle handle(peripheral, simpleble_peripheral_release_handle);

        // see if present in list
        char* devDisplayName = simpleble_peripheral_identifier(peripheral); // SN: LHB-XXXXXXXX : HTC BS XXXXXX
        char* devAddr = simpleble_peripheral_address(peripheral); // mac address
        size_t manDataCount = simpleble_peripheral_manufacturer_data_count(peripheral);

        // connection state
        bool isConnected = false;
        bool canConnect = false;
        simpleble_err_t err = simpleble_peripheral_is_connected(peripheral, &isConnected);
        err = simpleble_peripheral_is_connectable(peripheral, &canConnect);

        if (is_base_station_20(devDisplayName)) {
            // update state
            uint8_t baseStationChannel = k_INVALID_BASE_STATION_CHANNEL;
            EPowerState_t baseStationPowerState = PowerState_Unknown;
            bool isOnOldFirmware = false;
            bool isCooked = false;

            for (size_t i = 0; i < manDataCount; i++) {
                simpleble_manufacturer_data_t manufacturerData = { 0 };
                simpleble_err_t err = simpleble_peripheral_manufacturer_data_get(peripheral, i, &manufacturerData);
                if (err == SIMPLEBLE_SUCCESS && manufacturerData.data_length >= sizeof(BaseStation20_InfoState)) {
                    // The data stored is base station state
                    BaseStation20_InfoState* infoState = (BaseStation20_InfoState*)manufacturerData.data;

                    baseStationChannel = infoState->channel;
                    baseStationPowerState = (EPowerState_t)infoState->power_state;

                    std::lock_guard<std::mutex> lock(g_base_station_state.mutexBaseStationList);
                    const BaseStationInternal_t* pBaseStation = find_base_station(devDisplayName);
                    isOnOldFirmware = pBaseStation ? (pBaseStation->isOldFirmware) : (infoState->power_state == PowerState_Awake_TooOldFirmware);
                    isCooked = infoState->is_faulty == 1; // if one the base station is fucked

#if defined(BLUETOOTH_LOGGING_VERBOSE)
                    std::string szVerboseBaseStationState = fmt::format("MN: Got {} bytes for {} ({}) :: {:02X}",
                        manufacturerData.data_length,
                        devDisplayName,
                        manufacturerData.manufacturer_id,
                        fmt::join(manufacturerData.data, manufacturerData.data + manufacturerData.data_length, " "));

                    LOG_BLUETOOTH_INFO("{}", szVerboseBaseStationState);
#endif // BLUETOOTH_LOGGING_VERBOSE

                    // push to collection
                    add_base_station_to_collection({
                        .base_station = {
                            .szSerialNumber = devDisplayName,
                            .szMacAddress = devAddr,

                            .channel = baseStationChannel,
                            .eType = EBaseStationType_t::BaseStationType_20,
                            .powerState = baseStationPowerState,

                            .isConnected = isConnected,
                            .isFirmwareCooked = isCooked,
                        },

                        .hBtDevice = handle,
                        .isOldFirmware = isOnOldFirmware,
                    });
                }
            }
        }

        if (is_base_station_10(devDisplayName)) {
            // 1.0s do not leak state so we can't know what they're doing ; keep track of them and nothing else :/
            // push to collection
            std::lock_guard<std::mutex> lock(g_base_station_state.mutexBaseStationList);
            add_base_station_to_collection({
                .base_station = {
                    .szSerialNumber = devDisplayName,
                    .szMacAddress = devAddr,

                    .channel = k_INVALID_BASE_STATION_CHANNEL,
                    .eType = EBaseStationType_t::BaseStationType_10,
                    .powerState = PowerState_Unknown,

                    .isConnected = isConnected,
                },
                .hBtDevice = handle,
                .isOldFirmware = false,
            });
        }

        simpleble_free(devDisplayName);
        simpleble_free(devAddr);
    }

    bool set_base_station_10_power_state(const BaseStationInternal_t& station, EPowerState_t target_state)
    {
        simpleble_peripheral_t hBtDevice = station.hBtDevice.get();
        const std::string& szSerialNumber = station.base_station.szSerialNumber;
        LOG_BLUETOOTH_INFO("Attempting to execute SET_POWER {} on Base Station 1.0 {}...", (uint8_t)target_state, szSerialNumber);

        bool success = false;
        bool bConnected = false;
        if (simpleble_peripheral_is_connected(hBtDevice, &bConnected) == SIMPLEBLE_FAILURE) {
            return false;
        }
        if (bConnected || simpleble_peripheral_connect(hBtDevice) == SIMPLEBLE_SUCCESS) {
            Lighthouse10Command_t lh10Cmd = LH10Cmd_PowerOn;
            uint16_t dwTimeout = 0;
            switch (target_state) {
            case PowerState_Awake_TooOldFirmware:
            case PowerState_Awake_From_Sleep:
            case PowerState_Awake_From_Standby:
                lh10Cmd = LH10Cmd_PowerOn;
                dwTimeout = 0;
                break;
            case PowerState_Standby:
            case PowerState_Sleep:
                lh10Cmd = LH10Cmd_Standby;
                dwTimeout = 4;
                break;
            }
            Lighthouse10_PowerPacket_t lighthouse_10_packet = {
                .magic = k_LIGHTHOUSE_10_PING_MAGIC,
                .command = lh10Cmd,
                .timeout = make_be16(dwTimeout),
                .id = k_LIGHTHOUSE_10_GENERIC_ID,
            };

            if (simpleble_peripheral_write_request(hBtDevice, BASE_STATION_1_POWER_SERVICE_UUID, BASE_STATION_1_POWER_CHARACTERISTIC_UUID, (const uint8_t*)&lighthouse_10_packet, sizeof(lighthouse_10_packet)) != SIMPLEBLE_SUCCESS) {
                LOG_BLUETOOTH_WARN("Failed to set {} power state, got BLE failure", szSerialNumber);
            } else {
                success = true;
            }

            simpleble_peripheral_disconnect(hBtDevice);
        }

        if (success) {
            std::lock_guard<std::mutex> lock(g_base_station_state.mutexBaseStationList);
            if (auto* pStation = find_base_station(szSerialNumber))
                pStation->base_station.powerState = target_state;
        }

        return success;
    }

    bool set_base_station_20_channel_state(const BaseStationInternal_t& station, uint8_t target_channel)
    {
        simpleble_peripheral_t hBtDevice = station.hBtDevice.get();
        bool bIsOldFirmware = station.isOldFirmware;
        const std::string& szSerialNumber = station.base_station.szSerialNumber;
        LOG_BLUETOOTH_INFO("Attempting to execute SET_CHANNEL {} on Base Station 2.0 {}...", (uint8_t)target_channel, szSerialNumber);

        bool success = false;
        bool bConnected = false;
        if (simpleble_peripheral_is_connected(hBtDevice, &bConnected) == SIMPLEBLE_FAILURE) {
            return false;
        }
        if (bConnected || simpleble_peripheral_connect(hBtDevice) == SIMPLEBLE_SUCCESS) {
            simpleble_err_t err = SIMPLEBLE_SUCCESS;
            size_t serviceCount = simpleble_peripheral_services_count(hBtDevice);
            std::vector<simpleble_service_t> bufServices(serviceCount);
            for (size_t i = 0; i < serviceCount; i++) {
                err = simpleble_peripheral_services_get(hBtDevice, i, &bufServices[i]);
            }

            // query power characteristic props while we're connected to know which firmware version the base station is on
            bool foundPowerCharacteristic = false;
            for (size_t i = 0; i < serviceCount && !foundPowerCharacteristic; i++) {
                if (strncmp(bufServices[i].uuid.value, BASE_STATION_2_SERVICE_UUID.value, SIMPLEBLE_UUID_STR_LEN) == 0) {
                    // found base station 2.0 service
                    for (size_t j = 0; j < bufServices[i].characteristic_count; j++) {
                        if (strncmp(bufServices[i].characteristics[j].uuid.value, BASE_STATION_2_POWER_CHARACTERISTIC_UUID.value, SIMPLEBLE_UUID_STR_LEN) == 0) {
                            // found base station 2.0 power characteristic
#if defined(BLUETOOTH_LOGGING_VERBOSE)
                            LOG_BLUETOOTH_INFO("PWR CHR: read: {}, writeReq {}, writeCmd: {}, notify: {}, indicate: {}",
                                bufServices[i].characteristics[j].can_read,
                                bufServices[i].characteristics[j].can_write_request,
                                bufServices[i].characteristics[j].can_write_command,
                                bufServices[i].characteristics[j].can_notify,
                                bufServices[i].characteristics[j].can_indicate);
#endif // BLUETOOTH_LOGGING_VERBOSE

                            bIsOldFirmware = !bufServices[i].characteristics[j].can_read;

                            foundPowerCharacteristic = true;
                            break;
                        }
                    }
                }
            }

            uint8_t writeData[] = { target_channel };
            size_t writeDataSize = sizeof(writeData) / sizeof(writeData[0]);
            err = simpleble_peripheral_write_request(hBtDevice, BASE_STATION_2_SERVICE_UUID, BASE_STATION_2_MODE_CHARACTERISTIC_UUID, writeData, writeDataSize);
            if (err == SIMPLEBLE_SUCCESS) {
                success = true;
            }

            err = simpleble_peripheral_disconnect(hBtDevice);
            if (err != SIMPLEBLE_SUCCESS) {
                LOG_BLUETOOTH_WARN("Failed to disconnect from base station {}...", szSerialNumber);
            } else {
                LOG_BLUETOOTH_INFO("Set base station {} to channel {}!", szSerialNumber, target_channel);
            }
        }

        if (success) {
            std::lock_guard<std::mutex> lock(g_base_station_state.mutexBaseStationList);
            if (auto* pStation = find_base_station(szSerialNumber)) {
                auto& final_station = *pStation;
                final_station.base_station.channel = target_channel;
                final_station.base_station.firmwareSupportsStandby = bIsOldFirmware ? EBaseStation20_StandbySupport_t::StandbySupport_Unavailable : EBaseStation20_StandbySupport_t::StandbySupport_Supported;
                final_station.isOldFirmware = bIsOldFirmware;
            }
        }

        return success;
    }

    bool set_base_station_20_power_state(const BaseStationInternal_t& station, EPowerState_t target_state)
    {
        simpleble_peripheral_t hBtDevice = station.hBtDevice.get();
        bool bIsOldFirmware = station.isOldFirmware;
        const std::string& szSerialNumber = station.base_station.szSerialNumber;
        LOG_BLUETOOTH_INFO("Attempting to execute SET_POWER {} on Base Station 2.0 {}...", (uint8_t)target_state, szSerialNumber);

        bool success = false;
        bool bConnected = false;
        if (simpleble_peripheral_is_connected(hBtDevice, &bConnected) == SIMPLEBLE_FAILURE) {
            return false;
        }
        if (bConnected || simpleble_peripheral_connect(hBtDevice) == SIMPLEBLE_SUCCESS) {

            simpleble_err_t err = SIMPLEBLE_SUCCESS;

            uint8_t writeData[] = { target_state };
            size_t writeDataSize = sizeof(writeData) / sizeof(writeData[0]);

            simpleble_characteristic_t powerChar;

            size_t serviceCount = simpleble_peripheral_services_count(hBtDevice);
            std::vector<simpleble_service_t> bufServices(serviceCount);
            for (size_t i = 0; i < serviceCount; i++) {
                err = simpleble_peripheral_services_get(hBtDevice, i, &bufServices[i]);
            }

            bool foundPowerCharacteristic = false;
            for (size_t i = 0; i < serviceCount && !foundPowerCharacteristic; i++) {
                if (strncmp(bufServices[i].uuid.value, BASE_STATION_2_SERVICE_UUID.value, SIMPLEBLE_UUID_STR_LEN) == 0) {
                    // found base station 2.0 service
                    for (size_t j = 0; j < bufServices[i].characteristic_count; j++) {
                        if (strncmp(bufServices[i].characteristics[j].uuid.value, BASE_STATION_2_POWER_CHARACTERISTIC_UUID.value, SIMPLEBLE_UUID_STR_LEN) == 0) {
                            // found base station 2.0 power characteristic
#if defined(BLUETOOTH_LOGGING_VERBOSE)
                            LOG_BLUETOOTH_INFO("PWR CHR: read: {}, writeReq {}, writeCmd: {}, notify: {}, indicate: {}",
                                bufServices[i].characteristics[j].can_read,
                                bufServices[i].characteristics[j].can_write_request,
                                bufServices[i].characteristics[j].can_write_command,
                                bufServices[i].characteristics[j].can_notify,
                                bufServices[i].characteristics[j].can_indicate);
#endif // BLUETOOTH_LOGGING_VERBOSE

                            bIsOldFirmware = !bufServices[i].characteristics[j].can_read;

                            powerChar = bufServices[i].characteristics[j];
                            foundPowerCharacteristic = true;
                            break;
                        }
                    }
                }
            }

            bool isValidCommand = true;

            // 2.0s have 2 firmwares which are relavant, old and new firmware
            //
            // new firmware commands and data:
            // Awake:
            //   0x01
            // Standby:
            //   0x02
            // Sleep:
            //   0x01 ; followed by a separate packet with 0x00
            //
            // old firmware commands and data:
            // Awake:
            //   0x09
            // Standby:
            //   0x02
            // Sleep:
            //   0x00 ; followed by a separate packet with 0x00

            // We can query services and depending on the characteristics
            // props of BASE_STATION_2_POWER_CHARACTERISTIC_UUID
            // we can tell if we're on new or old FW
            if (!bIsOldFirmware) {
                switch (target_state) {
                case PowerState_Awake_TooOldFirmware:
                case PowerState_Awake_From_Standby:
                case PowerState_Awake_From_Sleep:
                    writeData[0] = 0x01;
                    break;
                case PowerState_Standby: // unavailable on old firmware
                    writeData[0] = 0x02;
                    break;
                case PowerState_Sleep:
                    writeData[0] = 0x01;
                    break;
                default:
                    isValidCommand = false;
                    LOG_BLUETOOTH_WARN("Got invalid command {:02X} for base station {}, ignoring...", (uint8_t)target_state, szSerialNumber);
                    break;
                }
            } else {
                switch (target_state) {
                case PowerState_Standby: // remap to sleep on old firmware 2.0s
                    writeData[0] = PowerState_Sleep;
                    break;
                }
            }

            if (isValidCommand) {
                err = simpleble_peripheral_write_request(hBtDevice, BASE_STATION_2_SERVICE_UUID, BASE_STATION_2_POWER_CHARACTERISTIC_UUID, writeData, writeDataSize);
                if (err == SIMPLEBLE_SUCCESS) {
                    success = true;
                }

                if (target_state == PowerState_Sleep) {
                    // Sleep cmd requires to send 0x01 followed by 0x00
                    writeData[0] = 0x00;
                    err = simpleble_peripheral_write_request(hBtDevice, BASE_STATION_2_SERVICE_UUID, BASE_STATION_2_POWER_CHARACTERISTIC_UUID, writeData, writeDataSize);
                    if (err == SIMPLEBLE_SUCCESS) {
                        success = true;
                    } else {
                        success = false;
                    }
                }
            }

            err = simpleble_peripheral_disconnect(hBtDevice);
            if (err != SIMPLEBLE_SUCCESS) {
                LOG_BLUETOOTH_WARN("Failed to disconnect from base station {}...", szSerialNumber);
            } else {
                const char* szPowerState = "Active";
                switch (target_state) {
                case spacecal::bluetooth::PowerState_Sleep:
                    szPowerState = "Sleep";
                    break;
                case spacecal::bluetooth::PowerState_Standby:
                    szPowerState = "Standby";
                    break;
                case spacecal::bluetooth::PowerState_Awake_TooOldFirmware:
                case spacecal::bluetooth::PowerState_Awake_From_Sleep:
                case spacecal::bluetooth::PowerState_Awake_From_Standby:
                    szPowerState = "Awake";
                    break;
                case spacecal::bluetooth::PowerState_Unknown:
                default:
                    szPowerState = "Unknown";
                    break;
                }
                LOG_BLUETOOTH_INFO("Set base station {} to power state {}!", szSerialNumber, szPowerState);
            }
        }

        if (success) {
            std::lock_guard<std::mutex> lock(g_base_station_state.mutexBaseStationList);
            if (auto* pStation = find_base_station(szSerialNumber)) {
                auto& final_station = *pStation;
                final_station.base_station.powerState = target_state;
                final_station.base_station.firmwareSupportsStandby = bIsOldFirmware ? EBaseStation20_StandbySupport_t::StandbySupport_Unavailable : EBaseStation20_StandbySupport_t::StandbySupport_Supported;
                final_station.isOldFirmware = bIsOldFirmware;
            }
        }

        return success;
    }

    bool is_bluetooth_available()
    {
        return simpleble_adapter_is_bluetooth_enabled();
    }

    // (re)starts scanning on every adapter. only call this from the scan thread
    bool _start_scanning()
    {
        auto& aAdapters = g_base_station_state.aAdapters;

        if (aAdapters.empty()) {
            size_t dwAdapterCount = simpleble_adapter_get_count();
            for (size_t i = 0; i < dwAdapterCount; i++) {
                simpleble_adapter_t adapter = simpleble_adapter_get_handle(i);
                if (adapter) {
                    aAdapters.push_back(adapter);
                }
            }
            LOG_BLUETOOTH_INFO("Found {} Bluetooth adapter(s)", aAdapters.size());
        }

        bool bSuccess = true;
        for (simpleble_adapter_t adapter : aAdapters) {
            bool bActive = false;
            if (simpleble_adapter_scan_is_active(adapter, &bActive) == SIMPLEBLE_SUCCESS && bActive) {
                simpleble_adapter_scan_stop(adapter);
            }

            bSuccess = bSuccess && (simpleble_adapter_set_callback_on_scan_start(adapter, _ble_callbackStart, (void*)&g_base_station_state) == SIMPLEBLE_SUCCESS);
            bSuccess = bSuccess && (simpleble_adapter_set_callback_on_scan_stop(adapter, _ble_callbackStop, (void*)&g_base_station_state) == SIMPLEBLE_SUCCESS);
            bSuccess = bSuccess && (simpleble_adapter_set_callback_on_scan_found(adapter, _ble_callbackDevUpdate, (void*)&g_base_station_state) == SIMPLEBLE_SUCCESS);
            bSuccess = bSuccess && (simpleble_adapter_set_callback_on_scan_updated(adapter, _ble_callbackDevUpdate, (void*)&g_base_station_state) == SIMPLEBLE_SUCCESS);
            bSuccess = bSuccess && (simpleble_adapter_scan_start(adapter) == SIMPLEBLE_SUCCESS);
        }

        if (!bSuccess) {
            LOG_BLUETOOTH_WARN("Failed to start scanning for base stations, Check Again looks for Bluetooth adapters again");
            // the adapter may have been unplugged, so get new handles next time. the old ones are leaked on purpose:
            // simpleble doesn't unregister its radio event when an adapter is destroyed
            aAdapters.clear();
        }
        return bSuccess;
    }

    void _scan_init_thread_main()
    {
        platform::setThreadName("BluetoothScanInitThread");

#if OS_WINDOWS
        // need COM to be initialised or BLE invocations from this thread wont succeed
        HRESULT hr = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
        bool comInitialized = SUCCEEDED(hr);
#endif

        ble_worker_start();

        // scans once like this, and again only when asked to. Bluetooth may have been off or unplugged the first time, and
        // Windows ends the scan when it's turned off
        _start_scanning();
        while (g_base_station_state.bScanThreadRunning) {
            {
                std::unique_lock<std::mutex> lock(g_base_station_state.mutexScanThread);
                g_base_station_state.cvScanThread.wait(lock, [] {
                    return !g_base_station_state.bScanThreadRunning || g_base_station_state.bRescanRequested;
                });
            }
            if (!g_base_station_state.bScanThreadRunning) {
                break;
            }
            g_base_station_state.bRescanRequested = false;

            if (!is_bluetooth_available()) {
                LOG_BLUETOOTH_INFO("Bluetooth is off or missing, can't look for base stations");
            } else if (!_start_scanning()) {
                _start_scanning(); // the old adapter was gone, this one uses new handles
            }
        }

        for (simpleble_adapter_t adapter : g_base_station_state.aAdapters) {
            simpleble_adapter_scan_stop(adapter);
        }

#if OS_WINDOWS
        if (comInitialized) {
            CoUninitialize();
        }
#endif
    }

    bool init_base_station_management()
    {
        g_base_station_state.bScanThreadRunning = true;
        g_base_station_state.scannerThread = std::thread(_scan_init_thread_main);
        return true;
    }

    void request_base_station_rescan()
    {
        {
            std::lock_guard<std::mutex> lock(g_base_station_state.mutexScanThread);
            g_base_station_state.bRescanRequested = true;
        }
        g_base_station_state.cvScanThread.notify_all();
    }

    bool shutdown_base_station_management()
    {
        bool bSuccess = true;

        {
            std::lock_guard<std::mutex> lock(g_base_station_state.mutexScanThread);
            g_base_station_state.bScanThreadRunning = false;
        }
        g_base_station_state.cvScanThread.notify_all();

        if (g_base_station_state.scannerThread.joinable()) {
            g_base_station_state.scannerThread.join();
        }

        ble_worker_stop();

        std::lock_guard<std::mutex> lock(g_base_station_state.mutexBaseStationList);
        if (g_base_station_state.aTrackedBaseStations.size() > 0) {
            for (size_t i = 0; i < g_base_station_state.aTrackedBaseStations.size(); i++) {
                if (g_base_station_state.aTrackedBaseStations[i].base_station.isConnected) {
                    LOG_BLUETOOTH_INFO("Disconnecting from base station {}", g_base_station_state.aTrackedBaseStations[i].base_station.szSerialNumber);
                    bSuccess = bSuccess && (simpleble_peripheral_disconnect(g_base_station_state.aTrackedBaseStations[i].hBtDevice.get()) == simpleble_err_t::SIMPLEBLE_SUCCESS);
                }
            }
        }

        return bSuccess;
    }

    size_t get_base_station_count()
    {
        std::lock_guard<std::mutex> lock(g_base_station_state.mutexBaseStationList);
        return g_base_station_state.aTrackedBaseStations.size();
    }

    BaseStation_t get_base_station(size_t index)
    {
        BaseStation_t station = {};
        std::lock_guard<std::mutex> lock(g_base_station_state.mutexBaseStationList);
        if (g_base_station_state.aTrackedBaseStations.size() > 0 && index < g_base_station_state.aTrackedBaseStations.size()) {
            return g_base_station_state.aTrackedBaseStations[index].base_station;
        }
        return station;
    }

    bool set_base_station_channel(size_t index, uint8_t channel)
    {
        const BaseStation_t station = get_base_station(index);
        if (station.eType == BaseStationType_10) {
            LOG_BLUETOOTH_WARN("Attempted to assign channel {0} on Base Station 1.0 {1}, but the operation is unsupported as it's a 1.0 Base Station! Ignoring...", channel, station.szSerialNumber);
        } else if (station.eType == BaseStationType_20) {
            ble_worker_enqueue({ BleJob_SetChannel, station.szSerialNumber, channel });
        }
        return true;
    }

    bool set_base_station_power_state(size_t index, EPowerState_t state)
    {
        const BaseStation_t station = get_base_station(index);
        if (station.eType != BaseStationType_Unknown) {
            ble_worker_enqueue({ BleJob_SetPower, station.szSerialNumber, (uint8_t)state });
        }
        return true;
    }

    bool set_all_base_station_power_state(EPowerState_t state)
    {
        const size_t dwBaseStationCount = get_base_station_count();
        for (size_t i = 0; i < dwBaseStationCount; i++) {
            set_base_station_power_state(i, state);
        }
        return dwBaseStationCount > 0;
    }

    void turn_on_base_stations_once_found()
    {
        {
            std::lock_guard<std::mutex> lock(g_base_station_state.mutexBaseStationList);
            g_base_station_state.turnOnUntil = std::chrono::steady_clock::now() + k_STARTUP_TURN_ON_TIME;
        }
        set_all_base_station_power_state(PowerState_Awake_From_Sleep);
    }

    void auto_assign_base_station_channels()
    {
        if (!do_base_station_channels_collide())
            return;

        // we can only assign channels to 2.0s, so ignore all 1.0s
        std::vector<BaseStation_t> stations;
        {
            std::lock_guard<std::mutex> lock(g_base_station_state.mutexBaseStationList);
            for (const auto& station : g_base_station_state.aTrackedBaseStations) {
                if (station.base_station.eType == BaseStationType_20)
                    stations.push_back(station.base_station);
            }
        }

        // we shouldn't touch the channel if there's only a single 2.0 or no 2.0s
        if (stations.size() < 2)
            return;

        // distribute channels across channels 1 through 16
        const double step = 15.0 / (double)(stations.size() - 1);
        for (size_t i = 0; i < stations.size(); i++) {
            const int ideal_channel = std::clamp((int)std::round(1.0 + (double)i * step), 1, 16);
            if (stations[i].channel != ideal_channel)
                ble_worker_enqueue({ BleJob_SetChannel, stations[i].szSerialNumber, (uint8_t)ideal_channel });
        }
    }

    bool do_base_station_channels_collide()
    {
        return g_base_station_state.bStationsChannelCollision;
    }
} // bluetooth
} // spacecal
