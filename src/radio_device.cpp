#include "radio_device.h"

#include <windows.h>
// after windows.h
#include <cfgmgr32.h>
#include <hidsdi.h>
#include <initguid.h>

#include <mutex>
#include <share.h>
#include <thread>
#include <vector>

#include "log.h"

namespace {
std::mutex s_mutex;
RadioState s_state;

struct Device {
    HANDLE file = INVALID_HANDLE_VALUE;
    PHIDP_PREPARSED_DATA data = nullptr;
    HIDP_CAPS caps{};
    HIDP_VALUE_CAPS axes[RadioState::kAxes]{};
    RadioState state;
    int worth = 0; // the best one is used

    Device() = default;
    Device(const Device&) = delete;
    Device& operator=(const Device&) = delete;
    ~Device() { close(); }
    void close() {
        if (data) HidD_FreePreparsedData(data);
        if (file != INVALID_HANDLE_VALUE) CloseHandle(file);
        data = nullptr;
        file = INVALID_HANDLE_VALUE;
        worth = 0;
        state = {};
    }

    bool open(const wchar_t* path) {
        close();
        file = CreateFileW(path, GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr, OPEN_EXISTING, FILE_FLAG_OVERLAPPED, nullptr);
        if (file == INVALID_HANDLE_VALUE) { // keyboards and mice can't be opened
            return false;
        }
        HIDD_ATTRIBUTES id{ sizeof id };
        if (!HidD_GetPreparsedData(file, &data) || HidP_GetCaps(data, &caps) != HIDP_STATUS_SUCCESS || !HidD_GetAttributes(file, &id)
            || caps.UsagePage != HID_USAGE_PAGE_GENERIC || caps.InputReportByteLength == 0
            || (caps.Usage != HID_USAGE_GENERIC_JOYSTICK && caps.Usage != HID_USAGE_GENERIC_GAMEPAD && caps.Usage != HID_USAGE_GENERIC_MULTI_AXIS_CONTROLLER)
            || gamePad(id.VendorID) || wcsstr(path, L"IG_") || wcsstr(path, L"ig_")) {
            close();
            return false;
        }
        state.vendor = id.VendorID;
        state.product = id.ProductID;
        wchar_t name[127] = L"";
        if (HidD_GetProductString(file, name, sizeof name)) state.name = name;
        if (state.name.empty()) state.name = L"USB radio";

        USHORT count = caps.NumberInputValueCaps;
        std::vector<HIDP_VALUE_CAPS> values(count);
        if (count == 0 || HidP_GetValueCaps(HidP_Input, values.data(), &count, data) != HIDP_STATUS_SUCCESS) {
            close();
            return false;
        }
        for (USHORT i = 0; i < count; ++i) {
            if (values[i].UsagePage != HID_USAGE_PAGE_GENERIC) continue;
            const USHORT first = values[i].IsRange ? values[i].Range.UsageMin : values[i].NotRange.Usage;
            const USHORT last = values[i].IsRange ? values[i].Range.UsageMax : first;
            for (int k = 0; k < RadioState::kAxes; ++k) {
                const int usage = HID_USAGE_GENERIC_X + k;
                if (usage >= first && usage <= last && !(state.present >> k & 1)) {
                    axes[k] = values[i];
                    state.present |= 1u << k;
                }
            }
        }
        const bool known = knownRadio(state.vendor, state.product, state.name);
        const bool saved = GetFileAttributesW(radioFile(state).c_str()) != INVALID_FILE_ATTRIBUTES;
        worth = saved ? 3 : known ? 2 : 1;
        return true;
    }

    void report(char* bytes, ULONG size) {
        for (int k = 0; k < RadioState::kAxes; ++k) {
            ULONG raw = 0;
            if ((state.present >> k & 1)
                && HidP_GetUsageValue(HidP_Input, HID_USAGE_PAGE_GENERIC, 0, static_cast<USAGE>(HID_USAGE_GENERIC_X + k), &raw, data, bytes, size) == HIDP_STATUS_SUCCESS) {
                state.axes[k] = radioAxis(state.vendor, raw, axes[k].BitSize, axes[k].LogicalMin, axes[k].LogicalMax);
            }
        }
        USAGE pressed[128];
        ULONG count = static_cast<ULONG>(std::size(pressed));
        if (HidP_GetUsages(HidP_Input, HID_USAGE_PAGE_BUTTON, 0, pressed, &count, data, bytes, size) == HIDP_STATUS_SUCCESS) {
            state.buttons = 0;
            for (ULONG i = 0; i < count; ++i) {
                if (pressed[i] >= 1 && pressed[i] <= 32) state.buttons |= 1u << (pressed[i] - 1);
            }
        }
        state.connected = true;
    }
};

std::vector<wchar_t> hidPaths() {
    GUID hid;
    HidD_GetHidGuid(&hid);
    ULONG size = 0;
    if (CM_Get_Device_Interface_List_SizeW(&size, &hid, nullptr, CM_GET_DEVICE_INTERFACE_LIST_PRESENT) != CR_SUCCESS || size == 0) {
        return { 0 };
    }
    std::vector<wchar_t> list(size + 1);
    if (CM_Get_Device_Interface_ListW(&hid, nullptr, list.data(), size, CM_GET_DEVICE_INTERFACE_LIST_PRESENT) != CR_SUCCESS) {
        return { 0 };
    }
    return list;
}

void publish(const RadioState& state) {
    std::scoped_lock lock(s_mutex);
    s_state = state;
}

// Reads until it is unplugged, or until something else is plugged in and this one isn't a sure radio.
void readDevice(Device& device, const std::vector<wchar_t>& paths) {
    const HANDLE event = CreateEventW(nullptr, TRUE, FALSE, nullptr);
    std::vector<char> bytes(device.caps.InputReportByteLength);
    for (;;) {
        OVERLAPPED read{};
        read.hEvent = event;
        ResetEvent(event);
        if (!ReadFile(device.file, bytes.data(), static_cast<DWORD>(bytes.size()), nullptr, &read) && GetLastError() != ERROR_IO_PENDING) {
            break;
        }
        bool replaced = false;
        while (WaitForSingleObject(event, 3000) == WAIT_TIMEOUT) { // some only talk when something moves
            if (device.worth < 2 && hidPaths() != paths) {
                replaced = true;
                CancelIoEx(device.file, &read);
                break;
            }
        }
        DWORD size = 0;
        if (!GetOverlappedResult(device.file, &read, &size, TRUE) || replaced) {
            break;
        }
        device.report(bytes.data(), size);
        publish(device.state);
    }
    CloseHandle(event);
}

void run() {
    std::vector<wchar_t> seen;
    for (;;) {
        const std::vector<wchar_t> paths = hidPaths();
        if (paths != seen) {
            Device best;
            std::wstring bestPath;
            for (const wchar_t* path = paths.data(); *path; path += wcslen(path) + 1) {
                Device device;
                if (device.open(path) && device.worth > best.worth) {
                    best.worth = device.worth;
                    bestPath = path;
                }
            }
            seen = paths;
            if (!bestPath.empty() && best.open(bestPath.c_str())) {
                logLine("Radio \"%ls\" (%04x:%04x), axes %02x, first from %ld to %ld on %u bits", best.state.name.c_str(), best.state.vendor,
                    best.state.product, best.state.present, best.axes[0].LogicalMin, best.axes[0].LogicalMax, best.axes[0].BitSize);
                readDevice(best, paths);
                publish({});
                logLine("Radio gone");
                seen.clear();
            }
        }
        Sleep(2000);
    }
}

// For automatic tests: with BOTWFPV_TEST_RADIO set, the radio comes from that text file.
bool testRadio(RadioState& out) {
    static const std::wstring path = [] {
        wchar_t value[1024] = {};
        return std::wstring(value, GetEnvironmentVariableW(L"BOTWFPV_TEST_RADIO", value, 1024));
    }();
    if (path.empty()) {
        return false;
    }
    static RadioState last;
    if (std::FILE* file = _wfsopen(path.c_str(), L"r", _SH_DENYNO)) {
        unsigned vendor, product, buttons;
        float a[RadioState::kAxes];
        if (fscanf_s(file, "%x %x %x %f %f %f %f %f %f %f %f", &vendor, &product, &buttons, &a[0], &a[1], &a[2], &a[3], &a[4], &a[5], &a[6], &a[7]) == 11) {
            last.connected = vendor != 0;
            last.vendor = static_cast<uint16_t>(vendor);
            last.product = static_cast<uint16_t>(product);
            last.name = L"DJI Virtual Joystick";
            last.present = 0x1F;
            last.buttons = buttons;
            std::copy(a, a + RadioState::kAxes, last.axes);
        }
        std::fclose(file);
    }
    out = last;
    return true;
}
}

void startRadio() {
    std::thread(run).detach();
}

RadioState readRadio() {
    RadioState state;
    if (testRadio(state)) {
        return state;
    }
    std::scoped_lock lock(s_mutex);
    return s_state;
}

std::wstring radioFile(const RadioState& s) {
    wchar_t name[40];
    swprintf_s(name, L"Radio-%04x-%04x.ini", s.vendor, s.product);
    return besideDll(name);
}
