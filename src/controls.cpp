#include "controls.h"

#include <windows.h>

#include <algorithm>
#include <bit>
#include <iterator>

namespace {
struct Name { int code; const wchar_t *full, *small; };
constexpr Name kButtons[] = { { 0x10, L"A", L"A" }, { 0x40, L"B", L"B" }, { 0x8, L"X", L"X" }, { 0x20, L"Y", L"Y" }, { 0x2000, L"L", L"L" }, { 0x200, L"R", L"R" },
    { 0x80, L"ZL", L"ZL" }, { 0x4, L"ZR", L"ZR" }, { 0x1000, L"-", L"-" }, { 0x1, L"D-pad up", L"UP" }, { 0x4000, L"D-pad down", L"DOWN" },
    { 0x2, L"D-pad left", L"LEFT" }, { 0x8000, L"D-pad right", L"RIGHT" }, { 0x20000, L"Left stick press", L"LS" }, { 0x10000, L"Right stick press", L"RS" } };
constexpr Name kKeyNames[] = { { VK_SPACE, L"Space", L"SPACE" }, { VK_RETURN, L"Enter", L"ENTER" }, { VK_TAB, L"Tab", L"TAB" }, { VK_SHIFT, L"Shift", L"SHIFT" },
    { VK_CONTROL, L"Ctrl", L"CTRL" }, { VK_PRIOR, L"Page up", L"PG UP" }, { VK_NEXT, L"Page down", L"PG DN" }, { VK_END, L"End", L"END" }, { VK_HOME, L"Home", L"HOME" },
    { VK_LEFT, L"Left arrow", L"\u2190" }, { VK_UP, L"Up arrow", L"\u2191" }, { VK_RIGHT, L"Right arrow", L"\u2192" }, { VK_DOWN, L"Down arrow", L"\u2193" },
    { VK_INSERT, L"Insert", L"INS" }, { VK_DELETE, L"Delete", L"DEL" }, { VK_PAUSE, L"Pause", L"PAUSE" }, { VK_MULTIPLY, L"Numpad *", L"N *" }, { VK_ADD, L"Numpad +", L"N +" },
    { VK_SUBTRACT, L"Numpad -", L"N -" }, { VK_DECIMAL, L"Numpad .", L"N ." }, { VK_DIVIDE, L"Numpad /", L"N /" } };

int keyAt(UINT scanCode) { return static_cast<int>(MapVirtualKeyW(scanCode, MAPVK_VSC_TO_VK)); }

template <class T>
bool give(T* all, int count, int index, T value) {
    if (index < 0 || index >= count) return false;
    T* const other = std::find(all, all + count, value);
    if (other == all + RadioMap::Launch && all[index] == 0) return false; // the launch would have nothing left
    if (other != all + count) *other = all[index];
    all[index] = value;
    return true;
}
}

Controls::Controls()
    : pad{ 0x1000, 0x10, 0x8, 0x20, 0x2000, 0x200, 0x1, 0x4000, 0x8000, 0x4, 0x2, 0x80, 0x10000, 0x20000, 0x40 }
    , key{ VK_F7, 'M', 'R', 'V', keyAt(0x02), keyAt(0x03), VK_PRIOR, VK_NEXT, VK_F9, VK_SPACE, 'T', 'C', 'G', keyAt(0x12), 'N',
        keyAt(0x11), keyAt(0x1F), keyAt(0x1E), keyAt(0x20), VK_UP, VK_DOWN, VK_LEFT, VK_RIGHT } {}

bool padButtonAllowed(uint32_t button) {
    return std::any_of(std::begin(kButtons), std::end(kButtons), [&](const Name& n) { return n.code == static_cast<int>(button); });
}

// Not the mouse, nor what the menu, Cemu and Windows need: F6, F8, F11, F12, Esc, Backspace, Alt...
bool keyAllowed(int vk) {
    return (vk >= '0' && vk <= '9') || (vk >= 'A' && vk <= 'Z') || (vk >= VK_NUMPAD0 && vk <= VK_NUMPAD9)
        || (vk >= VK_F1 && vk <= VK_F10 && vk != VK_F6 && vk != VK_F8) || (vk >= VK_OEM_1 && vk <= VK_OEM_3) || (vk >= VK_OEM_4 && vk <= VK_OEM_8) || vk == VK_OEM_102
        || std::any_of(std::begin(kKeyNames), std::end(kKeyNames), [&](const Name& n) { return n.code == vk; });
}

bool Controls::setPad(int action, uint32_t button) { return padButtonAllowed(button) && give(pad, kActions, action, button); }
bool Controls::setKey(int index, int vk) { return keyAllowed(vk) && give(key, kKeys, index, vk); }
bool Controls::clearPad(int action) {
    if (action <= RadioMap::Launch || action >= kActions) return false;
    pad[action] = 0;
    return true;
}
bool Controls::clearKey(int index) {
    if (index <= RadioMap::Launch || index >= kKeys) return false;
    key[index] = 0;
    return true;
}

const wchar_t* padButtonName(uint32_t button, bool small) {
    for (const Name& n : kButtons) {
        if (n.code == static_cast<int>(button)) return small ? n.small : n.full;
    }
    return L"";
}

std::wstring keyName(int vk, bool small) {
    if (vk == 0) return {};
    for (const Name& n : kKeyNames) {
        if (n.code == vk) return small ? n.small : n.full;
    }
    if ((vk >= '0' && vk <= '9') || (vk >= 'A' && vk <= 'Z')) return std::wstring(1, static_cast<wchar_t>(vk));
    if (vk >= VK_F1 && vk <= VK_F24) return L"F" + std::to_wstring(vk - VK_F1 + 1);
    if (vk >= VK_NUMPAD0 && vk <= VK_NUMPAD9) return (small ? L"N " : L"Numpad ") + std::to_wstring(vk - VK_NUMPAD0);
    const UINT letter = MapVirtualKeyW(static_cast<UINT>(vk), MAPVK_VK_TO_CHAR) & 0xFFFF; // , ; : ... on this keyboard
    return letter > 32 ? std::wstring(1, static_cast<wchar_t>(letter)) : L"Key " + std::to_wstring(vk);
}

std::wstring switchName(const RadioMap::Switch& s, bool small) {
    if (s.button >= 0) return (small ? L"B" : L"Button ") + std::to_wstring(s.button + 1);
    const wchar_t* const axes[RadioState::kAxes] = { L"X", L"Y", L"Z", L"RX", L"RY", L"RZ", L"SL", L"DI" };
    if (s.axis >= 0 && s.axis < RadioState::kAxes) return (small ? L"" : L"Switch ") + std::wstring(axes[s.axis]) + (s.above ? L"+" : L"-");
    return {};
}
