#include "panel.h"

#include <atomic>

#include <windows.h>

#include <algorithm>
#include <cstring>

namespace {
constexpr COLORREF kBack = RGB(16, 20, 26), kSelected = RGB(20, 92, 122), kGauge = RGB(44, 160, 190), kGroove = RGB(40, 48, 58);
constexpr COLORREF kWhite = RGB(240, 244, 247), kSoft = RGB(160, 175, 186), kAccent = RGB(98, 214, 238);

void fill(HDC dc, RECT area, COLORREF color) {
    const HBRUSH brush = CreateSolidBrush(color);
    FillRect(dc, &area, brush);
    DeleteObject(brush);
}
}

uint64_t newVersion() {
    static std::atomic<uint64_t> last = 0;
    return ++last;
}

Panel paintPanel(const std::vector<Menu::Line>& lines, int screenHeight) {
    int unit = std::clamp(screenHeight / 27, 16, 80); // height of a row
    const auto heightOf = [&](Menu::Style style) {
        return style == Menu::Style::Title ? unit * 3 / 2 : style == Menu::Style::Describe ? unit * 9 / 4 : unit;
    };
    const auto total = [&] {
        int height = unit;
        for (const Menu::Line& line : lines) height += heightOf(line.style);
        return height;
    };
    while (total() > screenHeight && unit > 10) --unit; // long pages are smaller
    const int margin = unit;
    Panel panel;
    panel.width = unit * 19;
    panel.height = total();

    BITMAPINFO info{};
    info.bmiHeader.biSize = sizeof info.bmiHeader;
    info.bmiHeader.biWidth = panel.width;
    info.bmiHeader.biHeight = -panel.height;
    info.bmiHeader.biPlanes = 1;
    info.bmiHeader.biBitCount = 32;
    void* bits = nullptr;
    const HDC dc = CreateCompatibleDC(nullptr);
    const HBITMAP bitmap = dc ? CreateDIBSection(dc, &info, DIB_RGB_COLORS, &bits, nullptr, 0) : nullptr;
    if (!bitmap) {
        if (dc) DeleteDC(dc);
        return {};
    }
    const auto font = [&](int size, int weight) {
        return CreateFontW(-size, 0, 0, 0, weight, FALSE, FALSE, FALSE, DEFAULT_CHARSET, OUT_DEFAULT_PRECIS,
            CLIP_DEFAULT_PRECIS, ANTIALIASED_QUALITY, DEFAULT_PITCH, L"Segoe UI");
    };
    const HFONT normal = font(unit * 58 / 100, FW_NORMAL), title = font(unit * 95 / 100, FW_SEMIBOLD), small = font(unit * 48 / 100, FW_NORMAL);
    const HGDIOBJ oldBitmap = SelectObject(dc, bitmap);
    const HGDIOBJ oldFont = SelectObject(dc, normal);
    SetBkMode(dc, TRANSPARENT);
    fill(dc, { 0, 0, panel.width, panel.height }, kBack);
    fill(dc, { 0, 0, panel.width, std::max(2, unit / 10) }, kAccent);

    int y = margin / 2;
    for (const Menu::Line& line : lines) {
        const bool isTitle = line.style == Menu::Style::Title;
        const int height = heightOf(line.style);
        RECT area{ margin, y, panel.width - margin, y + height };
        if (line.style == Menu::Style::Selected) {
            fill(dc, { margin / 2, y, panel.width - margin / 2, y + height }, kSelected);
        }
        if (line.bar >= 0) {
            RECT groove{ panel.width / 2, y + height * 3 / 8, panel.width - margin - unit * 2, y + height * 5 / 8 };
            fill(dc, groove, kGroove);
            groove.right = groove.left + static_cast<LONG>((groove.right - groove.left) * std::min(1.0f, line.bar));
            fill(dc, groove, kGauge);
        }
        if (line.style == Menu::Style::Describe) { // may need two lines
            fill(dc, { margin, y + unit * 3 / 8, panel.width - margin, y + unit * 3 / 8 + std::max(1, unit / 24) }, kGroove);
            area.top += unit * 5 / 8;
            SelectObject(dc, small);
            SetTextColor(dc, kWhite);
            DrawTextW(dc, line.label.c_str(), -1, &area, DT_WORDBREAK | DT_NOPREFIX);
            y += height;
            continue;
        }
        const bool soft = line.style == Menu::Style::Status || line.style == Menu::Style::Help;
        SelectObject(dc, isTitle ? title : soft ? small : normal);
        SetTextColor(dc, isTitle ? kAccent : soft ? kSoft : kWhite);
        constexpr UINT kFlags = DT_SINGLELINE | DT_VCENTER | DT_NOPREFIX | DT_END_ELLIPSIS;
        DrawTextW(dc, line.label.c_str(), -1, &area, kFlags);
        if (!line.value.empty()) {
            const bool arrows = line.style == Menu::Style::Selected && line.choice;
            const std::wstring value = arrows ? L"◂  " + line.value + L"  ▸" : line.value;
            DrawTextW(dc, value.c_str(), -1, &area, kFlags | DT_RIGHT);
        }
        y += height;
    }

    GdiFlush();
    panel.pixels.resize(static_cast<size_t>(panel.width) * panel.height);
    std::memcpy(panel.pixels.data(), bits, panel.pixels.size() * 4);
    for (uint32_t& pixel : panel.pixels) {
        pixel |= 0xFF000000u;
    }
    SelectObject(dc, oldFont);
    SelectObject(dc, oldBitmap);
    DeleteObject(normal);
    DeleteObject(title);
    DeleteObject(small);
    DeleteObject(bitmap);
    DeleteDC(dc);
    return panel;
}
