// UIDraw.h /////////////////////////////////////////////////////////////////////
//// Отрисовка экранов станка. namespace uidraw. ////////////////////////////////
//// Все функции принимают панель и примитивы — не знают о Job/AngCal/DiaCal.   //
////                                                                           //
//// panel.line() добивает строку пробелами до LCD_COLS — очистка не нужна.     //
//// Размеры буферов выведены из LCD_COLS. Худшие длины проверены ниже.         //
////////////////////////////////////////////////////////////////////////////////
#pragma once
#include "Config.h"
#include "UiTexts.h"
#include "Numeric.h"
#include "Ui.h"

namespace uidraw {

constexpr uint8_t kLineBuf = cfg::LCD_COLS + 1;

// Проверки худших длин строк. При изменении границ в Config.h или строк в
// UiTexts.h компилятор остановит сборку до переполнения буфера.
static_assert(num::maxDigitsU32(cfg::LENGTH_MAX) + (sizeof(txt::MM) - 1) + 1 +
              num::maxDigitsU32(cfg::QUANTITY_MAX) + (sizeof(txt::PCS) - 1) + 1
              <= kLineBuf, "jobLine: буфер мал под LENGTH_MAX/QUANTITY_MAX");
static_assert(2 * num::maxDigitsU32(cfg::QUANTITY_MAX) + 2 <= kLineBuf,
              "count: буфер мал под QUANTITY_MAX");
static_assert(num::maxDigitsU32(cfg::ANGLE_MAX) + 1 <= kLineBuf,
              "angle: буфер мал под ANGLE_MAX");
static_assert((sizeof(txt::CAL) - 1) + 1 + num::maxDigitsU32(cfg::CAL_LENGTH_MM) + 1
              <= kLineBuf, "calAsk: буфер мал под CAL_LENGTH_MM");

void jobLine(ui::Panel& p, uint32_t len, uint32_t qty) noexcept {
    char b[kLineBuf];
    char* q = b;
    q = num::putU32(q, len);
    q = num::putStr(q, txt::MM);
    *q++ = ' ';
    q = num::putU32(q, qty);
    q = num::putStr(q, txt::PCS);
    *q = 0;
    p.line(0, b);
}

void count(ui::Panel& p, uint16_t made, uint32_t qty) noexcept {
    char b[kLineBuf];
    char* q = b;
    q = num::putU32(q, made);
    *q++ = '/';
    q = num::putU32(q, qty);
    *q = 0;
    p.line(1, b);
}

void confirm(ui::Panel& p, uint32_t len, uint32_t qty) noexcept {
    jobLine(p, len, qty);
    p.line(1, txt::CONFIRM);
}

void pause(ui::Panel& p) noexcept {
    p.line(0, txt::PAUSE);
    p.line(1, txt::CONFIRM);
}

void fault(ui::Panel& p, const char* msg) noexcept {
    p.clear();
    p.line(0, msg);
    p.line(1, txt::RETRY);
}

void angle(ui::Panel& p, uint16_t value) noexcept {
    char b[kLineBuf];
    *num::putU32(b, value) = 0;
    p.line(1, b);
}

void calAsk(ui::Panel& p, uint32_t calLength) noexcept {
    char b[kLineBuf];
    char* q = b;
    q = num::putStr(q, txt::CAL);
    *q++ = ' ';
    q = num::putU32(q, calLength);
    *q = 0;
    p.line(0, b);
    p.line(1, txt::CONFIRM);
}

} // namespace uidraw //