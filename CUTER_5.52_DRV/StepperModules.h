// StepperModules.h /////////////////////////////////////////////////////////////
//// Платы-модули шаговых драйверов. Классы step::A4988, step::DRV8825, ////////
//// шаблон step::Ms3Pins<P1,P2,P3>, дескрипторы step::chips::kA4988/kDrv8825.//
////                                                                           //
//// Описывается ПЛАТА (StepStick-формат), а не кристалл: распиновка,          //
//// перемычки микрошага, полярность ENABLE, время пробуждения.                //
////                                                                           //
//// Различия чипов — ТОЛЬКО ДАННЫЕ, код общий (Ms3Pins):                      //
////              макс.µшаг  MS-пинов  wake      MS-таблица                    //
////   A4988        16          3      1000 мкс   000,001,010,011,111          //
////   DRV8825      32          3      1700 мкс   000,001,010,011,100,101      //
////                                                                           //
//// Смена драйвера = одна строка в .ino (using FeedDriver = step::DRV8825).   //
//// У DRV8825 другой коэффициент Vref (I=Vref*2 против Vref/(8*Rs)) и пин     //
//// DECAY — ток выставить заново, прошивка тут не поможет.                    //
////                                                                           //
//// TMC потребует своего кода (UART, 2 MS-пина) — тогда отдельный файл.       //
////////////////////////////////////////////////////////////////////////////////
#pragma once
#include "StepperDriver.h"

namespace step {
namespace chips {

// Маски MS по datasheet: бит0=MS1(M0), бит1=MS2(M1), бит2=MS3(M2)
constexpr uint8_t kMsA4988[]   = {0b000, 0b001, 0b010, 0b011, 0b111};
constexpr uint8_t kMsDrv8825[] = {0b000, 0b001, 0b010, 0b011, 0b100, 0b101};

//                              maxUstep msPins msLen enLow  hi low dir wake  table
constexpr ChipInfo kA4988   = { 16,      3,      5,    1,     2, 2,  1,  1000, kMsA4988   };
constexpr ChipInfo kDrv8825 = { 32,      3,      6,    1,     2, 2,  1,  1700, kMsDrv8825 };

} // namespace chips

// Три MS-пина: общая реализация для A4988 и DRV8825, различий в коде нет
template<uint8_t P1, uint8_t P2, uint8_t P3>
class Ms3Pins : public Core {
protected:
    gpio::Err msBegin() noexcept override {
        gpio::Err e;
        e = gpio::Static<P1>::begin(gpio::Mode::Output); if (e != gpio::Err::Ok) return e;
        e = gpio::Static<P2>::begin(gpio::Mode::Output); if (e != gpio::Err::Ok) return e;
        return gpio::Static<P3>::begin(gpio::Mode::Output);
    }

    bool applyMicrostep(uint8_t ms) noexcept override {
        uint8_t idx = 0;
        for (uint16_t v = 1; v < ms; v <<= 1) ++idx;
        if (idx >= chip_.msLen) return false;
        const uint8_t m = chip_.msTable[idx];
        gpio::Static<P1>::write(m & 0x01);
        gpio::Static<P2>::write(m & 0x02);
        gpio::Static<P3>::write(m & 0x04);
        return true;
    }
};

class A4988 : public Ms3Pins<cfg::PIN_MS1, cfg::PIN_MS2, cfg::PIN_MS3> {
public:
    gpio::Err begin(uint16_t rpm, uint8_t ustep) noexcept {
        return Core::begin(chips::kA4988, rpm, ustep);
    }
};

class DRV8825 : public Ms3Pins<cfg::PIN_MS1, cfg::PIN_MS2, cfg::PIN_MS3> {
public:
    gpio::Err begin(uint16_t rpm, uint8_t ustep) noexcept {
        return Core::begin(chips::kDrv8825, rpm, ustep);
    }
};

} // namespace step //