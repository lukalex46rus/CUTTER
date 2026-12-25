// Tmc2226.h ////////////////////////////////////////////////////////////////////
//// BIGTREETECH TMC2226 v1.0 в UART-режиме. Класс step::Tmc2226. //////////////
//// Чипы TMC2209 / 2226 / 2229 регистро-совместимы.                           //
////                                                                           //
//// Наследует step::Core: горячий путь (poll/pulse/профиль) общий с A4988.     //
//// Отличия только в холодных крючках:                                        //
////   msBegin()        — пусто, MS1/MS2 посажены на GND (адрес 0)              //
////   applyMicrostep() — запись CHOPCONF.MRES вместо маски на пины            //
////   chipBegin()      — инициализация по UART                                //
////   setCurrent()     — IHOLD_IRUN вместо подстроечника                      //
////                                                                           //
//// РАСКЛАДКА ПЛАТЫ (сокет StepStick, позиции 1..8):                          //
////   1 EN     2 MS1    3 MS2    4 PDN    5 STDBY  6 CLK   7 STEP  8 DIR      //
////   VM GND A2 A1 B1 B2 VIO GND  + верхние VREF / INDEX / DIAG               //
////                                                                           //
//// ОБЯЗАТЕЛЬНО: CLK на GND, STDBY в VIO, MS1/MS2 на GND.                     //
//// На CNC-шилдах RST и SLP часто соединены и подтянуты к VIO — тогда CLK     //
//// получит HIGH и драйвер будет ждать внешний тактовый, не делая шагов.      //
//// UART отвечает при этом нормально, что сбивает диагностику.                //
////                                                                           //
//// INTPOL=1: драйвер интерполирует до 256 микрошагов внутри. Можно держать   //
//// MRES=8 или 16 (низкая частота STEP, меньше нагрузки на CPU) и получать    //
//// плавность как на 256. Расчёт длины не меняется: сколько импульсов         //
//// послали, столько микрошагов мотор и прошёл.                               //
////                                                                           //
//// spreadCycle под нагрузкой. stealthChop тише, но теряет шаги без           //
//// диагностики — для протяжки провода не годится.                            //
////                                                                           //
//// Разрядные поля DRV_STATUS приведены по семейству TMC2209 — сверить с      //
//// datasheet конкретной ревизии. Признак перегрева приходит через            //
//// GSTAT.drv_err и пин DIAG, отдельного бита ot может не быть.               //
////                                                                           //
//// НЕЙМСПЕЙСЫ: регистры лежат в ::tmc (рядом с транспортом), а не в          //
//// step::tmc — иначе внутри step имя tmc:: затенилось бы и Uart не нашёлся.  //
////////////////////////////////////////////////////////////////////////////////
#pragma once
#include "Config.h"
#include "StepperDriver.h"
#include "TmcUart.h"

namespace tmc {

// Карта регистров семейства TMC2209/2226/2229
enum Reg : uint8_t {
    GCONF      = 0x00,
    GSTAT      = 0x01,
    IFCNT      = 0x02,                                                     // счётчик принятых записей
    SLAVECONF  = 0x03,
    IOIN       = 0x06,                                                     // состояния пинов + VERSION
    IHOLD_IRUN = 0x10,
    TPOWERDOWN = 0x11,
    TSTEP      = 0x12,
    TPWMTHRS   = 0x13,
    TCOOLTHRS  = 0x15,
    SGTHRS     = 0x40,
    SG_RESULT  = 0x41,
    COOLCONF   = 0x42,
    MSCNT      = 0x6A,
    CHOPCONF   = 0x6C,
    DRV_STATUS = 0x6F,
    PWMCONF    = 0x70
};

// GCONF
constexpr uint32_t GCONF_I_SCALE_ANALOG = 1UL << 0;                        // 1 = ток от VREF
constexpr uint32_t GCONF_EN_SPREADCYCLE = 1UL << 2;
constexpr uint32_t GCONF_SHAFT          = 1UL << 3;                        // инверсия направления
constexpr uint32_t GCONF_PDN_DISABLE    = 1UL << 6;                        // PDN только UART
constexpr uint32_t GCONF_MSTEP_REG      = 1UL << 7;                        // микрошаг из MRES
constexpr uint32_t GCONF_MULTISTEP_FILT = 1UL << 8;                        // фильтр входа STEP

// GSTAT — запись единицы сбрасывает флаг
constexpr uint32_t GSTAT_RESET   = 1UL << 0;
constexpr uint32_t GSTAT_DRV_ERR = 1UL << 1;
constexpr uint32_t GSTAT_UV_CP   = 1UL << 2;

// DRV_STATUS
constexpr uint8_t DRV_STALL_BIT = 24;
constexpr uint8_t DRV_STST_BIT  = 25;                                      // standstill
constexpr uint8_t DRV_OLA_BIT   = 26;                                      // обрыв фазы A
constexpr uint8_t DRV_OLB_BIT   = 27;
constexpr uint8_t DRV_S2GA_BIT  = 28;                                      // КЗ на землю A
constexpr uint8_t DRV_S2GB_BIT  = 29;

// Дескриптор: MS-пинов нет, таблица не нужна. Импульсы 1 мкс — с запасом
// относительно 100 нс по datasheet. wakeUs 1000 — консервативно, тратится
// один раз на отрезок при MOTOR_IDLE_OFF.
constexpr step::ChipInfo kTmc2226 = {
    256,                                                                   // maxUstep (с INTPOL)
    0,                                                                     // msPins
    0,                                                                     // msLen
    1,                                                                     // enActiveLow
    1,                                                                     // stepHighUs
    1,                                                                     // stepLowUs
    1,                                                                     // dirSetupUs
    1000,                                                                  // wakeUs
    nullptr                                                                // msTable
};

} // namespace tmc

namespace step {

template<uint8_t PIN_UART, uint8_t SLAVE = 0>
class Tmc2226 : public Core {
public:
    gpio::Err begin(uint16_t rpm, uint8_t ustep) noexcept {
        // UART должен подняться ДО Core::begin: внутри вызовется chipBegin()
        // и applyMicrostep(), оба обращаются к драйверу по UART.
        if (uart_.begin() != gpio::Err::Ok) return gpio::Err::BadPin;
        return Core::begin(tmc::kTmc2226, rpm, ustep);
    }

    // ---- диагностика --------------------------------------------------------
    bool linkOk() noexcept { uint32_t v = 0; return uart_.readReg(tmc::IOIN, v); }

    uint8_t version() noexcept {
        uint32_t v = 0;
        return uart_.readReg(tmc::IOIN, v) ? static_cast<uint8_t>(v >> 24) : 0;
    }
    uint32_t inputStates() noexcept {
        uint32_t v = 0;
        return uart_.readReg(tmc::IOIN, v) ? v : 0;
    }
    uint32_t drvStatus() noexcept {
        uint32_t v = 0;
        return uart_.readReg(tmc::DRV_STATUS, v) ? v : 0;
    }
    uint32_t gstat() noexcept {
        uint32_t v = 0;
        return uart_.readReg(tmc::GSTAT, v) ? v : 0;
    }
    void clearFaults() noexcept { uart_.writeReg(tmc::GSTAT, 0x07); }

    uint8_t ifcnt() noexcept {
        uint32_t v = 0;
        return uart_.readReg(tmc::IFCNT, v) ? static_cast<uint8_t>(v) : 0;
    }

    // Прямая установка тока в единицах CS (0..31), минуя проценты
    void setCurrentCs(uint8_t run, uint8_t hold, uint8_t delay) noexcept {
        csRun_   = run   > 31 ? 31 : run;
        csHold_  = hold  > 31 ? 31 : hold;
        if (csHold_ > csRun_) csHold_ = csRun_;                           // по datasheet: hold <= run
        holdDly_ = delay > 15 ? 15 : delay;
        writeCurrent();
    }

    tmc::Err uartError() const noexcept { return uart_.error(); }

protected:
    gpio::Err msBegin() noexcept override { return gpio::Err::Ok; }         // MS страпом на GND

    bool applyMicrostep(uint8_t ms) noexcept override {
        // MRES: 0=256, 1=128, 2=64, 3=32, 4=16, 5=8, 6=4, 7=2, 8=1
        uint8_t mres = 0;
        for (uint16_t v = 256; v > ms; v >>= 1) ++mres;
        if (mres > 8) return false;
        chop_ = (chop_ & ~(0x0FUL << 24)) | (static_cast<uint32_t>(mres) << 24);
        return uart_.writeReg(tmc::CHOPCONF, chop_);
    }

    gpio::Err chipBegin() noexcept override {
        uint32_t io = 0;
        if (!uart_.readReg(tmc::IOIN, io)) return gpio::Err::BadMode;       // связи нет
        // Считаем IFCNT ДО записей — базовая линия для проверки.
        // Если чтение не удалось — пропускаем проверку целиком: без валидной
        // базы дельта бессмысленна (ifcntBefore=0 + ifcntAfter=100 → delta=100,
        // хотя реально могло быть потеряно 7 из 8 записей).
        uint32_t ifcntBefore = 0;
        const bool ifcntBaseOk = uart_.readReg(tmc::IFCNT, ifcntBefore);

        uart_.writeReg(tmc::SLAVECONF, 2UL << 8);

        uint32_t gconf = tmc::GCONF_PDN_DISABLE | tmc::GCONF_MSTEP_REG |
                         tmc::GCONF_MULTISTEP_FILT;
        if (cfg::TMC_SPREADCYCLE) gconf |= tmc::GCONF_EN_SPREADCYCLE;
        uart_.writeReg(tmc::GCONF, gconf);

        chop_ = static_cast<uint32_t>(cfg::TMC_TOFF)
              | (static_cast<uint32_t>(cfg::TMC_HSTRT) << 4)
              | (static_cast<uint32_t>(cfg::TMC_HEND)  << 7)
              | (static_cast<uint32_t>(cfg::TMC_TBL)   << 15)
              | (cfg::TMC_INTPOL ? (1UL << 12) : 0UL);
        uart_.writeReg(tmc::CHOPCONF, chop_);

        csRun_   = cfg::TMC_IRUN;
        csHold_  = cfg::TMC_IHOLD;
        holdDly_ = cfg::TMC_IHOLDDELAY;
        writeCurrent();

        uart_.writeReg(tmc::TPOWERDOWN, cfg::TMC_TPOWERDOWN);
        uart_.writeReg(tmc::TPWMTHRS, 0);
        uart_.writeReg(tmc::TCOOLTHRS, 0);
        uart_.writeReg(tmc::GSTAT, 0x07);

        // Проверяем, что все 8 записей дошли. Пропускаем, если базовое
        // чтение IFCNT не удалось — без валидной базы проверка не имеет смысла.
        if (ifcntBaseOk) {
            constexpr uint8_t expectedWrites = 8;
            uint32_t ifcntAfter = 0;
            if (uart_.readReg(tmc::IFCNT, ifcntAfter)) {
                const uint8_t delta = static_cast<uint8_t>(ifcntAfter - ifcntBefore);
                if (delta < expectedWrites) return gpio::Err::BadMode;
            }
        }
        // Если readReg(IFCNT) fail — полагаемся на начальную проверку IOIN.
        // Это деградация, а не отказ: драйвер может работать, но мы не уверены.

        return gpio::Err::Ok;
    }

    void setCurrent(uint8_t percent) noexcept override {
        const uint8_t cs = static_cast<uint8_t>(
            (static_cast<uint16_t>(percent) * 31U + 50U) / 100U);
        csRun_ = cs;
        writeCurrent();
    }

private:
    void writeCurrent() noexcept {
        const uint32_t v = static_cast<uint32_t>(csHold_)
                         | (static_cast<uint32_t>(csRun_)   << 8)
                         | (static_cast<uint32_t>(holdDly_) << 16);
        uart_.writeReg(tmc::IHOLD_IRUN, v);
    }

    tmc::Uart<PIN_UART, PIN_UART, SLAVE> uart_;
    uint32_t chop_    = 0;
    uint8_t  csRun_   = 16;
    uint8_t  csHold_  = 8;
    uint8_t  holdDly_ = 6;
};

} // namespace step //