// TmcUart.h ////////////////////////////////////////////////////////////////////
//// Однопроводный полудуплексный UART для Trinamic TMC. namespace tmc. ////////
////                                                                           //
//// Блокирующий, БЕЗ прерываний и таймеров. Обмен только при остановленном    //
//// приводе: запись регистра 8 байт ~720 мкс, чтение ~1.1 мс при 115200.      //
////                                                                           //
//// ДВЕ СХЕМЫ ПОДКЛЮЧЕНИЯ:                                                    //
////   Uart<PIN>           — один пин, режим OUTPUT/INPUT переключается        //
////   Uart<PIN_TX,PIN_RX> — TX через 1 кОм на PDN, RX напрямую туда же        //
////                                                                           //
//// ФОРМАТ КАДРОВ (TMC2209/2226/2229):                                        //
////   запись : 05 slave (reg|80) D3 D2 D1 D0 crc     — 8 байт                 //
////   запрос : 05 slave reg crc                       — 4 байта               //
////   ответ  : 05 FF    reg      D3 D2 D1 D0 crc     — 8 байт                 //
////                                                                           //
//// ЛОВУШКА CRC: у TMC init=0, полином 0x07, вход LSB-first. Это НЕ тот       //
//// алгоритм, что в Crc8.h (там init=0xFF, MSB-first). Подменять нельзя —     //
//// драйвер будет молча отбрасывать все кадры.                                //
////                                                                           //
//// Скорость: TMC определяет её автоматически по sync-байту 0x05, поэтому     //
//// округление BIT_US до целых мкс не критично — чип подстроится.             //
////                                                                           //
//// Прерывания запрещаются на время ОДНОГО байта (~87 мкс). За кадр из 8 байт //
//// millis() может потерять до 8 тиков. При остановленном приводе безвредно.  //
////////////////////////////////////////////////////////////////////////////////
#pragma once
#include <Arduino.h>
#include "GPIO.h"

namespace tmc {

enum class Err : uint8_t { Ok = 0, Pin, Timeout, Frame, Crc };

constexpr uint8_t  SYNC   = 0x05;
constexpr uint32_t BAUD   = 115200;
constexpr uint8_t  BIT_US = static_cast<uint8_t>((1000000UL + BAUD / 2UL) / BAUD);
constexpr uint16_t RX_TMO = 3000;                                          // мкс на ожидание байта

// CRC TMC: init 0, poly 0x07, биты входа от младшего. Не совместим с crc::crc8.
inline uint8_t crc(const uint8_t* p, uint8_t n) noexcept {
    uint8_t c = 0;
    for (uint8_t i = 0; i < n; ++i) {
        uint8_t b = p[i];
        for (uint8_t j = 0; j < 8; ++j) {
            if ((c >> 7) ^ (b & 0x01)) c = static_cast<uint8_t>((c << 1) ^ 0x07);
            else                       c = static_cast<uint8_t>(c << 1);
            b >>= 1;
        }
    }
    return c;
}

template<uint8_t PIN_TX, uint8_t PIN_RX = PIN_TX, uint8_t SLAVE = 0>
class Uart {
    using Tx = gpio::Static<PIN_TX>;
    using Rx = gpio::Static<PIN_RX>;
    static constexpr bool shared() noexcept { return PIN_TX == PIN_RX; }

public:
    gpio::Err begin() noexcept {
        Tx::set();                                                         // покой HIGH до переключения DDR
        gpio::Err e;
        if (shared()) {
            e = Tx::begin(gpio::Mode::Pullup);                             // линия отпущена
        } else {
            e = Tx::begin(gpio::Mode::Output);
            if (e != gpio::Err::Ok) return e;
            e = Rx::begin(gpio::Mode::Pullup);
        }
        return e;
    }

    Err error() const noexcept { return err_; }

    // Запись регистра. Ответа нет — факт приёма проверяется через IFCNT.
    bool writeReg(uint8_t reg, uint32_t val) noexcept {
        uint8_t f[8];
        f[0] = SYNC;
        f[1] = SLAVE;
        f[2] = static_cast<uint8_t>(reg | 0x80U);
        f[3] = static_cast<uint8_t>(val >> 24);
        f[4] = static_cast<uint8_t>(val >> 16);
        f[5] = static_cast<uint8_t>(val >> 8);
        f[6] = static_cast<uint8_t>(val);
        f[7] = crc(f, 7);
        txFrame(f, 8);
        err_ = Err::Ok;
        return true;
    }

    // Чтение регистра. Запрос 4 байта, ответ 8. Линия отпускается до приёма.
    // Байт 1 ответа — 0xFF (адрес мастера), не проверяем строго.
    bool readReg(uint8_t reg, uint32_t& val) noexcept {
        uint8_t f[4] = { SYNC, SLAVE, reg, 0 };
        f[3] = crc(f, 3);
        txFrame(f, 4);

        uint8_t r[8];
        for (uint8_t i = 0; i < 8; ++i) {
            if (!rxByte(r[i])) { err_ = Err::Timeout; return false; }
        }
        if (r[0] != SYNC || r[2] != reg) { err_ = Err::Frame; return false; }
        if (crc(r, 7) != r[7])           { err_ = Err::Crc;   return false; }

        val = (static_cast<uint32_t>(r[3]) << 24) | (static_cast<uint32_t>(r[4]) << 16) |
              (static_cast<uint32_t>(r[5]) << 8)  |  static_cast<uint32_t>(r[6]);
        err_ = Err::Ok;
        return true;
    }

private:
    void txByte(uint8_t b) noexcept {
        const uint8_t s = SREG;
        noInterrupts();
        Tx::clear();                                                       // start
        delayMicroseconds(BIT_US);
        for (uint8_t i = 0; i < 8; ++i) {
            if (b & 0x01) Tx::set(); else Tx::clear();
            delayMicroseconds(BIT_US);
            b >>= 1;
        }
        Tx::set();                                                         // stop
        delayMicroseconds(BIT_US);
        SREG = s;
    }

    void txFrame(const uint8_t* p, uint8_t n) noexcept {
        if (shared()) { Tx::set(); Tx::begin(gpio::Mode::Output); }
        for (uint8_t i = 0; i < n; ++i) txByte(p[i]);
        if (shared()) Tx::begin(gpio::Mode::Pullup);                        // отпустить под ответ
    }

    // Приём байта опросом. Старт-бит ловится по спаду, выборка в середине бита.
    bool rxByte(uint8_t& out) noexcept {
        const uint32_t t0 = micros();
        while (Rx::read()) { if (micros() - t0 > RX_TMO) return false; }

        const uint8_t s = SREG;
        noInterrupts();
        delayMicroseconds(BIT_US + BIT_US / 2);                            // середина бита 0
        uint8_t b = 0;
        for (uint8_t i = 0; i < 8; ++i) {
            if (Rx::read()) b |= static_cast<uint8_t>(1u << i);
            delayMicroseconds(BIT_US);
        }
        delayMicroseconds(BIT_US);                                         // доехать stop-бит
        SREG = s;
        out = b;
        return true;
    }

    Err err_ = Err::Ok;
};

} // namespace tmc //