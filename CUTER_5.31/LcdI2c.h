// LcdI2c.h /////////////////////////////////////////////////////////////////////
//// HD44780 через PCF8574. Класс lcd::Pcf8574<ADDR,COLS,ROWS,USE_BUSY>. ////////
////                                                                           //
//// Разводка типового рюкзака: P0=RS P1=RW P2=E P3=BL P4..P7=D4..D7.          //
////                                                                           //
//// Тайминги по datasheet: пауза 40 мкс ставится ОДИН РАЗ на байт, а не после //
//// каждой тетрады — контроллер исполняет команду только после второго        //
//// полубайта. Вдвое быстрее наивной реализации.                              //
////                                                                           //
//// USE_BUSY: чтение busy-flag вместо задержек. На I2C это ПРОИГРЫШ           //
//// (~440 мкс против 40). Флаг для параллельного подключения.                  //
////////////////////////////////////////////////////////////////////////////////
#pragma once
#include <Arduino.h>
#include "TwiMaster.h"

namespace lcd {

enum Cmd : uint8_t {
    Clear     = 0x01,
    Home      = 0x02,
    EntryMode = 0x06,                                                      // инкремент, без сдвига
    DispOff   = 0x08,
    DispOn    = 0x0C,                                                      // дисплей вкл, курсор выкл
    Func4b2L  = 0x28,                                                      // 4 бита, 2 строки, 5x8
    SetCgram  = 0x40,
    SetDdram  = 0x80
};

constexpr uint8_t EXEC_US = 40;                                            // обычная команда 37 мкс
constexpr uint8_t SLOW_MS = 2;                                             // clear/home 1.52 мс
constexpr uint8_t ROW_OFF[4] = {0x00, 0x40, 0x14, 0x54};                   // 16x2 и 20x4
constexpr uint8_t B_RS = 0x01, B_RW = 0x02, B_EN = 0x04, B_BL = 0x08;
constexpr uint16_t BUSY_TIMEOUT_US = 3000;                                 // запас на clear

template<uint8_t ADDR, uint8_t COLS, uint8_t ROWS, bool USE_BUSY = false>
class Pcf8574 {
public:
    static constexpr uint8_t cols() noexcept { return COLS; }
    static constexpr uint8_t rows() noexcept { return ROWS; }
    bool    ok()    const noexcept { return err_ == 0; }
    uint8_t error() const noexcept { return err_; }                        // код twi::Err

    void begin(uint32_t hz = 400000UL) noexcept {
        twi::begin(hz);
        twiWr(bl_);                                                        // E=0 до первой посылки
        delay(50);                                                         // >40 мс после питания
        // Последовательность перевода в 4-битный режим (datasheet fig.24).
        // Первые три посылки — одиночные тетрады, контроллер ещё в 8 битах.
        nibble(0x30); delayMicroseconds(4500);                             // >4.1 мс
        nibble(0x30); delayMicroseconds(4500);
        nibble(0x30); delayMicroseconds(150);                              // >100 мкс
        nibble(0x20); delayMicroseconds(150);                              // теперь 4 бита
        cmd(Func4b2L); cmd(DispOff); clear(); cmd(EntryMode); cmd(DispOn);
    }

    void clear() noexcept { cmd(Clear); if (!USE_BUSY) delay(SLOW_MS); }
    void home()  noexcept { cmd(Home);  if (!USE_BUSY) delay(SLOW_MS); }
    void display(bool on) noexcept { cmd(on ? DispOn : DispOff); }

    // 0x0E = Display ON + Cursor ON + Blink OFF -> аппаратное подчёркивание.
    // 0x0F дал бы мигающий блок — не то, что нужно в полях ввода.
    void cursor(bool on) noexcept { cmd(on ? 0x0E : DispOn); }

    void backlight(bool on) noexcept { bl_ = on ? B_BL : 0; twiWr(bl_); }

    void setCursor(uint8_t col, uint8_t row) noexcept {
        if (row >= ROWS) row = ROWS - 1;
        if (col >= COLS) col = COLS - 1;
        cmd(static_cast<uint8_t>(SetDdram | (col + ROW_OFF[row])));
    }

    // idx 1..7. Код 0 не используем: '\0' обрывает строки в Texts.h.
    void createChar(uint8_t idx, const uint8_t* glyph) noexcept {
        cmd(static_cast<uint8_t>(SetCgram | ((idx & 7) << 3)));
        for (uint8_t i = 0; i < 8; ++i) dat(glyph[i]);
        cmd(SetDdram);                                                     // адресация обратно в DDRAM
    }

    void write(uint8_t c) noexcept { dat(c); }
    void print(const char* s) noexcept { while (*s) dat(static_cast<uint8_t>(*s++)); }
    void fill(uint8_t c, uint8_t n) noexcept { while (n--) dat(c); }

private:
    void twiWr(uint8_t v) noexcept {
        const uint8_t e = static_cast<uint8_t>(twi::write(ADDR, &v, 1));
        if (e != 0) err_ = e;
    }

    // Одиночная тетрада: E=1 -> E=0, фронт E защёлкивает
    void nibble(uint8_t hi) noexcept {
        const uint8_t b = static_cast<uint8_t>(hi | bl_);
        const uint8_t buf[2] = { static_cast<uint8_t>(b | B_EN), b };
        const uint8_t e = static_cast<uint8_t>(twi::write(ADDR, buf, 2));
        if (e != 0) err_ = e;
    }

    // Байт двумя тетрадами в ОДНОЙ транзакции: 4 байта по шине вместо 4 посылок
    void send(uint8_t v, uint8_t rs) noexcept {
        const uint8_t hi = static_cast<uint8_t>((v & 0xF0) | rs | bl_);
        const uint8_t lo = static_cast<uint8_t>((v << 4)   | rs | bl_);
        const uint8_t buf[4] = {
            static_cast<uint8_t>(hi | B_EN), hi,
            static_cast<uint8_t>(lo | B_EN), lo
        };
        const uint8_t e = static_cast<uint8_t>(twi::write(ADDR, buf, 4));
        if (e != 0) err_ = e;
        if (USE_BUSY) waitReady(); else delayMicroseconds(EXEC_US);
    }

    void cmd(uint8_t v) noexcept { send(v, 0); }
    void dat(uint8_t v) noexcept { send(v, B_RS); }

    // ---- чтение busy-flag (инстанцируется только при USE_BUSY) ----------------
    // PCF8574 квази-двунаправленный: чтобы читать, пины сначала пишут в 1.
    uint8_t readNibble(uint8_t rs) noexcept {
        const uint8_t base = static_cast<uint8_t>(0xF0 | B_RW | bl_ | rs);
        twiWr(base);                                                       // E=0, линии данных в 1
        twiWr(static_cast<uint8_t>(base | B_EN));                           // E=1, LCD drives D4..D7
        uint8_t v = 0;
        const uint8_t e = static_cast<uint8_t>(twi::read(ADDR, &v, 1));
        if (e != 0) err_ = e;
        twiWr(base);                                                       // E=0
        return static_cast<uint8_t>((v >> 4) & 0x0F);
    }

    bool busy() noexcept {
        const uint8_t hi = readNibble(0);                                   // D7 = бит 3 тетрады
        readNibble(0);                                                     // младшая — счётчик адреса
        return (hi & 0x08) != 0;
    }

    void waitReady() noexcept {
        const uint32_t t0 = micros();
        while (busy()) { if (micros() - t0 > BUSY_TIMEOUT_US) return; }
    }

    uint8_t bl_  = B_BL;
    uint8_t err_ = 0;
};

} // namespace lcd //