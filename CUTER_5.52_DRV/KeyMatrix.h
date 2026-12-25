// KeyMatrix.h //////////////////////////////////////////////////////////////////
//// Матрица ROWS x COLS. Класс kpd::Matrix<ROWS,COLS>, алиас kpd::Matrix4x4. //
////                                                                           //
//// Неблокирующая: ОДИН столбец за вызов poll(), кадр за COLS вызовов.        //
//// Сплошное сканирование требует 4×10 мкс = 40 мкс блокировки; при интервале //
//// шага 187 мкс это 21% джиттера. Разнесение даёт ~15 мкс раз в 1 мс.        //
////                                                                           //
//// API различает ФРОНТ и УРОВЕНЬ:                                            //
////   key()          — символ на фронте нажатия (ввод цифр)                   //
////   down()/held()  — уровень (протяг, не залипает при отпускании)           //
////   state()        — Idle/Pressed/Held/Released                             //
////////////////////////////////////////////////////////////////////////////////
#pragma once
#include <Arduino.h>
#include "GPIO.h"

namespace kpd {

constexpr char NoKey = '\0';
enum class Err   : uint8_t { Ok = 0, BadPin };
enum class State : uint8_t { Idle, Pressed, Held, Released };

template<uint8_t ROWS, uint8_t COLS>
class Matrix {
    static_assert(ROWS >= 1 && ROWS <= 8, "kpd::Matrix: ROWS 1..8 (маска строки uint8_t)");
    static_assert(COLS >= 1 && COLS <= 8, "kpd::Matrix: COLS 1..8");

public:
    // map — ссылка на массив в RAM (не PROGMEM): указатель сохраняется.
    Err begin(const uint8_t (&rowPins)[ROWS], const uint8_t (&colPins)[COLS],
              const char (&map)[ROWS][COLS],
              uint8_t debounceMs = 25, uint16_t holdMs = 400) noexcept {
        map_ = &map[0][0];
        debounce_ = debounceMs;
        hold_ = holdMs;
        for (uint8_t r = 0; r < ROWS; ++r)
            if (row_[r].begin(rowPins[r], gpio::Mode::Pullup) != gpio::Err::Ok) return Err::BadPin;
        for (uint8_t c = 0; c < COLS; ++c) {
            if (col_[c].begin(colPins[c], gpio::Mode::Output) != gpio::Err::Ok) return Err::BadPin;
            col_[c].set();                                                 // столбец не активен
            mask_[c] = 0;
        }
        cur_ = COLS - 1;
        stable_ = candidate_ = edge_ = NoKey;
        state_ = State::Idle;
        fresh_ = false;
        colAt_ = candAt_ = pressAt_ = 0;
        return Err::Ok;
    }

    void poll() noexcept {
        const uint32_t now = millis();
        if (now - colAt_ < COL_MS) return;
        colAt_ = now;

        col_[cur_].set();                                                  // отпустить предыдущий
        cur_ = static_cast<uint8_t>((cur_ + 1U) % COLS);
        col_[cur_].clear();                                                // активировать текущий (LOW)
        delayMicroseconds(SETTLE_US);                                      // RC внутренней подтяжки ~5τ

        uint8_t m = 0;
        for (uint8_t r = 0; r < ROWS; ++r)
            if (!row_[r].read()) m |= static_cast<uint8_t>(1u << r);
        mask_[cur_] = m;

        if (cur_ != COLS - 1) return;                                      // кадр ещё не собран
        evaluate(now);
    }

    char  key() noexcept { if (!fresh_) return NoKey; fresh_ = false; return edge_; }
    State state() const noexcept { return state_; }
    bool  down()  const noexcept { return stable_ != NoKey; }
    char  held()  const noexcept { return stable_; }

private:
    static constexpr uint8_t COL_MS    = 1;                                // период опроса столбца
    static constexpr uint8_t SETTLE_US = 10;

    // Антидребезг: сырое чтение должно продержаться debounceMs без изменений.
    // Одна клавиша за раз (без rollover) — как в оригинальной Keypad.
    void evaluate(uint32_t now) noexcept {
        char raw = NoKey;
        for (uint8_t c = 0; c < COLS && raw == NoKey; ++c) {
            const uint8_t m = mask_[c];
            if (!m) continue;
            for (uint8_t r = 0; r < ROWS; ++r)
                if (m & (1u << r)) { raw = map_[r * COLS + c]; break; }
        }

        if (raw != candidate_) { candidate_ = raw; candAt_ = now; return; }
        if (now - candAt_ < debounce_) return;

        if (raw == stable_) {
            if (stable_ != NoKey) {
                if (state_ == State::Pressed && now - pressAt_ >= hold_) state_ = State::Held;
            } else if (state_ == State::Released) {
                state_ = State::Idle;                                      // Released виден один кадр
            }
            return;
        }

        stable_ = raw;
        if (raw != NoKey) { state_ = State::Pressed; pressAt_ = now; edge_ = raw; fresh_ = true; }
        else              { state_ = State::Released; }
    }

    gpio::Pin   row_[ROWS];
    gpio::Pin   col_[COLS];
    const char* map_       = nullptr;
    uint8_t     mask_[COLS]{};
    char        stable_    = NoKey;
    char        candidate_ = NoKey;
    char        edge_      = NoKey;
    State       state_     = State::Idle;
    bool        fresh_     = false;
    uint8_t     cur_       = COLS - 1;
    uint8_t     debounce_  = 25;
    uint16_t    hold_      = 400;
    uint32_t    colAt_     = 0;
    uint32_t    candAt_    = 0;
    uint32_t    pressAt_   = 0;
};

using Matrix4x4 = Matrix<4, 4>;                                            // совместимость

} // namespace kpd //