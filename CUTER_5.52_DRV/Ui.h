// Ui.h /////////////////////////////////////////////////////////////////////////
//// Экраны, меню, ввод чисел. Владеет LCD и клавиатурой. //////////////////////
////                                                                           //
//// МОДЕЛЬ КЛЕТОЧЕК (единая для всех полей):                                  //
////   maxLen считается из верхней границы диапазона, а не из константы.       //
////   Цифра/точка: есть свободная клеточка -> дописать; нет -> игнор.          //
////   'D': есть символ -> удалить; пусто -> игнор.                            //
////   Предзаполненное поле приходит с полным буфером: чтобы набрать, надо     //
////   освободить клеточки. Пустое поле (blank) — все клеточки свободны.       //
////                                                                           //
//// ЗАПОЛНЕНИЕ СТРОК ограничено реальной шириной: LCD_COLS - col.             //
////                                                                           //
//// КОНТЕКСТ МЕНЮ передаётся снаружи (struct Menu). Один static на два разных //
//// меню давал бы чтение мусорного указателя при возврате в короткое меню.    //
////                                                                           //
//// КЛАВИША '<' обрабатывается ПО ОТПУСКАНИЮ (BackKey): короткое = НАЗАД,     //
//// длинное >=KPD_HOLD_MS = НАСТРОЙКИ. Иначе срабатывали бы оба действия.     //
//// Остальные клавиши — по фронту нажатия. В меню '<' листает по фронту.      //
////                                                                           //
//// КУРСОР — аппаратное подчёркивание HD44780 (0x0E), не мигающий блок.       //
//// Позиция курсора = конец введённого текста, ставится после добивки.        //
////////////////////////////////////////////////////////////////////////////////
#pragma once
#include <Arduino.h>
#include <string.h>
#include "Config.h"
#include "UiTexts.h"
#include "Numeric.h"
#include "LcdI2c.h"
#include "KeyMatrix.h"

namespace ui {
  
// Количество глифов выводится из массива: добавишь глиф — цикл подхватит.
// CGRAM HD44780 — 8 ячеек, код 0 занят терминатором строки, отсюда предел 7.
constexpr uint8_t kGlyphCount = sizeof(txt::GLYPHS) / sizeof(txt::GLYPHS[0]);
static_assert(kGlyphCount <= 7, "HD44780: доступно 7 глифов (коды 1..7)");	

enum class Err  : uint8_t { Ok = 0, Lcd, Keys };
enum class Edit : uint8_t { Ok, Cancel, Setup };                           // Setup = длинное '<'
using Hook = void (*)();                                                   // вызывается в цикле ввода

struct Menu {
    const char* const* items;
    uint8_t count;
    uint8_t index;
    bool    dirty;
};

// Классификатор нажатия '<' по УРОВНЮ клавиши (не по фронту), поэтому
// корректно переживает переход между field() и loop(): состояние одно.
class BackKey {
public:
    enum class Event : uint8_t { None, Short, Long };

    Event poll(bool down, char held, uint16_t longMs) noexcept {
        const uint32_t now = millis();
        if (down && held == '<') {
            if (!armed_) { armed_ = true; long_ = false; t0_ = now; return Event::None; }
            if (!long_ && now - t0_ >= longMs) { long_ = true; return Event::Long; }
            return Event::None;
        }
        if (armed_) { armed_ = false; if (!long_) return Event::Short; }
        return Event::None;
    }

private:
    bool     armed_ = false;
    bool     long_  = false;
    uint32_t t0_    = 0;
};

class Panel {
public:
		Err begin() noexcept {
        lcd.begin(cfg::I2C_BUS_HZ);
        for (uint8_t i = 0; i < kGlyphCount; ++i) lcd.createChar(i + 1, txt::GLYPHS[i]);
        if (!lcd.ok()) return Err::Lcd;
        if (keys.begin(cfg::KPD_ROW_PINS, cfg::KPD_COL_PINS, cfg::KPD_MAP,
                       cfg::KPD_DEBOUNCE_MS, cfg::KPD_HOLD_MS) != kpd::Err::Ok)
            return Err::Keys;
        return Err::Ok;
    }

    // Событие '<' вычисляется ровно один раз за такт опроса и кешируется:
    // field() и loop() читают один и тот же результат, двойных событий нет.
    void poll() noexcept {
        keys.poll();
        backEv_ = back_.poll(keys.down(), keys.held(), cfg::KPD_HOLD_MS);
    }

    char         key()       noexcept { return keys.key(); }
    kpd::State   state() const noexcept { return keys.state(); }
    bool         down()  const noexcept { return keys.down(); }
    char         held()  const noexcept { return keys.held(); }
    BackKey::Event backEvent() const noexcept { return backEv_; }

    bool    lcdOk()    const noexcept { return lcd.ok(); }
    uint8_t lcdError() const noexcept { return lcd.error(); }
    void    clear()          noexcept { lcd.clear(); }
    void    backlight(bool on) noexcept { lcd.backlight(on); }

    // Добивает строку пробелами до LCD_COLS: хвоста от предыдущего более
    // длинного значения не остаётся, отдельная очистка не нужна.
    void line(uint8_t row, const char* s) noexcept {
        if (row >= cfg::LCD_ROWS) return;
        lcd.setCursor(0, row);
        const uint8_t n = printLimited(s, cfg::LCD_COLS);
        if (n < cfg::LCD_COLS) lcd.fill(' ', cfg::LCD_COLS - n);
    }

    // Возврат индекса при выборе ('>'), иначе -1. '<' листает по кругу.
    int8_t menu(Menu& m, const char* title, char key) noexcept {
        if (m.index >= m.count) { m.index = 0; m.dirty = true; }
        if (m.dirty) { line(0, title); item(m); m.dirty = false; }
        if (key == '<') {
            m.index = static_cast<uint8_t>((m.index + 1U) % m.count);
            item(m);
            return -1;
        }
        if (key == '>') { m.dirty = true; return static_cast<int8_t>(m.index); }
        return -1;
    }

    // blank=true — поле открывается пустым (длина/количество/замер).
    // blank=false — предзаполнено текущим значением (настройки, диаметр).
    // Пустой буфер + '>' = минимально допустимое значение, НЕ отмена.
    // maxLen ("клеточки") считается из hi, поэтому меняется вместе с границами.
    Edit editU32(const char* title, uint32_t& v, uint32_t lo, uint32_t hi,
                 Hook tick, bool blank = false) noexcept {
        const uint8_t maxLen = num::maxDigitsU32(hi);
        char buf[12];
        if (blank) buf[0] = 0;
        else       *num::putU32(buf, v) = 0;
        const Edit r = field(title, buf, maxLen, false, tick);
        if (r != Edit::Ok) return r;
        if (buf[0] == 0) { v = lo; return Edit::Ok; }
        uint32_t parsed = 0;
        if (!num::parseU32(buf, parsed)) return Edit::Cancel;
        v = num::clamp<uint32_t>(parsed, lo, hi);
        return Edit::Ok;
    }

    // Точка занимает клеточку: maxLenFixed2(70.0) = 5 для "70.00".
    Edit editFloat(const char* title, float& v, float lo, float hi,
                   Hook tick, bool blank = false) noexcept {
        const uint8_t maxLen = num::maxLenFixed2(hi);
        char buf[12];
        if (blank) buf[0] = 0;
        else       *num::putFixed2(buf, v) = 0;
        const Edit r = field(title, buf, maxLen, true, tick);
        if (r != Edit::Ok) return r;
        if (buf[0] == 0) { v = lo; return Edit::Ok; }
        float parsed = 0.0f;
        if (!num::parseFloat(buf, parsed)) return Edit::Cancel;
        v = num::clamp<float>(parsed, lo, hi);
        return Edit::Ok;
    }

private:
    uint8_t printLimited(const char* s, uint8_t cap) noexcept {
        uint8_t n = 0;
        while (s[n] && n < cap) { lcd.write(static_cast<uint8_t>(s[n])); ++n; }
        return n;
    }

    void item(const Menu& m) noexcept {
        lcd.setCursor(0, 1);
        const uint8_t n = printLimited(m.items[m.index], cfg::LCD_COLS);
        if (n < cfg::LCD_COLS) lcd.fill(' ', cfg::LCD_COLS - n);
    }

    void showEdit(const char* buf) noexcept {
        lcd.setCursor(0, 1);
        const uint8_t n = printLimited(buf, cfg::LCD_COLS);
        if (n < cfg::LCD_COLS) lcd.fill(' ', cfg::LCD_COLS - n);
        lcd.setCursor(n, 1);                                               // подчёркивание за текстом
    }

    // ---- единый буферный ввод ------------------------------------------------
    // МОДЕЛЬ КЛЕТОЧЕК: maxLen из верхней границы диапазона.
    //   цифра / точка : len < maxLen -> дописать; иначе игнор (клеточек нет)
    //   'D'           : len > 0      -> удалить последнюю; иначе игнор
    //   '>'           : принять (пустой буфер -> минимум в обёртке)
    //   '<'           : отмена, длинное '<' -> Setup
    // Кламп делает обёртка после приёма; здесь буфер показывается как есть.
    // showEdit вызывается только при реальном изменении — на игнорируемых
    // нажатиях экран не перерисовывается и не мигает.
    Edit field(const char* title, char* buf, uint8_t maxLen, bool dot, Hook tick) noexcept {
        uint8_t len = static_cast<uint8_t>(strlen(buf));
        line(0, title);
        showEdit(buf);
        lcd.cursor(true);
        Edit result = Edit::Cancel;
        for (;;) {
            poll();                                                        // обновляет и кеш backEvent
            if (tick) tick();                                              // приводы + WDT внутри блокировки

            const BackKey::Event backEv = backEvent();
            if (backEv == BackKey::Event::Long)  { result = Edit::Setup;  break; }
            if (backEv == BackKey::Event::Short) { result = Edit::Cancel; break; }

            const char k = keys.key();
            if (k == kpd::NoKey) continue;

            if (k >= '0' && k <= '9') {
                if (len < maxLen) {
                    buf[len++] = k;
                    buf[len]   = 0;
                    showEdit(buf);
                }                                                          // клеточек нет -> игнор
            } else if (k == '.' && dot && len < maxLen && strchr(buf, '.') == nullptr) {
                buf[len++] = '.';
                buf[len]   = 0;
                showEdit(buf);
            } else if (k == 'D') {
                if (len) {
                    buf[--len] = 0;
                    showEdit(buf);
                }                                                          // удалять нечего -> игнор
            } else if (k == '>') {
                if (len && buf[len - 1] == '.') buf[--len] = 0;             // хвостовая точка
                result = Edit::Ok;
                break;
            }
            // '-','+','<' поле не правят
        }
        lcd.cursor(false);
        return result;
    }

    // ---- аппаратура -----------------------------------------------------------
    lcd::Pcf8574<cfg::LCD_ADDR, cfg::LCD_COLS, cfg::LCD_ROWS, cfg::LCD_USE_BUSY> lcd;
    kpd::Matrix<cfg::KPD_ROWS, cfg::KPD_COLS> keys;
    BackKey        back_;
    BackKey::Event backEv_ = BackKey::Event::None;
};

} // namespace ui //