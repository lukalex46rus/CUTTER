// CUTER_5.5_tmc.ino ////////////////////////////////////////////////////////////
//// Станок резки провода. Arduino Nano ATmega328P. ////////////////////////////
//// TMC2226 UART (протяжка), MG996R (нож), LCD1602 I2C, клавиатура 4x4. ///////
//// Только собственные модули, внешних библиотек нет. ////////////////////////
//// Copyright (C) 2026 Alexey Lukin. //////////////////////////////////////////
////                                                                           //
//// НАВИГАЦИЯ:                                                                //
////   цифры      ввод по модели клеточек (см. Ui.h)                            //
////   '.'        точка (только в editFloat), занимает клеточку                 //
////   'D'        удалить последний символ; пусто -> игнор                      //
////   '-','+'    ручной протяг; в калибровке угла — подстройка на 1            //
////   '<' короткое  НАЗАД / ОТМЕНА / СТОП                                     //
////   '<' длинное   НАСТРОЙКИ (из Length/Quantity/Confirm)                    //
////   '>'        ВЫБОР / СТАРТ / СОХРАНИТЬ                                    //
////                                                                           //
//// КАЛИБРОВКА (из меню настроек):                                            //
////   AngleCal — угол реза/верха. Значение ЖИВОЕ: любое изменение сразу       //
////            двигает серву. '>' сохраняет, '<' отменяет и возвращает нож.   //
////            Протяг запрещён. Калибровать БЕЗ заправленного провода.        //
////   DiaCal   — диаметр валов, круг: ввод D -> прогон CAL_LENGTH_MM -> рез -> //
////            ввод замера. Совпало с эталоном — запись в EEPROM.             //
////            Мерить ВЫПРЯМЛЕННЫМ проводом (с бухты он лежит дугой).         //
////                                                                           //
//// ПОЧЕМУ ВСЁ НЕБЛОКИРУЮЩЕЕ: шаговик выдаёт шаг по опросу micros(). Любая    //
//// блокировка в loop() растягивает интервал. LCD трогается только при        //
//// остановленном протяге; длина задаётся СЧЁТОМ шагов, не временем.          //
////                                                                           //
//// loop() — только диспетчер. Каждый режим обработан своей функцией, графы   //
//// переходов лежат в шапках обработчиков. Отрисовка вынесена в UIDraw.h.     //
////////////////////////////////////////////////////////////////////////////////
#include "Config.h"
#include "Version.h"
#include "Watchdog.h"
#include "Numeric.h"
#include "UiTexts.h"
#include "Ui.h"
#include "UIDraw.h"
#include "Settings.h"
#include "ServoDriver.h"
#include "ServoMotion.h"
#include "StepperDriver.h"
#include "StepperModules.h"

namespace {

// ---- объекты ---------------------------------------------------------------
ui::Panel       panel;
settings::Store store;
servo::Servo<cfg::PIN_SERVO, cfg::SERVO_PERIOD_US> servoDrv;
servo::Mech     servoMech;
using FeedDriver = step::A4988;
FeedDriver      feed;

// ГРАФ РЕЖИМОВ:
//   Splash   --'>' или таймаут--> Length
//   Length   --Ok--> Quantity        --Setup (длинное '<')--> Settings
//   Quantity --Ok--> Confirm         --Cancel--> Length
//   Confirm  --'>' и нож свободен--> Cut       --'<'--> Length
//   Cut      --finishJob--> Confirm
//   Settings --НАЗАД--> Length
//            --УГОЛ РЕЗА/ВЕРХ--> AngleCal --'>'/'<'--> Settings
//            --ДИАМЕТР ВАЛОВ--> DiaCal    --exit-----> Settings
//   Fault    --initAll ok--> Splash
enum class Mode : uint8_t {
    Splash, Settings, Length, Quantity, Confirm, Cut, Fault,
    AngleCal, DiaCal
};
enum class CutPhase : uint8_t { Start, Trim, Feed, Blade };
enum class DiaPhase : uint8_t { Entry, Ask, Trim, Feed, Blade, Measure };
enum class Fault : uint8_t { None, Lcd, Keys, Drv };

enum class SetItem : uint8_t {
    Back, Pulley, AngDown, AngUp, Travel, UsMin, UsMax, Ustep,
    Count
};

struct Job { uint32_t len = 0; uint32_t qty = 0; };

struct AngCal {
    bool     editingDown = false;
    uint16_t val         = 0;
    char     buf[num::maxDigitsU32(cfg::ANGLE_MAX) + 1] = "";
    uint8_t  len         = 0;
    uint32_t repAt       = 0;
    uint16_t repGap      = cfg::ANG_REP_FIRST_MS;
};

struct DiaCal {
    DiaPhase phase   = DiaPhase::Entry;
    float    orig    = 0.0f;
    bool     trimmed = false;
};

Mode     mode       = Mode::Splash;
CutPhase cutPhase   = CutPhase::Start;
Job      job;
AngCal   ang;
DiaCal   dia;
uint16_t made       = 0;
float    frac       = 0.0f;
bool     paused     = false;
uint32_t tSplash    = 0;
uint32_t tFault     = 0;
bool     faultBlink = false;
Fault    fault      = Fault::None;

const char* const kSetItems[] = {
    txt::BACK, txt::PULLEY, txt::ANG_DOWN, txt::ANG_UP,
    txt::TRAVEL, txt::US_MIN, txt::US_MAX, txt::USTEP
};
static_assert(sizeof(kSetItems) / sizeof(kSetItems[0]) ==
              static_cast<size_t>(SetItem::Count),
              "kSetItems и SetItem разошлись по составу");

ui::Menu setMenu{ kSetItems, static_cast<uint8_t>(SetItem::Count), 0, true };

// Размеры буферов проверены static_assert в UIDraw.h (kLineBuf).
// Дополнительные проверки худших длин для draw-функций .ino:
static_assert(num::maxDigitsU32(cfg::LENGTH_MAX) + (sizeof(txt::MM) - 1) + 1 +
              num::maxDigitsU32(cfg::QUANTITY_MAX) + (sizeof(txt::PCS) - 1) + 1
              <= uidraw::kLineBuf, "jobLine: буфер мал");
static_assert(2 * num::maxDigitsU32(cfg::QUANTITY_MAX) + 2 <= uidraw::kLineBuf,
              "count: буфер мал");
static_assert(num::maxDigitsU32(cfg::ANGLE_MAX) + 1 <= uidraw::kLineBuf,
              "angle: буфер мал");
static_assert((sizeof(txt::CAL) - 1) + 1 + num::maxDigitsU32(cfg::CAL_LENGTH_MM) + 1
              <= uidraw::kLineBuf, "calAsk: буфер мал");

// ---- применение настроек ---------------------------------------------------
void applySettings() noexcept {
    const uint8_t applied = feed.setMicrostep(store.d.microsteps);
    if (applied != 0 && applied != store.d.microsteps) {
        store.d.microsteps = applied;
        store.save();
    }
    servoDrv.setLimits(store.d.servoUsMin, store.d.servoUsMax, cfg::ANGLE_MAX);
    servoMech.setup(store.d.angleUp, store.d.angleDown,
                    store.d.travelMs, cfg::SERVO_DWELL_MS);
    servoMech.resync(servoDrv);
}

void enterSettings() noexcept {
    feed.stop();
    if (cfg::MOTOR_IDLE_OFF) feed.disable();
    setMenu.index = 0;
    setMenu.dirty = true;
    mode = Mode::Settings;
}

void jogTick() noexcept {
    if (panel.down()) {
        const char h = panel.held();
        if (h == '-') { feed.startJog(-1); return; }
        if (h == '+') { feed.startJog( 1); return; }
    }
    feed.stop();
}

void idleTick() noexcept { wdt::feed(); feed.poll(); servoMech.poll(servoDrv); jogTick(); }
void calTick()  noexcept { wdt::feed(); feed.poll(); servoMech.poll(servoDrv); }

// ---- партия ----------------------------------------------------------------
void nextPiece() noexcept {
    const float exact = static_cast<float>(job.len) * store.stepsPerMm() + frac;
    const int32_t rounded = static_cast<int32_t>(exact + 0.5f);
    const int32_t steps = (rounded < 1) ? 1 : rounded;
    frac = (steps == rounded) ? (exact - static_cast<float>(steps)) : 0.0f;
    feed.startMove(steps);
}

void startJob() noexcept {
    made = 0; frac = 0.0f; paused = false; cutPhase = CutPhase::Start;
    feed.setMicrostep(store.d.microsteps);
    mode = Mode::Cut;
    uidraw::jobLine(panel, job.len, job.qty);
    uidraw::count(panel, made, job.qty);
}

void finishJob() noexcept {
    feed.stop();
    servoMech.abort(servoDrv);
    paused = false;
    cutPhase = CutPhase::Start;
    if (cfg::MOTOR_IDLE_OFF) feed.disable();
    mode = Mode::Confirm;
    uidraw::confirm(panel, job.len, job.qty);
}

// ---- калибровка угла -------------------------------------------------------
uint16_t angLo() noexcept {
    return ang.editingDown ? static_cast<uint16_t>(store.d.angleUp + 1u) : cfg::ANGLE_MIN;
}
uint16_t angHi() noexcept {
    return ang.editingDown ? cfg::ANGLE_MAX : static_cast<uint16_t>(store.d.angleDown - 1u);
}
uint8_t angMaxLen() noexcept { return num::maxDigitsU32(angHi()); }

void angApply() noexcept {
    servoDrv.writePos(ang.val);
    uidraw::angle(panel, ang.val);
}

void angSyncBuf() noexcept {
    char* e = num::putU32(ang.buf, ang.val);
    *e = 0;
    ang.len = static_cast<uint8_t>(e - ang.buf);
}

void angSet(uint32_t v) noexcept {
    ang.val = static_cast<uint16_t>(num::clamp<uint32_t>(v, angLo(), angHi()));
    angApply();
}

void angStep(int8_t d) noexcept {
    const int32_t v  = static_cast<int32_t>(ang.val) + d;
    const int32_t lo = static_cast<int32_t>(angLo());
    const int32_t hi = static_cast<int32_t>(angHi());
    ang.val = static_cast<uint16_t>(num::clamp<int32_t>(v, lo, hi));
    angSyncBuf();
    angApply();
}

void angDigit(char c) noexcept {
    if (ang.len >= angMaxLen()) return;
    ang.buf[ang.len++] = c;
    ang.buf[ang.len]   = 0;
    uint32_t v = 0;
    if (num::parseU32(ang.buf, v)) angSet(v);
}

void angBackspace() noexcept {
    if (ang.len == 0) return;
    ang.buf[--ang.len] = 0;
    if (ang.len == 0) { uidraw::angle(panel, ang.val); return; }
    uint32_t v = 0;
    if (num::parseU32(ang.buf, v)) angSet(v);
}

void enterAngleCal(bool editingDown) noexcept {
    feed.stop();
    if (cfg::MOTOR_IDLE_OFF) feed.disable();
    servoMech.park(servoDrv);
    ang.editingDown = editingDown;
    ang.val    = editingDown ? store.d.angleDown : store.d.angleUp;
    ang.repAt  = millis();
    ang.repGap = cfg::ANG_REP_FIRST_MS;
    angSyncBuf();
    panel.line(0, editingDown ? txt::ANG_DOWN : txt::ANG_UP);
    angApply();
    mode = Mode::AngleCal;
}

void exitAngleCal(bool save) noexcept {
    if (save) {
        if (ang.editingDown) store.d.angleDown = static_cast<uint8_t>(ang.val);
        else                 store.d.angleUp   = static_cast<uint8_t>(ang.val);
        store.save();
    }
    applySettings();
    servoMech.park(servoDrv);
    setMenu.dirty = true;
    mode = Mode::Settings;
}

// ---- калибровка диаметра ---------------------------------------------------
void calFeed() noexcept {
    const float exact = static_cast<float>(cfg::CAL_LENGTH_MM) * store.stepsPerMm();
    feed.startMove(static_cast<int32_t>(exact + 0.5f));
}

void enterDiaCal() noexcept {
    feed.stop();
    if (cfg::MOTOR_IDLE_OFF) feed.disable();
    servoMech.park(servoDrv);
    dia.orig    = store.d.pulley;
    dia.phase   = DiaPhase::Entry;
    dia.trimmed = false;
    mode = Mode::DiaCal;
}

void exitDiaCal(bool save) noexcept {
    feed.stop();
    if (save) store.save();
    else      store.d.pulley = dia.orig;
    applySettings();
    servoMech.park(servoDrv);
    if (cfg::MOTOR_IDLE_OFF) feed.disable();
    setMenu.dirty = true;
    mode = Mode::Settings;
}

// ---- инициализация ---------------------------------------------------------
bool initAll() noexcept {
    store.begin();

    const ui::Err e = panel.begin();
    if (e == ui::Err::Lcd) { fault = Fault::Lcd;  uidraw::fault(panel, txt::ERR_LCD); return false; }
    if (e != ui::Err::Ok)  { fault = Fault::Keys; uidraw::fault(panel, txt::ERR_KPD); return false; }

    if (feed.begin(cfg::MOTOR_RPM, store.d.microsteps) != gpio::Err::Ok) {
        fault = Fault::Drv; uidraw::fault(panel, txt::ERR_DRV); return false;
    }
    if (servoDrv.begin(store.d.servoUsMin, store.d.servoUsMax, cfg::ANGLE_MAX) != gpio::Err::Ok) {
        fault = Fault::Drv; uidraw::fault(panel, txt::ERR_DRV); return false;
    }
    fault = Fault::None;

    servoMech.setPolicy(cfg::SERVO_MIN_MS, cfg::SERVO_DETACH_IDLE);
    applySettings();
    servoMech.park(servoDrv);

    panel.clear();
    panel.line(0, txt::TITLE);
    panel.line(1, version::BUILD);
    if (store.restored)            panel.line(1, txt::ERR_EE);
    else if (wdt::watchdogReset()) panel.line(1, txt::ERR_WDT);
    return true;
}

// ---- обработчики режимов ---------------------------------------------------

void handleSplash(char k) noexcept {
    if (k == '>' || millis() - tSplash >= cfg::SPLASH_MS) {
        job.len = 0; job.qty = 0;
        mode = Mode::Length;
    }
}

void handleSettings(char k) noexcept {
    const int8_t sel = panel.menu(setMenu, txt::SETTINGS, k);
    if (sel < 0) return;

    bool ok = false;
    bool servoChanged = false;
    switch (static_cast<SetItem>(sel)) {
    case SetItem::Back:
        job.len = 0; job.qty = 0;
        feed.stop();
        if (cfg::MOTOR_IDLE_OFF) feed.disable();
        mode = Mode::Length;
        return;
    case SetItem::Pulley:  enterDiaCal();        return;
    case SetItem::AngDown: enterAngleCal(true);  return;
    case SetItem::AngUp:   enterAngleCal(false); return;

    case SetItem::Travel: {
        uint32_t v = store.d.travelMs;
        if (panel.editU32(txt::TRAVEL, v, cfg::SERVO_TIME_MIN, cfg::SERVO_TIME_MAX,
                          idleTick) == ui::Edit::Ok) {
            store.d.travelMs = static_cast<uint16_t>(v); ok = true;
        }
        break;
    }
    case SetItem::UsMin: {
        uint32_t v = store.d.servoUsMin;
        const uint32_t hi = (store.d.servoUsMax > cfg::SERVO_US_SPAN_MIN)
                          ? static_cast<uint32_t>(store.d.servoUsMax) - cfg::SERVO_US_SPAN_MIN
                          : cfg::SERVO_US_LIMIT_MIN;
        if (panel.editU32(txt::US_MIN, v, cfg::SERVO_US_LIMIT_MIN, hi,
                          idleTick) == ui::Edit::Ok) {
            store.d.servoUsMin = static_cast<uint16_t>(v); ok = true; servoChanged = true;
        }
        break;
    }
    case SetItem::UsMax: {
        uint32_t v = store.d.servoUsMax;
        const uint32_t lo = static_cast<uint32_t>(store.d.servoUsMin) + cfg::SERVO_US_SPAN_MIN;
        if (panel.editU32(txt::US_MAX, v, lo, cfg::SERVO_US_LIMIT_MAX,
                          idleTick) == ui::Edit::Ok) {
            store.d.servoUsMax = static_cast<uint16_t>(v); ok = true; servoChanged = true;
        }
        break;
    }
    case SetItem::Ustep: {
        uint32_t v = store.d.microsteps;
        const uint32_t hi = (feed.maxUstep() < cfg::MICROSTEP_MAX)
                          ? feed.maxUstep() : cfg::MICROSTEP_MAX;
        if (panel.editU32(txt::USTEP, v, cfg::MICROSTEP_MIN, hi,
                          idleTick) == ui::Edit::Ok) {
            store.d.microsteps = static_cast<uint8_t>(v); ok = true;
        }
        break;
    }
    default: break;
    }
    if (ok) {
        store.save();
        applySettings();
        if (servoChanged && !servoMech.busy()) servoMech.park(servoDrv);
    }
    setMenu.dirty = true;
}

void handleLength() noexcept {
    const ui::Edit r = panel.editU32(txt::LENGTH, job.len,
                                     cfg::LENGTH_MIN, cfg::LENGTH_MAX, idleTick, true);
    if (r == ui::Edit::Ok)         mode = Mode::Quantity;
    else if (r == ui::Edit::Setup) enterSettings();
}

void handleQuantity() noexcept {
    const ui::Edit r = panel.editU32(txt::QTY, job.qty,
                                     cfg::QUANTITY_MIN, cfg::QUANTITY_MAX, idleTick, true);
    if (r == ui::Edit::Ok)         { mode = Mode::Confirm; uidraw::confirm(panel, job.len, job.qty); }
    else if (r == ui::Edit::Setup) enterSettings();
    else                           mode = Mode::Length;
}

void handleConfirm(char k, ui::BackKey::Event backEv) noexcept {
    if (k == '>' && !servoMech.busy()) startJob();
    else if (backEv == ui::BackKey::Event::Short) {
        job.len = 0; job.qty = 0;
        mode = Mode::Length;
    }
}

// ГРАФ ФАЗ ПАРТИИ:
//   Start --startCycle ok--> Trim --!busy--> Feed --!feed.active--> Blade
//                            (подрезка)       ^                     |
//                                             |    !busy, ++made    |
//                                             +---------------------+
//   Blade: made >= qty --> finishJob --> Confirm
//   '<' короткое: везде кроме Blade --> finishJob (нож обязан дойти)
//   '>' в Feed при active --> пауза; в паузе '>' --> продолжить
void handleCut(char k, ui::BackKey::Event backEv) noexcept {
    if (paused) {
        if (k == '>') {
            feed.resume();
            paused = false;
            uidraw::jobLine(panel, job.len, job.qty);
            uidraw::count(panel, made, job.qty);
        } else if (backEv == ui::BackKey::Event::Short) {
            finishJob();
        }
        return;
    }
    if (backEv == ui::BackKey::Event::Short && cutPhase != CutPhase::Blade) {
        finishJob();
        return;
    }

    if (cutPhase == CutPhase::Start) {
        if (servoMech.startCycle(servoDrv)) cutPhase = CutPhase::Trim;
    } else if (cutPhase == CutPhase::Trim) {
        if (!servoMech.busy()) { nextPiece(); cutPhase = CutPhase::Feed; }
    } else if (cutPhase == CutPhase::Feed) {
        if (k == '>' && feed.active()) { feed.pause(); paused = true; uidraw::pause(panel); return; }
        if (!feed.active()) {
            if (servoMech.startCycle(servoDrv)) cutPhase = CutPhase::Blade;
        }
    } else {
        if (!servoMech.busy()) {
            ++made;
            uidraw::count(panel, made, job.qty);
            if (made >= job.qty) finishJob();
            else { nextPiece(); cutPhase = CutPhase::Feed; }
        }
    }
}

void handleAngleCal(char k, ui::BackKey::Event backEv) noexcept {
    if (k == '>') { exitAngleCal(true);  return; }
    if (backEv == ui::BackKey::Event::Short) { exitAngleCal(false); return; }
    if (k == 'D') { angBackspace(); return; }
    if (k >= '0' && k <= '9') { angDigit(k); return; }
    if (k == '+') { angStep(+1); ang.repAt = millis(); ang.repGap = cfg::ANG_REP_FIRST_MS; return; }
    if (k == '-') { angStep(-1); ang.repAt = millis(); ang.repGap = cfg::ANG_REP_FIRST_MS; return; }
    if (panel.down()) {
        const char h = panel.held();
        if ((h == '+' || h == '-') && millis() - ang.repAt >= ang.repGap) {
            angStep(h == '+' ? +1 : -1);
            ang.repAt  = millis();
            ang.repGap = cfg::ANG_REP_STEP_MS;
        }
    }
}

// ГРАФ КАЛИБРОВКИ ДИАМЕТРА:
//   Entry --Ok--> Ask --'>'--> Trim --!busy--> Feed --!active--> Blade
//     ^            | '<'                                         |
//     |<-----------+                                           !busy
//     |                                                           v
//     +--- пересчёт D, если m != CAL_LENGTH_MM ---------------- Measure
//                                                                 |
//   Measure: m == CAL_LENGTH_MM --> exit(true) --> Settings
//            m == 0 (пусто)     --> тот же экран, вопрос по кругу
//   Ask: '>' при trimmed --> сразу Feed (подрезка только на первом круге)
//   '<' в Trim/Feed --> exit(false); в Blade ИГНОРИРУЕТСЯ
void handleDiaCal(char k, ui::BackKey::Event backEv) noexcept {
    switch (dia.phase) {
    case DiaPhase::Entry: {
        const ui::Edit r = panel.editFloat(txt::PULLEY, store.d.pulley,
                                           cfg::PULLEY_MIN, cfg::PULLEY_MAX, calTick);
        if (r == ui::Edit::Ok) { dia.phase = DiaPhase::Ask; uidraw::calAsk(panel, cfg::CAL_LENGTH_MM); }
        else                   { exitDiaCal(false); }
        break;
    }
    case DiaPhase::Ask:
        if (k == '>') {
            if (dia.trimmed) { calFeed(); dia.phase = DiaPhase::Feed; }
            else if (servoMech.startCycle(servoDrv)) dia.phase = DiaPhase::Trim;
        } else if (backEv == ui::BackKey::Event::Short) {
            dia.phase = DiaPhase::Entry;
        }
        break;
    case DiaPhase::Trim:
        if (backEv == ui::BackKey::Event::Short) { exitDiaCal(false); break; }
        if (!servoMech.busy()) { dia.trimmed = true; calFeed(); dia.phase = DiaPhase::Feed; }
        break;
    case DiaPhase::Feed:
        if (backEv == ui::BackKey::Event::Short) { exitDiaCal(false); break; }
        if (!feed.active()) {
            if (servoMech.startCycle(servoDrv)) dia.phase = DiaPhase::Blade;
        }
        break;
    case DiaPhase::Blade:
        if (!servoMech.busy()) dia.phase = DiaPhase::Measure;
        break;
    case DiaPhase::Measure: {
        uint32_t m = 0;
        const ui::Edit r = panel.editU32(txt::MEASURE, m, 0, cfg::CAL_MEAS_MAX,
                                         calTick, true);                   // пустое поле, Setup запрещён
        if (r != ui::Edit::Ok) { exitDiaCal(false); break; }
        if (m == 0) break;
        if (m == cfg::CAL_LENGTH_MM) { exitDiaCal(true); break; }
        const float d = store.d.pulley * static_cast<float>(m) /
                        static_cast<float>(cfg::CAL_LENGTH_MM);
        store.d.pulley = num::clamp<float>(d, cfg::PULLEY_MIN, cfg::PULLEY_MAX);
        dia.phase = DiaPhase::Entry;
        break;
    }
    default:
        exitDiaCal(false);
        break;
    }
}

void handleFault(char k) noexcept {
    if (k == '>') {
        if (initAll()) { mode = Mode::Splash; tSplash = millis(); }
        return;
    }
    if (millis() - tFault >= cfg::FAULT_RETRY_MS) {
        tFault = millis();
        faultBlink = !faultBlink;
        panel.backlight(faultBlink);
        if (fault == Fault::Lcd && initAll()) { mode = Mode::Splash; tSplash = millis(); }
    }
}

} // anonymous namespace

void setup() {
    if (!initAll()) mode = Mode::Fault;
    tSplash = millis();
    tFault  = millis();
    wdt::enable(WDTO_2S);
}

void loop() {
    wdt::feed();
    panel.poll();
    feed.poll();
    servoMech.poll(servoDrv);

    const char k = panel.key();
    const ui::BackKey::Event backEv = panel.backEvent();

    const bool canSettings = (mode == Mode::Length || mode == Mode::Quantity ||
                              mode == Mode::Confirm);
    if (backEv == ui::BackKey::Event::Long && canSettings) { enterSettings(); return; }

    if (mode == Mode::Settings || mode == Mode::Confirm) jogTick();

    switch (mode) {
    case Mode::Splash:   handleSplash(k);           break;
    case Mode::Settings: handleSettings(k);         break;
    case Mode::Length:   handleLength();            break;
    case Mode::Quantity: handleQuantity();          break;
    case Mode::Confirm:  handleConfirm(k, backEv);  break;
    case Mode::Cut:      handleCut(k, backEv);      break;
    case Mode::AngleCal: handleAngleCal(k, backEv); break;
    case Mode::DiaCal:   handleDiaCal(k, backEv);   break;
    case Mode::Fault:    handleFault(k);            break;
    default:             mode = Mode::Length;       break;
    }
}