// CUTER_5.3.ino ////////////////////////////////////////////////////////////////
//// Станок резки провода. Arduino Nano ATmega328P. ////////////////////////////
//// A4988 + NEMA17 (протяжка), MG996R (нож), LCD1602 I2C, клавиатура 4x4. /////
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
//// ПОТОК: Splash -> Length -> Quantity -> Confirm -> Cut -> Confirm          //
////                                                                           //
//// КАЛИБРОВКА (из меню настроек):                                            //
////   AngleCal — угол реза/верха. Значение ЖИВОЕ: любое изменение сразу       //
////            двигает серву. '>' сохраняет, '<' отменяет и возвращает нож.   //
////            Протяг запрещён. Калибровать БЕЗ заправленного провода.        //
////   DiaCal   — диаметр валов, КРУГ: ввод D -> подтверждение -> прогон       //
////            CAL_LENGTH_MM -> рез -> ввод замера. Замер совпал с эталоном — //
////            запись в EEPROM. Иначе пересчёт D и новый круг.               //
////            Подрезка только на первом круге: дальше торец уже ровный.      //
////            Мерить ВЫПРЯМЛЕННЫМ проводом (с бухты он лежит дугой).         //
////                                                                           //
//// ПОЧЕМУ ВСЁ НЕБЛОКИРУЮЩЕЕ: шаговик выдаёт шаг по опросу micros(). Любая    //
//// блокировка в loop() растягивает интервал. LCD трогается только при        //
//// остановленном протяге; длина задаётся СЧЁТОМ шагов, не временем.          //
////////////////////////////////////////////////////////////////////////////////
#include "Config.h"
#include "Version.h"
#include "Watchdog.h"
#include "Numeric.h"
#include "UiTexts.h"
#include "Settings.h"
#include "ServoDriver.h"
#include "ServoMotion.h"
#include "StepperDriver.h"
#include "StepperModules.h"
#include "Ui.h"

namespace {

// ---- объекты ---------------------------------------------------------------
ui::Panel       panel;
settings::Store store;
// Имя servoDrv, а не servo: переменная servo затенила бы неймспейс servo::
servo::Servo<cfg::PIN_SERVO, cfg::SERVO_PERIOD_US> servoDrv;
servo::Mech     servoMech;
using FeedDriver = step::A4988;                                            // смена драйвера — одна строка
FeedDriver      feed;

enum class Mode : uint8_t {
    Splash, Settings, Length, Quantity, Confirm, Cut, Fault,
    AngleCal, DiaCal
};
// Start — подрезка запущена, Trim — ждём её, Feed — подача, Blade — рез отрезка.
// Подрезка в made не считается: это обрезок заправленного конца, не отрезок.
enum class CutPh : uint8_t { Start, Trim, Feed, Blade };
// Done нет: пересчитанный диаметр показывается на экране Entry, круг повторяется
enum class DiaPh : uint8_t { Entry, Ask, Trim, Feed, Blade, Measure };
// Своя, не ui::Err: тот описывает только панель (Lcd/Keys).
// Lcd транзиентная (шина поднимется через twi::recover), Keys/Drv — нет.
enum class Fault : uint8_t { None, Lcd, Keys, Drv };

struct Job { uint32_t len = 0; uint32_t qty = 0; };

// Состояние калибровки угла. Буфер — сырой ввод по модели клеточек:
// ang.len < maxLen -> цифра дописывается, иначе игнор. Значение = clamp(буфер).
struct AngCal {
    bool     editingDown = false;
    uint16_t val         = 0;
    char     buf[4]      = "";                                           // 180 + '\0'
    uint8_t  len         = 0;
    uint32_t repAt       = 0;
    uint16_t repGap      = 400;
};

// Состояние калибровки диаметра. Значение живёт в store.d.pulley (в RAM),
// в EEPROM попадает только при совпадении замера с CAL_LENGTH_MM.
struct DiaCal {
    DiaPh ph      = DiaPh::Entry;
    float orig    = 0.0f;                                                // для отката по '<'
    bool  trimmed = false;                                               // подрезка только на первом круге
};

Mode     mode       = Mode::Splash;
CutPh    cutPh      = CutPh::Start;
Job      job;
AngCal   ang;
DiaCal   dia;
uint16_t made       = 0;
float    frac       = 0.0f;                                              // перенос дробной части микрошага
bool     paused     = false;
uint32_t tSplash    = 0;
uint32_t tFault     = 0;
bool     faultBlink = false;
Fault    fault      = Fault::None;

// Порядок пунктов = индексы в switch внутри Mode::Settings
const char* const kSetItems[] = {
    txt::BACK, txt::PULLEY, txt::ANG_DOWN, txt::ANG_UP,
    txt::TRAVEL, txt::US_MIN, txt::US_MAX, txt::USTEP
};
ui::Menu setMenu{ kSetItems, 8, 0, true };

// ---- отрисовка -------------------------------------------------------------
// Буферы 17 байт: максимум "14000MM 500\7T" = 13 знаков + '\0'.
void drawJobLine() noexcept {
    char b[17];
    char* p = b;
    p = num::putU32(p, job.len);
    p = num::putStr(p, txt::MM);
    *p++ = 'x';
    p = num::putU32(p, job.qty);
    p = num::putStr(p, txt::PCS);
    *p = 0;
    panel.line(0, b);
}

void drawCount() noexcept {
    char b[17];
    char* p = b;
    p = num::putU32(p, made);
    *p++ = '/';
    p = num::putU32(p, job.qty);
    *p = 0;
    panel.line(1, b);
}

void drawConfirm() noexcept { drawJobLine(); panel.line(1, txt::CONFIRM); }
void drawPause()   noexcept { panel.line(0, txt::PAUSE); panel.line(1, txt::CONFIRM); }

void drawFault(const char* msg) noexcept {
    panel.clear();
    panel.line(0, msg);
    panel.line(1, txt::RETRY);
}

// Только угол. Микросекунды убраны: подбирать границы можно и по углу,
// экран чище. posToUs() продолжает работать внутри writePos().
void drawAng() noexcept {
    char b[17];
    *num::putU32(b, ang.val) = 0;
    panel.line(1, b);
}

void drawCalAsk() noexcept {
    char b[17];
    char* p = b;
    p = num::putStr(p, txt::CAL);
    *p++ = ' ';
    p = num::putU32(p, cfg::CAL_LENGTH_MM);
    *p = 0;
    panel.line(0, b);
    panel.line(1, txt::CONFIRM);
}

// ---- применение настроек ---------------------------------------------------
// Драйвер мог округлить микрошаг вниз (A4988 не умеет 32). Синхронизируем
// хранилище с применённым, иначе stepsPerMm() разойдётся с железом.
void applySettings() noexcept {
    const uint8_t applied = feed.setMicrostep(store.d.microsteps);
    if (applied != 0 && applied != store.d.microsteps) {
        store.d.microsteps = applied;
        store.save();
    }
    servoDrv.setLimits(store.d.servoUsMin, store.d.servoUsMax, cfg::ANGLE_MAX);
    // posA = нож поднят (безопасно), posB = нож опущен (рез)
    servoMech.setup(store.d.angleUp, store.d.angleDown,
                    store.d.travelMs, cfg::SERVO_DWELL_MS);
    // Порядок: лимиты -> геометрия -> пересчёт хода. Если нож ещё едет,
    // setup() один оставил бы waitMs_ от старых углов.
    servoMech.resync(servoDrv);
}

void enterSettings() noexcept {
    feed.stop();
    if (cfg::MOTOR_IDLE_OFF) feed.disable();
    setMenu.index = 0;
    setMenu.dirty = true;
    mode = Mode::Settings;
}

// Протяг по УРОВНЮ клавиши, не по фронту — не залипает при отпускании.
void jogTick() noexcept {
    if (panel.down()) {
        const char h = panel.held();
        if (h == '-') { feed.startJog(-1); return; }
        if (h == '+') { feed.startJog( 1); return; }
    }
    feed.stop();
}

// Хуки блокирующего ввода. В калибровке протяг запрещён — приводы заняты.
void idleTick() noexcept { wdt::feed(); feed.poll(); servoMech.poll(servoDrv); jogTick(); }
void calTick()  noexcept { wdt::feed(); feed.poll(); servoMech.poll(servoDrv); }

// ---- партия ----------------------------------------------------------------
// Перенос дробного остатка: сумма шагов = N*L*stepsPerMm - frac_N, остаток
// всегда в пределах ±0.5 шага.
// Сверка micro=8, D=21.5 (stepsPerMm = 23.6881771): 100 мм = 2368.8177 шага;
// 5 отрезков дают 2369,2369,2368,2369,2369 = 11844 против ideal 11844.088,
// остаток 0.088 шага = 3.7 мкм == frac_5.
void nextPiece() noexcept {
    const float exact = static_cast<float>(job.len) * store.stepsPerMm() + frac;
    const int32_t rounded = static_cast<int32_t>(exact + 0.5f);
    // Ниже одного микрошага округление даёт 0: подача пропустилась бы, а рез
    // и made++ всё равно произошли бы. Достижимо при micro=1 и D>=64.
    const int32_t steps = (rounded < 1) ? 1 : rounded;
    // При упоре в минимум остаток не копим: долга, который нечем отдать, нет.
    frac = (steps == rounded) ? (exact - static_cast<float>(steps)) : 0.0f;
    feed.startMove(steps);
}

void startJob() noexcept {
    made = 0; frac = 0.0f; paused = false; cutPh = CutPh::Start;
    feed.setMicrostep(store.d.microsteps);                                 // один раз на партию
    mode = Mode::Cut;
    drawJobLine();
    drawCount();
}

void finishJob() noexcept {
    feed.stop();
    servoMech.abort(servoDrv);
    paused = false;
    cutPh = CutPh::Start;
    if (cfg::MOTOR_IDLE_OFF) feed.disable();
    mode = Mode::Confirm;
    drawConfirm();
}

// ---- калибровка угла -------------------------------------------------------
// Та же модель клеточек, что в Ui::field(). Отличие от editU32: кламп
// применяется сразу (серва едет в реальном времени), а не после приёма.
// Границы берутся из СОХРАНЁННОЙ пары: редактируя up, не пускаем за down-1.

uint16_t angLo() noexcept {
    return ang.editingDown ? static_cast<uint16_t>(store.d.angleUp + 1u) : cfg::ANGLE_MIN;
}
uint16_t angHi() noexcept {
    return ang.editingDown ? cfg::ANGLE_MAX : static_cast<uint16_t>(store.d.angleDown - 1u);
}

// Клеточки из верхней границы диапазона
uint8_t angMaxLen() noexcept { return num::maxDigitsU32(angHi()); }

void angApply() noexcept {
    servoDrv.writePos(ang.val);
    drawAng();
}

// Буфер = десятичная запись значения. Вызывается при входе и после '+/-',
// чтобы следующее 'D' удаляло цифры актуального числа, а не устаревшего набора.
// При опустошении буфера НЕ вызывается: пустой буфер должен остаться пустым,
// иначе клеточки тут же забьются обратно и набрать будет нельзя.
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
    if (ang.len >= angMaxLen()) return;                                   // клеточек нет -> игнор
    ang.buf[ang.len++] = c;
    ang.buf[ang.len]   = 0;
    uint32_t v = 0;
    if (num::parseU32(ang.buf, v)) angSet(v);
}

void angBackspace() noexcept {
    if (ang.len == 0) return;                                             // удалять нечего -> игнор
    ang.buf[--ang.len] = 0;
    if (ang.len == 0) { drawAng(); return; }                              // пусто: значение не меняем
    uint32_t v = 0;
    if (num::parseU32(ang.buf, v)) angSet(v);
}

void enterAngleCal(bool editingDown) noexcept {
    feed.stop();
    if (cfg::MOTOR_IDLE_OFF) feed.disable();
    servoMech.park(servoDrv);                                             // снять активную фазу
    ang.editingDown = editingDown;
    ang.val    = editingDown ? store.d.angleDown : store.d.angleUp;
    ang.repAt  = millis();
    ang.repGap = 400;
    angSyncBuf();                                                         // буфер = предустановленное значение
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
    servoMech.park(servoDrv);                                             // при отмене — к сохранённому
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
    dia.ph      = DiaPh::Entry;
    dia.trimmed = false;
    mode = Mode::DiaCal;
}

void exitDiaCal(bool save) noexcept {
    feed.stop();
    if (save) store.save();                                              // диаметр уже в store.d.pulley
    else      store.d.pulley = dia.orig;                                 // откат всех кругов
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
    if (e == ui::Err::Lcd) { fault = Fault::Lcd;  drawFault(txt::ERR_LCD); return false; }
    if (e != ui::Err::Ok)  { fault = Fault::Keys; drawFault(txt::ERR_KPD); return false; }

    if (feed.begin(cfg::MOTOR_RPM, store.d.microsteps) != gpio::Err::Ok) {
        fault = Fault::Drv; drawFault(txt::ERR_DRV); return false;
    }
    if (servoDrv.begin(store.d.servoUsMin, store.d.servoUsMax, cfg::ANGLE_MAX) != gpio::Err::Ok) {
        fault = Fault::Drv; drawFault(txt::ERR_DRV); return false;
    }
    fault = Fault::None;

    applySettings();
    servoMech.park(servoDrv);

    panel.clear();
    panel.line(0, txt::TITLE);
    panel.line(1, version::BUILD);
    if (store.restored)            panel.line(1, txt::ERR_EE);
    else if (wdt::watchdogReset()) panel.line(1, txt::ERR_WDT);
    return true;
}

} // anonymous namespace

void setup() {
    if (!initAll()) mode = Mode::Fault;
    tSplash = millis();
    tFault  = millis();
    wdt::enable(WDTO_2S);                                                  // после блокирующих задержек
}

void loop() {
    wdt::feed();
    panel.poll();
    feed.poll();
    servoMech.poll(servoDrv);                                              // нож доезжает в любом режиме

    const char k = panel.key();
    const ui::BackKey::Ev be = panel.backEvent();

    // Длинное '<' — только из рабочих экранов. В резке и внутри калибровки
    // запрещено: случайное удержание не должно ронять станок в меню.
    const bool canSettings = (mode == Mode::Length || mode == Mode::Quantity ||
                              mode == Mode::Confirm);
    if (be == ui::BackKey::Ev::Long && canSettings) { enterSettings(); return; }

    if (mode == Mode::Settings || mode == Mode::Confirm) jogTick();

    switch (mode) {

    case Mode::Splash:
        if (k == '>' || millis() - tSplash >= cfg::SPLASH_MS) {
            job.len = 0; job.qty = 0;
            mode = Mode::Length;
        }
        break;

    case Mode::Settings: {
        const int8_t s = panel.menu(setMenu, txt::SETTINGS, k);
        if (s < 0) break;
        if (s == 0) {                                                      // НАЗАД -> режим РАБОТА
            job.len = 0; job.qty = 0;
            feed.stop();                                                   // до disable: иначе STEP на выключенном EN
            if (cfg::MOTOR_IDLE_OFF) feed.disable();
            mode = Mode::Length;
            break;
        }
        if (s == 1) { enterDiaCal();        break; }
        if (s == 2) { enterAngleCal(true);  break; }
        if (s == 3) { enterAngleCal(false); break; }

        bool ok = false;
        bool servoChanged = false;
        switch (s) {
        case 4: {                                                          // время полного хода
            uint32_t v = store.d.travelMs;
            if (panel.editU32(txt::TRAVEL, v, cfg::SERVO_TIME_MIN, cfg::SERVO_TIME_MAX,
                              idleTick) == ui::Edit::Ok) {
                store.d.travelMs = static_cast<uint16_t>(v); ok = true;
            }
            break;
        }
        case 5: {                                                          // нижняя граница импульса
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
        case 6: {                                                          // верхняя граница импульса
            uint32_t v = store.d.servoUsMax;
            const uint32_t lo = static_cast<uint32_t>(store.d.servoUsMin) + cfg::SERVO_US_SPAN_MIN;
            if (panel.editU32(txt::US_MAX, v, lo, cfg::SERVO_US_LIMIT_MAX,
                              idleTick) == ui::Edit::Ok) {
                store.d.servoUsMax = static_cast<uint16_t>(v); ok = true; servoChanged = true;
            }
            break;
        }
        case 7: {                                                          // предел даёт чип, не cfg
            uint32_t v = store.d.microsteps;
            if (panel.editU32(txt::USTEP, v, cfg::MICROSTEP_MIN, feed.maxUstep(),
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
        break;
    }

    case Mode::Length: {
        const ui::Edit r = panel.editU32(txt::LENGTH, job.len,
                                         cfg::LENGTH_MIN, cfg::LENGTH_MAX, idleTick, true);
        if (r == ui::Edit::Ok)         mode = Mode::Quantity;
        else if (r == ui::Edit::Setup) enterSettings();
        // Cancel: остаёмся, поле откроется заново пустым (назад идти некуда)
        break;
    }

    case Mode::Quantity: {
        const ui::Edit r = panel.editU32(txt::QTY, job.qty,
                                         cfg::QUANTITY_MIN, cfg::QUANTITY_MAX, idleTick, true);
        if (r == ui::Edit::Ok)         { mode = Mode::Confirm; drawConfirm(); }
        else if (r == ui::Edit::Setup) enterSettings();
        else                           mode = Mode::Length;
        break;
    }

    case Mode::Confirm:
        // !busy(): после finishJob нож может ещё ехать вверх. Старт в этом
        // окне вернул бы false из startCycle и отрезок ушёл бы немашеным.
        if (k == '>' && !servoMech.busy()) startJob();
        else if (be == ui::BackKey::Ev::Short) {
            job.len = 0; job.qty = 0;
            mode = Mode::Length;
        }
        break;

    case Mode::Cut:
        if (paused) {
            if (k == '>') {
                feed.resume();
                paused = false;
                drawJobLine();
                drawCount();
            } else if (be == ui::BackKey::Ev::Short) {
                finishJob();
            }
            break;
        }
        // Прерывание разрешено везде кроме фазы реза: нож обязан дойти.
        if (be == ui::BackKey::Ev::Short && cutPh != CutPh::Blade) { finishJob(); break; }

        if (cutPh == CutPh::Start) {
            // Подрезка: цикл ножа БЕЗ подачи. Заправленный конец выступает за
            // лезвие — срезаем, чтобы первый отрезок мерился от ровного торца.
            if (servoMech.startCycle(servoDrv)) cutPh = CutPh::Trim;
        } else if (cutPh == CutPh::Trim) {
            if (!servoMech.busy()) { nextPiece(); cutPh = CutPh::Feed; }
        } else if (cutPh == CutPh::Feed) {
            // Пауза только пока реально идём: при ожидании ножа feed уже Idle.
            if (k == '>' && feed.active()) { feed.pause(); paused = true; drawPause(); break; }
            if (!feed.active()) {
                // Возврат false = нож ещё едет, остаёмся и пробуем снова.
                if (servoMech.startCycle(servoDrv)) cutPh = CutPh::Blade;
            }
        } else {                                                           // CutPh::Blade
            if (!servoMech.busy()) {
                ++made;
                drawCount();
                if (made >= job.qty) finishJob();
                else { nextPiece(); cutPh = CutPh::Feed; }
            }
        }
        break;

    // ---- калибровка угла: значение живое, серва следует за ним -------------
    case Mode::AngleCal:
        if (k == '>') { exitAngleCal(true);  break; }
        if (be == ui::BackKey::Ev::Short) { exitAngleCal(false); break; }
        if (k == 'D') { angBackspace(); break; }
        if (k >= '0' && k <= '9') { angDigit(k); break; }
        if (k == '+') { angStep(+1); ang.repAt = millis(); ang.repGap = 400; break; }
        if (k == '-') { angStep(-1); ang.repAt = millis(); ang.repGap = 400; break; }
        if (panel.down()) {                                                // автоповтор при удержании
            const char h = panel.held();
            if ((h == '+' || h == '-') && millis() - ang.repAt >= ang.repGap) {
                angStep(h == '+' ? +1 : -1);
                ang.repAt  = millis();
                ang.repGap = 120;
            }
        }
        break;

    // ---- калибровка диаметра: круг до совпадения замера с CAL_LENGTH_MM ----
    case Mode::DiaCal:
        switch (dia.ph) {
        case DiaPh::Entry: {
            // Здесь показывается и исходный, и пересчитанный диаметр.
            // Буфер предзаполнен -> клеточки заняты, для набора освободить 'D'.
            const ui::Edit r = panel.editFloat(txt::PULLEY, store.d.pulley,
                                               cfg::PULLEY_MIN, cfg::PULLEY_MAX, calTick);
            if (r == ui::Edit::Ok) { dia.ph = DiaPh::Ask; drawCalAsk(); }
            else                   { exitDiaCal(false); }
            break;
        }
        case DiaPh::Ask:
            if (k == '>') {
                // Подрезка нужна только раз: после реза торец уже ровный.
                if (dia.trimmed) { calFeed(); dia.ph = DiaPh::Feed; }
                else if (servoMech.startCycle(servoDrv)) dia.ph = DiaPh::Trim;
            } else if (be == ui::BackKey::Ev::Short) {
                dia.ph = DiaPh::Entry;
            }
            break;
        case DiaPh::Trim:
            if (be == ui::BackKey::Ev::Short) { exitDiaCal(false); break; }
            if (!servoMech.busy()) { dia.trimmed = true; calFeed(); dia.ph = DiaPh::Feed; }
            break;
        case DiaPh::Feed:
            if (be == ui::BackKey::Ev::Short) { exitDiaCal(false); break; }
            if (!feed.active()) {
                if (servoMech.startCycle(servoDrv)) dia.ph = DiaPh::Blade;
            }
            break;
        case DiaPh::Blade:
            if (!servoMech.busy()) dia.ph = DiaPh::Measure;
            break;
        case DiaPh::Measure: {
            // Нижняя граница = 0 намеренно: editU32 при пустом буфере возвращает
            // именно её. И пустой ввод, и явный '0' дают m == 0 -> фаза не
            // меняется, тот же экран спрашивается снова, пока не введут замер.
            // Выход из круга — '<' (отмена всей калибровки).
            uint32_t m = 0;
            const ui::Edit r = panel.editU32(txt::MEASURE, m, 0, cfg::CAL_MEAS_MAX,
                                             calTick, true);
            if (r != ui::Edit::Ok) { exitDiaCal(false); break; }
            if (m == 0) break;                                             // вопрос по кругу
            // Совпало с эталоном — диаметр верен, пишем в EEPROM и выходим
            if (m == cfg::CAL_LENGTH_MM) { exitDiaCal(true); break; }
            // Иначе пересчёт и новый круг. Кламп в допустимый диапазон:
            // значение видно на экране Entry ДО любого движения, есть '<'.
            const float d = store.d.pulley * static_cast<float>(m) /
                            static_cast<float>(cfg::CAL_LENGTH_MM);
            store.d.pulley = num::clamp<float>(d, cfg::PULLEY_MIN, cfg::PULLEY_MAX);
            dia.ph = DiaPh::Entry;
            break;
        }
        default:
            exitDiaCal(false);
            break;
        }
        break;

    case Mode::Fault:
        // Ручной повтор в приоритете; иначе двойной initAll за одну итерацию.
        if (k == '>') {
            if (initAll()) { mode = Mode::Splash; tSplash = millis(); }
            break;
        }
        // Автоповтор только для шины: она поднимается через twi::recover().
        // Ошибка пина конфигурационная, сама не исчезнет.
        if (millis() - tFault >= cfg::FAULT_RETRY_MS) {
            tFault = millis();
            faultBlink = !faultBlink;
            panel.backlight(faultBlink);
            if (fault == Fault::Lcd && initAll()) { mode = Mode::Splash; tSplash = millis(); }
        }
        break;

    default:
        mode = Mode::Length;
        break;
    }
}