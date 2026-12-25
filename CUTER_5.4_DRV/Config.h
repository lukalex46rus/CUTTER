// Config.h ////////////////////////////////////////////////////////////////////
//// CUTER_5.XX_DRV — конфигурация. Все константы в namespace cfg (gnu++11). ///////
////                                                                          //
//// Здесь только числа и пины. Логика — в модулях, тексты — в UiTexts.h.     //
//// Меняешь механику или разводку — правишь этот файл, остальное не трогаешь.//
////                                                                          //
//// КАРТА ПИНОВ ARDUINO NANO (ATmega328P):                                   //
////   D0  RX        свободен (USB/загрузчик)                                 //
////   D1  TX        свободен (USB/загрузчик)                                 //
////   D2            клавиатура, строка 3                                     //
////   D3            клавиатура, строка 2                                     //
////   D4            клавиатура, строка 1                                     //
////   D5            клавиатура, строка 0                                     //
////   D6  EN        драйвер, активный LOW                                    //
////   D7  STEP      драйвер                                                  //
////   D8  DIR       драйвер                                                  //
////   D9            свободен                                                 //
////   D10 SERVO     нож, Timer1 OC1B                                         //
////   D11 MS1       драйвер (M0)                                             //
////   D12 MS2       драйвер (M1)                                             //
////   D13 MS3       драйвер (M2)                                             //
////   A0            клавиатура, столбец 0                                    //
////   A1            клавиатура, столбец 1                                    //
////   A2            клавиатура, столбец 2                                    //
////   A3            клавиатура, столбец 3                                    //
////   A4  SDA       I2C: LCD 0x27, AS5600 0x36 (отложен)                     //
////   A5  SCL       I2C                                                      //
////                                                                          //
//// Прошивка через USB-загрузчик работает как обычно. Через ICSP (USBasp) —  //
//// снять шлейф MS-пинов (D11/D12/D13 = MOSI/MISO/SCK).                      //
////                                                                          //
//// Подтяжка EN 10к к +5V обязательна и теперь идёт на D6: при сбросе МК     //
//// пины высокоимпедансные, драйвер должен быть выключен.                    //
////////////////////////////////////////////////////////////////////////////////
#pragma once
#include <Arduino.h>
#include "Version.h"

namespace cfg {

// СИСТЕМА /////////////////////////////////////////////////////////////////////
constexpr const char* APP_VERSION     = version::BUILD;                       // "ГГ.ММДД.ЧЧММ"
constexpr uint8_t     APP_VERSION_LEN = version::BUILD_LEN;                   // 8..12 знаков
constexpr uint16_t    SPLASH_MS       = 1500;                                 // Заставка при старте
constexpr uint16_t    FAULT_RETRY_MS  = 1000;                                 // Повтор подъёма шины при аварии

// ДРАЙВЕР ШАГОВОГО ДВИГАТЕЛЯ — A4988 / DRV8825 (StepStick) ////////////////////

//// Полярность ENABLE активный LOW у A4988 и DRV8825. EN подтянуть 10к к +5V://
//// на сбросе МК драйвер должен быть выключен, пока пины высокоимпедансные.  //

//// MS1/MS2/MS3 — перемычки микрошага. A4988: 000..111 (5 комбинаций),       //
//// DRV8825: 000..101 (6 комбинаций). Таблица — в StepperModules.h.          //

//// D11/D12/D13 заняты MS-пинами (SPI). Прошивка через USB-загрузчик работает//
//// как обычно; через ICSP (USBasp) — снять шлейф           .                //
constexpr uint8_t  PIN_STEP   = 7;
constexpr uint8_t  PIN_DIR    = 8;
constexpr uint8_t  PIN_EN     = 6;
constexpr uint8_t  PIN_MS1    = 11;                                           // MS1 (SCK)
constexpr uint8_t  PIN_MS2    = 12;                                           // MS2 (MISO)
constexpr uint8_t  PIN_MS3    = 13;                                           // MS3 (MOSI)

constexpr uint16_t MOTOR_STEPS    = 200;                                      // Шагов на оборот, 1.8°
constexpr uint16_t MOTOR_RPM      = 200;                                      // Рабочая скорость протяга
constexpr uint16_t MOTOR_ACCEL    = 1000;                                     // Полных шагов/с²
constexpr uint16_t MOTOR_DECEL    = 1000;
//// Предел разгона задаётся сцеплением провода с валами, а не моментом мотора//
//// Слишком большой accel -> проскок -> отрезки короче заданных.             //
constexpr uint8_t  MICROSTEP_DEF  = 8;
constexpr uint8_t  MICROSTEP_MIN  = 1;
constexpr uint8_t  MICROSTEP_MAX  = 32;                                       // Потолок UI; чип режет до своего
constexpr uint16_t JOG_RPM        = 35;                                       // Ручной протяг ~17 мм/с
constexpr bool     MOTOR_IDLE_OFF = true;                                     // Гасить драйвер в простое

// СЕРВА (Timer1) //////////////////////////////////////////////////////////////
//// Только D9 (OC1A) или D10 (OC1B). D9 свободен — второй канал можно.       //
constexpr uint8_t  PIN_SERVO      = 10;
constexpr uint16_t SERVO_PERIOD_US= 20000;                                    // 50 Гц
//// Границы импульса — ДЕФОЛТЫ. Реальные в EEPROM, правятся из меню:         //
//// у MG996R разброс от экземпляра к экземпляру, ищется замером.             //
//// НЕ ставить 1000/2000: это половина хода, нож не будет дорезать.          //
constexpr uint16_t SERVO_US_DEF_MIN = 540;
constexpr uint16_t SERVO_US_DEF_MAX = 2400;
constexpr uint16_t SERVO_US_LIMIT_MIN = 400;                                  // Границы калибровки
constexpr uint16_t SERVO_US_LIMIT_MAX = 2600;
constexpr uint16_t SERVO_US_SPAN_MIN  = 200;                                  // Минимальный размах max-min

constexpr uint8_t  ANGLE_MIN      = 0;
constexpr uint8_t  ANGLE_MAX      = 180;
constexpr uint8_t  ANGLE_UP_DEF   = 124;                                      // Нож поднят
constexpr uint8_t  ANGLE_DOWN_DEF = 148;                                      // Нож опущен
constexpr uint16_t SERVO_TIME_DEF = 500;                                      // мс на полный ход
//// MG996R: 0.17 с/60° @4.8В -> 24° = 68 мс БЕЗ нагрузки. Под нагрузкой      //
//// 80..100 мс. При 500 расчётные 66 мс были меньше паспортных — нож не      //
//// успевал подняться, провод цеплялся. Рабочее значение 750 (100 мс).       //
constexpr uint16_t SERVO_TIME_MIN = 100;
constexpr uint16_t SERVO_TIME_MAX = 2500;
constexpr uint16_t SERVO_MIN_MS   = 5;                                        // Пол фазы хода
constexpr uint16_t SERVO_DWELL_MS = 40;                                       // Выдержка в нижней точке на срез
constexpr bool     SERVO_DETACH_IDLE = false;                                 // PWM не снимать: attach до 20 мс

// МЕХАНИКА И ЗАДАНИЕ //////////////////////////////////////////////////////////
//// Два вала Ø21.5, провод идёт прямо между ними. Подача за оборот = π*D.    //
//// Диаметр провода в формулу НЕ входит: контакт на радиусе вала.            //
constexpr float    PULLEY_DEF   = 21.5f;
constexpr float    PULLEY_MIN   = 5.0f;
constexpr float    PULLEY_MAX   = 70.0f;
constexpr uint32_t LENGTH_MIN   = 1;                                          // мм
constexpr uint32_t LENGTH_MAX   = 14000;
constexpr uint32_t QUANTITY_MIN = 1;
constexpr uint32_t QUANTITY_MAX = 500;

// КАЛИБРОВКА //////////////////////////////////////////////////////////////////
//// Прогон CAL_LENGTH_MM с текущим диаметром, замер фактической длины,       //
//// пересчёт D_new = D_used * L_measured / CAL_LENGTH. ......................//
//// Мерить ВЫПРЯМЛЕННЫМ проводом: с бухты он лежит дугой, рулетка по хорде   //
//// занижает на единицы мм на метр — это и есть источник разброса ~1%.       //
//// Калибровать на том сечении, которым будешь резать.                       //
constexpr uint32_t CAL_LENGTH_MM = 1000;
constexpr uint32_t CAL_MEAS_MIN  = 0;                                         // 0 = «пусто/не готов» (см. handleDiaCal)
constexpr uint32_t CAL_MEAS_MAX  = CAL_LENGTH_MM * 2;

//// Частота ОБЩАЯ для всей шины, не только для LCD: на ней же AS5600.        //
//// Нужны внешние подтяжки 4.7к к VCC на SDA и SCL.                          //
constexpr uint32_t I2C_BUS_HZ  = 400000UL;

// ДИСПЛЕЙ /////////////////////////////////////////////////////////////////////
constexpr uint8_t  LCD_ADDR    = 0x27;
constexpr uint8_t  LCD_COLS    = 16;
constexpr uint8_t  LCD_ROWS    = 2;

//// Busy-flag через PCF8574 стоит ~440 мкс против 40 мкс задержки. На I2C    //
//// проигрыш в 11 раз. Флаг для параллельного подключения.                   //
constexpr bool     LCD_USE_BUSY = false;

// КЛАВИАТУРА //////////////////////////////////////////////////////////////////
//// Строки — входы с подтяжкой, столбцы — выходы, активный уровень LOW.      //
//// Раскладка не менялась: D2..D5 строки, A0..A3 столбцы.                    //
constexpr uint8_t KPD_ROWS = 4;
constexpr uint8_t KPD_COLS = 4;
constexpr uint8_t KPD_ROW_PINS[KPD_ROWS] = {5, 4, 3, 2};                      // строки 0..3
constexpr uint8_t KPD_COL_PINS[KPD_COLS] = {14, 15, 16, 17};                  // A0 A1 A2 A3
//// D=DEL(backspace), -/+ = протяг или подстройка угла, '.' = точка,         //
//// '<' = НАЗАД/ОТМЕНА (длинное = НАСТРОЙКИ), '>' = ВЫБОР/СТАРТ/СОХРАНИТЬ    //
constexpr char KPD_MAP[KPD_ROWS][KPD_COLS] = {
    { '1', '2', '3', '-' },
    { '4', '5', '6', '+' },
    { '7', '8', '9', 'D' },
    { '.', '0', '<', '>' }
};
constexpr uint8_t  KPD_DEBOUNCE_MS = 25;
constexpr uint16_t KPD_HOLD_MS     = 800;                                     // Порог длинного нажатия '<'
//// Автоповтор '+'/'-' в калибровке угла. FIRST — задержка до первого повтора,//
//// STEP — период дальнейших (не частота: 120 мс = ~8 повторов/с).           //
constexpr uint16_t ANG_REP_FIRST_MS = 400;
constexpr uint16_t ANG_REP_STEP_MS  = 120;

// EEPROM //////////////////////////////////////////////////////////////////////
//// Раскладка Settings::Data не менялась относительно 5.31 — ключ 0x5B     //
//// оставлен, калибровка (диаметр, углы, ход, границы импульса) сохраняется.//
constexpr uint8_t EE_KEY  = 0x5B;
constexpr uint8_t EE_ADDR = 0;

// ПРОВЕРКИ СОГЛАСОВАННОСТИ ////////////////////////////////////////////////////
//// Индексация constexpr-массива — константное выражение, считается при      //
//// компиляции. Ноль flash, ноль RAM.                                        //
constexpr bool pinInArray(uint8_t p, const uint8_t* a, uint8_t n) noexcept {
    return n == 0 ? false : (a[0] == p) || pinInArray(p, a + 1, static_cast<uint8_t>(n - 1));
}
constexpr bool pinIsKeypad(uint8_t p) noexcept {
    return pinInArray(p, KPD_ROW_PINS, KPD_ROWS) || pinInArray(p, KPD_COL_PINS, KPD_COLS);
}

static_assert(!pinIsKeypad(PIN_SERVO), "PIN_SERVO совпадает с пином клавиатуры");
static_assert(!pinIsKeypad(PIN_STEP) && !pinIsKeypad(PIN_DIR) && !pinIsKeypad(PIN_EN),
              "пины STEP/DIR/EN совпадают с клавиатурой");
static_assert(!pinIsKeypad(PIN_MS1) && !pinIsKeypad(PIN_MS2) && !pinIsKeypad(PIN_MS3),
              "пины MS1..MS3 совпадают с клавиатурой");
static_assert(PIN_SERVO != PIN_STEP && PIN_SERVO != PIN_DIR && PIN_SERVO != PIN_EN,
              "PIN_SERVO конфликтует с шаговиком");
static_assert(PIN_MS1 != PIN_MS2 && PIN_MS1 != PIN_MS3 && PIN_MS2 != PIN_MS3,
              "пины MS1..MS3 должны быть различны");
static_assert(ANGLE_UP_DEF < ANGLE_DOWN_DEF, "нож обязан ходить вниз");
static_assert(SERVO_US_DEF_MIN + SERVO_US_SPAN_MIN <= SERVO_US_DEF_MAX,
              "размах импульса меньше минимального");
static_assert(MOTOR_ACCEL > 0 && MOTOR_DECEL > 0, "нулевое ускорение: деление на ноль");
static_assert(LENGTH_MIN < LENGTH_MAX && QUANTITY_MIN < QUANTITY_MAX, "вывернутый диапазон");
static_assert(CAL_MEAS_MIN < CAL_LENGTH_MM && CAL_LENGTH_MM < CAL_MEAS_MAX,
              "калибровочная длина вне границ замера");
static_assert(MICROSTEP_MIN <= MICROSTEP_DEF && MICROSTEP_DEF <= MICROSTEP_MAX,
              "микрошаг по умолчанию вне диапазона");

} // namespace cfg //