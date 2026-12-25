// Config.h /////////////////////////////////////////////////////////////////////
//// CUTER 5.XX — конфигурация. Все константы в namespace cfg (gnu++11). ////////
////                                                                           //
//// Здесь только числа и пины. Логика — в модулях, тексты — в Texts.h.        //
//// Меняешь механику или разводку — правишь этот файл, остальное не трогаешь. //
/////////////////////////////////////////////////////////////////////////////////
#pragma once
#include <Arduino.h>
#include "Version.h"

namespace cfg {

// СИСТЕМА //////////////////////////////////////////////////////////////////////
constexpr const char* APP_VERSION     = version::BUILD;                    // "ГГ.ММДД.ЧЧММ"
constexpr uint8_t     APP_VERSION_LEN = version::BUILD_LEN;                // 8..12 знаков
constexpr uint16_t    SPLASH_MS       = 1500;                              // Заставка при старте
constexpr uint16_t    FAULT_RETRY_MS  = 1000;                              // Повтор подъёма шины при аварии

// ДРАЙВЕР ШАГОВОГО ДВИГАТЕЛЯ ///////////////////////////////////////////////////
//// Полярность ENABLE активный LOW у A4988 и DRV8825. EN подтянуть 10к к +5V: //
//// на сбросе МК драйвер должен быть выключен, пока пины высокоимпедансные.   //
constexpr uint8_t  PIN_STEP   = 7;
constexpr uint8_t  PIN_DIR    = 8;
constexpr uint8_t  PIN_EN     = 6;
constexpr uint8_t  PIN_MS1    = 11;                                         // MS1 / M0
constexpr uint8_t  PIN_MS2    = 12;                                         // MS2 / M1
constexpr uint8_t  PIN_MS3    = 13;                                         // MS3 / M2 (TMC: не используется)
constexpr uint8_t  EN_ACTIVE  = LOW;

constexpr uint16_t MOTOR_STEPS    = 200;                                   // Шагов на оборот, 1.8°
constexpr uint16_t MOTOR_RPM      = 200;                                   // Рабочая скорость протяга
constexpr uint16_t MOTOR_ACCEL    = 1000;                                  // Полных шагов/с²
constexpr uint16_t MOTOR_DECEL    = 1000;
//// Предел разгона задаётся сцеплением провода с валами, а не моментом мотора.//
//// Слишком большой accel -> проскок -> отрезки короче заданных.              //
constexpr uint8_t  MICROSTEP_DEF  = 8;
constexpr uint8_t  MICROSTEP_MIN  = 1;
constexpr uint8_t  MICROSTEP_MAX  = 32;                                    // Потолок UI; чип режет до своего
constexpr uint16_t JOG_RPM        = 35;                                    // Ручной протяг ~17 мм/с
constexpr uint8_t  STEP_PULSE_US  = 2;                                     // A4988 минимум 1 мкс, берём 2
constexpr uint8_t  STEP_WAKE_MS   = 1;                                     // ENABLE -> первый STEP
constexpr bool     MOTOR_IDLE_OFF = true;                                  // Гасить драйвер в простое

// СЕРВА (Timer1) ///////////////////////////////////////////////////////////////
//// Только D9 (OC1A) или D10 (OC1B). Timer1 занят сервой целиком.             //
//// D9 свободен после переноса строки клавиатуры на D6 — второй канал можно.  //
constexpr uint8_t  PIN_SERVO      = 10;
constexpr uint16_t SERVO_PERIOD_US= 20000;                                 // 50 Гц
//// Границы импульса — ДЕФОЛТЫ. Реальные в EEPROM, правятся из меню:          //
//// у MG996R разброс от экземпляра к экземпляру, ищется замером.              //
//// НЕ ставить 1000/2000: это половина хода, нож не будет дорезать.           //
constexpr uint16_t SERVO_US_DEF_MIN = 540;
constexpr uint16_t SERVO_US_DEF_MAX = 2400;
constexpr uint16_t SERVO_US_LIMIT_MIN = 400;                               // Границы калибровки
constexpr uint16_t SERVO_US_LIMIT_MAX = 2600;
constexpr uint16_t SERVO_US_SPAN_MIN  = 200;                               // Минимальный размах max-min

constexpr uint8_t  ANGLE_MIN      = 0;
constexpr uint8_t  ANGLE_MAX      = 180;
constexpr uint8_t  ANGLE_UP_DEF   = 124;                                   // Нож поднят
constexpr uint8_t  ANGLE_DOWN_DEF = 148;                                   // Нож опущен
constexpr uint16_t SERVO_TIME_DEF = 500;                                   // мс на полный ход
//// MG996R: 0.17 с/60° @4.8В -> 24° = 68 мс БЕЗ нагрузки. Под нагрузкой       //
//// 80..100 мс. При 500 расчётные 66 мс были меньше паспортных — нож не       //
//// успевал подняться, провод цеплялся. Рабочее значение 750 (100 мс).       //
constexpr uint16_t SERVO_TIME_MIN = 100;
constexpr uint16_t SERVO_TIME_MAX = 2500;
constexpr uint16_t SERVO_MIN_MS   = 5;                                     // Пол фазы хода
constexpr uint16_t SERVO_DWELL_MS = 40;                                    // Выдержка в нижней точке на срез
constexpr bool     SERVO_DETACH_IDLE = false;                              // PWM не снимать: attach до 20 мс

// МЕХАНИКА И ЗАДАНИЕ ///////////////////////////////////////////////////////////
//// Два вала Ø21.5, провод идёт прямо между ними. Подача за оборот = π*D.     //
//// Диаметр провода в формулу НЕ входит: контакт на радиусе вала.            //
constexpr float    PULLEY_DEF   = 21.5f;
constexpr float    PULLEY_MIN   = 5.0f;
constexpr float    PULLEY_MAX   = 70.0f;
constexpr uint32_t LENGTH_MIN   = 1;                                       // мм
constexpr uint32_t LENGTH_MAX   = 14000;
constexpr uint32_t QUANTITY_MIN = 1;
constexpr uint32_t QUANTITY_MAX = 500;

// КАЛИБРОВКА ///////////////////////////////////////////////////////////////////
//// Прогон CAL_LENGTH_MM с текущим диаметром, замер фактической длины,        //
//// пересчёт D_new = D_used * L_measured / CAL_LENGTH. Сходится за один проход.//
//// Мерить ВЫПРЯМЛЕННЫМ проводом: с бухты он лежит дугой, рулетка по хорде    //
//// занижает на единицы мм на метр — это и есть источник разброса ~1%.        //
//// Калибровать на том сечении, которым будешь резать.                        //
constexpr uint32_t CAL_LENGTH_MM = 1000;                                   // Длина калибровочного прогона
constexpr uint32_t CAL_MEAS_MIN  = 1;                                      // Пустое поле -> 1 -> результат вне
constexpr uint32_t CAL_MEAS_MAX  = CAL_LENGTH_MM * 2;                      // диапазона -> отказ, а не тихая порча


//// Частота ОБЩАЯ для всей шины, не только для LCD: на ней же AS5600.        //
//// Нужны внешние подтяжки 4.7к к VCC на SDA и SCL.                          //
constexpr uint32_t I2C_BUS_HZ  = 400000UL;

// ДИСПЛЕЙ //////////////////////////////////////////////////////////////////////
constexpr uint8_t  LCD_ADDR    = 0x27;
constexpr uint8_t  LCD_COLS    = 16;
constexpr uint8_t  LCD_ROWS    = 2;
//// Busy-flag через PCF8574 стоит ~440 мкс против 40 мкс задержки. На I2C     //
//// проигрыш в 11 раз. Флаг для параллельного подключения.                    //
constexpr bool     LCD_USE_BUSY = false;

// Знакогенератор: коды 1..7. Код 0 не используем — '\0' обрывает строку.
constexpr uint8_t GLYPHS[7][8] = {
    {0b11111,0b10000,0b10000,0b10000,0b10000,0b10000,0b10000,0b00000},    // Г \1
    {0b00111,0b01001,0b01001,0b01001,0b01001,0b01001,0b11111,0b10001},    // Д \2
    {0b10001,0b10001,0b10011,0b10101,0b11001,0b10001,0b10001,0b00000},    // И \3
    {0b00011,0b00101,0b01001,0b01001,0b01001,0b01001,0b10001,0b00000},    // Л \4
    {0b11111,0b10001,0b10001,0b10001,0b10001,0b10001,0b10001,0b00000},    // П \5
    {0b10001,0b10001,0b10001,0b01111,0b00001,0b00001,0b00001,0b00000},    // Ч \6
    {0b10101,0b10101,0b10101,0b10101,0b10101,0b10101,0b11111,0b00000},    // Ш \7
};

// КЛАВИАТУРА ///////////////////////////////////////////////////////////////////
//// Строки — входы с подтяжкой, столбцы — выходы, активный уровень LOW.       //
//// D9 освобождён под второй канал PWM. D13=SCK, D11=MOSI, D12=MISO заняты    //
//// строками: прошивка через USB-загрузчик не affected, через ICSP — снимать  //
//// шлейф клавиатуры.                                                         //
constexpr uint8_t KPD_ROWS = 4;
constexpr uint8_t KPD_COLS = 4;
constexpr uint8_t KPD_ROW_PINS[KPD_ROWS] = {5, 4, 3, 2};
constexpr uint8_t KPD_COL_PINS[KPD_COLS] = {14, 15, 16, 17};               // A0 A1 A2 A4
//// D=DEL(backspace), -/+ = протяг или подстройка угла, '.' = точка,          //
//// '<' = НАЗАД/ОТМЕНА (длинное = НАСТРОЙКИ), '>' = ВЫБОР/СТАРТ/СОХРАНИТЬ     //
constexpr char KPD_MAP[KPD_ROWS][KPD_COLS] = {
    { '1', '2', '3', '-' },
    { '4', '5', '6', '+' },
    { '7', '8', '9', 'D' },
    { '.', '0', '<', '>' }
};
constexpr uint8_t  KPD_DEBOUNCE_MS = 25;
constexpr uint16_t KPD_HOLD_MS     = 800;                                  // Порог длинного нажатия '<'

// EEPROM ///////////////////////////////////////////////////////////////////////
//// Раскладка Settings::Data изменилась — ключ поднят, старые данные          //
//// отсекутся по сигнатуре. 0x5B пропущен (отклонённая версия с таблицей).    //
constexpr uint8_t EE_KEY  = 0x5B;
constexpr uint8_t EE_ADDR = 0;

// ПРОВЕРКИ СОГЛАСОВАННОСТИ /////////////////////////////////////////////////////
//// Индексация constexpr-массива — константное выражение, считается при       //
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
static_assert(ANGLE_UP_DEF < ANGLE_DOWN_DEF, "нож обязан ходить вниз");
static_assert(SERVO_US_DEF_MIN + SERVO_US_SPAN_MIN <= SERVO_US_DEF_MAX,
              "размах импульса меньше минимального");
static_assert(MOTOR_ACCEL > 0 && MOTOR_DECEL > 0, "нулевое ускорение: деление на ноль");
static_assert(LENGTH_MIN < LENGTH_MAX && QUANTITY_MIN < QUANTITY_MAX, "вывернутый диапазон");
static_assert(CAL_MEAS_MIN < CAL_LENGTH_MM && CAL_LENGTH_MM < CAL_MEAS_MAX,
              "калибровочная длина вне границ замера");

} // namespace cfg //