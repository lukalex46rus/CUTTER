// Config.h /////////////////////////////////////////////////////////////////////
//// CUTER 5.XX — конфигурация. Все константы в namespace cfg (gnu++11). ////////
////                                                                           //
//// Здесь только числа и пины. Логика — в модулях, тексты — в UiTexts.h.       //
//// Меняешь механику или разводку — правишь этот файл, остальное не трогаешь. //
////                                                                           //
//// КАРТА ПИНОВ ARDUINO NANO (ATmega328P):                                    //
////   D0  RX        свободен (USB/загрузчик)                                  //
////   D1  TX        свободен (USB/загрузчик)                                  //
////   D2            клавиатура, строка 3                                      //
////   D3            клавиатура, строка 2                                      //
////   D4            клавиатура, строка 1                                      //
////   D5            клавиатура, строка 0                                      //
////   D6  EN        драйвер, активный LOW                                     //
////   D7  STEP      драйвер                                                   //
////   D8  DIR       драйвер                                                   //
////   D9  PDN_UART  TMC, однопроводный полудуплекс                            //
////   D10 SERVO     нож, Timer1 OC1B                                          //
////   D11           свободен (MOSI)                                           //
////   D12           свободен (MISO)                                           //
////   D13           свободен (SCK)                                            //
////   A0            клавиатура, столбец 0                                     //
////   A1            клавиатура, столбец 1                                     //
////   A2            клавиатура, столбец 2                                     //
////   A3            клавиатура, столбец 3                                     //
////   A4  SDA       I2C: LCD 0x27, AS5600 0x36 (отложен)                      //
////   A5  SCL       I2C                                                       //
////                                                                           //
//// Прошивка через USB-загрузчик и через ICSP (USBasp) работает как обычно:   //
//// линии SPI свободны, шлейф клавиатуры снимать не нужно.                     //
////                                                                           //
//// Подтяжка EN 10к к +5V обязательна и теперь идёт на D6: при сбросе МК      //
//// пины высокоимпедансные, драйвер должен быть выключен.                      //
////////////////////////////////////////////////////////////////////////////////
#pragma once
#include <Arduino.h>
#include "Version.h"

namespace cfg {

// СИСТЕМА //////////////////////////////////////////////////////////////////////
constexpr const char* APP_VERSION     = version::BUILD;                    // "ГГ.ММДД.ЧЧММ"
constexpr uint8_t     APP_VERSION_LEN = version::BUILD_LEN;                // 8..12 знаков
constexpr uint16_t    SPLASH_MS       = 1500;                              // Заставка при старте
constexpr uint16_t    FAULT_RETRY_MS  = 1000;                              // Повтор подъёма шины при аварии

// ДРАЙВЕР ШАГОВОГО ДВИГАТЕЛЯ — TMC222x UART ////////////////////////////////////
//// Плата BIGTREETECH TMC2226 v1.0. Чипы TMC2209 / 2226 / 2229 регистро-       //
//// совместимы: константы и модуль годятся для любого из них.                  //
////                                                                           //
//// РАСКЛАДКА ПЛАТЫ (сокет StepStick, позиции 1..8):                          //
////   1 EN   2 MS1   3 MS2   4 PDN   5 STDBY   6 CLK   7 STEP   8 DIR         //
////   VM GND A2 A1 B1 B2 VIO GND    + верхние VREF / INDEX / DIAG             //
////                                                                           //
//// ОБЯЗАТЕЛЬНЫЕ ОБВЯЗКИ:                                                     //
////   MS1, MS2 -> GND      адрес slave = 0, пины D3/D4 не нужны               //
////   CLK      -> GND      внутренний генератор. HIGH = ждать внешний тактовый//
////   STDBY    -> VIO      рабочий уровень (полярность сверить по IOIN)       //
////   PDN      -> D9       через 1 кОм, подтяжка 4.7 кОм к VIO                //
////                                                                           //
//// ЛОВУШКА: на CNC-шилдах RST и SLP часто соединены и подтянуты к VIO.        //
//// Тогда CLK (позиция 6, бывшая SLP) получит HIGH — драйвер не сделает ни    //
//// одного шага, но UART будет отвечать нормально. Проверить тестером:        //
//// между позициями 5 и 6 связи нет, позиция 6 сидит на GND.                  //
////                                                                           //
//// Тайминги STEP/DIR, полярность EN и время пробуждения берутся из            //
//// tmc::kTmc2226 (дескриптор ChipInfo), а не отсюда.                          //
constexpr uint8_t  PIN_STEP     = 7;
constexpr uint8_t  PIN_DIR      = 8;
constexpr uint8_t  PIN_EN       = 6;                                       // активный LOW
constexpr uint8_t  PIN_TMC_UART = 9;                                       // PDN, однопроводный UART
constexpr uint8_t  TMC_SLAVE_ADDR = 0;                                     // MS1=MS2=GND

constexpr uint16_t MOTOR_STEPS    = 200;                                   // Шагов на оборот, 1.8°
constexpr uint16_t MOTOR_RPM      = 200;                                   // Рабочая скорость протяга
constexpr uint16_t MOTOR_ACCEL    = 1000;                                  // Полных шагов/с²
constexpr uint16_t MOTOR_DECEL    = 1000;
//// Предел разгона задаётся сцеплением провода с валами, а не моментом мотора.//
//// Слишком большой accel -> проскок -> отрезки короче заданных.              //
constexpr uint16_t JOG_RPM        = 15;                                    // Ручной протяг ~17 мм/с
constexpr bool     MOTOR_IDLE_OFF = true;                                  // Гасить EN в простое

//// Микрошаг. С INTPOL драйвер интерполирует до 256 внутри, поэтому держать   //
//// MRES=8..16 выгодно: низкая частота STEP (меньше нагрузки на CPU) при      //
//// плавности как на 256. Расчёт длины не меняется — сколько импульсов        //
//// послали, столько микрошагов мотор и прошёл.                               //
//// Потолок 32 не даёт упереться в пол интервала 20 мкс (50 кГц): при 256     //
//// микрошагах и 200 об/мин запрос был бы 170 кГц и всё равно срезался бы.     //
constexpr uint8_t  MICROSTEP_DEF  = 8;
constexpr uint8_t  MICROSTEP_MIN  = 1;
constexpr uint8_t  MICROSTEP_MAX  = 32;                                    // потолок для EEPROM/UI

//// Ток задаётся в единицах CS (0..31), НЕ в амперах. Реальный ток зависит от //
//// шунтов платы. При I_scale_analog=0 подстроечник VREF не участвует —       //
//// ток только из регистра IHOLD_IRUN, повторяемость от прошивки.             //
//// Подбирать по нагреву: начать с 12, поднимать до уверенного тяга.          //
//// Горячий мотор — снизить; рычание/пропуски — поднять.                      //
constexpr uint8_t  TMC_IRUN       = 16;                                    // рабочий ток, 0..31
constexpr uint8_t  TMC_IHOLD      = 8;                                     // ток удержания, 0..31
constexpr uint8_t  TMC_IHOLDDELAY = 6;                                     // плавность спада, 0..15

//// Chopper. spreadCycle под нагрузкой; stealthChop тише, но теряет шаги без  //
//// диагностики — для протяжки провода не годится.                            //
//// Скорость UART (115200) задана в TmcUart.h: TMC определяет её сам по       //
//// sync-байту 0x05, поэтому округление битового интервала не критично.        //
constexpr uint8_t  TMC_TOFF       = 3;                                     // off time, 2..15
constexpr uint8_t  TMC_HSTRT      = 4;                                     // hysteresis start, 0..7
constexpr uint8_t  TMC_HEND       = 1;                                     // hysteresis end, 0..15
constexpr uint8_t  TMC_TBL        = 2;                                     // blank time, 1..2
constexpr bool     TMC_INTPOL     = true;                                  // интерполяция до 256
constexpr bool     TMC_SPREADCYCLE= true;                                  // false = stealthChop
constexpr uint8_t  TMC_TPOWERDOWN = 10;                                    // задержка спада тока, 0..255

// СЕРВА (Timer1) ///////////////////////////////////////////////////////////////
//// Только D9 (OC1A) или D10 (OC1B). D9 отдан PDN_UART, поэтому серва на D10. //
//// Второй канал PWM на D9 недоступен.                                        //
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
//// Зависимость от сечения (~1.3% между 0.12 и 0.35 мм²) не устранена —       //
//// таблица по сечениям отложена до энкодера. Пока калибруется один           //
//// эффективный диаметр прогоном CAL_LENGTH_MM.                              //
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
constexpr uint32_t CAL_LENGTH_MM = 1000;
constexpr uint32_t CAL_MEAS_MAX  = CAL_LENGTH_MM * 2;                      // поле замера: нижняя граница 0 намеренно

// AS5600 — ИЗМЕРИТЕЛЬНЫЙ РОЛИК (ОТЛОЖЕНО) //////////////////////////////////////
//// Раскомментировать вместе с модулем энкодера. Новых пинов НЕ требует:      //
//// садится на существующую I2C-шину, адрес 0x36 не конфликтует с LCD 0x27.   //
//// twi::writeRead() для чтения регистров уже написан в TwiMaster.h.          //
////                                                                           //
//// ПОЧЕМУ НА СВОБОДНОМ РОЛИКЕ, А НЕ НА ВАЛУ МОТОРА:                          //
//// вал мотора измеряет поворот вала и не видит проскок провода между валами  //
//// и оболочкой. Свободный измерительный ролик не передаёт приводного усилия  //
//// (только трение своих подшипников), поэтому проскок в его контакте на      //
//// порядки меньше. Это стандартное решение в отрезных станках для кабеля.    //
////                                                                           //
//// МЕХАНИКА: ролик с V-канавкой (провод сам центрируется, боковое блуждание  //
//// и проворот исключены), подпружиненный прижим, диаметральный магнит        //
//// 6 x 2.5 мм на торце оси, зазор до чипа 0.5..3 мм.                          //
////                                                                           //
//// РАЗРЕШЕНИЕ И СКОРОСТЬ (ролик Ø20):                                        //
////   окружность 62.83 мм / 4096 отсчётов = 0.0153 мм/отсчёт                  //
////   при 225 мм/с -> 3.58 об/с = 215 об/мин                                  //
////   если max rotation speed по datasheet не проходит под выбранный фильтр — //
////   ролик Ø30 даёт 143 об/мин и разрешение 0.023 мм                          //
////                                                                           //
//// ЧАСТОТА ОПРОСА — КРИТИЧНА. Чтение угла = writeRead(0x36, reg, buf, 2):    //
////   START + SLA+W + reg + repSTART + SLA+R + 2 байта + STOP ~ 51 бит        //
////   при 400 кГц = 2.5 мкс/бит -> ~140 мкс блокировки                        //
////   крейсерский интервал шага 187 мкс, поэтому:                             //
////     1 кГц  -> 14% загрузки шины, джиттер шага 75% — рычание, НЕЛЬЗЯ       //
////     100 Гц -> 1.4%, 28 отсчётов на оборот, дельта ~146 из 4096 — годится  //
////     50 Гц  -> 0.7%, 14 отсчётов на оборот — тоже годится                  //
////   дельта должна оставаться < 2048, иначе переполнение не отследить        //
////                                                                           //
//// ОБРАБОТКА: дельта по модулю 4096, накопление в int32. Абсолютный энкодер, //
//// homing не нужен.                                                          //
////                                                                           //
//// РЕГИСТРЫ (сверить по datasheet AS5600):                                   //
////   RAW_ANGLE 0x0C..0x0D  сырой угол 12 бит, без фильтра и масштабирования  //
////   ANGLE     0x0E..0x0F  фильтрованный, масштабированный ZPOS/MPOS         //
////   STATUS    0x0B        MD бит5 (магнит найден), ML бит4, MH бит3         //
////   CONF      0x07..0x08  фильтр SF/FTH — настроить под 215 об/мин          //
////   AGC       0x1A        автоусиление, для диагностики зазора магнита      //
//// Для одометрии брать RAW_ANGLE: ANGLE вносит гистерезис и масштаб.         //
//
// constexpr uint8_t  AS5600_ADDR      = 0x36;
// constexpr uint8_t  AS5600_REG_RAW   = 0x0C;                               // RAW_ANGLE, 2 байта
// constexpr uint8_t  AS5600_REG_ANGLE = 0x0E;
// constexpr uint8_t  AS5600_REG_STATUS= 0x0B;
// constexpr uint8_t  AS5600_REG_CONF  = 0x07;
// constexpr uint8_t  AS5600_REG_AGC   = 0x1A;
// constexpr uint16_t AS5600_COUNTS    = 4096;                               // 12 бит
// constexpr float    AS5600_WHEEL_DIA = 20.0f;                              // мм, ролик
// constexpr uint16_t AS5600_POLL_MS   = 10;                                 // 100 Гц, не чаще
// constexpr uint8_t  AS5600_MAG_MD    = 5;                                  // бит в STATUS
// constexpr uint8_t  AS5600_MAG_ML    = 4;
// constexpr uint8_t  AS5600_MAG_MH    = 3;

//// Частота ОБЩАЯ для всей шины, не только для LCD: на ней же AS5600.        //
//// Нужны внешние подтяжки 4.7к к VCC на SDA и SCL.                          //
constexpr uint32_t I2C_BUS_HZ  = 400000UL;

// ДИСПЛЕЙ //////////////////////////////////////////////////////////////////////
constexpr uint8_t  LCD_ADDR    = 0x27;                                     // PCF8574, типовой рюкзак
constexpr uint8_t  LCD_COLS    = 16;
constexpr uint8_t  LCD_ROWS    = 2;
//// Busy-flag через PCF8574 стоит ~440 мкс против 40 мкс задержки. На I2C     //
//// проигрыш в 11 раз. Флаг для параллельного подключения.                    //
constexpr bool     LCD_USE_BUSY = false;

// КЛАВИАТУРА ///////////////////////////////////////////////////////////////////
//// Строки — входы с подтяжкой, столбцы — выходы, активный уровень LOW.       //
//// Строки D2..D5 подряд, столбцы A0..A3 по порядку — один разъём на строки.  //
//// Строки на битах 2..5 порта D: при желании все четыре читаются одним       //
//// (PIND >> 2) & 0x0F, но Matrix работает через gpio::Pin и остаётся         //
//// переносимой на любую раскладку.                                           //
constexpr uint8_t KPD_ROWS = 4;                                            // 1..8 (маска строки uint8_t)
constexpr uint8_t KPD_COLS = 4;                                            // 1..8
constexpr uint8_t KPD_ROW_PINS[KPD_ROWS] = {5, 4, 3, 2};                   // строки 0..3
constexpr uint8_t KPD_COL_PINS[KPD_COLS] = {14, 15, 16, 17};               // A0 A1 A2 A3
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
//// Автоповтор '+'/'-' в калибровке угла. FIRST — задержка до первого повтора,//
//// STEP — период дальнейших (не частота: 120 мс = ~8 повторов/с).            //
constexpr uint16_t ANG_REP_FIRST_MS = 400;
constexpr uint16_t ANG_REP_STEP_MS  = 120;

// EEPROM ///////////////////////////////////////////////////////////////////////
//// Раскладка Settings::Data не менялась при переходе на TMC — ключ оставлен, //
//// калибровка (диаметр, углы, ход, границы импульса) сохраняется.            //
//// Микрошаг 8 из EEPROM одинаково валиден и для A4988, и для TMC.            //
constexpr uint8_t EE_KEY  = 0x5C;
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

static_assert(!pinIsKeypad(PIN_SERVO),    "PIN_SERVO совпадает с пином клавиатуры");
static_assert(!pinIsKeypad(PIN_STEP) && !pinIsKeypad(PIN_DIR) && !pinIsKeypad(PIN_EN),
              "пины STEP/DIR/EN совпадают с клавиатурой");
static_assert(!pinIsKeypad(PIN_TMC_UART), "PIN_TMC_UART совпадает с пином клавиатуры");
static_assert(PIN_TMC_UART != PIN_SERVO && PIN_TMC_UART != PIN_STEP &&
              PIN_TMC_UART != PIN_DIR   && PIN_TMC_UART != PIN_EN,
              "PIN_TMC_UART конфликтует с приводом");
static_assert(PIN_SERVO != PIN_STEP && PIN_SERVO != PIN_DIR && PIN_SERVO != PIN_EN,
              "PIN_SERVO конфликтует с шаговиком");

static_assert(ANGLE_UP_DEF < ANGLE_DOWN_DEF, "нож обязан ходить вниз");
static_assert(SERVO_US_DEF_MIN + SERVO_US_SPAN_MIN <= SERVO_US_DEF_MAX,
              "размах импульса меньше минимального");
static_assert(MOTOR_ACCEL > 0 && MOTOR_DECEL > 0, "нулевое ускорение: деление на ноль");
static_assert(LENGTH_MIN < LENGTH_MAX && QUANTITY_MIN < QUANTITY_MAX, "вывернутый диапазон");


static_assert(MICROSTEP_MIN <= MICROSTEP_DEF && MICROSTEP_DEF <= MICROSTEP_MAX,
              "микрошаг по умолчанию вне диапазона");
static_assert(TMC_IRUN <= 31 && TMC_IHOLD <= 31, "CS тока 0..31");
static_assert(TMC_IHOLDDELAY <= 15,              "IHOLDDELAY 0..15");
static_assert(TMC_TOFF >= 2 && TMC_TOFF <= 15,   "TOFF 2..15 (0 выключает chopper)");
static_assert(TMC_HSTRT <= 7 && TMC_HEND <= 15,  "HSTRT 0..7, HEND 0..15");
static_assert(TMC_TBL >= 1 && TMC_TBL <= 2,      "TBL 1..2");
static_assert(TMC_SLAVE_ADDR <= 3,               "адрес TMC 0..3 (MS1/MS2)");
static_assert(TMC_IHOLD <= TMC_IRUN, "IHOLD не может превышать IRUN");

} // namespace cfg //