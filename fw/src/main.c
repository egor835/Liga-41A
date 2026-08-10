/* =====================================================================
 * Лига-41А — прошивка контроллера (ATmega8A, внешний кварц 6 МГц)
 * =====================================================================
 *
 * ЧТО ЭТО.
 * Черновая, но рабочая по структуре прошивка, восстановленная по реверсу
 * схемы (см. liga41_report.md). Управляет фазовым регулированием тока
 * электролизёра через 2 тиристора, следит за уровнем электролита и
 * давлением, показывает состояние на 7-сегментном индикаторе.
 *
 * ЧТО ТОЧНО ПОДТВЕРЖДЕНО СХЕМОЙ И ФИЗИЧЕСКИ (см. отчёт, разделы 3-5):
 *   - ADC2  = уставка мощности (ручка R6/R23)
 *   - ADC3  = измеренный ток (ОУ3, Kelvin-отвод OC на EL0, коэфф. ~54х)
 *   - INT0  = выход компаратора синхронизации с сетью (ОУ2)
 *   - PD1, PD6 = управление тиристорами (через МОС3023х2 на силовой плате)
 *   - PD0   = сигнал датчика DD через оптопару AOT128A (уровень эл-та)
 *   - ADC5  = сигнал датчика DU2 — ДАВЛЕНИЕ (резистивный датчик на шланге,
 *     ~3-5 Ом в норме, обрыв под избыточным давлением — подтверждено
 *     компрессором)
 *   - DT, DU1 — подтверждено, что НЕ используются на этом экземпляре,
 *     в прошивке не задействованы вообще
 *   - PD3, PD4 = пьезопищалка (противофазный раскач)
 *   - PB0,PB1,PB2,PB3,PB5 = сегменты G,B,D,E,A индикатора
 *
 * ЧТО ЯВЛЯЕТСЯ ПРЕДПОЛОЖЕНИЕМ И ТРЕБУЕТ ПРОВЕРКИ НА РЕАЛЬНОЙ ПЛАТЕ —
 * помечено CONFIG-константами и комментариями "ПРОВЕРИТЬ" ниже:
 *   - Порог и НАПРАВЛЕНИЕ срабатывания давления на ADC5 (DU2) — заглушка,
 *     обязательно откалибровать компрессором + вольтметром/UART-выводом
 *     перед боевым использованием, см. README
 *   - Полярность фронта на INT0 (какой именно фронт = начало полупериода) —
 *     см. README, но это низкий приоритет: текущий вариант "любой фронт"
 *     скорее всего просто работает чуть менее точно, а не сломан
 *
 * ПОДТВЕРЖДЕНО ПРОЗВОНКОЙ (не гипотеза): PB4 = сегмент C индикатора
 * (физ. вывод 18), сегменты A-G на ножках 19,15,18,16,17,11,14.
 *
 * НЕ ЗАБУДЬ ПРО FUSE-БИТЫ (иначе чип не запустится на внешнем кварце!)
 * См. README.md — там же инструкции по сборке/прошивке.
 * ===================================================================== */

#define F_CPU 6000000UL

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/wdt.h>
#include <util/delay.h>
#include <stdint.h>

/* ---------------------------------------------------------------------
 * CONFIG / КАЛИБРОВКА — то, что почти наверняка придётся подстроить
 * под конкретный экземпляр прибора после первых включений.
 * ------------------------------------------------------------------- */

/* Таймер1: пределы фазовой задержки после синхроимпульса (тики по 1.333мкс
 * при предделителе /8). Один "полупериод" выпрямленной сети (100Гц) — это
 * около 7500 тиков. MIN_DELAY = самая ранняя отпирание (максимальная
 * мощность), MAX_DELAY = самое позднее (минимальная мощность/почти выкл). */
#define PHASE_MIN_DELAY   300u   /* ~0.4 мс после синхроимпульса  */
#define PHASE_MAX_DELAY  7000u   /* ~9.3 мс — почти весь полупериод */
#define PHASE_STEP          8u   /* шаг подстройки контура за один цикл */

/* Порог ADC5 (DU2 = ДАВЛЕНИЕ): в норме датчик ~3-5 Ом и почти закорачивает
 * узел DU2 на DB; при избыточном давлении уходит в обрыв, и узел начинает
 * определяться делителем R12/R2/R9 на другое напряжение. Само сырое
 * значение ADC5 в обоих состояниях и НАПРАВЛЕНИЕ перехода (растёт или
 * падает при срабатывании) — ЗАГЛУШКА, обязательно измерь на реальном
 * приборе (компрессором создать давление и посмотреть на живое значение
 * ADC5, например временно выводя его на индикатор или через ISP-отладку)
 * и поправь и порог, и, если нужно, знак сравнения в check_pressure_fault(). */
#define PRESSURE_ADC_THRESHOLD  512u
#define PRESSURE_HYSTERESIS      30u

/* ADC2/ADC3 -> шкала 0..9 на индикаторе. ЗАГЛУШКА — подбери по месту:
 * ADC_ZERO = сырое значение ADC3, соответствующее показанию "0",
 * ADC_FULL = сырое значение ADC3, соответствующее показанию "9". */
#define ADC_ZERO    40u
#define ADC_FULL   950u

/* Сколько системных тиков (~10.9мс каждый) без нового синхроимпульса на
 * INT0 считать потерей синхронизации с сетью (сторож/watchdog по фазе). */
#define SYNC_LOST_TICKS   6u   /* ~65мс — почти 7 полупериодов подряд */

/* Сколько тиков подряд датчик должен быть "плохим", прежде чем считать
 * это настоящей аварией, а не дребезгом/всплеском. Общее и для уровня,
 * и для давления. */
#define FAULT_DEBOUNCE_TICKS  5u

/* ---------------------------------------------------------------------
 * Пины
 * ------------------------------------------------------------------- */
#define SEG_A_PORT  PORTB
#define SEG_A_DDR   DDRB
#define SEG_A_BIT   PB5

#define SEG_B_PORT  PORTB
#define SEG_B_DDR   DDRB
#define SEG_B_BIT   PB1

#define SEG_C_PORT  PORTB   /* подтверждено прозвонкой, физ. вывод 18 */
#define SEG_C_DDR   DDRB
#define SEG_C_BIT   PB4

#define SEG_D_PORT  PORTB
#define SEG_D_DDR   DDRB
#define SEG_D_BIT   PB2

#define SEG_E_PORT  PORTB
#define SEG_E_DDR   DDRB
#define SEG_E_BIT   PB3

#define SEG_F_PORT  PORTD
#define SEG_F_DDR   DDRD
#define SEG_F_BIT   PD5

#define SEG_G_PORT  PORTB
#define SEG_G_DDR   DDRB
#define SEG_G_BIT   PB0

#define SCR1_PORT   PORTD
#define SCR1_DDR    DDRD
#define SCR1_BIT    PD1

#define SCR2_PORT   PORTD
#define SCR2_DDR    DDRD
#define SCR2_BIT    PD6

#define BUZ_A_PORT  PORTD
#define BUZ_A_DDR   DDRD
#define BUZ_A_BIT   PD3

#define BUZ_B_PORT  PORTD
#define BUZ_B_DDR   DDRD
#define BUZ_B_BIT   PD4

#define DD_PIN      PIND
#define DD_DDR      DDRD
#define DD_BIT      PD0

/* DT и DU1 подтверждены как незадействованные на этом экземпляре —
 * пинов под них здесь намеренно нет, см. отчёт 5.5. */

/* ---------------------------------------------------------------------
 * Сегменты — стандартная кодировка общего анода (1 = сегмент горит).
 * Порядок бит в маске: A B C D E F G (бит7..бит1, бит0 не используется).
 * ------------------------------------------------------------------- */
#define SEG_A_M (1<<6)
#define SEG_B_M (1<<5)
#define SEG_C_M (1<<4)
#define SEG_D_M (1<<3)
#define SEG_E_M (1<<2)
#define SEG_F_M (1<<1)
#define SEG_G_M (1<<0)

static const uint8_t digit_font[10] = {
    SEG_A_M|SEG_B_M|SEG_C_M|SEG_D_M|SEG_E_M|SEG_F_M,          /* 0 */
    SEG_B_M|SEG_C_M,                                          /* 1 */
    SEG_A_M|SEG_B_M|SEG_G_M|SEG_E_M|SEG_D_M,                  /* 2 */
    SEG_A_M|SEG_B_M|SEG_G_M|SEG_C_M|SEG_D_M,                  /* 3 */
    SEG_F_M|SEG_G_M|SEG_B_M|SEG_C_M,                          /* 4 */
    SEG_A_M|SEG_F_M|SEG_G_M|SEG_C_M|SEG_D_M,                  /* 5 */
    SEG_A_M|SEG_F_M|SEG_G_M|SEG_E_M|SEG_D_M|SEG_C_M,          /* 6 */
    SEG_A_M|SEG_B_M|SEG_C_M,                                  /* 7 */
    SEG_A_M|SEG_B_M|SEG_C_M|SEG_D_M|SEG_E_M|SEG_F_M|SEG_G_M,  /* 8 */
    SEG_A_M|SEG_B_M|SEG_C_M|SEG_D_M|SEG_F_M|SEG_G_M,          /* 9 */
};
#define FONT_P (SEG_A_M|SEG_B_M|SEG_F_M|SEG_G_M|SEG_E_M)
#define FONT_U (SEG_B_M|SEG_C_M|SEG_D_M|SEG_E_M|SEG_F_M)
#define FONT_BLANK 0

/* ---------------------------------------------------------------------
 * Состояние прибора
 * ------------------------------------------------------------------- */
typedef enum {
    ST_INIT = 0,
    ST_RUN,
    ST_FAULT_LEVEL,
    ST_FAULT_PRESSURE,
} state_t;

static volatile state_t   g_state = ST_INIT;
static volatile uint8_t   g_tick_flag = 0;
static volatile uint16_t  g_ticks_since_sync = 0;
static volatile uint16_t  g_phase_delay = PHASE_MAX_DELAY;
static volatile uint8_t   g_fire_enabled = 0;

/* =====================================================================
 * Дисплей
 * ===================================================================== */
static void display_write_mask(uint8_t mask)
{
    /* Общий анод: 1 = сегмент горит = пин в 0. Инвертируем маску. */
    if (mask & SEG_A_M) SEG_A_PORT &= ~(1<<SEG_A_BIT); else SEG_A_PORT |= (1<<SEG_A_BIT);
    if (mask & SEG_B_M) SEG_B_PORT &= ~(1<<SEG_B_BIT); else SEG_B_PORT |= (1<<SEG_B_BIT);
    if (mask & SEG_C_M) SEG_C_PORT &= ~(1<<SEG_C_BIT); else SEG_C_PORT |= (1<<SEG_C_BIT);
    if (mask & SEG_D_M) SEG_D_PORT &= ~(1<<SEG_D_BIT); else SEG_D_PORT |= (1<<SEG_D_BIT);
    if (mask & SEG_E_M) SEG_E_PORT &= ~(1<<SEG_E_BIT); else SEG_E_PORT |= (1<<SEG_E_BIT);
    if (mask & SEG_F_M) SEG_F_PORT &= ~(1<<SEG_F_BIT); else SEG_F_PORT |= (1<<SEG_F_BIT);
    if (mask & SEG_G_M) SEG_G_PORT &= ~(1<<SEG_G_BIT); else SEG_G_PORT |= (1<<SEG_G_BIT);
}

static void display_digit(uint8_t d)
{
    if (d > 9) { display_write_mask(FONT_BLANK); return; }
    display_write_mask(digit_font[d]);
}

/* =====================================================================
 * Пищалка (Timer2, CTC, тон ~2 кГц, переключаем пины программно)
 * ===================================================================== */
static volatile uint8_t g_buzzer_on = 0;

static void buzzer_init(void)
{
    /* CTC, прескейлер /64: 6МГц/64=93.75кГц, OCR2=22 -> тумблер каждые
     * ~245мкс -> тон ~2038 Гц. */
    TCCR2 = (1<<WGM21) | (1<<CS22);   /* CTC, CS22:20=011 = /64 */
    OCR2  = 22;
}

static void buzzer_on(void)
{
    if (g_buzzer_on) return;
    g_buzzer_on = 1;
    /* ВАЖНО: без этого A и B стартуют оба с 0 и потом переключаются
     * ВМЕСТЕ каждое прерывание -> остаются равны друг другу всегда ->
     * на пищалке ноль разности потенциалов -> почти тишина. Задаём
     * противоположные стартовые состояния один раз здесь; раз ISR дальше
     * толкает оба одинаково, "противоположность" сохраняется сама собой. */
    BUZ_A_PORT |= (1<<BUZ_A_BIT);
    BUZ_B_PORT &= ~(1<<BUZ_B_BIT);
    TIMSK |= (1<<OCIE2);
}

static void buzzer_off(void)
{
    g_buzzer_on = 0;
    TIMSK &= ~(1<<OCIE2);
    BUZ_A_PORT &= ~(1<<BUZ_A_BIT);
    BUZ_B_PORT &= ~(1<<BUZ_B_BIT);
}

ISR(TIMER2_COMP_vect)
{
    BUZ_A_PORT ^= (1<<BUZ_A_BIT);
    BUZ_B_PORT ^= (1<<BUZ_B_BIT);   /* всегда в противофазе к A */
}

/* Простой прерывистый паттерн аварии: пищим ~N тиков системного таймера,
 * потом столько же молчим. Вызывается из главного цикла на каждый tick. */
static void buzzer_fault_pattern_step(void)
{
    static uint8_t counter = 0;
    const uint8_t half_period_ticks = 20; /* ~218мс писк / ~218мс тишина */
    counter++;
    if (counter >= half_period_ticks) {
        counter = 0;
        if (g_buzzer_on) buzzer_off(); else buzzer_on();
    }
}

/* =====================================================================
 * АЦП
 * ===================================================================== */
static void adc_init(void)
{
    ADMUX  = (1<<REFS0);   /* AVCC как опора (AREF физически тоже на VCC) */
    ADCSRA = (1<<ADEN) | (1<<ADPS2) | (1<<ADPS1) | (1<<ADPS0); /* /128 */
}

static uint16_t adc_read(uint8_t channel)
{
    ADMUX = (ADMUX & 0xF0) | (channel & 0x0F);
    _delay_us(10);                 /* устаканить мультиплексор */
    ADCSRA |= (1<<ADSC);
    while (ADCSRA & (1<<ADSC)) { /* ждём конца преобразования */ }
    return ADC;
}

static uint8_t adc_to_digit(uint16_t raw)
{
    if (raw <= ADC_ZERO) return 0;
    if (raw >= ADC_FULL) return 9;
    uint32_t span = (uint32_t)(raw - ADC_ZERO) * 9u;
    return (uint8_t)(span / (ADC_FULL - ADC_ZERO));
}

/* =====================================================================
 * Тиристоры / фазовое управление
 * ===================================================================== */
static void scr_fire_pulse(void)
{
    SCR1_PORT |= (1<<SCR1_BIT);
    SCR2_PORT |= (1<<SCR2_BIT);
    _delay_us(100);                 /* достаточно, чтобы тиристор защёлкнулся */
    SCR1_PORT &= ~(1<<SCR1_BIT);
    SCR2_PORT &= ~(1<<SCR2_BIT);
}

static void scr_force_off(void)
{
    /* Аварийное отключение — снимаем разрешение немедленно. Тиристоры
     * сами погаснут максимум через полполупериода, когда ток дойдёт до 0. */
    g_fire_enabled = 0;
    TIMSK &= ~(1<<OCIE1A);
    SCR1_PORT &= ~(1<<SCR1_BIT);
    SCR2_PORT &= ~(1<<SCR2_BIT);
}

/* ОУ2 -> INT0: событие синхронизации с сетевым периодом.
 * ПРОВЕРИТЬ: полярность фронта (ISC01:00 ниже стоит "по любому фронту",
 * см. init_interrupts) и убедиться осциллографом, что именно это событие
 * соответствует началу полупериода выпрямленного напряжения. */
ISR(INT0_vect)
{
    g_ticks_since_sync = 0;
    if (!g_fire_enabled) return;

    TCNT1 = 0;
    OCR1A = g_phase_delay;
    TIFR  |= (1<<OCF1A);     /* сбросить возможный старый флаг */
    TIMSK |= (1<<OCIE1A);
}

ISR(TIMER1_COMPA_vect)
{
    TIMSK &= ~(1<<OCIE1A);   /* одноразовое срабатывание до следующего INT0 */
    scr_fire_pulse();
}

/* =====================================================================
 * Системный тик — Timer0, естественное переполнение, /256 -> ~10.9мс
 * ===================================================================== */
ISR(TIMER0_OVF_vect)
{
    g_tick_flag = 1;
    if (g_ticks_since_sync < 0xFFFF) g_ticks_since_sync++;
}

static void timer0_init(void)
{
    TCCR0  = (1<<CS02);           /* /256 */
    TIMSK |= (1<<TOIE0);
}

static void timer1_init(void)
{
    TCCR1A = 0;
    TCCR1B = (1<<CS11);           /* /8, нормальный режим счёта */
}

/* =====================================================================
 * Датчики
 * ===================================================================== */
static uint8_t level_ok(void)
{
    /* ВАЖНО, проверено эмпирически (не так, как в изначальной гипотезе):
     * DD висит НЕ последовательно с LED оптопары, а отводом на том же узле.
     * Электролит (500Ом-5к между DD и DB) оказывается для тока путём легче,
     * чем LED+диод (тем нужно набрать больше 2В, чтобы открыться) — то есть
     * электролит ШУНТИРУЕТ LED, а не запускает её. Сухой/отключенный DD ->
     * весь ток идёт через LED -> "1" на ноге. Погружённый DD -> ток уходит
     * в шунт -> LED гаснет -> "0" на ноге. Поэтому тут "0", а не "1" -
     * это НОРМА (уровень в порядке); и заодно это правильно в смысле
     * безопасности: обрыв провода DD ведёт себя как "сухо" = авария, а не
     * тихо остаётся "всё хорошо". */
    return (DD_PIN & (1<<DD_BIT)) == 0;
}

static uint8_t check_pressure_fault(void)
{
    /* DU2 (ADC5): в норме датчик ~3-5 Ом (узел почти закорочен на DB),
     * под давлением уходит в обрыв. ПРОВЕРИТЬ на реальном приборе, в
     * какую сторону меняется сырое значение ADC5 при срабатывании —
     * ниже принято "давление = значение ушло ВВЕРХ от порога"; если по
     * факту наоборот, поменяй местами '>' и '<' здесь же. */
    static uint8_t fault_latched = 0;
    uint16_t raw = adc_read(5);
    if (!fault_latched) {
        if (raw > PRESSURE_ADC_THRESHOLD + PRESSURE_HYSTERESIS) fault_latched = 1;
    } else {
        if (raw < PRESSURE_ADC_THRESHOLD - PRESSURE_HYSTERESIS) fault_latched = 0;
    }
    return fault_latched;
}

/* =====================================================================
 * Контур регулирования (медленный интегратор, обновляется раз в тик)
 * ===================================================================== */
static void control_loop_step(void)
{
    uint16_t target = adc_read(2);   /* уставка (ручка) */
    uint16_t actual  = adc_read(3);  /* факт (ток через ОУ3) */

    if (actual + 4 < target) {
        /* мощности не хватает -> открывать раньше (меньше задержка) */
        if (g_phase_delay > PHASE_MIN_DELAY + PHASE_STEP)
            g_phase_delay -= PHASE_STEP;
        else
            g_phase_delay = PHASE_MIN_DELAY;
    } else if (actual > target + 4) {
        if (g_phase_delay < PHASE_MAX_DELAY - PHASE_STEP)
            g_phase_delay += PHASE_STEP;
        else
            g_phase_delay = PHASE_MAX_DELAY;
    }

    display_digit(adc_to_digit(actual));
}

/* =====================================================================
 * Инициализация портов/периферии
 * ===================================================================== */
static void io_init(void)
{
    /* Сегменты + управление тиристорами + пищалка -> выходы */
    SEG_A_DDR |= (1<<SEG_A_BIT);
    SEG_B_DDR |= (1<<SEG_B_BIT);
    SEG_C_DDR |= (1<<SEG_C_BIT);
    SEG_D_DDR |= (1<<SEG_D_BIT);
    SEG_E_DDR |= (1<<SEG_E_BIT);
    SEG_F_DDR |= (1<<SEG_F_BIT);
    SEG_G_DDR |= (1<<SEG_G_BIT);
    SCR1_DDR  |= (1<<SCR1_BIT);
    SCR2_DDR  |= (1<<SCR2_BIT);
    BUZ_A_DDR |= (1<<BUZ_A_BIT);
    BUZ_B_DDR |= (1<<BUZ_B_BIT);

    /* На всякий случай сразу гасим всё, что могло бы дёрнуться */
    display_write_mask(FONT_BLANK);
    SCR1_PORT &= ~(1<<SCR1_BIT);
    SCR2_PORT &= ~(1<<SCR2_BIT);

    /* DD (оптопара) -> вход, без встроенной подтяжки (см. отчёт 5.5,
     * там уже есть внешняя подтяжка R14 22к на GND) */
    DD_DDR &= ~(1<<DD_BIT);

    /* INT0 (PD2) -> вход */
    DDRD &= ~(1<<PD2);

    /* Отключаем встроенный аналоговый компаратор — не используется,
     * а AIN0/AIN1 (PD6/PD7) в этой схеме заняты под другие функции. */
    ACSR |= (1<<ACD);
}

static void init_interrupts(void)
{
    /* INT0 по любому фронту (см. заголовок файла — полярность события
     * ещё предстоит подтвердить осциллографом). ПРОВЕРИТЬ. */
    MCUCR |= (1<<ISC00);
    MCUCR &= ~(1<<ISC01);
    GICR  |= (1<<INT0);
}

/* =====================================================================
 * main
 * ===================================================================== */
int main(void)
{
    /* Стандартная защита от петли сбросов: если чип попал сюда из-за
     * срабатывания watchdog, снимаем флаг и на всякий случай выключаем
     * WDT перед собственной настройкой (иначе на некоторых АВР watchdog
     * может остаться взведённым с более коротким таймаутом, чем мы хотим
     * ниже, и чип не успеет дойти до wdt_enable()). */
    MCUSR = 0;
    wdt_disable();

    io_init();
    adc_init();
    buzzer_init();
    timer0_init();
    timer1_init();
    init_interrupts();

    wdt_enable(WDTO_250MS);

    sei();

    g_state = ST_RUN;
    g_fire_enabled = 1;

    for (;;) {
        wdt_reset();

        if (!g_tick_flag) continue;
        g_tick_flag = 0;

        /* Сторож синхронизации: если долго нет INT0-событий, считаем
         * что либо нет сети, либо сломалась цепь синхронизации — в
         * обоих случаях снимаем разрешение на открытие тиристоров. */
        if (g_ticks_since_sync > SYNC_LOST_TICKS) {
            scr_force_off();
        }

        switch (g_state) {

        case ST_RUN: {
            static uint8_t level_bad_ticks = 0;
            static uint8_t pressure_bad_ticks = 0;

            if (!level_ok()) {
                if (level_bad_ticks < 0xFF) level_bad_ticks++;
            } else {
                level_bad_ticks = 0;
            }

            if (check_pressure_fault()) {
                if (pressure_bad_ticks < 0xFF) pressure_bad_ticks++;
            } else {
                pressure_bad_ticks = 0;
            }

            if (level_bad_ticks >= FAULT_DEBOUNCE_TICKS) {
                g_state = ST_FAULT_LEVEL;
                scr_force_off();
                break;
            }
            if (pressure_bad_ticks >= FAULT_DEBOUNCE_TICKS) {
                g_state = ST_FAULT_PRESSURE;
                scr_force_off();
                break;
            }

            if (!g_fire_enabled && g_ticks_since_sync <= SYNC_LOST_TICKS) {
                g_fire_enabled = 1;   /* синхронизация восстановилась */
            }

            control_loop_step();
            break;
        }

        case ST_FAULT_LEVEL:
            display_write_mask(FONT_U);
            buzzer_fault_pattern_step();
            /* Авария зафиксирована (latched) — выход только через сброс
             * питания, см. отчёт п.5.8 и README про смысл этого решения. */
            break;

        case ST_FAULT_PRESSURE:
            display_write_mask(FONT_P);
            buzzer_fault_pattern_step();
            /* Тоже latched, см. комментарий выше у ST_FAULT_LEVEL. */
            break;

        case ST_INIT:
        default:
            g_state = ST_RUN;
            break;
        }
    }
}
