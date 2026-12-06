#include "io_feedback.h"
#include "config.h"
#include <util/delay.h>

void io_init(void) {
    LED_DDR |= (1U << LED_PIN);
    BUZZER_DDR |= (1U << BUZZER_PIN);
    led_set(0);
    BUZZER_PORT &= (uint8_t)~(1U << BUZZER_PIN);
}

void led_set(uint8_t on) {
    if (on) {
        LED_PORT |= (1U << LED_PIN);
    } else {
        LED_PORT &= (uint8_t)~(1U << LED_PIN);
    }
}

void buzzer_beep_ms(uint16_t ms) {
    BUZZER_PORT |= (1U << BUZZER_PIN);
    while (ms--) {
        _delay_ms(1);
    }
    BUZZER_PORT &= (uint8_t)~(1U << BUZZER_PIN);
}

void signal_boot(void) {
    led_set(1);
    buzzer_beep_ms(120);
    _delay_ms(180);
    led_set(0);
}

void signal_gps_locked(void) {
    for (uint8_t i = 0; i < 2U; i++) {
        led_set(1);
        buzzer_beep_ms(80);
        led_set(0);
        _delay_ms(80);
    }
}

void signal_error(void) {
    for (uint8_t i = 0; i < 3U; i++) {
        led_set(1);
        buzzer_beep_ms(150);
        led_set(0);
        _delay_ms(150);
    }
}
