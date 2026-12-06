#include "config.h"
#include "uart.h"
#include "i2c.h"
#include "mpu6050.h"
#include "neo8m.h"
#include "sim800l.h"
#include "kalman.h"
#include "io_feedback.h"
#include "logger.h"

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/wdt.h>
#include <util/delay.h>
#include <stdbool.h>
#include <stdint.h>

typedef enum {
    STATE_GPS_ACQUIRE = 0,
    STATE_TRACK_AND_LOG
} sys_state_t;

static volatile uint8_t tick_10ms_flag = 0;
static volatile uint32_t system_ms = 0;

/* Timer1 100 Hz (10 ms) CTC interrupt: 16MHz / 64 prescaler = 250 kHz -> OCR1A = 2499 */
ISR(TIMER1_COMPA_vect) {
    tick_10ms_flag = 1;
    system_ms += IMU_DT_MS;
}

static void timer1_100hz_init(void) {
    TCCR1A = 0;
    TCCR1B = (1U << WGM12) | (1U << CS11) | (1U << CS10);
    OCR1A = 2499U;
    TIMSK1 = (1U << OCIE1A);
}

int main(void) {
    wdt_disable();
    io_init();
    signal_boot();

    uart_init(BAUD);
    i2c_init(400000UL);
    neo8m_power_init();
    logger_reset_session();

    if (!mpu6050_init() || !mpu6050_calibrate_stationary(GYRO_CAL_SAMPLES)) {
        signal_error();
    }

    timer1_100hz_init();
    wdt_enable(WDTO_2S);
    sei();

    sys_state_t state = STATE_GPS_ACQUIRE;
    kf_state_t kf;
    char line_buf[96];

    uint32_t gps_start_ms = system_ms;
    uint32_t last_gsm_ms = 0;
    uint32_t last_log_ms = 0;
    uint32_t last_blink_ms = 0;
    uint8_t gsm_updated_flag = 0;

    uart_set_route(UART_ROUTE_GPS);

    while (1) {
        wdt_reset();

        if (state == STATE_GPS_ACQUIRE) {
            /* Blink LED slowly while acquiring initial NEO-8M fix */
            if ((system_ms - last_blink_ms) >= 500U) {
                last_blink_ms = system_ms;
                LED_PORT ^= (1U << LED_PIN);
            }

            if (uart_read_line(line_buf, sizeof(line_buf))) {
                gps_fix_t fix = {0};
                if (neo8m_poll_fix_line(line_buf, &fix) && fix.valid) {
                    neo8m_shutdown();
                    signal_gps_locked();
                    kf_init(&kf, fix.lat_deg, fix.lon_deg);
                    sim800l_init_basic();
                    last_gsm_ms = system_ms;
                    last_log_ms = system_ms;
                    state = STATE_TRACK_AND_LOG;
                    continue;
                }
            }

            /* Fallback timeout if GPS fix is unavailable indoors */
            if ((system_ms - gps_start_ms) >= (GPS_TIMEOUT_S * 1000UL)) {
                neo8m_shutdown();
                signal_error();
                kf_init(&kf, 0.0, 0.0);
                sim800l_init_basic();
                last_gsm_ms = system_ms;
                last_log_ms = system_ms;
                state = STATE_TRACK_AND_LOG;
            }
        } else {
            /* STATE_TRACK_AND_LOG */
            if (tick_10ms_flag) {
                tick_10ms_flag = 0;
                mpu6050_sample_t imu;
                if (mpu6050_read_scaled(&imu)) {
                    kf_predict_imu(&kf, imu.ax_mps2, imu.ay_mps2, imu.gz_radps, IMU_DT_S);
                }
            }

            /* Periodically query SIM800L for cellular position update */
            if ((system_ms - last_gsm_ms) >= GSM_POLL_MS) {
                last_gsm_ms = system_ms;
                sim800l_request_location();
            }

            if (uart_read_line(line_buf, sizeof(line_buf))) {
                gsm_loc_t gsm = {0};
                if (sim800l_parse_line(line_buf, &gsm) && gsm.valid) {
                    /* Typical GSM cell location uncertainty ~75 m */
                    kf_update_latlon(&kf, gsm.lat_deg, gsm.lon_deg, 75.0f);
                    gsm_updated_flag = 1U;
                    led_set(1);
                    _delay_ms(20);
                    led_set(0);
                }
            }

            /* Periodic EEPROM logging & heartbeat LED */
            if ((system_ms - last_log_ms) >= LOG_INTERVAL_MS) {
                last_log_ms = system_ms;
                logger_append(&kf, system_ms, gsm_updated_flag);
                gsm_updated_flag = 0U;

                led_set(1);
                _delay_ms(25);
                led_set(0);
            }
        }
    }
}
