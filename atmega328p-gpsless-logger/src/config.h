#ifndef CONFIG_H
#define CONFIG_H

#include <avr/io.h>
#include <stdint.h>

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#ifndef BAUD
#define BAUD 9600UL
#endif

/* UART Multiplexer control on PD3: 0 = NEO-8M, 1 = SIM800L */
#define UART_MUX_DDR    DDRD
#define UART_MUX_PORT   PORTD
#define UART_MUX_PIN    PD3

/* NEO-8M High-side P-MOSFET gate on PD4: 0 = ON, 1 = OFF */
#define GPS_PWR_DDR     DDRD
#define GPS_PWR_PORT    PORTD
#define GPS_PWR_PIN     PD4

/* Buzzer on PD5 (OC0B) and Status LED on PD6 (OC0A) */
#define BUZZER_DDR      DDRD
#define BUZZER_PORT     PORTD
#define BUZZER_PIN      PD5

#define LED_DDR         DDRD
#define LED_PORT        PORTD
#define LED_PIN         PD6

/* Timing constants */
#define IMU_DT_S        0.01f       /* 100 Hz Timer1 tick */
#define IMU_DT_MS       10U
#define GPS_TIMEOUT_S   45U         /* Max wait for initial NEO-8M fix */
#define GSM_POLL_MS     5000U       /* Query SIM800L cell location every 5s */
#define LOG_INTERVAL_MS 2000U       /* Write log record every 2s */
#define GYRO_CAL_SAMPLES 150U       /* Stationary samples at startup */

#endif /* CONFIG_H */
