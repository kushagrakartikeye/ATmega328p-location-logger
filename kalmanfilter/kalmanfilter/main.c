#define F_CPU 16000000UL

#include <avr/io.h>
#include <util/delay.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

// ===================== CONSTANTS =====================

#define DEG_TO_RAD 0.0174533
#define GRAVITY 9.81

#define MPU_ADDR 0x68
#define BAUD 9600
#define UBRR_VALUE ((F_CPU/16/BAUD)-1)

#define DT 0.02

// ===================== UART =====================

void uart_init() {
	UBRR0H = (UBRR_VALUE >> 8);
	UBRR0L = UBRR_VALUE;
	UCSR0B = (1<<RXEN0)|(1<<TXEN0);
	UCSR0C = (1<<UCSZ01)|(1<<UCSZ00);
}

void uart_tx(char c) {
	while (!(UCSR0A & (1<<UDRE0)));
	UDR0 = c;
}

void uart_print(const char *s) {
	while (*s) uart_tx(*s++);
}

void uart_print_float(float v) {
	char buf[20];
	dtostrf(v, 2, 6, buf);
	uart_print(buf);
}

// ===================== I2C =====================

void i2c_init() {
	TWSR = 0;
	TWBR = 72;
}

void i2c_start() {
	TWCR = (1<<TWINT)|(1<<TWSTA)|(1<<TWEN);
	while (!(TWCR & (1<<TWINT)));
}

void i2c_write(uint8_t d) {
	TWDR = d;
	TWCR = (1<<TWINT)|(1<<TWEN);
	while (!(TWCR & (1<<TWINT)));
}

uint8_t i2c_read_ack() {
	TWCR = (1<<TWINT)|(1<<TWEN)|(1<<TWEA);
	while (!(TWCR & (1<<TWINT)));
	return TWDR;
}

uint8_t i2c_read_nack() {
	TWCR = (1<<TWINT)|(1<<TWEN);
	while (!(TWCR & (1<<TWINT)));
	return TWDR;
}

void i2c_stop() {
	TWCR = (1<<TWINT)|(1<<TWEN)|(1<<TWSTO);
}

// ===================== MPU =====================

float ax, ay, az;
float gx, gy, gz;
float roll=0, pitch=0;

void mpu_init() {
	i2c_start();
	i2c_write(MPU_ADDR<<1);
	i2c_write(0x6B);
	i2c_write(0);
	i2c_stop();
}

void mpu_read() {

	i2c_start();
	i2c_write(MPU_ADDR<<1);
	i2c_write(0x3B);
	i2c_start();
	i2c_write((MPU_ADDR<<1)|1);

	int16_t rax = (i2c_read_ack()<<8)|i2c_read_ack();
	int16_t ray = (i2c_read_ack()<<8)|i2c_read_ack();
	int16_t raz = (i2c_read_ack()<<8)|i2c_read_ack();

	i2c_read_ack(); i2c_read_ack();

	int16_t rgx = (i2c_read_ack()<<8)|i2c_read_ack();
	int16_t rgy = (i2c_read_ack()<<8)|i2c_read_ack();
	int16_t rgz = (i2c_read_ack()<<8)|i2c_read_nack();

	i2c_stop();

	ax = (rax / 16384.0) * GRAVITY;
	ay = (ray / 16384.0) * GRAVITY;
	az = (raz / 16384.0) * GRAVITY;

	gx = rgx / 131.0;
	gy = rgy / 131.0;
	gz = rgz / 131.0;
}

// ===================== ORIENTATION =====================

void update_orientation() {
	roll += gx * DT * DEG_TO_RAD;
	pitch += gy * DT * DEG_TO_RAD;
}

void compensate_gravity(float *axc, float *ayc) {
	*axc = ax * cos(pitch) + az * sin(pitch);
	*ayc = ay * cos(roll) - az * sin(roll);
}

// ===================== GPS =====================

float gps_lat = 20.2961;
float gps_lon = 85.8245;
float gps_vx = 0.0001;
float gps_vy = 0.0001;

// ===================== STATE =====================

// X = [lat, lon, vx, vy]
float X[4];

// Covariance 4x4
float P[4][4];

// Process noise
float Q[4][4] = {
	{1e-6,0,0,0},
	{0,1e-6,0,0},
	{0,0,1e-4,0},
	{0,0,0,1e-4}
};

// Measurement noise
float R[4][4] = {
	{5e-4,0,0,0},
	{0,5e-4,0,0},
	{0,0,0.05,0},
	{0,0,0,0.05}
};

// ===================== KALMAN =====================

void kalman_predict(float axc, float ayc) {

	// State update
	X[2] += axc * DT;
	X[3] += ayc * DT;

	X[0] += (X[2] * DT) / 111111.0;
	X[1] += (X[3] * DT) / (111111.0 * cos(X[0]*DEG_TO_RAD));

	// Covariance update (simplified but structured)
	for(int i=0;i<4;i++){
		for(int j=0;j<4;j++){
			P[i][j] += Q[i][j];
		}
	}
}

void kalman_update() {

	float Z[4] = {gps_lat, gps_lon, gps_vx, gps_vy};

	float K[4];

	for(int i=0;i<4;i++){
		float S = P[i][i] + R[i][i];
		K[i] = P[i][i] / S;

		X[i] += K[i] * (Z[i] - X[i]);
		P[i][i] *= (1 - K[i]);
	}
}

// ===================== MAIN =====================

int main(void) {

	uart_init();
	i2c_init();
	mpu_init();

	// INIT
	X[0] = gps_lat;
	X[1] = gps_lon;
	X[2] = 0;
	X[3] = 0;

	for(int i=0;i<4;i++)
	for(int j=0;j<4;j++)
	P[i][j] = (i==j)?1:0;

	// RESET OUTPUT
	uart_print("New location logged: ");
	uart_print_float(gps_lat);
	uart_print(", ");
	uart_print_float(gps_lon);
	uart_print("\r\n");

	while(1){

		mpu_read();
		update_orientation();

		float axc, ayc;
		compensate_gravity(&axc,&ayc);

		kalman_predict(axc, ayc);
		kalman_update();

		uart_print("Current Location ? Lat: ");
		uart_print_float(X[0]);
		uart_print(" | Lon: ");
		uart_print_float(X[1]);
		uart_print("\r\n");

		_delay_ms(200);
	}
}