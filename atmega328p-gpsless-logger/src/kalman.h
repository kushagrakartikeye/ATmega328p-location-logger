#ifndef KALMAN_H
#define KALMAN_H

#include <stdbool.h>

typedef struct {
    double anchor_lat;
    double anchor_lon;
    float x_m;      /* East displacement (m) */
    float y_m;      /* North displacement (m) */
    float vx_mps;   /* East velocity (m/s) */
    float vy_mps;   /* North velocity (m/s) */
    float yaw_rad;  /* Heading (rad, 0 = North/y+, pi/2 = East/x+) */

    /* Diagonal covariance approximation for low RAM footprint */
    float px;
    float py;
    float pvx;
    float pvy;
} kf_state_t;

void kf_init(kf_state_t *kf, double init_lat, double init_lon);
void kf_predict_imu(kf_state_t *kf, float ax_body, float ay_body, float gz_radps, float dt);
void kf_update_latlon(kf_state_t *kf, double lat_deg, double lon_deg, float pos_std_m);

#endif /* KALMAN_H */
