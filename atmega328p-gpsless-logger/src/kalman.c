#include "kalman.h"
#include <math.h>

#define DEG2RAD_D 0.017453292519943295
#define EARTH_R_M 6378137.0

void kf_init(kf_state_t *kf, double init_lat, double init_lon) {
    kf->anchor_lat = init_lat;
    kf->anchor_lon = init_lon;
    kf->x_m = 0.0f;
    kf->y_m = 0.0f;
    kf->vx_mps = 0.0f;
    kf->vy_mps = 0.0f;
    kf->yaw_rad = 0.0f;

    kf->px = 4.0f;
    kf->py = 4.0f;
    kf->pvx = 1.0f;
    kf->pvy = 1.0f;
}

void kf_predict_imu(kf_state_t *kf, float ax_body, float ay_body, float gz_radps, float dt) {
    /* Integrate yaw */
    kf->yaw_rad += gz_radps * dt;
    while (kf->yaw_rad > 3.14159265f) kf->yaw_rad -= 6.2831853f;
    while (kf->yaw_rad < -3.14159265f) kf->yaw_rad += 6.2831853f;

    /* Rotate body accel into ENU (x = East, y = North) using yaw */
    float c = cosf(kf->yaw_rad);
    float s = sinf(kf->yaw_rad);
    float ax_enu = (ax_body * c) + (ay_body * s);
    float ay_enu = (-ax_body * s) + (ay_body * c);

    /* Zero-velocity update (ZUPT) when nearly stationary */
    float a_mag = sqrtf((ax_enu * ax_enu) + (ay_enu * ay_enu));
    if (a_mag < 0.25f && fabsf(gz_radps) < 0.04f) {
        kf->vx_mps *= 0.80f;
        kf->vy_mps *= 0.80f;
        if (fabsf(kf->vx_mps) < 0.02f) kf->vx_mps = 0.0f;
        if (fabsf(kf->vy_mps) < 0.02f) kf->vy_mps = 0.0f;
    } else {
        kf->vx_mps += ax_enu * dt;
        kf->vy_mps += ay_enu * dt;
    }

    kf->x_m += kf->vx_mps * dt + 0.5f * ax_enu * dt * dt;
    kf->y_m += kf->vy_mps * dt + 0.5f * ay_enu * dt * dt;

    /* Propagate position/velocity covariance with process noise */
    float q_pos = 0.05f * dt;
    float q_vel = 0.40f * dt;
    kf->px += 2.0f * kf->pvx * dt + q_pos;
    kf->py += 2.0f * kf->pvy * dt + q_pos;
    kf->pvx += q_vel;
    kf->pvy += q_vel;
}

void kf_update_latlon(kf_state_t *kf, double lat_deg, double lon_deg, float pos_std_m) {
    double dlat = (lat_deg - kf->anchor_lat) * DEG2RAD_D;
    double dlon = (lon_deg - kf->anchor_lon) * DEG2RAD_D;
    double lat0_rad = kf->anchor_lat * DEG2RAD_D;

    float z_y = (float)(dlat * EARTH_R_M);
    float z_x = (float)(dlon * EARTH_R_M * cos(lat0_rad));

    float r = pos_std_m * pos_std_m;
    if (r < 1.0f) r = 1.0f;

    /* 1D scalar Kalman gain per axis */
    float kx = kf->px / (kf->px + r);
    float ky = kf->py / (kf->py + r);

    kf->x_m += kx * (z_x - kf->x_m);
    kf->y_m += ky * (z_y - kf->y_m);

    kf->px = (1.0f - kx) * kf->px;
    kf->py = (1.0f - ky) * kf->py;
}
