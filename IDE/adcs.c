#include "adcs.h"
#include "main.h"
#include <math.h>
#include <stdio.h>

extern UART_HandleTypeDef huart2;

#define DEG2RAD        0.01745329252f

/* Параметры контура (J ≈ 2,5e-3 кг·м²) */
#define KP             1.4e-5f      /* Н·м/рад */
#define KD             2.6e-4f      /* Н·м·с/рад */
#define M_MAX          1.0e-4f      /* Н·м, предел RW210 */

/* Пороги и времена, такт 0,1 с */
#define W_DAMP_IN      (8.0f * DEG2RAD)   /* вход в R2 из любого режима */
#define W_DAMP_OUT     (0.5f * DEG2RAD)   /* выход из R2 */
#define W_SEARCH       (1.5f * DEG2RAD)   /* скорость сканирования в R3 */
#define T_AXIS         2400u              /* 240 с на ось: поворот на 360° */
#define N_CALM         10u                /* 1 с ниже порога подряд */
#define N_SUN_ON       5u                 /* 0,5 с сигнала подряд */
#define N_SUN_LOST     100u               /* 10 с потери в R4 */
#define N_ECLIPSE_MAX  27000u             /* 45 мин */
#define THETA_ON       (1.0f * DEG2RAD)
#define THETA_OFF      (2.0f * DEG2RAD)
#define N_REACHED      30u                /* 3 с в пределах THETA_ON */
#define N_CALIB        50u                /* 5 с усреднения нулей */
#define BIAS_MAX       (1.0f * DEG2RAD)

static adcs_mode_t mode = R0_OFF;
static uint32_t t_mode, c_a, c_b, c_c, t_total;
static float bias[3], acc[3], w_norm;

static float clampf(float x, float lim)
{
    return x > lim ? lim : (x < -lim ? -lim : x);
}

static float norm3(const float v[3])
{
    return sqrtf(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]);
}

static void wheels_zero(void)
{
    const float z[3] = {0.0f, 0.0f, 0.0f};
    hw_wheels_set_torque(z);
}

/* u: желаемый момент на корпус; на маховики уходит -u */
static void body_torque(const float u[3])
{
    float M[3];
    for (int i = 0; i < 3; i++) M[i] = -clampf(u[i], M_MAX);
    hw_wheels_set_torque(M);
}

/* Удержание заданной угловой скорости w_ref */
static void damp(const float w[3], const float w_ref[3])
{
    float u[3];
    for (int i = 0; i < 3; i++) u[i] = -KD * (w[i] - w_ref[i]);
    body_torque(u);
}

static void set_mode(adcs_mode_t m)
{
    mode = m;
    t_mode = 0;
    c_a = c_b = c_c = 0;
    hw_pos_reached(0);
    if (m == R0_OFF || m == R6_FAULT) wheels_zero();
}

void adcs_init(void)
{
    for (int i = 0; i < 3; i++) bias[i] = 0.0f;
    set_mode(R0_OFF);
}

adcs_mode_t adcs_mode(void) { return mode; }

static void run(void)
{
    float w[3] = {0.0f, 0.0f, 0.0f};
    float s[3];
    const float zero[3] = {0.0f, 0.0f, 0.0f};

    w_norm = 0.0f;

    /* R0: питания нет */
    if (!hw_power_in()) {
        if (mode != R0_OFF) set_mode(R0_OFF);
        return;
    }
    if (mode == R0_OFF) set_mode(R1_INIT);
    if (mode == R6_FAULT) return;      /* выход только через питание */
    t_mode++;

    if (mode != R1_INIT) {
        if (!hw_gyro_read(w)) { set_mode(R6_FAULT); return; }
        for (int i = 0; i < 3; i++) w[i] -= bias[i];
        w_norm = norm3(w);
        if (mode != R2_DAMP && w_norm > W_DAMP_IN) set_mode(R2_DAMP);
    }

    switch (mode) {

    case R1_INIT: {
        float g[3];
        if (t_mode == 1) {
            if (!hw_selftest()) { set_mode(R6_FAULT); break; }
            acc[0] = acc[1] = acc[2] = 0.0f;
        }
        if (!hw_gyro_read(g)) { set_mode(R6_FAULT); break; }
        for (int i = 0; i < 3; i++) acc[i] += g[i];
        if (t_mode >= N_CALIB) {
            uint8_t ok = 1;
            for (int i = 0; i < 3; i++)
                if (fabsf(acc[i] / N_CALIB) > BIAS_MAX) ok = 0;
            for (int i = 0; i < 3; i++)
                bias[i] = ok ? acc[i] / N_CALIB : 0.0f;
            set_mode(R2_DAMP);
        }
        break;
    }

    case R2_DAMP:
        damp(w, zero);
        if (w_norm <= W_DAMP_OUT) c_a++; else c_a = 0;
        if (c_a >= N_CALM) set_mode(R3_SEARCH);
        break;

    case R3_SEARCH: {
        float wr[3] = {0.0f, 0.0f, 0.0f};
        wr[(t_mode / T_AXIS) % 2u] = W_SEARCH;   /* ось X, затем Y */
        damp(w, wr);
        if (hw_sun_read(s)) c_a++; else c_a = 0;
        if (c_a >= N_SUN_ON) set_mode(R4_TRACK);
        break;
    }

    case R4_TRACK: {
        if (hw_sun_read(s)) {
            float e0 = -s[1], e1 = s[0];                 /* e = z × s */
            float en = sqrtf(e0*e0 + e1*e1);
            float theta = acosf(clampf(s[2], 1.0f));
            float u[3] = { -KD*w[0], -KD*w[1], -KD*w[2] };
            if (en > 1e-4f) {
                u[0] += KP * theta * e0 / en;
                u[1] += KP * theta * e1 / en;
            } else if (s[2] < 0.0f) {
                u[0] += KP * theta;                      /* Солнце строго сзади */
            }
            body_torque(u);
            c_b = 0;
            if (theta < THETA_ON) {
                if (c_c < N_REACHED) c_c++;
                if (c_c >= N_REACHED) hw_pos_reached(1);
            } else if (theta > THETA_OFF) {
                c_c = 0;
                hw_pos_reached(0);
            }
        } else {
            damp(w, zero);
            c_c = 0;
            hw_pos_reached(0);
            if (++c_b >= N_SUN_LOST) set_mode(R5_ECLIPSE);
        }
        break;
    }

    case R5_ECLIPSE:
        damp(w, zero);
        if (hw_sun_read(s)) c_a++; else c_a = 0;
        if (c_a >= N_SUN_ON)            set_mode(R4_TRACK);
        else if (t_mode >= N_ECLIPSE_MAX) set_mode(R3_SEARCH);
        break;

    default:
        break;
    }
}

void adcs_step(void)
{
    run();
    if (++t_total % 10u == 0u) {          /* раз в секунду */
        char msg[40];
        /* |w| в сотых долях °/с */
        int n = snprintf(msg, sizeof(msg), "R%d w=%d\r\n",
                         (int)mode, (int)(w_norm / DEG2RAD * 100.0f));
        HAL_UART_Transmit(&huart2, (uint8_t*)msg, n, 100);
    }
}
