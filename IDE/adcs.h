#ifndef ADCS_H
#define ADCS_H

#include <stdint.h>

typedef enum {
    R0_OFF = 0,
    R1_INIT,
    R2_DAMP,
    R3_SEARCH,
    R4_TRACK,
    R5_ECLIPSE,
    R6_FAULT
} adcs_mode_t;

void        adcs_init(void);
void        adcs_step(void);        /* вызывать с тактом 10 Гц */
adcs_mode_t adcs_mode(void);

/* Аппаратный слой (adcs_hw.c) */
uint8_t hw_power_in(void);                      /* 1 = питание есть */
void    hw_pos_reached(uint8_t v);              /* DO */
uint8_t hw_selftest(void);                      /* 1 = исправно */
uint8_t hw_gyro_read(float w[3]);               /* рад/с, 1 = успех */
void    hw_wheels_set_torque(const float M[3]); /* Н·м, момент на роторах */
uint8_t hw_sun_read(float s[3]);                /* 1 = Солнце есть, s единичный в ССК */

#endif
