#include "adcs.h"
#include "main.h"

uint8_t hw_power_in(void)
{
    return HAL_GPIO_ReadPin(PWR_IN_GPIO_Port, PWR_IN_Pin) == GPIO_PIN_SET;
}

void hw_pos_reached(uint8_t v)
{
    HAL_GPIO_WritePin(POS_REACHED_GPIO_Port, POS_REACHED_Pin,
                      v ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* ---- ЗАГЛУШКИ: заменить на I2C1 (гироскоп), I2C2 (маховики), USART1 (Солнце) ---- */

uint8_t hw_selftest(void) { return 1; }

uint8_t hw_gyro_read(float w[3])
{
    w[0] = w[1] = w[2] = 0.0f;
    return 1;
}

void hw_wheels_set_torque(const float M[3]) { (void)M; }

/* ТЕСТ без железа: Солнце "видно" с 30-й по 60-ю секунду после включения МК */
uint8_t hw_sun_read(float s[3])
{
    uint32_t t = HAL_GetTick();
    if (t > 30000u && t < 60000u) {
        s[0] = 0.0f; s[1] = 0.0f; s[2] = 1.0f;
        return 1;
    }
    return 0;
}
