#pragma once
// gpio_reg.h gia: GPIO_IN1_REG bit (33-32) phan anh muc ECHO trong mo phong.
#include "../Arduino.h"
#define GPIO_IN1_REG 0
inline uint32_t REG_READ(int) { return mock::echo_high ? (1u << 1) : 0u; }
