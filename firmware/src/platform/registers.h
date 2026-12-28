#pragma once

#include <stdint.h>

#define RCC_AHB2ENR (*(volatile uint32_t *)0x5800004CUL) /* RCC base 0x58000000 + 0x4C */
#define GPIOB_MODER (*(volatile uint32_t *)0x48000400UL) /* GPIOB base 0x48000400 */
#define GPIOB_ODR   (*(volatile uint32_t *)0x48000414UL) /* GPIOB base + 0x14 */
