#include "platform/registers.h"

int main(void) {
    RCC_AHB2ENR |= (1UL << 1); /* GPIOBEN */
    (void)RCC_AHB2ENR;         /* dummy read to ensure clock enable takes effect */

    GPIOB_MODER &= ~(3UL << (12 * 2)); /* PB12 output mode */
    GPIOB_MODER |= (1UL << (12 * 2));

    for (;;) {
        GPIOB_ODR ^= (1UL << 12);
        for (volatile uint32_t i = 0; i < 200000; ++i) {
            __asm volatile("nop");
        }
    }
}
