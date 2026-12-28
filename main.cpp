#include <stdint.h>

#define RCC_AHB2ENR (*(volatile uint32_t *)0x5800004CUL) /* RCC base 0x58000000 + 0x4C */
#define GPIOB_MODER (*(volatile uint32_t *)0x48000400UL) /* GPIOB base 0x48000400 */
#define GPIOB_ODR   (*(volatile uint32_t *)0x48000414UL) /* GPIOB base + 0x14 */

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
