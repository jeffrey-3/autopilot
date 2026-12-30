#include "board/bldc_open/board.h"

const Pwm pwm_hs_a(Pwm::Timer::TIM16, 1, Gpio::Port::B, 6, MOTOR_PWM_HZ, true);
const Pwm pwm_ls_a(Pwm::Timer::TIM16, 1, Gpio::Port::A, 6, MOTOR_PWM_HZ);
const Pwm pwm_hs_b(Pwm::Timer::TIM2, 2, Gpio::Port::A, 1, MOTOR_PWM_HZ);
const Pwm pwm_ls_b(Pwm::Timer::TIM2, 1, Gpio::Port::A, 5, MOTOR_PWM_HZ);
const Pwm pwm_hs_c(Pwm::Timer::TIM1, 4, Gpio::Port::A, 11, MOTOR_PWM_HZ);
const Pwm pwm_ls_c(Pwm::Timer::TIM1, 1, Gpio::Port::A, 8, MOTOR_PWM_HZ);

const Gpio led(Gpio::Port::B, 12);
const Uart uart(Uart::Peripheral::USART2, Gpio::Port::A, 2, Gpio::Port::A, 3, 115200);
const I2c i2c(Gpio::Port::B, 7, Gpio::Port::B, 8);
Icm45686 imu(i2c, 0x69);
const Adc adc_battery(Gpio::Port::B, 4);
const Adc adc_current(Gpio::Port::A, 15);
const Adc adc_phase_a(Gpio::Port::B, 3);
const Adc adc_phase_b(Gpio::Port::A, 12);
const Adc adc_phase_c(Gpio::Port::B, 2);

bool board_init() {
    led.init_output();

    bool ok = uart.init();
    ok = i2c.init() && ok;
    ok = adc_battery.init() && ok;
    ok = adc_current.init() && ok;
    // Phase voltages are sampled inside the PWM on-time: use the fast SMP2
    // group (12.5 ADC cycles) so one conversion fits in the on-time.
    ok = adc_phase_a.init(Adc::SampleTime::Cycles12_5, true) && ok;
    ok = adc_phase_b.init(Adc::SampleTime::Cycles12_5, true) && ok;
    ok = adc_phase_c.init(Adc::SampleTime::Cycles12_5, true) && ok;

    // Disable each output immediately after its PWM starts so the gate driver
    // inputs stay off (and the shared TIM16 CCR1 cannot glitch the other pin).
    ok = pwm_hs_a.init() && ok;
    (void)pwm_hs_a.set_enabled(false);
    ok = pwm_ls_a.init() && ok;
    (void)pwm_ls_a.set_enabled(false);
    ok = pwm_hs_b.init() && ok;
    (void)pwm_hs_b.set_enabled(false);
    ok = pwm_ls_b.init() && ok;
    (void)pwm_ls_b.set_enabled(false);
    ok = pwm_hs_c.init() && ok;
    (void)pwm_hs_c.set_enabled(false);
    ok = pwm_ls_c.init() && ok;
    (void)pwm_ls_c.set_enabled(false);
    return ok;
}
