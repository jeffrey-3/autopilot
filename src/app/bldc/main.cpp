#include "app/bldc/motor.h"
#include "board/bldc/board.h"

int main(void) {
    if (!board_init()) {
        uart.write("bldc board init failed\r\n");
        for (;;) {
        }
    }

    uart.write("bldc: 10% throttle, BEMF zero crossing\r\n");

    BldcMotor motor;
    motor.run();
}
