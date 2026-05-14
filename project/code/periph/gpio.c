#include "gpio.h"

void init_gpio(void)
{
    gpio_init(BOARD_LED, GPO, 0, GPO_PUSH_PULL);
    gpio_init(B0, GPI, GPIO_HIGH, GPI_PULL_UP);
    gpio_init(B1, GPI, GPIO_HIGH, GPI_PULL_UP);
    gpio_init(A30, GPI, GPIO_HIGH, GPI_PULL_UP);
    gpio_init(A31, GPI, GPIO_HIGH, GPI_PULL_UP);
}
