#include "pit.h"
#include "gpio.h"
#include "button/button.h"
#include "attitude_algorithm/attitude_algorithm.h"
#include "encoder.h"
#include "motor.h"
#include "graysensor.h"

uint16 count_500ms = 0;

void init_pit(void)
{
    pit_ms_init(PIT_TIM_A0, 10, pit_A0_handler, NULL); // 初始化周期中断 10ms 周期
    interrupt_set_priority(TIMA0_INT_IRQn, 0);         // 设置周期中断的中断优先级为 1

    pit_ms_init(PIT_TIM_G0, 5, pit_G0_handler, NULL);
    interrupt_set_priority(TIMG0_INT_IRQn, 0); // 设置周期中断的中断优先级为 0
}

void pit_A0_handler(uint32 state, void *ptr)
{
    button_turn_query();
    update_attitude(&attitude_module_instance);
    // handle_500ms_toggle();
}

void pit_G0_handler(uint32 state, void *ptr)
{
    // 编码器数据处理
    gray_sensor_task();
    get_encoder();

    task_state_machine();
    motor_pid();
}

void handle_500ms_toggle(void)
{
    count_500ms += 10;
    if (count_500ms >= 500)
    {
        count_500ms = 0;
        gpio_toggle_level(BOARD_LED); // 每 500ms 翻转一次引脚电平
    }
}
