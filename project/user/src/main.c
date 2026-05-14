/*********************************************************************************************************************
 * MSPM0G3507 Opensource Library 即（MSPM0G3507 开源库）是一个基于官方 SDK 接口的第三方开源库
 * Copyright (c) 2022 SEEKFREE 逐飞科技
 *
 * 本文件是 MSPM0G3507 开源库的一部分
 *
 * MSPM0G3507 开源库 是免费软件
 * 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
 * 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
 *
 * 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
 * 甚至没有隐含的适销性或适合特定用途的保证
 * 更多细节请参见 GPL
 *
 * 您应该在收到本开源库的同时收到一份 GPL 的副本
 * 如果没有，请参阅<https://www.gnu.org/licenses/>
 *
 * 额外注明：
 * 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版本
 * 许可申明英文版在 libraries/doc 文件夹下的 GPL3_permission_statement.txt 文件中
 * 许可证副本在 libraries 文件夹下 即该文件夹下的 LICENSE 文件
 * 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明（即本声明）
 *
 * 文件名称          main.c
 * 公司名称          成都逐飞科技有限公司
 * 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
 * 开发环境          MDK 5.37
 * 适用平台          MSPM0G3507
 * 店铺链接          https://seekfree.taobao.com/
 ********************************************************************************************************************/
#include "zf_common_headfile.h"
#include "button/button.h"
#include "menu_nest/menu.h"
#include "menu_nest_tiny/item_auto_variable.h"
#include "menu_nest_tiny/item_cstr.h"
#include "menu_nest_tiny/item_page_entrance.h"
#include "menu_nest_tiny/item_static_variable.h"
#include "menu_nest_tiny/page_base.h"
#include "menu_nest_tiny/page_hibernate.h"
#include "menu_nest_tiny/input_def.h"
#include "attitude_algorithm/attitude_algorithm.h"
#include "gpio.h"
#include "pit.h"
#include "encoder.h"
#include "motor.h"
#include "graysensor.h"
#include "send_to_rt1064.h"
// **************************** 代码区域 ****************************

// 这些是按键库的回调，要求按键按下时返回1，松开时返回0
static uint8_t query_func_0()
{
    return !gpio_get_level(B0);
    // return !gpio_get_level(A31);
}
static uint8_t query_func_1()
{
    return !gpio_get_level(B1);
    // return !gpio_get_level(A30);
}
static uint8_t query_func_2()
{
    return !gpio_get_level(A31);
    // return !gpio_get_level(B0);
}
static uint8_t query_func_3()
{
    return !gpio_get_level(A30);
    // return !gpio_get_level(B1);
}

// 这些是按键的事件处理回调函数，在这里是向菜单输入事件
static void button_click_event_0()
{
    MN_menu_input(BUTTON_0_CLICK);
}
static void button_click_event_1()
{
    MN_menu_input(BUTTON_1_CLICK);
}
static void button_click_event_2()
{
    MN_menu_input(BUTTON_2_CLICK);
}
static void button_click_event_3()
{
    MN_menu_input(BUTTON_3_CLICK);
}

static void button_long_press_event_0()
{
    MN_menu_input(BUTTON_0_LONG_PRESS);
}

static void button_long_press_event_1()
{
    MN_menu_input(BUTTON_1_LONG_PRESS);
}

// 这里是按键库的接口对接
void button_config()
{
    set_button_query_func(0, query_func_0);
    set_button_query_func(1, query_func_1);
    set_button_query_func(2, query_func_2);
    set_button_query_func(3, query_func_3);

    set_button_event_func(0, CLICK, button_click_event_0);
    set_button_event_func(1, CLICK, button_click_event_1);
    set_button_event_func(2, CLICK, button_click_event_2);
    set_button_event_func(3, CLICK, button_click_event_3);

    set_button_event_func(0, LONG_TOUCH, button_long_press_event_0);
    set_button_event_func(1, LONG_TOUCH, button_long_press_event_1);
}

void init_menu_nest(void)
{
    button_init();
    button_config();

    ips200_set_dir(IPS200_PORTAIT);
    ips200_set_color(RGB565_RED, RGB565_WHITE);
    ips200_init(IPS200_TYPE_SPI);

    MN_page *p_main_page = create_base_page("mainPage");
    MN_menu_init(p_main_page);

    // 主页面
    MN_page_add_item(p_main_page, create_item_static_variable("stop", &motor.stop, TYPE_U8));
    MN_page_add_item(p_main_page, create_item_static_variable("set_lap", &motor.set_lap, TYPE_U8));

    // 任务
    MN_page_add_item(p_main_page, create_item_page_entrance("<task>", create_base_page("task")));
    MN_page_add_item(MN_find_page("task"), create_item_static_variable("stop", &motor.stop, TYPE_U8));
    MN_page_add_item(MN_find_page("task"), create_item_static_variable("set_lap", &motor.set_lap, TYPE_U8));
    MN_page_add_item(MN_find_page("task"), create_item_static_variable("angle_tolerance_4", &motor.angle_tolerance_4, TYPE_F32));
    MN_page_add_item(MN_find_page("task"), create_item_static_variable("start_delay_ms", &motor.start_delay_ms, TYPE_I32));
    MN_page_add_item(MN_find_page("task"), create_item_static_variable("start_delay_count", &motor.start_delay_count, TYPE_I32));
    MN_page_add_item(MN_find_page("task"), create_item_static_variable("target_speed", &motor.target_speed, TYPE_F32));
    MN_page_add_item(MN_find_page("task"), create_item_static_variable("acceleration_step", &motor.acceleration_step, TYPE_F32));
    MN_page_add_item(MN_find_page("task"), create_item_static_variable("turn90_speed", &motor.turn90_speed, TYPE_F32));
    MN_page_add_item(MN_find_page("task"), create_item_static_variable("first_target_position", &motor.first_target_position, TYPE_I32));
    MN_page_add_item(MN_find_page("task"), create_item_static_variable("target_position", &motor.target_position, TYPE_I32));
    MN_page_add_item(MN_find_page("task"), create_item_static_variable("angle_tolerance", &motor.angle_tolerance, TYPE_F32));
    MN_page_add_item(MN_find_page("task"), create_item_static_variable("count_turn", &motor.count_turn, TYPE_U8));
    // MN_page_add_item(MN_find_page("task"), create_item_static_variable("count_lap", &motor.count_lap, TYPE_U8));

    // motor
    MN_page_add_item(p_main_page, create_item_page_entrance("<motor>", create_base_page("motor")));
    MN_page_add_item(MN_find_page("motor"), create_item_static_variable("left_kp", &pid_left.kp, TYPE_F32));
    MN_page_add_item(MN_find_page("motor"), create_item_static_variable("right_kp", &pid_right.kp, TYPE_F32));
    MN_page_add_item(MN_find_page("motor"), create_item_static_variable("left_ki", &pid_left.ki, TYPE_F32));
    MN_page_add_item(MN_find_page("motor"), create_item_static_variable("right_ki", &pid_right.ki, TYPE_F32));
    // MN_page_add_item(MN_find_page("motor"), create_item_static_variable("left_speed", &motor.left_speed, TYPE_F32));
    // MN_page_add_item(MN_find_page("motor"), create_item_static_variable("right_speed", &motor.right_speed, TYPE_F32));
    // MN_page_add_item(MN_find_page("motor"), create_item_static_variable("left_output", &pid_left.output, TYPE_F32));
    // MN_page_add_item(MN_find_page("motor"), create_item_static_variable("right_output", &pid_right.output, TYPE_F32));
    // MN_page_add_item(MN_find_page("motor"), create_item_static_variable("e_left", &encoder.left, TYPE_I16));
    // MN_page_add_item(MN_find_page("motor"), create_item_static_variable("e_right", &encoder.right, TYPE_I16));

    // 循迹
    MN_page_add_item(p_main_page, create_item_page_entrance("<track>", create_base_page("track")));
    MN_page_add_item(MN_find_page("track"), create_item_static_variable("gray_kp", &pid_gray.kp, TYPE_F32));
    MN_page_add_item(MN_find_page("track"), create_item_static_variable("gray_kd", &pid_gray.kd, TYPE_F32));
    MN_page_add_item(MN_find_page("track"), create_item_static_variable("angle_kp", &pid_angle.kp, TYPE_F32));
    MN_page_add_item(MN_find_page("track"), create_item_static_variable("angle_kd", &pid_angle.kd, TYPE_F32));
    // MN_page_add_item(MN_find_page("track"), create_item_static_variable("target_speed", &motor.target_speed, TYPE_F32));
    // MN_page_add_item(MN_find_page("track"), create_item_static_variable("acceleration_step", &motor.acceleration_step, TYPE_F32));
    // MN_page_add_item(MN_find_page("track"), create_item_static_variable("base_speed", &motor.base_speed, TYPE_F32));
    // MN_page_add_item(MN_find_page("track"), create_item_static_variable("gray_threshold", &motor.gray_threshold, TYPE_F32));
    // MN_page_add_item(MN_find_page("track"), create_item_static_variable("left_speed", &motor.left_speed, TYPE_F32));
    // MN_page_add_item(MN_find_page("track"), create_item_static_variable("right_speed", &motor.right_speed, TYPE_F32));
    // MN_page_add_item(MN_find_page("track"), create_item_static_variable("error", &motor.gray_error, TYPE_F32));
    // MN_page_add_item(MN_find_page("track"), create_item_static_variable("stop", &motor.stop, TYPE_U8));
    // MN_page_add_item(MN_find_page("track"), create_item_static_variable("gray_on", &motor.gray_on, TYPE_U8));

    // 灰度传感器
    MN_page_add_item(p_main_page, create_item_page_entrance("<graysensor>", create_base_page("graysensor")));
    MN_page_add_item(MN_find_page("graysensor"), create_item_page_entrance("<white>", create_base_page("white")));
    MN_page_add_item(MN_find_page("white"), create_item_static_variable("write_white", &write_white, TYPE_U8));
    MN_page_add_item(MN_find_page("white"), create_item_static_variable("CH1", &white[0], TYPE_U16));
    MN_page_add_item(MN_find_page("white"), create_item_static_variable("CH2", &white[1], TYPE_U16));
    MN_page_add_item(MN_find_page("white"), create_item_static_variable("CH3", &white[2], TYPE_U16));
    MN_page_add_item(MN_find_page("white"), create_item_static_variable("CH4", &white[3], TYPE_U16));
    MN_page_add_item(MN_find_page("white"), create_item_static_variable("CH5", &white[4], TYPE_U16));
    MN_page_add_item(MN_find_page("white"), create_item_static_variable("CH6", &white[5], TYPE_U16));
    MN_page_add_item(MN_find_page("white"), create_item_static_variable("CH7", &white[6], TYPE_U16));
    MN_page_add_item(MN_find_page("white"), create_item_static_variable("CH8", &white[7], TYPE_U16));

    MN_page_add_item(MN_find_page("graysensor"), create_item_page_entrance("<black>", create_base_page("black")));
    MN_page_add_item(MN_find_page("black"), create_item_static_variable("write_black", &write_black, TYPE_U8));
    MN_page_add_item(MN_find_page("black"), create_item_static_variable("CH1", &black[0], TYPE_U16));
    MN_page_add_item(MN_find_page("black"), create_item_static_variable("CH2", &black[1], TYPE_U16));
    MN_page_add_item(MN_find_page("black"), create_item_static_variable("CH3", &black[2], TYPE_U16));
    MN_page_add_item(MN_find_page("black"), create_item_static_variable("CH4", &black[3], TYPE_U16));
    MN_page_add_item(MN_find_page("black"), create_item_static_variable("CH5", &black[4], TYPE_U16));
    MN_page_add_item(MN_find_page("black"), create_item_static_variable("CH6", &black[5], TYPE_U16));
    MN_page_add_item(MN_find_page("black"), create_item_static_variable("CH7", &black[6], TYPE_U16));
    MN_page_add_item(MN_find_page("black"), create_item_static_variable("CH8", &black[7], TYPE_U16));

    // MN_page_add_item(MN_find_page("graysensor"), create_item_page_entrance("<analog>", create_base_page("analog")));
    // MN_page_add_item(MN_find_page("analog"), create_item_static_variable("CH1", &Anolog[0], TYPE_U16));
    // MN_page_add_item(MN_find_page("analog"), create_item_static_variable("CH2", &Anolog[1], TYPE_U16));
    // MN_page_add_item(MN_find_page("analog"), create_item_static_variable("CH3", &Anolog[2], TYPE_U16));
    // MN_page_add_item(MN_find_page("analog"), create_item_static_variable("CH4", &Anolog[3], TYPE_U16));
    // MN_page_add_item(MN_find_page("analog"), create_item_static_variable("CH5", &Anolog[4], TYPE_U16));
    // MN_page_add_item(MN_find_page("analog"), create_item_static_variable("CH6", &Anolog[5], TYPE_U16));
    // MN_page_add_item(MN_find_page("analog"), create_item_static_variable("CH7", &Anolog[6], TYPE_U16));
    // MN_page_add_item(MN_find_page("analog"), create_item_static_variable("CH8", &Anolog[7], TYPE_U16));

    MN_page_add_item(MN_find_page("graysensor"), create_item_page_entrance("<normalize>", create_base_page("normalize")));
    MN_page_add_item(MN_find_page("normalize"), create_item_static_variable("CH1", &Normal[0], TYPE_U16));
    MN_page_add_item(MN_find_page("normalize"), create_item_static_variable("CH2", &Normal[1], TYPE_U16));
    MN_page_add_item(MN_find_page("normalize"), create_item_static_variable("CH3", &Normal[2], TYPE_U16));
    MN_page_add_item(MN_find_page("normalize"), create_item_static_variable("CH4", &Normal[3], TYPE_U16));
    MN_page_add_item(MN_find_page("normalize"), create_item_static_variable("CH5", &Normal[4], TYPE_U16));
    MN_page_add_item(MN_find_page("normalize"), create_item_static_variable("CH6", &Normal[5], TYPE_U16));
    MN_page_add_item(MN_find_page("normalize"), create_item_static_variable("CH7", &Normal[6], TYPE_U16));
    MN_page_add_item(MN_find_page("normalize"), create_item_static_variable("CH8", &Normal[7], TYPE_U16));

    MN_page_add_item(MN_find_page("graysensor"), create_item_page_entrance("<digital>", create_base_page("digital")));
    MN_page_add_item(MN_find_page("digital"), create_item_static_variable("CH1", &digital_bits[0], TYPE_U8));
    MN_page_add_item(MN_find_page("digital"), create_item_static_variable("CH2", &digital_bits[1], TYPE_U8));
    MN_page_add_item(MN_find_page("digital"), create_item_static_variable("CH3", &digital_bits[2], TYPE_U8));
    MN_page_add_item(MN_find_page("digital"), create_item_static_variable("CH4", &digital_bits[3], TYPE_U8));
    MN_page_add_item(MN_find_page("digital"), create_item_static_variable("CH5", &digital_bits[4], TYPE_U8));
    MN_page_add_item(MN_find_page("digital"), create_item_static_variable("CH6", &digital_bits[5], TYPE_U8));
    MN_page_add_item(MN_find_page("digital"), create_item_static_variable("CH7", &digital_bits[6], TYPE_U8));
    MN_page_add_item(MN_find_page("digital"), create_item_static_variable("CH8", &digital_bits[7], TYPE_U8));

    // 直角转弯
    MN_page_add_item(p_main_page, create_item_page_entrance("<turn90>", create_base_page("turn90")));
    MN_page_add_item(MN_find_page("turn90"), create_item_static_variable("angle_tolerance", &motor.angle_tolerance, TYPE_F32));
    MN_page_add_item(MN_find_page("turn90"), create_item_static_variable("turn90_speed", &motor.turn90_speed, TYPE_F32));
    MN_page_add_item(MN_find_page("turn90"), create_item_static_variable("turn90_base_speed", &motor.turn90_base_speed, TYPE_F32));
    // MN_page_add_item(MN_find_page("turn90"), create_item_static_variable("turn90_on", &motor.turn90_on, TYPE_U8));
    // MN_page_add_item(MN_find_page("turn90"), create_item_static_variable("yaw", &attitude_module_instance.pose_module.data.yaw, TYPE_F32));

    // 位置闭环控制电机
    MN_page_add_item(p_main_page, create_item_page_entrance("<motor_position>", create_base_page("motor_position")));
    // MN_page_add_item(MN_find_page("motor_position"), create_item_static_variable("pos_control", &motor.position_control, TYPE_U8));
    MN_page_add_item(MN_find_page("motor_position"), create_item_static_variable("target_position", &motor.target_position, TYPE_I32));
    MN_page_add_item(MN_find_page("motor_position"), create_item_static_variable("pos_speed", &motor.position_speed, TYPE_F32));
    MN_page_add_item(MN_find_page("motor_position"), create_item_static_variable("pos_tolerance", &motor.position_tolerance, TYPE_I32));
    // MN_page_add_item(MN_find_page("motor_position"), create_item_static_variable("add_left", &encoder.add_left, TYPE_I32));
    // MN_page_add_item(MN_find_page("motor_position"), create_item_static_variable("add_right", &encoder.add_right, TYPE_I32));
    // MN_page_add_item(MN_find_page("motor_position"), create_item_static_variable("e_left", &encoder.left, TYPE_I16));
    // MN_page_add_item(MN_find_page("motor_position"), create_item_static_variable("e_right", &encoder.right, TYPE_I16));

    // 发送给rt1064
    MN_page_add_item(p_main_page, create_item_page_entrance("<send_to_rt1064>", create_base_page("send_to_rt1064")));
    MN_page_add_item(MN_find_page("send_to_rt1064"), create_item_static_variable("stop", &motor.stop, TYPE_U8));
    MN_page_add_item(MN_find_page("send_to_rt1064"), create_item_static_variable("1m_count", &encoder.edge_1m_count, TYPE_I32));
    MN_page_add_item(MN_find_page("send_to_rt1064"), create_item_static_variable("go_forward", &motor.go_forward, TYPE_U8));
    MN_page_add_item(MN_find_page("send_to_rt1064"), create_item_static_variable("edge_left", &encoder.edge_left, TYPE_I32));
    MN_page_add_item(MN_find_page("send_to_rt1064"), create_item_static_variable("edge_right", &encoder.edge_right, TYPE_I32));
    MN_page_add_item(MN_find_page("send_to_rt1064"), create_item_static_variable("edge_total", &encoder.edge_total, TYPE_I32));
    MN_page_add_item(MN_find_page("send_to_rt1064"), create_item_static_variable("edge_percent", &encoder.edge_percent, TYPE_F32));
    MN_page_add_item(MN_find_page("send_to_rt1064"), create_item_static_variable("avg_speed", &motor.avg_speed, TYPE_F32));
    MN_page_add_item(MN_find_page("send_to_rt1064"), create_item_static_variable("left_speed", &motor.left_speed, TYPE_F32));
    MN_page_add_item(MN_find_page("send_to_rt1064"), create_item_static_variable("right_speed", &motor.right_speed, TYPE_F32));

    // // float sensor_positions[8]
    // MN_page_add_item(p_main_page, create_item_page_entrance("<sensor_weight>", create_base_page("sensor_weight")));
    // MN_page_add_item(MN_find_page("sensor_weight"), create_item_static_variable("CH1", &sensor_positions[0], TYPE_F32));
    // MN_page_add_item(MN_find_page("sensor_weight"), create_item_static_variable("CH2", &sensor_positions[1], TYPE_F32));
    // MN_page_add_item(MN_find_page("sensor_weight"), create_item_static_variable("CH3", &sensor_positions[2], TYPE_F32));
    // MN_page_add_item(MN_find_page("sensor_weight"), create_item_static_variable("CH4", &sensor_positions[3], TYPE_F32));
    // MN_page_add_item(MN_find_page("sensor_weight"), create_item_static_variable("CH5", &sensor_positions[4], TYPE_F32));
    // MN_page_add_item(MN_find_page("sensor_weight"), create_item_static_variable("CH6", &sensor_positions[5], TYPE_F32));
    // MN_page_add_item(MN_find_page("sensor_weight"), create_item_static_variable("CH7", &sensor_positions[6], TYPE_F32));
    // MN_page_add_item(MN_find_page("sensor_weight"), create_item_static_variable("CH8", &sensor_positions[7], TYPE_F32));
    // MN_page_add_item(MN_find_page("sensor_weight"), create_item_static_variable("gray_error", &motor.gray_error, TYPE_F32));

    // 灰度传感器
    MN_page_add_item(p_main_page, create_item_page_entrance("<graysensor>", create_base_page("graysensor")));
    MN_page_add_item(MN_find_page("graysensor"), create_item_page_entrance("<white>", create_base_page("white")));
    MN_page_add_item(MN_find_page("white"), create_item_static_variable("write_white", &write_white, TYPE_U8));
    MN_page_add_item(MN_find_page("white"), create_item_static_variable("CH1", &white[0], TYPE_U16));
    MN_page_add_item(MN_find_page("white"), create_item_static_variable("CH2", &white[1], TYPE_U16));
    MN_page_add_item(MN_find_page("white"), create_item_static_variable("CH3", &white[2], TYPE_U16));
    MN_page_add_item(MN_find_page("white"), create_item_static_variable("CH4", &white[3], TYPE_U16));
    MN_page_add_item(MN_find_page("white"), create_item_static_variable("CH5", &white[4], TYPE_U16));
    MN_page_add_item(MN_find_page("white"), create_item_static_variable("CH6", &white[5], TYPE_U16));
    MN_page_add_item(MN_find_page("white"), create_item_static_variable("CH7", &white[6], TYPE_U16));
    MN_page_add_item(MN_find_page("white"), create_item_static_variable("CH8", &white[7], TYPE_U16));

    MN_page_add_item(MN_find_page("graysensor"), create_item_page_entrance("<black>", create_base_page("black")));
    MN_page_add_item(MN_find_page("black"), create_item_static_variable("write_black", &write_black, TYPE_U8));
    MN_page_add_item(MN_find_page("black"), create_item_static_variable("CH1", &black[0], TYPE_U16));
    MN_page_add_item(MN_find_page("black"), create_item_static_variable("CH2", &black[1], TYPE_U16));
    MN_page_add_item(MN_find_page("black"), create_item_static_variable("CH3", &black[2], TYPE_U16));
    MN_page_add_item(MN_find_page("black"), create_item_static_variable("CH4", &black[3], TYPE_U16));
    MN_page_add_item(MN_find_page("black"), create_item_static_variable("CH5", &black[4], TYPE_U16));
    MN_page_add_item(MN_find_page("black"), create_item_static_variable("CH6", &black[5], TYPE_U16));
    MN_page_add_item(MN_find_page("black"), create_item_static_variable("CH7", &black[6], TYPE_U16));
    MN_page_add_item(MN_find_page("black"), create_item_static_variable("CH8", &black[7], TYPE_U16));

    // MN_page_add_item(MN_find_page("graysensor"), create_item_page_entrance("<analog>", create_base_page("analog")));
    // MN_page_add_item(MN_find_page("analog"), create_item_static_variable("CH1", &Anolog[0], TYPE_U16));
    // MN_page_add_item(MN_find_page("analog"), create_item_static_variable("CH2", &Anolog[1], TYPE_U16));
    // MN_page_add_item(MN_find_page("analog"), create_item_static_variable("CH3", &Anolog[2], TYPE_U16));
    // MN_page_add_item(MN_find_page("analog"), create_item_static_variable("CH4", &Anolog[3], TYPE_U16));
    // MN_page_add_item(MN_find_page("analog"), create_item_static_variable("CH5", &Anolog[4], TYPE_U16));
    // MN_page_add_item(MN_find_page("analog"), create_item_static_variable("CH6", &Anolog[5], TYPE_U16));
    // MN_page_add_item(MN_find_page("analog"), create_item_static_variable("CH7", &Anolog[6], TYPE_U16));
    // MN_page_add_item(MN_find_page("analog"), create_item_static_variable("CH8", &Anolog[7], TYPE_U16));

    MN_page_add_item(MN_find_page("graysensor"), create_item_page_entrance("<normalize>", create_base_page("normalize")));
    MN_page_add_item(MN_find_page("normalize"), create_item_static_variable("CH1", &Normal[0], TYPE_U16));
    MN_page_add_item(MN_find_page("normalize"), create_item_static_variable("CH2", &Normal[1], TYPE_U16));
    MN_page_add_item(MN_find_page("normalize"), create_item_static_variable("CH3", &Normal[2], TYPE_U16));
    MN_page_add_item(MN_find_page("normalize"), create_item_static_variable("CH4", &Normal[3], TYPE_U16));
    MN_page_add_item(MN_find_page("normalize"), create_item_static_variable("CH5", &Normal[4], TYPE_U16));
    MN_page_add_item(MN_find_page("normalize"), create_item_static_variable("CH6", &Normal[5], TYPE_U16));
    MN_page_add_item(MN_find_page("normalize"), create_item_static_variable("CH7", &Normal[6], TYPE_U16));
    MN_page_add_item(MN_find_page("normalize"), create_item_static_variable("CH8", &Normal[7], TYPE_U16));

    MN_page_add_item(MN_find_page("graysensor"), create_item_page_entrance("<digital>", create_base_page("digital")));
    MN_page_add_item(MN_find_page("digital"), create_item_static_variable("CH1", &digital_bits[0], TYPE_U8));
    MN_page_add_item(MN_find_page("digital"), create_item_static_variable("CH2", &digital_bits[1], TYPE_U8));
    MN_page_add_item(MN_find_page("digital"), create_item_static_variable("CH3", &digital_bits[2], TYPE_U8));
    MN_page_add_item(MN_find_page("digital"), create_item_static_variable("CH4", &digital_bits[3], TYPE_U8));
    MN_page_add_item(MN_find_page("digital"), create_item_static_variable("CH5", &digital_bits[4], TYPE_U8));
    MN_page_add_item(MN_find_page("digital"), create_item_static_variable("CH6", &digital_bits[5], TYPE_U8));
    MN_page_add_item(MN_find_page("digital"), create_item_static_variable("CH7", &digital_bits[6], TYPE_U8));
    MN_page_add_item(MN_find_page("digital"), create_item_static_variable("CH8", &digital_bits[7], TYPE_U8));

    // 编码器
    MN_page_add_item(p_main_page, create_item_page_entrance("<encoder>", create_base_page("encoder")));
    // MN_page_add_item(MN_find_page("encoder"), create_item_static_variable("e_a_left", &encoder.left_angle, TYPE_I16));
    // MN_page_add_item(MN_find_page("encoder"), create_item_static_variable("e_a_right", &encoder.right_angle, TYPE_I16));
    // MN_page_add_item(MN_find_page("encoder"), create_item_static_variable("e_left", &encoder.left, TYPE_I16));
    // MN_page_add_item(MN_find_page("encoder"), create_item_static_variable("e_right", &encoder.right, TYPE_I16));
    MN_page_add_item(MN_find_page("encoder"), create_item_static_variable("e_t_left", &encoder.total_left, TYPE_I32));
    MN_page_add_item(MN_find_page("encoder"), create_item_static_variable("e_t_right", &encoder.total_right, TYPE_I32));

    // 陀螺仪
    MN_page_add_item(p_main_page, create_item_page_entrance("<IMU>", create_base_page("imu")));
    // MN_page_add_item(MN_find_page("imu"), create_item_static_variable("rol", &attitude_module_instance.pose_module.data.rol, TYPE_F32));
    MN_page_add_item(MN_find_page("imu"), create_item_static_variable("yaw", &attitude_module_instance.pose_module.data.yaw, TYPE_F32));
    // MN_page_add_item(MN_find_page("imu"), create_item_static_variable("pit", &attitude_module_instance.pose_module.data.pit, TYPE_F32));
    // MN_page_add_item(MN_find_page("imu"), create_item_static_variable("acc_x", &imu660ra_acc_x, TYPE_I16));
    // MN_page_add_item(MN_find_page("imu"), create_item_static_variable("acc_y", &imu660ra_acc_y, TYPE_I16));
    // MN_page_add_item(MN_find_page("imu"), create_item_static_variable("acc_z", &imu660ra_acc_z, TYPE_I16));
    // MN_page_add_item(MN_find_page("imu"), create_item_static_variable("gyro_x", &imu660ra_gyro_x, TYPE_I16));
    // MN_page_add_item(MN_find_page("imu"), create_item_static_variable("gyro_y", &imu660ra_gyro_y, TYPE_I16));
    MN_page_add_item(MN_find_page("imu"), create_item_static_variable("gyro_z", &imu660ra_gyro_z, TYPE_I16));
}

int main(void)
{
    clock_init(SYSTEM_CLOCK_80M); // 时钟配置及系统初始化<务必保留>
    debug_init();                 // 调试串口信息初始化
    init_menu_nest();             // 菜单嵌套初始化
    init_uart();                  // 串口初始化
    init_attitude(&attitude_module_instance, 0.01f);
    init_gpio();
    init_motor();
    init_encoder(); // 编码器初始化
    init_gray_sensor();

    init_pit(); // PIT 定时器初始化
    while (true)
    {
        write_white_black_values();
        MN_menu_handle_input_queue();
        MN_menu_rendering();
    }
}
