#include "motor.h"
#include "encoder.h"
#include "graysensor.h"
#include "attitude_algorithm/attitude_algorithm.h"
#include "send_to_rt1064.h"

PID pid_left = {0},
    pid_right = {0},
    pid_gray = {0},
    pid_angle = {0},
    pid_left_position = {0},
    pid_right_position = {0};

Motor_t motor = {0};

// // 左转90度
// static uint8_t current_target_index = 0;
// static float target_angles[] = {90.0, 180.0, -90.0, 0.0}; // 目标角度序列
// static uint8_t total_targets = 4;                         // 目标数量

void motor_pid_init(void)
{
    memset(&pid_left, 0, sizeof(PID));
    memset(&pid_right, 0, sizeof(PID));
    memset(&pid_gray, 0, sizeof(PID));
    memset(&pid_angle, 0, sizeof(PID));
    memset(&pid_left_position, 0, sizeof(PID));
    memset(&pid_right_position, 0, sizeof(PID));
    // 初始化PID参数
    Incremental_PID_Init(&pid_left, 5, 0.5, 0, 50 * 100);
    Incremental_PID_Init(&pid_right, 5, 0.5, 0, 50 * 100);
    Positional_PID_Init(&pid_gray, 10, 0, 3, 0, 200);
    Positional_PID_Init(&pid_angle, 0.12, 0, 0, 0, 200);
    Positional_PID_Init(&pid_left_position, 0.01, 0, 0, 0, 50);
    Positional_PID_Init(&pid_right_position, 0.01, 0, 0, 0, 50);
    // Positional_PID_Init(&pid_left_position, 1, 0.1, 0, 10 * 100, 10 * 100);
    // Positional_PID_Init(&pid_right_position, 1, 0.1, 0, 10 * 100, 10 * 100);
}

void init_motor(void)
{
    motor.state = STATE_IDLE;    // 初始化时状态为空闲
    motor.stop = 1;              // 初始化时电机停止
    motor.start_delay_ms = 1000; // 启动延时1秒
    motor.go_forward = 0;        // 初始化时不前进

    motor.gray_on = 1;           // 灰度传感器启用
    motor.gray_threshold = 2048; // 灰度传感器阈值

    motor.acceleration_step = 0.4; // 加速步长

    motor.position_control = 0;     // 位置控制开关
    motor.position_speed = 50;      // 位置控制速度
    motor.position_tolerance = 400; // 位置误差阈值
    motor.first_target_position = 1500; // 第一次目标位置
    motor.target_position = 2750;       // 目标位置
    motor.target_speed = 90;         // 目标速度

    motor.angle_tolerance_4 = 10;
    motor.turn90_on = 0;           // 90度转向开关
    motor.angle_tolerance = 10;    // 角度误差阈值
    motor.turn90_speed = 20;       // 90度转向速度
    motor.turn90_base_speed = 0;   // 90度转向基础速度
    motor.turn90_target_angle = 0; // 90度转向目标角度

    motor.count_lap = 0;  // 圈数计数
    motor.set_lap = 1;    // 设置圈数
    motor.count_turn = 0; // 转向计数

    pwm_init(PWM_LEFT, 20000, 0);
    gpio_init(DIR_LEFT, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    pwm_init(PWM_RIGHT, 20000, 0);
    gpio_init(DIR_RIGHT, GPO, GPIO_HIGH, GPO_PUSH_PULL);

    motor_pid_init();
}

void task_state_machine(void)
{
    static int start_tick = 0, stop_tick = 0, back_idle_tick = 0;
    if (motor.state == STATE_MOVING || motor.state == STATE_POSITIONING || motor.state == STATE_TURNING)
    {
        send_speed_and_edge(encoder.get_100_ms_count, encoder.edge_percent); // 发送速度和边沿百分比
    }
    switch (motor.state)
    {
    case STATE_IDLE:
        // 空闲状态，等待指令
        if (motor.stop == 0)
        {
            start_tick += 5;
            if (start_tick >= 100)
            {
                start_tick = 0;
                uart_send_packet(CAR_CONDI_START, NULL, 0); // 发送开始指令
            }
            motor.start_delay_count += 5;
            if (motor.start_delay_count >= motor.start_delay_ms)
            {
                motor.start_delay_count = 0;     // 重置启动延时计数
                motor.count_turn++;              // 检测到左转，计数加1
                motor.position_control = 1;      // 开启位置控制开关
                encoder.left = 0;                // 重置左编码器
                encoder.right = 0;               // 重置右编码器
                motor.state = STATE_POSITIONING; // 检测到左转，进入位置控制状态
                break;
            }
        }
        else
        {
            motor.count_turn = 0;       // 重置转向计数
            motor.position_control = 0; // 关闭位置控制开关
            motor.turn90_on = 0;        // 关闭转向开关
            break;
        }
        break;
    case STATE_POSITIONING:
        // 位置控制状态，执行位置控制逻辑
        if (motor.stop == 1)
        {
            motor.state = STATE_STOP; // 如果停止，返回停止状态
            break;
        }
        else if (motor.position_control == 0)
        {
            motor.go_forward = 0; // 停止前进
            motor.turn90_on = 1;  // 开启转向开关
            motor.turn90_target_angle = attitude_module_instance.pose_module.data.yaw + 90;
            motor.state = STATE_TURNING; // 如果到达目标位置，进入转向状态
        }
        break;
    case STATE_TURNING:
        // 转向状态，执行转向逻辑
        if (motor.stop == 1)
        {
            motor.state = STATE_STOP; // 如果停止，返回空闲状态
            break;
        }
        else if (motor.turn90_on == 0)
        {
            motor.go_forward = 1;       // 前进
            motor.state = STATE_MOVING; // 如果转向完成，返回移动状态
        }
        break;
    case STATE_MOVING:
        // 移动状态，执行移动逻辑
        if (motor.stop == 1)
        {
            motor.state = STATE_STOP; // 如果停止，返回空闲状态
            break;
        }
        else if (is_left_turn_detected())
        {
            motor.count_turn++;                         // 检测到左转，计数加1
            if (motor.count_turn > (motor.set_lap * 4)) // 每圈4次左转
            {
                motor.count_turn = 0;     // 重置转向计数
                motor.stop = 1;           // 停止电机
                motor.go_forward = 0;     // 停止前进
                motor.state = STATE_STOP; // 如果未停止，进入停止状态
                break;
            }
            motor.position_control = 1;      // 开启位置控制开关
            motor.state = STATE_POSITIONING; // 检测到左转，进入位置控制状态
        }
        break;
    case STATE_STOP:
        // 停止状态，等待指令
        back_idle_tick += 5;
        if (back_idle_tick >= 1000)
        {
            back_idle_tick = 0;
            motor.state = STATE_IDLE;
            break;
        }
        stop_tick += 5;
        if (stop_tick >= 100)
        {
            stop_tick = 0;
            uart_send_packet(CAR_CONDI_STOP, NULL, 0); // 发送停止指令
        }
        motor.count_turn = 0;       // 重置转向计数
        motor.position_control = 0; // 关闭位置控制开关
        motor.turn90_on = 0;        // 关闭转向开关
        break;
    default:
        break;
    }
}

void motor_pid(void)
{
    // 缓慢加速
    if (motor.base_speed < motor.target_speed)
    {
        motor.base_speed += motor.acceleration_step;

        // 防止超出目标速度
        if (motor.base_speed > motor.target_speed)
            motor.base_speed = motor.target_speed;
    }
    else
    {
        motor.base_speed = motor.target_speed; // 达到目标速度后保持
    }
    // 陀螺仪
    Positional_PID_Calc(&pid_angle, 0, imu660ra_gyro_z);
    // 灰度传感器
    if (motor.gray_on)
    {
        motor.gray_error = calculate_line_error(Normal);
    }
    else
    {
        motor.gray_error = 0;
    }
    Positional_PID_Calc(&pid_gray, 0, motor.gray_error);
    // 位置闭环
    if (motor.position_control)
    {
        // 位置控制时不使用灰度
        if (update_motor_speed_by_position())
        {
            motor.base_speed = motor.position_speed; // 到达目标位置后，使用位置控制速度
            motor.position_control = 0;              // 关闭位置控制开关
        }
        // motor_move_to_position();
    }
    else if (motor.turn90_on)
    {
        if (turn_left_to_angle(motor.turn90_target_angle))
        {
            motor.base_speed = motor.turn90_speed;
            motor.turn90_on = 0;
        }
    }
    else if (motor.stop || motor.state == STATE_IDLE || motor.state == STATE_STOP)
    {
        motor.left_speed = 0;
        motor.right_speed = 0;
    }
    else
    {
        motor.left_speed = motor.base_speed - pid_gray.output - pid_angle.output;
        motor.right_speed = motor.base_speed + pid_gray.output + pid_angle.output;
    }
    // 计算占空比
    motor.avg_speed = (motor.left_speed + motor.right_speed) / 2;
    Incremental_PID_Calc(&pid_left, (float)motor.left_speed, (float)encoder.left);
    Incremental_PID_Calc(&pid_right, (float)motor.right_speed, (float)encoder.right);
    if (motor.stop || motor.state == STATE_IDLE || motor.state == STATE_STOP)
    {
        pid_left.output = 0;
        pid_right.output = 0; // 停止时占空比为0
    }
    motor.left_duty = pid_left.output;
    motor.right_duty = pid_right.output;
    motor_set(MOTOR_LEFT, motor.left_duty);
    motor_set(MOTOR_RIGHT, motor.right_duty);
    // motor_caulculate_duty();
}

// 左转90度
uint8_t turn_left_to_angle(float target_angle)
{
    // 容差，例如目标角度±2度内就认为到位
    // float angle_tolerance = 2.0;

    // 差值计算（考虑角度环绕）
    float angle_error = target_angle - attitude_module_instance.pose_module.data.yaw;
    float now_angle_tolerance = motor.angle_tolerance; // 使用角度容差
    // 角度归一化到 [-180, 180]
    while (angle_error > 180)
        angle_error -= 360;
    while (angle_error < -180)
        angle_error += 360;

    // if (motor.count_turn % 4 == 0)
    // {
    //     now_angle_tolerance = motor.angle_tolerance_4;
    // }

    if (fabs(angle_error) <= now_angle_tolerance)
    {
        // 到达目标角度，停止
        // motor.left_speed = motor.turn90_base_speed - pid_angle.output;
        // motor.right_speed = motor.turn90_base_speed + pid_angle.output;
        motor.left_speed = -pid_angle.output;
        motor.right_speed = +pid_angle.output;
        return 1;
    }
    else
    {
        // 原地左转
        motor.left_speed = motor.turn90_base_speed - motor.turn90_speed;
        motor.right_speed = motor.turn90_base_speed + motor.turn90_speed;
    }
    return 0;
}

// 位置闭环控制
uint8_t update_motor_speed_by_position(void)
{
    uint8_t left_reached = 0, right_reached = 0;
    // 计算位置误差
    if (motor.count_turn == 1)
    {
        motor.left_pos_error = encoder.add_left - motor.first_target_position;
        motor.right_pos_error = encoder.add_right - motor.first_target_position;
    }
    else
    {
        motor.left_pos_error = encoder.add_left - motor.target_position;
        motor.right_pos_error = encoder.add_right - motor.target_position;
    }

    if (abs(motor.left_pos_error) <= motor.position_tolerance)
    {
        motor.left_speed = 0;
        left_reached = 1; // 左电机到达目标位置
    }
    else if (motor.left_pos_error < 0)
        motor.left_speed = motor.position_speed;
    else
        motor.left_speed = -motor.position_speed;

    if (abs(motor.right_pos_error) <= motor.position_tolerance)
    {
        motor.right_speed = 0;
        right_reached = 1; // 右电机到达目标位置
    }
    else if (motor.right_pos_error < 0)
        motor.right_speed = motor.position_speed;
    else
        motor.right_speed = -motor.position_speed;

    // 加上角度修正
    motor.left_speed -= pid_angle.output;
    motor.right_speed += pid_angle.output;
    // 如果左右轮都到达目标位置，返回 true，否则返回 false
    if (left_reached && right_reached)
    {
        return 1; // 已经到达目标位置
    }

    return 0; // 未到达目标位置
}

// 停车判断
uint8_t is_stop(void)
{
    if (motor.stop == 1)
    {
        return 1; // 停止状态
    }
    else
    {
        return 0; // 非停止状态
    }
}

void motor_move_to_position(void)
{
    // TODO: 实现电机移动到指定位置的功能
    // 计算占空比
    // Positional_PID_Calc(&pid_left_position, (float)motor.target_position, (float)encoder.add_left);
    // Positional_PID_Calc(&pid_right_position, (float)motor.target_position, (float)encoder.add_right);
    // motor.left_duty = pid_left_position.output;
    // motor.right_duty = pid_right_position.output;
    // motor_set(MOTOR_LEFT, motor.left_duty);
    // motor_set(MOTOR_RIGHT, motor.right_duty);
    //
    Positional_PID_Calc(&pid_left_position, (float)motor.target_position, (float)encoder.add_left);
    Positional_PID_Calc(&pid_right_position, (float)motor.target_position, (float)encoder.add_right);
    motor.left_speed = pid_left_position.output - pid_angle.output;
    motor.right_speed = pid_right_position.output + pid_angle.output;
}

void motor_caulculate_duty(void)
{
    // 计算占空比
    Incremental_PID_Calc(&pid_left, (float)motor.left_speed, (float)encoder.left);
    Incremental_PID_Calc(&pid_right, (float)motor.right_speed, (float)encoder.right);
    motor.left_duty = pid_left.output;
    motor.right_duty = pid_right.output;
    motor_set(MOTOR_LEFT, motor.left_duty);
    motor_set(MOTOR_RIGHT, motor.right_duty);
}

void motor_set(MotorSide side, float pwm_set)
{
    int dir_pin, pwm_channel;

    // 根据左右电机设置对应引脚和PWM通道
    if (side == MOTOR_LEFT)
    {
        dir_pin = DIR_LEFT;
        pwm_channel = PWM_LEFT;
    }
    else
    {
        dir_pin = DIR_RIGHT;
        pwm_channel = PWM_RIGHT;
    }

    // 设置方向和占空比
    if (pwm_set >= 0)
    {
        gpio_set_level(dir_pin, 1);
        pwm_set_duty(pwm_channel, pwm_set);
    }
    else
    {
        gpio_set_level(dir_pin, 0);
        pwm_set_duty(pwm_channel, -pwm_set);
    }
}

/**************************************************************************
函数功能：增量式PID参数的初始化
入口参数：pid指针、初始化设定的p、i、d值、输出限幅值
返回  值：无
**************************************************************************/
void Incremental_PID_Init(PID *pid, float p, float i, float d, float maxOutput)
{
    pid->kp = p;
    pid->ki = i;
    pid->kd = d;
    pid->maxOutput = maxOutput;
}
/**************************************************************************
函数功能：增量PI控制器
入口参数：pid指针、目标值、反馈值
返回  值：无
根据增量式离散PID公式
pwm+=Kp[e（k）-e(k-1)]+Ki*e(k)+Kd[e(k)-2e(k-1)+e(k-2)]
e(k)代表本次偏差
e(k-1)代表上一次的偏差  以此类推
pwm代表增量输出
在我们的速度控制闭环系统里面，只使用PI控制
pwm+=Kp[e（k）-e(k-1)]+Ki*e(k)
**************************************************************************/
void Incremental_PID_Calc(PID *pid, float set_value, float get_value)
{
    pid->error = set_value - get_value; // 计算偏差
    pid->output += pid->kp * (pid->error - pid->lastError) + pid->ki * pid->error +
                   pid->kd * (pid->error - 2 * pid->lastError + pid->lastlastError); // 增量式PI控制器
    pid->lastlastError = pid->lastError;                                             // 保存上上次误差
    pid->lastError = pid->error;                                                     // 保存上一次偏差

    if (pid->output > pid->maxOutput)
        pid->output = pid->maxOutput;
    else if (pid->output < -pid->maxOutput)
        pid->output = -pid->maxOutput; // 输出限幅
}

/**************************************************************************
函数功能：位置式PID参数的初始化
入口参数：pid指针、初始化设定的p、i、d值、积分限幅值、输出限幅值
返回  值：无
**************************************************************************/
void Positional_PID_Init(PID *pid, float p, float i, float d, float maxI, float maxOutput)
{
    pid->kp = p;
    pid->ki = i;
    pid->kd = d;
    pid->maxIntegral = maxI;
    pid->maxOutput = maxOutput;
}

// 进行一次pid计算
// 参数为(pid结构体,目标值,反馈值)，计算结果放在pid结构体的output成员中
/**************************************************************************
函数功能：位置式PID控制器
入口参数：pid指针、目标值、反馈值
返回  值：无
根据位置式离散PID公式
**************************************************************************/
void Positional_PID_Calc(PID *pid, float set_value, float get_value)
{
    float dout, pout;
    // 更新数据
    pid->lastError = pid->error;        // 将旧error存起来
    pid->error = set_value - get_value; // 计算新error

    // 计算微分
    dout = (pid->error - pid->lastError) * pid->kd;
    // 计算比例
    pout = pid->error * pid->kp;
    // 计算积分
    pid->integral += pid->error * pid->ki;

    // 积分限幅
    if (pid->integral > pid->maxIntegral)
        pid->integral = pid->maxIntegral;
    else if (pid->integral < -pid->maxIntegral)
        pid->integral = -pid->maxIntegral;
    // 计算输出
    pid->output = pout + dout + pid->integral;
    // 输出限幅
    if (pid->output > pid->maxOutput)
        pid->output = pid->maxOutput;
    else if (pid->output < -pid->maxOutput)
        pid->output = -pid->maxOutput;
}
