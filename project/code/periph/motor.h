#ifndef MOTOR_H
#define MOTOR_H

#include "zf_common_headfile.h"

#define CLAMP(val, min, max) (((val) > (max)) ? (max) : ((val) < (min)) ? (min) \
                                                                        : (val))

#define PWM_LEFT (PWM_TIM_G6_CH0_B10)
#define DIR_LEFT (B11)
#define PWM_RIGHT (PWM_TIM_G8_CH0_A26)
#define DIR_RIGHT (A27)

typedef enum
{
    MOTOR_LEFT,
    MOTOR_RIGHT
} MotorSide;

typedef struct
{
    float kp, ki, kd;                      // 三个系数
    float error, lastError, lastlastError; // 误差、上次误差、上上次误差
    float integral, maxIntegral;           // 积分、积分限幅
    float output, maxOutput;               // 输出、输出限幅
} PID;

typedef enum
{
    STATE_IDLE,        // 空闲状态
    STATE_MOVING,      // 移动状态
    STATE_POSITIONING, // 位置控制状态
    STATE_TURNING,     // 转向状态
    STATE_STOP         // 停止状态
} MotorState;

typedef struct
{
    float gray_error, gray_threshold;                  // 灰度传感器误差和阈值
    float angle_output;                                // 角度误差输出
    float base_speed, target_speed, acceleration_step; // 基础速度、目标速度、加速步长
    float left_speed, left_duty;
    float right_speed, right_duty;
    float avg_speed;                                                                                   // 平均速度
    float position_speed, turn90_speed, turn90_base_speed;                                             // 位置控制速度、转向速度
    float angle_tolerance, turn90_target_angle, angle_tolerance_4;                                       // 角度误差阈值
    int32 start_delay_ms, start_delay_count;                                                           // 启动延时和计数
    int32 target_position, position_tolerance, left_pos_error, right_pos_error, first_target_position; // 目标位置
    uint8_t stop, gray_on, position_control, turn90_on, go_forward;                                    // 停止、灰度传感器启用、位置控制开关、转向开关
    uint8_t count_lap, set_lap, count_turn;                                                            // 圈数、转向计数
    MotorState state;
} Motor_t;

void init_motor(void);
void motor_pid_init(void);
void motor_set(MotorSide side, float pwm_set);
void motor_caulculate_duty(void);
void motor_pid(void);
void motor_move_to_position(void);
uint8_t update_motor_speed_by_position(void);
uint8_t turn_left_to_angle(float target_angle);
void task_state_machine(void);
uint8_t is_stop(void);

void Incremental_PID_Init(PID *pid, float p, float i, float d, float maxOutput);
void Incremental_PID_Calc(PID *pid, float set_value, float get_value);

void Positional_PID_Init(PID *pid, float p, float i, float d, float maxI, float maxOutput);
void Positional_PID_Calc(PID *pid, float set_value, float get_value);

extern Motor_t motor;
extern PID pid_left, pid_right, pid_gray, pid_angle, pid_left_position, pid_right_position;
#endif
