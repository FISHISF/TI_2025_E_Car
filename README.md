# TI_2025_E_Car

2025 年全国大学生电子设计竞赛 E 题「简易自行瞄准装置」小车端程序。

本仓库只包含小车底盘控制代码，云台/视觉端代码在队友仓库：<https://github.com/Thybing/TI-Cup2025-E>。

## 项目简介

本工程基于 TI MSPM0G3507 与逐飞 MSPM0G3507 开源库开发，使用 Keil MDK 工程组织代码。小车端负责完成底盘运动控制、灰度循迹、直角转向、编码器位置/速度反馈、IMU 姿态更新，并通过 UART2 向 RT1064/云台端发送小车当前行驶段、转向状态、速度与边沿进度等信息。

程序启动后默认停车，可通过板载按键和 IPS200 菜单修改调试参数。任务开始后，小车先执行启动延时和初段位置闭环，随后进入“循迹前进 - 直角检测 - 定距前进 - 左转 90 度”的循环；每圈按 4 次左转计数，达到设置圈数后自动停车并持续上报停止状态。

## 主要功能

- 双电机闭环控制：左右电机分别使用增量式 PI 控制速度，PWM + 方向引脚输出。
- 灰度循迹：8 路灰度传感器采样、黑白标定、归一化与二值化，按传感器权重计算巡线误差。
- 直角识别与转向：检测左侧 3 路灰度触发直角，结合 IMU yaw 角完成 90 度左转。
- 编码器反馈：读取左右绝对值编码器，计算速度、定距位置误差、累计里程与 1 m 边沿百分比。
- IMU 姿态解算：使用 IMU660RA，启动时计算陀螺仪零漂，运行中更新姿态角。
- 任务状态机：`IDLE -> POSITIONING -> TURNING -> MOVING -> STOP`，统一管理起步、行驶、转向和停车。
- 人机调参菜单：通过 4 个按键和 IPS200 屏幕调整 PID、圈数、速度、转向容差、灰度标定等参数。
- UART2 通信：向上位/云台控制器发送开始、停止、转向和不同边段的状态包。

## 硬件与引脚

主控与外设：

- 主控：TI MSPM0G3507
- 开发库：逐飞 MSPM0G3507 开源库
- 显示：IPS200 SPI 屏幕
- IMU：IMU660RA
- 灰度：8 路无 MCU 灰度传感器
- 编码器：左右绝对值编码器
- 通信：UART2，115200 baud

关键引脚在代码中的定义：

| 功能 | 引脚/通道 |
| --- | --- |
| 左电机 PWM | `PWM_TIM_G6_CH0_B10` |
| 左电机方向 | `B11` |
| 右电机 PWM | `PWM_TIM_G8_CH0_A26` |
| 右电机方向 | `A27` |
| 灰度 ADC | `ADC0_CH2_A25` |
| 灰度地址线 | `Gray_Address_AD0/AD1/AD2` |
| 按键 | `B0`, `B1`, `A31`, `A30` |
| UART2 TX/RX | `B15`, `B16` |

## 通信协议

串口初始化在 `project/code/periph/send_to_rt1064.c`，使用 UART2，波特率 115200。

数据包格式：

```text
FS CMD PAYLOAD CHK FE
```

- `FS = 0x7B`：帧头
- `FE = 0x7D`：帧尾
- `BS = 0x7C`：转义字节
- `CHK`：从 `FS`、`CMD` 到 payload 的逐字节异或校验
- payload 中若出现 `FS`、`FE`、`BS`，会发送 `BS` 与 `byte ^ BS`

状态命令：

| 命令 | 值 | 含义 |
| --- | --- | --- |
| `CAR_CONDI_AC` | `0x01` | A -> C 边段行驶 |
| `CAR_CONDI_CD` | `0x02` | C -> D 边段行驶 |
| `CAR_CONDI_DB` | `0x03` | D -> B 边段行驶 |
| `CAR_CONDI_BA` | `0x04` | B -> A 边段行驶 |
| `CAR_CONDI_TURN` | `0x05` | 正在转向 |
| `CAR_CONDI_STOP` | `0x06` | 小车停止 |
| `CAR_CONDI_START` | `0x07` | 小车启动 |

行驶/转向状态会携带 8 字节 payload：`float speed` + `float edge_percent`，分别表示 100 ms 编码器计数速度与当前 1 m 边沿进度百分比。

## 目录结构

```text
libraries/
  sdk/                 TI MSPM0 SDK、CMSIS、启动文件与 SysConfig 输出
  zf_common/           逐飞通用层
  zf_driver/           逐飞外设驱动
  zf_device/           逐飞设备驱动，如 IPS200、IMU、编码器
  zf_components/       逐飞调试/助手组件
project/
  code/
    attitude_algorithm/ 姿态解算与姿态数学
    button/             按键事件库
    menu_nest_lib/      屏幕菜单库
    periph/             小车业务外设：电机、编码器、灰度、PIT、UART
  user/
    src/main.c          程序入口、菜单配置、系统初始化
    src/isr.c           中断入口分发
    inc/isr.h
  keil/                 Keil MDK 工程文件
```

## 构建与下载

1. 使用 Keil MDK 5.37 或兼容版本打开：

   ```text
   project/keil/SeekFree_MSPM0G3507_Device_Library.uvprojx
   ```

2. 确认目标芯片为 MSPM0G3507，工程包含 `libraries`、`project/code`、`project/user` 下的源码。
3. 编译工程并通过调试器下载到 MSPM0G3507。

仓库已忽略 Keil 编译输出目录和用户本机界面状态文件，重新编译后生成的 `Objects/`、`Listings/`、日志文件不会进入版本控制。

## 调试入口

主菜单由 `init_menu_nest()` 创建，常用调参项包括：

- `task`：停车开关、目标圈数、起步延时、目标速度、位置目标、转向计数等。
- `motor`：左右轮速度 PI 参数。
- `track`：灰度巡线 PD 与角速度修正参数。
- `graysensor`：黑白标定值、归一化值、二值化状态。
- `turn90`：转向速度、基础速度、角度容差。
- `motor_position`：定距前进目标、速度、容差。
- `send_to_rt1064`：通信相关运行量，包括边沿计数、边沿百分比、速度。
- `IMU`：yaw 和 z 轴角速度。

## 关键代码

- `project/user/src/main.c`：系统初始化、菜单注册、主循环。
- `project/code/periph/pit.c`：10 ms 按键/姿态任务，5 ms 灰度、编码器、状态机和电机闭环任务。
- `project/code/periph/motor.c`：任务状态机、电机 PID、位置闭环、90 度转向。
- `project/code/periph/graysensor.c`：8 路灰度采样、标定、归一化、巡线误差和左转检测。
- `project/code/periph/encoder.c`：左右编码器读取、位置累计、边沿百分比和 100 ms 速度统计。
- `project/code/periph/send_to_rt1064.c`：UART2 通信协议封包和状态上报。
- `project/code/attitude_algorithm/`：IMU 数据读取、陀螺仪零漂修正和姿态解算。

## 备注

本仓库面向比赛工程复现与代码备份，参数与引脚均按实际参赛车配置保留。若更换底盘、电机、编码器或灰度传感器，需要重新标定灰度黑白值，并调整速度、转向容差和 PID 参数。
