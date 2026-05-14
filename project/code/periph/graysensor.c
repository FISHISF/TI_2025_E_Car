#include "graysensor.h"
#include "motor.h"

// 传感器位置权重：从左到右分别为 -15.5, -8.5, -4.5, -1.5, 1.5, 4.5, 8.5, 15.5
float sensor_positions[8] = {-15.5f, -8.5f, -4.5f, -1.5f, 1.5f, 4.5f, 8.5f, 15.5f};

No_MCU_Sensor sensor = {0};
unsigned char Digital = {0};
unsigned char digital_bits[8] = {0};
unsigned short Anolog[8] = {0};
unsigned short white[8] = {3044, 2752, 2388, 2852, 2552, 2005, 2767, 1881};
unsigned short black[8] = {747, 452, 334, 639, 412, 425, 796, 538};
unsigned short Normal[8] = {0};

uint8_t write_white = 0; // 用于标记是否写入白色值
uint8_t write_black = 0; // 用于标记是否写入黑色值

uint16 adc_value = 0; // 用于存储灰度传感器的 ADC 值

float error = 0.0f; // 用于存储计算的误差值

void init_gray_sensor(void)
{
    // 000-ch1 111-ch5
    gpio_init(Gray_Address_AD0, GPO, 1, GPO_PUSH_PULL);
    gpio_init(Gray_Address_AD1, GPO, 1, GPO_PUSH_PULL);
    gpio_init(Gray_Address_AD2, GPO, 1, GPO_PUSH_PULL);

    adc_init(ADC0_CH2_A25, ADC_12BIT); // 初始化对应 ADC 通道为对应精度
    // while (1)
    // {
    //     No_MCU_Ganv_Sensor_Init_Frist(&sensor);
    //     No_Mcu_Ganv_Sensor_Task_Without_tick(&sensor);
    //     Get_Anolog_Value(&sensor, Anolog)
    //     printf("Anolog %d,%d,%d,%d,%d,%d,%d,%d\r\n", Anolog[0], Anolog[1], Anolog[2], Anolog[3], Anolog[4], Anolog[5], Anolog[6], Anolog[7]);
    //     system_delay_ms(500); // 延时1秒
    // }

    No_MCU_Ganv_Sensor_Init(&sensor, white, black);

    // while (1)
    // {
    //     // 无时基传感器常规任务，包含模拟量，数字量，归一化量
    //     No_Mcu_Ganv_Sensor_Task_Without_tick(&sensor);
    //     // 有时基传感器常规任务，包含模拟量，数字量，归一化量
    //     //			No_Mcu_Ganv_Sensor_Task_With_tick(&sensor)
    //     // 获取传感器数字量结果(只有当有黑白值传入进去了之后才会有这个值！！)
    //     Digital = Get_Digital_For_User(&sensor);
    //     printf("Digital %d-%d-%d-%d-%d-%d-%d-%d\r\n", (Digital >> 0) & 0x01, (Digital >> 1) & 0x01, (Digital >> 2) & 0x01, (Digital >> 3) & 0x01, (Digital >> 4) & 0x01, (Digital >> 5) & 0x01, (Digital >> 6) & 0x01, (Digital >> 7) & 0x01);

    //     // 获取传感器模拟量结果(有黑白值初始化后返回1 没有返回 0)
    //     if (Get_Anolog_Value(&sensor, Anolog))
    //     {
    //         printf("Anolog %d-%d-%d-%d-%d-%d-%d-%d\r\n", Anolog[0], Anolog[1], Anolog[2], Anolog[3], Anolog[4], Anolog[5], Anolog[6], Anolog[7]);
    //     }

    //     // 获取传感器归一化结果(只有当有黑白值传入进去了之后才会有这个值！！有黑白值初始化后返回1 没有返回 0)
    //     if (Get_Normalize_For_User(&sensor, Normal))
    //     {
    //         printf("Normalize %d-%d-%d-%d-%d-%d-%d-%d\r\n", Normal[0], Normal[1], Normal[2], Normal[3], Normal[4], Normal[5], Normal[6], Normal[7]);
    //     }
    //     // 经典版理论性能1khz，只需要delay1ms，青春版100hz，需要delay10ms，否则不能正常使用
    //     system_delay_ms(500);
    // }
}

void write_white_black_values(void)
{
    if (write_white)
    {
        for(int i = 0; i < 8; i++)
        {
            white[i] = Anolog[i]; // 将模拟值写入白色阈值
        }
        No_MCU_Ganv_Sensor_Init(&sensor, white, black);
        write_white = 0; // 写入后重置标志位
    }
    if (write_black)
    {
        for (int i = 0; i < 8; i++)
        {
            black[i] = Anolog[i]; // 将模拟值写入黑色阈值
        }
        No_MCU_Ganv_Sensor_Init(&sensor, white, black);
        write_black = 0; // 写入后重置标志位
    }
}

void gray_sensor_task(void)
{
    // 无时基传感器常规任务，包含模拟量，数字量，归一化量
    No_Mcu_Ganv_Sensor_Task_Without_tick(&sensor);
    // 有时基传感器常规任务，包含模拟量，数字量，归一化量
    // No_Mcu_Ganv_Sensor_Task_With_tick(&sensor)
    // 获取传感器数字量结果(只有当有黑白值传入进去了之后才会有这个值！！)
    Digital = Get_Digital_For_User(&sensor);
    for (int i = 0; i < 8; i++)
    {
        digital_bits[i] = (Digital >> i) & 0x01;
    }
    // 获取传感器模拟量结果(有黑白值初始化后返回1 没有返回 0)
    Get_Anolog_Value(&sensor, Anolog);
    // 获取传感器归一化结果(只有当有黑白值传入进去了之后才会有这个值！！有黑白值初始化后返回1 没有返回 0)
    Get_Normalize_For_User(&sensor, Normal);
}

uint8_t is_left_turn_detected(void)
{
    if (digital_bits[0] == 0 && digital_bits[1] == 0 && digital_bits[2] == 0)
    {
        // 检测到左直角弯，进行左转
        return 1;
    }
    return 0;
}

float calculate_line_error(unsigned short *analog_data)
{
    float weighted_sum = 0.0f;
    float total_weight = 0.0f;

    for (int i = 0; i < 8; i++)
    {
        if (!digital_bits[i])
        {
            float weight = (float)(motor.gray_threshold - analog_data[i]); // 修改：权重为阈值与当前值的差值
            weighted_sum += sensor_positions[i] * weight;
            total_weight += weight;
        }
    }

    return (total_weight > 0) ? (weighted_sum / total_weight) : 0.0f;
}

uint16 adc_get_value(void)
{
    return adc_convert(ADC0_CH2_A25);
}

/* 函数功能：采集8个通道的模拟值并进行均值滤波
   参数说明：result - 存储8个通道处理结果的数组 */
void Get_Analog_value(unsigned short *result)
{
    unsigned char i, j;
    unsigned int Anolag = 0;

    // 遍历8个传感器通道（3位地址线组合）
    for (i = 0; i < 8; i++)
    {
        // 通过地址线组合切换传感器通道（注意取反逻辑）
        Switch_Address_0((i >> 0) & 0x01); // 提取 bit0
        Switch_Address_1((i >> 1) & 0x01); // 提取 bit1
        Switch_Address_2((i >> 2) & 0x01); // 提取 bit2

        // 每个通道采集8次ADC值进行均值滤波
        for (j = 0; j < 8; j++)
        {
            Anolag += Get_adc_of_user(); // 累加ADC采样值
        }
        if (!Direction)
            result[i] = Anolag / 8; // 计算平均值
        else
            result[7 - i] = Anolag / 8; // 计算平均值
        Anolag = 0;                     // 重置累加器
    }
}

/* 函数功能：将模拟值转换为数字信号（二值化处理）
   参数说明：
   adc_value - 原始ADC值数组
   Gray_white - 白色阈值数组
   Gray_black - 黑色阈值数组
   Digital - 输出的数字信号（按位表示） */
void convertAnalogToDigital(unsigned short *adc_value, unsigned short *Gray_white, unsigned short *Gray_black, unsigned char *Digital)
{
    for (int i = 0; i < 8; i++)
    {
        if (adc_value[i] > Gray_white[i])
        {
            *Digital |= (1 << i); // 超过白阈值置1（白色）
        }
        else if (adc_value[i] < Gray_black[i])
        {
            *Digital &= ~(1 << i); // 低于黑阈值置0（黑色）
        }
        // 中间灰度值保持原有状态
    }
}

/* 函数功能：归一化ADC值到指定范围
   参数说明：
   adc_value - 原始ADC值数组
   Normal_factor - 归一化系数数组
   Calibrated_black - 校准黑值数组
   result - 存储归一化结果的数组
   bits - ADC最大量程值（如255/1024等） */
void normalizeAnalogValues(unsigned short *adc_value, double *Normal_factor, unsigned short *Calibrated_black, unsigned short *result, double bits)
{
    for (int i = 0; i < 8; i++)
    {
        unsigned short n;
        // 计算归一化值（减去黑电平后缩放）
        if (adc_value[i] < Calibrated_black[i])
            n = 0; // 低于黑电平归零
        else
            n = (adc_value[i] - Calibrated_black[i]) * Normal_factor[i];

        // 限幅处理
        if (n > bits)
        {
            n = bits;
        }
        result[i] = n;
    }
}

/* 函数功能：传感器结构体初始化（首次初始化）
   参数说明：sensor - 传感器结构体指针 */
void No_MCU_Ganv_Sensor_Init_Frist(No_MCU_Sensor *sensor)
{
    // 清零所有校准数据和状态
    memset(sensor->Calibrated_black, 0, 16);
    memset(sensor->Calibrated_white, 0, 16);
    memset(sensor->Normal_value, 0, 16);
    memset(sensor->Analog_value, 0, 16);

    // 初始化归一化系数
    for (int i = 0; i < 8; i++)
    {
        sensor->Normal_factor[i] = 0.0;
    }

    // 初始化状态变量
    sensor->Digital = 0;
    sensor->Time_out = 0;
    sensor->Tick = 0;
    sensor->ok = 0; // 标记未完成校准
}

/* 函数功能：传感器完整初始化（带校准参数）
   参数说明：
   sensor - 传感器结构体指针
   Calibrated_white - 校准白值数组
   Calibrated_black - 校准黑值数组 */
void No_MCU_Ganv_Sensor_Init(No_MCU_Sensor *sensor, unsigned short *Calibrated_white, unsigned short *Calibrated_black)
{
    No_MCU_Ganv_Sensor_Init_Frist(sensor);

    // 根据配置设置ADC量程
    if (Sensor_ADCbits == _8Bits)
        sensor->bits = 255.0;
    else if (Sensor_ADCbits == _10Bits)
        sensor->bits = 1024.0;
    else if (Sensor_ADCbits == _12Bits)
        sensor->bits = 4096.0;
    else if (Sensor_ADCbits == _14Bits)
        sensor->bits = 16384.0;

    // 设置采样超时时间（基础版/青春版）
    if (Sensor_Edition == Class)
        sensor->Time_out = 1;
    else
        sensor->Time_out = 10;

    double Normal_Diff[8];
    unsigned short temp;

    for (int i = 0; i < 8; i++)
    {
        // 确保白值 > 黑值（必要时交换）
        if (Calibrated_black[i] >= Calibrated_white[i])
        {
            temp = Calibrated_white[i];
            Calibrated_white[i] = Calibrated_black[i];
            Calibrated_black[i] = temp;
        }

        // 计算灰度阈值（1:2和2:1分界点）
        sensor->Gray_white[i] = (Calibrated_white[i] * 2 + Calibrated_black[i]) / 3;
        sensor->Gray_black[i] = (Calibrated_white[i] + Calibrated_black[i] * 2) / 3;

        // 保存校准数据
        sensor->Calibrated_black[i] = Calibrated_black[i];
        sensor->Calibrated_white[i] = Calibrated_white[i];

        // 处理无效校准数据（全黑/全白/相等情况）
        if ((Calibrated_white[i] == 0 && Calibrated_black[i] == 0) ||
            (Calibrated_white[i] == Calibrated_black[i]))
        {
            sensor->Normal_factor[i] = 0.0; // 无效通道
            continue;
        }

        // 计算归一化系数
        Normal_Diff[i] = (double)Calibrated_white[i] - (double)Calibrated_black[i];
        sensor->Normal_factor[i] = sensor->bits / Normal_Diff[i];
    }
    sensor->ok = 1; // 标记初始化完成
}

/* 函数功能：传感器主任务（无定时器版本）*/
void No_Mcu_Ganv_Sensor_Task_Without_tick(No_MCU_Sensor *sensor)
{
    Get_Analog_value(sensor->Analog_value);                                                                                           // 采集数据
    convertAnalogToDigital(sensor->Analog_value, sensor->Gray_white, sensor->Gray_black, &sensor->Digital);                           // 二值化处理
    normalizeAnalogValues(sensor->Analog_value, sensor->Normal_factor, sensor->Calibrated_black, sensor->Normal_value, sensor->bits); // 归一化处理
}

/* 函数功能：传感器主任务（带定时器版本）*/
void No_Mcu_Ganv_Sensor_Task_With_tick(No_MCU_Sensor *sensor)
{
    if (sensor->Tick >= sensor->Time_out) // 检查是否到达采样周期
    {
        // 执行数据采集和处理
        Get_Analog_value(sensor->Analog_value);
        convertAnalogToDigital(sensor->Analog_value, sensor->Gray_white, sensor->Gray_black, &sensor->Digital);
        normalizeAnalogValues(sensor->Analog_value, sensor->Normal_factor, sensor->Calibrated_black, sensor->Normal_value, sensor->bits);
        sensor->Tick = 0; // 重置定时器
    }
}

/* 函数功能：定时器tick递增 */
void Task_tick(No_MCU_Sensor *sensor)
{
    sensor->Tick++;
}

/* 函数功能：获取数字信号状态 */
unsigned char Get_Digital_For_User(No_MCU_Sensor *sensor)
{
    return sensor->Digital; // 返回8位数字状态（每位对应一个传感器）
}

/* 函数功能：获取归一化后的数据
   返回值：1-成功 0-未初始化 */
unsigned char Get_Normalize_For_User(No_MCU_Sensor *sensor, unsigned short *result)
{
    if (!sensor->ok)
        return 0;
    else
    {
        memcpy(result, sensor->Normal_value, 16); // 拷贝归一化数据
        return 1;
    }
}

/* 函数功能：获取原始校准数据
   返回值：1-成功 0-未初始化 */
unsigned char Get_Anolog_Value(No_MCU_Sensor *sensor, unsigned short *result)
{

    Get_Analog_value(sensor->Analog_value); // 重新采集数据
    memcpy(result, sensor->Analog_value, 16);
    if (!sensor->ok)
        return 0;
    else
        return 1;
}
