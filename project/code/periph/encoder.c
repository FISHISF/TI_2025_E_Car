// // 学习板上最多支持接入四个绝对值编码器
// #define ENCODER_INDEX_MAX (2)

// // 按照实际转速选择合适的采样周期 转速越快那么要求采样周期越短
// // 如果转速较高而采样周期过长 会导致一个采样周期内编码器转动超过一整圈 从而导致数据丢失
// // 因此需要选择合适的采样周期 默认 5ms 周期符合大多数使用场景
// #define ENCODER_SAMPLE_PERIOD_MS (5)

// volatile uint8_t pit_flag = 0;

// uint8 encoder_index = 0;
// int16 location_data[ENCODER_INDEX_MAX] = {0, 0};
// int16 offset_data[ENCODER_INDEX_MAX] = {0, 0};
#include "encoder.h"
#include "motor.h"

#define ENCODER_LEFT 2
#define ENCODER_RIGHT 3
#define ENCODER_INIT_TIME 500

Encoder_t encoder = {0};

void init_encoder(void)
{
    encoder.edge_1m_count = 50200; // 累计1m计数为50200

    absolute_encoder_init(ENCODER_LEFT);  // 初始化左侧编码器
    system_delay_ms(ENCODER_INIT_TIME);   // 等待编码器稳定
    absolute_encoder_init(ENCODER_RIGHT); // 初始化右侧编码器
    system_delay_ms(ENCODER_INIT_TIME);   // 等待编码器稳定
    // for (encoder_index = 0; encoder_index < ENCODER_INDEX_MAX; encoder_index++)
    // {
    //     if (absolute_encoder_init(encoder_index)) // 初始化4个编码器
    //     {

    //         printf("encoder %d fail\r\n", encoder_index + 1); // 提示编码器初始化失败
    //     }
    //     else
    //     {
    //         printf("encoder %d successfully\r\n", encoder_index + 1); // 提示编码器初始化成功
    //     }
    //     system_delay_ms(500);
    // }
}

void get_encoder(void)
{
    static int first_time = 1;

    encoder.left_angle = absolute_encoder_get_location(ENCODER_LEFT);
    encoder.left = absolute_encoder_get_offset(ENCODER_LEFT);

    encoder.right_angle = absolute_encoder_get_location(ENCODER_RIGHT);
    encoder.right = -absolute_encoder_get_offset(ENCODER_RIGHT);

    if (first_time)
    {
        // 第一次调用，只初始化，不累加
        first_time = 0;
    }
    else
    {
        // 位置闭环
        if (motor.position_control)
        {
            encoder.add_left += encoder.left;
            encoder.add_right += encoder.right;
        }
        else
        {
            encoder.add_left = 0; // 重置累计值
            encoder.add_right = 0;
        }
        // 计算边沿百分比
        if (motor.go_forward)
        {
            // 累计边沿计数
            encoder.edge_left += encoder.left;
            encoder.edge_right += encoder.right;
            encoder.edge_total = (encoder.edge_left + encoder.edge_right) / 2;                // 平均值作为总边沿计数
            encoder.edge_percent = (float)(encoder.edge_total * 100 / encoder.edge_1m_count); // 计算边沿百分比
            if (encoder.edge_percent > 100)
            {
                encoder.edge_percent = 100; // 限制边沿百分比最大值为100%
            }
            else if (encoder.edge_percent < 0)
            {
                encoder.edge_percent = 0; // 限制边沿百分比最小值为0%
            }
        }
        else
        {
            // 停止时重置边沿计数
            encoder.edge_left = 0;
            encoder.edge_right = 0;
            encoder.edge_total = 0;
            encoder.edge_percent = 0;
        }
        // 计算100ms计数值
        encoder.count_100ms += 5; // 每次调用增加5ms
        encoder.one_hundred_ms_count += (encoder.left + encoder.right) / 2;
        if (encoder.count_100ms >= 100)
        {
            encoder.count_100ms = 0;                                 // 重置100ms计数
            encoder.get_100_ms_count = encoder.one_hundred_ms_count; // 获取100ms计数
            encoder.one_hundred_ms_count = 0;                        // 重置100ms计数器
        }
        // 累计总计数
        encoder.total_left += encoder.left;
        encoder.total_right += encoder.right;
    }
}
