#include "send_to_rt1064.h"
#include "motor.h"
#include "encoder.h"

#define UART_INDEX (UART_2)
#define UART_BAUDRATE (115200)
#define UART_TX_PIN (UART2_TX_B15)
#define UART_RX_PIN (UART2_RX_B16)

#define UART_PRIORITY (UART2_INT_IRQn) // 对应串口中断的中断编号 在 MIMXRT1064.h 头文件中查看 IRQn_Type 枚举体

uint8 uart_get_data[64]; // 串口接收数据缓冲区
uint8 fifo_get_data[64]; // fifo 输出读出缓冲区

uint8 get_data = 0;         // 接收数据变量
uint32 fifo_data_count = 0; // fifo 数据个数

fifo_struct uart_data_fifo;

void send_speed_and_edge(float speed, float edge_percent)
{
    uint8_t payload[8];                      // 每个 float 占 4 字节
    float speed_float = speed;               // 将速度转换为 float 类型
    float edge_percent_float = edge_percent; // 将边沿百分比转换为 float 类型
    memcpy(&payload[0], &speed_float, 4);          // 速度
    memcpy(&payload[4], &edge_percent_float, 4);   // 位置

    if (motor.turn90_on)
    {
        uart_send_packet(CAR_CONDI_TURN, payload, 8); // 发送速度和边沿百分比
    }
    else
    {
        if (motor.count_turn % 4 == 1)
        {
            uart_send_packet(CAR_CONDI_AC, payload, 8);
        }
        else if (motor.count_turn % 4 == 2)
        {
            uart_send_packet(CAR_CONDI_CD, payload, 8);
        }
        else if (motor.count_turn % 4 == 3)
        {
            uart_send_packet(CAR_CONDI_DB, payload, 8);
        }
        else if (motor.count_turn % 4 == 0)
        {
            uart_send_packet(CAR_CONDI_BA, payload, 8);
        }
    }
}

void uart_send_packet(uint8_t cmd, const uint8_t *payload, uint8_t length)
{
    uint8_t chk = 0;
    chk ^= FS;
    chk ^= cmd;

    uart_write_byte(UART_2, FS);
    uart_write_byte(UART_2, cmd);

    for (uint8_t i = 0; i < length; i++)
    {
        chk ^= payload[i];
        if (payload[i] == FS || payload[i] == FE || payload[i] == BS)
        {
            uart_write_byte(UART_2, BS);
            uart_write_byte(UART_2, payload[i] ^ BS);
        }
        else
        {
            uart_write_byte(UART_2, payload[i]);
        }
    }

    if (chk == FS || chk == FE || chk == BS)
    {
        uart_write_byte(UART_2, BS);
        uart_write_byte(UART_2, chk ^ BS);
    }
    else
    {
        uart_write_byte(UART_2, chk);
    }

    uart_write_byte(UART_2, FE);
}

void init_uart(void)
{
    // fifo_init(&uart_data_fifo, FIFO_DATA_8BIT, uart_get_data, 64); // 初始化 fifo 挂载缓冲区

    uart_init(UART_2, UART_BAUDRATE, UART_TX_PIN, UART_RX_PIN); // 初始化串口

    // uart_set_interrupt_config(UART_INDEX, UART_INTERRUPT_CONFIG_RX_ENABLE); // 使能串口接收中断

    // interrupt_set_priority(UART_PRIORITY, 0); // 设置对应 UART_INDEX 的中断优先级为 0

    // uart_set_callback(UART_INDEX, uart_rx_interrupt_handler, NULL); // 定义中断接收函数

    // uart_write_string(UART_2, "UART Text."); // 输出测试信息
    // uart_write_byte(UART_2, '\r');           // 输出回车
    // uart_write_byte(UART_2, '\n');           // 输出换行
}
