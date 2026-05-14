#ifndef ENCODER_H
#define ENCODER_H

#include "zf_common_headfile.h"

typedef struct
{
    int16 left_angle;
    int16 left;
    int32 total_left, add_left;

    int16 right_angle;
    int16 right;
    int32 total_right, add_right;

    int32 edge_left, edge_right, edge_total, edge_1m_count; // 累计1m计数为50200
    float edge_percent;                                     // 边沿百分比

    int32 one_hundred_ms_count, get_100_ms_count; // 100ms计数
    int32 count_100ms;                            // 100ms计时器
} Encoder_t;

void init_encoder(void);
void get_encoder(void);

extern Encoder_t encoder;

#endif
