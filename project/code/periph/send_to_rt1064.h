#ifndef SEND_TO_RT1064_H
#define SEND_TO_RT1064_H

#include "zf_common_headfile.h"

#define FS 0xA5
#define FE 0x5A
#define BS 0x5E

#define CAR_CONDI_AC 0x01
#define CAR_CONDI_CD 0x02
#define CAR_CONDI_DB 0x03
#define CAR_CONDI_BA 0x04
#define CAR_CONDI_TURN 0x05
#define CAR_CONDI_STOP 0x06
#define CAR_CONDI_START 0x07

void uart_send_packet(uint8_t cmd, const uint8_t *payload, uint8_t length);
void init_uart(void);
void send_speed_and_edge(float speed, float edge_percent);

#endif
