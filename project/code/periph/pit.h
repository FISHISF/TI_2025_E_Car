#ifndef PIT_H
#define PIT_H

#include "zf_common_headfile.h"

void init_pit(void);
void pit_A0_handler(uint32 state, void *ptr);
void pit_G0_handler(uint32 state, void *ptr);
void handle_500ms_toggle(void);

#endif
