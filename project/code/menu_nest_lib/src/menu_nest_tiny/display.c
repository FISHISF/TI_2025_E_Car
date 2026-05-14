#include "menu_nest_tiny/display.h"
#include <stdio.h>
#include "zf_device_ips200.h"
#include "zf_common_font.h"
#define TO_STR_IMPL(str) #str
#define TO_STR(str) TO_STR_IMPL(str)

// 请在这里完成你的显示刷新函数(如果需要的话)
#if DISPLAY_NEED_UPDATE
void display_update(){

}
#endif

void display_line_text(uint16_t y, const char * str){
    char buff[LINE_MAX_CHAR_NUM + 1];
    snprintf(buff,LINE_MAX_CHAR_NUM + 1,"%-" TO_STR(LINE_MAX_CHAR_NUM) "s",str);

    // 在这里填入你的显示函数，在y行显示buff
    ips200_show_string(0, y, buff);
}

void display_clear(){
    // 在这里填入你的清屏函数
    ips200_clear();
}

void display_draw_waterline(uint16_t y, uint8_t color){
    if(color) {
        // 以前景色绘制一条水平线，y为行数，长度为DISPLAY_WIDTH
        ips200_draw_line(0, y, DISPLAY_WIDTH - 1, y, RGB565_RED);
    }else{
        // 以背景色绘制一条水平线，y为行数，长度为DISPLAY_WIDTH
        ips200_draw_line(0, y, DISPLAY_WIDTH - 1, y, RGB565_WHITE);
    }
}

void display_draw_verticalline(uint16_t x, uint8_t color){
    if(color) {
        // 以前景色绘制一条垂直线，x为列数，长度为DISPLAY_HEIGHT
        ips200_draw_line(x, 0, x, DISPLAY_HEIGHT - 1, RGB565_RED);
    }else{
        // 以背景色绘制一条垂直线，x为列数，长度为DISPLAY_HEIGHT
        ips200_draw_line(x, 0, x, DISPLAY_HEIGHT - 1, RGB565_WHITE);
    }
}
