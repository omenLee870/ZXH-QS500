#ifndef __DRV_NY8_LAMP_H
#define __DRV_NY8_LAMP_H

#include <stdbool.h>
#include <stdint.h>

/* QS500 灯测IC（NY8A051H）经 DAT 上报的灯状态 */
typedef struct {
    bool left_turn;     // 左转
    bool right_turn;    // 右转
    bool marker_light;  // 示廓灯
    bool fog_light;     // 雾灯
    bool headlight;     // 大灯
    bool valid;         // 最近是否收到有效帧
} NY8Lamp_Data_t;

extern NY8Lamp_Data_t g_ny8_lamp_data;

void Drv_NY8_Lamp_Sampling_Handler(void); // 100us 中断调用
void Drv_NY8_Lamp_Decode_Task(void);      // 调度器调用

#endif
