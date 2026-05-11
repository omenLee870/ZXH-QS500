#ifndef __DRV_NY8_LAMP_H
#define __DRV_NY8_LAMP_H

#include <stdbool.h>
#include <stdint.h>

/* QS500 主控发送给 NY8A051H 的灯控命令状态 */
typedef struct {
    bool left_turn;     // 左转
    bool right_turn;    // 右转
    bool marker_light;  // 示廓灯
    bool headlight;     // 大灯
    bool fog_light;     // 雾灯
    bool valid;         // 当前命令有效（默认 true）
} NY8Lamp_Data_t;

extern NY8Lamp_Data_t g_ny8_lamp_data;

void Drv_NY8_Lamp_SetState(bool left_turn, bool right_turn, bool marker_light, bool headlight, bool fog_light);
void Drv_NY8_Lamp_Sampling_Handler(void); // 100us 中断调用：执行DAT发码时序
void Drv_NY8_Lamp_Decode_Task(void);      // 调度器调用：更新发码帧缓存（保留原接口名）

#endif
