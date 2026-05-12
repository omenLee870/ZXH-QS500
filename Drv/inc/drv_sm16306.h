/**
 * @file drv_sm16306.h
 * @brief SM16306 LED 驱动芯片接口。
 */
#ifndef __DRV_SM16306_H
#define __DRV_SM16306_H

#include "ciu32f003_std.h"
#include <stdbool.h>

/**
 * @brief 向 SM16306 写入 16 位通道数据
 * @param data 位图数据，每一位对应一个通道（bit15对应OUT15，bit0对应OUT0）
 */
void Drv_SM16306_Write(uint16_t data);

/**
 * @brief 级联写入 3 颗 SM16306（QS500 使用）
 * @param data_u4 写入 U4 的 16bit 数据
 * @param data_u2 写入 U2 的 16bit 数据
 * @param data_u7 写入 U7 的 16bit 数据
 */
void Drv_SM16306_WriteChain3(uint16_t data_u4, uint16_t data_u2, uint16_t data_u7);

/**
 * @brief 控制 SM16306 输出总开关
 * @param enable true: 开启显示(OE拉低), false: 关闭显示(OE拉高)
 */
void Drv_SM16306_DisplayControl(bool enable);

#endif
