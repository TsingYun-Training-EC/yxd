#ifndef WS2812_LED_H
#define WS2812_LED_H

#include "main.h"

#define WS2812_SPI_UNIT  hspi6

extern SPI_HandleTypeDef WS2812_SPI_UNIT;

//调用此函数可指定达妙板载LED灯颜色
//三个参数代表LED灯的RGB，取值均为0-255，数值越大，对应颜色越亮
void LED_RGB(uint8_t r, uint8_t g, uint8_t b);

#endif  // WS2812_LED_H