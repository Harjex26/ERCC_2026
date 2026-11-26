#include "drv_follow.h"

uint8_t B1,B2,B3,B4,B5,B6,B7,B8,F1,F2;

/*
 * 每路灰度"连续读到白的次数"。
 * 只有连续 GRAY_FILTER_COUNT 次读到 1，滤波输出才置 1；
 * 中途只要读到一次 0，计数立即清零、输出立刻回 0。
 */
static uint8_t B1_cnt,B2_cnt,B3_cnt,B4_cnt,B5_cnt,B6_cnt,B7_cnt,B8_cnt,F1_cnt,F2_cnt;

/*
 * 单路去抖：raw=1 计数加一（封顶 GRAY_FILTER_COUNT），raw=0 立即清零
 * @retval 1：连续 GRAY_FILTER_COUNT 次读到白；0：其它情况
 */
static uint8_t gray_filter(uint8_t *counter, uint8_t raw){
	if(raw != 0u){
		if(*counter < GRAY_FILTER_COUNT){
			(*counter)++;
		}
	}else{
		*counter = 0u;
	}

	return (*counter >= GRAY_FILTER_COUNT) ? 1u : 0u;
}

/* 读一路灰度引脚并滤波，返回滤波后的值（1=白，0=黑） */
static uint8_t gray_read(GPIO_TypeDef *port, uint16_t pin, uint8_t *counter){
	uint8_t raw = (HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_SET) ? 1u : 0u;

	return gray_filter(counter, raw);
}

// 白:1  黑:0
// 8P 黑-灭灯  白-亮灯  校准：长按至快闪，先黑短按，再白短按
// 滤波：每路连续 5 次读到 1 才把 B1~B8/F1/F2 置 1，否则为 0
void follow(void){
	B1 = gray_read(B1_GPIO_Port, B1_Pin, &B1_cnt);
	B2 = gray_read(B2_GPIO_Port, B2_Pin, &B2_cnt);
	B3 = gray_read(B3_GPIO_Port, B3_Pin, &B3_cnt);
	B4 = gray_read(B4_GPIO_Port, B4_Pin, &B4_cnt);
	B5 = gray_read(B5_GPIO_Port, B5_Pin, &B5_cnt);
	B6 = gray_read(B6_GPIO_Port, B6_Pin, &B6_cnt);
	B7 = gray_read(B7_GPIO_Port, B7_Pin, &B7_cnt);
	B8 = gray_read(B8_GPIO_Port, B8_Pin, &B8_cnt);
	F1 = gray_read(F1_GPIO_Port, F1_Pin, &F1_cnt);
	F2 = gray_read(F2_GPIO_Port, F2_Pin, &F2_cnt);
}
