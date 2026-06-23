#ifndef XYZ_MOTION_H
#define XYZ_MOTION_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

/*
 * 개요
 * - 직교로봇 X/Y/Z축 이동 제어 모듈
 * - mm 단위 목표 좌표를 입력받아 현재 좌표 기준 상대 이동 수행
 * - TIM2 인터럽트에서 Bresenham 보간으로 X/Y/Z축 동시 이동
 * - S-curve 기반 가감속 적용
 */

/* 초기화 */
void XYZ_Init(void);

/* 절대 좌표 이동 */
void MoveToXYZ_mm(int32_t x_mm, int32_t y_mm, int32_t z_mm);

/* 이동 중 여부 확인 */
uint8_t XYZ_IsBusy(void);

/* 현재 좌표 확인 */
int32_t XYZ_GetX_mm(void);
int32_t XYZ_GetY_mm(void);
int32_t XYZ_GetZ_mm(void);

/* 현재 좌표 강제 설정 */
void XYZ_SetCurrentPosition_mm(int32_t x_mm, int32_t y_mm, int32_t z_mm);

/* TIM2 주기 인터럽트에서 호출 */
void XYZ_TIM2Callback(void);

/* 추가 */
void MoveToXYZ_ConstSpeed_mm(int32_t x_mm, int32_t y_mm, int32_t z_mm, uint32_t arr_fixed);

#ifdef __cplusplus
}
#endif

#endif /* XYZ_MOTION_H */
