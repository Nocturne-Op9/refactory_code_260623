#ifndef TRAY_LOADER_H
#define TRAY_LOADER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

/*
 * 개요
 * - 트레이 로더 벨트축 / 볼스크류축 제어 모듈
 * - TIM9  : 벨트축 STEP PWM
 * - TIM11 : 볼스크류축 STEP PWM
 * - mm 단위 절대 위치 이동
 * - 사다리꼴 형태의 ARR 기반 가감속 적용
 */

/* 초기화 */
void TrayLoader_Init(void);

/* 절대 좌표 이동 */
void MoveTo_Belt_Screw_mm(int32_t belt_mm, int32_t screw_mm);

/* 트레이 로더 동작 완료 갱신 */
void TrayLoader_UpdateDone(void);

/* 트레이 로더 이동 중 여부 */
uint8_t TrayLoader_IsBusy(void);

/* 현재 위치 확인 */
int32_t TrayLoader_GetBelt_mm(void);
int32_t TrayLoader_GetScrew_mm(void);

/* 현재 위치 강제 설정 */
void TrayLoader_SetCurrentPosition_mm(int32_t belt_mm, int32_t screw_mm);

/* 동작 시퀀스 */
void RunTrayBallScrewCycle(void);
void RunTrayBeltCycle(void);

/* UART 숫자 명령 처리 */
void ProcessCommand(int32_t cmd);

/* TIM 인터럽트에서 호출 */
void TrayLoader_TIM9Callback(void);
void TrayLoader_TIM11Callback(void);

#ifdef __cplusplus
}
#endif

#endif /* TRAY_LOADER_H */
