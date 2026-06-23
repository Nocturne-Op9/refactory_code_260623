#include "tray_loader.h"   // 트레이 로더 함수 선언과 main.h 접근을 위한 헤더 포함
#include "cmsis_os.h"      // osDelay() 사용을 위한 CMSIS-RTOS 헤더 포함

/*
 * main.c에서 생성된 TIM 핸들 사용
 * TIM9  : 벨트축
 * TIM11 : 볼스크류축
 */
extern TIM_HandleTypeDef htim9;   // main.c에서 생성된 TIM9 핸들을 이 파일에서 사용
extern TIM_HandleTypeDef htim11;  // main.c에서 생성된 TIM11 핸들을 이 파일에서 사용

/* ============================================================
 * 설정값
 * ============================================================ */

/* 모터 드라이버 마이크로스텝 설정 */
#define LOADER_STEPS_PER_REV      (1600U)  // 모터 1회전당 step 수, 드라이버 마이크로스텝 설정 기준

/*
 * 벨트축 기구 파라미터
 * mm_per_rev = BELT_PITCH_MM * PULLEY_TEETH
 */
#define LOADER_BELT_PITCH_MM      (3.0f)   // 벨트 피치, 풀리 톱니 하나당 이동 거리
#define LOADER_PULLEY_TEETH       (20.0f)  // 벨트축 풀리 톱니 수

/* 볼스크류 리드 */
#define LOADER_SCREW_LEAD_MM      (10.0f)  // 볼스크류 1회전당 직선 이동 거리

/* ============================================================
 * GPIO 핀 정의
 * ============================================================ */

/*
 * 벨트축
 * ENA : PE4
 * DIR : PE6
 * STEP PWM : TIM9 CH1
 */
#define LOADER_BELT_EN_PORT       GPIOE       // 벨트축 Enable 핀이 연결된 GPIO 포트
#define LOADER_BELT_EN_PIN        GPIO_PIN_4  // 벨트축 Enable 핀 번호

#define LOADER_BELT_DIR_PORT      GPIOE       // 벨트축 Direction 핀이 연결된 GPIO 포트
#define LOADER_BELT_DIR_PIN       GPIO_PIN_6  // 벨트축 Direction 핀 번호

/*
 * 볼스크류축
 * ENA : PF8
 * DIR : PF9
 * STEP PWM : TIM11 CH1
 */
#define LOADER_SCREW_EN_PORT      GPIOF       // 볼스크류축 Enable 핀이 연결된 GPIO 포트
#define LOADER_SCREW_EN_PIN       GPIO_PIN_8  // 볼스크류축 Enable 핀 번호

#define LOADER_SCREW_DIR_PORT     GPIOF       // 볼스크류축 Direction 핀이 연결된 GPIO 포트
#define LOADER_SCREW_DIR_PIN      GPIO_PIN_9  // 볼스크류축 Direction 핀 번호

/* ============================================================
 * 타입 정의
 * ============================================================ */

typedef struct
{
    uint32_t arr_slow;     // 저속 구간 ARR 값, 값이 클수록 step 주파수가 낮아짐
    uint32_t arr_fast;     // 고속 구간 ARR 값, 값이 작을수록 step 주파수가 높아짐
    uint32_t ramp_steps;   // 가속 또는 감속에 사용할 step 수

    uint32_t total_steps;  // 전체 이동 step 수
    uint32_t arr_cur;      // 현재 적용 중인 ARR 값

    uint32_t diff;         // arr_slow - arr_fast, 가감속 중 줄어들 ARR 차이
    uint32_t slope_q16;    // step당 ARR 변화량을 Q16 고정소수점으로 표현한 값
} Loader_Ramp_t;           // 트레이 로더 가감속 상태 구조체

/* ============================================================
 * 내부 변수
 * ============================================================ */

/* 벨트축: TIM9 */
static volatile uint32_t step_count_tim9 = 0;   // TIM9에서 현재까지 발생한 벨트축 step 수
static volatile uint32_t step_target_tim9 = 0;  // 벨트축 목표 step 수
static volatile uint8_t  tim9_running = 0;      // 벨트축 구동 중이면 1, 정지 상태이면 0

/* 스크류축: TIM11 */
static volatile uint32_t step_count_tim11 = 0;   // TIM11에서 현재까지 발생한 볼스크류축 step 수
static volatile uint32_t step_target_tim11 = 0;  // 볼스크류축 목표 step 수
static volatile uint8_t  tim11_running = 0;      // 볼스크류축 구동 중이면 1, 정지 상태이면 0

/* 현재 좌표 */
static volatile int32_t cur_belt_mm = 0;   // 벨트축 현재 위치, mm 단위
static volatile int32_t cur_screw_mm = 0;  // 볼스크류축 현재 위치, mm 단위

/* 이동 예정량 */
static volatile int32_t pending_belt_mm = 0;   // 현재 이동이 완료되면 반영할 벨트축 이동량
static volatile int32_t pending_screw_mm = 0;  // 현재 이동이 완료되면 반영할 볼스크류축 이동량

/* 이동 중 플래그 */
static volatile uint8_t move_in_progress_l = 0;  // 트레이 로더 전체 이동 중이면 1, 아니면 0

/*
 * 가감속 설정
 * arr_slow   : 저속 ARR
 * arr_fast   : 고속 ARR
 * ramp_steps : 가속/감속 구간 step 수
 */
static volatile Loader_Ramp_t ramp_belt =
{
    .arr_slow   = 1999,  // 벨트축 저속 ARR 값
    .arr_fast   = 199,   // 벨트축 고속 ARR 값
    .ramp_steps = 400    // 벨트축 가속/감속 step 수
};

static volatile Loader_Ramp_t ramp_screw =
{
    .arr_slow   = 1999,  // 볼스크류축 저속 ARR 값
    .arr_fast   = 199,   // 볼스크류축 고속 ARR 값
    .ramp_steps = 800    // 볼스크류축 가속/감속 step 수
};

/* ============================================================
 * 내부 함수 선언
 * ============================================================ */

static uint32_t belt_mm_to_steps(float mm);   // 벨트축 mm 이동량을 step 수로 변환하는 함수
static uint32_t screw_mm_to_steps(float mm);  // 볼스크류축 mm 이동량을 step 수로 변환하는 함수

static void start_belt_move_mm(int32_t dx_mm);   // 벨트축 상대 이동 시작 함수
static void start_screw_move_mm(int32_t dx_mm);  // 볼스크류축 상대 이동 시작 함수

static void tim_set_arr_ccr50(TIM_HandleTypeDef *htim, uint32_t arr);  // 타이머 ARR과 CCR을 50% 듀티로 설정하는 함수
static void ramp_prepare_l(volatile Loader_Ramp_t *r, uint32_t total_steps);  // 이동 시작 전 가감속 값 계산 함수
static void ramp_update_fast_l(volatile Loader_Ramp_t *r,
                               uint32_t step_now,
                               TIM_HandleTypeDef *htim);  // 이동 중 현재 step에 맞게 ARR을 갱신하는 함수

/* ============================================================
 * 외부 공개 함수
 * ============================================================ */

void TrayLoader_Init(void)
{
    step_count_tim9 = 0;   // 벨트축 현재 step count 초기화
    step_target_tim9 = 0;  // 벨트축 목표 step 수 초기화
    tim9_running = 0;      // 벨트축 정지 상태로 초기화

    step_count_tim11 = 0;   // 볼스크류축 현재 step count 초기화
    step_target_tim11 = 0;  // 볼스크류축 목표 step 수 초기화
    tim11_running = 0;      // 볼스크류축 정지 상태로 초기화

    cur_belt_mm = 0;   // 벨트축 현재 위치 0mm로 초기화
    cur_screw_mm = 0;  // 볼스크류축 현재 위치 0mm로 초기화

    pending_belt_mm = 0;   // 벨트축 대기 이동량 초기화
    pending_screw_mm = 0;  // 볼스크류축 대기 이동량 초기화

    move_in_progress_l = 0;  // 트레이 로더 이동 상태를 정지로 초기화

    /*
     * 드라이버 Enable
     * 현재 기존 main.c 코드 기준으로 RESET이 Enable 상태
     */
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_4, GPIO_PIN_RESET);    // 벨트축 드라이버 Enable
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_6, GPIO_PIN_RESET);  // 볼스크류축 드라이버 Enable

    HAL_TIM_Base_Stop_IT(&htim9);              // TIM9 update interrupt 정지
    HAL_TIM_PWM_Stop(&htim9, TIM_CHANNEL_1);   // TIM9 CH1 PWM 출력 정지

    HAL_TIM_Base_Stop_IT(&htim11);             // TIM11 update interrupt 정지
    HAL_TIM_PWM_Stop(&htim11, TIM_CHANNEL_1);  // TIM11 CH1 PWM 출력 정지
}

void MoveTo_Belt_Screw_mm(int32_t belt_mm, int32_t screw_mm)
{
    if (move_in_progress_l)  // 이미 트레이 로더가 이동 중인지 확인
    {
        return;  // 이동 중이면 새 명령을 무시하고 함수 종료
    }

    int32_t d_belt_mm = belt_mm - cur_belt_mm;    // 벨트축 목표 위치와 현재 위치의 차이 계산
    int32_t d_screw_mm = screw_mm - cur_screw_mm; // 볼스크류축 목표 위치와 현재 위치의 차이 계산

    pending_belt_mm = d_belt_mm;    // 이동 완료 후 현재 위치에 반영할 벨트축 이동량 저장
    pending_screw_mm = d_screw_mm;  // 이동 완료 후 현재 위치에 반영할 볼스크류축 이동량 저장

    move_in_progress_l = 1;  // 트레이 로더 이동 중 상태로 설정

    start_belt_move_mm(d_belt_mm);    // 벨트축 상대 이동 시작
    start_screw_move_mm(d_screw_mm);  // 볼스크류축 상대 이동 시작

    TrayLoader_UpdateDone();  // 두 축 모두 이동량이 0인 경우 즉시 완료 처리
}

void TrayLoader_UpdateDone(void)
{
    if (!move_in_progress_l)  // 이동 중이 아닌 경우인지 확인
    {
        return;  // 이동 중이 아니면 처리할 것이 없으므로 종료
    }

    if ((tim9_running == 0) && (tim11_running == 0))  // 벨트축과 볼스크류축이 모두 정지했는지 확인
    {
        cur_belt_mm += pending_belt_mm;    // 벨트축 현재 위치에 이동량 반영
        cur_screw_mm += pending_screw_mm;  // 볼스크류축 현재 위치에 이동량 반영

        pending_belt_mm = 0;   // 벨트축 대기 이동량 초기화
        pending_screw_mm = 0;  // 볼스크류축 대기 이동량 초기화

        move_in_progress_l = 0;  // 트레이 로더 이동 완료 상태로 변경
    }
}

uint8_t TrayLoader_IsBusy(void)
{
    return move_in_progress_l;  // 트레이 로더 이동 중 여부 반환
}

int32_t TrayLoader_GetBelt_mm(void)
{
    return cur_belt_mm;  // 벨트축 현재 위치 반환
}

int32_t TrayLoader_GetScrew_mm(void)
{
    return cur_screw_mm;  // 볼스크류축 현재 위치 반환
}

void TrayLoader_SetCurrentPosition_mm(int32_t belt_mm, int32_t screw_mm)
{
    if (move_in_progress_l)  // 이동 중인지 확인
    {
        return;  // 이동 중에는 현재 좌표 강제 변경을 허용하지 않음
    }

    cur_belt_mm = belt_mm;    // 벨트축 현재 위치를 지정값으로 설정
    cur_screw_mm = screw_mm;  // 볼스크류축 현재 위치를 지정값으로 설정
}

void RunTrayBallScrewCycle(void)
{
    MoveTo_Belt_Screw_mm(cur_belt_mm, cur_screw_mm + 150);  // 볼스크류축을 현재 위치에서 +150mm 이동

    while (TrayLoader_IsBusy())  // 트레이 로더 이동이 끝날 때까지 반복
    {
        TrayLoader_UpdateDone();  // 두 축 정지 여부 확인 후 완료 처리
        osDelay(1);               // RTOS task 1ms 양보
    }

    MoveTo_Belt_Screw_mm(cur_belt_mm, cur_screw_mm - 150);  // 볼스크류축을 현재 위치에서 -150mm 이동

    while (TrayLoader_IsBusy())  // 트레이 로더 이동이 끝날 때까지 반복
    {
        TrayLoader_UpdateDone();  // 두 축 정지 여부 확인 후 완료 처리
        osDelay(1);               // RTOS task 1ms 양보
    }
}

void RunTrayBeltCycle(void)
{
    MoveTo_Belt_Screw_mm(cur_belt_mm + 45, cur_screw_mm);  // 벨트축을 현재 위치에서 +45mm 이동

    while (TrayLoader_IsBusy())  // 트레이 로더 이동이 끝날 때까지 반복
    {
        TrayLoader_UpdateDone();  // 두 축 정지 여부 확인 후 완료 처리
        osDelay(1);               // RTOS task 1ms 양보
    }
}

void ProcessCommand(int32_t cmd)
{
    switch (cmd)  // UART 등으로 받은 숫자 명령값 분기
    {
        case 2:  // 명령 2 수신 시
            RunTrayBeltCycle();  // 트레이 벨트축 +45mm 이동 사이클 실행
            break;               // switch 종료

        case 7:  // 명령 7 수신 시
            MoveTo_Belt_Screw_mm(0, 0);  // 트레이 로더를 원점 위치로 이동

            while (TrayLoader_IsBusy())  // 원점 이동이 끝날 때까지 반복
            {
                TrayLoader_UpdateDone();  // 두 축 정지 여부 확인 후 완료 처리
                osDelay(1);               // RTOS task 1ms 양보
            }
            break;  // switch 종료

        default:  // 정의되지 않은 명령인 경우
            /*
             * 정의되지 않은 명령은 무시
             */
            break;  // 아무 동작 없이 switch 종료
    }
}

/*
 * TIM9 Update Interrupt에서 호출
 * 벨트축 step count 및 가감속 처리
 */
void TrayLoader_TIM9Callback(void)
{
    if (!tim9_running)  // 벨트축이 구동 중이 아닌지 확인
    {
        return;  // 구동 중이 아니면 처리하지 않고 종료
    }

    step_count_tim9++;  // TIM9 update마다 벨트축 step count 증가

    if (step_count_tim9 >= step_target_tim9)  // 벨트축 목표 step 수에 도달했는지 확인
    {
        HAL_TIM_Base_Stop_IT(&htim9);             // TIM9 update interrupt 정지
        HAL_TIM_PWM_Stop(&htim9, TIM_CHANNEL_1);  // TIM9 CH1 PWM 출력 정지

        tim9_running = 0;  // 벨트축 구동 상태를 정지로 변경

        TrayLoader_UpdateDone();  // 두 축 모두 정지했는지 확인하여 전체 이동 완료 처리
        return;                   // 콜백 종료
    }

    ramp_update_fast_l(&ramp_belt, step_count_tim9, &htim9);  // 현재 step 위치에 맞게 벨트축 ARR 갱신
}

/*
 * TIM11 Update Interrupt에서 호출
 * 볼스크류축 step count 및 가감속 처리
 */
void TrayLoader_TIM11Callback(void)
{
    if (!tim11_running)  // 볼스크류축이 구동 중이 아닌지 확인
    {
        return;  // 구동 중이 아니면 처리하지 않고 종료
    }

    step_count_tim11++;  // TIM11 update마다 볼스크류축 step count 증가

    if (step_count_tim11 >= step_target_tim11)  // 볼스크류축 목표 step 수에 도달했는지 확인
    {
        HAL_TIM_Base_Stop_IT(&htim11);             // TIM11 update interrupt 정지
        HAL_TIM_PWM_Stop(&htim11, TIM_CHANNEL_1);  // TIM11 CH1 PWM 출력 정지

        tim11_running = 0;  // 볼스크류축 구동 상태를 정지로 변경

        TrayLoader_UpdateDone();  // 두 축 모두 정지했는지 확인하여 전체 이동 완료 처리
        return;                   // 콜백 종료
    }

    ramp_update_fast_l(&ramp_screw, step_count_tim11, &htim11);  // 현재 step 위치에 맞게 볼스크류축 ARR 갱신
}

/* ============================================================
 * 내부 함수
 * ============================================================ */

static void tim_set_arr_ccr50(TIM_HandleTypeDef *htim, uint32_t arr)
{
    __HAL_TIM_SET_AUTORELOAD(htim, arr);                 // 타이머 ARR 값을 변경하여 PWM 주기 변경
    __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_1, arr / 2U); // CCR을 ARR의 절반으로 설정하여 50% duty 유지

    /*
     * 기존 코드와 동일하게 counter reset은 하지 않음
     * 이동 중 ARR 변경 시 위상 튐을 줄이기 위한 처리
     */
}

static void ramp_prepare_l(volatile Loader_Ramp_t *r, uint32_t total_steps)
{
    r->total_steps = total_steps;  // 전체 이동 step 수 저장
    r->arr_cur = r->arr_slow;      // 현재 ARR을 저속 ARR로 초기화

    /*
     * ARR 기준:
     * arr_slow > arr_fast
     * ARR이 작아질수록 step frequency 증가
     */
    if (r->arr_slow > r->arr_fast)  // 저속 ARR이 고속 ARR보다 큰 정상 설정인지 확인
    {
        r->diff = r->arr_slow - r->arr_fast;  // 줄여야 할 ARR 차이 계산
    }
    else
    {
        r->diff = 0U;  // 비정상 설정이면 ARR 차이를 0으로 처리
    }

    /*
     * 이동 거리가 짧을 경우 삼각 프로파일 형태로 자동 축소
     */
    uint32_t R_eff = r->ramp_steps;  // 기본 ramp step 수를 실제 ramp 계산 변수에 복사

    if ((R_eff > 0U) && (total_steps <= (2U * R_eff)))  // 이동거리가 가속+감속 거리보다 짧은지 확인
    {
        R_eff = total_steps / 2U;  // ramp 구간을 전체 이동거리의 절반으로 축소
    }

    if ((R_eff == 0U) || (r->diff == 0U))  // ramp 구간이 없거나 ARR 차이가 없는지 확인
    {
        r->slope_q16 = 0U;  // 가감속 기울기를 0으로 설정
        return;             // 함수 종료
    }

    /*
     * slope_q16 = (diff << 16) / R_eff
     * 이동 시작 시 1회만 나눗셈 수행
     */
    r->slope_q16 =
        (uint32_t)(((uint64_t)r->diff << 16) / (uint64_t)R_eff);  // step당 ARR 변화량을 Q16으로 계산
}

static void ramp_update_fast_l(volatile Loader_Ramp_t *r,
                               uint32_t step_now,
                               TIM_HandleTypeDef *htim)
{
    const uint32_t N = r->total_steps;  // 전체 이동 step 수를 지역 상수로 복사

    if (N == 0U)  // 전체 step 수가 0인지 확인
    {
        return;   // 이동할 step이 없으면 종료
    }

    /*
     * slope가 0이면 바로 고속 ARR로 설정
     */
    if (r->slope_q16 == 0U)  // 가감속 기울기가 없는 경우
    {
        if (r->arr_cur != r->arr_fast)  // 현재 ARR이 고속 ARR과 다른지 확인
        {
            r->arr_cur = r->arr_fast;             // 현재 ARR을 고속 ARR로 갱신
            tim_set_arr_ccr50(htim, r->arr_cur);  // 타이머 ARR/CCR 적용
        }

        return;  // 가감속 처리 종료
    }

    uint32_t R_eff = r->ramp_steps;  // 기본 ramp step 수를 지역 변수로 복사

    if ((R_eff > 0U) && (N <= (2U * R_eff)))  // 이동거리가 가속+감속 구간보다 짧은지 확인
    {
        R_eff = N / 2U;  // 실제 ramp step 수를 전체 이동거리의 절반으로 축소
    }

    if (R_eff == 0U)  // 실제 ramp step 수가 0인지 확인
    {
        if (r->arr_cur != r->arr_fast)  // 현재 ARR이 고속 ARR과 다른지 확인
        {
            r->arr_cur = r->arr_fast;             // 현재 ARR을 고속 ARR로 갱신
            tim_set_arr_ccr50(htim, r->arr_cur);  // 타이머 ARR/CCR 적용
        }

        return;  // 함수 종료
    }

    uint32_t arr;  // 이번 step에서 적용할 ARR 값 저장 변수

    if (step_now <= R_eff)  // 현재 step이 가속 구간에 있는지 확인
    {
        /*
         * 가속 구간
         * slow ARR -> fast ARR
         */
        uint32_t dec =
            (uint32_t)(((uint64_t)step_now * (uint64_t)r->slope_q16) >> 16);  // 현재 step 기준 감소시킬 ARR 양 계산

        arr = r->arr_slow - dec;  // 저속 ARR에서 감소량을 빼서 점점 빠르게 만듦
    }
    else if (step_now >= (N - R_eff))  // 현재 step이 감속 구간에 있는지 확인
    {
        /*
         * 감속 구간
         * fast ARR -> slow ARR
         */
        uint32_t remain = N - step_now;  // 이동 종료까지 남은 step 수 계산

        uint32_t dec =
            (uint32_t)(((uint64_t)remain * (uint64_t)r->slope_q16) >> 16);  // 남은 step 기준 감소시킬 ARR 양 계산

        arr = r->arr_slow - dec;  // 종료에 가까워질수록 dec가 작아져 ARR이 다시 커짐
    }
    else
    {
        /*
         * 정속 구간
         */
        arr = r->arr_fast;  // 정속 구간에서는 고속 ARR 유지
    }

    if (arr < r->arr_fast)  // 계산된 ARR이 고속 ARR보다 작아졌는지 확인
    {
        arr = r->arr_fast;  // 너무 빠르지 않도록 최소 ARR을 고속 ARR로 제한
    }

    if (arr > r->arr_slow)  // 계산된 ARR이 저속 ARR보다 커졌는지 확인
    {
        arr = r->arr_slow;  // 너무 느려지지 않도록 최대 ARR을 저속 ARR로 제한
    }

    if (arr != r->arr_cur)  // 새 ARR이 현재 ARR과 다른지 확인
    {
        r->arr_cur = arr;          // 현재 ARR 값 갱신
        tim_set_arr_ccr50(htim, arr);  // 타이머 ARR/CCR 적용
    }
}

static uint32_t belt_mm_to_steps(float mm)
{
    const float mm_per_rev = LOADER_BELT_PITCH_MM * LOADER_PULLEY_TEETH;  // 벨트축 모터 1회전당 이동 거리 계산
    const float steps_per_mm = ((float)LOADER_STEPS_PER_REV) / mm_per_rev; // 벨트축 1mm당 필요한 step 수 계산

    float steps_f = mm * steps_per_mm;  // 입력 mm를 실수 step 수로 변환
    uint32_t steps = (uint32_t)(steps_f + 0.5f);  // 반올림하여 정수 step 수로 변환

    if (steps == 0U)  // 변환 결과가 0인지 확인
    {
        steps = 1U;   // 0보다 큰 이동 명령이면 최소 1 step 보장
    }

    return steps;  // 계산된 벨트축 step 수 반환
}

static uint32_t screw_mm_to_steps(float mm)
{
    const float steps_per_mm =
        ((float)LOADER_STEPS_PER_REV) / LOADER_SCREW_LEAD_MM;  // 볼스크류축 1mm당 필요한 step 수 계산

    float steps_f = mm * steps_per_mm;  // 입력 mm를 실수 step 수로 변환
    uint32_t steps = (uint32_t)(steps_f + 0.5f);  // 반올림하여 정수 step 수로 변환

    if (steps == 0U)  // 변환 결과가 0인지 확인
    {
        steps = 1U;   // 0보다 큰 이동 명령이면 최소 1 step 보장
    }

    return steps;  // 계산된 볼스크류축 step 수 반환
}

static void start_belt_move_mm(int32_t dx_mm)
{
    HAL_TIM_Base_Stop_IT(&htim9);             // 기존 TIM9 update interrupt 정지
    HAL_TIM_PWM_Stop(&htim9, TIM_CHANNEL_1);  // 기존 TIM9 CH1 PWM 출력 정지

    if (dx_mm == 0)  // 벨트축 이동량이 0인지 확인
    {
        tim9_running = 0;  // 벨트축 구동 상태를 정지로 설정
        return;            // 이동할 필요가 없으므로 종료
    }

    uint32_t adx;  // 절대 이동량 저장 변수

    if (dx_mm >= 0)  // 이동량이 양수 또는 0인지 확인
    {
        adx = (uint32_t)dx_mm;  // 양수 이동량을 그대로 unsigned로 변환
    }
    else
    {
        adx = (uint32_t)(-dx_mm);  // 음수 이동량을 양수 절대값으로 변환
    }

    uint32_t steps = belt_mm_to_steps((float)adx);  // 벨트축 이동 mm를 step 수로 변환

    step_target_tim9 = steps;  // 벨트축 목표 step 수 저장
    step_count_tim9 = 0;       // 벨트축 현재 step count 초기화
    tim9_running = 1;          // 벨트축 구동 중 상태로 변경

    /*
     * 벨트축 방향 설정
     * 방향이 반대면 SET / RESET을 서로 바꾸면 됨
     */
    if (dx_mm > 0)  // 벨트축 이동 방향이 양수인지 확인
    {
        HAL_GPIO_WritePin(LOADER_BELT_DIR_PORT,
                          LOADER_BELT_DIR_PIN,
                          GPIO_PIN_RESET);  // 양수 방향에 해당하는 DIR 출력
    }
    else
    {
        HAL_GPIO_WritePin(LOADER_BELT_DIR_PORT,
                          LOADER_BELT_DIR_PIN,
                          GPIO_PIN_SET);    // 음수 방향에 해당하는 DIR 출력
    }

    ramp_prepare_l(&ramp_belt, steps);              // 벨트축 이동 step 수에 맞게 가감속 값 준비
    tim_set_arr_ccr50(&htim9, ramp_belt.arr_cur);   // TIM9에 초기 ARR과 50% duty CCR 적용

    __HAL_TIM_SET_COUNTER(&htim9, 0);               // TIM9 카운터를 0으로 초기화
    __HAL_TIM_CLEAR_FLAG(&htim9, TIM_FLAG_UPDATE);  // TIM9 update flag 초기화

    HAL_TIM_PWM_Start(&htim9, TIM_CHANNEL_1);       // TIM9 CH1 PWM 출력 시작
    HAL_TIM_Base_Start_IT(&htim9);                  // TIM9 update interrupt 시작
}

static void start_screw_move_mm(int32_t dx_mm)
{
    HAL_TIM_Base_Stop_IT(&htim11);             // 기존 TIM11 update interrupt 정지
    HAL_TIM_PWM_Stop(&htim11, TIM_CHANNEL_1);  // 기존 TIM11 CH1 PWM 출력 정지

    if (dx_mm == 0)  // 볼스크류축 이동량이 0인지 확인
    {
        tim11_running = 0;  // 볼스크류축 구동 상태를 정지로 설정
        return;             // 이동할 필요가 없으므로 종료
    }

    uint32_t adx;  // 절대 이동량 저장 변수

    if (dx_mm >= 0)  // 이동량이 양수 또는 0인지 확인
    {
        adx = (uint32_t)dx_mm;  // 양수 이동량을 그대로 unsigned로 변환
    }
    else
    {
        adx = (uint32_t)(-dx_mm);  // 음수 이동량을 양수 절대값으로 변환
    }

    uint32_t steps = screw_mm_to_steps((float)adx);  // 볼스크류축 이동 mm를 step 수로 변환

    step_target_tim11 = steps;  // 볼스크류축 목표 step 수 저장
    step_count_tim11 = 0;       // 볼스크류축 현재 step count 초기화
    tim11_running = 1;          // 볼스크류축 구동 중 상태로 변경

    /*
     * 볼스크류축 방향 설정
     * 방향이 반대면 SET / RESET을 서로 바꾸면 됨
     */
    if (dx_mm > 0)  // 볼스크류축 이동 방향이 양수인지 확인
    {
        HAL_GPIO_WritePin(LOADER_SCREW_DIR_PORT,
                          LOADER_SCREW_DIR_PIN,
                          GPIO_PIN_RESET);  // 양수 방향에 해당하는 DIR 출력
    }
    else
    {
        HAL_GPIO_WritePin(LOADER_SCREW_DIR_PORT,
                          LOADER_SCREW_DIR_PIN,
                          GPIO_PIN_SET);    // 음수 방향에 해당하는 DIR 출력
    }

    ramp_prepare_l(&ramp_screw, steps);              // 볼스크류축 이동 step 수에 맞게 가감속 값 준비
    tim_set_arr_ccr50(&htim11, ramp_screw.arr_cur);  // TIM11에 초기 ARR과 50% duty CCR 적용

    __HAL_TIM_SET_COUNTER(&htim11, 0);               // TIM11 카운터를 0으로 초기화
    __HAL_TIM_CLEAR_FLAG(&htim11, TIM_FLAG_UPDATE);  // TIM11 update flag 초기화

    HAL_TIM_PWM_Start(&htim11, TIM_CHANNEL_1);       // TIM11 CH1 PWM 출력 시작
    HAL_TIM_Base_Start_IT(&htim11);                  // TIM11 update interrupt 시작
}
