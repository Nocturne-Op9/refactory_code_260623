#include "rejector.h"

/*
 * main.c에서 생성된 TIM 핸들 사용
 * TIM1 CH1 : 리젝터 STEP PWM
 */
extern TIM_HandleTypeDef htim1;

/* ============================================================
 * 설정값
 * ============================================================ */

/*
 * 160도 회전에 필요한 step 수
 * 기존 main.c 값 유지
 */
#define REJECTOR_STEP_160DEG      (711U)

/*
 * DIR 신호 안정화용 NOP
 * 기존 StepMotor_Start()의 3000 NOP 유지
 */
#define REJECTOR_DIR_DELAY_NOP    (3000U)

/* ============================================================
 * GPIO 핀 정의
 * ============================================================ */

/* ENA : PE11 */
#define REJECTOR_EN_PORT          GPIOE
#define REJECTOR_EN_PIN           GPIO_PIN_11

/* DIR : PF13 */
#define REJECTOR_DIR_PORT         GPIOF
#define REJECTOR_DIR_PIN          GPIO_PIN_13

/* ============================================================
 * 내부 변수
 * ============================================================ */

static volatile uint16_t rejector_step_count = 0;
static volatile uint8_t rejector_running = 0;

/* ============================================================
 * 외부 공개 함수
 * ============================================================ */

void Rejector_Init(void)
{
    rejector_step_count = 0;
    rejector_running = 0;

    /*
     * 기존 main.c 기준:
     * GPIOE PIN11 RESET이 Enable 상태
     */
    HAL_GPIO_WritePin(REJECTOR_EN_PORT, REJECTOR_EN_PIN, GPIO_PIN_RESET);

    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
    HAL_TIM_Base_Stop_IT(&htim1);

    __HAL_TIM_SET_COUNTER(&htim1, 0);
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);
}

void Rejector_Start(GPIO_PinState dir)
{
    if (rejector_running)
    {
        return;
    }

    rejector_step_count = 0;
    rejector_running = 1;

    /*
     * 방향 설정
     * 방향이 반대면 호출부에서 GPIO_PIN_RESET / GPIO_PIN_SET 순서를 바꾸거나
     * 여기서 SET/RESET 의미를 반대로 바꾸면 됨
     */
    HAL_GPIO_WritePin(REJECTOR_DIR_PORT, REJECTOR_DIR_PIN, dir);

    /*
     * DIR 신호 안정화
     */
    for (volatile uint32_t i = 0; i < REJECTOR_DIR_DELAY_NOP; i++)
    {
        __NOP();
    }

    __HAL_TIM_SET_COUNTER(&htim1, 0);
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);

    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_Base_Start_IT(&htim1);
}

uint8_t Rejector_IsBusy(void)
{
    return rejector_running;
}

void Rejector_TIM1Callback(void)
{
    if (!rejector_running)
    {
        return;
    }

    rejector_step_count++;

    if (rejector_step_count >= REJECTOR_STEP_160DEG)
    {
        HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
        HAL_TIM_Base_Stop_IT(&htim1);

        rejector_running = 0;
        rejector_step_count = 0;
    }
}
