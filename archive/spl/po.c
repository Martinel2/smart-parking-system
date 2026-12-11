#include "stm32f10x.h"
#include "misc.h"
#include <stdio.h>
#include <string.h> // 문자열 처리를 위해 추가
#include <stdlib.h> // abs() 함수 사용을 위해 필요
#include "lcd.h"

/* ================================================================ */
/* 1. 설정값 & 기준값 */
/* ================================================================ */
// [높이 H] Trig: PB0, Echo: PA0 (TIM2_CH1)
// [너비 W] Trig: PB1, Echo: PA2 (TIM2_CH3)
// [길이 L] Trig: PB10, Echo: PB6 (TIM4_CH1)
// [압력 P] ADC: PA1
// [서보M] Gate1: PA6, Gate2: PA7
// [블루투스] TX: PA9, RX: PA10 (FB755AC 연결)
/* ================================================================ */
#define THRES_CAR_DETECT 520 // 압력 감지 기준

// [기준 거리] mm 단위
#define REF_H 200
#define REF_W 150
#define REF_L 300

// [제한 및 분류]
#define LIMIT_H 200
#define CRITERIA_HWL 2250000

#define SERVO_CLOSE_SMALL 700
#define SERVO_OPEN_SMALL 1700

#define SERVO_CLOSE_LARGE 1700
#define SERVO_OPEN_LARGE 700

/* ================================================================ */
/* 전역 변수 */
/* ================================================================ */
volatile uint16_t adc_dma_buffer = 0;
volatile uint32_t t_rise[3] = {0};
volatile uint32_t t_fall[3] = {0};
volatile uint8_t ic_done[3] = {0};
volatile uint8_t ic_state[3] = {0};

volatile char rx_buffer_ai[100];
volatile int rx_idx_ai = 0;
volatile int ai_result = -1; // -1:없음, 0:Empty, 1:Class1, 2:Class2

/* 함수 선언 */
void System_Setup(void);          // RCC, GPIO, 센서 통합 설정
void USART_Setup(void);           // [추가] 블루투스/PC 통신 설정
void NVIC_Config_Final(void);     // [추가] 인터럽트 통합 설정
void UART2_SendString(char *msg); // [추가] 문자열 전송 함수
void ADC_DMA_Setup(void);
void Servo_Init(void);
void Servo_Control(uint8_t motor_id, int pulse);
void delay_us(uint32_t us);
void delay_ms(uint32_t ms);
void Trigger(GPIO_TypeDef *port, uint16_t pin);
uint32_t Measure_Distance(int sensor_idx);
void Process_Parking_System(void);

/* ================================================================ */
/* MAIN 함수 */
/* ================================================================ */
int main(void)
{
    SystemInit();

    // 1. 하드웨어/센서 우선 초기화 (인터럽트 끄고 진행)
    System_Setup();
    USART_Setup(); // UART 설정 (아직 인터럽트는 안 켜짐)
    Servo_Init();

    delay_ms(500);

    // 2. 초기 상태 설정
    Servo_Control(1, SERVO_CLOSE_LARGE);
    Servo_Control(2, SERVO_CLOSE_SMALL);

    LCD_Clear(WHITE);
    LCD_Fill(0, 0, 240, 40, BLACK);
    LCD_ShowString(10, 12, "Parking System", WHITE, BLACK);

    // 3. [핵심] 모든 준비가 끝난 후 인터럽트 활성화 (멈춤 방지)
    NVIC_Config_Final();

    // 부팅 완료 메시지
    UART2_SendString("\r\n[SYSTEM] System Ready.\r\n");

    while (1)
    {
        Process_Parking_System();
    }
}

/* ================================================================ */
/* 최종 로직: 압력 확정 후 -> 초음파 가동 -> 게이트 제어 */
/* ================================================================ */
/* ================================================================ */
/* 최종 수정 로직: Full Text UI + 압력바 수정 + 텍스트 잔상 제거 */
/* ================================================================ */
void Process_Parking_System(void)
{
    char buf[50];
    char bt_msg[100];
    uint16_t p = adc_dma_buffer;

    // [상태 머신] 0:대기, 1:검증, 2:측정, 3:오픈
    static int state = 0;

    // 카운터 변수들
    static int high_pressure_cnt = 0;
    static int stable_cnt = 0;
    static int last_obj_l = 0;

    // ------------------------------------------------------------
    // UI 표시
    // ------------------------------------------------------------
    // 센서값을 계산 (음수 방지)
    static int obj_h = 0;
    static int obj_w = 0;
    static int obj_l = 0;

    // AI가 신호를 보내면, 기존 센서 로직보다 우선해서 게이트를 제어합니다.
    if (ai_result != -1)
    {
        if (ai_result == 0) // Class 1 (예: 왼쪽 차 / 대형차)
        {
            LCD_Fill(0, 100, 240, 320, WHITE);
            LCD_ShowString(40, 130, "AI: LEFT / LARGE", BLUE, WHITE);
            Servo_Control(1, SERVO_OPEN_LARGE); // Gate 1 Open
            state = 3; // 문 열림 상태로 점프
        }
        else if (ai_result == 1) // Class 2 (예: 오른쪽 차 / 소형차)
        {
            LCD_Fill(0, 100, 240, 320, WHITE);
            LCD_ShowString(40, 130, "AI: RIGHT / SMALL", RED, WHITE);
            Servo_Control(2, SERVO_OPEN_SMALL); // Gate 2 Open
            state = 3; // 문 열림 상태로 점프
        }
        
        ai_result = -1; // 처리 후 초기화
    }

    sprintf(buf, "Height : %4d mm", obj_h);
    LCD_ShowString(10, 45, buf, BLACK, WHITE);

    sprintf(buf, "Width : %4d mm", obj_w);
    LCD_ShowString(10, 65, buf, BLACK, WHITE);

    sprintf(buf, "Length : %4d mm", obj_l);
    LCD_ShowString(10, 85, buf, BLACK, WHITE);

    // ------------------------------------------------------------
    // 압력바 그리기
    // ------------------------------------------------------------
    int max_bar_width = 100; // 바 전체 길이
    int current_bar = (p * max_bar_width) / 2000;
    if (current_bar > max_bar_width)
        current_bar = max_bar_width;

    // 색상 결정: 감지되면 빨강, 아니면 파랑
    uint16_t bar_color = (p >= THRES_CAR_DETECT) ? RED : BLUE;

    // 현재 압력만큼 색칠
    LCD_Fill(130, 15, 130 + current_bar, 25, bar_color);

    // 잔상 제거
    if (current_bar < max_bar_width)
    {
        LCD_Fill(130 + current_bar, 15, 130 + max_bar_width, 25, WHITE);
    }

    // ============================================================
    // [STATE 0] STANDBY: 대기 상태
    // ============================================================
    if (state == 0)
    {
        if (p >= THRES_CAR_DETECT)
        {
            state = 1;
            high_pressure_cnt = 0;
        }
        else
        {

            LCD_ShowString(40, 130, "[ STANDBY ]", GRAY, WHITE);
        }
    }

    // ============================================================
    // [STATE 1] VERIFYING: 압력 검증 (5회 체크)
    // ============================================================
    else if (state == 1)
    {
        if (p >= THRES_CAR_DETECT)
        {
            high_pressure_cnt++;
            if (high_pressure_cnt >= 5)
            {
                state = 2; // 측정 단계 진입
                stable_cnt = 0;
                last_obj_l = 0;

                // 화면 중앙 클리어 후 메시지 출력
                LCD_Fill(0, 100, 240, 320, WHITE);
                LCD_ShowString(40, 130, "SCANNING...", BLUE, WHITE);
                UART2_SendString("[System] Vehicle Confirmed. Sensors ON.\r\n");
            }
        }
        else
        {
            state = 0; // 노이즈 복귀
        }
    }

    // ============================================================
    // [STATE 2] MEASURING: 초음파 가동 & 판정
    // ============================================================
    else if (state == 2)
    {
        // 초음파 센서 가동
        uint32_t h_val = Measure_Distance(0);
        delay_ms(60);
        uint32_t w_val = Measure_Distance(1);
        delay_ms(60);
        uint32_t l_val = Measure_Distance(2);
        delay_ms(60);

        obj_h = (h_val > 0 && h_val < REF_H) ? (REF_H - h_val) : 0;
        obj_w = (w_val > 0 && w_val < REF_W) ? (REF_W - w_val) : 0;
        obj_l = (l_val > 0 && l_val < REF_L) ? (REF_L - l_val) : 0;

        sprintf(buf, "Height : %4d mm", obj_h);
        LCD_ShowString(10, 45, buf, BLACK, WHITE);

        sprintf(buf, "Width : %4d mm", obj_w);
        LCD_ShowString(10, 65, buf, BLACK, WHITE);

        sprintf(buf, "Length : %4d mm", obj_l);
        LCD_ShowString(10, 85, buf, BLACK, WHITE);

        // 측정 중 차가 나감
        if (p < THRES_CAR_DETECT)
        {
            UART2_SendString("[System] Vehicle left.\r\n");
            state = 0;
            obj_h = 0;
            obj_w = 0;
            obj_l = 0;
            return;
        }

        // 값 안정화 (30mm 오차, 3회 일치)
        int diff = abs(obj_l - last_obj_l);
        if (obj_l > 10 && diff < 30)
            stable_cnt++;
        else
            stable_cnt = 0;
        last_obj_l = obj_l;

        if (stable_cnt >= 3)
        {
            // 1. 높이 초과
            if (obj_h > LIMIT_H)
            {
                LCD_Fill(0, 150, 240, 320, WHITE); // 하단 클리어
                LCD_ShowString(40, 160, "[ WARNING ]", RED, WHITE);
                LCD_ShowString(30, 180, "Height Limit!", RED, WHITE);
                UART2_SendString("[Result] Height Limit Exceeded.\r\n");

                while (adc_dma_buffer >= THRES_CAR_DETECT)
                    delay_ms(100);
                state = 0;
                obj_h = 0;
                obj_w = 0;
                obj_l = 0;
            }
            // 2. 정상 진입
            else
            {
                uint8_t target_motor;
                LCD_Fill(0, 150, 240, 320, WHITE); // 하단 클리어

                if (obj_h * obj_w * obj_l >= CRITERIA_HWL) // 99 133 128 152 111 251
                {
                    target_motor = 1;
                    LCD_ShowString(40, 160, "LARGE CAR", BLUE, WHITE);
                    LCD_ShowString(30, 180, "Go to GATE 1", BLUE, WHITE);
                    sprintf(bt_msg, "[Result] Large Car -> Gate 1\r\n");
                    Servo_Control(target_motor, SERVO_OPEN_LARGE);
                }
                else
                {
                    target_motor = 2;
                    LCD_ShowString(40, 160, "SMALL CAR", BLUE, WHITE);
                    LCD_ShowString(30, 180, "Go to GATE 2", BLUE, WHITE);
                    sprintf(bt_msg, "[Result] Small Car -> Gate 2\r\n");
                    Servo_Control(target_motor, SERVO_OPEN_SMALL);
                }
                UART2_SendString(bt_msg);

                state = 3;
            }
        }
    }

    // ============================================================
    // [STATE 3] GATE_OPEN: 통과 대기
    // ============================================================
    else if (state == 3)
    {

        // 압력이 사라질 때까지 대기 (차가 지나감)
        if (p < THRES_CAR_DETECT)
        {
            LCD_ShowString(30, 180, "Closing... ", RED, WHITE);

            delay_ms(6000); // 안전 딜레이

            // 문 닫기
            Servo_Control(1, SERVO_CLOSE_LARGE);
            Servo_Control(2, SERVO_CLOSE_SMALL);

            UART2_SendString("[System] Gate Closed.\r\n");
            state = 0;
            obj_h = 0;
            obj_w = 0;
            obj_l = 0;
        }
    }
}

void ADC_DMA_Setup(void)
{
    ADC_InitTypeDef adc;
    DMA_InitTypeDef dma;
    GPIO_InitTypeDef gpio;

    // 1. 클럭 활성화 (DMA1 추가)
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1 | RCC_APB2Periph_GPIOA, ENABLE);

    // 2. GPIO (PA1) - 아날로그 입력
    gpio.GPIO_Mode = GPIO_Mode_AIN;
    gpio.GPIO_Pin = GPIO_Pin_1;
    GPIO_Init(GPIOA, &gpio);

    // 3. DMA1 Channel1 설정 (ADC1은 채널1 사용)
    DMA_DeInit(DMA1_Channel1);
    dma.DMA_PeripheralBaseAddr = (uint32_t)&ADC1->DR;             // ADC 데이터 레지스터 주소
    dma.DMA_MemoryBaseAddr = (uint32_t)&adc_dma_buffer;           // 값을 저장할 변수 주소
    dma.DMA_DIR = DMA_DIR_PeripheralSRC;                          // 주변장치 -> 메모리
    dma.DMA_BufferSize = 1;                                       // 버퍼 크기 (변수 1개)
    dma.DMA_PeripheralInc = DMA_PeripheralInc_Disable;            // ADC 주소 고정
    dma.DMA_MemoryInc = DMA_MemoryInc_Disable;                    // 변수 주소 고정
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord; // 16bit
    dma.DMA_MemoryDataSize = DMA_MemoryDataSize_HalfWord;         // 16bit
    dma.DMA_Mode = DMA_Mode_Circular;                             // [중요] 계속 뺑뺑이 돌면서 값 갱신
    dma.DMA_Priority = DMA_Priority_High;
    dma.DMA_M2M = DMA_M2M_Disable;
    DMA_Init(DMA1_Channel1, &dma);
    DMA_Cmd(DMA1_Channel1, ENABLE); // DMA 시작

    // 4. ADC 설정
    adc.ADC_Mode = ADC_Mode_Independent;
    adc.ADC_ScanConvMode = DISABLE;
    adc.ADC_ContinuousConvMode = ENABLE; // [중요] 연속 변환 모드 (계속 측정)
    adc.ADC_ExternalTrigConv = ADC_ExternalTrigConv_None;
    adc.ADC_DataAlign = ADC_DataAlign_Right;
    adc.ADC_NbrOfChannel = 1;
    ADC_Init(ADC1, &adc);

    ADC_RegularChannelConfig(ADC1, ADC_Channel_1, 1, ADC_SampleTime_55Cycles5);

    // ADC의 DMA 요청 활성화
    ADC_DMACmd(ADC1, ENABLE);
    ADC_Cmd(ADC1, ENABLE);

    // 캘리브레이션
    ADC_ResetCalibration(ADC1);
    while (ADC_GetResetCalibrationStatus(ADC1))
        ;
    ADC_StartCalibration(ADC1);
    while (ADC_GetCalibrationStatus(ADC1))
        ;

    // 변환 시작 (이제부터 DMA가 자동으로 adc_dma_buffer를 채움)
    ADC_SoftwareStartConvCmd(ADC1, ENABLE);
}

/* ================================================================ */
/* [추가] 통신 관련 설정 및 함수 */
/* ================================================================ */

// UART 초기화 (PD5, PD6 리매핑 포함)
void USART_Setup(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;

    // 클럭 활성화 (UART1, UART2, AFIO)
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB | RCC_APB2Periph_GPIOD | RCC_APB2Periph_AFIO | RCC_APB2Periph_USART1, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2 | RCC_APB1Periph_USART3, ENABLE);

    // [UART1 - PC] PA9(TX), PA10(RX)
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    // [UART2 - BT] PD5(TX), PD6(RX) - REMAP
    GPIO_PinRemapConfig(GPIO_Remap_USART2, ENABLE);
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOD, &GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOD, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10; // TX
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11; // RX
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    // UART 공통 설정 (9600bps)
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;

    USART_InitStructure.USART_BaudRate = 9600; // PC
    USART_Init(USART1, &USART_InitStructure);
    USART_Cmd(USART1, ENABLE);

    USART_InitStructure.USART_BaudRate = 9600;   // Phone
    USART_Init(USART2, &USART_InitStructure);
    USART_Cmd(USART2, ENABLE);

    USART_InitStructure.USART_BaudRate = 115200; // ★ AI (ESP32 속도에 맞춤)
    USART_Init(USART3, &USART_InitStructure);
    USART_Cmd(USART3, ENABLE);

    // 수신 인터럽트 설정
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
    USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);
}

// 문자열 전송 함수
void UART2_SendString(char *msg)
{
    while (*msg)
    {
        USART_SendData(USART2, (uint16_t)*msg++);
        while (USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET)
            ;
    }
}

// 인터럽트 설정 (마지막에 호출)
void NVIC_Config_Final(void)
{
    NVIC_InitTypeDef nvic;
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    // UART1 (PC)
    nvic.NVIC_IRQChannel = USART1_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 0;
    nvic.NVIC_IRQChannelSubPriority = 0;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    // UART2 (BT)
    nvic.NVIC_IRQChannel = USART2_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 0;
    nvic.NVIC_IRQChannelSubPriority = 1;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    // UART3 (AI)
    nvic.NVIC_IRQChannel = USART3_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 0; 
    nvic.NVIC_IRQChannelSubPriority = 2;
    nvic.NVIC_IRQChannelCmd = ENABLE; 
    NVIC_Init(&nvic);

    // TIM2 (H, W 센서) - 우선순위 낮춤 (통신 방해 방지)
    nvic.NVIC_IRQChannel = TIM2_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority = 0;
    NVIC_Init(&nvic);

    // TIM4 (L 센서)
    nvic.NVIC_IRQChannel = TIM4_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority = 1;
    NVIC_Init(&nvic);
}

void USART1_IRQHandler(void)
{
    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        USART_SendData(USART2, USART_ReceiveData(USART1)); // Echo to BT
        USART_ClearITPendingBit(USART1, USART_IT_RXNE);
    }
    // ORE 에러 처리 (필수)
    if (USART_GetFlagStatus(USART1, USART_FLAG_ORE) != RESET)
    {
        (void)USART1->SR;
        (void)USART1->DR;
    }
}

void USART2_IRQHandler(void)
{
    if (USART_GetITStatus(USART2, USART_IT_RXNE) != RESET)
    {
        USART_SendData(USART1, USART_ReceiveData(USART2)); // Echo to PC
        USART_ClearITPendingBit(USART2, USART_IT_RXNE);
    }
    // ORE 에러 처리 (필수)
    if (USART_GetFlagStatus(USART2, USART_FLAG_ORE) != RESET)
    {
        (void)USART2->SR;
        (void)USART2->DR;
    }
}

void USART3_IRQHandler(void) {
    if (USART_GetITStatus(USART3, USART_IT_RXNE) != RESET) {
        char ch = USART_ReceiveData(USART3);

        // 버퍼링
        if (rx_idx_ai < 99) rx_buffer_ai[rx_idx_ai++] = ch;

        // 파싱 ("Winner [1]" 형태)
        if (ch == '\n' || ch == ']') {
            rx_buffer_ai[rx_idx_ai] = '\0';
            char *ptr = strstr((char*)rx_buffer_ai, "Winner [");
            if (ptr != NULL) {
                char num = *(ptr + 8); // '[' 뒤의 숫자
                if (num >= '0' && num <= '9') ai_result = num - '0';
            }
            rx_idx_ai = 0;
        }
        USART_ClearITPendingBit(USART3, USART_IT_RXNE);
    }
    // 에러 처리
    if (USART_GetFlagStatus(USART3, USART_FLAG_ORE) != RESET) { (void)USART3->SR; (void)USART3->DR; }
}

/* ================================================================ */
/* 기존 하드웨어/센서 제어 코드 (변경 없음) */
/* ================================================================ */
void System_Setup(void)
{
    SystemInit();
    LCD_Init();

    GPIO_InitTypeDef gpio;
    TIM_TimeBaseInitTypeDef tim;
    TIM_ICInitTypeDef ic;
    // NVIC_InitTypeDef nvic; // -> NVIC_Config_Final로 이동됨

    // 클럭
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO | RCC_APB2Periph_ADC1, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2 | RCC_APB1Periph_TIM3 | RCC_APB1Periph_TIM4, ENABLE);

    // [Trig]
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_5;
    GPIO_Init(GPIOB, &gpio);

    // [Echo H, W]
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    gpio.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_2;
    GPIO_Init(GPIOA, &gpio);

    // [Echo L]
    gpio.GPIO_Pin = GPIO_Pin_6;
    GPIO_Init(GPIOB, &gpio);

    // [ADC]
    gpio.GPIO_Mode = GPIO_Mode_AIN;
    gpio.GPIO_Pin = GPIO_Pin_1;
    GPIO_Init(GPIOA, &gpio);

    ADC_DMA_Setup();

    // TIM2 설정
    tim.TIM_Prescaler = 72 - 1;
    tim.TIM_Period = 0xFFFF;
    tim.TIM_ClockDivision = 0;
    tim.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM2, &tim);

    ic.TIM_ICPrescaler = TIM_ICPSC_DIV1;
    ic.TIM_ICSelection = TIM_ICSelection_DirectTI;
    ic.TIM_ICFilter = 0;
    ic.TIM_ICPolarity = TIM_ICPolarity_Rising;

    ic.TIM_Channel = TIM_Channel_1;
    TIM_ICInit(TIM2, &ic);
    ic.TIM_Channel = TIM_Channel_3;
    TIM_ICInit(TIM2, &ic);
    TIM_ITConfig(TIM2, TIM_IT_CC1 | TIM_IT_CC3, ENABLE);
    TIM_Cmd(TIM2, ENABLE);

    // TIM4 설정
    TIM_TimeBaseInit(TIM4, &tim);
    ic.TIM_Channel = TIM_Channel_1;
    TIM_ICInit(TIM4, &ic);
    TIM_ITConfig(TIM4, TIM_IT_CC1, ENABLE);
    TIM_Cmd(TIM4, ENABLE);
}

void Servo_Init(void)
{
    GPIO_InitTypeDef gpio;
    TIM_TimeBaseInitTypeDef tim;
    TIM_OCInitTypeDef tim_oc;

    gpio.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    tim.TIM_Prescaler = 72 - 1;
    tim.TIM_Period = 20000 - 1;
    tim.TIM_ClockDivision = 0;
    tim.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM3, &tim);

    tim_oc.TIM_OCMode = TIM_OCMode_PWM1;
    tim_oc.TIM_OutputState = TIM_OutputState_Enable;
    tim_oc.TIM_Pulse = 100;
    tim_oc.TIM_OCPolarity = TIM_OCPolarity_High;

    TIM_OC1Init(TIM3, &tim_oc);
    TIM_OC2Init(TIM3, &tim_oc);
    TIM_OC1PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_OC2PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_Cmd(TIM3, ENABLE);
}

void Servo_Control(uint8_t motor_id, int pulse)
{
    if (motor_id == 1)
        TIM_SetCompare1(TIM3, pulse);
    else if (motor_id == 2)
        TIM_SetCompare2(TIM3, pulse);
}

// 타이머 핸들러들
void TIM2_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM2, TIM_IT_CC1) != RESET)
    {
        TIM_ClearITPendingBit(TIM2, TIM_IT_CC1);
        uint16_t cap = TIM_GetCapture1(TIM2);
        if (ic_state[0] == 0)
        {
            t_rise[0] = cap;
            TIM_OC1PolarityConfig(TIM2, TIM_ICPolarity_Falling);
            ic_state[0] = 1;
        }
        else
        {
            t_fall[0] = cap;
            TIM_OC1PolarityConfig(TIM2, TIM_ICPolarity_Rising);
            ic_state[0] = 0;
            ic_done[0] = 1;
        }
    }
    if (TIM_GetITStatus(TIM2, TIM_IT_CC3) != RESET)
    {
        TIM_ClearITPendingBit(TIM2, TIM_IT_CC3);
        uint16_t cap = TIM_GetCapture3(TIM2);
        if (ic_state[1] == 0)
        {
            t_rise[1] = cap;
            TIM_OC3PolarityConfig(TIM2, TIM_ICPolarity_Falling);
            ic_state[1] = 1;
        }
        else
        {
            t_fall[1] = cap;
            TIM_OC3PolarityConfig(TIM2, TIM_ICPolarity_Rising);
            ic_state[1] = 0;
            ic_done[1] = 1;
        }
    }
}

void TIM4_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM4, TIM_IT_CC1) != RESET)
    {
        TIM_ClearITPendingBit(TIM4, TIM_IT_CC1);
        uint16_t cap = TIM_GetCapture1(TIM4);
        if (ic_state[2] == 0)
        {
            t_rise[2] = cap;
            TIM_OC1PolarityConfig(TIM4, TIM_ICPolarity_Falling);
            ic_state[2] = 1;
        }
        else
        {
            t_fall[2] = cap;
            TIM_OC1PolarityConfig(TIM4, TIM_ICPolarity_Rising);
            ic_state[2] = 0;
            ic_done[2] = 1;
        }
    }
}

uint32_t Measure_Distance(int idx)
{
    GPIO_TypeDef *t_port;
    uint16_t t_pin;
    if (idx == 0)
    {
        t_port = GPIOB;
        t_pin = GPIO_Pin_0;
    }
    else if (idx == 1)
    {
        t_port = GPIOB;
        t_pin = GPIO_Pin_1;
    }
    else
    {
        t_port = GPIOB;
        t_pin = GPIO_Pin_5;
    }

    ic_done[idx] = 0;
    ic_state[idx] = 0;
    if (idx == 2)
        TIM_SetCounter(TIM4, 0);
    else
        TIM_SetCounter(TIM2, 0);
    Trigger(t_port, t_pin);

    uint32_t timeout = 50000;
    while (!ic_done[idx])
    {
        if (timeout-- == 0)
        {
            return 0;
        }
        delay_us(1);
    }
    uint32_t diff = (t_fall[idx] >= t_rise[idx]) ? (t_fall[idx] - t_rise[idx]) : (0xFFFF - t_rise[idx] + t_fall[idx]);
    return (diff * 10) / 58;
}

void Trigger(GPIO_TypeDef *port, uint16_t pin)
{
    GPIO_SetBits(port, pin);
    delay_us(10);
    GPIO_ResetBits(port, pin);
}
void delay_us(uint32_t us)
{
    uint16_t start = TIM2->CNT;
    while ((uint16_t)(TIM2->CNT - start) < us)
        ;
}
void delay_ms(uint32_t ms)
{
    while (ms--)
        delay_us(1000);
}