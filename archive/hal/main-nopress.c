#include "stm32f10x.h"
#include <stdio.h>
#include <string.h>

/* --- LCD 외부 함수 선언 (lcd.c에 정의된 함수 사용) --- */
extern void LCD_Init(void);
extern void LCD_Clear(uint16_t Color);
extern void LCD_ShowString(uint16_t x, uint16_t y, char *p, uint16_t Color);

/* 색상 정의 */
#define WHITE   0xFFFF
#define BLACK   0x0000
#define BLUE    0x001F
#define GREEN   0x07E0
#define RED     0xF800

/* --- 전역 변수 --- */
uint8_t rx_buffer;          // 수신 문자 하나 담을 변수
char rx_string[64];         // 문자열 버퍼
int rx_index = 0;
volatile uint8_t data_ready = 0;

uint32_t dist[5] = {0};

/* --- 함수 원형 선언 --- */
void RCC_Configuration(void);
void GPIO_Configuration(void);
void NVIC_Configuration(void);
void USART1_Init(void);
void SPI1_Init_Config(void);
void Delay_us(uint32_t us);
void Delay_ms(uint32_t ms);
uint32_t Measure_Distance(GPIO_TypeDef* TrigPort, uint16_t TrigPin, GPIO_TypeDef* EchoPort, uint16_t EchoPin);

/* ===============================================================================
 * MAIN FUNCTION
 * =============================================================================== */
int main(void)
{
    /* 1. 시스템 초기화 (SPL 방식) */
    SystemInit();          // 시스템 클럭 설정 (72MHz)
    RCC_Configuration();   // 각 페리페럴 클럭 공급
    NVIC_Configuration();  // 인터럽트 우선순위 설정
    GPIO_Configuration();  // 핀 설정
    SPI1_Init_Config();    // LCD 통신 설정
    USART1_Init();         // PC 통신 설정

    /* DWT(Delay용) 활성화 */
    if (!(CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk)) {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CYCCNT = 0;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    }

    /* 2. LCD 초기화 */
    LCD_Init();
    LCD_Clear(BLACK);
    LCD_ShowString(10, 10, "SPL System Ready", WHITE);
    LCD_ShowString(10, 30, "Waiting...", GREEN);

    while (1)
    {
        /* --- 1. 진입 감지 (1번 센서: PE0/PE1) --- */
        // HAL_GPIO_WritePin 대신 GPIO_SetBits/ResetBits 사용
        uint32_t trigger = Measure_Distance(GPIOE, GPIO_Pin_0, GPIOE, GPIO_Pin_1);

        if (trigger > 0 && trigger < 50) { // 50cm 이내 감지
            
            // PC에 촬영 요청 전송
            printf("REQ_OCR\n"); // fputc 재정의 시 사용 가능, 아니면 아래 USART_SendData 사용
            
            LCD_Clear(BLACK);
            LCD_ShowString(10, 10, "Car Detected!", WHITE);
            LCD_ShowString(10, 30, "Processing...", BLUE);

            // 측정 값 저장
            dist[0] = trigger;
            Delay_ms(50);
            
            // 나머지 센서 측정
            dist[1] = Measure_Distance(GPIOE, GPIO_Pin_2, GPIOE, GPIO_Pin_3); Delay_ms(30);
            dist[2] = Measure_Distance(GPIOE, GPIO_Pin_4, GPIOE, GPIO_Pin_5); Delay_ms(30);
            dist[3] = Measure_Distance(GPIOE, GPIO_Pin_6, GPIOE, GPIO_Pin_7); Delay_ms(30);
            dist[4] = Measure_Distance(GPIOE, GPIO_Pin_8, GPIOE, GPIO_Pin_9); Delay_ms(30);

            // PC 응답 대기
            Delay_ms(500);
        }

        /* --- 2. PC 명령 처리 --- */
        if (data_ready) {
            data_ready = 0;

            if (strstr(rx_string, "PLATE:") != NULL) {
                char *number = rx_string + 6; // 번호판 숫자 부분

                LCD_Clear(BLACK);
                LCD_ShowString(10, 10, "License Plate:", WHITE);
                LCD_ShowString(10, 40, number, RED);
                LCD_ShowString(10, 80, "Gate Opening...", GREEN);

                // 모터 열기 (PD0=1, PD1=0)
                GPIO_SetBits(GPIOD, GPIO_Pin_0);
                GPIO_ResetBits(GPIOD, GPIO_Pin_1);
                Delay_ms(3000);

                // 모터 정지 (PD0=0, PD1=0)
                GPIO_ResetBits(GPIOD, GPIO_Pin_0);
                GPIO_ResetBits(GPIOD, GPIO_Pin_1);

                LCD_Clear(BLACK);
                LCD_ShowString(10, 10, "Waiting...", GREEN);
            }
        }
        Delay_ms(50);
    }
}

/* ===============================================================================
 * SPL INITIALIZATION FUNCTIONS
 * =============================================================================== */

void RCC_Configuration(void)
{
    /* GPIO 및 주변장치 클럭 활성화 (APB2 버스) */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOD | 
                           RCC_APB2Periph_GPIOE | RCC_APB2Periph_USART1 | 
                           RCC_APB2Periph_SPI1 | RCC_APB2Periph_AFIO, ENABLE);
}

void GPIO_Configuration(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    /* 1. 부저 끄기 (PD11, PD12, PB8 등 확인 후 추가) */
    // 타이머 충돌 방지를 위해 일반 출력으로 설정 후 끔
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11 | GPIO_Pin_12; 
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOD, &GPIO_InitStructure);
    
    GPIO_ResetBits(GPIOD, GPIO_Pin_11 | GPIO_Pin_12); // 강제 Off

    /* 2. LCD 제어 핀 (PA2, PA3, PA4) */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2 | GPIO_Pin_3 | GPIO_Pin_4;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
    GPIO_SetBits(GPIOA, GPIO_Pin_2 | GPIO_Pin_3 | GPIO_Pin_4); // 초기 High

    /* 3. LCD SPI 핀 (PA5:SCK, PA7:MOSI) - AF_PP */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5 | GPIO_Pin_7;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* 4. UART 핀 (PA9:TX, PA10:RX) */
    // TX: AF_PP
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
    // RX: Input Floating or IPU
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* 5. 모터 핀 (PD0, PD1) */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOD, &GPIO_InitStructure);

    /* 6. 초음파 Trig (PE0,2,4,6,8) - Output */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_2 | GPIO_Pin_4 | GPIO_Pin_6 | GPIO_Pin_8;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOE, &GPIO_InitStructure);

    /* 7. 초음파 Echo (PE1,3,5,7,9) - Input */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_1 | GPIO_Pin_3 | GPIO_Pin_5 | GPIO_Pin_7 | GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPD; // 풀다운 입력 추천 (노이즈 방지)
    GPIO_Init(GPIOE, &GPIO_InitStructure);
}

void USART1_Init(void)
{
    USART_InitTypeDef USART_InitStructure;

    USART_InitStructure.USART_BaudRate = 9600;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;

    USART_Init(USART1, &USART_InitStructure);
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE); // 수신 인터럽트 활성화
    USART_Cmd(USART1, ENABLE);
}

void SPI1_Init_Config(void)
{
    SPI_InitTypeDef SPI_InitStructure;

    SPI_InitStructure.SPI_Direction = SPI_Direction_2Lines_FullDuplex;
    SPI_InitStructure.SPI_Mode = SPI_Mode_Master;
    SPI_InitStructure.SPI_DataSize = SPI_DataSize_8b;
    SPI_InitStructure.SPI_CPOL = SPI_CPOL_Low;
    SPI_InitStructure.SPI_CPHA = SPI_CPHA_1Edge;
    SPI_InitStructure.SPI_NSS = SPI_NSS_Soft;
    SPI_InitStructure.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_4;
    SPI_InitStructure.SPI_FirstBit = SPI_FirstBit_MSB;
    SPI_InitStructure.SPI_CRCPolynomial = 7;

    SPI_Init(SPI1, &SPI_InitStructure);
    SPI_Cmd(SPI1, ENABLE);
}

void NVIC_Configuration(void)
{
    NVIC_InitTypeDef NVIC_InitStructure;

    /* UART1 인터럽트 우선순위 설정 */
    NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}

/* --- 유틸리티 함수 --- */

void Delay_us(uint32_t us) {
    uint32_t count = us * (SystemCoreClock / 1000000U);
    uint32_t start = DWT->CYCCNT;
    while((DWT->CYCCNT - start) < count);
}

void Delay_ms(uint32_t ms) {
    Delay_us(ms * 1000);
}

uint32_t Measure_Distance(GPIO_TypeDef* TrigPort, uint16_t TrigPin, GPIO_TypeDef* EchoPort, uint16_t EchoPin) {
    uint32_t local_time = 0;
    
    // Trig High (10us)
    GPIO_SetBits(TrigPort, TrigPin);
    Delay_us(10);
    GPIO_ResetBits(TrigPort, TrigPin);

    // Echo Wait (Timeout 적용)
    int timeout = 10000;
    while (GPIO_ReadInputDataBit(EchoPort, EchoPin) == Bit_RESET) {
        if(timeout-- <= 0) return 0;
        Delay_us(1);
    }

    // Pulse Width Measure
    while (GPIO_ReadInputDataBit(EchoPort, EchoPin) == Bit_SET) {
        local_time++;
        Delay_us(1);
        if(local_time > 25000) break; // Max distance limit
    }

    return (local_time * 0.034) / 2;
}

/* UART 인터럽트 핸들러 */
void USART1_IRQHandler(void)
{
    if(USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        rx_buffer = USART_ReceiveData(USART1); // 1바이트 수신

        if (rx_buffer == '\n') {
            rx_string[rx_index] = '\0';
            rx_index = 0;
            data_ready = 1;
        } else {
            if (rx_index < 63) rx_string[rx_index++] = (char)rx_buffer;
        }
    }
}

/* printf 사용을 위한 putc 재정의 (IAR/Keil) */
int fputc(int ch, FILE *f)
{
    USART_SendData(USART1, (uint8_t) ch);
    while (USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET);
    return ch;
}