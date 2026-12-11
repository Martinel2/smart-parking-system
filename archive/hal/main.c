#include "main.h"
#include "stm32f1xx_hal.h"
#include <stdio.h>
#include <string.h>

/* --- 전역 핸들 선언 --- */
ADC_HandleTypeDef hadc1;
UART_HandleTypeDef huart1;
SPI_HandleTypeDef hspi1;

/* --- 변수 선언 --- */
uint8_t rx_buffer[1];
char rx_string[64];
int rx_index = 0;
volatile uint8_t data_ready = 0;

uint32_t pressure_val = 0;
uint32_t dist[5] = {0};

/* --- 함수 원형 선언 --- */
void SystemClock_Config(void);
void Init_GPIO(void);
void Init_ADC(void);
void Init_UART(void);
void Init_SPI(void);
void delay_us(uint32_t us);
uint32_t Measure_Distance(GPIO_TypeDef* TrigPort, uint16_t TrigPin, GPIO_TypeDef* EchoPort, uint16_t EchoPin);

/* ===============================================================================
 * MAIN FUNCTION
 * =============================================================================== */
int main(void)
{
    /* 1. HAL 라이브러리 초기화 */
    HAL_Init();

    /* 2. 시스템 클럭 설정 (72MHz) - 수동 설정 함수 호출 */
    SystemClock_Config();

    /* 3. 주변장치 초기화 */
    Init_GPIO();  // LED, 모터, 초음파, LCD 제어핀
    Init_ADC();   // 압력센서
    Init_SPI();   // LCD 통신
    Init_UART();  // PC 통신

    /* 4. DWT(Delay용) 활성화 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    /* 5. LCD 초기화 */
    LCD_Init();
    LCD_Clear(BLACK);
    LCD_ShowString(10, 10, "System Booting...", WHITE);

    /* 6. UART 수신 인터럽트 시작 */
    HAL_UART_Receive_IT(&huart1, rx_buffer, 1);
    
    LCD_ShowString(10, 30, "Ready.", GREEN);

    while (1)
    {
        /* --- 1. 압력 센서 측정 --- */
        HAL_ADC_Start(&hadc1);
        if (HAL_ADC_PollForConversion(&hadc1, 100) == HAL_OK) {
            pressure_val = HAL_ADC_GetValue(&hadc1);
        }
        HAL_ADC_Stop(&hadc1);

        /* --- 2. 차량 진입 감지 (Threshold > 1000) --- */
        if (pressure_val > 1000) {
            LCD_Clear(BLACK);
            LCD_ShowString(10, 10, "Car Detected!", GREEN);
            
            // 5방향 초음파 순차 측정
            dist[0] = Measure_Distance(GPIOE, GPIO_PIN_0, GPIOE, GPIO_PIN_1); HAL_Delay(30);
            dist[1] = Measure_Distance(GPIOE, GPIO_PIN_2, GPIOE, GPIO_PIN_3); HAL_Delay(30);
            dist[2] = Measure_Distance(GPIOE, GPIO_PIN_4, GPIOE, GPIO_PIN_5); HAL_Delay(30);
            dist[3] = Measure_Distance(GPIOE, GPIO_PIN_6, GPIOE, GPIO_PIN_7); HAL_Delay(30);
            dist[4] = Measure_Distance(GPIOE, GPIO_PIN_8, GPIOE, GPIO_PIN_9); HAL_Delay(30);

            // PC로 데이터 전송
            char msg[100];
            sprintf(msg, "DATA,%lu,%lu,%lu,%lu,%lu,%lu\n", 
                    pressure_val, dist[0], dist[1], dist[2], dist[3], dist[4]);
            HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
            
            // LCD에 측정값 표시
            char lcd_buf[30];
            sprintf(lcd_buf, "W:%lu H:%lu", dist[0], dist[2]); 
            LCD_ShowString(10, 50, lcd_buf, WHITE);

            HAL_Delay(1000); // 중복 전송 방지
        }

        /* --- 3. PC 명령 처리 --- */
        if (data_ready) {
            data_ready = 0;
            if (strstr(rx_string, "OPEN") != NULL) {
                LCD_Clear(BLUE);
                LCD_ShowString(20, 60, "Gate Opening", WHITE);
                
                // 모터 열기
                HAL_GPIO_WritePin(GPIOD, GPIO_PIN_0, GPIO_PIN_SET);
                HAL_GPIO_WritePin(GPIOD, GPIO_PIN_1, GPIO_PIN_RESET);
                HAL_Delay(3000);
                
                // 모터 정지 (닫기 로직은 필요시 추가)
                HAL_GPIO_WritePin(GPIOD, GPIO_PIN_0, GPIO_PIN_RESET);
                HAL_GPIO_WritePin(GPIOD, GPIO_PIN_1, GPIO_PIN_RESET);
                
                LCD_Clear(BLACK);
                LCD_ShowString(10, 10, "Waiting...", WHITE);
            }
        }
        HAL_Delay(50);
    }
}

/* ===============================================================================
 * MANUAL INITIALIZATION FUNCTIONS
 * =============================================================================== */

/* 1. 시스템 클럭 설정 (STM32F107 72MHz 기준) */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
    RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

    // HSE(외부 크리스탈 25MHz) 사용 -> PLL -> 72MHz 설정
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV2;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9; // (25/2) * 9 = 112.5?? (Connectivity line check required)
    // F107 Connectivity Line은 설정이 조금 다릅니다. 일반적인 72MHz 설정을 시도합니다.
    // 만약 보드 크리스탈이 8MHz라면 PLLMUL9 = 72MHz.
    // 25MHz라면 PREDIV2 -> PLL2 -> PREDIV1 복잡한 과정이 필요할 수 있으나,
    // 여기서는 기본 HSI(내부 클럭) 기반으로 안전하게 36~48MHz로 설정하거나,
    // 가장 안전한 HSI 설정을 우선 제공합니다. (외부 크리스탈 문제 배제)
    
    /* 안전 모드: HSI(내부 RC) 사용 -> 36MHz (시스템 안정성 우선) */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
    RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9; // 8MHz / 2 * 9 = 36MHz
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        // Error Handler
    }

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                                |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2; // Max 36MHz
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1; // Max 72MHz

    HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1);
    
    // ADC 클럭
    PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
    PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV4;
    HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit);
}

/* 2. GPIO 초기화 */
void Init_GPIO(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* GPIO 클럭 활성화 */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();

    /* LCD 제어 핀 (PA2:RST, PA3:DC, PA4:CS) */
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2|GPIO_PIN_3|GPIO_PIN_4, GPIO_PIN_SET);
    GPIO_InitStruct.Pin = GPIO_PIN_2|GPIO_PIN_3|GPIO_PIN_4;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* 모터 제어 핀 (PD0, PD1) */
    GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
    HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

    /* 초음파 Trig (PE0,2,4,6,8) - 출력 */
    GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_2|GPIO_PIN_4|GPIO_PIN_6|GPIO_PIN_8;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

    /* 초음파 Echo (PE1,3,5,7,9) - 입력 */
    GPIO_InitStruct.Pin = GPIO_PIN_1|GPIO_PIN_3|GPIO_PIN_5|GPIO_PIN_7|GPIO_PIN_9;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);
}

/* 3. UART 초기화 (PA9:TX, PA10:RX) */
void Init_UART(void)
{
    __HAL_RCC_USART1_CLK_ENABLE();
    
    // PA9(TX), PA10(RX) 핀 설정은 보통 HAL_UART_MspInit에서 하지만, 간소화를 위해 여기서 직접 설정
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_9;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_10;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    huart1.Instance = USART1;
    huart1.Init.BaudRate = 9600;
    huart1.Init.WordLength = UART_WORDLENGTH_8B;
    huart1.Init.StopBits = UART_STOPBITS_1;
    huart1.Init.Parity = UART_PARITY_NONE;
    huart1.Init.Mode = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    HAL_UART_Init(&huart1);

    /* 인터럽트 설정 (IAR 필수) */
    HAL_NVIC_SetPriority(USART1_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
}

/* 4. SPI 초기화 (LCD용) - PA5:SCK, PA7:MOSI */
void Init_SPI(void)
{
    __HAL_RCC_SPI1_CLK_ENABLE();

    // SPI 핀 설정
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_5 | GPIO_PIN_7; // SCK, MOSI
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    hspi1.Instance = SPI1;
    hspi1.Init.Mode = SPI_MODE_MASTER;
    hspi1.Init.Direction = SPI_DIRECTION_2LINES; // or 1LINE_TX
    hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi1.Init.NSS = SPI_NSS_SOFT;
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4; // 속도 조절
    hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    HAL_SPI_Init(&hspi1);
}

/* 5. ADC 초기화 (압력센서 PA0) */
void Init_ADC(void)
{
    __HAL_RCC_ADC1_CLK_ENABLE();
    
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_0;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    ADC_ChannelConfTypeDef sConfig = {0};
    hadc1.Instance = ADC1;
    hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.NbrOfConversion = 1;
    HAL_ADC_Init(&hadc1);

    sConfig.Channel = ADC_CHANNEL_0;
    sConfig.Rank = ADC_REGULAR_RANK_1;
    sConfig.SamplingTime = ADC_SAMPLETIME_13CYCLES_5;
    HAL_ADC_ConfigChannel(&hadc1, &sConfig);
}

/* --- 유틸리티 함수 --- */
void delay_us(uint32_t us) {
    uint32_t count = us * (SystemCoreClock / 1000000U);
    uint32_t start = DWT->CYCCNT;
    while((DWT->CYCCNT - start) < count);
}

uint32_t Measure_Distance(GPIO_TypeDef* TrigPort, uint16_t TrigPin, GPIO_TypeDef* EchoPort, uint16_t EchoPin) {
    uint32_t local_time = 0;
    HAL_GPIO_WritePin(TrigPort, TrigPin, GPIO_PIN_SET);
    delay_us(10);
    HAL_GPIO_WritePin(TrigPort, TrigPin, GPIO_PIN_RESET);
    
    int timeout = 5000;
    while (HAL_GPIO_ReadPin(EchoPort, EchoPin) == GPIO_PIN_RESET) {
        if(timeout-- <= 0) return 0;
        delay_us(1);
    }
    while (HAL_GPIO_ReadPin(EchoPort, EchoPin) == GPIO_PIN_SET) {
        local_time++;
        delay_us(1);
        if(local_time > 25000) break;
    }
    return (local_time * 0.034) / 2;
}

// UART 인터럽트 핸들러
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) {
        if (rx_buffer[0] == '\n') {
            rx_string[rx_index] = '\0';
            rx_index = 0;
            data_ready = 1;
        } else {
            if (rx_index < 63) rx_string[rx_index++] = (char)rx_buffer[0];
        }
        HAL_UART_Receive_IT(&huart1, rx_buffer, 1);
    }
}

// STM32 인터럽트 벡터 핸들러 (IAR에서는 startup_stm32f107xc.s가 연결해줌)
// 만약 링크 에러가 나면 이 함수 이름을 확인해야 함.
void USART1_IRQHandler(void) {
    HAL_UART_IRQHandler(&huart1);
}