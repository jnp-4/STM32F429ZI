/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "string.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdarg.h"
#include "stdio.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define CAN_INIT_TIMEOUT   1000000U
#define SPI_SIGNAL (1U<<0)
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

osThreadId CANTaskHandle;
osThreadId SPITaskHandle;
osThreadId warningTaskHandle;
osThreadId motorTaskHandle;
/* USER CODE BEGIN PV */
volatile uint8_t rx_data = 0;
char spi_msg[100];
int cnt=0;
volatile uint8_t can_rx_data[8];
volatile uint8_t rx_flag = 0;
volatile uint8_t spi_flag = 0;
volatile uint32_t id;
uint8_t can_msg[8];
volatile uint32_t id;               // 이벤트 받은 위치 ID (0x101~0x104)
SemaphoreHandle_t warningSem;       // WarningTask 깨우기용
uint8_t led_state[4] = {0,0,0,0};    // 각 LED 상태 저장
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void StartCANTask(void const * argument);
void StartSPITask(void const * argument);
void StartWarningTask(void const * argument);
void StartMotorTask(void const * argument);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void LEDs_Init(void){
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;   // GPIOB 클럭 활성화
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOEEN;   // GPIOE 클럭 활성화
    // PB0, PB1, PB7를 출력 모드로 설정
    GPIOB->MODER &= ~(GPIO_MODER_MODER0_Msk | GPIO_MODER_MODER1_Msk | GPIO_MODER_MODER7_Msk);
    GPIOB->MODER |=  (1U << (0*2))  // PB0 output
                   | (1U << (1*2))  // PB1 output
                   | (1U << (7*2)); // PB7 output

    GPIOE->MODER &= ~((0x3 << (8*2)) | (0x3 << (9*2)) | (0x3 << (10*2)));
    GPIOE->MODER |=  ((0x1 << (8*2)) | (0x1 << (9*2)) | (0x1 << (10*2))); // Output mode
}

void Uart3_Init(int baud){
  /* USER CODE BEGIN 2 */
  // GPD 8,9
  // clock enable: GPIOD, USART3
  RCC->AHB1ENR |= 1<<3;
  RCC->APB1ENR |= 1<<18;

  // port: alternate, push pull, (pu/pd disable)
  GPIOD->MODER &= ~(0x3<<9*2 | 0x3<<8*2);
  GPIOD->MODER |= (0x2<<9*2 | 0x2<<8*2);

  // MUX: alternate -> usart3
  GPIOD->AFR[1] &= ~(0xf<<4 | 0xf<<0);
  GPIOD->AFR[1] |= (0x7<<4 | 0x7<<0);

  // CR1, CR2, CR3, BRR
  // 15:0(oversampling), 13:1(USART enable), 12:0(8bit), 10:0(parity disable), 3:1(TX enable), 2:1(RX enable)
  USART3->CR1 = (0<<15 | 1<<13 | 0<<12 | 0<<10 | 1<<3 | 1<<2);
  USART3->CR2 = (0x0<<12);  // (00): 1 stop bit
  USART3->CR3 = 0;

  unsigned int pclk = 42000000, mant, frac;
  double div = pclk/(16.0*baud);
  mant = (unsigned int)div;
  frac = (int)((div - mant)*16 + 0.5);
  mant += frac>>4;      // 반올림이 되었다면 +1
  USART3->BRR = (mant&0xfff)<<4 | (frac&0xf);
}

void Uart3_Send_Byte(char ch){
  if(ch==0x0a){ // new line
//      while(((USART3->SR>>7) & 0x1)==0);    // wait tx empty
//      USART3->DR = (char)0x0d;
      Uart3_Send_Byte(0x0d);
  }
  while(((USART3->SR>>7) & 0x1)==0);  // wait tx empty
  USART3->DR = (char)ch;
}

void Uart3_Send_String(char *pt)
{
  while(*pt!=0)
  {
    Uart3_Send_Byte(*pt++);
  }
}

void Uart3_Printf(char *fmt,...)
{
  va_list ap;
  char string[256];

  va_start(ap,fmt);
  vsprintf(string,fmt,ap);
  Uart3_Send_String(string);
  va_end(ap);
}

void SPI1_Init(void){
	//GPIOA 클럭 활성화 (PA4~PA7 사용)
	RCC->AHB1ENR |= 0x1<<0;

	//PA4~7 AF 모드 설정 10
	GPIOA->MODER &= ~((0x3<<(4*2)) | (0x3 << (5*2)) |
			(0x3<<(6*2)) | (0x3 << (7*2)));
	GPIOA->MODER |= ((0x2 <<(4*2)) | (0x2 <<(5*2)) |
			(0x2 << (6*2)) | (0x2 << (7*2)));

	//AF5(SPI1)로 설정

	GPIOA->AFR[0] &= ~((0xF << (4*4)) | (0xF << (5*4)) |
			(0xF << (6*4)) | (0xF << (7*4)));
	GPIOA->AFR[0] |= ((0x5 << (4*4))| (0x5 << (5*4)) |
			(0x5 << (6*4)) | (0x5 << (7*4)));

	//SPI 클럭 활성화
	RCC->APB2ENR |= 0x1 <<12;

	//SPI 설정
	SPI1->CR1 = 0; // 초기화
	SPI1->CR1 &= ~(0x1<<2);         // 슬레이브 모드
	// Full-Duplex 2-line, 8-bit

	// 명시적 Full-Duplex, rxonly disable, 8bit(reset value0이라서 안함)
	//  SPI1->CR1 &= ~(SPI_CR1_BIDIMODE | SPI_CR1_RXONLY | SPI_CR1_DFF);

	SPI1->CR1 |= SPI_CR1_SPE; // SPI enable
	SPI1->CR2 |= (1<<6); //RXNEIE : 수신 인터럽트 enable

	NVIC_SetPriority(SPI1_IRQn, 5);//핸들러 우선순위도 전달
	NVIC_EnableIRQ(SPI1_IRQn);//NVIC에 등록 (35)
	//NVIC->ISER[1] |= (1<<3);//32~63 ISER[1], 35-32=3bit
}

char SPI1_Receive(void){
	while (!(SPI1->SR & SPI_SR_RXNE));
	return (char)(SPI1->DR);
}

void SPI1_Sendchar(char c){
	while (!(SPI1->SR & SPI_SR_TXE));
	SPI1->DR =c;
}

void SPI1_SendString(const char* str){
	while(*str){
		SPI1_Sendchar(*str++);
	}
	SPI1_Sendchar('\0');
}

void CAN1_Init(void){
    Uart3_Printf(">>> CAN1_Init() start\r\n");

    // 1) GPIO 설정 (PB8=RX, PB9=TX → AF9)
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    GPIOB->MODER &= ~((0x3 << (8*2)) | (0x3 << (9*2)));
    GPIOB->MODER |=  ((0x2 << (8*2)) | (0x2 << (9*2)));
    GPIOB->AFR[1] &= ~((0xF << 0) | (0xF << 4));
    GPIOB->AFR[1] |=  ((0x9 << 0) | (0x9 << 4));
    GPIOB->OSPEEDR |= ((0x3 << (8*2)) | (0x3 << (9*2)));

    // 2) CAN 클럭 인에이블
    RCC->APB1ENR |= RCC_APB1ENR_CAN1EN;

    // 3) Init 모드 진입 요청
    CAN1->MCR |= CAN_MCR_INRQ;
    {
        uint32_t tmo = 0;
        while (!(CAN1->MSR & CAN_MSR_INAK) && tmo++ < CAN_INIT_TIMEOUT);
        if (CAN1->MSR & CAN_MSR_INAK) {
            Uart3_Printf("OK: entered INIT mode (MSR=0x%08lX)\r\n", (unsigned long)CAN1->MSR);
        } else {
            Uart3_Printf("ERR: INIT timeout (MSR=0x%08lX)\r\n", (unsigned long)CAN1->MSR);
        }
    }

    // 4) Bit timing 설정 (125 kbps)
    CAN1->BTR = (0 << 24)    // SJW = 1
              | (12 << 16)   // TS1 = 13
              | (1  << 20)   // TS2 = 2
              | (20 << 0);   // Prescaler = 21

    // 5) 슬립 모드 해제
    CAN1->MCR &= ~CAN_MCR_SLEEP;
    {
        uint32_t tmo = 0;
        while ((CAN1->MSR & CAN_MSR_SLAK) && tmo++ < CAN_INIT_TIMEOUT);
        Uart3_Printf("Sleep ack cleared (MSR=0x%08lX)\r\n", (unsigned long)CAN1->MSR);
    }

    // 6) Auto-retransmission, bus-off 복구, 우선순위 등 설정
    CAN1->MCR &= ~CAN_MCR_NART;
    CAN1->MCR |=  CAN_MCR_ABOM;
    CAN1->MCR &= ~(CAN_MCR_TTCM | CAN_MCR_RFLM);
    CAN1->MCR &= ~CAN_MCR_TXFP;

    // 7) 필터 설정 (Init 모드에서만 가능)
    CAN1->FMR |=  CAN_FMR_FINIT;
    CAN1->FA1R |= (1 << 0);      // 필터 #0 활성화
    CAN1->FS1R |= (1 << 0);      // 32-bit scale
    CAN1->FM1R &= ~(1 << 0);     // mask mode
    CAN1->sFilterRegister[0].FR1 = 0x00000000;
    CAN1->sFilterRegister[0].FR2 = 0x00000000;
    CAN1->FMR &= ~CAN_FMR_FINIT;

    // 8) Normal 모드 진입 요청
    CAN1->MCR &= ~CAN_MCR_INRQ;
    {
        uint32_t tmo = 0;
        while ((CAN1->MSR & CAN_MSR_INAK) && tmo++ < CAN_INIT_TIMEOUT);
        if (!(CAN1->MSR & CAN_MSR_INAK)) {
            Uart3_Printf("OK: entered NORMAL mode (MSR=0x%08lX)\r\n",
                         (unsigned long)CAN1->MSR);
        } else {
            Uart3_Printf("ERR: NORMAL timeout (MSR=0x%08lX)\r\n",
                         (unsigned long)CAN1->MSR);
        }
    }

    // 9) RX0 interrupt enable
    CAN1->IER |= CAN_IER_FMPIE0;
    NVIC_SetPriority(CAN1_RX0_IRQn, 5);
    NVIC_EnableIRQ(CAN1_RX0_IRQn);

    Uart3_Printf(">>> CAN1_Init() done!!\r\n");
}

void CAN1_Send(uint16_t std_id, uint8_t *data, uint8_t len){
	while (!(CAN1->TSR & CAN_TSR_TME0));  // TX mailbox empty

	CAN1->sTxMailBox[0].TIR = (std_id << 21);  // standard ID
	CAN1->sTxMailBox[0].TIR &= ~CAN_TI0R_IDE;  // IDE = 0 (표준 ID)
	CAN1->sTxMailBox[0].TDTR = len;
	CAN1->sTxMailBox[0].TDLR = (data[3]<<24) | (data[2]<<16) | (data[1]<<8) | (data[0]);
	CAN1->sTxMailBox[0].TDHR = (data[7]<<24) | (data[6]<<16) | (data[5]<<8) | (data[4]);
	CAN1->sTxMailBox[0].TIR |= CAN_TI0R_TXRQ;  // Request transmission
}

void Motor_Init(void){
	RCC->AHB1ENR|= (0x1 <<2);//gpio C

	// ENA (PC6), ENB (PC7) -> AF  (PWM출력)
	GPIOC->MODER &= ~((0x3 << (6*2)) | (0x3 << (7*2)));
	GPIOC->MODER |=  ((0x2 << (6*2)) | (0x2 << (7*2))); // AF
	GPIOC->AFR[0] &= ~((0xF << (6*4)) | (0xF << (7*4)));
	GPIOC->AFR[0] |=  ((0x2 << (6*4)) | (0x2 << (7*4))); // AF2 (TIM3)

	// IN1 (PD0), IN2 (PD1), IN3 (PD2), IN4 (PD3) -> Output
	GPIOD->MODER &= ~((0x3 << (0*2)) | (0x3 << (1*2)) | (0x3 << (2*2)) | (0x3 << (3*2)));
	GPIOD->MODER |=  ((0x1 << (0*2)) | (0x1 << (1*2)) | (0x1 << (2*2)) | (0x1 << (3*2)));

	RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;

	TIM3->PSC = 83;       // 84MHz / (83+1) = 1MHz
	TIM3->ARR = 999;      // 1kHz 주기
	TIM3->CCR1 = 0;       // 모터1 속도
	TIM3->CCR2 = 0;       // 모터2 속도

	// CH1 (PC6, 모터1)
	TIM3->CCMR1 |= (6 << 4);   // PWM mode 1
	TIM3->CCMR1 |= TIM_CCMR1_OC1PE;//output compare 1 preload enable
	TIM3->CCER |= TIM_CCER_CC1E;//pwm 신호 핀으로 출력

	// CH2 (PC7, 모터2)
	TIM3->CCMR1 |= (6 << 12);
	TIM3->CCMR1 |= TIM_CCMR1_OC2PE;
	TIM3->CCER |= TIM_CCER_CC2E;

	TIM3->CR1 |= TIM_CR1_ARPE;
	TIM3->EGR |= TIM_EGR_UG;
	TIM3->CR1 |= TIM_CR1_CEN;
}

void Motor_Forward(void) {
    // 9
    GPIOD->ODR |= (1<<0);  // IN1 = 1
    GPIOD->ODR &= ~(1<<1); // IN2 = 0
    GPIOD->ODR &= ~(1<<2); // IN3 = 0
    GPIOD->ODR |= (1<<3);  // IN4 = 1

    // 속도 설정 (PWM)
    TIM3->CCR1 = 1000; // 속도 (0~999)
    TIM3->CCR2 = 1000;
}

void Motor_Backward(void) {
	// 6
	GPIOD->ODR &= ~(1<<0); // IN1 = 0
	GPIOD->ODR |= (1<<1);  // IN2 = 1
	GPIOD->ODR |= (1<<2);  // IN3 = 1
	GPIOD->ODR &= ~(1<<3); // IN4 = 0

    TIM3->CCR1 = 1000;
    TIM3->CCR2 = 1000;
}

void Motor_Left(void) {
	// 9
	GPIOD->ODR |= (1<<0);  // IN1 = 1
	GPIOD->ODR &= ~(1<<1); // IN2 = 0
	GPIOD->ODR &= ~(1<<2); // IN3 = 0
	GPIOD->ODR |= (1<<3);  // IN4 = 1

    TIM3->CCR1 = 1000;
    TIM3->CCR2 = 250;
}

void Motor_Right(void) {
	// 9
	GPIOD->ODR |= (1<<0);  // IN1 = 1
	GPIOD->ODR &= ~(1<<1); // IN2 = 0
	GPIOD->ODR &= ~(1<<2); // IN3 = 0
	GPIOD->ODR |= (1<<3);  // IN4 = 1

    TIM3->CCR1 = 250;
    TIM3->CCR2 = 1000;
}

void Motor_Stop(void) {
    // PWM을 0으로 해서 정지
    TIM3->CCR1 = 0;
    TIM3->CCR2 = 0;
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  Uart3_Init(115200);
  LEDs_Init();
  SPI1_Init();
  CAN1_Init();
  Motor_Init();
  warningSem = xSemaphoreCreateBinary();
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */

  /* USER CODE BEGIN 2 */

  /* USER CODE END 2 */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of CANTask */
  osThreadDef(CANTask, StartCANTask, osPriorityHigh, 0, 256);
  CANTaskHandle = osThreadCreate(osThread(CANTask), NULL);

  /* definition and creation of SPITask */
  osThreadDef(SPITask, StartSPITask, osPriorityAboveNormal, 0, 256);
  SPITaskHandle = osThreadCreate(osThread(SPITask), NULL);

  /* definition and creation of warningTask */
  osThreadDef(warningTask, StartWarningTask, osPriorityNormal, 0, 256);
  warningTaskHandle = osThreadCreate(osThread(warningTask), NULL);

  /* definition and creation of motorTask */
  //osThreadDef(motorTask, StartMotorTask, osPriorityNormal, 0, 128);
  //motorTaskHandle = osThreadCreate(osThread(motorTask), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void SPI_input(void)
{
	Uart3_Printf("DR : %c\n", rx_data);
	switch (rx_data) {
	case 'A':
		GPIOB->ODR ^= (1 << 7);
		++cnt;
		Uart3_Printf("IN : %d, CCR1: %d, CCR2 : %d\n", GPIOD->ODR, TIM3->CCR1, TIM3->CCR2);
		sprintf(spi_msg, "깜빡 X %d\n", cnt);
		break;

	case 'F':
		Motor_Forward();
		Uart3_Printf("IN : %d, CCR1: %d, CCR2 : %d\n", GPIOD->ODR, TIM3->CCR1, TIM3->CCR2);
		sprintf(spi_msg, "고고곡\n");
		break;

	case 'B':
		Motor_Backward();
		Uart3_Printf("IN : %d, CCR1: %d, CCR2 : %d\n", GPIOD->ODR, TIM3->CCR1, TIM3->CCR2);
		sprintf(spi_msg, "빠꾸빠꾸\n");
		break;

	case 'L':
		Motor_Left();
		Uart3_Printf("IN : %d, CCR1: %d, CCR2 : %d\n", GPIOD->ODR, TIM3->CCR1, TIM3->CCR2);
		sprintf(spi_msg, "아 왼쪽으로~\n");
		break;

	case 'R':
		Motor_Right();
		Uart3_Printf("IN : %d, CCR1: %d, CCR2 : %d\n", GPIOD->ODR, TIM3->CCR1, TIM3->CCR2);
		sprintf(spi_msg, "오른쪽으로~\n");
		break;

	case 'S':
		Motor_Stop();
		Uart3_Printf("IN : %d, CCR1: %d, CCR2 : %d\n", GPIOD->ODR, TIM3->CCR1, TIM3->CCR2);
		sprintf(spi_msg, "멈추우시옹~\n");
		break;

	case 'W':
		id = 0x101;
		xSemaphoreGive(warningSem);
		//sprintf(spi_msg, "조심행!\n");
		break;
	default:
		sprintf(spi_msg, "Unknown\n");
		break;
	}
	SPI1_SendString(spi_msg);
}

/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartCANTask */
/**
  * @brief  Function implementing the CANTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartCANTask */
void StartCANTask(void const * argument)
{
  /* USER CODE BEGIN 5 */
  Uart3_Printf("Create CAN Task\n");
  /* Infinite loop */
  for(;;)
  {
    if(rx_flag){
	  if(can_rx_data[0]=='S'){
		memcpy(can_msg, "STOPPED", 7);
		CAN1_Send(0x501,can_msg,7);
	  }
	  else if(can_rx_data[0]=='W'){
		  xSemaphoreGive(warningSem);
	  }
    }
	rx_flag=0;
    osDelay(1);
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_StartSPITask */
/**
* @brief Function implementing the SPITask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartSPITask */
void StartSPITask(void const * argument)
{
  /* USER CODE BEGIN StartSPITask */
  Uart3_Printf("Create SPI Task\n");
  /* Infinite loop */
  for(;;)
  {
	if(spi_flag) {
	  SPI_input();
	  spi_flag = 0;
	}
    osDelay(1);
  }
  /* USER CODE END StartSPITask */
}

/* USER CODE BEGIN Header_StartWarningTask */
/**
* @brief Function implementing the warningTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartWarningTask */
void StartWarningTask(void const * argument)
{
  /* USER CODE BEGIN StartWarningTask */
  Uart3_Printf("Create Warning Task\n");
  /* Infinite loop */
  for(;;)
  {
	  if (xSemaphoreTake(warningSem, portMAX_DELAY) == pdTRUE) {
		  // id 값에 따라 led_state 토글
		  switch (id) {
		  case 0x101: led_state[0] ^= 1; break;
		  case 0x102: led_state[1] ^= 1; break;
		  case 0x103: led_state[2] ^= 1; break;
		  case 0x104: led_state[3] ^= 1; break;
		  default: break;
		  }

		  // 실제 GPIO 반영
		  if (led_state[0]) GPIOE->ODR |=  (1<<8); else GPIOE->ODR &= ~(1<<8);
		  if (led_state[1]) GPIOE->ODR |=  (1<<9); else GPIOE->ODR &= ~(1<<9);
		  if (led_state[2]) GPIOE->ODR |= (1<<10); else GPIOE->ODR &= ~(1<<10);
		  if (led_state[3]) GPIOB->ODR |=  (1<<0); else GPIOB->ODR &= ~(1<<0);

		  // 부저 제어: 하나라도 켜져 있으면 ON, 모두 꺼지면 OFF
		  if (led_state[0] || led_state[1] || led_state[2] || led_state[3]) {
			  GPIOB->ODR |=  (1<<1);
		  } else {
			  GPIOB->ODR &= ~(1<<1);
		  }
	  }
    osDelay(1);
  }
  /* USER CODE END StartWarningTask */
}

/* USER CODE BEGIN Header_StartMotorTask */
/**
* @brief Function implementing the motorTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartMotorTask */
void StartMotorTask(void const * argument)
{
  /* USER CODE BEGIN StartMotorTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartMotorTask */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
