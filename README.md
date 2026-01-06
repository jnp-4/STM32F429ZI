## 🗂️ 주요 코드 구조

### 1.  stm32f4xx_it.c

**CAN1_RX0_IRQHandler** 

- **역할** : CAN FIFO 버퍼에 새 메시지가 들어오면 메세지 파싱→버퍼 저장→Task 실행을 위한 플래그 세팅

**SPI1_IRQHandler** 

- **역할** : 데이터 레지스터에 수신되면 읽는 동시에 RXNE 플래그 클리어. 허용된 문자만 처리 후 Task 실행 위한 플래그 세팅.

### 2. main.c

**StartCANTask(우선순위1)**

- **역할** : CAN 핸들러에서 세팅한 rx_flag와 데이터를 확인해 작업처리
    - STOP 명령 ‘S’ 수신 : 모터 정지 후 CAN ‘STOP’ 응답송신.
    - Warning 명령 ‘W’ 수신 : WarningTask 깨워서 LED/부저 토글
    

**StartSPITask(우선순위2)**

- **역할** : SPI 핸들러에서 spi_flag가 세팅되면 SPI_input()실행하여 모터/LED/부저 명령 수행.
    
    

**StartWarningTask(우선순위3)**

- **역할** : warninig 세마포어를 대기하다가 허용되면 LED/부저 상태를 토글.
    - CAN명령(’W)과 SPI명령(’W’)에 의해 세마포어가 주어지면 실행됨.
    - CAN id 값에 따라 전,후,좌우 각 위치 별 LED를 토글.
    

**SPI_input(void)**

- **역할** : StartSPITASK에서 호출되면, SPI 수신 문자에 따른 모터 방향 제어 후 응답송신.
    - ‘F’,’B’,’L’,’R’,’S’ : 전 후 좌 우 방향과 제동요청에 따른 DC모터 CCR값을 조정하는 Mortor_xx 함수 호출
    - ‘W’ : warning 세마포어를 주어 StartWarningTask 실행
    - 작업 처리 후 SPI 응답 송신.
    

**xx_INIT(void) (LEDS_Init,CAN1_Init,SPI1_Init,Uart3_Init, Motor_Init)**

- **역할** : CAN1, SPI1, Uart3(디버깅용), PWM, LED, Buzzer 의 peripheral 핀을 활성화하고, 사용할 레지스터의 모드를 설정.
