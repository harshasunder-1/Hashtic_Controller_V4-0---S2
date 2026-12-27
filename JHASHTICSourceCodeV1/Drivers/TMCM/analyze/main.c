/* USER CODE BEGIN Header */
/**
******************************************************************************
* @file           : main.c
* @brief          : Main program body
******************************************************************************
* @attention
*
* <h2><center>&copy; Copyright (c) 2026 STMicroelectronics.
* All rights reserved.</center></h2>
*
* This software component is licensed by ST under Ultimate Liberty license
* SLA0044, the "License"; You may not use this file except in compliance with
* the License. You may obtain a copy of the License at:
*                             www.st.com/SLA0044
*
******************************************************************************
*/
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "motorcontrol.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "AS5x47P.h"
#include "EncoderFns.h"
#include "FDCAN.h"
#include "EncFaults.h"
#include "StateMachine.h"
#include "Configuration.h"
#include "StartSequence.h"
#include "motor_config.h"
#include "StopController.h"
#include "MotorController.h"
#include "TMCM_Controller.h"
#include "TMCM_Controller_Fns.h"
#include "Watchdog.h"

#include "SensorSnapshot.h"
#include "Monitor.h"
#include "FaultRegister.h"
#include "FastCANLink.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

CAN_SS_Input canSSIp;
CAN_Continuous_Input canContIp;
continousControlTimer ccT;
systemState ss;
Config c;
EncFaults encFlts;
EncABI_SPICheck abispi;
startSeq ssq;
EEConfig eecfg;
logController logC;
stopController stopC;
accelControl accel;
CustomPI pi;
segmentLimits segL;

inverter thisInverter;
inverter secondInverter;

TMCMController tmcmCntrllr;
SecInverter secInverter;

//NEW CODE
TempFsm_t tempFSM;
SensorSnapshot_t snap;
FaultRegister_t faultReg;
SecMonitorCtx_t monitorConfig;
PriSecCANLink fastCanLink; 

extern FOCVars_t FOCVars[1];
extern int16_t hTargetSpeedUserDefined;
extern SpeednTorqCtrl_Handle_t *pSTC[NBR_OF_MOTORS];
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
ADC_HandleTypeDef hadc2;

CORDIC_HandleTypeDef hcordic;

DAC_HandleTypeDef hdac1;

FDCAN_HandleTypeDef hfdcan2;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_ADC2_Init(void);
static void MX_CORDIC_Init(void);
static void MX_DAC1_Init(void);
static void MX_FDCAN2_Init(void);
static void MX_SPI1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_NVIC_Init(void);
/* USER CODE BEGIN PFP */
RegConv_t Motor_ADC,MOSFET_ADC; // These ADC handlers are defined here to make it easy to see what ADCs we are reading.
void FDCAN_TxInit(void);
void SecondaryInverter_CANFilterConfig(uint16_t inverterCANID);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
  
uint8_t nvicReset=0;
uint8_t CircleLimitationState;

State_t start_state;
extern MCI_Handle_t * pMCI[NBR_OF_MOTORS];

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
  
  
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_CORDIC_Init();
  MX_DAC1_Init();
  MX_FDCAN2_Init();
  MX_SPI1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  MX_MotorControl_Init();

  /* Initialize interrupts */
  MX_NVIC_Init();
  /* USER CODE BEGIN 2 */
  
  //this forces active discharge to go off 
  HAL_GPIO_WritePin(PRECHARGE_GPIO_Port,PRECHARGE_Pin,GPIO_PIN_RESET);
  HAL_Delay(200);
  MC_AcknowledgeFaultMotor1();
  HAL_Delay(200);
  
  //set up interrupts for TIM2 encoder err detection
  __HAL_TIM_ENABLE_IT(&htim2, TIM_IT_DIR);
  __HAL_TIM_ENABLE_IT(&htim2, TIM_IT_IERR);
  __HAL_TIM_ENABLE_IT(&htim2, TIM_IT_TERR);
  
  //Start all structs as 0
  memset(&faultReg, 0, sizeof(faultReg));
  memset(&snap, 0, sizeof(snap));
  memset(&tempFSM, 0, sizeof(tempFSM)); // has to be called bfore first initiADC call.
  memset(&fastCanLink,0,sizeof(fastCanLink)); 
  memset(&monitorConfig, 0, sizeof(monitorConfig));
  
  //set the HW FD CAN Filter
  c.thisInverter = SECONDARY_INVERTER;
  if (c.thisInverter == PRIMARY_INVERTER){ 
    c.thisInverterCANID = PRIMARY_TMCM_CAN_ADDRESS;
  }else if (c.thisInverter == SECONDARY_INVERTER){
    c.thisInverterCANID = SECONDARY_TMCM_CAN_ADDRESS;
  }
  
  // set up the filters like this - one Rx FIFO is for PCM msgs, and one FIFO is for primary inverter msgs.
  // the primary inverter msgs have a higher interrupt priority so can interrupt the  pcm msgs.
  // write now there are no inverter msgs, but when we want to do single motor control from this side we will need.
  SecondaryInverter_CANFilterConfig(c.thisInverterCANID); //filter mask, with dst as thisInverterCANID.
  FDCAN_TxInit(); 

  //setup ADC always, because update inverter params needs it    
  tempFSM.motorConvHandle =InitializeADC(&Motor_ADC,ADC1,2,ADC_SAMPLETIME_6CYCLES_5);
  tempFSM.mosfetConvHandle=InitializeADC(&MOSFET_ADC,ADC1,3,ADC_SAMPLETIME_6CYCLES_5);
  
  // Ensure SPI1 CSn idles HIGH before any encoder communication
  HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_SET);
  
  
  //Handle a watch dog timer reset and come to halt if we re moving when we turn on.
  thisInverter.invStateMc.isWarmReset = checkifWarmReset();
  if (thisInverter.invStateMc.isWarmReset){
      HAL_Delay(50); //we dont need to wait for a long time for the voltage to stabilize. Just long enough for the speed reading to stabilize.
  }else{
      HAL_Delay(1000); //wait for some time so that voltage at Encoder is also stabilized.
  }
  
  Sensors_ReadMCSDKFast(&snap);

  if (snap.absRPM > 5) {
      // Pod is moving at boot: keep PWM off, broadcast fault, and execute stop sequence
      FaultReg_Raise(&faultReg,POD_MOVING_ON_STARTUP);
  }else{
     
    /********************* motor id verification from EEPROM ***************************/
    //Load Motor ID,sign for CW and position in POD from Eeprom
    //sign for CW = -1 means, motor shaft rotates counter clockwise when Iq is +ve
    //check if within Range, both readings are same.
    /*  
    POD 2,motor10,signForCW=-1,LEFT_SIDE  /  motor6,signForCW= -1,RIGHT_SIDE
    POD 5,motor9, signForCW= 1,RIGHT_SIDE
    POD 4,motor5,signForCW= 1,RIGHT_SIDE
    POD 3,motor2,signForCW= 1,RIGHT_SIDE / motor8 ,signForCW=1, LEFT_SIDE
    lab motor- motor11,signForCW=1
    */
    
    MotorConfig_Init();
    
    //Uncomment only once when programming a new inverter motor pair 
    //MotorConfig_Write(MOTOR8,1,LEFT_SIDE);  // (motor ID, signforCW,positioninPod,
    
    if (MotorConfig_Read(&eecfg) == EE_OK){  //TODO : use uint8 or 16 bit read/write functions inside motorConfig
      if (CheckEEConfigValues(&eecfg) == EEPROM_VALUES_OK){
        c.motorID = eecfg.motorID;
        c.signForCWRotation = eecfg.signforCW;
        c.positionInPod = eecfg.positionInPod;
      }else{
        FaultReg_Raise(&faultReg,BAD_EEPROM_VALUES);
      }
    }else{
      FaultReg_Raise(&faultReg,EEPROM_READING_ERR);
    }
      
    /********************************************/
    
    if (faultReg.activeMask == NO_FAULTS){ // if no errors use values read to setup inverter
        int16_t response = getMotorIndexFromMotorID(c.motorID);
        if (response != -1){
            c.zeroPos = response;
            c.EncoderZeroPosLoaded = updateEncoderZeroPosition(c.zeroPos);
            c.EncoderABIConfigLoaded = setupMotorEncoder_inABI_Mode(); 
            if (c.EncoderABIConfigLoaded == 0){ // this fault only comes during starting.             
                FaultReg_Raise(&faultReg,ENCODER_INDEX_LOAD_FAIL);
              }
        }else{
          FaultReg_Raise(&faultReg,BAD_MOTOR_INDEX);
        }
     }
    
     CustomErrors mcsdkErrors;
     // startup check if DC voltage is OK.
     if(faultReg.activeMask == NO_FAULTS){
        Sensors_ReadMCSDKFast(&snap);
        mcsdkErrors = CheckMCSDKHealth(&snap);
        if (mcsdkErrors != NO_FAULTS){  // process MCSDK faults
          FaultReg_Raise(&faultReg,mcsdkErrors);
        }
     }
    
    //Wait till State goes to IDLE. Then turn the motor on and off , so that the ABI and SPI sensors synchronize.
    if (faultReg.activeMask == NO_FAULTS){
      start_state = MC_GetSTMStateMotor1();
      if (start_state == IDLE){
        MC_ProgramSpeedRampMotor1(0, 300 );
        MC_StartMotor1();
        HAL_Delay(1000);
        TMCM_SpeedLoop_TurnOff();
        
        Sensors_ReadMCSDKFast(&snap);
        if ((MC_GetCurrentFaultsMotor1() | MC_GetOccurredFaultsMotor1()) != 0U) {
              mcsdkErrors = CheckMCSDKHealth(&snap);
              FaultReg_Raise(&faultReg, mcsdkErrors);
          }
      }else{
        FaultReg_Raise(&faultReg,START_IDLE_NOT_REACHED);
      }
    }
    
    /*Now setup all state variables */
    if (faultReg.activeMask == NO_FAULTS){
      InitializeEncFaults(&encFlts);
      initializeStartSeqParams(&ssq);
      
      zeroAccelerationFFVars(&accel);
      CircleLimitationState = 0;
      
      //TODO set up default state for inverter and controller
      resetTMCM_CAN_ErrorSignal(&tmcmCntrllr);
      resetSegmentEmergencyLimits(&segL);
              
      ccT.PCM_timer_thresh = 6; // move this to a parameter
      
       //SETUP KP KI
       pi.Kp = 14000;
       pi.KpPow2 = 4;
       pi.Ki = 20;
       pi.KiPow2 = 9;
       setCustomPIValues(&pi);
    }    
  
  } //closes else condition of moving while startup
  
   
  if (faultReg.latchedMask == NO_FAULTS) {
      thisInverter.invStateMc.startupOK = 1U;
      // Set initial state -> POD_IDLE / SEC_READY
  } else {
      thisInverter.invStateMc.startupOK = 0U;
      // Set initial state -> POD_STOPPING (if POD_MOVING_ON_STARTUP) else POD_FAULT_LOCKOUT
  }
  
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    faultReg.activeMask = 0;    // Zero active mask for each while loop cycle
    
    Sensors_StepNonBlocking(&snap, &tempFSM);  //step 1 - read MCSDK values,Temperature. TODO: read ABI-SPI in isr mode
     
    monitorHealthVariables(&snap,&monitorConfig,&faultReg); // step 2a - monitor temp and mcsdk.
    monitorSpeedCurrentRelationship_Secondary(&snap,&monitorConfig,&faultReg);// 2b speed and current faults 
                                                                             

    GetFastCANLinkData(&fastCanLink);                                 //3a.read fast CAN msgs.   
    monitorFastCanLink_Secondary(&fastCanLink,&monitorConfig,&faultReg); //3b. check fast CAN faults
    
  
    /*updateInverterParams(&thisInverter); // so u get live data during a startup fault on the error frame.
    updateClosedLoopThresholds(&thisInverter,&ss); 
    if (thisInverter.invStateMc.startupOK){
        // continous health monitoring.All these errors have high priority and can overide CAN and INV_RUNNING errors.
        CustomErrors healthErr = MonitorInverterParamsContinuously(&thisInverter);  //temperature,abi-spi,mcsdk errors.
        if (healthErr != NO_FAULTS){
          TMCM_Controller_LatchInverterFault(&tmcmCntrllr,&thisInverter,INV_HEALTH_ERR); 
        }
        else if (thisInverter.state==INV_PCM_SPEED_LOOP){
          MonitorClosedLoopRunning(&thisInverter); // closed loop, stall, encoder dir,index,dir errs
          if (thisInverter.invErrs.errorReason != NO_FAULTS){
             TMCM_Controller_LatchInverterFault(&tmcmCntrllr,&thisInverter,INV_RUNNING_ERR);
           }
        }
    }
    
    if (tmcmCntrllr.sendPCMTelemetry){
        //KEEP SENDING DATA
        tmcmCntrllr.sendPCMTelemetry = 0;
        FDCAN_CC_TMCM_sendRunTimeData(&tmcmCntrllr,&thisInverter);
        FDCAN_CC_TMCM_sendStatusData(&tmcmCntrllr,&thisInverter);
        if (tmcmCntrllr.errs.canSendData.errReason != NO_FAULTS){ // need to reset this where?
          FDCAN_TMCM_StopFrame(&tmcmCntrllr);
        }
    }
  
    //----------------------------------------------
    

    if(nvicReset){
       HAL_NVIC_SystemReset();
    }*/

   //  HAL_GPIO_WritePin(FAULT_1_GPIO_Port,FAULT_1_Pin,GPIO_PIN_SET);
   //  HAL_GPIO_WritePin(FAULT_2_GPIO_Port,FAULT_2_Pin,GPIO_PIN_SET);
   
    
  }// closes while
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Configure the main internal regulator output voltage 
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);
  /** Initializes the CPU, AHB and APB busses clocks 
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV8;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV8;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
  /** Initializes the CPU, AHB and APB busses clocks 
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_8) != HAL_OK)
  {
    Error_Handler();
  }
  /** Initializes the peripherals clocks 
  */
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART1|RCC_PERIPHCLK_ADC12
                              |RCC_PERIPHCLK_FDCAN;
  PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK2;
  PeriphClkInit.FdcanClockSelection = RCC_FDCANCLKSOURCE_PLL;
  PeriphClkInit.Adc12ClockSelection = RCC_ADC12CLKSOURCE_PLL;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief NVIC Configuration.
  * @retval None
  */
static void MX_NVIC_Init(void)
{
  /* TIM1_BRK_TIM15_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(TIM1_BRK_TIM15_IRQn, 4, 0);
  HAL_NVIC_EnableIRQ(TIM1_BRK_TIM15_IRQn);
  /* TIM1_UP_TIM16_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(TIM1_UP_TIM16_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(TIM1_UP_TIM16_IRQn);
  /* ADC1_2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(ADC1_2_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(ADC1_2_IRQn);
  /* TIM2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(TIM2_IRQn, 3, 0);
  HAL_NVIC_EnableIRQ(TIM2_IRQn);
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */
  
  
  /* USER CODE END ADC1_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};
  ADC_InjectionConfTypeDef sConfigInjected = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */
  
  
  /* USER CODE END ADC1_Init 1 */
  /** Common config 
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_LEFT;
  hadc1.Init.GainCompensation = 0;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 3;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure the ADC multi-mode 
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure Injected Channel 
  */
  sConfigInjected.InjectedChannel = ADC_CHANNEL_7;
  sConfigInjected.InjectedRank = ADC_INJECTED_RANK_1;
  sConfigInjected.InjectedSamplingTime = ADC_SAMPLETIME_6CYCLES_5;
  sConfigInjected.InjectedSingleDiff = ADC_SINGLE_ENDED;
  sConfigInjected.InjectedOffsetNumber = ADC_OFFSET_NONE;
  sConfigInjected.InjectedOffset = 0;
  sConfigInjected.InjectedNbrOfConversion = 1;
  sConfigInjected.InjectedDiscontinuousConvMode = DISABLE;
  sConfigInjected.AutoInjectedConv = DISABLE;
  sConfigInjected.QueueInjectedContext = DISABLE;
  sConfigInjected.ExternalTrigInjecConv = ADC_EXTERNALTRIGINJEC_T1_TRGO;
  sConfigInjected.ExternalTrigInjecConvEdge = ADC_EXTERNALTRIGINJECCONV_EDGE_RISING;
  sConfigInjected.InjecOversamplingMode = DISABLE;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc1, &sConfigInjected) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure Regular Channel 
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_47CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure Regular Channel 
  */
  sConfig.Channel = ADC_CHANNEL_2;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  sConfig.SamplingTime = ADC_SAMPLETIME_2CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure Regular Channel 
  */
  sConfig.Channel = ADC_CHANNEL_3;
  sConfig.Rank = ADC_REGULAR_RANK_3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */
  
  
  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief ADC2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC2_Init(void)
{

  /* USER CODE BEGIN ADC2_Init 0 */
  
  
  /* USER CODE END ADC2_Init 0 */

  ADC_InjectionConfTypeDef sConfigInjected = {0};

  /* USER CODE BEGIN ADC2_Init 1 */
  
  
  /* USER CODE END ADC2_Init 1 */
  /** Common config 
  */
  hadc2.Instance = ADC2;
  hadc2.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV4;
  hadc2.Init.Resolution = ADC_RESOLUTION_12B;
  hadc2.Init.DataAlign = ADC_DATAALIGN_LEFT;
  hadc2.Init.GainCompensation = 0;
  hadc2.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc2.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc2.Init.LowPowerAutoWait = DISABLE;
  hadc2.Init.ContinuousConvMode = DISABLE;
  hadc2.Init.NbrOfConversion = 1;
  hadc2.Init.DiscontinuousConvMode = DISABLE;
  hadc2.Init.DMAContinuousRequests = DISABLE;
  hadc2.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc2.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc2) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure Injected Channel 
  */
  sConfigInjected.InjectedChannel = ADC_CHANNEL_8;
  sConfigInjected.InjectedRank = ADC_INJECTED_RANK_1;
  sConfigInjected.InjectedSamplingTime = ADC_SAMPLETIME_6CYCLES_5;
  sConfigInjected.InjectedSingleDiff = ADC_SINGLE_ENDED;
  sConfigInjected.InjectedOffsetNumber = ADC_OFFSET_NONE;
  sConfigInjected.InjectedOffset = 0;
  sConfigInjected.InjectedNbrOfConversion = 1;
  sConfigInjected.InjectedDiscontinuousConvMode = DISABLE;
  sConfigInjected.AutoInjectedConv = DISABLE;
  sConfigInjected.QueueInjectedContext = DISABLE;
  sConfigInjected.ExternalTrigInjecConv = ADC_EXTERNALTRIGINJEC_T1_TRGO;
  sConfigInjected.ExternalTrigInjecConvEdge = ADC_EXTERNALTRIGINJECCONV_EDGE_RISING;
  sConfigInjected.InjecOversamplingMode = DISABLE;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc2, &sConfigInjected) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC2_Init 2 */
  
  
  /* USER CODE END ADC2_Init 2 */

}

/**
  * @brief CORDIC Initialization Function
  * @param None
  * @retval None
  */
static void MX_CORDIC_Init(void)
{

  /* USER CODE BEGIN CORDIC_Init 0 */
  
  
  /* USER CODE END CORDIC_Init 0 */

  /* USER CODE BEGIN CORDIC_Init 1 */
  
  
  /* USER CODE END CORDIC_Init 1 */
  hcordic.Instance = CORDIC;
  if (HAL_CORDIC_Init(&hcordic) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CORDIC_Init 2 */
  
  
  /* USER CODE END CORDIC_Init 2 */

}

/**
  * @brief DAC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_DAC1_Init(void)
{

  /* USER CODE BEGIN DAC1_Init 0 */
  
  
  /* USER CODE END DAC1_Init 0 */

  DAC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN DAC1_Init 1 */
  
  
  /* USER CODE END DAC1_Init 1 */
  /** DAC Initialization 
  */
  hdac1.Instance = DAC1;
  if (HAL_DAC_Init(&hdac1) != HAL_OK)
  {
    Error_Handler();
  }
  /** DAC channel OUT1 config 
  */
  sConfig.DAC_HighFrequency = DAC_HIGH_FREQUENCY_INTERFACE_MODE_AUTOMATIC;
  sConfig.DAC_DMADoubleDataMode = DISABLE;
  sConfig.DAC_SignedFormat = DISABLE;
  sConfig.DAC_SampleAndHold = DAC_SAMPLEANDHOLD_DISABLE;
  sConfig.DAC_Trigger = DAC_TRIGGER_SOFTWARE;
  sConfig.DAC_Trigger2 = DAC_TRIGGER_NONE;
  sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_DISABLE;
  sConfig.DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_DISABLE;
  sConfig.DAC_UserTrimming = DAC_TRIMMING_FACTORY;
  if (HAL_DAC_ConfigChannel(&hdac1, &sConfig, DAC_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /** DAC channel OUT2 config 
  */
  sConfig.DAC_Trigger = DAC_TRIGGER_NONE;
  sConfig.DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_DISABLE;
  if (HAL_DAC_ConfigChannel(&hdac1, &sConfig, DAC_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DAC1_Init 2 */
  
  
  /* USER CODE END DAC1_Init 2 */

}

/**
  * @brief FDCAN2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_FDCAN2_Init(void)
{

  /* USER CODE BEGIN FDCAN2_Init 0 */
  
  
  /* USER CODE END FDCAN2_Init 0 */

  /* USER CODE BEGIN FDCAN2_Init 1 */
  
  
  /* USER CODE END FDCAN2_Init 1 */
  hfdcan2.Instance = FDCAN2;
  hfdcan2.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  hfdcan2.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan2.Init.AutoRetransmission = ENABLE;
  hfdcan2.Init.TransmitPause = ENABLE;
  hfdcan2.Init.ProtocolException = DISABLE;
  hfdcan2.Init.NominalPrescaler = 17;
  hfdcan2.Init.NominalSyncJumpWidth = 1;
  hfdcan2.Init.NominalTimeSeg1 = 2;
  hfdcan2.Init.NominalTimeSeg2 = 2;
  hfdcan2.Init.DataPrescaler = 1;
  hfdcan2.Init.DataSyncJumpWidth = 1;
  hfdcan2.Init.DataTimeSeg1 = 1;
  hfdcan2.Init.DataTimeSeg2 = 1;
  hfdcan2.Init.StdFiltersNbr = 0;
  hfdcan2.Init.ExtFiltersNbr = 2;
  hfdcan2.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  if (HAL_FDCAN_Init(&hfdcan2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FDCAN2_Init 2 */
  
  
  /* USER CODE END FDCAN2_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */
  
  
  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */
  
  
  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */
  
  
  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */
  
  
  /* USER CODE END TIM1_Init 0 */

  TIM_SlaveConfigTypeDef sSlaveConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIMEx_BreakInputConfigTypeDef sBreakInputConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */
  
  
  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = ((TIM_CLOCK_DIVIDER) - 1);
  htim1.Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED1;
  htim1.Init.Period = ((PWM_PERIOD_CYCLES) / 2);
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV2;
  htim1.Init.RepetitionCounter = (REP_COUNTER);
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sSlaveConfig.SlaveMode = TIM_SLAVEMODE_TRIGGER;
  sSlaveConfig.InputTrigger = TIM_TS_ITR1;
  if (HAL_TIM_SlaveConfigSynchro(&htim1, &sSlaveConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_OC4REF;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakInputConfig.Source = TIM_BREAKINPUTSOURCE_BKIN;
  sBreakInputConfig.Enable = TIM_BREAKINPUTSOURCE_ENABLE;
  sBreakInputConfig.Polarity = TIM_BREAKINPUTSOURCE_POLARITY_LOW;
  if (HAL_TIMEx_ConfigBreakInput(&htim1, TIM_BREAKINPUT_BRK2, &sBreakInputConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.Pulse = 0;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.Pulse = 0;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM2;
  sConfigOC.Pulse = 0;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_ENABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_ENABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_1;
  sBreakDeadTimeConfig.DeadTime = ((DEAD_TIME_COUNTS) / 2);
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_LOW;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.BreakAFMode = TIM_BREAK_AFMODE_INPUT;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_ENABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
  sBreakDeadTimeConfig.Break2AFMode = TIM_BREAK_AFMODE_INPUT;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */
  
  
  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */
  
  
  /* USER CODE END TIM2_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */
  
  
  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = M1_PULSE_NBR;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = M1_ENC_IC_FILTER;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = M1_ENC_IC_FILTER;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */
  
  
  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */
  
  
  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */
  
  
  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */
  
  
  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(PRECHARGE_GPIO_Port, PRECHARGE_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, ACTIVE_DISCHARGE_Pin|FAULT_LED_Pin|GREEN_LED1_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(CONTACTOR_COIL_GPIO_Port, CONTACTOR_COIL_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, FAULT_1_Pin|FAULT_2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GREEN_LED2_GPIO_Port, GREEN_LED2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : PRECHARGE_Pin */
  GPIO_InitStruct.Pin = PRECHARGE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(PRECHARGE_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : ACTIVE_DISCHARGE_Pin FAULT_LED_Pin GREEN_LED1_Pin */
  GPIO_InitStruct.Pin = ACTIVE_DISCHARGE_Pin|FAULT_LED_Pin|GREEN_LED1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : CONTACTOR_AUX_Pin */
  GPIO_InitStruct.Pin = CONTACTOR_AUX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(CONTACTOR_AUX_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : CONTACTOR_COIL_Pin FAULT_1_Pin FAULT_2_Pin */
  GPIO_InitStruct.Pin = CONTACTOR_COIL_Pin|FAULT_1_Pin|FAULT_2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pin : GREEN_LED2_Pin */
  GPIO_InitStruct.Pin = GREEN_LED2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GREEN_LED2_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : SPI1_CS_Pin */
  GPIO_InitStruct.Pin = SPI1_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(SPI1_CS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : Start_Stop_Pin */
  GPIO_InitStruct.Pin = Start_Stop_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(Start_Stop_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : INDEX_Pin */
  GPIO_InitStruct.Pin = INDEX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(INDEX_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 4, 1);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

}

/* USER CODE BEGIN 4 */

// Modified function that replaces the weak function in MCSDK. Used to set the correct direction for the torque
// when the motor is wound opposite
void FOC_CalcCurrRef(uint8_t bMotor)
{
  if(FOCVars[bMotor].bDriveInput == INTERNAL)
  { int32_t totalIq_MotorSpace;
  
  
    if ((accel.ffActive==1) && (accel.ff_newValue==1)){ // only modify the integral term when there is a new CAN value. Can msgs come at 100ms, this loop runs at 1 ms
      // Subtract accelFF from the integrator right as we turn it on
      int32_t current_integral = PIDSpeedHandle_M1.wIntegralTerm;
      int32_t offset = PID_GetKIDivisor(&PIDSpeedHandle_M1) * accel.delta_accelFF_PK_s16;
      PID_SetIntegralTerm(&PIDSpeedHandle_M1, current_integral - offset);
      accel.ff_newValue = 0;
    }
  
    int16_t hTeref = STC_CalcTorqueReference(pSTC[bMotor]);
   
    /* now convert compensation torque to what we want and apply it*/
    totalIq_MotorSpace = hTeref;    
    accel.rawIQ = hTeref;
               
    if (accel.ffActive){
      totalIq_MotorSpace += (int32_t)accel.accelFF_PK_s16;
    }
    accel.IQwFF = totalIq_MotorSpace;

    if (totalIq_MotorSpace > IQMAX) {
      totalIq_MotorSpace = IQMAX;
    } else if (totalIq_MotorSpace < -IQMAX) {
      totalIq_MotorSpace = -IQMAX;
    }
    
    FOCVars[bMotor].hTeref = totalIq_MotorSpace;
    
    // 2. Convert to Electrical Iq, flipping the sign if reverse wound
    if (c.signForCWRotation == -1) {
        FOCVars[bMotor].Iqdref.q = -(FOCVars[bMotor].hTeref);
    } else {
        FOCVars[bMotor].Iqdref.q = FOCVars[bMotor].hTeref;
    }
  }
}


uint16_t _100ms_counter;

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
  // This callback is automatically called by the HAL on the Intrupt Event when timer overflows
  if(htim->Instance == TIM17) /** 100ms timer **/
  {    
    
    if (tmcmCntrllr.overallControllerState == TMCM_RUNNING_SINGLE){ // after start seq is set
        if(ccT.timerOnBool){ //continous control timer. if we dont get a reading for OVF thresh, turn off.
          ccT.PCM_timer ++;
          if (ccT.PCM_timer > ccT.PCM_timer_thresh){
            tmcmCntrllr.overallControllerState = TMCM_ERROR;
            setControllerErr(&tmcmCntrllr,PCM_CANTIMER_OVF,0);
            update_ControllerErr_TypeAndLocation(&tmcmCntrllr,PRIMARY_CONTROLLER,CNTRLLR_CAN_ERR);
            ccT.timerOnBool = 0;
          }
        }
    }
    
    _100ms_counter++;
    if (ssq.PCM_startCommand){ssq.globalStartSeqTimer+=100;}
    
    abispi.triggerChk = 1;
    tmcmCntrllr.sendPCMTelemetry = 1;
    
    if (tmcmCntrllr.trajectory.trajectoryRunning ==1){
        tmcmCntrllr.trajectory.travelledDist += (thisInverter.invParams.currentAbsRpm/1800.0f) * 0.6908f; //rpm /((60 * 10) * GR) * pi*D, D= 0.2m - old wheel(0.2m) final wheel (0.22)
    }
    
    
  }
  
}

void FDCAN_TxInit(void){
  if(HAL_FDCAN_Start(&hfdcan2)!= HAL_OK){
    Error_Handler();
  }
}

void SecondaryInverter_CANFilterConfig(uint16_t inverterCANID)
{
  //[28:24] priority | [23:16] functionId | [15:8] dst_address | [7:0] src_address
  
    /* Must be called BEFORE HAL_FDCAN_Start() while state is HAL_FDCAN_STATE_READY */
  if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan2,
                                   FDCAN_REJECT,
                                   FDCAN_REJECT,
                                   FDCAN_REJECT_REMOTE,
                                   FDCAN_REJECT_REMOTE) != HAL_OK)
  {
    Error_Handler();
  }

  // 1. primary inverter msgs - go to rxFilter 0 interrupt
  FDCAN_FilterTypeDef primaryInverterFilter = {0};
  primaryInverterFilter.IdType       = FDCAN_EXTENDED_ID;
  primaryInverterFilter.FilterIndex  = 0;
  primaryInverterFilter.FilterType   = FDCAN_FILTER_MASK;
  primaryInverterFilter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  primaryInverterFilter.FilterID1    = 0x05000000U  | (((uint32_t)inverterCANID & 0xFFU) << 8) ; 
  primaryInverterFilter.FilterID2    = 0x1F00FF00U;
  if (HAL_FDCAN_ConfigFilter(&hfdcan2, &primaryInverterFilter) != HAL_OK){
    /* Filter configuration Error */
    Error_Handler();
  }

  
  //2. Set up PCM msgs only - go to rx filter 1 interrupt
  FDCAN_FilterTypeDef pcmFilter = {0};
  pcmFilter.IdType = FDCAN_EXTENDED_ID;
  pcmFilter.FilterIndex = 1;
  pcmFilter.FilterType = FDCAN_FILTER_MASK; 
  pcmFilter.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
  pcmFilter.FilterID1 = 0x07000000 | (((uint32_t)inverterCANID & 0xFFU) << 8); 
  pcmFilter.FilterID2 = 0x1F00FF00U; /* Match 0x07 at beginning and dst_address [15:8] only */
  if (HAL_FDCAN_ConfigFilter(&hfdcan2, &pcmFilter) != HAL_OK){
    /* Filter configuration Error */
    Error_Handler();
  }
  //make FDCAN rxFIFO0 overwrite
  HAL_FDCAN_ConfigRxFifoOverwrite(&hfdcan2, FDCAN_RX_FIFO0, FDCAN_RX_FIFO_OVERWRITE);
  
  // Route RX_FIFO0 to IT0 (higher priority) and RX_FIFO1 to IT1 (lower priority)
  HAL_FDCAN_ConfigInterruptLines(&hfdcan2, FDCAN_IT_GROUP_RX_FIFO0, FDCAN_INTERRUPT_LINE0);
  HAL_FDCAN_ConfigInterruptLines(&hfdcan2, FDCAN_IT_GROUP_RX_FIFO1, FDCAN_INTERRUPT_LINE1);
  

  /* Arm RX FIFO 0 interrupt before joining the bus */
  HAL_FDCAN_ActivateNotification(&hfdcan2,
                               FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST,
                               0U);
  HAL_FDCAN_ActivateNotification(&hfdcan2,
                               FDCAN_IT_RX_FIFO1_NEW_MESSAGE | FDCAN_IT_RX_FIFO1_MESSAGE_LOST,
                               0U);
  // set interrupt priorities
  //CAN PCM msgs has lower priority than encoder, but inverter msgs have higher than encoder, and less tha FOC and ADC
  HAL_NVIC_SetPriority(FDCAN2_IT0_IRQn, 2, 0); // Primary inverter
  HAL_NVIC_SetPriority(FDCAN2_IT1_IRQn, 3, 1); // PCM
  
  //enable the interrupts.
  HAL_NVIC_EnableIRQ(FDCAN2_IT0_IRQn);
  HAL_NVIC_EnableIRQ(FDCAN2_IT1_IRQn);
  
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  
  
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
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
  tex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
