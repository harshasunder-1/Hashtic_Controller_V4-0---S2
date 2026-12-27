#include "SensorSnapshot.h"


extern FOCVars_t FOCVars[1];

/** Thermistor and Celcius Look Up Tables **/
int THERMISTOR_LUT_MOTOR[150]={48716,47863,47253,46635,46009,45376,44736,44090,43439,42783,42122,41458,40791,40121,39450,38777,\
  38104,37431,36759,36087,35418,34750,34086,33425,32768,32115,31467,30825,30188,29558,28933,28316,27706,27104,26509,25922,25344,\
    24774,24213,23660,23117,22583,22058,21543,21036,20540,20052,19575,19106,18648,18199,17759,17328,16907,16495,16092,15699,15314,\
      14938,14571,14213,13863,13521,13188,12863,12545,12236,11934,11640,11353,11073,10801,10535,10276,10024,9778,9539,9306,9079,8858,\
        8642,8433,8228,8030,7836,7647,7464,7285,7111,6941,6776,6616,6459,6307,6159,6015,5874,5737,5604,5474,5348,5225,5105,4988,4875,4764,\
          4656,4551,4449,4350,4253,4158,4066,3976,3889,3804,3721,3640,3561,3484,3410,3337,3265,3196,3128,3063,2998,2936,2874,2815,2757,2700,\
            2645,2591,2538,2486,2436,2387,2340,2293,2248,2203,2160,2117,2076,2036,1996,1958,1920,1883};

int THERMISTOR_LUT_MOSFET[150]={53022,52352,51870,51377,50876,50367,49848,49322,48787,48245,47696,47140,46578,46009,45435,44856,44272,43683,43091,42495,\
  41896,41295,40691,40086,39480,38872,38265,37658,37051,36446,35841,35239,34639,34042,33448,32857,32270,31686,31108,\
    30534,29965,29401,28843,28291,27745,27205,26671,26144,25624,25111,24605,24106,23614,23130,22653,22184,21723,21269,\
      20822,20384,19953,19529,19114,18706,18306,17913,17528,17151,16780,16418,16062,15714,15373,15039,14712,14392,14079,\
        13773,13473,13180,12893,12612,12338,12070,11807,11551,11300,11055,10816,10582,10354,10130,9912,9699,9491,\
          9288,9089,8895,8705,8520,8340,8163,7991,7822,7658,7497,7340,7187,7038,6892,6749,6610,6474,6341,6211,6084,5961,\
            5840,5722,5606,5494,5384,5276,5171,5069,4969,4871,4775,4682,4590,4501,4414,4329,4246,4164,4085,4007,3931,3857,\
              3784,3713,3644,3576,3510,3445,3382,3319,3259,3200,3141};

int CELCIUS_LUT[150] = {0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30, \
  31,32,33,34,35,36,37,38,39,40,41,42,43,44,45,46,47,48,49,50,51,52,53,54,\
    55,56,57,58,59,60,61,62,63,64,65,66,67,68,69,70,71,72,73,74,75,76,77,78,79,80,81,82,83,84,\
      85,86,87,88,89,90,91,92,93,94,95,96,97,98,99,100,101,102,103,104,105,106,107,108,109,110,111,\
        112,113,114,115,116,117,118,119,120,121,122,123,124,125,126,127,128,129,130,131,132,133,134, \
          135,136,137,138,139,140,141,142,143,144,145,146,147,148,149};

int getCelciusValue(int RawADCValue,int ofWhat){
  if (RawADCValue > 60000){ 
    return -1;  // if pulled up 
  }
  
  if (ofWhat == MOTOR_TEMP){
    for(int i = 0; i < 150; i++){   
      if(RawADCValue > THERMISTOR_LUT_MOTOR[i]){
        return CELCIUS_LUT[i];
      }
    }
  }
  else if (ofWhat == MOSFET_TEMP){
    for(int i = 0; i < 150; i++){   
      if(RawADCValue > THERMISTOR_LUT_MOSFET[i]){
        return CELCIUS_LUT[i];
      }
    }
  }
  else{
    return -1;  // gets reached if temp > 149 , or is shorted to ground 
  }
  
  return -1; //never reached
}

uint8_t InitializeADC( RegConv_t *adcHandler,ADC_TypeDef *adc,uint8_t channelNo,uint32_t sampleTime){
  adcHandler->regADC = adc;
  adcHandler->channel = channelNo;
  adcHandler->samplingTime = sampleTime;
  uint8_t out =  RCM_RegisterRegConv(adcHandler);
  return out;
}



void Sensors_ReadMCSDKFast(SensorSnapshot_t *snap) {
    // MC_GetMecSpeedAverageMotor1() returns 0.1 Hz mechanical units -> * 6 = RPM
    int16_t mecSpeed_01Hz = MC_GetMecSpeedAverageMotor1();
    snap->signedRPM       = (int16_t)(mecSpeed_01Hz * 6);
    snap->absRPM          = (snap->signedRPM < 0) ? (uint16_t)(-snap->signedRPM)
                                                  : (uint16_t)(snap->signedRPM);

    snap->iqRef               = FOCVars[M1].Iqdref.q;
    snap->busVoltage_V        = VBS_GetAvBusVoltage_V(&RealBusVoltageSensorParamsM1._Super);
    snap->mcsdkState          = (uint8_t)MC_GetSTMStateMotor1();
    snap->mcsdkCurrentFaults  = MC_GetCurrentFaultsMotor1();
    snap->mcsdkOccurredFaults = MC_GetOccurredFaultsMotor1();
}


static void Sensors_StepTempADC(SensorSnapshot_t *snap, TempFsm_t *fsm) {
    uint32_t now = HAL_GetTick();

    switch (fsm->state) {
        case TEMP_FSM_START_MOTOR:
            if (RCM_GetUserConvState() == RCM_USERCONV_IDLE) {  // start a conversion
                RCM_RequestUserConv(fsm->motorConvHandle);
                fsm->convStartTickMs = now;
                fsm->state = TEMP_FSM_WAIT_MOTOR;
            }else if (RCM_GetUserConvState() == RCM_USERCONV_EOC){ // if we re not in idle, but in EOC
              RCM_GetUserConv();  //only drain
            }
            break;

        case TEMP_FSM_WAIT_MOTOR:
            if (RCM_GetUserConvState() == RCM_USERCONV_EOC) {  // check if its done, and get value if it is.  then go to mosfet
                fsm->rawMotorADC = RCM_GetUserConv();
                fsm->state = TEMP_FSM_START_MOSFET;
            } else if ((now - fsm->convStartTickMs) > TEMP_CONV_TIMEOUT_MS) { // if its not done , timeout in 5ms and start again
                snap->motorTempSensorInvalid = 1;
                fsm->state = TEMP_FSM_START_MOSFET;
            }
            break;

        case TEMP_FSM_START_MOSFET:
            if (RCM_GetUserConvState() == RCM_USERCONV_IDLE) {  // start mosfet reading
                RCM_RequestUserConv(fsm->mosfetConvHandle);
                fsm->convStartTickMs = now;
                fsm->state = TEMP_FSM_WAIT_MOSFET;
            }else if (RCM_GetUserConvState() == RCM_USERCONV_EOC){
              RCM_GetUserConv();
            }
            break;

        case TEMP_FSM_WAIT_MOSFET:
            if (RCM_GetUserConvState() == RCM_USERCONV_EOC) {  // if done, get reading, process both.
                fsm->rawMosfetADC = RCM_GetUserConv();
                fsm->state = TEMP_PROCESS_BOTH;
            } else if ((now - fsm->convStartTickMs) > TEMP_CONV_TIMEOUT_MS) {  // if timeout of mosfet reading, throw away both readings.
                snap->mosfetTempSensorInvalid = 1;
                fsm->state = TEMP_PROCESS_BOTH;
            }
            break;
        
        case TEMP_PROCESS_BOTH:
             
          if (!snap->motorTempSensorInvalid){
              // Signed check prevents -1 from wrapping to 65535 in unsigned math
              int16_t mTemp  = getCelciusValue(fsm->rawMotorADC, MOTOR_TEMP); 
              if (mTemp < 0){
                snap->motorTempSensorInvalid = 1;
                snap->motorTempC        = 150U;
              }else{
                fsm->prevMotorTempC  = (mTemp * TEMP_LPF_ALPHA) +
                                           (fsm->prevMotorTempC * (1.0f - TEMP_LPF_ALPHA));
                snap->motorTempC        = (uint8_t)fsm->prevMotorTempC;
                snap->motorTempSensorInvalid = 0;
              }
          }
          
          if (!snap->mosfetTempSensorInvalid){
              // Signed check prevents -1 from wrapping to 65535 in unsigned math
              int16_t fTemp  = getCelciusValue(fsm->rawMosfetADC, MOSFET_TEMP); 
              if (fTemp < 0){
                snap->mosfetTempSensorInvalid = 1;
                snap->mosfetTempC        = 150U;
              }else{
                fsm->prevMosfetTempC  = (fTemp * TEMP_LPF_ALPHA) +
                                           (fsm->prevMosfetTempC * (1.0f - TEMP_LPF_ALPHA));
                snap->mosfetTempC        = (uint8_t)fsm->prevMosfetTempC;
                snap->mosfetTempSensorInvalid = 0;
              }
          }
          
          snap->newTempSample = 1;
          fsm->state = TEMP_FSM_START_MOTOR;
          break;
    }
}



void Sensors_StepNonBlocking(SensorSnapshot_t *snap, TempFsm_t *tempFsm){ //, EncSpiFsm_t *spiFsm) {
    // Clear single-pass "fresh sample" pulses from the previous while(1) iteration
    snap->newTempSample   = 0;
    snap->newEncSpiSample = 0;

    // 1. Instantaneous MCSDK state, speed, current, and bus voltage
    Sensors_ReadMCSDKFast(snap);

    // 2. Non-blocking dual-channel thermistor ADC state machine (replaces HAL_Delay(1) x 2)
    Sensors_StepTempADC(snap, tempFsm);

    // 3. Non-blocking AS5047P SPI angle + synchronized TIM2 ABI capture
   // Sensors_StepEncoderSPI(snap, spiFsm);
}




/*
typedef enum {
    ENC_SPI_IDLE = 0,
    ENC_SPI_WAIT_ANGLE,
    ENC_SPI_WAIT_ERRFL
} EncSpiState_t;

typedef struct {
    EncSpiState_t    state;
    volatile uint8_t xferDone;
    volatile uint8_t xferError;
    uint16_t         txWord;
    uint16_t         rxWord;
    uint32_t         capturedAbiCnt;
    uint32_t         xferStartMs;
    uint32_t         lastPollMs;
} EncSpiFsm_t;

#define AS5047_CMD_READ_ANGLECOM  0xFFFFU  // Parity=1, R=1, Addr=0x3FFF
#define AS5047_CMD_READ_ERRFL     0x4001U  // Parity=0, R=1, Addr=0x0001
#define ENC_SPI_PERIOD_MS         5U       // Run ABI-vs-SPI check at 200 Hz
#define ENC_SPI_TIMEOUT_MS        3U

static void Sensors_StepEncoderSPI(SensorSnapshot_t *snap, EncSpiFsm_t *fsm) {
    uint32_t now = HAL_GetTick();

    switch (fsm->state) {
        case ENC_SPI_IDLE:
            if ((now - fsm->lastPollMs) < ENC_SPI_PERIOD_MS) {
                break;
            }
            fsm->lastPollMs  = now;
            fsm->xferDone    = 0;
            fsm->xferError   = 0;
            fsm->txWord      = AS5047_CMD_READ_ANGLECOM;
            fsm->xferStartMs = now;

            // Assert CSn and capture TIM2->CNT in the same critical window
            // so SPI latched angle and ABI counter correspond to the exact same shaft angle
            __disable_irq();
            HAL_GPIO_WritePin(ENC_CS_GPIO_Port, ENC_CS_Pin, GPIO_PIN_RESET);
            fsm->capturedAbiCnt = htim2.Instance->CNT;
            __enable_irq();

            if (HAL_SPI_TransmitReceive_IT(&hspi1, (uint8_t *)&fsm->txWord,
                                           (uint8_t *)&fsm->rxWord, 1U) == HAL_OK) {
                fsm->state = ENC_SPI_WAIT_ANGLE;
            } else {
                HAL_GPIO_WritePin(ENC_CS_GPIO_Port, ENC_CS_Pin, GPIO_PIN_SET);
                snap->encSpiHwTimeout = 1;
            }
            break;

        case ENC_SPI_WAIT_ANGLE:
            if (fsm->xferDone) {
                HAL_GPIO_WritePin(ENC_CS_GPIO_Port, ENC_CS_Pin, GPIO_PIN_SET);

                if (fsm->xferError || !AS5047_CheckEvenParity(fsm->rxWord)) {
                    snap->encSpiHwTimeout = 1;
                    fsm->state = ENC_SPI_IDLE;
                } else if (fsm->rxWord & 0x4000U) {
                    // AS5047P Error Flag (EF, bit 14) is set -> queue non-blocking ERRFL read
                    fsm->xferDone    = 0;
                    fsm->txWord      = AS5047_CMD_READ_ERRFL;
                    fsm->xferStartMs = now;
                    HAL_GPIO_WritePin(ENC_CS_GPIO_Port, ENC_CS_Pin, GPIO_PIN_RESET);
                    HAL_SPI_TransmitReceive_IT(&hspi1, (uint8_t *)&fsm->txWord,
                                               (uint8_t *)&fsm->rxWord, 1U);
                    fsm->state = ENC_SPI_WAIT_ERRFL;
                } else {
                    // Valid 14-bit angle + synchronized ABI count ready for Stage 2
                    snap->encSpiAngleRaw  = fsm->rxWord & 0x3FFFU;
                    snap->encAbiCntAtSpi  = fsm->capturedAbiCnt;
                    snap->encSpiDiagFlags = 0;
                    snap->encSpiHwTimeout = 0;
                    snap->newEncSpiSample = 1;
                    fsm->state = ENC_SPI_IDLE;
                }
            } else if ((now - fsm->xferStartMs) > ENC_SPI_TIMEOUT_MS) {
                HAL_SPI_Abort_IT(&hspi1);
                HAL_GPIO_WritePin(ENC_CS_GPIO_Port, ENC_CS_Pin, GPIO_PIN_SET);
                snap->encSpiHwTimeout = 1;
                fsm->state = ENC_SPI_IDLE;
            }
            break;

        case ENC_SPI_WAIT_ERRFL:
            if (fsm->xferDone || ((now - fsm->xferStartMs) > ENC_SPI_TIMEOUT_MS)) {
                HAL_GPIO_WritePin(ENC_CS_GPIO_Port, ENC_CS_Pin, GPIO_PIN_SET);
                snap->encSpiDiagFlags = fsm->xferDone ? (fsm->rxWord & 0x0007U) : 0xFFFFU;
                snap->encSpiHwTimeout = 1;
                fsm->state = ENC_SPI_IDLE;
            }
            break;
    }
}

// SPI completion callback sets a flag only (keeps ISR ~1 us)
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi) {
    if (hspi->Instance == SPI1) {
        encSpiFsm.xferDone = 1;
    }
}

*/