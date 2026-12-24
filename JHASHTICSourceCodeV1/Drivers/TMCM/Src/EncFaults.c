#include "EncFaults.h"
#include "EncoderFns.h"
#include "math.h"

extern TIM_HandleTypeDef htim2;

void InitializeEncFaults(EncFaults *e){
  e->directionErrorThreshCount = 5;
  e->directionErrorRPMThresh_firstOn = 30;
  e->directionErrorRPMThresh_belowOff = 10;
  e->encoderCheckingOn=0; 
}

void ResetEncFaults(EncFaults *e){
    e->directionErrorCount=0;
    e->directionErrFlag=0;
    e->transitionErrFlag=0;
    e->indexErrFlag=0;
    e->EncoderErrFlag = 0;
}

void DisableEncoderFltChking(EncFaults *e){
  e->encoderCheckingOn = 0;
  e->encoderChkBool= 0;
}


void EnableEncoderFltChking(EncFaults *e){
  e->encoderCheckingOn = 0;
  e->encoderChkBool= 1;
}
void startEncoderChecking(EncFaults *e,uint16_t absRPM){
  if ( e->encoderChkBool){
    if (e->encoderCheckingOn==0){
      if (absRPM > e->directionErrorRPMThresh_firstOn){
         e->encoderCheckingOn=1;
         ResetEncFaults(e);
      }
    }
  }
}

void stopEncoderChecking(EncFaults *e,uint16_t absRPM){
    if(e->encoderCheckingOn==1){
      if (absRPM < e->directionErrorRPMThresh_belowOff){
         e->encoderCheckingOn=0;
         e->encoderChkBool = 0;
      }
    }
}


uint8_t ENC_CompareSPI_ABI(uint16_t ABIrdng, uint16_t SPIrdng,uint16_t threshold_in_Deg,int16_t *actualDeltaAngleDeg){
    // Scale your raw encoder values to the full 16-bit range (0 to 65535)
    uint16_t ABI_elAngle_int = (ABIrdng % 409) * 160;   // (65536 / 409) ˜ 160
    uint16_t spi_elAngle_int = (SPIrdng % 3276) * 20;   // (65536 / 3276) ˜ 20

    // The hardware automatically wraps this to the shortest path (-180 to 180)! by making a uint16_t int16_t!
    int16_t delta_int = (int16_t)(ABI_elAngle_int - spi_elAngle_int);
    *actualDeltaAngleDeg = delta_int/182; //65535/360 ~182
    
    uint16_t threshold_s16 = threshold_in_Deg * 182; //65535/360 ~182
    if ((delta_int < -threshold_s16) || (delta_int > threshold_s16)){
      return 1;
    }
    
    return 0; 
}

// Helper function to debounce fault conditions
uint8_t DebounceFault(uint8_t condition, uint8_t *counter, uint8_t threshold) {
    if (condition) {
        (*counter)++;
        if (*counter >= threshold) {
            return 1;
        }
    } else {
        *counter = 0;
    }
    return 0;
}


/*
CustomErrors CheckEncoderHealth(uint16_t abiRaw, int16_t spiRaw,int16_t *deltaAngleErr){
    // Static variables persist their values across function calls
    static uint8_t spi_FailCount = 0;
    static uint8_t encFaultCounter = 0;
    int16_t actualDeltaAngleDeg;
    
    uint8_t spiReadFailed = (spiRaw == -1);
    if (spiReadFailed) {
        AS5047_checkEncoderError(); // Clears error on the chip
    }

    // 1. Evaluate SPI Read Fault
    if (DebounceFault(spiReadFailed, &spi_FailCount, 3)) {
        return ENCODER_SPI_READ_FAIL;
    } 
    // 2. Evaluate ABI vs SPI Delta Fault (Only if SPI read was valid)
    else if (!spiReadFailed) {
        uint8_t angleFault = ENC_CompareSPI_ABI(abiRaw, spiRaw,10,&actualDeltaAngleDeg);
       
        if (DebounceFault(angleFault==1, &encFaultCounter, 3)) {     
            *deltaAngleErr = actualDeltaAngleDeg;
            return ENCODER_ABI_SPI_DELTA;
        }
    }
    return NO_FAULTS;
}
*/  


CustomErrors checkEncoderABI_SPI_Delta(EncABI_SPICheck *spiChk){
      if (spiChk->triggerChk == 0){
        return NO_FAULTS;
      }
          
      spiChk->spiRaw = ENC_getRawReadingFromSPI();
      if (spiChk->spiRaw ==-1){ 
        AS5047_checkEncoderError(); // TODO: will clear the error on the chip -> later keep counts of which error and how many times.
        spiChk->spiRaw = ENC_getRawReadingFromSPI(); // Retry the reading
        if (spiChk->spiRaw == -1){ // persistent failure
          spiChk->spi_FailCount ++;
          if (spiChk->spi_FailCount >= 3){
             spiChk->triggerChk = 0; // make trigger 0 again.
             return ENCODER_SPI_READ_FAIL;
          }
        }else{
          //retry has recovered
          spiChk->spi_FailCount = 0;
        }
      }else{
        spiChk->spi_FailCount = 0;
      }
      
      if (spiChk->spiRaw >= 0){
        //TOO: increase deltaAngle at higher speeds
        /*spiChk->ABI_elAngle = (float)(htim2.Instance->CNT%409)/409.6f *360.0f; // TODO :merge in a fn that does this better ENC_CompareSPI_ABI() 
        spiChk->spi_elAngle = (spiChk->spiRaw %3276)/3276.0f*360.0f;
        */
        
        spiChk->ABI_elAngle = fmodf((float)htim2.Instance->CNT, 409.6f) / 409.6f * 360.0f;
        spiChk->spi_elAngle = fmodf((float)spiChk->spiRaw, 3276.8f) / 3276.8f * 360.0f;

        spiChk->deltaAngles = (spiChk->ABI_elAngle - spiChk->spi_elAngle); 
        //handle rollover
        if (spiChk->deltaAngles > 180.0f){spiChk->deltaAngles -= 360.0f;}
        else if (spiChk->deltaAngles < -180.0f){ spiChk->deltaAngles += 360.0f;}
        //now check abs angle
        if (fabsf(spiChk->deltaAngles) > 18.0f){
          spiChk->encFaultCounter++;
          if (spiChk->encFaultCounter >=3){
            spiChk->triggerChk = 0; // make trigger 0 again.
            return ENCODER_ABI_SPI_DELTA;
          }
        }else{
          spiChk->encFaultCounter = 0;
        }
      }
      
      spiChk->triggerChk = 0; // make trigger 0 again.
      
      return NO_FAULTS;  
}
      


