
#ifndef ENCFAULTS_H_
#define ENCFAULTS_H_

#include "stdint.h"
#include "CustomErrors.h"


typedef struct {
  uint8_t directionErrorCount;
  uint8_t directionErrorThreshCount;
  uint8_t directionErrFlag;
  uint8_t transitionErrFlag;
  uint8_t indexErrFlag;
  uint8_t EncoderErrFlag;
  uint8_t directionErrorRPMThresh_firstOn;
  uint8_t directionErrorRPMThresh_belowOff;
  uint8_t encoderCheckingOn;
  uint8_t encoderChkBool;
}EncFaults;



typedef struct{
  volatile uint8_t triggerChk;
  int16_t spiRaw;
  uint8_t spi_FailCount;
  float ABI_elAngle;
  float spi_elAngle;
  float deltaAngles;
  uint8_t encFaultCounter;
}EncABI_SPICheck;
  

extern EncFaults encFlts;
extern EncABI_SPICheck abispi;

void InitializeEncFaults(EncFaults *e);
void EnableEncoderFltChking(EncFaults *e);
void ResetEncFaults(EncFaults *e);
void startEncoderChecking(EncFaults *e,uint16_t absRPM);
void stopEncoderChecking(EncFaults *e,uint16_t absRPM);
void DisableEncoderFltChking(EncFaults *e);

uint8_t ENC_CompareSPI_ABI(uint16_t ABIrdng, uint16_t SPIrdng,uint16_t threshold_in_Deg,int16_t *actualDeltaAngleDeg);
CustomErrors CheckEncoderHealth(uint16_t abiRaw, int16_t spiRaw,int16_t *deltaAngleErr);

CustomErrors checkEncoderABI_SPI_Delta(EncABI_SPICheck *spiChk);
#endif