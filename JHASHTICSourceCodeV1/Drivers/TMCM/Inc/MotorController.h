#ifndef MOTORCONTROLLER_H_
#define MOTORCONTROLLER_H_

#include "stdint.h"
#include "CustomErrors.h"
#include "state_machine.h"

typedef enum {UNKNOWN,INV_IDLE,INV_START_SEQ,INV_PCM_SPEED_LOOP,INV_OPEN_LOOP,INV_ERROR} inverterState;

typedef struct {
  CustomErrors errorReason;
  int16_t errorVal;
  uint8_t encoderErr;
}Inverter_Errors;

typedef struct {
  int16_t currentRPM;
  uint16_t currentAbsRpm;
  uint16_t iqRef;
  
  int16_t motorTemp;
  int16_t mosfetTemp;
  
  int16_t phaseVoltageRMS;
  int16_t phaseCurrentRMS;
  
  int16_t DC_VOLTAGE;
  State_t MCSDK_STATE;

  uint16_t MCSDK_OccuredFault;
  uint16_t MCSDK_CurrentFault;
}Inverter_Params;

typedef struct {
  uint8_t isWarmReset;
  uint8_t startupOK;
  uint8_t resetFired;
  int8_t brakeState;
}inverterStateMachine;


typedef struct {
  Inverter_Errors invErrs;
  Inverter_Params invParams;
  inverterStateMachine invStateMc;
  inverterState state;
  uint8_t thermalState;
}inverter;

extern inverter thisInverter;


void updateInverterParams(inverter *inv);
CustomErrors MonitorInverterParamsContinuously(inverter *inv);
void MonitorClosedLoopRunning(inverter *inv);










#endif