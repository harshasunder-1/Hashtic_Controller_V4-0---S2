#ifndef TMCMCNTRLLR_H_
#define TMCMCNTRLLR_H_

#include "stdint.h"
#include "CustomErrors.h"
#include "MotorController.h"
#include "TMCM_Controller_Fns.h"

typedef enum {CHK_INV1,CHK_INV2,DECIDE_CONTROL_MODE,TMCM_IDLE,TMCM_START_SEQ,TMCM_RUNNING_DUAL,TMCM_RUNNING_SINGLE,TMCM_ERROR,TMCM_TRAJ_STOP,TMCM_TRAJ_OVER} tmcmControllerState;

typedef enum {RAMPOFF,RAMPUP,RAMPDOWN,RAMPSTEADY} rampState;
typedef enum {PRIMARY,SECONDARY,NEITHER} inverterNames;
typedef enum {SINGLE,DUAL,NO_RUNNING} controlMode;

typedef enum {NO_ERROR,INVERTER2_ERR,CNTRLLR_STSEQ_ERR,CNTRLLR_TRAJ_ERR,CNTRLLR_CAN_ERR,INV_STARTUP_ERR,INV_HEALTH_ERR,INV_RUNNING_ERR}errType;
typedef enum {NOWHERE,PRIMARY_INV,SECONDARY_INV,PRIMARY_CONTROLLER}errLocation;
typedef enum {SINGLE_PRIMARY,DUAL_ONLY} preferredRunMode;

typedef struct {
  int8_t motorRotationDir_logical; // CW = 1, CCW = -1
  uint16_t targetRPM;
  uint16_t indexID;
  rampState rampstate;
  uint8_t staleFrameCount;
}TMCM_Controller_Inputs;


typedef struct {
  CustomErrors errReason;
  uint16_t errValue;
  errLocation errLoc;
}canData;

typedef struct {
  errType errType;
  errLocation errLoc;
  uint8_t errorBool;
  CustomErrors errorReason;
  uint16_t errorVal;
  uint8_t stopActionTriggered;
  canData canSendData;
}TMCM_Controller_Errs;


typedef struct {
  uint8_t trajectoryRunning;
  float travelledDist;  
}TMCM_Controller_Trajectory;

typedef struct {  
  
  TMCM_Controller_Inputs inputs;
  TMCM_Controller_Errs errs;
  TMCM_Controller_Trajectory trajectory;
    
  // these are one Time vars, checked when the board comes on for the first time.
  inverterNames mainInverter; //primary/secondary
  controlMode controlType; //dual /single
  tmcmControllerState overallControllerState ; //ENQUIRY,IDLE,RUNNING,ERROR 
  preferredRunMode prefRunMode; // oneTime
  
  volatile uint8_t sendPCMTelemetry;
  volatile uint8_t sendBrakeResetMsg;
  volatile uint8_t pendingPCM_ACK;
  volatile uint8_t pendingPCM_NACK;
    
}TMCMController;

void chooseStopActionBasedOnRPM(uint16_t currentAbsRPM);
void update_ControllerErr_TypeAndLocation(TMCMController *tm,errLocation errL,errType errT);
void setControllerErr(TMCMController *tm,CustomErrors errReason, uint16_t errValue);
void setCanData(TMCMController *tm,CustomErrors errReason, uint16_t errValue, errLocation errLoc);
void resetTMCM_CAN_ErrorSignal(TMCMController *tm);


void Exec_TMCM_Controller_Startup(TMCMController *tm,inverter *inv1, inverter *inv2);
void Exec_TMCM_Controller_StartSeq(TMCMController *tm,inverter *inv);
void Exec_TMCM_Controller_Run(TMCMController *tm,inverter *inv);
void Exec_TMCM_Controller_TrajectoryChecks(TMCMController *tm,inverter *inv,segmentLimits *segL);
void Exec_TMCM_Controller_Errors(TMCMController *tm,inverter *inv);
void Exec_TMCM_Controller_TrajStop(TMCMController *tm,inverter *inv);
void Exec_TMCM_Controller_TrajOver(TMCMController *tm,inverter *inv);

void resetTMCMController(TMCMController *tm);
void TMCM_Controller_LatchInverterFault(TMCMController *tm,inverter *inv, errType faultCategory);
#endif
