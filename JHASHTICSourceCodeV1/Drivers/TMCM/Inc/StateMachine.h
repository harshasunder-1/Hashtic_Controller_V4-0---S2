#ifndef STATEMACHINE_H_
#define STATEMACHINE_H_

#include "stdint.h"
#include "CustomErrors.h" 
#include "MotorController.h"
#include "TMCM_Controller.h"
#include "state_machine.h"
#include "Configuration.h"

#define ONE_SHOT_REGEN_FIXED_IQ 12000 //TO CHNGE for liftd and ground
#define REGEN_TURNOFF_RPM 150
#define RPM_CLOSED_LOOP_THRESHOLD_CC 200
#define RPM_CLOSED_LOOP_THRESHOLD_CC_HIGH 300

//Vars for load observer and Accel FF
#define RAMPUP_RPM_PER_SEC 300.0f // 250 is 1m/s2. so 375 is 1.5m/s2
#define ESTIMATED_J_KGM2 0.005f //0.222f //0.222f on ground, 0.005 when lifted   // to check
#define KT  0.266f // 20Nm @ 75 rms = 0.266 Nm/Arms
#define ARMS_TO_S16_CONVERSION_FACTOR 252.05f // 130RMS/183.33PK = 32767. so EACH RMS = 32767/130 = 252 s16 units . Max rms we re allowed is 75 = 75*252 ~19K s16 units 
#define MAX_ACCEL_FF_S16 8300 // calculated for 250 RAMPUP_RPM_PER_SEC, and J = 0.222 ( 5505) , 375 RAMPUP_RPM_PER_SEC is 8257 for same J


//SEGMENT LENGTH TURNOFFS
// for segment 1 and 3 at 55m and 150m, if rpm is >600, regen and mech brake will fire    
#define SEGMENT1_EMERGENCY_LENGTH 70
#define SEGMENT3_EMERGENCY_LENGTH 160 // unused
#define LONGSEGMENT_EMERGENCY_RPM 700 
   
#define OUTER_EMERGENCY_TURNOFF_DIST 170
   

typedef struct{
  int8_t brakeState;
  uint16_t CL_DeltaRPMThreshold;
   
}systemState;


typedef struct {
  uint8_t timerOnBool;
  uint8_t PCM_timer_thresh;
  volatile uint8_t PCM_timer;
}continousControlTimer;


typedef struct {
  uint8_t logStopMsgSent;
  uint32_t startTickForDelayedStop;
}logController;


typedef struct {
  float absTargetRPM;
  float absPrevTargetRPM;
  float deltaTargetRPM;
  
  float deltaTargetRadsec;
  float rampupTime_secF; //calculated time to rampup based on our RAMPUP_RPM_PER_SEC 
  float accel_Radsec2F; // acceleration in rad/sec2
  float accelTorqueEstimated;
  float accelARMS;
    
  int16_t accelFF_PK_s16;
  int16_t prev_accelFF_PK_s16;
  int16_t delta_accelFF_PK_s16;
  
  uint16_t rampupTime_ms; 
  
  int16_t rawIQ;
  int16_t IQwFF;
  
  uint8_t ffActive;
  uint8_t ff_newValue;
  
}accelControl;

typedef struct {
  uint16_t Kp;
  uint16_t KpPow2;
  uint16_t Ki;
  uint16_t KiPow2;
}CustomPI;


extern systemState ss;


CustomErrors CheckPodState_wErrs(inverter *inv);
void decrementBrakeState(inverter *inv);
void incrementBrakeState(inverter *inv);
void resetInvFaults(inverter *inv);

uint16_t Calculate_CLDeltaRPMThreshold(uint16_t targetRpm);
void updateClosedLoopThresholds(inverter *inv,systemState *ss);

uint8_t TMCM_SpeedLoop_TurnOff(void);
void applyRegen(int currentDirection);



void zeroAccelerationFFVars(accelControl *a);
void calculateAccelerationVars(TMCMController *tm, accelControl *a,uint8_t deltaIdx);

void setCustomPIValues(CustomPI *pi);

uint8_t WaitmSecForStopping(logController *lc,uint16_t msec);
void resetLogController(logController *lc);
#endif
