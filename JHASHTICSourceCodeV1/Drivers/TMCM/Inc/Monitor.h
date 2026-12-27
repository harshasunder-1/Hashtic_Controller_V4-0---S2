#ifndef MONITOR_H_
#define MONITOR_H_


#include "stdint.h"
#include "stdlib.h"
#include "CustomErrors.h"
#include "SensorSnapshot.h"
#include "FaultRegister.h"
#include "FastCANLink.h"

#define SEC_MOTOR_TEMP_LIMIT_C     100U
#define SEC_MOSFET_TEMP_LIMIT_C    110U
#define SEC_SPI_ERR_CONSEC_LIMIT   3U     // 3 consecutive misses at 200 Hz = 15 ms
#define SEC_HARD_OVERSPEED_RPM     3500U  // Set above max valid pod RPM
#define SEC_STALL_IQ_THRESH        4000
#define SEC_STALL_TIME_MS          200U
#define SEC_PRI_LINK_TIMEOUT_MS    20U    // 5 missed frames at 250 Hz
#define SEC_STALE_SEQ_LIMIT        8U

typedef struct {
    uint8_t  spiConsecErrCount;  // Debounces transient EMI bursts on 1m encoder cable
    uint8_t  encoderChkArmed;    // Controlled ONLY by enable/disable commands, not low RPM
    uint32_t stallStartMs;
    uint8_t  stallTimerActive;
    uint32_t uncmdTorqueStartMs;
    uint8_t  uncmdTorqueActive;
} SecMonitorCtx_t;

CustomErrors mapMCSDKFaultToCustomErrors(uint16_t mcsdkFault);
CustomErrors CheckMCSDKHealth(SensorSnapshot_t *snap);
void monitorHealthVariables(SensorSnapshot_t *snap,SecMonitorCtx_t *ctx,FaultRegister_t *flt);
void monitorSpeedCurrentRelationship_Secondary(SensorSnapshot_t *snap,SecMonitorCtx_t *ctx,FaultRegister_t *flt);
void monitorFastCanLink_Secondary(PriSecCANLink *fastCanLink,SecMonitorCtx_t *ctx,FaultRegister_t *flt);

#endif