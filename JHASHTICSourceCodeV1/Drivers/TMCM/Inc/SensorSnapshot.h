
#ifndef SENSORSNAPSHOT_H_
#define SENSORSNAPSHOT_H_


#include "stdint.h"
#include "regular_conversion_manager.h"
#include "motorcontrol.h"

#define MOTOR_TEMP 1
#define MOSFET_TEMP 2
#define TEMP_LPF_ALPHA 0.9f

#define TEMP_CONV_TIMEOUT_MS  5U

typedef enum {
    TEMP_FSM_START_MOTOR = 0,
    TEMP_FSM_WAIT_MOTOR,
    TEMP_FSM_START_MOSFET,
    TEMP_FSM_WAIT_MOSFET,
    TEMP_PROCESS_BOTH
} TempFsmState_t;                       //finite state machine for temperature measurement

typedef struct {
    TempFsmState_t state;
    uint8_t        motorConvHandle;   // Registered via RCM_RegisterRegConv() at boot
    uint8_t        mosfetConvHandle;
    uint32_t       convStartTickMs;
    uint16_t       rawMotorADC;
    uint16_t       rawMosfetADC;
    float          prevMotorTempC;
    float          prevMosfetTempC;
} TempFsm_t;

typedef struct {
    // Latest verified measurements
    int16_t  signedRPM;          // Signed mechanical RPM (+ = motor logical fwd)
    uint16_t absRPM;
    int16_t  iqRef;
    uint16_t busVoltage_V;
    uint8_t  mcsdkState;
    uint16_t mcsdkCurrentFaults;
    uint16_t mcsdkOccurredFaults;

    uint8_t  motorTempC;
    uint8_t  mosfetTempC;

    uint16_t encSpiAngleRaw;     // 14-bit AS5047P angle
    uint32_t encAbiCntAtSpi;     // TIM2->CNT captured synchronously with SPI frame
    uint16_t encSpiDiagFlags;    // AS5047P ERRFL register if EF bit was set

    // Freshness & hardware-health flags consumed by Stage 2 (Monitor_*)
    uint8_t  newTempSample;      // 1 for one loop pass when both channels update
    uint8_t  motorTempSensorInvalid;  // 1 if raw ADC out of LUT range (< 0) or ADC hung
    uint8_t  mosfetTempSensorInvalid;  // 1 if raw ADC out of LUT range (< 0) or ADC hung
    uint8_t  newEncSpiSample;    // 1 for one loop pass when a fresh SPI+ABI pair is ready
    uint8_t  encSpiHwTimeout;    // 1 if SPI peripheral/DMA stalled past deadline
} SensorSnapshot_t;



void Sensors_ReadMCSDKFast(SensorSnapshot_t *snap);
uint8_t InitializeADC( RegConv_t *adcHandler,ADC_TypeDef *adc,uint8_t channelNo,uint32_t sampleTime);
void Sensors_StepNonBlocking(SensorSnapshot_t *snap, TempFsm_t *tempFsm);














#endif
