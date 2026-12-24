#ifndef __FAULTREG_H
#define __FAULTREG_H

#include "CustomErrors.h"
#include "stdint.h"

typedef struct {
    uint64_t     activeMask;          // Reset every Stage 2 pass; shows live faults
    uint64_t     latchedMask;         // Sticky until verified standstill RESET_ALL_VARS
    CustomErrors firstFaultCode;      // Chronological root-cause code (1..52)
    CustomErrors governingFaultCode;  // Code that drove the highest ActionRank_t
    //ActionRank_t governingRank;       // Monotonic action rank guard
    NACK_Codes lastNackCode;        // Latest rejected CAN frame code (57..63)
} FaultRegister_t;

#define ERR_BIT(code)  (1ULL << (uint32_t)(code))

void FaultReg_Raise(FaultRegister_t *fr, CustomErrors code);
void FaultReg_RaiseNack(FaultRegister_t *fr, NACK_Codes code);

#endif