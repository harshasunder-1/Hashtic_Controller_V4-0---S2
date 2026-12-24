#include "main.h"
#include "Watchdog.h"
  
uint8_t checkifWarmReset(void){
  uint8_t isWarmReset = (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) != RESET) ||
                        (__HAL_RCC_GET_FLAG(RCC_FLAG_WWDGRST) != RESET) ||
                        (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST) != RESET);
  __HAL_RCC_CLEAR_RESET_FLAGS();
  return isWarmReset;
}

/* __HAL_RCC_DBGMCU_CLK_ENABLE(); is not defined. figure out and then enable this watchdog.
static void IWDG_Start_32ms(void)
{
  //Halt IWDG counter when core is stopped at an IAR debug breakpoint 
  __HAL_RCC_DBGMCU_CLK_ENABLE();
  __HAL_DBGMCU_FREEZE_IWDG();

  // Ensure 32 kHz LSI oscillator is running and stable 
  RCC->CSR |= RCC_CSR_LSION;
  while ((RCC->CSR & RCC_CSR_LSIRDY) == 0U) {}

  // Start IWDG (0xCCCC), unlock PR/RLR (0x5555), set /4 prescaler and 255 reload 
  IWDG->KR  = 0x0000CCCCU;
  IWDG->KR  = 0x00005555U;
  IWDG->PR  = 0x00U;   // Prescaler = 4 (8 kHz tick) 
  IWDG->RLR = 255U;    // 256 ticks = 32.0 ms nominal 
  while (IWDG->SR != 0U) {}

  IWDG->KR  = 0x0000AAAAU;
}

static inline void IWDG_KickIfVerified(uint32_t expectedMask)
{
  if ((wdgExecMask & expectedMask) == expectedMask) {
    wdgExecMask = 0U;
    IWDG->KR = 0x0000AAAAU;
  }
}
*/