/* Host stand-in for the CubeMX main.h of the NUCLEO-WB55: only what app_main.c uses. test_flight_loop.c gives the
 * registers and the functions their behaviour. */
#ifndef BOARD_STUB_MAIN_H
#define BOARD_STUB_MAIN_H

#include <stdint.h>

typedef struct { int id; } I2C_HandleTypeDef;
typedef struct { int id; } UART_HandleTypeDef;

#define IMU_INT1_Pin        0x8000u
#define LED1_GPIO_Port      1
#define LED1_Pin            1u
void     HAL_GPIO_TogglePin(int port, uint16_t pin);
uint32_t HAL_GetUIDw0(void);
uint32_t HAL_GetUIDw1(void);
uint32_t HAL_GetUIDw2(void);

extern uint32_t SystemCoreClock;

typedef struct { volatile uint32_t CTRL, CYCCNT; } dwt_stub_t;
typedef struct { volatile uint32_t DEMCR; } coredebug_stub_t;
typedef struct { volatile uint32_t APB1FZR1; } dbgmcu_stub_t;
typedef struct { volatile uint32_t KR, PR, RLR, SR; } iwdg_stub_t;
extern dwt_stub_t       g_dwt;
extern coredebug_stub_t g_coredebug;
extern dbgmcu_stub_t    g_dbgmcu;
iwdg_stub_t *stub_iwdg(void);       /* every access goes through here: the writes to KR are recorded in order */
#define DWT        (&g_dwt)
#define CoreDebug  (&g_coredebug)
#define DBGMCU     (&g_dbgmcu)
#define IWDG       (stub_iwdg())
#define CoreDebug_DEMCR_TRCENA_Msk      1u
#define DWT_CTRL_CYCCNTENA_Msk          1u
#define DBGMCU_APB1FZR1_DBG_IWDG_STOP   1u

#endif /* BOARD_STUB_MAIN_H */
