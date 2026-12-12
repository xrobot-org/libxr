#pragma once

#include <cstdint>

#define HAL_IWDG_MODULE_ENABLED
#define LSI_VALUE 32000U
#define IWDG_WINDOW_DISABLE 0x00000FFFU
#define IWDG_SR_PVU 0x00000001U
#define IWDG_SR_RVU 0x00000002U
#define IWDG_SR_WVU 0x00000004U

typedef enum
{
  HAL_OK = 0x00U,
  HAL_ERROR = 0x01U,
  HAL_BUSY = 0x02U,
  HAL_TIMEOUT = 0x03U
} HAL_StatusTypeDef;

typedef struct
{
  volatile uint32_t KR;
  volatile uint32_t PR;
  volatile uint32_t RLR;
  volatile uint32_t SR;
  volatile uint32_t WINR;
} IWDG_TypeDef;

typedef struct
{
  uint32_t Prescaler;
  uint32_t Reload;
  uint32_t Window;
} IWDG_InitTypeDef;

typedef struct
{
  IWDG_TypeDef* Instance;
  IWDG_InitTypeDef Init;
} IWDG_HandleTypeDef;

extern IWDG_TypeDef g_mock_iwdg;
#define IWDG (&g_mock_iwdg)

extern uint32_t g_mock_primask;
static inline uint32_t __get_PRIMASK() { return g_mock_primask; }
static inline void __disable_irq() { g_mock_primask = 1U; }
static inline void __set_PRIMASK(uint32_t v) { g_mock_primask = v; }

extern "C"
{
  HAL_StatusTypeDef HAL_IWDG_Init(IWDG_HandleTypeDef* hiwdg);
  HAL_StatusTypeDef HAL_IWDG_Refresh(IWDG_HandleTypeDef* hiwdg);
}
