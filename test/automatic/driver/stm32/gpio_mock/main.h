#pragma once

#include <cstdint>

#define HAL_GPIO_MODULE_ENABLED

typedef enum
{
  NonMaskableInt_IRQn = -14,
  EXTI0_IRQn = 6,
  EXTI15_10_IRQn = 40,
  GPIOA_IRQn = 10,
  GPIOB_IRQn = 11,
} IRQn_Type;

typedef struct
{
  volatile uint32_t MODER;
  volatile uint32_t OTYPER;
  volatile uint32_t OSPEEDR;
  volatile uint32_t PUPDR;
  volatile uint32_t IDR;
  volatile uint32_t ODR;
  volatile uint32_t BSRR;
} GPIO_TypeDef;

typedef struct
{
  uint32_t Pin;
  uint32_t Mode;
  uint32_t Pull;
  uint32_t Speed;
} GPIO_InitTypeDef;

#define GPIO_MODER_MODE0 0x3u
#define GPIO_OTYPER_OT0 0x1u
#define GPIO_PUPDR_PUPD0 0x3u
#define GPIO_OSPEEDR_OSPEED0 0x3u
#define GPIO_MODE_INPUT 0x0u
#define GPIO_MODE_OUTPUT_PP 0x1u
#define GPIO_MODE_OUTPUT_OD 0x11u
#define GPIO_MODE_IT_RISING 0x10110000u
#define GPIO_MODE_IT_FALLING 0x10210000u
#define GPIO_MODE_IT_RISING_FALLING 0x10310000u
#define GPIO_NOPULL 0x0u
#define GPIO_PULLUP 0x1u
#define GPIO_PULLDOWN 0x2u
#define GPIO_SPEED_FREQ_HIGH 0x2u

extern GPIO_TypeDef g_mock_gpioa;
extern GPIO_TypeDef g_mock_gpiob;
extern GPIO_TypeDef g_mock_gpioc;
extern GPIO_TypeDef g_mock_gpiod;
#define GPIOA (&g_mock_gpioa)
#define GPIOB (&g_mock_gpiob)

extern uint32_t g_mock_primask;
static inline uint32_t __get_PRIMASK() { return g_mock_primask; }
static inline void __disable_irq() { g_mock_primask = 1U; }
static inline void __set_PRIMASK(uint32_t v) { g_mock_primask = v; }

#if XR_STM32_GPIO_TEST_MODE == 1
typedef struct
{
  volatile uint32_t IMR;
} EXTI_TypeDef;
extern EXTI_TypeDef g_mock_exti;
#define EXTI (&g_mock_exti)
#elif XR_STM32_GPIO_TEST_MODE == 2
#define CORE_CM0PLUS
typedef struct
{
  volatile uint32_t IMR1;
  volatile uint32_t C2IMR1;
} EXTI_TypeDef;
extern EXTI_TypeDef g_mock_exti;
#define EXTI (&g_mock_exti)
#elif XR_STM32_GPIO_TEST_MODE == 3
#define STM32WB0x_HAL_GPIO_H
#define GPIO_MODE_IT_LEVEL_HIGH 0x10410000u
#define GPIO_MODE_IT_LEVEL_LOW 0x10810000u
#endif

extern "C"
{
  void HAL_GPIO_Init(GPIO_TypeDef* GPIOx, GPIO_InitTypeDef* GPIO_Init);
  void HAL_NVIC_EnableIRQ(IRQn_Type IRQn);
  void HAL_NVIC_DisableIRQ(IRQn_Type IRQn);
#if XR_STM32_GPIO_TEST_MODE == 1 || XR_STM32_GPIO_TEST_MODE == 2
  void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin);
#elif XR_STM32_GPIO_TEST_MODE == 3
  void HAL_GPIO_EXTI_Callback(GPIO_TypeDef* GPIOx, uint16_t GPIO_Pin);
#endif
}
