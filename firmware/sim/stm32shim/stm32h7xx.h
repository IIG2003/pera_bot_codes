// PeraBots SIL: STM32H743 register model for macOS.
// Peripheral registers are proxy objects: every read/write goes to the hardware model in
// stm32_core.cpp (keyed by the REAL register address), which emulates USART2, GPIO (QTR-8RC
// discharge, XSHUT, IR LED, button, LED), IWDG1, DWT, FLASH and SCB with real timing.
#pragma once

#include <cstddef>
#include <cstdint>

#ifdef __cplusplus
extern "C" {
#endif
uint32_t pbsim_reg_read(uint32_t addr);
void     pbsim_reg_write(uint32_t addr, uint32_t value);
extern uint32_t SystemCoreClock;
#ifdef __cplusplus
}
#endif

struct PbReg {
    uint32_t addr;
    operator uint32_t() const { return pbsim_reg_read(addr); }
    PbReg &operator=(uint32_t v) { pbsim_reg_write(addr, v); return *this; }
    PbReg &operator=(const PbReg &o) { pbsim_reg_write(addr, static_cast<uint32_t>(o)); return *this; }
    PbReg &operator|=(uint32_t v) { pbsim_reg_write(addr, pbsim_reg_read(addr) | v); return *this; }
    PbReg &operator&=(uint32_t v) { pbsim_reg_write(addr, pbsim_reg_read(addr) & v); return *this; }
    PbReg &operator^=(uint32_t v) { pbsim_reg_write(addr, pbsim_reg_read(addr) ^ v); return *this; }
};

struct USART_TypeDef { PbReg CR1, CR2, CR3, BRR, GTPR, RTOR, RQR, ISR, ICR, RDR, TDR, PRESC; };
struct GPIO_TypeDef  { PbReg MODER, OTYPER, OSPEEDR, PUPDR, IDR, ODR, BSRR, LCKR; PbReg AFR[2]; };
struct RCC_TypeDef   { PbReg RSR, AHB4ENR, APB1LENR, APB2ENR, APB4ENR; };
struct I2C_TypeDef   { uint32_t id; };
struct TIM_TypeDef   { PbReg CR1, CR2, SMCR, DIER, SR, EGR, CCMR1, CCMR2, CCER, CNT, PSC, ARR, RCR, CCR1, CCR2, CCR3, CCR4, BDTR; };
struct IWDG_TypeDef  { PbReg KR, PR, RLR, SR, WINR; };
struct FLASH_TypeDef { PbReg KEYR1, CR1, SR1, CCR1; };
struct SCB_Type      { PbReg AIRCR, CCR, DCIMVAC; };
struct DWT_Type      { PbReg CTRL, CYCCNT, LAR; };
struct CoreDebug_Type { PbReg DEMCR; };
// ISER is write-1-to-set on silicon; the model keeps every bit ever written (sticky) at each poll
struct NVIC_Type     { volatile uint32_t ISER[8]; volatile uint8_t IP[240]; };

extern USART_TypeDef  pbsim_USART2;
extern GPIO_TypeDef   pbsim_GPIOA, pbsim_GPIOB, pbsim_GPIOC, pbsim_GPIOD, pbsim_GPIOE;
extern RCC_TypeDef    pbsim_RCC;
extern IWDG_TypeDef   pbsim_IWDG1;
extern FLASH_TypeDef  pbsim_FLASH;
extern SCB_Type       pbsim_SCB;
extern DWT_Type       pbsim_DWT;
extern CoreDebug_Type pbsim_CoreDebug;
extern NVIC_Type      pbsim_NVIC;
extern TIM_TypeDef    pbsim_TIM1, pbsim_TIM2, pbsim_TIM3, pbsim_TIM4, pbsim_TIM6, pbsim_TIM8;
#define TIM1      (&pbsim_TIM1)
#define TIM2      (&pbsim_TIM2)   // servos: CamPan (CCR1), CamTilt (CCR2)
#define TIM3      (&pbsim_TIM3)   // servos: Lift (CCR1), Grip (CCR2)
#define TIM4      (&pbsim_TIM4)
#define TIM6      (&pbsim_TIM6)
#define TIM8      (&pbsim_TIM8)
extern I2C_TypeDef    pbsim_I2C1, pbsim_I2C4;
#define I2C1      (&pbsim_I2C1)
#define I2C4      (&pbsim_I2C4)

#define USART2    (&pbsim_USART2)
#define GPIOA     (&pbsim_GPIOA)
#define GPIOB     (&pbsim_GPIOB)
#define GPIOC     (&pbsim_GPIOC)
#define GPIOD     (&pbsim_GPIOD)
#define GPIOE     (&pbsim_GPIOE)
#define RCC       (&pbsim_RCC)
#define IWDG1     (&pbsim_IWDG1)
#define FLASH     (&pbsim_FLASH)
#define SCB       (&pbsim_SCB)
#define DWT       (&pbsim_DWT)
#define CoreDebug (&pbsim_CoreDebug)
#define NVIC      (&pbsim_NVIC)

typedef enum { USART2_IRQn = 38, TIM6_DAC_IRQn = 54 } IRQn_Type;
#define __NVIC_PRIO_BITS 4U

// ---- bit definitions (RM0433 values)
#define RCC_AHB4ENR_GPIOAEN  (1U << 0)
#define RCC_AHB4ENR_GPIOBEN  (1U << 1)
#define RCC_AHB4ENR_GPIOCEN  (1U << 2)
#define RCC_AHB4ENR_GPIODEN  (1U << 3)
#define RCC_AHB4ENR_GPIOEEN  (1U << 4)
#define RCC_APB1LENR_USART2EN (1U << 17)
#define RCC_APB1LENR_TIM4EN  (1U << 2)
#define RCC_APB1LENR_TIM6EN  (1U << 4)
#define RCC_APB2ENR_TIM1EN   (1U << 0)
#define RCC_APB2ENR_TIM8EN   (1U << 1)
#define RCC_APB4ENR_I2C4EN   (1U << 7)
#define TIM_CR1_CEN          (1U << 0)
#define TIM_CR1_ARPE         (1U << 7)
#define TIM_DIER_UIE         (1U << 0)
#define TIM_SR_UIF           (1U << 0)
#define TIM_EGR_UG           (1U << 0)
#define TIM_CCMR2_OC3PE      (1U << 3)
#define TIM_CCMR2_OC4PE      (1U << 11)
#define TIM_CCER_CC3E        (1U << 8)
#define TIM_CCER_CC4E        (1U << 12)
#define RCC_RSR_RMVF      (1U << 16)
#define RCC_RSR_BORRSTF   (1U << 21)
#define RCC_RSR_PINRSTF   (1U << 22)
#define RCC_RSR_PORRSTF   (1U << 23)
#define RCC_RSR_SFTRSTF   (1U << 24)
#define RCC_RSR_IWDG1RSTF (1U << 26)

#define USART_CR1_UE            (1U << 0)
#define USART_CR1_RE            (1U << 2)
#define USART_CR1_TE            (1U << 3)
#define USART_CR1_RXNEIE_RXFNEIE (1U << 5)
#define USART_ISR_PE            (1U << 0)
#define USART_ISR_FE            (1U << 1)
#define USART_ISR_NE            (1U << 2)
#define USART_ISR_ORE           (1U << 3)
#define USART_ISR_RXNE_RXFNE    (1U << 5)
#define USART_ISR_TC            (1U << 6)
#define USART_ISR_TXE_TXFNF     (1U << 7)
#define USART_ICR_PECF          (1U << 0)
#define USART_ICR_FECF          (1U << 1)
#define USART_ICR_NECF          (1U << 2)
#define USART_ICR_ORECF         (1U << 3)

#define FLASH_CR_LOCK        (1U << 0)
#define FLASH_CR_PG          (1U << 1)
#define FLASH_CR_SER         (1U << 2)
#define FLASH_CR_PSIZE_Pos   4U
#define FLASH_CR_START       (1U << 7)
#define FLASH_CR_SNB_Pos     8U
#define FLASH_SR_BSY         (1U << 0)
#define FLASH_SR_QW          (1U << 2)

#define SCB_AIRCR_VECTKEY_Pos     16U
#define SCB_AIRCR_SYSRESETREQ_Msk (1UL << 2)
#define SCB_CCR_DC_Msk            (1UL << 16)
#define DWT_CTRL_CYCCNTENA_Msk    (1UL << 0)
#define CoreDebug_DEMCR_TRCENA_Msk (1UL << 24)

// CMSIS intrinsics (external linkage so exported module functions may use them)
#ifdef __cplusplus
extern "C" {
#endif
void pbsim_irq_enable(int en);
#ifdef __cplusplus
}
#endif
inline void __disable_irq() { pbsim_irq_enable(0); }
inline void __enable_irq() { pbsim_irq_enable(1); }
inline void __DSB() {}
inline void __ISB() {}
inline void __NOP() {}
