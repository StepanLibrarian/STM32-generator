#include <math.h>
#include <stdint.h>

#include "stm32f103xb.h"

#define TIMER_CLOCK_HZ 64000000u
#define CARRIER_HZ 250000u
#define ANALOG_HZ 1000u
#define DIGITAL_HZ 1000u
#define DIGITAL_DUTY_PERCENT 50u

#define PWM_COUNTS (TIMER_CLOCK_HZ / CARRIER_HZ)
#define MIDPOINT (PWM_COUNTS / 2u)
#define AMPLITUDE 40u
#define SAMPLE_COUNT ((CARRIER_HZ + ANALOG_HZ / 2u) / ANALOG_HZ)
#define DIGITAL_TICK_HZ 1000000u
#define DIGITAL_COUNTS ((DIGITAL_TICK_HZ + DIGITAL_HZ / 2u) / DIGITAL_HZ)

_Static_assert(TIMER_CLOCK_HZ % CARRIER_HZ == 0, "Choose an exact carrier divisor");
_Static_assert(ANALOG_HZ >= 100 && ANALOG_HZ <= 2000, "Analog settings: 100 to 2000 Hz");
_Static_assert(DIGITAL_COUNTS >= 2 && DIGITAL_COUNTS <= 65536, "PWM period does not fit TIM3");
_Static_assert(DIGITAL_DUTY_PERCENT <= 100 && DIGITAL_COUNTS * DIGITAL_DUTY_PERCENT / 100u <= 65535,
               "PWM pulse does not fit TIM3");
_Static_assert(AMPLITUDE < MIDPOINT, "Analog output would clip at a PWM endpoint");

enum Waveform {
    SINE,
    SAW,
    DIGITAL_PWM,
    WAVEFORM_COUNT
};

static const uint32_t waveform_leds[WAVEFORM_COUNT] = {
    [SINE] = GPIO_BSRR_BS8,
    [SAW] = GPIO_BSRR_BS9,
    [DIGITAL_PWM] = GPIO_BSRR_BS10
};

#define MODE_LED_MASK (GPIO_BSRR_BS8 | GPIO_BSRR_BS9 | GPIO_BSRR_BS10)

static uint32_t samples[SAMPLE_COUNT];

static void clock_init(void)
{
    /* Reset clock is HSI. Feed HSI/2 into PLL x16: 4 MHz x 16 = 64 MHz. */
    FLASH->ACR = FLASH_ACR_PRFTBE | (2u << FLASH_ACR_LATENCY_Pos);
    RCC->CFGR = RCC_CFGR_PPRE1_DIV2 | RCC_CFGR_PLLMULL16;
    RCC->CR |= RCC_CR_PLLON;
    while ((RCC->CR & RCC_CR_PLLRDY) == 0) {
    }
    RCC->CFGR |= RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {
    }
}

static void gpio_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN;
    (void)RCC->APB2ENR;
    /* PA2 = TIM2_CH3, PA1 = TIM2_CH2, PA6 = TIM3_CH1. Default timer remapping. */
    GPIOA->CRL = (GPIOA->CRL & ~(GPIO_CRL_MODE1 | GPIO_CRL_CNF1 | GPIO_CRL_MODE2 | GPIO_CRL_CNF2 | GPIO_CRL_MODE6 | GPIO_CRL_CNF6))
        | GPIO_CRL_MODE1_0 | GPIO_CRL_CNF1_1 | GPIO_CRL_MODE2_0 | GPIO_CRL_CNF2_1 | GPIO_CRL_MODE6_0 | GPIO_CRL_CNF6_1;
    /* PA8, PA9 and PA10 are active-high LED outputs. Set low before enabling them. */
    GPIOA->BSRR = MODE_LED_MASK << 16;
    GPIOA->CRH = (GPIOA->CRH & ~(GPIO_CRH_MODE8 | GPIO_CRH_CNF8 | GPIO_CRH_MODE9 | GPIO_CRH_CNF9
                               | GPIO_CRH_MODE10 | GPIO_CRH_CNF10))
        | GPIO_CRH_MODE8_0 | GPIO_CRH_MODE9_0 | GPIO_CRH_MODE10_0;
    /* PB12 input pull-up. The button shorts it to ground. */
    GPIOB->BSRR = GPIO_BSRR_BS12;
    GPIOB->CRH = (GPIOB->CRH & ~(GPIO_CRH_MODE12 | GPIO_CRH_CNF12)) | GPIO_CRH_CNF12_1;
}

static void pwm_init(TIM_TypeDef *timer, uint32_t prescaler, uint32_t period, uint32_t compare)
{
    timer->CR1 = TIM_CR1_ARPE | TIM_CR1_URS;
    timer->PSC = prescaler;
    timer->ARR = period - 1u;
    /* PWM mode 1. Latch the compare value at the cycle boundary. */
    timer->CCMR1 = TIM_CCMR1_OC1PE | TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1;
    timer->CCR1 = compare;
    timer->EGR = TIM_EGR_UG;
    timer->CCER = TIM_CCER_CC1E;
    timer->CR1 |= TIM_CR1_CEN;
}

static void set_waveform(enum Waveform wave)
{
    TIM2->DIER = 0;
    DMA1_Channel2->CCR = 0;
    while ((DMA1_Channel2->CCR & DMA_CCR_EN) != 0) {
    }
    DMA1->IFCR = DMA_IFCR_CTEIF2 | DMA_IFCR_CHTIF2 | DMA_IFCR_CTCIF2;

    TIM2->CCR3 = 0;
    TIM2->CCR2 = 0;
    TIM3->CCR1 = (wave == DIGITAL_PWM) ? DIGITAL_COUNTS * DIGITAL_DUTY_PERCENT / 100u : 0u;
    const uint32_t active_led = waveform_leds[wave];
    GPIOA->BSRR = ((MODE_LED_MASK & ~active_led) << 16) | active_led;
    if (wave == DIGITAL_PWM) {
        return;
    }

    for (uint32_t i = 0; i < SAMPLE_COUNT; ++i) {
        if (wave == SINE) {
            float angle = 6.28318530718f * (float)i / (float)SAMPLE_COUNT;
            samples[i] = (uint32_t)((float)MIDPOINT + (float)AMPLITUDE * sinf(angle) + 0.5f);
        } else {
            samples[i] = MIDPOINT - AMPLITUDE
                + (2u * AMPLITUDE * i + (SAMPLE_COUNT - 1u) / 2u) / (SAMPLE_COUNT - 1u);
        }
    }

    /* RM0008: TIM2_UP requests DMA1 Channel 2. One word goes to the active channel per period. */
    DMA1_Channel2->CPAR = (uint32_t)((wave == SINE) ? &TIM2->CCR3 : &TIM2->CCR2);
    DMA1_Channel2->CMAR = (uint32_t)samples;
    DMA1_Channel2->CNDTR = SAMPLE_COUNT;
    __DMB();
    DMA1_Channel2->CCR = DMA_CCR_MSIZE_1 | DMA_CCR_PSIZE_1 | DMA_CCR_MINC
        | DMA_CCR_CIRC | DMA_CCR_DIR | DMA_CCR_PL_0 | DMA_CCR_EN;
    TIM2->DIER = TIM_DIER_UDE;
}

static void run(void)
{
    clock_init();
    gpio_init();
    RCC->AHBENR |= RCC_AHBENR_DMA1EN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM3EN;
    (void)RCC->AHBENR;
    (void)RCC->APB1ENR;
    pwm_init(TIM2, 0, PWM_COUNTS, 0);
    TIM2->CCR2 = 0;
    TIM2->CCMR1 |= TIM_CCMR1_OC2PE | TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2M_1;
    TIM2->CCMR2 = TIM_CCMR2_OC3PE | TIM_CCMR2_OC3M_2 | TIM_CCMR2_OC3M_1;
    TIM2->CCER = TIM_CCER_CC2E | TIM_CCER_CC3E;
    pwm_init(TIM3, TIMER_CLOCK_HZ / DIGITAL_TICK_HZ - 1u, DIGITAL_COUNTS, 0);

    enum Waveform wave = SINE;
    set_waveform(wave);

    SysTick->LOAD = TIMER_CLOCK_HZ / 1000u - 1u;
    SysTick->VAL = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;

    uint32_t press_samples = 0;
    uint32_t release_samples = 0;
    uint32_t button_down = 0;
    for (;;) {
        while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0) {
        }
        if ((GPIOB->IDR & GPIO_IDR_IDR12) == 0) {
            release_samples = 0;
            if (press_samples < 20u && ++press_samples == 20u && !button_down) {
                button_down = 1;
                wave = (enum Waveform)((wave + 1u) % WAVEFORM_COUNT);
                set_waveform(wave);
            }
        } else {
            press_samples = 0;
            if (release_samples < 20u && ++release_samples == 20u) {
                button_down = 0;
            }
        }
    }
}

extern uint32_t _stack_top, _data_load, _data_start, _data_end, _bss_start, _bss_end;

static void Default_Handler(void)
{
    for (;;) {
    }
}

void Reset_Handler(void)
{
    const uint32_t *source = &_data_load;
    for (uint32_t *target = &_data_start; target < &_data_end; ++target) {
        *target = *source++;
    }
    for (uint32_t *target = &_bss_start; target < &_bss_end; ++target) {
        *target = 0;
    }
    run();
}

__attribute__((used, section(".isr_vector")))
const uintptr_t vectors[16 + 43] = {
    [0] = (uintptr_t)&_stack_top,
    [1] = (uintptr_t)&Reset_Handler,
    [2 ... 6] = (uintptr_t)&Default_Handler,
    [11 ... 12] = (uintptr_t)&Default_Handler,
    [14 ... 58] = (uintptr_t)&Default_Handler,
};


