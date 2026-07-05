#include "stm32f10x.h"
#include "tab_sin.h"
#include <stdbool.h>

#define CPU_FREQ_HZ        72000000UL

/* ---------------- PWM ---------------- */
#define PWM_FREQ_HZ        20000UL
#define TIM3_PSC_VALUE     0
#define TIM3_ARR_VALUE     3599    // (72 MHz / 20 kHz) - 1

/* ---------------- LUT SINUS ---------------- */
#define NUM_SIN_POINTS     1440
#define POWER_P            16
#define VIRGULE_MAX        (1UL << POWER_P)
#define PHASE_MAX          (NUM_SIN_POINTS << POWER_P)

#define PHASE_OFFSET_120   (120 * 4)   // 480
#define PHASE_OFFSET_240   (240 * 4)   // 960

/* Structure générique pour un moteur */
typedef struct {
    TIM_TypeDef *tim;
    volatile uint32_t phase_acc; // accumulateur de phase (l'état courant)
    volatile uint32_t phase_step; // le pas de phase
    volatile uint32_t freq_hz;
    volatile uint32_t freq_hz_serie; // fréquence souhaitée en Hz * 4096
    volatile uint16_t amplitude; // amplitude du signal sinus (0 à 1800)
    volatile uint16_t amplitude_serie; // amplitude du signal souhaité (0 à 1800)
    volatile uint16_t cpt_step_amp; // compteur de pas pour lissage amplitude
    volatile bool direction;

    volatile uint16_t *ccr1;
    volatile uint16_t *ccr2;
    volatile uint16_t *ccr3;

    volatile uint16_t debug_a;
    volatile uint16_t debug_b;
    volatile uint16_t debug_c;
} motor_ctrl_t;

/* Instances moteurs */
static motor_ctrl_t motor1 = {
    .tim = TIM3,
    .freq_hz = (uint32_t)(0 * (double)4096), // Fréquence sinus en Hz * 4096
    .freq_hz_serie = (uint32_t)(15 * (double)4096), // Fréquence souhaitée en Hz * 4096
    .amplitude = 0,
    .amplitude_serie = 1800,
    .cpt_step_amp = 0,
    .direction = true, // true = avant, false = arrière

    .phase_acc  = 0,
    .phase_step = 0,

    .ccr1 = &TIM3->CCR1,
    .ccr2 = &TIM3->CCR2,
    .ccr3 = &TIM3->CCR3,
};

static motor_ctrl_t motor2 = {
    .tim = TIM4,
    .freq_hz = (0 * 4096), // Fréquence sinus en Hz * 4096
    .freq_hz_serie = (15 * 4096), // Fréquence souhaitée en Hz * 4096
    .amplitude = 0,
    .amplitude_serie = 1800,
    .cpt_step_amp = 0,
    .direction = true, // true = avant, false = arrière

    .phase_acc  = 0,
    .phase_step = 0,

    .ccr1 = &TIM4->CCR1,
    .ccr2 = &TIM4->CCR2,
    .ccr3 = &TIM4->CCR3,
};

static motor_ctrl_t motor3 = {
    .tim = TIM1,
    .freq_hz = (0 * 4096),
    .freq_hz_serie = (15 * 4096),
    .amplitude = 0,
    .amplitude_serie = 1800,
    .cpt_step_amp = 0,
    .direction = false,

    .phase_acc  = 0,
    .phase_step = 0,

    .ccr1 = &TIM1->CCR1,
    .ccr2 = &TIM1->CCR2,
    .ccr3 = &TIM1->CCR3,
};

static motor_ctrl_t motor4 = {
    .tim = TIM2,
    .freq_hz = (0 * 4096),
    .freq_hz_serie = (15 * 4096),
    .amplitude = 0,
    .amplitude_serie = 1800,
    .cpt_step_amp = 0,
    .direction = true,

    .phase_acc  = 0,
    .phase_step = 0,

    .ccr1 = &TIM2->CCR1,
    .ccr2 = &TIM2->CCR2,
    .ccr3 = &TIM2->CCR3,
};

static motor_ctrl_t *motor_table[4] = {
    &motor1,
    &motor2,
    &motor3,
    &motor4
};

// --- PROTOTYPES ---
static void motor_update_phase_step(motor_ctrl_t *m);
static void init_gpio_pwm(void);
static void init_timer3_pwm(void);
static void init_timer4_pwm(void);
static void init_timer1_pwm(void);
static void init_timer2_pwm(void);
static void init_usart3(void);
static inline uint16_t interp_sin(uint32_t base_index, uint32_t frac, motor_ctrl_t *m);
static void motor_update_pwm(motor_ctrl_t *m);
void TIM3_IRQHandler(void);
void TIM4_IRQHandler(void);
void TIM1_UP_IRQHandler(void);
void TIM2_IRQHandler(void);
void USART3_IRQHandler(void);

static uint32_t bdr = 115200; // Baudrate USART3
static volatile uint8_t mae_state = 0;
static volatile uint8_t ampH = 0, ampL = 0;
static volatile uint8_t vitH = 0, vitL = 0, vit19_16 = 0; // vit en 3 octets
static volatile uint8_t header_msb = 0;
static volatile uint8_t target_motor = 0;
static volatile bool    target_dir = true;
static volatile uint32_t debug_freq1 = 0;
static volatile uint32_t debug_freq2 = 0;
static volatile uint32_t debug_freq3 = 0;
static volatile uint32_t debug_freq4 = 0;

/**
 * @brief Calcule le pas de phase en fonction de la fréquence sinus.
 *        À appeler uniquement quand la fréquence change.
 *
 * step = (f_sin * N / f_pwm) * 2^P
 */
static inline void motor_update_phase_step(motor_ctrl_t *m){
    m->phase_step = (uint32_t)((uint64_t)m->freq_hz * NUM_SIN_POINTS << (POWER_P-12)) / PWM_FREQ_HZ;
}

/**
 * @brief @brief Initialise GPIO PB0 en fonction alternative Push-Pull pour la sortie PWM TIM3_CH3.
 */
static void init_gpio_pwm(void){
		// Activer l'horloge GPIOA et GPIOB 
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_AFIOEN;
	
    /* ================= TIM3 ================= */
    /* PA6 - TIM3_CH1 : Alternate Function Push-Pull, 50 MHz */
    GPIOA->CRL &= ~(GPIO_CRL_MODE6 | GPIO_CRL_CNF6);
    GPIOA->CRL |=  (GPIO_CRL_MODE6_1 | GPIO_CRL_MODE6_0 | GPIO_CRL_CNF6_1);
    /* PA7 - TIM3_CH2 : Alternate Function Push-Pull, 50 MHz */
    GPIOA->CRL &= ~(GPIO_CRL_MODE7 | GPIO_CRL_CNF7);
    GPIOA->CRL |=  (GPIO_CRL_MODE7_1 | GPIO_CRL_MODE7_0 | GPIO_CRL_CNF7_1);
	/* PB0 - TIM3_CH3 : Alternate Function Push-Pull, 50 MHz */
    GPIOB->CRL &= ~(GPIO_CRL_MODE0 | GPIO_CRL_CNF0); // Effacer les bits 3:0
    GPIOB->CRL |=  (GPIO_CRL_MODE0_1 | GPIO_CRL_MODE0_0 | GPIO_CRL_CNF0_1); // Configurer sur 0xB
	
		/* ================= TIM4 ================= */
    /* PB6 - TIM4_CH1 : AF Push-Pull, 50 MHz */
    GPIOB->CRL &= ~(GPIO_CRL_MODE6 | GPIO_CRL_CNF6);
    GPIOB->CRL |=  (GPIO_CRL_MODE6_1 | GPIO_CRL_MODE6_0 | GPIO_CRL_CNF6_1);
    /* PB7 - TIM4_CH2 : AF Push-Pull, 50 MHz */
    GPIOB->CRL &= ~(GPIO_CRL_MODE7 | GPIO_CRL_CNF7);
    GPIOB->CRL |=  (GPIO_CRL_MODE7_1 | GPIO_CRL_MODE7_0 | GPIO_CRL_CNF7_1);
    /* PB8 - TIM4_CH3 : AF Push-Pull, 50 MHz */
    GPIOB->CRH &= ~(GPIO_CRH_MODE8 | GPIO_CRH_CNF8);
    GPIOB->CRH |=  (GPIO_CRH_MODE8_1 | GPIO_CRH_MODE8_0 | GPIO_CRH_CNF8_1);
		
    /* ================= TIM1 ================= */
    /* PA8 - TIM1_CH1 */
    GPIOA->CRH &= ~(GPIO_CRH_MODE8 | GPIO_CRH_CNF8);
    GPIOA->CRH |=  (GPIO_CRH_MODE8_1 | GPIO_CRH_MODE8_0 | GPIO_CRH_CNF8_1);
    /* PA9 - TIM1_CH2 */
    GPIOA->CRH &= ~(GPIO_CRH_MODE9 | GPIO_CRH_CNF9);
    GPIOA->CRH |=  (GPIO_CRH_MODE9_1 | GPIO_CRH_MODE9_0 | GPIO_CRH_CNF9_1);
    /* PA10 - TIM1_CH3 */
    GPIOA->CRH &= ~(GPIO_CRH_MODE10 | GPIO_CRH_CNF10);
    GPIOA->CRH |=  (GPIO_CRH_MODE10_1 | GPIO_CRH_MODE10_0 | GPIO_CRH_CNF10_1);

    /* ================= TIM2 ================= */
    /* PA0 - TIM2_CH1 */
    GPIOA->CRL &= ~(GPIO_CRL_MODE0 | GPIO_CRL_CNF0);
    GPIOA->CRL |=  (GPIO_CRL_MODE0_1 | GPIO_CRL_MODE0_0 | GPIO_CRL_CNF0_1);
    /* PA1 - TIM2_CH2 */
    GPIOA->CRL &= ~(GPIO_CRL_MODE1 | GPIO_CRL_CNF1);
    GPIOA->CRL |=  (GPIO_CRL_MODE1_1 | GPIO_CRL_MODE1_0 | GPIO_CRL_CNF1_1);
    /* PA2 - TIM2_CH3 */
    GPIOA->CRL &= ~(GPIO_CRL_MODE2 | GPIO_CRL_CNF2);
    GPIOA->CRL |=  (GPIO_CRL_MODE2_1 | GPIO_CRL_MODE2_0 | GPIO_CRL_CNF2_1);

    /* ================= DEBUG ================= */
		/* PA3 - Debug Pin : sortie push-pull, 50 MHz */
    GPIOA->CRL &= ~(GPIO_CRL_MODE3 | GPIO_CRL_CNF3);
    GPIOA->CRL |=  (GPIO_CRL_MODE3_1 | GPIO_CRL_MODE3_0);  // MODE=11, CNF=00
    /* État initial à 0 */
    GPIOA->ODR &= (unsigned int)(~(1 << 3));
}

/**
 * @brief Initialise TIM3 pour la génération de PWM et l'interruption de mise à jour à 20 kHz.
 */
static void init_timer3_pwm(void){
		// Activation l'horloge TIM3
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;

    TIM3->PSC = TIM3_PSC_VALUE; // 0
    TIM3->ARR = TIM3_ARR_VALUE; // 3599

    TIM3->CR1 |= TIM_CR1_ARPE; // preload ARR
    TIM3->EGR |= TIM_EGR_UG; // forcer chargement

    /* PWM mode 1 sur CH1, CH2, CH3 */
    TIM3->CCMR1 &= ~TIM_CCMR1_OC1M;
    TIM3->CCMR1 |= (TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1); // OC1M = 110 (Mode PWM 1)
    TIM3->CCMR1 &= ~TIM_CCMR1_OC2M;  
    TIM3->CCMR1 |= (TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2M_1); // OC2M = 110 (Mode PWM 1)
    TIM3->CCMR2 &= ~TIM_CCMR2_OC3M;     
    TIM3->CCMR2 |= (TIM_CCMR2_OC3M_2 | TIM_CCMR2_OC3M_1); // OC3M = 110 (Mode PWM 1)
    
    TIM3->CCMR1 |= TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE; // Activer le Preload pour OC1 et OC2
    TIM3->CCMR2 |= TIM_CCMR2_OC3PE; // Activer le Preload pour OC3
		
		// Configurer le registre de capture/comparaison (CCR)
    TIM3->CCR1 = TIM3_ARR_VALUE / 2; // Démarrage à 50%
    TIM3->CCR2 = TIM3_ARR_VALUE / 2; // Démarrage à 50%
    TIM3->CCR3 = TIM3_ARR_VALUE / 2; // Démarrage à 50%

		// Activer l'interruption de mise à jour (UIE) et le NVIC
    TIM3->DIER |= TIM_DIER_UIE;
    NVIC_EnableIRQ(TIM3_IRQn);

		// Activer la sortie PWM et le compteur
    TIM3->CCER |= TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E; // Activer la sortie PWM pour CH1, CH2, CH3
    TIM3->CR1  |= TIM_CR1_CEN; // Activer le compteur
}

/**
 * @brief Initialise TIM4 pour la génération de PWM et l'interruption de mise à jour à 20 kHz.
 */
static void init_timer4_pwm(void){
    RCC->APB1ENR |= RCC_APB1ENR_TIM4EN; // Activer l'horloge TIM4

    TIM4->PSC = TIM3_PSC_VALUE; // 0
    TIM4->ARR = TIM3_ARR_VALUE; // 3599

    TIM4->CR1 |= TIM_CR1_ARPE; // preload ARR
    TIM4->EGR |= TIM_EGR_UG; // forcer chargement

    /* PWM mode 1 sur CH1, CH2, CH3 */
    TIM4->CCMR1 |= (TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1);
    TIM4->CCMR1 |= (TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2M_1);
    TIM4->CCMR2 |= (TIM_CCMR2_OC3M_2 | TIM_CCMR2_OC3M_1);

    TIM4->CCMR1 |= TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE; // Activer le Preload pour OC1 et OC2
    TIM4->CCMR2 |= TIM_CCMR2_OC3PE; // Activer le Preload pour OC3

    // Activer la sortie PWM et le compteur
    TIM4->CCER |= TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E;

    // Configurer le registre de capture/comparaison (CCR)
    TIM4->CCR1 = TIM4->CCR2 = TIM4->CCR3 = TIM3_ARR_VALUE / 2;

    // Activer l'interruption de mise à jour (UIE) et le NVIC
    TIM4->DIER |= TIM_DIER_UIE;
    NVIC_EnableIRQ(TIM4_IRQn);

    TIM4->CNT = TIM4->ARR / 2; // Décalage de 180°
    TIM4->CR1 |= TIM_CR1_CEN; // Activer le compteur
}

/**
 * @brief Initialise TIM1 pour la génération de PWM et l'interruption de mise à jour à 20 kHz.
 */
static void init_timer1_pwm(void){
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;

    TIM1->PSC = TIM3_PSC_VALUE;
    TIM1->ARR = TIM3_ARR_VALUE;

    TIM1->CR1 |= TIM_CR1_ARPE;
    TIM1->EGR |= TIM_EGR_UG;

    /* PWM mode 1 */
    TIM1->CCMR1 |= (TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1);
    TIM1->CCMR1 |= (TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2M_1);
    TIM1->CCMR2 |= (TIM_CCMR2_OC3M_2 | TIM_CCMR2_OC3M_1);

    TIM1->CCMR1 |= TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE;
    TIM1->CCMR2 |= TIM_CCMR2_OC3PE;

    TIM1->CCER |= TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E;

    TIM1->CCR1 = TIM1->CCR2 = TIM1->CCR3 = TIM3_ARR_VALUE / 2;

    TIM1->DIER |= TIM_DIER_UIE;
    NVIC_EnableIRQ(TIM1_UP_IRQn);

    /* Obligatoire pour TIM1 */
    TIM1->BDTR |= TIM_BDTR_MOE;

    TIM1->CR1 |= TIM_CR1_CEN;
}

/**
 * @brief Initialise TIM2 pour la génération de PWM et l'interruption de mise à jour à 20 kHz.
 */
static void init_timer2_pwm(void){
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;

    TIM2->PSC = TIM3_PSC_VALUE;
    TIM2->ARR = TIM3_ARR_VALUE;

    TIM2->CR1 |= TIM_CR1_ARPE;
    TIM2->EGR |= TIM_EGR_UG;

    TIM2->CCMR1 |= (TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1);
    TIM2->CCMR1 |= (TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2M_1);
    TIM2->CCMR2 |= (TIM_CCMR2_OC3M_2 | TIM_CCMR2_OC3M_1);

    TIM2->CCMR1 |= TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE;
    TIM2->CCMR2 |= TIM_CCMR2_OC3PE;

    TIM2->CCER |= TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E;

    TIM2->CCR1 = TIM2->CCR2 = TIM2->CCR3 = TIM3_ARR_VALUE / 2;

    TIM2->DIER |= TIM_DIER_UIE;
    NVIC_EnableIRQ(TIM2_IRQn);

    TIM2->CNT = TIM2->ARR / 4; // petit décalage
    TIM2->CR1 |= TIM_CR1_CEN;
}

/**
 * @brief Initialise USART3 pour la communication série avec PB10 en TX et PB11 en RX.
 */
static void init_usart3(void){
    /* 1. Activer les horloges */
    RCC->APB2ENR |= RCC_APB2ENR_IOPBEN;   // GPIOB
    RCC->APB1ENR |= RCC_APB1ENR_USART3EN; // USART3

    /* 2. Configuration GPIO */
    /* PB10 : TX (AF Push-Pull, 50 MHz) */
    GPIOB->CRH &= ~(GPIO_CRH_MODE10 | GPIO_CRH_CNF10);
    GPIOB->CRH |=  (GPIO_CRH_MODE10_1 | GPIO_CRH_MODE10_0 | GPIO_CRH_CNF10_1);

    /* PB11 : RX (Input floating) */
    GPIOB->CRH &= ~(GPIO_CRH_MODE11 | GPIO_CRH_CNF11);
    GPIOB->CRH |=  (GPIO_CRH_CNF11_0);

    /* 3. Configuration USART */
    USART3->CR1 = 0;
    USART3->CR2 = 0;
    USART3->CR3 = 0; 

    /* Baudrate */
    uint32_t pclk1 = 36000000; // APB1 = 36 MHz (STM32F103 standard)
    USART3->BRR = (uint16_t)(pclk1 / bdr);

    /* RX interrupt enable */
    USART3->CR1 |= USART_CR1_RXNEIE;

    /* Enable USART, RX, TX */
    USART3->CR1 |= USART_CR1_UE | USART_CR1_RE | USART_CR1_TE;

    /* 4. NVIC */
    NVIC_EnableIRQ(USART3_IRQn);
}

/**
 * @brief Calcul du sinus interpolé à partir de l'index de base et de la fraction.
 */
static inline uint16_t interp_sin(uint32_t base_index, uint32_t frac, motor_ctrl_t *m){
    int32_t s0 = tab_sin[base_index];
    int32_t s1 = tab_sin[base_index + 1];

    // Ajustement progressif de l'amplitude vers amplitude_serie
    if(m->amplitude == m->amplitude_serie){
        m->cpt_step_amp = 0;
    } else { // m->amplitude != m->amplitude_serie
        m->cpt_step_amp++;
        if((m->cpt_step_amp > 12) && (m->cpt_step_amp < 14)){ // ajustement tous les 5 appels (~0.25 ms à 20 kHz)
            if(m->amplitude > m->amplitude_serie){
                m->amplitude--;
            } else { // m->amplitude < m->amplitude_serie
                m->amplitude++;
            }
        }
				if(m->cpt_step_amp == 15) m->cpt_step_amp = 0;
    }

    int32_t pwm = ((((s1 * (int32_t)frac + s0 * ((int32_t)VIRGULE_MAX - (int32_t)frac)) >> POWER_P) * (int32_t)m->amplitude) >> 14) + 1800;
    if (pwm > TIM3_ARR_VALUE) pwm = TIM3_ARR_VALUE; // 3599 max
    if (pwm < 0) pwm = 0;

    return (uint16_t)pwm;
}

/**
 * @brief Mise à jour PWM.
 *        Appelée à 20 kHz dans l'ISR.
 */
static void motor_update_pwm(motor_ctrl_t *m){
    if (m->freq_hz != m->freq_hz_serie) {
        if(m->freq_hz > m->freq_hz_serie)
            m->freq_hz -= (uint32_t)(0.00075*4096);
        else
            m->freq_hz += (uint32_t)(0.00075*4096);
        motor_update_phase_step(m);
    }
    /* ----------- Mise à jour phase ----------- */
    if (m->direction) {
        m->phase_acc += m->phase_step;
        if (m->phase_acc >= PHASE_MAX)
            m->phase_acc -= PHASE_MAX;
    } else {
        if (m->phase_acc >= m->phase_step)
            m->phase_acc -= m->phase_step;
        else
            m->phase_acc += PHASE_MAX - m->phase_step;
    }

    /* ----------- Index + fraction ----------- */
    uint32_t index = m->phase_acc >> POWER_P;
    uint32_t frac  = m->phase_acc & (VIRGULE_MAX - 1);

    /* ----------- Phase A (0°) ----------- */
    uint32_t idx_a = index;
    uint16_t pwm_a = interp_sin(idx_a, frac, m);

    /* ----------- Phase B (120°) ----------- */
    uint32_t idx_b = index + PHASE_OFFSET_120;
    if (idx_b >= NUM_SIN_POINTS) idx_b -= NUM_SIN_POINTS;
    uint16_t pwm_b = interp_sin(idx_b, frac, m);

    /* ----------- Phase C (240°) ----------- */
    uint32_t idx_c = index + PHASE_OFFSET_240;
    if (idx_c >= NUM_SIN_POINTS) idx_c -= NUM_SIN_POINTS;
    uint16_t pwm_c = interp_sin(idx_c, frac, m);

    /* ----------- Mise à jour PWM ----------- */
    *m->ccr1 = pwm_a;
    *m->ccr2 = pwm_b;
    *m->ccr3 = pwm_c;

    /* ----------- Debug ----------- */
    m->debug_a = pwm_a;
    m->debug_b = pwm_b;
    m->debug_c = pwm_c;
}

/**
 * @brief Gestionnaire d'interruption de mise à jour TIM3.
 * Appelée à 20 kHz pour mettre à jour la valeur du sinus PWM.
 */
void TIM3_IRQHandler(void){
    if (TIM3->SR & TIM_SR_UIF) {
				// Effacer le drapeau d'interruption de mise à jour
        TIM3->SR &= ~TIM_SR_UIF;
			  GPIOA->BSRR = (unsigned int)(1<<3); // DEBUG HIGH
        motor_update_pwm(&motor1); // Appeler la fonction de mise à jour du sinus
			  GPIOA->BSRR = (unsigned int)(1 << (3 + 16)); // DEBUG LOW
    }
}

/**
 * @brief Gestionnaire d'interruption de mise à jour TIM4.
 * Appelée à 20 kHz pour mettre à jour la valeur du sinus PWM.
 */
void TIM4_IRQHandler(void){
    if (TIM4->SR & TIM_SR_UIF) {
				// Effacer le drapeau d'interruption de mise à jour
        TIM4->SR &= ~TIM_SR_UIF;
			// GPIOA->ODR |= (unsigned int)(1<<1); // DEBUG HIGH
        motor_update_pwm(&motor2); // Appeler la fonction de mise à jour du sinus
			// GPIOA->ODR &= (unsigned int)(~(1<<1)); // DEBUG LOW
    }
}

/**
 * @brief Gestionnaire d'interruption de mise à jour TIM1.
 * Appelée à 20 kHz pour mettre à jour la valeur du sinus PWM.
 */
void TIM1_UP_IRQHandler(void){
    if (TIM1->SR & TIM_SR_UIF) {
        TIM1->SR &= ~TIM_SR_UIF;
        motor_update_pwm(&motor3);
    }
}

/**
 * @brief Gestionnaire d'interruption de mise à jour TIM2.
 * Appelée à 20 kHz pour mettre à jour la valeur du sinus PWM.
 */
void TIM2_IRQHandler(void){
    if (TIM2->SR & TIM_SR_UIF) {
        TIM2->SR &= ~TIM_SR_UIF;
        motor_update_pwm(&motor4);
    }
}

/**
 * @brief Gestionnaire d'interruption USART3.
 * Reçoit les commandes de vitesse pour les moteurs 1 et 2.
 */
void USART3_IRQHandler(void){
    if (USART3->SR & USART_SR_RXNE){
        uint8_t ch = (uint8_t)USART3->DR;

        /* ================= Détection HEADER ================= */
        if (ch & 0x80){
            mae_state = 0;
            vit19_16  = 0;
            ampH = 0;
            ampL = 0;
            vitH = 0;
            vitL = 0;

            /* Sélection moteur (bits 5..4) */
            target_motor = (ch >> 4) & 0x03;

            /* Direction (bit 6) */
            target_dir = (ch & 0x40) ? true : false;

            /* MSB cachés */
            header_msb = ch & 0x0F;

            vit19_16 = (header_msb & 0x08) ? 8 : 0;  // vit[19]
            ampL = (header_msb & 0x04) ? 128 : 0;
            vitH = (header_msb & 0x02) ? 128 : 0;
            vitL = (header_msb & 0x01) ? 128 : 0;

            return;
        }

        /* ================= Machine à états ================= */
        switch (mae_state){
            case 0: /* AmpH */
                vit19_16 += (ch >> 4) & 0x07; // bits 19..16 de Vitesse
                ampH = ch & 0x0F;
                mae_state++;
                break;

            case 1: /* AmpL */
                ampL += ch;
                mae_state++;
                break;

            case 2: /* VitH */
                vitH += ch;
                mae_state++;
                break;

            case 3: /* VitL */
                vitL += ch;
                mae_state++;

                /* ================= Reconstruction ================= */
                uint16_t amplitude = (uint16_t)((uint16_t)ampH << 8) | ampL;
                uint32_t freq      = (uint32_t)((uint32_t)vit19_16 << 16) | ((uint32_t)vitH << 8) | vitL;

                if (target_motor < 4){
                    motor_ctrl_t *m = motor_table[target_motor];

                    /* Direction */
                    m->direction = target_dir;

                    /* Amplitude (bornée sécurité) */
                    if (amplitude <= 1800 && amplitude != m->amplitude_serie){
                        m->amplitude_serie = amplitude;
                        m->cpt_step_amp = 0;
                    }

                    /* Fréquence */
                    if (freq != m->freq_hz_serie){
                        m->freq_hz_serie = freq;
                    }
                }

                mae_state = 0;
                break;

            default:
                mae_state = 0;
                break;
        }
    }
}

int main(void){
    init_gpio_pwm();
    init_timer3_pwm();
    init_timer4_pwm();
    init_timer1_pwm();
    init_timer2_pwm();
    init_usart3();

    motor_update_phase_step(&motor1);
    motor_update_phase_step(&motor2);
    motor_update_phase_step(&motor3);
    motor_update_phase_step(&motor4);
		
	  debug_freq1 = motor1.freq_hz;
		debug_freq2 = motor2.freq_hz;
		debug_freq3 = motor3.freq_hz;
		debug_freq4 = motor4.freq_hz;
	
    while (1) {
        /*motor1.amplitude_serie = 800;
        motor2.amplitude_serie = 1200;
        motor3.amplitude_serie = 1600;
        motor4.amplitude_serie = 600;*/
    }
}
