/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "global.h"
#include "led_driver.h"
#include "esc_driver.h"
#include "remote_driver.h"
#include "security.h"
#include "debug.h"
#include "icm42688_driver.h"
#include "config.h"
#include "accel_calib.h"
#include "motor_test.h"
#include "esc_calib.h"
#include "fast_loop.h"
#include "blackbox.h"
#include "battery.h"
#include "buzzer.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* Période de la slow loop provisoire (RC, armement, calibration accel) : 2 ms → 500 Hz */
#define SLOW_LOOP_PERIOD_MS   2U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* Cadenceur basé sur get_ms() : renvoie true quand period_ms se sont écoulées
 * depuis le dernier passage, et met dans *dt_s le temps RÉELLEMENT écoulé (en
 * secondes : plus que period_ms si la boucle a pris du retard, ex. print debug).
 * La soustraction non signée reste juste au débordement de ms_counter (~49 jours). */
static bool period_elapsed(uint32_t *last_ms, uint32_t period_ms, float *dt_s)
{
  uint32_t now     = get_ms();
  uint32_t elapsed = now - *last_ms;
  if (elapsed < period_ms) return false;
  *last_ms = now;
  *dt_s    = (float)elapsed * 1e-3f;
  return true;
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_SYSCFG);
  LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_PWR);

  /* System interrupt init*/
  NVIC_SetPriorityGrouping(NVIC_PRIORITYGROUP_4);

  /* SysTick_IRQn interrupt configuration */
  NVIC_SetPriority(SysTick_IRQn, NVIC_EncodePriority(NVIC_GetPriorityGrouping(),15, 0));

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* LL_Init1msTick() (dans SystemClock_Config) démarre le SysTick à 1 ms mais SANS
   * son interruption (CTRL = CLKSOURCE | ENABLE, pas de TICKINT) : en LL pur, le
   * SysTick ne sert qu'au polling de LL_mDelay. Sans cette ligne, SysTick_Handler
   * ne tourne jamais → ms_counter reste à 0 → get_ms() = 0 → la slow loop, le
   * failsafe RC, la resynchro CRSF et la calibration accel sont tous figés.
   * Compatible avec LL_mDelay : il teste COUNTFLAG, que l'ISR ne touche pas.
   * Priorité 15 (la plus basse), réglée plus haut par CubeMX. */
  LL_SYSTICK_EnableIT();

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_SPI1_Init();
  MX_TIM8_Init();
  MX_UART5_Init();
  MX_USART2_UART_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_SPI2_Init();
  /* USER CODE BEGIN 2 */

  /* ── Séquence de boot applicative (ordre important) ──────────────────────
   * 1. ESC_Init        : TIM8 en one-pulse, sorties M1..M4 armées à l'ARRÊT, en premier.
   *                      N'émet rien : les impulsions partent avec la fast loop (après
   *                      ICM42688_Init), les ESC s'arment alors ("bips"). Ne fait jamais
   *                      tourner un moteur.
   * 2. Remote_Init     : démarre la réception CRSF (DMA + IRQ IDLE USART2). Non bloquant :
   *                      ne fait PAS attendre la radio, les trames arrivent ensuite en tâche de fond.
   * 3. Config_Load     : lit la config sauvegardée (flash secteur 11) → g_config.
   *    Blackbox_Init   : flash W25Q128 (SPI2) reconnue, fin des données retrouvée (~3 ms).
   *    Battery_Init    : active l'ADC1 (V_BAT sur PC5 + VREFINT), non bloquant.
   *    FastLoop_Init   : compteur de cycles DWT, avant les premières IRQ DMA de l'ICM.
   * 4. ICM42688_Init   : config IMU + self-test + calibration GYRO automatique (BLOQUANT
   *                      quelques secondes, drone IMMOBILE requis), puis lance la lecture DMA (ICM42688_ODR_HZ = 1 kHz).
   * 5. AccelCal_Init   : applique la calibration ACCEL sauvegardée (ne lance aucune calibration).
   * 6. Boucle          : slow loop ~500 Hz (batterie, RC, armement sur SF, test moteurs par SD,
   *                      calibration accel par SA+SD gaz bas, calibration ESC par SA+SD
   *                      gaz haut) ; à chaque tour, blackbox (session = armé ou calibration
   *                      ESC, vidage du tampon vers la flash, dump / effacement à la radio) ;
   *                      puis prints debug dans le temps libre.
   *    La boucle rapide 1 kHz (fast_loop.c) tourne, elle, dans l'IRQ DMA de l'ICM, et
   *    émet l'impulsion ESC à chaque itération.
   *
   * Aucune calibration ESC au boot : elle se fait volontairement à la radio, HÉLICES
   * DÉMONTÉES (esc_calib.c). */

  Buzzer_Init();          /* PC13 au repos selon la polarité du module (buzzer.h) */

  ESC_Init();             /* sorties armées à l'arrêt, n'émet rien, sans risque */

  Remote_Init();

  Config_Load();          /* config persistante (flash secteur 11) → g_config */

  Blackbox_Init();        /* flash SPI2 : avant la fast loop qui produit les trames */

  Battery_Init();         /* ADC1 : tension batterie (pont 100k/10k sur PC5) + VREFINT */

  FastLoop_Init();         /* DWT : dt réel et budget CPU de la boucle rapide */
  ICM42688_Init();
  AccelCal_Init();        /* applique la calibration accel sauvegardée, s'il y en a une */

  uint32_t slow_last_ms = get_ms();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    /* Slow loop provisoire ~500 Hz. La fast loop / PID tourne à 1 kHz dans
     * l'ISR, cadencée par le DRDY de l'ICM. */
    float slow_dt;
    if (period_elapsed(&slow_last_ms, SLOW_LOOP_PERIOD_MS, &slow_dt)) {
      Battery_Process(slow_dt);  /* tension batterie, éléments, alarmes (AVANT Security_Process) */
      Remote_Process(slow_dt);   /* RC : canaux, axes, failsafe */
      Security_Process();        /* armement / désarmement, APRÈS Remote_Process */
      MotorTest_Process();       /* test moteurs (armé + SD), HÉLICES DÉMONTÉES */
      EscCal_Process();          /* calibration ESC (désarmé, gaz haut, SA+SD 2 s) */
      AccelCal_Process();        /* calibration accel (SA+SD 2 s) */
      Buzzer_Process();          /* motifs du buzzer (alarmes batterie) */
    }

    /* À chaque tour (pas seulement à 500 Hz) : le débit flash de la blackbox
     * en a besoin. */
    Blackbox_Process();          /* session, tampon → flash, dump / effacement (SC + SA / SD) */

    /* Temps libre : prints debug (bloquants mais préemptables par toutes les IRQ) */
    if (debug_imu)  ICM42688_Debug_Process();
    if (debug_loop) FastLoop_Debug_Process();
    if (debug_bat)  Battery_Debug_Process();
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  LL_FLASH_SetLatency(LL_FLASH_LATENCY_5);
  while(LL_FLASH_GetLatency()!= LL_FLASH_LATENCY_5)
  {
  }
  LL_PWR_SetRegulVoltageScaling(LL_PWR_REGU_VOLTAGE_SCALE1);
  LL_RCC_HSE_Enable();

   /* Wait till HSE is ready */
  while(LL_RCC_HSE_IsReady() != 1)
  {

  }
  LL_RCC_PLL_ConfigDomain_SYS(LL_RCC_PLLSOURCE_HSE, LL_RCC_PLLM_DIV_4, 168, LL_RCC_PLLP_DIV_2);
  LL_RCC_PLL_Enable();

   /* Wait till PLL is ready */
  while(LL_RCC_PLL_IsReady() != 1)
  {

  }
  while (LL_PWR_IsActiveFlag_VOS() == 0)
  {
  }
  LL_RCC_SetAHBPrescaler(LL_RCC_SYSCLK_DIV_1);
  LL_RCC_SetAPB1Prescaler(LL_RCC_APB1_DIV_4);
  LL_RCC_SetAPB2Prescaler(LL_RCC_APB2_DIV_2);
  LL_RCC_SetSysClkSource(LL_RCC_SYS_CLKSOURCE_PLL);

   /* Wait till System clock is ready */
  while(LL_RCC_GetSysClkSource() != LL_RCC_SYS_CLKSOURCE_STATUS_PLL)
  {

  }
  LL_Init1msTick(168000000);
  LL_SetSystemCoreClock(168000000);
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
