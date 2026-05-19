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
#include "usb_device.h"
#include "usbd_hid.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
#include "uart_cmd.h"
#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
extern USBD_HandleTypeDef hUsbDeviceFS;

typedef struct {
    uint8_t buttons;
    int8_t  x;
    int8_t  y;
    int8_t  wheel;
} Mouse_Report;

Mouse_Report myMouse = {0, 0, 0, 0};

/* xorshift32 PRNG state — seeded once in main() before any GetRandom() call */
static uint32_t prng_state = 0x9E3779B9u; /* fallback seed; replaced at runtime */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
// xorshift32: tiny, fast, no peripheral required. NOT cryptographic — good
// enough to randomize mouse jitter so motion looks organic.
static inline uint32_t xorshift32(void) {
    uint32_t x = prng_state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    prng_state = x;
    return x;
}

// Seed the PRNG from the DWT cycle counter (free-running CPU cycles) XOR'd
// with the current systick tick. DWT must already be enabled before calling.
static void SeedRandom(void) {
    uint32_t s = DWT->CYCCNT ^ HAL_GetTick() ^ 0xA3C59B71u;
    if (s == 0) s = 0x9E3779B9u; // xorshift mustn't be seeded with zero
    prng_state = s;
}

// Helper to get a random number in a range [min, max] inclusive
uint32_t GetRandom(uint32_t min, uint32_t max) {
    uint32_t val = xorshift32();
    return (val % (max - min + 1)) + min;
}

// Sine Ease-In-Out function for velocity scaling
float EaseInOut(float t) {
    return 0.5f * (1.0f - cosf(t * M_PI));
}

void MoveMouseHuman(int16_t targetX, int16_t targetY) {
    int16_t startX = 0, startY = 0;
    // Create a random control point for the Bezier curve (adds the "arc")
    int16_t controlX = (targetX / 2) + (int16_t)GetRandom(0, 40) - 20;
    int16_t controlY = (targetY / 2) + (int16_t)GetRandom(0, 40) - 20;

    float steps = GetRandom(30, 60); // Randomize number of steps for the trip
    float prevPosX = 0, prevPosY = 0;

    for (float i = 1; i <= steps; i++) {
        float t = i / steps;
        float easedT = EaseInOut(t); // Apply Fitts's Law easing

        // Quadratic Bezier Formula
        float currentPosX = (1 - easedT) * (1 - easedT) * startX +
                            2 * (1 - easedT) * easedT * controlX +
                            easedT * easedT * targetX;

        float currentPosY = (1 - easedT) * (1 - easedT) * startY +
                            2 * (1 - easedT) * easedT * controlY +
                            easedT * easedT * targetY;

        // Calculate relative movement (delta) for this step
        myMouse.x = (int8_t)(currentPosX - prevPosX);
        myMouse.y = (int8_t)(currentPosY - prevPosY);

        // Carry any buttons currently held via UART (D/U commands) so a
        // drag works: e.g. "D 1" then "H 200 100" then "U 1".
        myMouse.buttons = UartCmd_Buttons();

        // Add Micro-Jitter (random -1 to 1 shift)
        if (GetRandom(0, 10) > 8) {
            myMouse.x += (int8_t)GetRandom(0, 2) - 1;
            myMouse.y += (int8_t)GetRandom(0, 2) - 1;
        }

        // Send the report; retry while the IN endpoint is still busy with
        // the previous transfer so we don't drop steps under load.
        uint8_t send_status;
        do {
            send_status = USBD_HID_SendReport(&hUsbDeviceFS, (uint8_t*)&myMouse, sizeof(myMouse));
            if (send_status == USBD_BUSY) {
                HAL_Delay(1);
            }
        } while (send_status == USBD_BUSY);

        prevPosX = currentPosX;
        prevPosY = currentPosY;

        // Random delay (8ms to 14ms) to break standard polling patterns
        HAL_Delay(GetRandom(8, 14));
    }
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
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */
  /* Enable the DWT cycle counter so we can use it to seed the PRNG.
   * DWT->CYCCNT runs at SYSCLK (96 MHz) and gives us a non-deterministic
   * value at the moment of seeding because USB enumeration above takes
   * a variable number of cycles. */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
  SeedRandom();

  /* Bring up USART1 (PA9 TX / PA10 RX, 115200 8N1) for the remote command
   * interface. Safe to call before USB enumerates — the parser only fires
   * HID reports once we drop into the main loop below. */
  UartCmd_Init();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  /* Wait for the USB host to enumerate and configure us before we send
   * any HID reports — reports sent before this point are lost. */
  while (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) {
      HAL_Delay(10);
  }
  /* Brief settle delay after enumeration so the OS finishes binding the HID
   * driver before we start moving the cursor. */
  HAL_Delay(1500);

  /* Direction toggle so the cursor bounces back and forth instead of
   * walking off the right side of the screen forever. */
  int8_t   direction        = 1;
  uint32_t last_auto_tick   = HAL_GetTick();
  uint32_t next_auto_delay  = GetRandom(700, 1500);

  while (1)
  {
      /* Pump the UART command parser. Commands fire HID reports inline
       * (M, L, R, C, D, U, Z, W) or invoke MoveMouseHuman (H). */
      UartCmd_Poll();

      /* Reprint the welcome banner every ~1.5 s until the host says
       * something — so opening PuTTY mid-session shows a prompt without
       * needing to reset the board. */
      UartCmd_Announce();

      /* PA0 button (active-low) — manual demo trigger; same behaviour
       * as before remote control existed. */
      if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_RESET) {
          MoveMouseHuman(300 * direction, 100 * direction);
          direction = -direction;
          HAL_Delay(1000);
          continue;
      }

      /* Autowalk demo. OFF after reset — enable from the host with the
       * 'A' command. Uses a non-blocking pacer so UART stays responsive. */
      if (UartCmd_AutoWalkEnabled()) {
          uint32_t now = HAL_GetTick();
          if ((now - last_auto_tick) >= next_auto_delay) {
              int16_t dx = (int16_t)GetRandom(120, 260) * direction;
              int16_t dy = (int16_t)GetRandom(40, 120) * direction;
              MoveMouseHuman(dx, dy);
              direction = -direction;
              last_auto_tick   = HAL_GetTick();
              next_auto_delay  = GetRandom(700, 1500);
          }
      }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 192;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* Configure PA0 as input with pull-up for trigger button (active-low) */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  /* USER CODE END MX_GPIO_Init_2 */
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
