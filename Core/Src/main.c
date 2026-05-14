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
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "oled.h"
#include "oledfont.h"
#include "mpu6050.h"
#include "max30102.h"
#include "algorithm.h"
#include "hc05.h"
#include "ui.h"
#include "key.h"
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

/* Sensor instances */
static MPU6050_Raw     mpuRaw;
static MPU6050_Data    mpuData;
static MPU6050_Result  mpuResult;
static MAX30102_FIFO   maxFifo;
static HRSpO2_Detector hrDetector;

/* UI data */
static UIData uiData;

/* Timing */
static uint32_t lastMpuRead      = 0;
static uint32_t lastMaxRead      = 0;
static uint32_t lastKeyScan      = 0;
static uint32_t lastUiUpdate     = 0;
static uint32_t lastBtSend       = 0;
static uint32_t lastMpuTimestamp = 0;

/* Flags */
static uint8_t mpuReady    = 0;
static uint8_t maxReady    = 0;
static uint8_t btAutoSend  = 1;

/* Filters for MAX30102 */
static DCFilter     dcFilterIR, dcFilterRed;
static MAFilter     maFilterIR, maFilterRed;
static float        maBufIR[8], maBufRed[8];

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void Sensors_Init(void);
static void Task_MPU6050(void);
static void Task_MAX30102(void);
static void Task_Keys(void);
static void Task_BTAutoSend(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* ========================== SENSORS INIT ========================== */

static void Sensors_Init(void)
{
    /* --- OLED Display --- */
    OLED_Init();
    OLED_Clear();
    OLED_ShowString(0, 0, "Health Monitor", FONT_8X16);
    OLED_ShowString(0, 20, "Init sensors...", FONT_6X8);
    OLED_Refresh();

    /* --- MPU6050 --- */
    uint8_t mpuStat = MPU6050_Init();
    if (mpuStat == 0) {
        mpuReady = 1;
        OLED_ShowString(0, 30, "MPU6050: OK", FONT_6X8);
    } else {
        OLED_ShowString(0, 30, "MPU6050: FAIL", FONT_6X8);
    }
    OLED_Refresh();
    HAL_Delay(200);

    /* --- MAX30102 --- */
    uint8_t maxStat = MAX30102_Init();
    if (maxStat == 0) {
        maxReady = 1;
        OLED_ShowString(0, 40, "MAX30102: OK", FONT_6X8);
    } else {
        OLED_ShowString(0, 40, "MAX30102: FAIL", FONT_6X8);
    }
    OLED_Refresh();
    HAL_Delay(500);

    /* --- Signal processing filters for MAX30102 --- */
    DCFilter_Init(&dcFilterIR,  0.5f, 100.0f);
    DCFilter_Init(&dcFilterRed, 0.5f, 100.0f);
    MAFilter_Init(&maFilterIR,  maBufIR,  8);
    MAFilter_Init(&maFilterRed, maBufRed, 8);
    HRSpO2_Detector_Init(&hrDetector);

    /* --- HC-05 Bluetooth --- */
    HC05_Init();
    HC05_SendString("\r\n=== STM32 Health Monitor Ready ===\r\n");

    /* --- Keys & UI --- */
    KEY_Init();
    UI_Init();

    /* Initialize timing */
    lastBtSend       = HAL_GetTick();
    lastMpuTimestamp = HAL_GetTick();
    lastMpuRead      = HAL_GetTick();
    lastMaxRead      = HAL_GetTick();
    lastKeyScan      = HAL_GetTick();
    lastUiUpdate     = HAL_GetTick();

    /* Set initial UI data */
    memset(&uiData, 0, sizeof(uiData));
    uiData.btConnected = 1;
    uiData.heartRate   = 0;
    uiData.spo2        = 0;
    uiData.hrValid     = 0;
}

/* ========================== TASK HANDLERS ========================== */

/**
 * @brief  Read and process MPU6050 data at ~100Hz
 */
static void Task_MPU6050(void)
{
    if (!mpuReady) return;

    uint32_t now = HAL_GetTick();
    uint32_t dt = now - lastMpuTimestamp;

    MPU6050_ReadRaw(&mpuRaw);
    MPU6050_RawToData(&mpuRaw, &mpuData);
    MPU6050_GetAngles(&mpuData, &mpuResult, (float)dt * 0.001f);

    lastMpuTimestamp = now;

    uiData.pitch = mpuResult.pitch;
    uiData.roll  = mpuResult.roll;
    uiData.ax    = mpuResult.ax;
    uiData.ay    = mpuResult.ay;
    uiData.az    = mpuResult.az;
    uiData.gx    = mpuResult.gx;
    uiData.gy    = mpuResult.gy;
    uiData.gz    = mpuResult.gz;
    uiData.temp  = mpuResult.temp;
}

/**
 * @brief  Read and process MAX30102 data at ~50Hz
 */
static void Task_MAX30102(void)
{
    if (!maxReady) return;

    if (MAX30102_ReadFIFO(&maxFifo) != 0) return;

    uint32_t now = HAL_GetTick();

    for (uint8_t i = 0; i < maxFifo.count; i++) {
        float irSample  = (float)maxFifo.samples[i].ir;
        float redSample = (float)maxFifo.samples[i].red;

        float irFiltered  = DCFilter_Update(&dcFilterIR,  irSample);
        float redFiltered = DCFilter_Update(&dcFilterRed, redSample);

        irFiltered  = MAFilter_Update(&maFilterIR,  irFiltered);
        redFiltered = MAFilter_Update(&maFilterRed, redFiltered);

        HRSpO2_Detector_Update(&hrDetector, irSample, redSample, now);
    }

    uiData.heartRate = hrDetector.heartRate;
    uiData.spo2      = hrDetector.spo2;
    uiData.hrValid   = hrDetector.valid;
}

/**
 * @brief  Handle key input events
 */
static void Task_Keys(void)
{
    KeyEvent evt = KEY_Scan();

    switch (evt) {
    case KEY1_SHORT:
        UI_NextPage();
        break;

    case KEY2_SHORT:
        UI_PrevPage();
        break;

    case KEY3_SHORT:
        HC05_SendDataPacket(uiData.heartRate, uiData.spo2,
                            uiData.pitch, uiData.roll, uiData.temp,
                            uiData.ax, uiData.ay, uiData.az);
        uiData.lastBtSendTime = HAL_GetTick();
        break;

    case KEY4_SHORT:
        btAutoSend = !btAutoSend;
        if (btAutoSend) {
            HC05_SendString("Auto BT: ON\r\n");
        } else {
            HC05_SendString("Auto BT: OFF\r\n");
        }
        break;

    case KEY1_LONG:
        HRSpO2_Detector_Init(&hrDetector);
        break;

    case KEY2_LONG:
        if (mpuReady) {
            MPU6050_Init();
        }
        break;

    default:
        break;
    }
}

/**
 * @brief  Auto Bluetooth send every 20 seconds
 */
static void Task_BTAutoSend(void)
{
    if (!btAutoSend) return;

    uint32_t now = HAL_GetTick();
    if (now - lastBtSend >= 20000) {
        HC05_SendDataPacket(uiData.heartRate, uiData.spo2,
                            uiData.pitch, uiData.roll, uiData.temp,
                            uiData.ax, uiData.ay, uiData.az);
        lastBtSend = now;
        uiData.lastBtSendTime = now;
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
  MX_I2C1_Init();
  MX_USART1_UART_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */

  /* Init sensors and application modules */
  Sensors_Init();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    uint32_t now = HAL_GetTick();
    uiData.currentTime = now;

    /* 10ms tasks: MPU6050 (100Hz) */
    if (now - lastMpuRead >= 10) {
        Task_MPU6050();
        lastMpuRead = now;
    }

    /* 20ms tasks: Keys (50Hz) */
    if (now - lastKeyScan >= 20) {
        Task_Keys();
        lastKeyScan = now;
    }

    /* 20ms tasks: MAX30102 (~50Hz) */
    if (now - lastMaxRead >= 20) {
        Task_MAX30102();
        lastMaxRead = now;
    }

    /* 200ms tasks: UI update */
    if (now - lastUiUpdate >= 200) {
        UI_Update(&uiData);
        lastUiUpdate = now;
    }

    /* Auto Bluetooth send (checks internal 20s timer) */
    Task_BTAutoSend();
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }

  /* STM32F1 USART1 clock is automatically derived from PCLK2, no need for configuration */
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
  __disable_irq();
  while (1)
  {
    /* Toggle PC13 (built-in LED on BluePill) to indicate error */
    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
    for (volatile uint32_t i = 0; i < 500000; i++);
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
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
