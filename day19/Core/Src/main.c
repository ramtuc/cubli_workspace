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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// --- ICM-42688-P レジスタ（User Bank 0） ---
#define REG_DEVICE_CONFIG  0x11   // bit0: ソフトリセット
#define REG_ACCEL_DATA_X1  0x1F   // 加速度 X 上位バイト（ここから 12 バイト連続）
#define REG_PWR_MGMT0      0x4E   // 電源モード設定
#define REG_WHO_AM_I       0x75   // デバイス ID（ICM-42688-P は 0x47）

// --- CS ピン（PB12。CubeMX のラベル IMU_CS） ---
#define IMU_CS_PORT  IMU_CS_GPIO_Port
#define IMU_CS_PIN   IMU_CS_Pin

// --- カルマンフィルタ ---
#define KALMAN_DT  0.01f   // サンプリング周期 [s]（HAL_Delay(10) に合わせた仮定値）
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef hlpuart1;

SPI_HandleTypeDef hspi1;

/* USER CODE BEGIN PV */
// ジャイロのゼロ点オフセット [dps]
float gyro_offset_x = 0.0f;
float gyro_offset_y = 0.0f;
float gyro_offset_z = 0.0f;

// カルマンフィルタ構造体
typedef struct {
    float Q_angle;   // 角度のプロセスノイズ分散
    float Q_bias;    // ジャイロバイアスのプロセスノイズ分散
    float R_measure; // 加速度センサの観測ノイズ分散

    float angle;     // 出力：推定した角度
    float bias;      // 出力：推定したジャイロバイアス
    float P[2][2];   // 誤差共分散行列
} Kalman_t;

Kalman_t kalmanY;              // ピッチ角（Y 軸まわり）用
float gyro_angle_only = 0.0f;  // 比較用：ジャイロの単純積分
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_LPUART1_UART_Init(void);
static void MX_SPI1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
// printf の出力先を LPUART1 にする
int _write(int file, char *ptr, int len) {
  HAL_UART_Transmit(&hlpuart1, (uint8_t *)ptr, len, 100);
  return len;
}

// 1 バイト読み出し
uint8_t SPI_Read(uint8_t reg)
{
    uint8_t tx_data[2] = { reg | 0x80, 0x00 };   // Read フラグ + ダミー
    uint8_t rx_data[2];

    HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS_PIN, GPIO_PIN_RESET);
    for (volatile int d = 0; d < 200; d++) { __NOP(); }   // CS を下げたあとの待ち

    HAL_SPI_TransmitReceive(&hspi1, tx_data, rx_data, 2, 100);

    HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS_PIN, GPIO_PIN_SET);

    return rx_data[1];   // 1 バイト目はアドレス送信中に返る無効なデータ
}

// バースト読み出し（複数バイトを一度に読む）
// reg: 先頭アドレス, data: 格納先, size: 読むバイト数
void SPI_Read_Burst(uint8_t reg, uint8_t *data, uint16_t size)
{
    // 送信: [アドレス] + [ダミー × size]
    // 受信: [無効データ] + [欲しいデータ × size]
    uint8_t tx_buf[20] = {0};
    uint8_t rx_buf[20] = {0};

    if (size > 19) return;          // バッファオーバーフロー防止

    tx_buf[0] = reg | 0x80;         // Read フラグ

    HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS_PIN, GPIO_PIN_RESET);
    HAL_SPI_TransmitReceive(&hspi1, tx_buf, rx_buf, size + 1, 100);
    HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS_PIN, GPIO_PIN_SET);

    memcpy(data, &rx_buf[1], size); // 2 バイト目以降がデータ
}

// ジャイロのゼロ点キャリブレーション（静止状態で 200 サンプル平均）
void Calibrate_Gyro(void)
{
    printf("Calibrating Gyro... Don't move!\r\n");

    float sum_x = 0, sum_y = 0, sum_z = 0;
    const int samples = 200;
    uint8_t raw_data[12];

    for (int i = 0; i < samples; i++) {
        SPI_Read_Burst(REG_ACCEL_DATA_X1, raw_data, 12);

        // ジャイロは 7 バイト目（オフセット 6）から
        int16_t g_x_raw = (int16_t)((raw_data[6]  << 8) | raw_data[7]);
        int16_t g_y_raw = (int16_t)((raw_data[8]  << 8) | raw_data[9]);
        int16_t g_z_raw = (int16_t)((raw_data[10] << 8) | raw_data[11]);

        // dps 変換（±2000 dps = 16.4 LSB/dps）
        sum_x += (float)g_x_raw / 16.4f;
        sum_y += (float)g_y_raw / 16.4f;
        sum_z += (float)g_z_raw / 16.4f;

        HAL_Delay(10);
    }

    gyro_offset_x = sum_x / samples;
    gyro_offset_y = sum_y / samples;
    gyro_offset_z = sum_z / samples;

    printf("Done! Offset X:%.2f Y:%.2f Z:%.2f\r\n",
           gyro_offset_x, gyro_offset_y, gyro_offset_z);
}

// カルマンフィルタの初期化
void Kalman_Init(Kalman_t *kalman)
{
    kalman->Q_angle   = 0.001f;
    kalman->Q_bias    = 0.003f;
    kalman->R_measure = 0.03f;

    kalman->angle = 0.0f;
    kalman->bias  = 0.0f;

    kalman->P[0][0] = 0.0f;
    kalman->P[0][1] = 0.0f;
    kalman->P[1][0] = 0.0f;
    kalman->P[1][1] = 0.0f;
}

// カルマンフィルタの更新
// newAngle: 加速度センサから求めた角度 [deg]
// newRate:  ジャイロの角速度 [deg/s]
// dt:       サンプリング周期 [s]
float Kalman_getAngle(Kalman_t *kalman, float newAngle, float newRate, float dt)
{
    /* --- 1. 予測ステップ（Time Update） --- */

    // 状態の予測：バイアスを引いた角速度を積分する
    float rate = newRate - kalman->bias;
    kalman->angle += rate * dt;

    // 誤差共分散行列 P の予測（F = [1, -dt; 0, 1] で展開）
    kalman->P[0][0] += dt * (dt * kalman->P[1][1] - kalman->P[0][1] - kalman->P[1][0] + kalman->Q_angle);
    kalman->P[0][1] -= dt * kalman->P[1][1];
    kalman->P[1][0] -= dt * kalman->P[1][1];
    kalman->P[1][1] += kalman->Q_bias * dt;

    /* --- 2. 更新ステップ（Measurement Update） --- */

    // 残差共分散（H = [1, 0] なのでスカラー）
    float S = kalman->P[0][0] + kalman->R_measure;

    // カルマンゲイン
    float K[2];
    K[0] = kalman->P[0][0] / S;
    K[1] = kalman->P[1][0] / S;

    // 観測残差：加速度の角度と予測した角度の差
    float y = newAngle - kalman->angle;

    // 状態の更新
    kalman->angle += K[0] * y;
    kalman->bias  += K[1] * y;

    // 誤差共分散行列 P の更新：P = (I - K H) P
    float P00_temp = kalman->P[0][0];
    float P01_temp = kalman->P[0][1];

    kalman->P[0][0] -= K[0] * P00_temp;
    kalman->P[0][1] -= K[0] * P01_temp;
    kalman->P[1][0] -= K[1] * P00_temp;
    kalman->P[1][1] -= K[1] * P01_temp;

    return kalman->angle;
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
  MX_LPUART1_UART_Init();
  MX_SPI1_Init();
  /* USER CODE BEGIN 2 */
  printf("\r\n=== Day 19: 1-Axis Kalman Filter ===\r\n");
  HAL_Delay(100);

  // 1. ソフトリセット
  uint8_t reset_cmd[2] = { REG_DEVICE_CONFIG, 0x01 };
  HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS_PIN, GPIO_PIN_RESET);
  HAL_SPI_Transmit(&hspi1, reset_cmd, 2, 100);
  HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS_PIN, GPIO_PIN_SET);
  HAL_Delay(100);

  // 2. ID 確認
  uint8_t whoami = SPI_Read(REG_WHO_AM_I);
  printf("WHO_AM_I = 0x%02X\r\n", whoami);

  if (whoami == 0x47 || whoami == 0x4C) {
      printf(">> ID OK! Sensor Found.\r\n");

      // 3. センサ起動（PWR_MGMT0 = 0x0F → Accel: Low Noise, Gyro: Low Noise）
      uint8_t wake_cmd[2] = { REG_PWR_MGMT0, 0x0F };
      HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS_PIN, GPIO_PIN_RESET);
      HAL_SPI_Transmit(&hspi1, wake_cmd, 2, 100);
      HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS_PIN, GPIO_PIN_SET);
      HAL_Delay(50);

      // 4. キャリブレーション
      Calibrate_Gyro();

      // 5. カルマンフィルタの初期化
      Kalman_Init(&kalmanY);
      printf("Kalman Filter Ready.\r\n");
      printf("ACC,GYRO_ONLY,KALMAN\r\n");   // CSV ヘッダ
  } else {
      printf(">> ID Mismatch or Communication Error.\r\n");
      Error_Handler();   // ここで停止
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* --- 1. 6 軸データ一括取得（Burst Read） --- */
    uint8_t raw[12];
    SPI_Read_Burst(REG_ACCEL_DATA_X1, raw, 12);

    /* --- 2. データの結合（Big Endian） --- */
    int16_t ax_raw = (int16_t)((raw[0]  << 8) | raw[1]);
    int16_t ay_raw = (int16_t)((raw[2]  << 8) | raw[3]);
    int16_t az_raw = (int16_t)((raw[4]  << 8) | raw[5]);
    int16_t gx_raw = (int16_t)((raw[6]  << 8) | raw[7]);
    int16_t gy_raw = (int16_t)((raw[8]  << 8) | raw[9]);
    int16_t gz_raw = (int16_t)((raw[10] << 8) | raw[11]);

    /* --- 3. 物理量への変換 --- */
    float ax_g = (float)ax_raw / 2048.0f;          // ±16 g → 2048 LSB/g
    float ay_g = (float)ay_raw / 2048.0f;
    float az_g = (float)az_raw / 2048.0f;

    float gx_dps = ((float)gx_raw / 16.4f) - gyro_offset_x;   // ±2000 dps → 16.4 LSB/dps
    float gy_dps = ((float)gy_raw / 16.4f) - gyro_offset_y;
    float gz_dps = ((float)gz_raw / 16.4f) - gyro_offset_z;

    (void)gx_dps;   // 本日はピッチ（Y 軸）だけを使う
    (void)gz_dps;

    /* --- 4. 加速度から求めたピッチ角 --- */
    // ※座標の定義によって正負が変わる。必要に応じて符号を反転する
    float acc_pitch = atan2(-ax_g, sqrt(ay_g * ay_g + az_g * az_g)) * 180.0f / 3.14159f;

    /* --- 5. 比較用：ジャイロだけを積分した角度 --- */
    gyro_angle_only += gy_dps * KALMAN_DT;

    /* --- 6. カルマンフィルタ --- */
    float kalman_pitch = Kalman_getAngle(&kalmanY, acc_pitch, gy_dps, KALMAN_DT);

    /* --- 7. 出力（CSV: ACC, GYRO_ONLY, KALMAN） --- */
    printf("%.2f,%.2f,%.2f\r\n", acc_pitch, gyro_angle_only, kalman_pitch);

    HAL_Delay(10);   // 更新周期の調整（実際の周期は処理時間の分だけ長くなる）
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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief LPUART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_LPUART1_UART_Init(void)
{

  /* USER CODE BEGIN LPUART1_Init 0 */

  /* USER CODE END LPUART1_Init 0 */

  /* USER CODE BEGIN LPUART1_Init 1 */

  /* USER CODE END LPUART1_Init 1 */
  hlpuart1.Instance = LPUART1;
  hlpuart1.Init.BaudRate = 115200;
  hlpuart1.Init.WordLength = UART_WORDLENGTH_8B;
  hlpuart1.Init.StopBits = UART_STOPBITS_1;
  hlpuart1.Init.Parity = UART_PARITY_NONE;
  hlpuart1.Init.Mode = UART_MODE_TX_RX;
  hlpuart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  hlpuart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  hlpuart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  hlpuart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&hlpuart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&hlpuart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN LPUART1_Init 2 */

  /* USER CODE END LPUART1_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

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
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : IMU_CS_Pin */
  GPIO_InitStruct.Pin = IMU_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(IMU_CS_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

/* USER CODE BEGIN MX_GPIO_Init_2 */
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

#ifdef  USE_FULL_ASSERT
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
