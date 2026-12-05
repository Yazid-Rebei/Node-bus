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
I2C_HandleTypeDef hi2c3;

SPI_HandleTypeDef hspi4;
SPI_HandleTypeDef hspi5;

/* USER CODE BEGIN PV */
uint8_t btn_prev = 0;
uint16_t lux = 0, dist_mm = 0;
uint8_t  status = 0, thr_cm = 0;
uint32_t frames_ok = 0, frames_bad = 0;

uint8_t  tx[8], rx[8], prev[8];
uint32_t n = 0, ok_cnt = 0, err_cnt = 0;

volatile uint8_t who_am_i = 0;

volatile uint8_t i2c_found[8];   /* adresses trouvées pendant le scan */
volatile uint8_t i2c_count = 0;
uint8_t lcd_addr = 0x27;         /* sera remplacée par l'adresse trouvée */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI5_Init(void);
static void MX_I2C3_Init(void);
static void MX_SPI4_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

#define GYRO_CS_LOW()   HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, GPIO_PIN_RESET)
#define GYRO_CS_HIGH()  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, GPIO_PIN_SET)
#define LCD_BL  0x08
#define LCD_EN  0x04
#define LCD_RS  0x01

#define ESP_CS_LOW()   HAL_GPIO_WritePin(GPIOE, GPIO_PIN_4, GPIO_PIN_RESET)
#define ESP_CS_HIGH()  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_4, GPIO_PIN_SET)



static HAL_StatusTypeDef esp_transfer(void)
{
    ESP_CS_LOW();
    HAL_Delay(1);                                   /* marge entre CS et SCK */
    HAL_StatusTypeDef s = HAL_SPI_TransmitReceive(&hspi4, tx, rx, 8, 200);
    ESP_CS_HIGH();
    return s;
}
static void lcd_write4(uint8_t nibble, uint8_t rs)
{
    uint8_t d = (nibble & 0xF0) | LCD_BL | rs;
    uint8_t b[2] = { d | LCD_EN, d };          /* impulsion sur EN */
    HAL_I2C_Master_Transmit(&hi2c3, lcd_addr << 1, b, 2, 100);
}

static void lcd_send(uint8_t byte, uint8_t rs)
{
    lcd_write4(byte & 0xF0, rs);
    lcd_write4((byte << 4) & 0xF0, rs);
}

static void lcd_cmd(uint8_t c)
{
    lcd_send(c, 0);
    if (c < 4) HAL_Delay(2);                   /* clear et home sont lents */
}

static void lcd_init(void)
{
    HAL_Delay(50);
    lcd_write4(0x30, 0); HAL_Delay(5);
    lcd_write4(0x30, 0); HAL_Delay(1);
    lcd_write4(0x30, 0); HAL_Delay(1);
    lcd_write4(0x20, 0); HAL_Delay(1);         /* passage en mode 4 bits */
    lcd_cmd(0x28);                             /* 4 bits, 2 lignes, 5x8 */
    lcd_cmd(0x0C);                             /* affichage on, curseur off */
    lcd_cmd(0x01);                             /* effacer */
    lcd_cmd(0x06);                             /* curseur vers la droite */
}

static void lcd_print(uint8_t row, uint8_t col, const char *s)
{
    lcd_cmd(0x80 | (row ? 0x40 : 0x00) | col);
    while (*s) lcd_send((uint8_t)*s++, LCD_RS);
}

static void i2c_scan(void)
{
    i2c_count = 0;
    for (uint8_t a = 1; a < 128; a++)
    {
        if (HAL_I2C_IsDeviceReady(&hi2c3, a << 1, 1, 10) == HAL_OK && i2c_count < 8)
            i2c_found[i2c_count++] = a;
    }
}

uint8_t gyro_read_reg(uint8_t reg)
{
    uint8_t tx[2] = { reg | 0x80, 0x00 };   
    uint8_t rx[2] = { 0 };

    GYRO_CS_LOW();
    HAL_SPI_TransmitReceive(&hspi5, tx, rx, 2, 100);
    GYRO_CS_HIGH();

    return rx[1];   /* rx[0] est reçu pendant l'envoi de l'adresse : sans intérêt */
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
  MX_SPI5_Init();
  MX_I2C3_Init();
  MX_SPI4_Init();
  /* USER CODE BEGIN 2 */
  ESP_CS_HIGH();
GYRO_CS_HIGH();
HAL_Delay(20);

who_am_i = gyro_read_reg(0x0F);
  who_am_i = gyro_read_reg(0x0F);
  if (who_am_i == 0xD4 || who_am_i == 0xD3)
    HAL_GPIO_WritePin(GPIOG, GPIO_PIN_13, GPIO_PIN_SET);   /* LED verte : OK */
  else
    HAL_GPIO_WritePin(GPIOG, GPIO_PIN_14, GPIO_PIN_SET);   /* LED rouge : erreur */
  i2c_scan();                                    /* point d'arrêt ici pour lire i2c_found */

  lcd_init();
  lcd_print(0, 0, "SPI-Sentinel");
  lcd_print(1, 0, "yazid hh");
  
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
{
   
        uint8_t btn = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET);

    memset(tx, 0, 8);
    if (btn && !btn_prev)                 /* front montant : nouvel appui */
    {
        uint8_t t = (thr_cm != 0) ? thr_cm : 30;
        t += 5;
        if (t > 100) t = 10;              /* on revient à 10 cm après 100 cm */
        tx[0] = 0x03;                     /* commande : écrire le seuil */
        tx[1] = t;                        /* nouveau seuil en cm */
    }
    else
    {
        tx[0] = 0x01;                     /* commande : lire les capteurs */
    }
    btn_prev = btn;

    HAL_StatusTypeDef st = esp_transfer();

    uint8_t x = 0;
    for (int i = 0; i < 7; i++) x ^= rx[i];

    char l0[17], l1[17];

    if (st == HAL_OK && rx[0] == 0xA5 && x == rx[7])
    {
        frames_ok++;
        status  = rx[1];
        lux     = ((uint16_t)rx[2] << 8) | rx[3];
        dist_mm = ((uint16_t)rx[4] << 8) | rx[5];
        thr_cm  = rx[6];

        uint16_t dist_cm = dist_mm / 10;
        if (dist_cm > 999) dist_cm = 999;
        uint8_t dist_valid = (status & 0x02) != 0;
        uint8_t alert = dist_valid && (dist_cm < thr_cm);

        HAL_GPIO_WritePin(GPIOG, GPIO_PIN_14, alert ? GPIO_PIN_SET : GPIO_PIN_RESET); /* rouge */
        HAL_GPIO_WritePin(GPIOG, GPIO_PIN_13, alert ? GPIO_PIN_RESET : GPIO_PIN_SET); /* verte */

        snprintf(l0, sizeof(l0), "Lum:%-12u", (unsigned)lux);
        if (dist_valid)
            snprintf(l1, sizeof(l1), "Dist:%3ucm S:%03u", (unsigned)dist_cm, (unsigned)thr_cm);
        else
            snprintf(l1, sizeof(l1), "Dist:---  S:%03u", (unsigned)thr_cm);
    }
    else
    {
        frames_bad++;
        snprintf(l0, sizeof(l0), "Trame invalide  ");
        snprintf(l1, sizeof(l1), "bad:%-11lu", (unsigned long)frames_bad);
    }

    lcd_print(0, 0, l0);
    lcd_print(1, 0, l1);

    HAL_Delay(100);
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C3_Init(void)
{

  /* USER CODE BEGIN I2C3_Init 0 */

  /* USER CODE END I2C3_Init 0 */

  /* USER CODE BEGIN I2C3_Init 1 */

  /* USER CODE END I2C3_Init 1 */
  hi2c3.Instance = I2C3;
  hi2c3.Init.ClockSpeed = 100000;
  hi2c3.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c3.Init.OwnAddress1 = 0;
  hi2c3.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c3.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c3.Init.OwnAddress2 = 0;
  hi2c3.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c3.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c3) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c3, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c3, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C3_Init 2 */

  /* USER CODE END I2C3_Init 2 */

}

/**
  * @brief SPI4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI4_Init(void)
{

  /* USER CODE BEGIN SPI4_Init 0 */

  /* USER CODE END SPI4_Init 0 */

  /* USER CODE BEGIN SPI4_Init 1 */

  /* USER CODE END SPI4_Init 1 */
  /* SPI4 parameter configuration*/
  hspi4.Instance = SPI4;
  hspi4.Init.Mode = SPI_MODE_MASTER;
  hspi4.Init.Direction = SPI_DIRECTION_2LINES;
  hspi4.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi4.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi4.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi4.Init.NSS = SPI_NSS_SOFT;
  hspi4.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
  hspi4.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi4.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi4.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi4.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI4_Init 2 */

  /* USER CODE END SPI4_Init 2 */

}

/**
  * @brief SPI5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI5_Init(void)
{

  /* USER CODE BEGIN SPI5_Init 0 */

  /* USER CODE END SPI5_Init 0 */

  /* USER CODE BEGIN SPI5_Init 1 */

  /* USER CODE END SPI5_Init 1 */
  /* SPI5 parameter configuration*/
  hspi5.Instance = SPI5;
  hspi5.Init.Mode = SPI_MODE_MASTER;
  hspi5.Init.Direction = SPI_DIRECTION_2LINES;
  hspi5.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi5.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi5.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi5.Init.NSS = SPI_NSS_SOFT;
  hspi5.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
  hspi5.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi5.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi5.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi5.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi5) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI5_Init 2 */

  /* USER CODE END SPI5_Init 2 */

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
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_4, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOG, GPIO_PIN_13|GPIO_PIN_14, GPIO_PIN_RESET);

  /*Configure GPIO pin : PE4 */
  GPIO_InitStruct.Pin = GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pin : PC1 */
  GPIO_InitStruct.Pin = GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PA0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PG13 PG14 */
  GPIO_InitStruct.Pin = GPIO_PIN_13|GPIO_PIN_14;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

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
