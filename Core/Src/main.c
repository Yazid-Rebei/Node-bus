/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : SPI-Sentinel - maitre SPI4 (ESP32), SPI5 (gyro), I2C3 (LCD)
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
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* ===================== REGLAGES DES EXPERIENCES ===========================
 * EXPERIMENT = 1 : mode test (TEST_FRAMES trames, puis affichage des resultats)
 * EXPERIMENT = 0 : fonctionnement normal : SPI4 en mode 2 (CPOL haut, CPHA 1 Edge),
 *                  MSB first, prescaler 16 (1 MHz), reglé dans MX_SPI4_Init
 *
 * TEST_ID :
 *   1 = mode 0 (CPOL 0, CPHA 0), MSB first
 *   2 = mode 2 (CPOL 1, CPHA 0), MSB first
 *   3 = mode 0,                  LSB first
 *   4 = mode 2,                  LSB first
 *
 * TEST_PRESC : SPI_BAUDRATEPRESCALER_2 / 4 / 8 / 16 / 32 / 64 / 128 / 256
 *   (SPI4 est sur APB2 = 16 MHz avec ta config HSI : /2 = 8 MHz, /128 = 125 kHz)
 * ======================================================================== */
#define EXPERIMENT    0
#define TEST_ID       2
#define TEST_PRESC    SPI_BAUDRATEPRESCALER_2
#define TEST_FRAMES   1000

#if   TEST_ID == 1
  #define T_POL  SPI_POLARITY_LOW
  #define T_PHA  SPI_PHASE_1EDGE
  #define T_BIT  SPI_FIRSTBIT_MSB
#elif TEST_ID == 2
  #define T_POL  SPI_POLARITY_HIGH
  #define T_PHA  SPI_PHASE_1EDGE
  #define T_BIT  SPI_FIRSTBIT_MSB
#elif TEST_ID == 3
  #define T_POL  SPI_POLARITY_LOW
  #define T_PHA  SPI_PHASE_1EDGE
  #define T_BIT  SPI_FIRSTBIT_LSB
#elif TEST_ID == 4
  #define T_POL  SPI_POLARITY_HIGH
  #define T_PHA  SPI_PHASE_1EDGE
  #define T_BIT  SPI_FIRSTBIT_LSB
#else
  #error "TEST_ID doit valoir 1, 2, 3 ou 4"
#endif

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c3;

SPI_HandleTypeDef hspi4;
SPI_HandleTypeDef hspi5;

/* USER CODE BEGIN PV */

/* Trame SPI avec l'ESP32 */
uint8_t  tx[8], rx[8];

/* Mesures recues */
uint16_t lux = 0, dist_mm = 0;
uint8_t  status = 0, thr_cm = 0;

/* Bouton utilisateur */
uint8_t  btn_prev = 0;

/* Compteurs de trames */
uint32_t frames_ok = 0, frames_bad = 0;
uint32_t bad_hal = 0;     /* erreur de transfert HAL                      */
uint32_t bad_sync = 0;    /* octet de synchro different de 0xA5           */
uint32_t bad_chk = 0;     /* synchro bon mais checksum faux               */

/* Gyroscope et I2C */
volatile uint8_t who_am_i = 0;
volatile uint8_t i2c_found[8];   /* adresses trouvees pendant le scan */
volatile uint8_t i2c_count = 0;
uint8_t lcd_addr = 0x27;         /* adresse du LCD (0x27 ou 0x3F) */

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

#define ESP_CS_LOW()    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_4, GPIO_PIN_RESET)
#define ESP_CS_HIGH()   HAL_GPIO_WritePin(GPIOE, GPIO_PIN_4, GPIO_PIN_SET)

#define LCD_BL  0x08
#define LCD_EN  0x04
#define LCD_RS  0x01

/* ---------- Transfert SPI4 vers l'ESP32 (8 octets, full-duplex) ---------- */
static HAL_StatusTypeDef esp_transfer(void)
{
    ESP_CS_LOW();
    HAL_Delay(1);                                   /* marge entre CS et SCK */
    HAL_StatusTypeDef s = HAL_SPI_TransmitReceive(&hspi4, tx, rx, 8, 200);
    ESP_CS_HIGH();
    return s;
}

/* ---------- LCD 16x2 via PCF8574 (I2C) ---------- */
static void lcd_write4(uint8_t nibble, uint8_t rs)
{
    uint8_t d = (nibble & 0xF0) | LCD_BL | rs;
    uint8_t b[2] = { d | LCD_EN, d };               /* impulsion sur EN */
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
    if (c < 4) HAL_Delay(2);                        /* clear et home sont lents */
}

static void lcd_init(void)
{
    HAL_Delay(50);
    lcd_write4(0x30, 0); HAL_Delay(5);
    lcd_write4(0x30, 0); HAL_Delay(1);
    lcd_write4(0x30, 0); HAL_Delay(1);
    lcd_write4(0x20, 0); HAL_Delay(1);              /* passage en mode 4 bits */
    lcd_cmd(0x28);                                  /* 4 bits, 2 lignes, 5x8 */
    lcd_cmd(0x0C);                                  /* affichage on, curseur off */
    lcd_cmd(0x01);                                  /* effacer */
    lcd_cmd(0x06);                                  /* curseur vers la droite */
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

/* ---------- Gyroscope (SPI5) ---------- */
static uint8_t gyro_read_reg(uint8_t reg)
{
    uint8_t gtx[2] = { reg | 0x80, 0x00 };          /* bit 7 = 1 : lecture */
    uint8_t grx[2] = { 0 };

    GYRO_CS_LOW();
    HAL_SPI_TransmitReceive(&hspi5, gtx, grx, 2, 100);
    GYRO_CS_HIGH();

    return grx[1];   /* grx[0] est recu pendant l'envoi de l'adresse : sans interet */
}
static void gyro_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t gtx[2] = { reg & 0x7F, val }; /* bit 7 = 0 : écriture */
    GYRO_CS_LOW();
    HAL_SPI_Transmit(&hspi5, gtx, 2, 100);
    GYRO_CS_HIGH();
}

#if EXPERIMENT
/* ---------- Reconfiguration de SPI4 pour les experiences ---------- */
static void spi4_reconfig(uint32_t pol, uint32_t pha, uint32_t presc, uint32_t first)
{
    HAL_SPI_DeInit(&hspi4);
    hspi4.Init.CLKPolarity = pol;
    hspi4.Init.CLKPhase = pha;
    hspi4.Init.BaudRatePrescaler = presc;
    hspi4.Init.FirstBit = first;
    HAL_SPI_Init(&hspi4);
}

/* Page A : compteurs
 *   ligne 1 : h = erreurs HAL, s = erreurs de synchro, c = erreurs de checksum
 *   ligne 2 : ok = trames valides, bad = trames invalides                    */
static void show_counters(void)
{
    char l0[17], l1[17];
    snprintf(l0, sizeof(l0), "h%-3lu s%-3lu c%-3lu  ",
             (unsigned long)bad_hal, (unsigned long)bad_sync, (unsigned long)bad_chk);
    snprintf(l1, sizeof(l1), "ok%-5lu bad%-5lu",
             (unsigned long)frames_ok, (unsigned long)frames_bad);
    lcd_print(0, 0, l0);
    lcd_print(1, 0, l1);
}

/* Page B : configuration reellement lue dans les registres de SPI4
 *   ligne 1 : T = numero du test, M = mode (0 a 3), P = prescaler (0 = /2 ... 7 = /256),
 *             MSB ou LSB first
 *   ligne 2 : S = seuil lu, L = derniere valeur de lumiere                    */
static void show_config(void)
{
    char l0[17], l1[17];
    uint32_t cr1 = hspi4.Instance->CR1;
    snprintf(l0, sizeof(l0), "T%d M%lu P%lu %s    ",
             TEST_ID,
             (unsigned long)(cr1 & 3),
             (unsigned long)((cr1 >> 3) & 7),
             (cr1 & SPI_CR1_LSBFIRST) ? "LSB" : "MSB");
    snprintf(l1, sizeof(l1), "S:%03u L:%-5u   ", (unsigned)thr_cm, (unsigned)lux);
    lcd_print(0, 0, l0);
    lcd_print(1, 0, l1);
}

/* Fin de test : alterne les deux pages toutes les 3 secondes, sans fin */
static void show_results_forever(void)
{
    for (;;)
    {
        show_counters();
        HAL_Delay(3000);
        show_config();
        HAL_Delay(3000);
    }
}
#endif /* EXPERIMENT */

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

  gyro_write_reg(0x20, 0x0F); /* CTRL_REG1 : mode normal + axes X, Y, Z actifs */
  /* Les deux chip select au repos (niveau haut) avant toute communication */
  ESP_CS_HIGH();
  GYRO_CS_HIGH();
  HAL_Delay(20);

  /* Etape 1 : test du gyroscope */
  who_am_i = gyro_read_reg(0x0F);
  if (who_am_i == 0xD4 || who_am_i == 0xD3)
    HAL_GPIO_WritePin(GPIOG, GPIO_PIN_13, GPIO_PIN_SET);   /* LED verte : OK */
  else
    HAL_GPIO_WritePin(GPIOG, GPIO_PIN_14, GPIO_PIN_SET);   /* LED rouge : erreur */

  /* Etape 2 : I2C et LCD */
  i2c_scan();
  lcd_init();
  lcd_print(0, 0, "SPI-Sentinel    ");
  {
      char b[17];
      snprintf(b, sizeof(b), "WHO_AM_I=0x%02X   ", who_am_i);
      lcd_print(1, 0, b);
  }
  HAL_Delay(1500);

#if EXPERIMENT
  /* Experience : reconfigure SPI4 selon TEST_ID et TEST_PRESC */
  spi4_reconfig(T_POL, T_PHA, TEST_PRESC, T_BIT);
  HAL_Delay(50);
  memset(tx, 0, 8);
  tx[0] = 0x01;
  esp_transfer();                    /* trame a vide, non comptee */
#endif

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* ----- Bouton utilisateur (PA0) : change le seuil avec la commande 0x03 ----- */
    uint8_t btn = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET);

   
    memset(tx, 0, 8);
    if (btn && !btn_prev)                 /* front montant : nouvel appui */
    {
        uint8_t t = (thr_cm != 0) ? thr_cm : 30;
        t += 5;
        if (t > 100) t = 10;              /* retour a 10 cm apres 100 cm */
        tx[0] = 0x03;                     /* commande : ecrire le seuil */
        tx[1] = t;                        /* nouveau seuil en cm */
    }
    else
    {
        tx[0] = 0x01;                     /* commande : lire les capteurs */
    }
    btn_prev = btn;

    /* ----- Transaction SPI avec l'ESP32 ----- */
    HAL_StatusTypeDef st = esp_transfer();

    /* ----- Verification de la trame recue ----- */
    uint8_t x = 0;
    for (int i = 0; i < 7; i++) x ^= rx[i];

    uint8_t  valid = 0;
    uint16_t dist_cm = 0;
    uint8_t  dist_valid = 0;

    if (st != HAL_OK)         bad_hal++;
    else if (rx[0] != 0xA5)   bad_sync++;
    else if (x != rx[7])      bad_chk++;
    else                      valid = 1;

    if (valid)
    {
        frames_ok++;
        status  = rx[1];
        lux     = ((uint16_t)rx[2] << 8) | rx[3];
        dist_mm = ((uint16_t)rx[4] << 8) | rx[5];
        thr_cm  = rx[6];

        dist_cm = dist_mm / 10;
        if (dist_cm > 999) dist_cm = 999;
        dist_valid = (status & 0x02) != 0;

        uint8_t alert = dist_valid && (dist_cm < thr_cm);
        HAL_GPIO_WritePin(GPIOG, GPIO_PIN_14, alert ? GPIO_PIN_SET : GPIO_PIN_RESET); /* rouge */
        HAL_GPIO_WritePin(GPIOG, GPIO_PIN_13, alert ? GPIO_PIN_RESET : GPIO_PIN_SET); /* verte */
    }
    else
    {
        frames_bad++;
    }

#if EXPERIMENT
    /* ----- Mode test : on ne met le LCD a jour qu'une trame sur 10 ----- */
    {
        uint32_t total = frames_ok + frames_bad;

        if (total >= TEST_FRAMES)
        {
            show_results_forever();       /* ne retourne jamais */
        }
        if ((total % 10) == 0)
        {
            show_counters();
        }
        HAL_Delay(10);
    }
#else
    /* ----- Fonctionnement normal : affichage LCD ----- */
    {
        /* Lecture des 3 axes du gyroscope sur SPI5 */
        int16_t gx = (int16_t)((gyro_read_reg(0x29) << 8) | gyro_read_reg(0x28));
        int16_t gy = (int16_t)((gyro_read_reg(0x2B) << 8) | gyro_read_reg(0x2A));
        int16_t gz = (int16_t)((gyro_read_reg(0x2D) << 8) | gyro_read_reg(0x2C));

        /* Alterne l'axe affiche (GX, GY, GZ) toutes les 1,5 s */
        static uint8_t compteur_lcd = 0;
        uint8_t axe = compteur_lcd / 15;
        compteur_lcd++;
        if (compteur_lcd >= 45)
        {
            compteur_lcd = 0;
        }

        const char *nom_axe;
        int16_t val_brute;
        if (axe == 0)
        {
            nom_axe = "GX";
            val_brute = gx;
        }
        else if (axe == 1)
        {
            nom_axe = "GY";
            val_brute = gy;
        }
        else
        {
            nom_axe = "GZ";
            val_brute = gz;
        }

        /* Conversion en degres par seconde (8.75 mdps/LSB) */
        int16_t gyro_dps = (int16_t)(((int32_t)val_brute * 875) / 100000);

        char l0[17], l1[17];

        if (valid)
        {
            /* Conversion de la luminosite (0..4095) en pourcentage (0..100%) */
            uint8_t lum_pct = (uint8_t)(((uint32_t)lux * 100U) / 4095U);
            if (lum_pct > 100)
            {
                lum_pct = 100;
            }

            snprintf(l0, sizeof(l0), "L:%3u%% %s:%-5d ", (unsigned)lum_pct, nom_axe, (int)gyro_dps);

            if (dist_valid)
            {
                snprintf(l1, sizeof(l1), "Dist:%3ucm S:%03u", (unsigned)dist_cm, (unsigned)thr_cm);
            }
            else
            {
                snprintf(l1, sizeof(l1), "Dist:---  S:%03u ", (unsigned)thr_cm);
            }
        }
        else
        {
            snprintf(l0, sizeof(l0), "Trame invalide  ");
            snprintf(l1, sizeof(l1), "bad:%-11lu", (unsigned long)frames_bad);
        }

        lcd_print(0, 0, l0);
        lcd_print(1, 0, l1);
        HAL_Delay(100);
    }
#endif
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
  hspi4.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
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