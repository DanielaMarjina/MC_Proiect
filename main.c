/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  * Proiect: Sistem inglobat bazat pe microcontroler ARM (STM32F429) pentru
  * citirea temperaturii/umiditatii (DHT11) si actionarea unui ventilator cu MOSFET.
  *
  * Cerinte:
  * - DHT11 pe PB0 (Data)
  * - Ventilator controlat de MOSFET pe PB1 (Gate)
  * - Status LED pe PG14 (LD3)
  * - Comunicare UART1 @ 9600 baud pentru log-uri.
  * - Control ventilator cu Histerezis (Pornire >= 27C, Oprire < 27C).
  *
  * Obiectiv: Ventilatorul este OPRIT implicit și pornește DOAR când Temp >= 27C.
  * Se opreste imediat cand Temp < 27C (Histerezis eliminat).
  ******************************************************************************
  * @attention
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  * opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdbool.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

// Structura pentru a stoca datele DHT11
typedef struct {
	uint8_t humidity_int;
	uint8_t humidity_dec;
	uint8_t temp_int;
	uint8_t temp_dec;
	uint8_t checksum;
	bool is_valid; // Indica daca citirea a fost valida
} DHT11_Data_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// Definitii pentru pinul DHT11 (PB0 - DHT11_DATA)
#define DHT11_PORT      GPIOB
#define DHT11_PIN       GPIO_PIN_0

// Definitii pentru pinul care controleaza ventilatorul (PB1 - MOSFET Gate)
#define FAN_PORT        GPIOB
#define FAN_PIN         GPIO_PIN_1

// Definitie pentru LED-ul de stare (PG14 - LD3)
#define STATUS_LED_PORT GPIOG
#define STATUS_LED_PIN  GPIO_PIN_14


// Limite pentru Histerezis
#define TEMP_ON_LIMIT   27 	// Temperatura la care ventilatorul porneste (>=)
#define TEMP_OFF_LIMIT  27 	// MODIFICAT: Temperatura la care ventilatorul se opreste (<)
/* Acum, TEMP_ON_LIMIT (27) si TEMP_OFF_LIMIT (27) sunt egale, eliminand banda de histerezis
   si asigurand oprirea ventilatorului imediat ce T < 27. */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
DHT11_Data_t sensorData;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */

// Functii pentru temporizare si DHT11
void TIM2_Start(void);
void Delay_us(uint32_t us);
void Set_Pin_Output (GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin);
void Set_Pin_Input (GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin);
void DHT11_Start (void);
bool DHT11_Check_Response (void);
uint8_t DHT11_Read_Bit (void);
uint8_t DHT11_Read_Byte (void);
bool DHT11_Read_Data (DHT11_Data_t *data);
void Control_Fan_Hysteresis(uint8_t temperature);

/* Retargeting pentru printf la USART1 */
#ifdef __GNUC__
  #define PUTCHAR_PROTOTYPE int __io_putchar(int ch)
#else
  #define PUTCHAR_PROTOTYPE int fputc(int ch, FILE *f)
#endif /* __GNUC__ */

PUTCHAR_PROTOTYPE
{
  HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 0xFFFF);
  return ch;
}

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// Functie de intarziere in microsecunde (foloseste Timerul 2)
void TIM2_Start(void)
{
	HAL_TIM_Base_Start(&htim2);
}

void Delay_us(uint32_t us)
{
	__HAL_TIM_SET_COUNTER(&htim2, 0); // Reseteaza contorul
	while (__HAL_TIM_GET_COUNTER(&htim2) < us); // Asteapta pana cand contorul ajunge la valoarea dorita
}

// Functie pentru a schimba pinul de date in mod Output
void Set_Pin_Output (GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin)
{
	GPIO_InitTypeDef GPIO_InitStruct = {0};
	GPIO_InitStruct.Pin = GPIO_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH; 
	GPIO_InitStruct.Pull = GPIO_NOPULL; 
	HAL_GPIO_Init(GPIOx, &GPIO_InitStruct);
}

// Functie pentru a schimba pinul de date in mod Input cu Pull-Up
void Set_Pin_Input (GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin)
{
	GPIO_InitTypeDef GPIO_InitStruct = {0};
	GPIO_InitStruct.Pin = GPIO_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
	// Setam Pull-Up intern pentru a simula rezistorul extern, obligatoriu pentru comunicatia cu DHT11.
	GPIO_InitStruct.Pull = GPIO_PULLUP;	
	HAL_GPIO_Init(GPIOx, &GPIO_InitStruct);
}

/*
 * Implementarea protocolului DHT11
 */

// 1. Trimite semnalul de start catre DHT11
void DHT11_Start (void)
{
	Set_Pin_Output(DHT11_PORT, DHT11_PIN); // Pinul in Output
	HAL_GPIO_WritePin(DHT11_PORT, DHT11_PIN, GPIO_PIN_RESET); // Trage pinul LOW
	Delay_us(18000); // Tine LOW timp de 18ms (min 18ms cerut de DHT11)

	HAL_GPIO_WritePin(DHT11_PORT, DHT11_PIN, GPIO_PIN_SET); // Trage pinul HIGH
	Delay_us(40); // Tine HIGH timp de 40us (20-40us cerut de DHT11)

	Set_Pin_Input(DHT11_PORT, DHT11_PIN); // Pinul in Input, asteapta raspunsul senzorului
}

// 2. Asteapta si verifica raspunsul senzorului
bool DHT11_Check_Response (void)
{
	// Folosim timer-ul liber (free-running) pentru a gestiona timeout-urile
	__HAL_TIM_SET_COUNTER(&htim2, 0);	
	
	// Pas 1: Asteapta ca pinul sa fie LOW (DHT11 trage LOW 80us)
	while (HAL_GPIO_ReadPin(DHT11_PORT, DHT11_PIN) == GPIO_PIN_SET)
	{
		if (__HAL_TIM_GET_COUNTER(&htim2) > 100) { // Timeout de 100us
			return false; // Senzorul nu a tras LOW
		}
	}
	
	__HAL_TIM_SET_COUNTER(&htim2, 0);	
	// Pas 2: Asteapta ca pinul sa fie HIGH (DHT11 trage HIGH 80us)
	while (HAL_GPIO_ReadPin(DHT11_PORT, DHT11_PIN) == GPIO_PIN_RESET)
	{
		if (__HAL_TIM_GET_COUNTER(&htim2) > 100) { // Timeout de 100us
			return false; // Senzorul nu a tras HIGH
		}
	}
	
	__HAL_TIM_SET_COUNTER(&htim2, 0);	
	// Pas 3: Asteapta ca senzorul sa incheie pulsul HIGH (pentru a incepe bitii de date)
	while (HAL_GPIO_ReadPin(DHT11_PORT, DHT11_PIN) == GPIO_PIN_SET)
	{
		if (__HAL_TIM_GET_COUNTER(&htim2) > 100) { // Timeout de 100us
			return false; // Timeout la sfarsitul raspunsului
		}
	}
	
	return true; // Raspuns valid
}

// 3. Citeste un singur bit (0 sau 1)
uint8_t DHT11_Read_Bit (void)
{
	uint32_t high_time = 0;
	
	// Pas 1: Asteapta ca pinul sa treaca de la LOW la HIGH (sfarsitul perioadei de ~50us LOW)
	__HAL_TIM_SET_COUNTER(&htim2, 0);
	while (HAL_GPIO_ReadPin(DHT11_PORT, DHT11_PIN) == GPIO_PIN_RESET)
	{
		if (__HAL_TIM_GET_COUNTER(&htim2) > 100) return 0; // Timeout
	}

	// Pas 2: Masoara durata pulsului HIGH (28us=0, 70us=1)
	__HAL_TIM_SET_COUNTER(&htim2, 0); // Reseteaza contorul pentru MASURATOARE
	
	// Asteapta cat timp pinul este HIGH
	while (HAL_GPIO_ReadPin(DHT11_PORT, DHT11_PIN) == GPIO_PIN_SET)
	{
		if (__HAL_TIM_GET_COUNTER(&htim2) > 100) break; // Timeout la masurare
	}
	
	high_time = __HAL_TIM_GET_COUNTER(&htim2); // Citeste durata pulsului HIGH
	
	// Pragul de 45us distinge bitul 0 de bitul 1.
	return (high_time > 45) ? 1 : 0;
}

// 4. Citeste un octet (8 biti)
uint8_t DHT11_Read_Byte (void)
{
	uint8_t i, byte = 0;
	for (i = 0; i < 8; i++)
	{
		byte <<= 1; 
		byte |= DHT11_Read_Bit(); 
	}
	return byte;
}

// 5. Citeste tot pachetul de 5 octeti si verifica checksum-ul
bool DHT11_Read_Data (DHT11_Data_t *data)
{
	// 1. Trimite semnalul de Start
	DHT11_Start();
	
	// 2. Verifica raspunsul senzorului
	if (!DHT11_Check_Response())
	{
		data->is_valid = false;
		printf("Eroare: Nu s-a primit raspuns de la DHT11.\r\n");
		HAL_GPIO_WritePin(STATUS_LED_PORT, STATUS_LED_PIN, GPIO_PIN_RESET); // Opreste LED-ul
		return false;
	}

	// 3. Citeste cei 5 octeti
	data->humidity_int = DHT11_Read_Byte(); 
	data->humidity_dec = DHT11_Read_Byte(); 
	data->temp_int = DHT11_Read_Byte(); 	
	data->temp_dec = DHT11_Read_Byte(); 	
	data->checksum = DHT11_Read_Byte(); 	
	
	// 4. Verifica Checksum-ul
	uint8_t sum = data->humidity_int + data->humidity_dec + data->temp_int + data->temp_dec;

	if (data->checksum == sum)
	{
		data->is_valid = true;
		HAL_GPIO_WritePin(STATUS_LED_PORT, STATUS_LED_PIN, GPIO_PIN_SET); // Aprinde LED-ul (succes)
		return true; // Citire reusita
	}
	else
	{
		data->is_valid = false;
		printf("Eroare: CRC (Checksum Mismatch)! Suma: %d, Checksum: %d\r\n", sum, data->checksum);
		HAL_GPIO_WritePin(STATUS_LED_PORT, STATUS_LED_PIN, GPIO_PIN_RESET); // Opreste LED-ul (esec)
		return false; // Eroare de Checksum
	}
}

/*
 * Implementarea Histerezisului pentru ventilator (Controlul se face pe PB1)
 */
void Control_Fan_Hysteresis(uint8_t temperature)
{
	// Starea curenta a ventilatorului (false=Oprit, true=Pornit).
    // Variabila este statică, deci își păstrează valoarea între apeluri.
	static bool fan_state = false; 
    
    // DEBUG: Afiseaza starea interna si temperatura
    printf("DEBUG: Fan State (0=OFF, 1=ON): %d. Temp citita (int): %d C.\r\n", fan_state, temperature);

	// Cazul 1: Ventilatorul este oprit (starea implicită)
	if (fan_state == false)
	{
		if (temperature >= TEMP_ON_LIMIT) // Temp >= 27C
		{
			HAL_GPIO_WritePin(FAN_PORT, FAN_PIN, GPIO_PIN_SET); // Porneste Ventilatorul (PB1 HIGH)
			fan_state = true;
			printf("Action: Fan ON (Temp >= %d C) - MOSFET PB1 HIGH\r\n", TEMP_ON_LIMIT);
		}
	}
	// Cazul 2: Ventilatorul este pornit
	else // fan_state == true
	{
		if (temperature < TEMP_OFF_LIMIT) // Temp < 27C (deoarece TEMP_OFF_LIMIT = 27)
		{
			HAL_GPIO_WritePin(FAN_PORT, FAN_PIN, GPIO_PIN_RESET); // Opreste Ventilatorul (PB1 LOW)
			fan_state = false;
			printf("Action: Fan OFF (Temp < %d C) - MOSFET PB1 LOW\r\n", TEMP_OFF_LIMIT);
		}
	}
	// Daca temperatura este intre 27C si 27C (deci exact 27C), starea ventilatorului ramane neschimbata.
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
  MX_USART1_UART_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
	printf("\n\r--- Proiect S.I. - DHT11 + Ventilator cu MOSFET ---\n\r");
	printf("DHT11 pe PB0, ventilator controlat de MOSFET (gate pe PB1).\r\n");
	printf("Status LED pe PG14 (LD3). UART1 @ 9600 baud.\r\n");

	TIM2_Start(); // Porneste Timerul pentru functia Delay_us
    
    // Asigura că ventilatorul este OPRIT la pornirea MCU
    HAL_GPIO_WritePin(FAN_PORT, FAN_PIN, GPIO_PIN_RESET); 

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	
	// 1. Citeste datele de la DHT11
	if (DHT11_Read_Data(&sensorData))
	{
		printf("Citire OK -> ");
		printf("Umiditate: %d.%d%%, ", sensorData.humidity_int, sensorData.humidity_dec);
		printf("Temperatura: %d.%d C\r\n", sensorData.temp_int, sensorData.temp_dec);
		
		// 2. Aplica logica de control bazata pe histerezis
		Control_Fan_Hysteresis(sensorData.temp_int);
	}
	else
	{
		// Daca citirea nu a reusit, afiseaza mesaj de eroare
		printf("Eroare la citirea DHT11. Se reincearca...\r\n");
	}

	// 3. Asteapta 2 secunde inainte de urmatoarea citire
	HAL_Delay(2000); 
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
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 360;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the OverDrive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;	
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  // TIM2 Clock = 90 MHz. Prescaler = (90,000,000 / 1,000,000) - 1 = 89 pentru 1 us tick
  htim2.Init.Prescaler = 89;	
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 0xFFFFFFFF; // Perioada maxima (32-bit timer)
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 9600;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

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
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  // PB0 (DHT11) si PB1 (FAN/MOSFET) sunt setate LOW initial
  HAL_GPIO_WritePin(GPIOB, DHT11_PIN|FAN_PIN, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  // PG14 (LD3) este setat LOW initial
  HAL_GPIO_WritePin(GPIOG, LD3_Pin|LD4_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : USER_Pin (GPIOA, GPIO_PIN_0) */
  GPIO_InitStruct.Pin = USER_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USER_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : DHT11_DATA_Pin (GPIOB, GPIO_PIN_0) */
  // Pinul DHT11 este initial configurat ca Output pentru semnalul de Start
  GPIO_InitStruct.Pin = DHT11_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP; 
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(DHT11_PORT, &GPIO_InitStruct);

  /*Configure GPIO pin : FAN_PIN (GPIOB, GPIO_PIN_1 - MOSFET Gate) */
  GPIO_InitStruct.Pin = FAN_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
  HAL_GPIO_Init(FAN_PORT, &GPIO_InitStruct);

  /*Configure GPIO pins : LD3_Pin (PG14) LD4_Pin (PG13) */
  GPIO_InitStruct.Pin = LD3_Pin|LD4_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  printf("Error Handler triggered!\r\n");
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  * where the assert_param error has occurred.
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
