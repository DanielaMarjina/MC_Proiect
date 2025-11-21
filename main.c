/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  * Proiect: Sistem inglobat bazat pe microcontroler ARM (STM32F429) pentru 
  * citirea temperaturii/umiditatii (DHT11) si actionarea unui ventilator.
  *
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2020 STMicroelectronics.
  * All rights reserved.</center></h2>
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
#define DHT11_PORT GPIOB
#define DHT11_PIN GPIO_PIN_0
// Definitie pentru pinul care controleaza ventilatorul (folosim LD4 - PG13 ca placeholder)
#define FAN_PORT GPIOG
#define FAN_PIN GPIO_PIN_13
// Definitie pentru LED-ul de stare (folosim LD3 - PG14)
#define STATUS_LED_PORT GPIOG
#define STATUS_LED_PIN GPIO_PIN_14


// Limite pentru Histerezis
#define TEMP_ON_LIMIT 27 	// Temperatura la care ventilatorul porneste (>=)
#define TEMP_OFF_LIMIT 25 	// Temperatura la care ventilatorul se opreste (<)

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
DHT11_Data_t sensorData;
// Variabila globala statica pentru a rula logica de debug doar o data
static bool debug_timing_enabled = true; 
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

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/*
 * Retargeting pentru printf (la USART1) - ne permite sa folosim printf
 * in loc de HAL_UART_Transmit, util pentru debug.
 */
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
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH; // Viteza mare pentru DHT11
	GPIO_InitStruct.Pull = GPIO_NOPULL; // Setat ca in MX_GPIO_Init
	HAL_GPIO_Init(GPIOx, &GPIO_InitStruct);
}

// Functie pentru a schimba pinul de date in mod Input
void Set_Pin_Input (GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin)
{
	GPIO_InitTypeDef GPIO_InitStruct = {0};
	GPIO_InitStruct.Pin = GPIO_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
	// CORECTIE CRITICA: Setam Pull-Up intern pentru a simula rezistorul extern, 
	// obligatoriu pentru comunicatia cu DHT11.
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
	// CORECTIE: Folosim timer-ul liber (free-running) pentru a gestiona timeout-urile, 
	// fara a folosi Delay_us() care reseteaza contorul.
	__HAL_TIM_SET_COUNTER(&htim2, 0); 
	
	// Asteapta pana cand pinul este LOW (DHT11 trage LOW 80us)
	while (HAL_GPIO_ReadPin(DHT11_PORT, DHT11_PIN) == GPIO_PIN_SET)
	{
		if (__HAL_TIM_GET_COUNTER(&htim2) > 100) { // Timeout de 100us
			return false; // Senzorul nu a tras LOW
		}
	}
	
	__HAL_TIM_SET_COUNTER(&htim2, 0); 
	// Asteapta pana cand pinul este HIGH (DHT11 trage HIGH 80us)
	while (HAL_GPIO_ReadPin(DHT11_PORT, DHT11_PIN) == GPIO_PIN_RESET)
	{
		if (__HAL_TIM_GET_COUNTER(&htim2) > 100) { // Timeout de 100us
			return false; // Senzorul nu a tras HIGH
		}
	}
	
	__HAL_TIM_SET_COUNTER(&htim2, 0); 
	// Asteapta ca senzorul sa incheie pulsul HIGH (aproximativ 80us)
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
	// CORECTIE CRITICA: S-a simplificat logica pentru a masura corect doar pulsul HIGH.
	// Buclele de asteptare nu trebuie sa reseteze contorul folosit pentru masurarea 
	// pulsului de date, ci doar cel de timeout.
	uint32_t high_time = 0;
    static int bit_index = 0; 
	
	// Pas 1: Asteapta ca pinul sa treaca de la LOW la HIGH (sfarsitul perioadei de 50us LOW)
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

    // Logica de debug: Afiseaza timpul masurat in us pentru primii 8 biti
    if (debug_timing_enabled && bit_index < 8) {
        printf("[RAW BIT %d] HIGH Pulse: %lu us, Value: %d\r\n", 
               bit_index, 
               high_time, 
               (high_time > 45));
    }
    bit_index++;
    if (bit_index >= 40) {
        bit_index = 0; // Reset index pentru urmatorul ciclu complet
    }

	// Pragul de 45us este OK.
	if (high_time > 45) {
		return 1;
	} else {
		return 0;
	}
}

// 4. Citeste un octet (8 biti)
uint8_t DHT11_Read_Byte (void)
{
	uint8_t i, byte = 0;
	for (i = 0; i < 8; i++)
	{
		byte <<= 1; // Shifteaza la stanga
		byte |= DHT11_Read_Bit(); // Citeste bitul si il adauga in octet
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
	data->humidity_int = DHT11_Read_Byte(); // Octetul 1: Umiditate parte intreaga
	data->humidity_dec = DHT11_Read_Byte(); // Octetul 2: Umiditate parte zecimala
	data->temp_int = DHT11_Read_Byte(); 	// Octetul 3: Temperatura parte intreaga
	data->temp_dec = DHT11_Read_Byte(); 	// Octetul 4: Temperatura parte zecimala
	data->checksum = DHT11_Read_Byte(); 	// Octetul 5: Checksum
    
    // Opreste logica de debug dupa prima citire completa si reusita
    if (debug_timing_enabled) {
        printf("--- DEBUG TIMING TERMINAT ---\r\n");
        debug_timing_enabled = false;
    }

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
 * Implementarea Histerezisului pentru ventilator
 * (Momentan doar afiseaza logica pe UART, nu afecteaza un pin real al ventilatorului)
 */
void Control_Fan_Hysteresis(uint8_t temperature)
{
	static bool fan_state = false; // Starea curenta a ventilatorului (LOW=Oprit, HIGH=Pornit)

	// Cazul 1: Ventilatorul este oprit si temperatura creste
	if (fan_state == false)
	{
		if (temperature >= TEMP_ON_LIMIT)
		{
			HAL_GPIO_WritePin(FAN_PORT, FAN_PIN, GPIO_PIN_SET); // Porneste Ventilatorul (PG13/LD4)
			fan_state = true;
			printf("Action: Fan ON (Temp >= %d C) - Pin PG13 SET\r\n", TEMP_ON_LIMIT);
		}
	}
	// Cazul 2: Ventilatorul este pornit si temperatura scade
	else // fan_state == true
	{
		if (temperature < TEMP_OFF_LIMIT)
		{
			HAL_GPIO_WritePin(FAN_PORT, FAN_PIN, GPIO_PIN_RESET); // Opreste Ventilatorul (PG13/LD4)
			fan_state = false;
			printf("Action: Fan OFF (Temp < %d C) - Pin PG13 RESET\r\n", TEMP_OFF_LIMIT);
		}
	}
	// Daca temperatura este intre TEMP_OFF_LIMIT si TEMP_ON_LIMIT,
	// starea ventilatorului ramane neschimbata (efect de histerezis).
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
	printf("\n\r--- Proiect S.I. - Citire DHT11 si Control Ventilator ---\n\r");
	printf("Verificare DHT11 pe PB0. LED Status pe PG14 (LD3). LED Fan pe PG13 (LD4).\r\n");
	TIM2_Start(); // Porneste Timerul pentru functia Delay_us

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
		// Daca citirea nu a reusit (Eroare de Raspuns sau CRC), nu schimba starea ventilatorului
		printf("Eroare la citirea DHT11. Se reincearca...\r\n");
	}

	// 3. Asteapta cel putin 1 secunda inainte de urmatoarea citire (min 1 sec cerut de DHT11)
	HAL_Delay(2000); // Asteptam 2 secunde pentru a fi siguri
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
  // CORECTIE: S-a schimbat SYSCLKSOURCE (toate majusculele) cu SYSCLKSource (camel case)
  // pentru a fi compatibil cu versiunea de HAL folosita.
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
  // TIM2 Clock = 90 MHz (APB1 Timer Clock)
  // CORECTIE CRITICA: Prescaler = (90,000,000 / 1,000,000) - 1 = 89 pentru 1 us tick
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
	// Comentam linia de SET_BIT care seteaza flag-ul de intrerupere pe RX, 
	// deoarece nu ai implementat functia de intrerupere in codul dat.
	// SET_BIT(huart1.Instance->CR1, USART_CR1_RXNEIE); 
  // HAL_NVIC_SetPriority(USART1_IRQn, 0, 0);
  // HAL_NVIC_EnableIRQ(USART1_IRQn);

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
  HAL_GPIO_WritePin(DHT11_PORT, DHT11_PIN, GPIO_PIN_RESET); // Seteaza initial pinul LOW

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOG, LD3_Pin|LD4_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : USER_Pin (GPIOA, GPIO_PIN_0) */
  GPIO_InitStruct.Pin = USER_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USER_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : DHT11_DATA_Pin (GPIOB, GPIO_PIN_0) */
  GPIO_InitStruct.Pin = DHT11_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP; // Initial e setat pe Output (pentru semnalul de start)
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(DHT11_PORT, &GPIO_InitStruct);

  /*Configure GPIO pins : LD3_Pin (PG14) LD4_Pin (PG13 - Fan Placeholder) */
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
     tex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */