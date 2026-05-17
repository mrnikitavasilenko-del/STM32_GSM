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
#include <string.h>
#include <stdio.h>
#include <stdbool.h>
#include "MQTTPacket.h"
#include "MQTTConnect.h"
#include "MQTTPublish.h"
#include "MQTTSubscribe.h"
#include <math.h>
#include <stdlib.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ADC_Buff_Size 2400
#define ADC_Zero 2048
#define A_WEIGHTING_NUM_STAGES 3
#define A_WEIGHTING_NUM_SECTIONS 3
#define APN "internet.mts.ru"
#define MQTT_BROKER "83.219.249.84"
#define MQTT_PORT 1883
#define CLIENT_ID "STM32_SIM800L_1"
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart4;

/* USER CODE BEGIN PV */
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart3;

// ==================== ПЕРЕМЕННЫЕ ДЛЯ АУДИО ====================
uint16_t ADC_Data[ADC_Buff_Size];
volatile uint8_t ADC_Ready = 0;
uint64_t RMS = 0;
float RMSf;
float dB = 0;
float constant = 42.0f;

// Тайминги для MQTT
static uint32_t last_ping_time = 0;
static uint32_t last_pub_time = 0;
static uint32_t pub_interval = 5000;      // публиковать каждые 5 секунд
static uint32_t ping_interval = 30000;    // пинг каждые 30 секунд

// Флаг для переподключения при ошибке
static bool mqtt_connected = true;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_UART4_Init(void);
static void MX_TIM4_Init(void);
/* USER CODE BEGIN PFP */
void handle_incoming_mqtt(uint8_t *data, int len);
bool modem_wait_for_char(char expected, uint32_t timeout_ms);
void modem_send(const char *cmd);
int modem_read_line(char *line, int max_len, uint32_t timeout_ms);
bool modem_wait_for(const char *expected, uint32_t timeout_ms);
bool modem_at_cmd(const char *cmd, const char *expected, uint32_t timeout_ms);
bool gprs_connect(void);
bool tcp_connect(const char *host, int port);
bool mqtt_send_packet(const uint8_t *data, uint16_t len);
bool mqtt_connect(const char *client_id);
bool mqtt_publish(const char *topic, const char *payload);
bool mqtt_subscribe(const char *topic, int qos);
bool mqtt_ping_with_response(uint32_t timeout_ms);
void process_incoming_mqtt_nonblock(void);
bool reset_tcp_stack(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
// A-weighting filter for 48 kHz (3 biquad sections)

static const float a_weight_coeffs[3][5] = {
    { 0.169994948147430f, -0.339989896294860f, 0.169994948147430f, 1.687140319483970f, -0.727139318638108f },
    { 1.000000000000000f, -2.000000000000000f, 1.000000000000000f, 1.933496319982110f, -0.935483334046880f },
    { 1.000000000000000f, -1.990116533085020f, 0.990116533085020f, 1.973502886851530f, -0.973812202952354f }
};
static float a_weight_state[A_WEIGHTING_NUM_SECTIONS][4] = {0};

static float a_weight_filter(float input) {
    float output = input;
    for (int s = 0; s < A_WEIGHTING_NUM_SECTIONS; s++) {
        const float *coeff = a_weight_coeffs[s];
        float *state = a_weight_state[s];
        float y = coeff[0] * output
                + coeff[1] * state[0]
                + coeff[2] * state[1]
                + coeff[3] * state[2]
                + coeff[4] * state[3];
        // Обновление состояния
        state[1] = state[0];
        state[0] = output;
        state[3] = state[2];
        state[2] = y;
        output = y;
    }
    return output;
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc){
	HAL_TIM_OC_Stop(&htim4, TIM_CHANNEL_4);
	HAL_ADC_Stop_DMA(&hadc1);
	ADC_Ready = 1;
}

bool reset_tcp_stack(void) {
    modem_at_cmd("AT+CIPSHUT", "SHUT OK", 5000);
    HAL_Delay(500);
    modem_at_cmd("AT+CGATT=0", "OK", 10000);
    HAL_Delay(1000);
    modem_at_cmd("AT+CGATT=1", "OK", 20000);
    HAL_Delay(1000);
    char cmd[64];
    snprintf(cmd, sizeof(cmd), "AT+CGDCONT=1,\"IP\",\"%s\"", APN);
    modem_at_cmd(cmd, "OK", 5000);
    modem_at_cmd("AT+CSTT=\"" APN "\"", "OK", 5000);
    modem_at_cmd("AT+CIICR", "OK", 30000);
    modem_at_cmd("AT+CIFSR", ".", 5000);
    modem_at_cmd("AT+CIPHEAD=1", "OK", 2000);
    uint8_t dummy;
    while (HAL_UART_Receive(&huart4, &dummy, 1, 0) == HAL_OK);
    return true;
}

bool mqtt_ping_with_response(uint32_t timeout_ms) {
    uint8_t buf[2];
    int len = MQTTSerialize_pingreq(buf, sizeof(buf));
    if (len <= 0) return false;
    uint8_t dummy;
    while (HAL_UART_Receive(&huart4, &dummy, 1, 0) == HAL_OK);
    HAL_Delay(50);
    if (!mqtt_send_packet(buf, len)) return false;
    return true;
}

void process_incoming_mqtt_nonblock(void) {
    uint8_t ch;
    static uint8_t incoming_buf[256];
    static uint16_t incoming_len = 0;

    while (HAL_UART_Receive(&huart4, &ch, 1, 0) == HAL_OK) {
        if (incoming_len < sizeof(incoming_buf) - 1) {
            incoming_buf[incoming_len++] = ch;
        }
        if (incoming_len >= 2) {
            uint8_t packet_type = incoming_buf[0] & 0xF0;
            if (packet_type == 0xD0 && incoming_len >= 2) {
                handle_incoming_mqtt(incoming_buf, incoming_len);
                incoming_len = 0;
            }
            else if (packet_type == 0x30 && incoming_len >= 5) {
                handle_incoming_mqtt(incoming_buf, incoming_len);
                incoming_len = 0;
            }
        }
        if (incoming_len >= sizeof(incoming_buf) - 1) {
            incoming_len = 0;
        }
    }
}

void modem_send(const char *cmd) {
    HAL_UART_Transmit(&huart4, (uint8_t*)cmd, strlen(cmd), HAL_MAX_DELAY);
}

bool mqtt_subscribe(const char *topic, int qos) {
    MQTTString topicFilter = MQTTString_initializer;
    topicFilter.cstring = (char*)topic;
    uint8_t buf[128];
    int len = MQTTSerialize_subscribe(buf, sizeof(buf), 0, 1, 1, &topicFilter, &qos);
    if (len <= 0) return false;
    return mqtt_send_packet(buf, len);
}

bool modem_wait_for_char(char expected, uint32_t timeout_ms) {
    uint32_t start = HAL_GetTick();
    while (HAL_GetTick() - start < timeout_ms) {
        uint8_t ch;
        if (HAL_UART_Receive(&huart4, &ch, 1, 100) == HAL_OK) {
            if (ch == expected) return true;
        }
    }
    return false;
}

int modem_read_line(char *line, int max_len, uint32_t timeout_ms) {
    uint32_t start = HAL_GetTick();
    int idx = 0;
    while (HAL_GetTick() - start < timeout_ms) {
        uint8_t ch;
        if (HAL_UART_Receive(&huart4, &ch, 1, 10) == HAL_OK) {
            if (idx < max_len - 1) line[idx++] = ch;
            if (ch == '\n') {
                line[idx] = '\0';
                if (idx > 0 && line[idx-1] == '\r') line[idx-1] = '\0';
                return idx;
            }
        }
    }
    return 0;
}

bool modem_wait_for(const char *expected, uint32_t timeout_ms) {
    char line[128];
    uint32_t start = HAL_GetTick();
    while (HAL_GetTick() - start < timeout_ms) {
        if (modem_read_line(line, sizeof(line), 100) > 0) {
            if (strstr(line, expected) != NULL) return true;
            if (strcmp(expected, "OK") == 0 && strstr(line, "OK") != NULL) return true;
            if (strstr(line, "ERROR") != NULL && strcmp(expected, "OK") != 0) return false;
        }
    }
    return false;
}

bool modem_at_cmd(const char *cmd, const char *expected, uint32_t timeout_ms) {
    char buffer[128];
    snprintf(buffer, sizeof(buffer), "%s\r\n", cmd);
    HAL_UART_Transmit(&huart4, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);
    return modem_wait_for(expected, timeout_ms);
}

bool gprs_connect(void) {
    modem_at_cmd("AT+CIPSHUT", "SHUT OK", 5000);
    HAL_Delay(500);
    modem_at_cmd("AT+CIPMUX=0", "OK", 2000);
    modem_at_cmd("AT+CIPMODE=0", "OK", 2000);

    modem_send("AT+CGREG?\r\n");
    if (!modem_wait_for("+CGREG: 0,1", 5000) &&
        !modem_wait_for("+CGREG: 0,5", 5000)) {
        return false;
    }

    modem_send("AT+CREG?\r\n");
    if (!modem_wait_for("+CREG: 0,1", 5000) &&
        !modem_wait_for("+CREG: 0,5", 5000)) {
        return false;
    }

    if (!modem_at_cmd("AT+CGATT=1", "OK", 20000)) return false;
    if (!modem_at_cmd("AT+CGDCONT=1,\"IP\",\"" APN "\"", "OK", 5000)) return false;

    char cmd[128];
    snprintf(cmd, sizeof(cmd), "AT+CSTT=\"%s\"", APN);
    if (!modem_at_cmd(cmd, "OK", 5000)) return false;

    if (!modem_at_cmd("AT+CIICR", "OK", 30000)) return false;
    if (!modem_at_cmd("AT+CIFSR", ".", 5000)) return false;
    if (!modem_at_cmd("AT+CIPHEAD=1", "OK", 2000)) return false;

    return true;
}

bool tcp_connect(const char *host, int port) {
    char cmd[128];
    snprintf(cmd, sizeof(cmd), "AT+CIPSTART=\"TCP\",\"%s\",%d", host, port);
    return modem_at_cmd(cmd, "CONNECT OK", 20000);
}

bool mqtt_send_packet(const uint8_t *data, uint16_t len) {
    char cmd[32];
    snprintf(cmd, sizeof(cmd), "AT+CIPSEND=%d", len);
    modem_send(cmd);
    modem_send("\r\n");
    if (!modem_wait_for_char('>', 5000)) return false;
    HAL_UART_Transmit(&huart4, (uint8_t*)data, len, HAL_MAX_DELAY);
    uint8_t ctrl_z = 0x1A;
    HAL_UART_Transmit(&huart4, &ctrl_z, 1, HAL_MAX_DELAY);
    return modem_wait_for("SEND OK", 10000);
}

bool mqtt_connect(const char *client_id) {
    MQTTPacket_connectData data = MQTTPacket_connectData_initializer;
    data.clientID.cstring = (char*)client_id;
    data.keepAliveInterval = 60;
    data.cleansession = 1;
    data.MQTTVersion = 4;

    uint8_t tx_buf[256];
    int len = MQTTSerialize_connect(tx_buf, sizeof(tx_buf), &data);
    if (len <= 0) return false;
    if (!mqtt_send_packet(tx_buf, len)) return false;

    uint8_t b;
    uint8_t window[4] = {0};
    uint32_t start = HAL_GetTick();
    while (HAL_GetTick() - start < 20000) {
        if (HAL_UART_Receive(&huart4, &b, 1, 200) == HAL_OK) {
            window[0] = window[1];
            window[1] = window[2];
            window[2] = window[3];
            window[3] = b;
            if (window[0] == 0x20 && window[1] == 0x02 &&
                window[2] == 0x00 && window[3] == 0x00) {
                return true;
            }
        }
    }
    return false;
}

bool mqtt_publish(const char *topic, const char *payload) {
    MQTTString topicString = MQTTString_initializer;
    topicString.cstring = (char*)topic;
    uint8_t buf[256];
    int len = MQTTSerialize_publish(buf, sizeof(buf), 0, 0, 0, 0, topicString,
                                    (uint8_t*)payload, strlen(payload));
    if (len <= 0) return false;
    return mqtt_send_packet(buf, len);
}

void handle_incoming_mqtt(uint8_t *data, int len) {
    if (len < 2) return;
    uint8_t packet_type = data[0] & 0xF0;
    if (packet_type == 0xD0 && len >= 2) {
        return;
    }
    if (packet_type == 0x30) {
        unsigned char dup, retained, *payload;
        int qos, payloadlen;
        unsigned short packetid;
        MQTTString topicName;
        MQTTDeserialize_publish(&dup, &qos, &retained, &packetid, &topicName,
                                &payload, &payloadlen, data, len);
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
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_UART4_Init();
  MX_TIM4_Init();
  /* USER CODE BEGIN 2 */
  HAL_GPIO_WritePin(VCC_Mic_GPIO_Port, VCC_Mic_Pin, SET);
  HAL_Delay(2000);

    if (!modem_at_cmd("AT", "OK", 2000)) {
        while(1);
    }
    if (!modem_at_cmd("ATE0", "OK", 2000)) {
        // echo off
    }
    if (!modem_at_cmd("AT+CPIN?", "READY", 5000)) {
        while(1);
    }
    if (!gprs_connect()) {
        while(1);
    }
    if (!tcp_connect(MQTT_BROKER, MQTT_PORT)) {
        while(1);
    }
    if (!mqtt_connect(CLIENT_ID)) {
        while(1);
    }
    HAL_Delay(1000);
    mqtt_subscribe("sound", 0);

    // Запуск измерения звука (ADC по таймеру)
    HAL_TIM_Base_Start(&htim4);
    HAL_ADC_Start_DMA(&hadc1, (uint32_t*)ADC_Data, ADC_Buff_Size);
    HAL_TIM_OC_Start(&htim4, TIM_CHANNEL_4);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  uint32_t now = HAL_GetTick();
	  // 1. Обработка завершения АЦП (без изменений, но добавляем публикацию по таймеру)
	  if (ADC_Ready)
	  {
		  float sum_sq = 0.0f;
		  for (int i = 0; i < ADC_Buff_Size; i++)
		  {
			  float val = (float)((int32_t)ADC_Data[i] - ADC_Zero);
			  val = a_weight_filter(val);
			  sum_sq += val * val;
		  }
		  RMSf = sqrtf(sum_sq / ADC_Buff_Size);
		  if (RMSf < 1e-6f) RMSf = 1e-6f;
		  dB = 20.0f * log10f(RMSf) + constant;

		  ADC_Ready = 0;
		  HAL_TIM_OC_Start(&htim4, TIM_CHANNEL_4);
		  HAL_ADC_Start_DMA(&hadc1, (uint32_t*)ADC_Data, ADC_Buff_Size);
	  }

	  // 2. Обработка входящих MQTT-пакетов (PINGRESP и др.)
	  process_incoming_mqtt_nonblock();

	  // 3. Keep-Alive: отправка PINGREQ каждые ping_interval
	  if (now - last_ping_time >= ping_interval)
	  {
		  last_ping_time = now;
		  if (!mqtt_ping_with_response(5000))
		  {
			  // Пинг не прошёл — переподключаемся
			  mqtt_connected = false;
			  reset_tcp_stack();
			  if (tcp_connect(MQTT_BROKER, MQTT_PORT) && mqtt_connect(CLIENT_ID))
			  {
				  mqtt_subscribe("sound", 0);
				  mqtt_connected = true;
			  }
		  }
	  }

	  // 4. Периодическая публикация измеренного dB
	  if (mqtt_connected && (now - last_pub_time >= pub_interval))
	  {
		  last_pub_time = now;
		  char payload[32];
		  int int_part = (int)dB;
		  int frac_part = (int)((dB - int_part) * 100);
		  snprintf(payload, sizeof(payload), "%d.%02d", int_part, abs(frac_part));
		  if (!mqtt_publish("sound", payload))
		  {
			  // Ошибка отправки — возможно, соединение разорвано
			  mqtt_connected = false;
		  }
	  }

	  // Небольшая задержка, чтобы не нагружать процессор (ADC работает по DMA, не блокируется)
	  HAL_Delay(1);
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV5;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.Prediv1Source = RCC_PREDIV1_SOURCE_PLL2;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  RCC_OscInitStruct.PLL2.PLL2State = RCC_PLL2_ON;
  RCC_OscInitStruct.PLL2.PLL2MUL = RCC_PLL2_MUL8;
  RCC_OscInitStruct.PLL2.HSEPrediv2Value = RCC_HSE_PREDIV2_DIV5;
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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the Systick interrupt time
  */
  __HAL_RCC_PLLI2S_ENABLE();
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T4_CC4;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_7CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 50-1;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 30-1;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_OC_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_OC4REF;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_TOGGLE;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_OC_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief UART4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_UART4_Init(void)
{

  /* USER CODE BEGIN UART4_Init 0 */

  /* USER CODE END UART4_Init 0 */

  /* USER CODE BEGIN UART4_Init 1 */

  /* USER CODE END UART4_Init 1 */
  huart4.Instance = UART4;
  huart4.Init.BaudRate = 9600;
  huart4.Init.WordLength = UART_WORDLENGTH_8B;
  huart4.Init.StopBits = UART_STOPBITS_1;
  huart4.Init.Parity = UART_PARITY_NONE;
  huart4.Init.Mode = UART_MODE_TX_RX;
  huart4.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart4.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART4_Init 2 */

  /* USER CODE END UART4_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(VCC_Mic_GPIO_Port, VCC_Mic_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : VCC_Mic_Pin */
  GPIO_InitStruct.Pin = VCC_Mic_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(VCC_Mic_GPIO_Port, &GPIO_InitStruct);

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
