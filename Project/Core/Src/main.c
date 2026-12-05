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
#include "cmsis_os.h"
#include "lwip.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdarg.h>
#include <time.h>
#include <math.h>

#include "lwip/api.h"
#include "lwip/udp.h"
#include "lwip/netif.h"
#include "lwip/dns.h"
#include "lwip/sys.h"
#include "lwip/timeouts.h"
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
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

I2C_HandleTypeDef hi2c1;

RTC_HandleTypeDef hrtc;

SPI_HandleTypeDef hspi4;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart3;

PCD_HandleTypeDef hpcd_USB_OTG_FS;

osThreadId defaultTaskHandle;
osThreadId logMessageTaskHandle;
osThreadId clientTaskHandle;
osThreadId serverTaskHandle;
osThreadId heartBeatTaskHandle;
osThreadId AcquisitionTaskHandle;
osThreadId masterTaskHandle;
osThreadId BroadcastSendTaHandle;
osThreadId BroadcastReadTaHandle;
osThreadId GatekeeperFRAMHandle;
osThreadId RTCTaskHandle;
osMessageQId messageQueueHandle;
osMessageQId SPIQueueHandle;
osMutexId SPIMutexHandle;
osMutexId nodePresenceMutexHandle;
osMutexId selfLastDataMutexHandle;
osSemaphoreId measureSemHandle;
osSemaphoreId pauseSemHandle;
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USB_OTG_FS_PCD_Init(void);
static void MX_RTC_Init(void);
static void MX_TIM2_Init(void);
static void MX_ADC1_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI4_Init(void);
void StartDefaultTask(void const *argument);
void startLogMessageTask(void const *argument);
void startClientTask(void const *argument);
void StartServerTask(void const *argument);
void StartHeartBeatTask(void const *argument);
void StartAcquisitionTask(void const *argument);
void StartmasterTask(void const *argument);
void StartBroadcastSendTask(void const *argument);
void StartBroadcastReadTask(void const *argument);
void StartGatekeeperFRAM(void const *argument);
void StartRTCTask(void const *argument);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#define MAX_MSG_LEN 192
#define NTP_SERVER "pool.ntp.org"
//#define NTP_PORT 123
#define NTP_PORT 12346
#define NTP_TIMESTAMP_DELTA 2208988800UL // Différence entre 1900 et 1970

#define ADC_MEAN_WINDOW 	5
#define ADC_MAX_VALUE 		4096.0f
#define ADC_VREF_MV 		3300.0f
#define ADC_TO_MV_FACTOR	(ADC_VREF_MV / (ADC_MAX_VALUE * ADC_MEAN_WINDOW))
#define RMS_WINDOW			10

#define ID						6

#define SELF_MAX_VALUES_COUNT	10
#define NODE_MAX_VALUES_COUNT	1
#define ID_COUNT 				13

#define SELF_ID	255
#define AXIS_DATA_STRUCT_LEN 	10
#define GLOBAL_DATA_STRUCT_LEN	6

#define READ	0b00000011
#define WRITE   0b00000010
#define WREN	0b00000110

#define X 0
#define Y 1
#define Z 2

//#define G_THRESHOLD_MAX 1.2f
//#define G_THRESHOLD_MIN 0.8f
#define G_THRESHOLD_MAX 1.05f
#define G_THRESHOLD_MIN 0.95f
#define ALARM_RATIO 0.75f

#define MV_0G 			1650 // mv
#define SENSIVITY_ACC	350  // mv par g

//const static uint8_t ID = 8;

//static struct udp_pcb *ntp_pcb;
static volatile bool is_synced = false;
static volatile bool alarm = false;
static volatile bool pause = false;

typedef enum {
	STATUS_NORMAL = 0, STATUS_ALERTE = 1
} Status_t;

typedef struct __attribute__((packed)) {
	union {
		struct {
			uint16_t x;
			uint16_t y;
			uint16_t z;
		};
		uint16_t axes[3]; // Partage la même mémoire que x, y et z
	};
	uint32_t epoch;
} Axis_acc_data_t;

typedef struct __attribute__((packed)) {
	uint16_t RMS;
	uint32_t epoch;
} Global_acc_data_t;

typedef struct {
	uint8_t id_num;
	char ip[16];
} Msg_presence_t;

typedef struct {
	uint8_t id_num;              // 1 octet (chiffre de 0 à 9)
	Global_acc_data_t global_RMS_acc; // ???
	uint8_t status;              // 1 octet (STATUS_NORMAL ou STATUS_ALERTE)
//	char timestamp[21];          // 21 octets ("2025-10-02T08:21:01Z" + '\0')
} Msg_data_t;

typedef struct {
	char text[MAX_MSG_LEN];
} Message_t;

typedef struct {
	bool Read_NWrite; // 0 : Write | 1 : Read
	uint32_t addr_FRAM;	//adresse dans la FRAM
	uint32_t *ptr_data; // adresse de la donnée source à écrire et adresse de la donnée dans la quelle la fonction écrit les données lues
	uint8_t length; // nombre d'octets de la donnée à écrire/lire
} SPI_req_t;

typedef struct {
	bool is_active;
	uint8_t id_num;
	ip_addr_t ip;
	uint32_t epoch;
} Node_presence_t;

uint32_t epoch;

extern struct netif gnetif;

volatile uint16_t adc_value[3] = { 0 };

const static uint16_t RTC_write = 0b11010000;
const static uint16_t RTC_read = 0b11010001;

uint8_t RTC_HOUR_CONFIG[] = { //16h30m00s lundi 16 November 2026
		0b00, 0b00000000, // secondes : STOP + 3x 10 SEC + 4x 1 SEC
				0b00010000, // minutes : OF + 3x 10MIN + 4x 1 MIN
				0b00010100, // CENT_HOURS : CENT_EN + CENT + 2x 10HOUR + 4x 1HOUR
				0b00000010, // DAY : 5x RSVD + 3xDAY (Dimanche - samedi)
				0b00010110, // DATE : 2x RSVD + 2x 10 DATE + 4x 1 DATE
				0b00010001, // MONTH : 3x RSVD + 1x 10 MONTH + 4x 1 MONTH
				0b00100110 // YEARS : 4x 10 YEARS + 4x 1 YEARS
		};

uint8_t RTC_CHARGE_CONFIG[] = { // charge lente
		0x08, 0b10110000, // TCH2 : def = 10010000 => [5] = 1 => TCH2 closed
				0b11100101, // CFG2 : def = 10101010 => [0-3] = 1 => charge enable [6] = 1 => fast charge
		};

static uint8_t RTC_hour_len = sizeof(RTC_HOUR_CONFIG);
static uint8_t RTC_charge_len = sizeof(RTC_CHARGE_CONFIG);
static uint8_t RTC_read_buffer[7];

char NTP_timestamp_char[30];
char RTC_timestamp_char[30];

struct tm *timeinfo;

Axis_acc_data_t total_self_max_values[3][SELF_MAX_VALUES_COUNT] = { 0 };
Global_acc_data_t lasts_self_max_values[SELF_MAX_VALUES_COUNT] = { 0 };

Global_acc_data_t total_node_max_values[ID_COUNT][NODE_MAX_VALUES_COUNT] = { 0 };
Global_acc_data_t lasts_node_max_values[ID_COUNT][NODE_MAX_VALUES_COUNT] = { 0 };

static uint8_t lasts_self_max_value_index = 0;
static uint8_t lasts_self_min_value_index = 0;

Node_presence_t nodes_presence[ID_COUNT] = { 0 };

// UART fonctions
void log_message(const char *format, ...);
void Send_message(char *message);

// RTC and NTP
bool sync_rtc_with_ntp(struct netconn *conn, ip_addr_t *ip, uint8_t *ntp_request, uint16_t req_len);
uint32_t read_RTC(void);
void config_RTC(void);
uint32_t get_epoch_time(uint8_t sec, uint8_t min, uint8_t hour, uint8_t day, uint8_t month, uint8_t year);
uint8_t bcd_to_dec(uint8_t val);
uint8_t dec_to_bcd(uint8_t val);

// Detection functions
float mV_to_g(uint16_t tension);
bool Peak_Detection(int16_t value);
bool Detection(void);

// JSON and network messages
void format_presence_json(char *buffer, uint8_t buffer_size);
bool process_data_message(const char *rx_buffer, const uint8_t buf_len, Global_acc_data_t *node_acc_data, uint8_t *id);
bool process_presence_message(const char *rx_buffer, const uint8_t buf_len, const ip_addr_t *sender_ip);
static bool json_get_string(const char *json, const char *key, char *dest, size_t max_len);
static bool json_get_uint16(const char *json, const char *key, uint16_t *out_val);
static bool json_get_id(const char *json, uint8_t *out_val);

// FRAM
uint32_t get_FRAM_addr(uint8_t id, uint8_t axis);
static void FRAM_Write(uint32_t addr, uint8_t *data, uint16_t length);
static void FRAM_Read(uint32_t addr, uint8_t *data, uint16_t length);

/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void) {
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
	MX_USB_OTG_FS_PCD_Init();
	MX_RTC_Init();
	MX_TIM2_Init();
	MX_ADC1_Init();
	MX_USART3_UART_Init();
	MX_I2C1_Init();
	MX_SPI4_Init();
	/* USER CODE BEGIN 2 */
	uint16_t self_all_len = 3 * SELF_MAX_VALUES_COUNT * AXIS_DATA_STRUCT_LEN;
	uint16_t nodes_all_len = ID_COUNT * NODE_MAX_VALUES_COUNT * GLOBAL_DATA_STRUCT_LEN;

	uint32_t addr_FRAM = get_FRAM_addr(SELF_ID, 0);
	FRAM_Read(addr_FRAM, (uint8_t*) total_self_max_values, self_all_len);

	addr_FRAM = get_FRAM_addr(0, 0);
	FRAM_Read(addr_FRAM, (uint8_t*) total_node_max_values, nodes_all_len);

	/* USER CODE END 2 */

	/* Create the mutex(es) */
	/* definition and creation of SPIMutex */
	osMutexDef(SPIMutex);
	SPIMutexHandle = osMutexCreate(osMutex(SPIMutex));

	/* definition and creation of nodePresenceMutex */
	osMutexDef(nodePresenceMutex);
	nodePresenceMutexHandle = osMutexCreate(osMutex(nodePresenceMutex));

	/* definition and creation of selfLastDataMutex */
	osMutexDef(selfLastDataMutex);
	selfLastDataMutexHandle = osMutexCreate(osMutex(selfLastDataMutex));

	/* USER CODE BEGIN RTOS_MUTEX */
	/* add mutexes, ... */
	/* USER CODE END RTOS_MUTEX */

	/* Create the semaphores(s) */
	/* definition and creation of measureSem */
	osSemaphoreDef(measureSem);
	measureSemHandle = osSemaphoreCreate(osSemaphore(measureSem), 1);

	/* definition and creation of pauseSem */
	osSemaphoreDef(pauseSem);
	pauseSemHandle = osSemaphoreCreate(osSemaphore(pauseSem), 1);

	/* USER CODE BEGIN RTOS_SEMAPHORES */
	/* add semaphores, ... */
	/* USER CODE END RTOS_SEMAPHORES */

	/* USER CODE BEGIN RTOS_TIMERS */
	/* start timers, add new ones, ... */
	/* USER CODE END RTOS_TIMERS */

	/* Create the queue(s) */
	/* definition and creation of messageQueue */
	osMessageQDef(messageQueue, 8, Message_t);
	messageQueueHandle = osMessageCreate(osMessageQ(messageQueue), NULL);

	/* definition and creation of SPIQueue */
	osMessageQDef(SPIQueue, 16, uint32_t);
	SPIQueueHandle = osMessageCreate(osMessageQ(SPIQueue), NULL);

	/* USER CODE BEGIN RTOS_QUEUES */
	messageQueueHandle = xQueueCreate(16, sizeof(Message_t));
	SPIQueueHandle = xQueueCreate(16, sizeof(SPI_req_t));
	/* add queues, ... */
	/* USER CODE END RTOS_QUEUES */

	/* Create the thread(s) */
	/* definition and creation of defaultTask */
	osThreadDef(defaultTask, StartDefaultTask, osPriorityNormal, 0, 512);
	defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

	/* definition and creation of logMessageTask */
	osThreadDef(logMessageTask, startLogMessageTask, osPriorityBelowNormal, 0, 256);
	logMessageTaskHandle = osThreadCreate(osThread(logMessageTask), NULL);

	/* definition and creation of clientTask */
	osThreadDef(clientTask, startClientTask, osPriorityBelowNormal, 0, 256);
	clientTaskHandle = osThreadCreate(osThread(clientTask), NULL);

	/* definition and creation of serverTask */
	osThreadDef(serverTask, StartServerTask, osPriorityBelowNormal, 0, 256);
	serverTaskHandle = osThreadCreate(osThread(serverTask), NULL);

	/* definition and creation of heartBeatTask */
	osThreadDef(heartBeatTask, StartHeartBeatTask, osPriorityBelowNormal, 0, 256);
	heartBeatTaskHandle = osThreadCreate(osThread(heartBeatTask), NULL);

	/* definition and creation of AcquisitionTask */
	osThreadDef(AcquisitionTask, StartAcquisitionTask, osPriorityBelowNormal, 0, 256);
	AcquisitionTaskHandle = osThreadCreate(osThread(AcquisitionTask), NULL);

	/* definition and creation of masterTask */
	osThreadDef(masterTask, StartmasterTask, osPriorityBelowNormal, 0, 256);
	masterTaskHandle = osThreadCreate(osThread(masterTask), NULL);

	/* definition and creation of BroadcastSendTa */
	osThreadDef(BroadcastSendTa, StartBroadcastSendTask, osPriorityBelowNormal, 0, 256);
	BroadcastSendTaHandle = osThreadCreate(osThread(BroadcastSendTa), NULL);

	/* definition and creation of BroadcastReadTa */
	osThreadDef(BroadcastReadTa, StartBroadcastReadTask, osPriorityBelowNormal, 0, 256);
	BroadcastReadTaHandle = osThreadCreate(osThread(BroadcastReadTa), NULL);

	/* definition and creation of GatekeeperFRAM */
	osThreadDef(GatekeeperFRAM, StartGatekeeperFRAM, osPriorityBelowNormal, 0, 256);
	GatekeeperFRAMHandle = osThreadCreate(osThread(GatekeeperFRAM), NULL);

	/* definition and creation of RTCTask */
	osThreadDef(RTCTask, StartRTCTask, osPriorityBelowNormal, 0, 256);
	RTCTaskHandle = osThreadCreate(osThread(RTCTask), NULL);

	/* USER CODE BEGIN RTOS_THREADS */
	/* add threads, ... */
	/* USER CODE END RTOS_THREADS */

	/* Start scheduler */
	osKernelStart();

	/* We should never get here as control is now taken by the scheduler */
	/* Infinite loop */
	/* USER CODE BEGIN WHILE */
	while (1) {
		/* USER CODE END WHILE */

		/* USER CODE BEGIN 3 */
	}
	/* USER CODE END 3 */
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void) {
	RCC_OscInitTypeDef RCC_OscInitStruct = { 0 };
	RCC_ClkInitTypeDef RCC_ClkInitStruct = { 0 };

	/** Configure LSE Drive Capability
	 */
	HAL_PWR_EnableBkUpAccess();

	/** Configure the main internal regulator output voltage
	 */
	__HAL_RCC_PWR_CLK_ENABLE();
	__HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

	/** Initializes the RCC Oscillators according to the specified parameters
	 * in the RCC_OscInitTypeDef structure.
	 */
	RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSI | RCC_OSCILLATORTYPE_HSE;
	RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
	RCC_OscInitStruct.LSIState = RCC_LSI_ON;
	RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
	RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
	RCC_OscInitStruct.PLL.PLLM = 4;
	RCC_OscInitStruct.PLL.PLLN = 96;
	RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
	RCC_OscInitStruct.PLL.PLLQ = 4;
	RCC_OscInitStruct.PLL.PLLR = 2;
	if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
		Error_Handler();
	}

	/** Activate the Over-Drive mode
	 */
	if (HAL_PWREx_EnableOverDrive() != HAL_OK) {
		Error_Handler();
	}

	/** Initializes the CPU, AHB and APB buses clocks
	 */
	RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
	RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
	RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
	RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
	RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

	if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK) {
		Error_Handler();
	}
}

/**
 * @brief ADC1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_ADC1_Init(void) {

	/* USER CODE BEGIN ADC1_Init 0 */

	/* USER CODE END ADC1_Init 0 */

	ADC_ChannelConfTypeDef sConfig = { 0 };

	/* USER CODE BEGIN ADC1_Init 1 */

	/* USER CODE END ADC1_Init 1 */

	/** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
	 */
	hadc1.Instance = ADC1;
	hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
	hadc1.Init.Resolution = ADC_RESOLUTION_12B;
	hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
	hadc1.Init.ContinuousConvMode = DISABLE;
	hadc1.Init.DiscontinuousConvMode = DISABLE;
	hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
	hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T2_TRGO;
	hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
	hadc1.Init.NbrOfConversion = 3;
	hadc1.Init.DMAContinuousRequests = ENABLE;
	hadc1.Init.EOCSelection = ADC_EOC_SEQ_CONV;
	if (HAL_ADC_Init(&hadc1) != HAL_OK) {
		Error_Handler();
	}

	/** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
	 */
	sConfig.Channel = ADC_CHANNEL_5;
	sConfig.Rank = ADC_REGULAR_RANK_1;
	sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
	if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
		Error_Handler();
	}

	/** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
	 */
	sConfig.Channel = ADC_CHANNEL_6;
	sConfig.Rank = ADC_REGULAR_RANK_2;
	if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
		Error_Handler();
	}

	/** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
	 */
	sConfig.Channel = ADC_CHANNEL_4;
	sConfig.Rank = ADC_REGULAR_RANK_3;
	if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN ADC1_Init 2 */

	/* USER CODE END ADC1_Init 2 */

}

/**
 * @brief I2C1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_I2C1_Init(void) {

	/* USER CODE BEGIN I2C1_Init 0 */

	/* USER CODE END I2C1_Init 0 */

	/* USER CODE BEGIN I2C1_Init 1 */

	/* USER CODE END I2C1_Init 1 */
	hi2c1.Instance = I2C1;
	hi2c1.Init.Timing = 0x20303E5D;
	hi2c1.Init.OwnAddress1 = 0;
	hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
	hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
	hi2c1.Init.OwnAddress2 = 0;
	hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
	hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
	hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
	if (HAL_I2C_Init(&hi2c1) != HAL_OK) {
		Error_Handler();
	}

	/** Configure Analogue filter
	 */
	if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK) {
		Error_Handler();
	}

	/** Configure Digital filter
	 */
	if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN I2C1_Init 2 */

	/* USER CODE END I2C1_Init 2 */

}

/**
 * @brief RTC Initialization Function
 * @param None
 * @retval None
 */
static void MX_RTC_Init(void) {

	/* USER CODE BEGIN RTC_Init 0 */

	/* USER CODE END RTC_Init 0 */

	/* USER CODE BEGIN RTC_Init 1 */

	/* USER CODE END RTC_Init 1 */

	/** Initialize RTC Only
	 */
	hrtc.Instance = RTC;
	hrtc.Init.HourFormat = RTC_HOURFORMAT_24;
	hrtc.Init.AsynchPrediv = 127;
	hrtc.Init.SynchPrediv = 255;
	hrtc.Init.OutPut = RTC_OUTPUT_DISABLE;
	hrtc.Init.OutPutPolarity = RTC_OUTPUT_POLARITY_HIGH;
	hrtc.Init.OutPutType = RTC_OUTPUT_TYPE_OPENDRAIN;
	if (HAL_RTC_Init(&hrtc) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN RTC_Init 2 */

	/* USER CODE END RTC_Init 2 */

}

/**
 * @brief SPI4 Initialization Function
 * @param None
 * @retval None
 */
static void MX_SPI4_Init(void) {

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
	hspi4.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
	hspi4.Init.FirstBit = SPI_FIRSTBIT_MSB;
	hspi4.Init.TIMode = SPI_TIMODE_DISABLE;
	hspi4.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
	hspi4.Init.CRCPolynomial = 7;
	hspi4.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
	hspi4.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
	if (HAL_SPI_Init(&hspi4) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN SPI4_Init 2 */

	/* USER CODE END SPI4_Init 2 */

}

/**
 * @brief TIM2 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM2_Init(void) {

	/* USER CODE BEGIN TIM2_Init 0 */

	/* USER CODE END TIM2_Init 0 */

	TIM_ClockConfigTypeDef sClockSourceConfig = { 0 };
	TIM_MasterConfigTypeDef sMasterConfig = { 0 };

	/* USER CODE BEGIN TIM2_Init 1 */

	/* USER CODE END TIM2_Init 1 */
	htim2.Instance = TIM2;
	htim2.Init.Prescaler = 0;
	htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim2.Init.Period = 9600000 - 1;
	htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
	if (HAL_TIM_Base_Init(&htim2) != HAL_OK) {
		Error_Handler();
	}
	sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
	if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK) {
		Error_Handler();
	}
	sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
	sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
	if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN TIM2_Init 2 */

	/* USER CODE END TIM2_Init 2 */

}

/**
 * @brief USART3 Initialization Function
 * @param None
 * @retval None
 */
static void MX_USART3_UART_Init(void) {

	/* USER CODE BEGIN USART3_Init 0 */

	/* USER CODE END USART3_Init 0 */

	/* USER CODE BEGIN USART3_Init 1 */

	/* USER CODE END USART3_Init 1 */
	huart3.Instance = USART3;
	huart3.Init.BaudRate = 115200;
	huart3.Init.WordLength = UART_WORDLENGTH_8B;
	huart3.Init.StopBits = UART_STOPBITS_1;
	huart3.Init.Parity = UART_PARITY_NONE;
	huart3.Init.Mode = UART_MODE_TX_RX;
	huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
	huart3.Init.OverSampling = UART_OVERSAMPLING_16;
	huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
	huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
	if (HAL_UART_Init(&huart3) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN USART3_Init 2 */

	/* USER CODE END USART3_Init 2 */

}

/**
 * @brief USB_OTG_FS Initialization Function
 * @param None
 * @retval None
 */
static void MX_USB_OTG_FS_PCD_Init(void) {

	/* USER CODE BEGIN USB_OTG_FS_Init 0 */

	/* USER CODE END USB_OTG_FS_Init 0 */

	/* USER CODE BEGIN USB_OTG_FS_Init 1 */

	/* USER CODE END USB_OTG_FS_Init 1 */
	hpcd_USB_OTG_FS.Instance = USB_OTG_FS;
	hpcd_USB_OTG_FS.Init.dev_endpoints = 6;
	hpcd_USB_OTG_FS.Init.speed = PCD_SPEED_FULL;
	hpcd_USB_OTG_FS.Init.dma_enable = DISABLE;
	hpcd_USB_OTG_FS.Init.phy_itface = PCD_PHY_EMBEDDED;
	hpcd_USB_OTG_FS.Init.Sof_enable = ENABLE;
	hpcd_USB_OTG_FS.Init.low_power_enable = DISABLE;
	hpcd_USB_OTG_FS.Init.lpm_enable = DISABLE;
	hpcd_USB_OTG_FS.Init.vbus_sensing_enable = ENABLE;
	hpcd_USB_OTG_FS.Init.use_dedicated_ep1 = DISABLE;
	if (HAL_PCD_Init(&hpcd_USB_OTG_FS) != HAL_OK) {
		Error_Handler();
	}
	/* USER CODE BEGIN USB_OTG_FS_Init 2 */

	/* USER CODE END USB_OTG_FS_Init 2 */

}

/**
 * Enable DMA controller clock
 */
static void MX_DMA_Init(void) {

	/* DMA controller clock enable */
	__HAL_RCC_DMA2_CLK_ENABLE();

	/* DMA interrupt init */
	/* DMA2_Stream0_IRQn interrupt configuration */
	HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 5, 0);
	HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);

}

/**
 * @brief GPIO Initialization Function
 * @param None
 * @retval None
 */
static void MX_GPIO_Init(void) {
	GPIO_InitTypeDef GPIO_InitStruct = { 0 };
	/* USER CODE BEGIN MX_GPIO_Init_1 */
	/* USER CODE END MX_GPIO_Init_1 */

	/* GPIO Ports Clock Enable */
	__HAL_RCC_GPIOE_CLK_ENABLE();
	__HAL_RCC_GPIOC_CLK_ENABLE();
	__HAL_RCC_GPIOH_CLK_ENABLE();
	__HAL_RCC_GPIOA_CLK_ENABLE();
	__HAL_RCC_GPIOB_CLK_ENABLE();
	__HAL_RCC_GPIOD_CLK_ENABLE();
	__HAL_RCC_GPIOG_CLK_ENABLE();

	/*Configure GPIO pin Output Level */
	HAL_GPIO_WritePin(GPIOB, LD1_Pin | LD3_Pin | LD2_Pin, GPIO_PIN_RESET);

	/*Configure GPIO pin Output Level */
	HAL_GPIO_WritePin(USB_PowerSwitchOn_GPIO_Port, USB_PowerSwitchOn_Pin, GPIO_PIN_RESET);

	/*Configure GPIO pin Output Level */
	HAL_GPIO_WritePin(FRAM_NCS_GPIO_Port, FRAM_NCS_Pin, GPIO_PIN_SET);

	/*Configure GPIO pin : USER_Btn_Pin */
	GPIO_InitStruct.Pin = USER_Btn_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	HAL_GPIO_Init(USER_Btn_GPIO_Port, &GPIO_InitStruct);

	/*Configure GPIO pins : LD1_Pin LD3_Pin LD2_Pin */
	GPIO_InitStruct.Pin = LD1_Pin | LD3_Pin | LD2_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

	/*Configure GPIO pin : USB_PowerSwitchOn_Pin */
	GPIO_InitStruct.Pin = USB_PowerSwitchOn_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(USB_PowerSwitchOn_GPIO_Port, &GPIO_InitStruct);

	/*Configure GPIO pin : USB_OverCurrent_Pin */
	GPIO_InitStruct.Pin = USB_OverCurrent_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	HAL_GPIO_Init(USB_OverCurrent_GPIO_Port, &GPIO_InitStruct);

	/*Configure GPIO pin : FRAM_NCS_Pin */
	GPIO_InitStruct.Pin = FRAM_NCS_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(FRAM_NCS_GPIO_Port, &GPIO_InitStruct);

	/* EXTI interrupt init*/
	HAL_NVIC_SetPriority(EXTI15_10_IRQn, 5, 0);
	HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

	/* USER CODE BEGIN MX_GPIO_Init_2 */
	/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
uint32_t get_FRAM_addr(uint8_t id, uint8_t axis) {
	uint32_t addr;
	if (id == SELF_ID) {
		addr = axis * SELF_MAX_VALUES_COUNT * AXIS_DATA_STRUCT_LEN; //number_struct*10 car self
		// si x -> 0
		// si y -> 1 * 1 * 10 structure * 10octets
		// si z -> 2 * 1 * 10 structure * 10octets
		return addr;
	} else {
		addr = 3 * SELF_MAX_VALUES_COUNT * AXIS_DATA_STRUCT_LEN + // du à la structure de self
				id * GLOBAL_DATA_STRUCT_LEN * NODE_MAX_VALUES_COUNT; // du à la structure des précédents id
		return addr;
	}
}

float mV_to_g(uint16_t tension) {
	return (float) tension / SENSIVITY_ACC;
}

//float mV_to_g(uint16_t tension) {
//	return (tension - MV_0G) / SENSIVITY_ACC;
//}

bool Peak_Detection(int16_t value) {
	static int16_t last_value = 0;
	static bool already_detected = false;
	bool detection = false;

	if (value > last_value && last_value > 0) {
		already_detected = false;
	} else if (value < last_value && last_value > 0) {
		if (!already_detected) {
			detection = true;
			already_detected = true;
		}
	} else if (value < last_value && last_value < 0) {
		already_detected = false;
	} else if (value > last_value && last_value < 0) {
		if (!already_detected) {
			detection = true;
			already_detected = true;
		}
	}

	last_value = value;
	return detection;
}

bool Detection() {
	uint8_t node_detection_counter = 0;
	uint8_t valid_node_counter = 0;

	osMutexWait(selfLastDataMutexHandle, osWaitForever);

	float self_max_RMS_g = mV_to_g(lasts_self_max_values[lasts_self_max_value_index].RMS);
//	log_message("Self max mV value : %" PRIu16, lasts_self_max_values[lasts_self_max_value_index].RMS);
//	log_message("Self max g value : %.2f", self_max_RMS_g);
	uint32_t epoch_self = lasts_self_max_values[lasts_self_max_value_index].epoch;
	osMutexRelease(selfLastDataMutexHandle);

	if (self_max_RMS_g > G_THRESHOLD_MAX || self_max_RMS_g < G_THRESHOLD_MIN) {
//		log_message("SELF TOO HIGH");
		node_detection_counter++;

		osMutexRelease(selfLastDataMutexHandle);

		for (int8_t i = 0; i < ID_COUNT; i++) {
			if (lasts_node_max_values[i][0].epoch > epoch_self - 80) {
				valid_node_counter++;
				float node_max_RMS_g = mV_to_g(lasts_node_max_values[i][0].RMS);
//				log_message("Node : %u max g value : %.2f", i, node_max_RMS_g);
				if (node_max_RMS_g > G_THRESHOLD_MAX || node_max_RMS_g < G_THRESHOLD_MIN) {
					node_detection_counter++;
					log_message("ID : %u TOO HIGH", i);
				}
			} else {
//				log_message("Node : %u epoch dismatch", i);
//				log_message("Node : %" PRIu32 "Self : %" PRIu32, lasts_node_max_values[i][0].epoch, epoch_self);
			}
		}
	}
	log_message("Total Node : %u , Alarm node : %u (Self included)", valid_node_counter + 1, node_detection_counter);
//	log_message("Alarm value needed : %.2f", fmaxf((float) valid_node_counter * ALARM_RATIO, (float) 1.0));
	if (node_detection_counter > fmaxf((float) valid_node_counter * ALARM_RATIO, (float) 1.0)) {
		return true; //détection
	} else {
		return false;
	}
}

uint8_t bcd_to_dec(uint8_t val) {
	return ((val >> 4) * 10) + (val & 0x0F);
}

uint8_t dec_to_bcd(uint8_t val) {
	return ((val / 10) << 4) | (val % 10);
}

void Send_message(char *message) {
	uint8_t Lenght = strlen(message);
	char End = '\n';

	HAL_UART_Transmit(&huart3, (uint8_t*) message, Lenght, HAL_MAX_DELAY);
	HAL_UART_Transmit(&huart3, (uint8_t*) &End, 1, HAL_MAX_DELAY);
}

void format_presence_json(char *buffer, uint8_t buffer_size) {
//	char *test = "test timestamp";
	struct tm *tm_info = gmtime((time_t*) &epoch);
	char timestamp_buffer[25];

	if (tm_info != NULL) {
		strftime(timestamp_buffer, sizeof(timestamp_buffer), "%Y-%m-%dT%H:%M:%SZ", tm_info);
		printf("Timestamp : %s\n", timestamp_buffer);
	}

	snprintf(buffer, buffer_size, "{\"type\": \"presence\",\"id\": \"nucleo-0%u\",\"ip\": \"%s\",\"timestamp\": \"%s\"}",
	ID, ip4addr_ntoa(&gnetif.ip_addr), timestamp_buffer);
}

static bool json_get_string(const char *json, const char *key, char *dest, size_t max_len) {
	char *pos = strstr(json, key);
	if (!pos)
		return false;

	pos = strchr(pos + strlen(key), ':');
	if (!pos)
		return false;

	pos = strchr(pos + 1, '"');
	if (!pos)
		return false;
	pos++; // Début de la valeur

	char *end = strchr(pos, '"');
	if (!end)
		return false;

	size_t len = end - pos;
	if (len >= max_len)
		len = max_len - 1;

	strncpy(dest, pos, len);
	dest[len] = '\0';
	return true;
}

static bool json_get_uint16(const char *json, const char *key, uint16_t *out_val) {
	char *pos = strstr(json, key); // ptr of index of first occurrence of string
	if (!pos)
		return false;

	pos = strchr(pos + strlen(key), ':'); // ptr of index of first occurrence of character
	if (!pos)
		return false;
	pos++; // next character

	*out_val = (uint16_t) strtol(pos, NULL, 10); // str to long int, ignore all spaces
	return true;
}

static bool json_get_id(const char *json, uint8_t *out_val) {
	char *pos = strchr(json, '-'); // ptr of index of first occurrence of character
	if (!pos)
		return false;
	pos++; // next character

	*out_val = (uint8_t) strtol(pos, NULL, 10); // str to long int, ignore all spaces, base 10
	return true;
}

bool process_data_message(const char *rx_buffer, const uint8_t buf_len, Global_acc_data_t *node_acc_data, uint8_t *id) {
	char id_char[10];
//	uint8_t id;
	char timestamp[24];
	int year, month, day, hour, min, sec;
	uint32_t msg_epoch;

	uint16_t RMS;

	if (!json_get_string(rx_buffer, "id", id_char, sizeof(id_char))) {
		return false;
	}
	if (!json_get_id(id_char, id)) {
		return false;
	}
	if (!json_get_string(rx_buffer, "timestamp", timestamp, sizeof(timestamp))) {
		return false;
	}
	if (!json_get_uint16(rx_buffer, "Norme RMS", &RMS)) {
		return false;
	}

	if (sscanf(timestamp, "%d-%d-%dT%d:%d:%dZ", &year, &month, &day, &hour, &min, &sec) == 6) {
		msg_epoch = (uint32_t) get_epoch_time(sec, min, hour, day, month, year);

		log_message("Epoch time : %" PRIu32, msg_epoch);
	} else {
		log_message("Epoch time : Format invalide.");
		return false;
	}

	node_acc_data->RMS = RMS;
	node_acc_data->epoch = msg_epoch;

	log_message("{\"type\": \"data\",\"id\": \"nucleo-%02u\",\"timestamp\": \"%s\","
			"\"acceleration\": {\"Norme RMS\": %d},\"status\": \"normal\"}", *id, timestamp, RMS);

	return true;
}

bool process_presence_message(const char *rx_buffer, const uint8_t buf_len, const ip_addr_t *sender_ip) {
	char id_char[10];
	uint8_t id;
	char ip_char[20];
	char timestamp[24];

	if (!json_get_string(rx_buffer, "id", id_char, sizeof(id_char))) {
		log_message("BROAD : msg process error : id char");
		return false;
	}
	if (!json_get_id(id_char, &id)) {
		log_message("BROAD : msg process error : id num");
		return false;
	}
	if (id >= ID_COUNT) {
		log_message("BROAD : Invalid ID %u", id);
		return false;
	}
	if (!json_get_string(rx_buffer, "ip", ip_char, sizeof(ip_char))) {
		log_message("BROAD : msg process error : ip char");
		return false;
	}
	if (!json_get_string(rx_buffer, "timestamp", timestamp, sizeof(timestamp))) {
		log_message("BROAD : msg process error : timestamp char");
		return false;
	}

	osMutexWait(nodePresenceMutexHandle, osWaitForever);
	nodes_presence[id].ip = *sender_ip;
	nodes_presence[id].epoch = epoch;
	osMutexRelease(nodePresenceMutexHandle);

//	snprintf(rx_buffer, buf_len,
//			"{\"type\": \"presence\",\"id\": \"nucleo-%02u\",\"ip\": \"%s\",\"timestamp\": \"%s\"}",
//			id, ip_char, timestamp);
//	log_message(rx_buffer);

//	log_message("{\"type\": \"presence\",\"id\": \"nucleo-%02u\",\"ip\": \"%s\",\"timestamp\": \"%s\"}",
//			id, ip_char, timestamp);

	return true;
}

//bool parse_json_message(const char *raw_data, size_t data_len, Message_data_t *msg) {
//    if (!raw_data || !msg || data_len == 0) return false;
//
//    // 1. Déclaration avec une taille explicite de 256 octets
//    char buf[256];
//    size_t copy_len = (data_len < sizeof(buf) - 1) ? data_len : (sizeof(buf) - 1);
//    memcpy(buf, raw_data, copy_len);
//    buf[copy_len] = '\0';
//
//    memset(msg, 0, sizeof(Message_data_t));
//
//    // 2. Déclaration avec une taille explicite de 32 octets
//    char temp_str[32];
//    if (!json_get_string(buf, "\"type\"", temp_str, sizeof(temp_str))) {
//        return false;
//    }
//
//    if (strcmp(temp_str, "data") == 0) {
//        msg->type = TYPE_DATA;
//    } else if (strcmp(temp_str, "presence") == 0) {
//        msg->type = TYPE_PRESENCE;
//    } else {
//        return false;
//    }
//
//    // 3. Lecture de l'ID ("nucleo-01" -> 1)
//    if (json_get_string(buf, "\"id\"", temp_str, sizeof(temp_str))) {
//        char *dash = strchr(temp_str, '-');
//        if (dash && *(dash + 1) != '\0') {
//            msg->id_num = (uint8_t)strtol(dash + 1, NULL, 10);
//        }
//    }
//
//    // 4. Lecture du timestamp
//    json_get_string(buf, "\"timestamp\"", msg->timestamp, sizeof(msg->timestamp));
//
//    // 5. Champs spécifiques selon le type
//    if (msg->type == TYPE_PRESENCE) {
//        json_get_string(buf, "\"ip\"", msg->ip, sizeof(msg->ip));
//        msg->status = STATUS_NORMAL;
//    }
//    else if (msg->type == TYPE_DATA) {
//        char *accel_ptr = strstr(buf, "\"acceleration\"");
//        if (accel_ptr) {
//        	json_get_uint16(accel_ptr, "\"x\"", &msg->acceleration.x);
//        	json_get_uint16(accel_ptr, "\"y\"", &msg->acceleration.y);
//        	json_get_uint16(accel_ptr, "\"z\"", &msg->acceleration.z);
//        }
//
//        if (json_get_string(buf, "\"status\"", temp_str, sizeof(temp_str))) {
//            msg->status = (strcmp(temp_str, "alerte") == 0) ? STATUS_ALERTE : STATUS_NORMAL;
//        }
//    }
//
//    return true;
//}

void log_message(const char *format, ...) {
	Message_t msg;

	va_list args;
	va_start(args, format);
	vsnprintf(msg.text, sizeof(msg.text), format, args);
	va_end(args);

//	osMessagePut(messageQueueHandle, &msg, 0);
	xQueueSend(messageQueueHandle, &msg, 0);
//	Send_message(msg.text);
}

//void sync_rtc_with_ntp() {
//	ip_addr_t ntp_ip;
//	const char *hostname = NTP_SERVER;
//	if (netif_is_up(&gnetif) && !ip_addr_isany(&gnetif.ip_addr)) {
//		ip_addr_t ip;
//		err_t err = dns_gethostbyname(hostname, &ntp_ip, NULL, NULL);
//
//		if (err == ERR_OK) {
//			log_message("NTP server found : %s.\r\n", ipaddr_ntoa(&ip));
//			ntp_pcb = udp_new();
//			if (ntp_pcb != NULL) {
//				udp_recv(ntp_pcb, ntp_receive, NULL);
//				uint8_t ntp_request[48] = { 0 };
//				ntp_request[0] = 0x1B; // LI = 0, VN = 3, Mode = 3 (client)
//				struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, sizeof(ntp_request),
//						PBUF_RAM);
//				memcpy(p->payload, ntp_request, sizeof(ntp_request));
//				udp_connect(ntp_pcb, &ntp_ip, NTP_PORT);
//				udp_send(ntp_pcb, p);
//				pbuf_free(p);
//			} else {
//				log_message("Failed to sync. time!\r\n");
//			}
//		} else {
//			log_message("Failed to resolve NTP_SERVER name (%d)!\r\n", err);
//		}
//	} else {
//		log_message("Device is not ready!\r\n");
//	}
//}

//void sync_rtc_with_ntp() {
//	ip_addr_t ntp_ip;
//
//	IP4_ADDR(&ntp_ip, 192, 168, 10, 165);
//
//	if (netif_is_up(&gnetif) && !ip_addr_isany(&gnetif.ip_addr)) {
////		log_message("NTP server found : %s.\r\n", ipaddr_ntoa(&ntp_ip));
//		ntp_pcb = udp_new();
//
//		if (ntp_pcb != NULL) {
//			udp_recv(ntp_pcb, ntp_receive, NULL);
//			uint8_t ntp_request[48] = { 0 };
//			ntp_request[0] = 0x1B; // LI = 0, VN = 3, Mode = 3 (client)
//
//			struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, sizeof(ntp_request),
//					PBUF_RAM);
//			memcpy(p->payload, ntp_request, sizeof(ntp_request));
//			udp_connect(ntp_pcb, &ntp_ip, NTP_PORT);
//			udp_send(ntp_pcb, p);
//			pbuf_free(p);
//		} else {
//			log_message("Failed to sync. time!\r\n");
//		}
//	} else {
//		log_message("Device is not ready!\r\n");
//	}
//}
//
//void ntp_receive(void *arg, struct udp_pcb *pcb, struct pbuf *p,
//		const ip_addr_t *addr, u16_t port) {
//	if (p->len >= 48) {
//		uint32_t timestamp;
//		memcpy(&timestamp, (uint8_t*) p->payload + 40, 4);
//		timestamp = ntohl(timestamp);
//		log_message("Timestamp : %" PRIu32, timestamp);
//		time_t rawtime = timestamp;
////		struct tm *timeinfo = gmtime(&rawtime);
//		timeinfo = gmtime(&rawtime);
//		RTC_TimeTypeDef sTime;
//		RTC_DateTypeDef sDate;
//		sTime.Hours = timeinfo->tm_hour;
//		sTime.Minutes = timeinfo->tm_min;
//		sTime.Seconds = timeinfo->tm_sec;
//		sDate.Year = timeinfo->tm_year - 100; // STM32: année depuis 2000
//		sDate.Month = timeinfo->tm_mon + 1;
//		sDate.Date = timeinfo->tm_mday;
//		sDate.WeekDay = timeinfo->tm_wday + 1;
//		snprintf(NTP_timestamp_char, sizeof(NTP_timestamp_char),
//				"NTP : 20%02u-%02u-%02uT%02u:%02u:%02uZ", sDate.Year,
//				sDate.Month, sDate.Date, sTime.Hours, sTime.Minutes,
//				sTime.Seconds);
//		log_message(NTP_timestamp_char);
////		HAL_RTC_SetTime(&hrtc, &sTime, RTC_FORMAT_BIN);
////		HAL_RTC_SetDate(&hrtc, &sDate, RTC_FORMAT_BIN);
//		is_synced = true;
//	}
//	pbuf_free(p);
//	udp_remove(pcb);
//}

bool sync_rtc_with_ntp(struct netconn *conn, ip_addr_t *ip, uint8_t *ntp_request, uint16_t req_len) {
	bool success = false;
	if (!netif_is_up(&gnetif) || ip_addr_isany(&gnetif.ip_addr)) {
		log_message("NTP : Device is not ready!\r\n");
		return success;
	}

	conn = netconn_new(NETCONN_UDP); // New UDP connection
	if (conn == NULL) {
		log_message("NTP : Failed to create netconn!\r\n");
		return success;
	}
	netconn_set_recvtimeout(conn, 2000);

	if (netconn_connect(conn, ip, NTP_PORT) == ERR_OK) {
		struct netbuf *send_buf = netbuf_new(); // Create an empty buffer
		if (send_buf != NULL) {
			void *data = netbuf_alloc(send_buf, req_len); // Allocate a memory space for the message
			if (data != NULL) {
				memcpy(data, ntp_request, req_len); // Copy the message in the buffer
				if (netconn_send(conn, send_buf) == ERR_OK) {
					struct netbuf *recv_buf = NULL;

					if (netconn_recv(conn, &recv_buf) == ERR_OK && recv_buf != NULL) {
						uint16_t len;
						uint8_t *rx_data;
						netbuf_data(recv_buf, (void**) &rx_data, &len);

						if (len >= 48 && rx_data != NULL) {
							uint32_t timestamp;
							memcpy(&timestamp, rx_data + 40, 4);
							timestamp = ntohl(timestamp);

							time_t rawtime = timestamp;
							timeinfo = gmtime(&rawtime);
//							config_RTC(); // Mise à jour de la RTC I2C
							success = true;
//							is_synced = true;
							log_message("NTP : Sync OK : %" PRIu32, timestamp);
						} else {
							log_message("NTP : Length error! % \r\n" PRIu16, req_len);
						}
						netbuf_delete(recv_buf);
					} else {
						log_message("NTP : Receive error!\r\n");
					}
				} else {
					log_message("NTP : Send error!\r\n");
				}

			} else {
				log_message("NTP : Alloc Buffer error!\r\n");
			}
			netbuf_delete(send_buf);
		} else {
			log_message("NTP : Buffer error!\r\n");
		}
	} else {
		log_message("NTP : Failed to connect to NTP!\r\n");
	}

	netconn_delete(conn);
	return success;
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc) {
	osSemaphoreRelease(measureSemHandle);
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
	if (GPIO_Pin == USER_Btn_Pin) {
		HAL_GPIO_TogglePin(LD3_GPIO_Port, LD3_Pin);
		osSemaphoreRelease(pauseSemHandle);
	}
}

uint32_t read_RTC() {
	uint8_t RTC_start_addr = 0;
	HAL_I2C_Master_Transmit(&hi2c1, RTC_write, &RTC_start_addr, 1, HAL_MAX_DELAY);
	HAL_I2C_Master_Receive(&hi2c1, RTC_read, RTC_read_buffer, RTC_hour_len - 1, HAL_MAX_DELAY);

	uint8_t sec = bcd_to_dec(RTC_read_buffer[0] & 0x7F);
	uint8_t min = bcd_to_dec(RTC_read_buffer[1] & 0x7F);
	uint8_t hour = bcd_to_dec(RTC_read_buffer[2] & 0x3F);
	uint8_t day = bcd_to_dec(RTC_read_buffer[4] & 0x3F);
	uint8_t month = bcd_to_dec(RTC_read_buffer[5] & 0x1F);
	uint8_t year = bcd_to_dec(RTC_read_buffer[6]);

	snprintf(RTC_timestamp_char, sizeof(RTC_timestamp_char), "RTC : 20%02u-%02u-%02uT%02u:%02u:%02uZ", year, month, day, hour, min, sec);
//	log_message(RTC_timestamp_char);

	return get_epoch_time(sec, min, hour, day, month, year);
}

uint32_t get_epoch_time(uint8_t sec, uint8_t min, uint8_t hour, uint8_t day, uint8_t month, uint8_t year) {
	struct tm t = { 0 };

	t.tm_sec = sec;
	t.tm_min = min;
	t.tm_hour = hour;
	t.tm_mday = day;
	t.tm_mon = month - 1;     // depuis janvier (0 - 11) -> - 1
	t.tm_year = year + 100;    // années depuis 1900
	t.tm_isdst = 0;             // desactive changement d'heure

	time_t epoch = mktime(&t);
	return (uint32_t) epoch;
}

void config_RTC() {
//	uint8_t RTC_HOUR_CONFIG[] = { //16h30m00s lundi 16 November 2026
//		0b00,
//	    0b00000000, // secondes : STOP + 3x 10 SEC + 4x 1 SEC
//	    0b00010000, // minutes : OF + 3x 10MIN + 4x 1 MIN
//	    0b00010100, // CENT_HOURS : CENT_EN + CENT + 2x 10HOUR + 4x 1HOUR
//	    0b00000010, // DAY : 5x RSVD + 3xDAY (Dimanche - samedi)
//	    0b00010110, // DATE : 2x RSVD + 2x 10 DATE + 4x 1 DATE
//	    0b00010001, // MONTH : 3x RSVD + 1x 10 MONTH + 4x 1 MONTH
//	    0b00100110 // YEARS : 4x 10 YEARS + 4x 1 YEARS
//	};

	RTC_HOUR_CONFIG[1] = dec_to_bcd(timeinfo->tm_sec) & 0x7F;
	RTC_HOUR_CONFIG[2] = dec_to_bcd(timeinfo->tm_min) & 0x7F;
	RTC_HOUR_CONFIG[3] = dec_to_bcd(timeinfo->tm_hour) & 0x3F;
	RTC_HOUR_CONFIG[4] = dec_to_bcd(timeinfo->tm_wday + 1) & 0x07;
	RTC_HOUR_CONFIG[5] = dec_to_bcd(timeinfo->tm_mday) & 0x3F;
	RTC_HOUR_CONFIG[6] = dec_to_bcd(timeinfo->tm_mon + 1) & 0x1F;
	RTC_HOUR_CONFIG[7] = dec_to_bcd(timeinfo->tm_year - 100);

//	char test[30];
//	uint8_t sec = bcd_to_dec(RTC_HOUR_CONFIG[1] & 0x7F);
//	uint8_t min = bcd_to_dec(RTC_HOUR_CONFIG[2] & 0x7F);
//	uint8_t hour = bcd_to_dec(RTC_HOUR_CONFIG[3] & 0x3F);
//	uint8_t day = bcd_to_dec(RTC_HOUR_CONFIG[5] & 0x3F);
//	uint8_t month = bcd_to_dec(RTC_HOUR_CONFIG[6] & 0x1F);
//	uint8_t year = bcd_to_dec(RTC_HOUR_CONFIG[7]);
//
//	snprintf(test, sizeof(test), "TEST : 20%02u-%02u-%02uT%02u:%02u:%02uZ",
//			         year, month, day, hour, min, sec);
//	log_message(test);

	HAL_I2C_Master_Transmit(&hi2c1, RTC_write, RTC_HOUR_CONFIG, RTC_hour_len,
	HAL_MAX_DELAY);
}

static void FRAM_Write(uint32_t addr, uint8_t *data, uint16_t length) {
	uint8_t conf[4];

	conf[0] = WREN;
	HAL_GPIO_WritePin(FRAM_NCS_GPIO_Port, FRAM_NCS_Pin, GPIO_PIN_RESET);
	HAL_SPI_Transmit(&hspi4, &conf[0], 1, 100);
	HAL_GPIO_WritePin(FRAM_NCS_GPIO_Port, FRAM_NCS_Pin, GPIO_PIN_SET);

	conf[0] = WRITE;
	conf[1] = (uint8_t) ((addr >> 16) & 0xFF);
	conf[2] = (uint8_t) ((addr >> 8) & 0xFF);
	conf[3] = (uint8_t) (addr & 0xFF);

	HAL_GPIO_WritePin(FRAM_NCS_GPIO_Port, FRAM_NCS_Pin, GPIO_PIN_RESET);
	HAL_SPI_Transmit(&hspi4, conf, 4, 100);
	HAL_SPI_Transmit(&hspi4, data, length, 100);
	HAL_GPIO_WritePin(FRAM_NCS_GPIO_Port, FRAM_NCS_Pin, GPIO_PIN_SET);
}

static void FRAM_Read(uint32_t addr, uint8_t *data, uint16_t length) {
	uint8_t conf[4];

	conf[0] = READ;
	conf[1] = (uint8_t) ((addr >> 16) & 0xFF);
	conf[2] = (uint8_t) ((addr >> 8) & 0xFF);
	conf[3] = (uint8_t) (addr & 0xFF);

	HAL_GPIO_WritePin(FRAM_NCS_GPIO_Port, FRAM_NCS_Pin, GPIO_PIN_RESET);
	HAL_SPI_Transmit(&hspi4, conf, 4, 100);
	HAL_SPI_Receive(&hspi4, data, length, 100);
	HAL_GPIO_WritePin(FRAM_NCS_GPIO_Port, FRAM_NCS_Pin, GPIO_PIN_SET);
}

//uint32_t get_FRAM_addr(uint8_t id, uint8_t axis) {
//	uint32_t addr;
//	if (id == self) {
//		addr = axis * SELF_MAX_VALUES_COUNT * DATA_STRUCT_LEN; //number_struct*10 car self
//		// si x -> 0
//		// si y -> 1 * 1 * 10 structure * 10octets
//		// si z -> 2 * 1 * 10 structure * 10octets
//		return addr;
//	} else {
//		addr = 3 * SELF_MAX_VALUES_COUNT * DATA_STRUCT_LEN + // du à la structure de self
//				id * NODE_MAX_VALUES_COUNT * DATA_STRUCT_LEN * 3 + // du à la structure des précédents id
//				axis * NODE_MAX_VALUES_COUNT * DATA_STRUCT_LEN; // data name structure
//		return addr;
//	}
//}

/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
 * @brief  Function implementing the defaultTask thread.
 * @param  argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void const *argument) {
	/* init code for LWIP */
	MX_LWIP_Init();
	/* USER CODE BEGIN 5 */
//	HAL_TIM_Base_Start_IT(&htim2);
	HAL_TIM_Base_Start(&htim2);

//	read_RTC();

	osSemaphoreWait(measureSemHandle, 0); // take the default available semaphore
	HAL_ADC_Start_DMA(&hadc1, (uint32_t*) adc_value, 3);

	while (!is_synced) {
	    osDelay(100);
	}

	/* Infinite loop */
	for (;;) {
		if (pause == true) {
			osThreadSuspend(defaultTaskHandle);
		}

		osDelay(1000);

		osMutexWait(nodePresenceMutexHandle, osWaitForever);

		for (int i = 0; i < ID_COUNT; i++) {
			if (epoch - nodes_presence[i].epoch < 40) {
				if (nodes_presence[i].is_active == false) {
					log_message("Active Node : ID = %02u", i);
				}
				nodes_presence[i].is_active = true;
			} else {
				if (nodes_presence[i].is_active == true) {
					log_message("Inactive Node : ID = %02u", i);
				}
				nodes_presence[i].is_active = false;
			}
		}

		osMutexRelease(nodePresenceMutexHandle);

		osMutexWait(selfLastDataMutexHandle, osWaitForever);

		for (uint16_t j = 0; j < SELF_MAX_VALUES_COUNT; j++) {
			if (epoch - lasts_self_max_values[j].epoch > 60) {
				memset(&lasts_self_max_values[j], 0, GLOBAL_DATA_STRUCT_LEN);
			}
		}

		lasts_self_min_value_index = 0;
		lasts_self_max_value_index = 0;

		for (uint16_t j = 1; j < SELF_MAX_VALUES_COUNT; j++) {
		    if (lasts_self_max_values[j].RMS < lasts_self_max_values[lasts_self_min_value_index].RMS) {
		    	lasts_self_min_value_index = j;
		    }
		    if (lasts_self_max_values[j].RMS > lasts_self_max_values[lasts_self_max_value_index].RMS) {
		        lasts_self_max_value_index = j;
		    }
		}

		osMutexRelease(selfLastDataMutexHandle);

		if (Detection()) {
			log_message("On va tous mourir");
			alarm = true;
		}

		if (alarm) {
			HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
		}

//		log_message(ip4addr_ntoa(&gnetif.ip_addr));
	}
	/* USER CODE END 5 */
}

/* USER CODE BEGIN Header_startLogMessageTask */
/**
 * @brief Function implementing the logMessageTask thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_startLogMessageTask */
void startLogMessageTask(void const *argument) {
	/* USER CODE BEGIN startLogMessageTask */
	/* Infinite loop */
	Message_t msg;

	while (!is_synced) {
	    osDelay(100);
	}

	for (;;) {
		if (pause == true) {
			osThreadSuspend(logMessageTaskHandle);
		}
//		osDelay(50);
		xQueueReceive(messageQueueHandle, &msg, portMAX_DELAY);
		Send_message(msg.text);

//		osEvent evt = osMessageGet(messageQueueHandle, portMAX_DELAY);
//		if (evt.status == osEventMessage) {
////			HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
//			msg = *(Message_t*) evt.value.p;
////			osMutexWait(uartMutexHandle, osWaitForever); //not necessary
////			HAL_UART_Transmit(&huart3, &msg.text, strlen(msg.text), HAL_MAX_DELAY);
////			Send_message(&msg.text);
//			Send_message(msg.text);
////			osMutexRelease(uartMutexHandle); //not necessary
//		}
	}
	/* USER CODE END startLogMessageTask */
}

/* USER CODE BEGIN Header_startClientTask */
/**
 * @brief Function implementing the clientTask thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_startClientTask */
void startClientTask(void const *argument) {
	/* USER CODE BEGIN startClientTask */

	while (!is_synced) {
	    osDelay(100);
	}

	/* Infinite loop */
	for (;;) {
		if (pause == true) {
			osThreadSuspend(clientTaskHandle);
		}

		struct netconn *conn;
//		ip_addr_t server_ip;
		err_t err;

		while (!netif_is_up(&gnetif) || ip_addr_isany(&gnetif.ip_addr)) {
			osDelay(200);
		}

//		IP4_ADDR(&server_ip, 192, 168, 1, 7); //use your own computer IP for testing with the python code
//		IP4_ADDR(&server_ip, 192, 168, 10, 165);
		osMutexWait(nodePresenceMutexHandle, osWaitForever);
		for (int i = 0; i < ID_COUNT; i++) {
			if (i == ID) {
				continue;
			}
			if (nodes_presence[i].is_active == true) {
				conn = netconn_new(NETCONN_TCP);
				if (conn != NULL) {
					//				err = netconn_connect(conn, &server_ip, 12345);
					err = netconn_connect(conn, &nodes_presence[i].ip, 12345);
					if (err == ERR_OK) {
						char json[128];

						struct tm *tm_info = gmtime((time_t*) &epoch);
						char timestamp_buffer[25];

						if (tm_info != NULL) {
							strftime(timestamp_buffer, sizeof(timestamp_buffer), "%Y-%m-%dT%H:%M:%SZ", tm_info);
							printf("Timestamp : %s\n", timestamp_buffer);
						}

						char status[10];
						if (alarm == false) {
							strcpy(status, "normal");
						} else {
							strcpy(status, "alerte");
						}

						osMutexWait(selfLastDataMutexHandle, osWaitForever);

						snprintf(json, sizeof(json), "{\"type\": \"data\",\"id\": \"nucleo-%02u\",\"timestamp\": \"%s\","
								"\"acceleration\": {\"Norme RMS\": %d},\"status\": \"%s\"}",
						ID, timestamp_buffer, lasts_self_max_values[lasts_self_max_value_index].RMS, status);

						osMutexRelease(selfLastDataMutexHandle);

						log_message("[CLIENT] Sending : %s\r\n", json);
						netconn_write(conn, json, strlen(json), NETCONN_COPY);
					} else {
						log_message("[CLIENT] Could not reach server.\r\n");
					}
					netconn_close(conn);
					netconn_delete(conn);
				} else {
					log_message("[CLIENT] No connection available.\r\n");
				}
			}
		}
		osMutexRelease(nodePresenceMutexHandle);
		osDelay(5000);
	}
	/* USER CODE END startClientTask */
}

/* USER CODE BEGIN Header_StartServerTask */
/**
 * @brief Function implementing the serverTask thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartServerTask */
void StartServerTask(void const *argument) {
	/* USER CODE BEGIN StartServerTask */
	/* Infinite loop */
	struct netconn *conn, *newconn;
	struct netbuf *buf;
	char *data;
	u16_t len;

	conn = netconn_new(NETCONN_TCP);
	netconn_bind(conn, IP_ADDR_ANY, 12345);
	netconn_listen(conn);
//	netconn_set_recvtimeout(conn, 1000);

//	Message_data_t data_test;
	while (!netif_is_up(&gnetif) || ip_addr_isany(&gnetif.ip_addr)) {
		osDelay(200);
	}

	while (!is_synced) {
	    osDelay(100);
	}


	/* Infinite loop inside task */
	for (;;) {
		if (pause == true) {
			osThreadSuspend(serverTaskHandle);
		}
		if (netconn_accept(conn, &newconn) == ERR_OK) {
			if (netconn_recv(newconn, &buf) == ERR_OK) {
				netbuf_data(buf, (void**) &data, &len); // without end of string character
				data[len] = '\0';
				log_message("[SERVER] Received : %s\r\n.", data);

				Global_acc_data_t node_acc_data;
				uint8_t id;

				if (process_data_message(data, len, &node_acc_data, &id) && id < ID_COUNT) {
					osMutexWait(SPIMutexHandle, osWaitForever);
					// Traitement supplémentaire nécessaire pour la gestion de plusieurs valeurs enregistrées
					total_node_max_values[id][0] = node_acc_data;

					// TEMPORARY !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
					lasts_node_max_values[id][0] = node_acc_data;
					// !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!

					log_message("[SERVER] Received : RMS : %" PRIu16 ", Epoch : %" PRIu32, node_acc_data.RMS, node_acc_data.epoch);

					uint32_t addr_FRAM = get_FRAM_addr(id, 0);

					SPI_req_t SPI_req = { .Read_NWrite = 0, .addr_FRAM = addr_FRAM, .length = 1 * GLOBAL_DATA_STRUCT_LEN, .ptr_data = (uint32_t*) &total_node_max_values[id][0] };

					osMutexRelease(SPIMutexHandle);

					xQueueSend(SPIQueueHandle, &SPI_req, 0);
				}

//				log_message("[SERVER] Received : %.*s\r\n.", len, data); // Force l'arret de la lecture après len
//				if (parse_json_message(data, strlen(data), &data_test)) {
//					log_message("Test : %s | X=%d Y=%d Z=%d\r\n",
//							STATUS_STRINGS[data_test.status],
//							data_test.acceleration.x,
//							data_test.acceleration.y,
//							data_test.acceleration.z);
//				}
//				char buffer[192];
//				format_json_compact(buffer, sizeof(buffer), &data_test);
//				log_message("[SERVER] Received : %s\r\n.", buffer);

				netbuf_delete(buf);
//				Send_message(data);
			} else {
				log_message("[SERVER] No reception.\r\n");
			}
			netconn_close(newconn);
			netconn_delete(newconn);
		} else {
			// no client connection at the moment
		}
		osDelay(50);
	}
	/* USER CODE END StartServerTask */
}

/* USER CODE BEGIN Header_StartHeartBeatTask */
/**
 * @brief Function implementing the heartBeatTask thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartHeartBeatTask */
void StartHeartBeatTask(void const *argument) {
	/* USER CODE BEGIN StartHeartBeatTask */

	/* Infinite loop */
	for (;;) {
		if (pause == true) {
			osThreadSuspend(heartBeatTaskHandle);
		}
		HAL_GPIO_TogglePin(LD1_GPIO_Port, LD1_Pin);
		osDelay(500);

	}
	/* USER CODE END StartHeartBeatTask */
}

/* USER CODE BEGIN Header_StartAcquisitionTask */
/**
 * @brief Function implementing the AcquisitionTask thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartAcquisitionTask */
void StartAcquisitionTask(void const *argument) {
	/* USER CODE BEGIN StartAcquisitionTask */
	static uint16_t measurements[3][ADC_MEAN_WINDOW] = { 0 };
	static uint32_t sum[3] = { 0 };
	static int16_t mv[3] = { 0 };
	static uint8_t meas_count = 0;
	static uint8_t index_mean = 0;

	static uint32_t mv_values[3][RMS_WINDOW] = { 0 }; // MV squared
	static uint16_t RMS[3] = { 0 };
	static uint32_t mv_buffer[3] = { 0 };
	static int32_t mean_sum[3] = { 0 };
	static uint8_t index_rms = 0;
	static uint8_t mean_count = 0;

	static uint8_t index_min[3] = { 0 };

	// get the index of the minimum from the values loaded from the FRAM at startup
	for (uint16_t i = 0; i < 3; i++) {
		for (uint16_t j = 0; j < SELF_MAX_VALUES_COUNT; j++) {
			if (total_self_max_values[i][j].axes[i] < total_self_max_values[i][index_min[i]].axes[i]) {
				index_min[i] = j;
			}
		}
	}

	while (!is_synced) {
	    osDelay(100);
	}


	/* Infinite loop */
	for (;;) {
		if (pause == true) {
			osThreadSuspend(AcquisitionTaskHandle);
		}

		osSemaphoreWait(measureSemHandle, osWaitForever);

		if (meas_count < ADC_MEAN_WINDOW) {
			meas_count++;
			for (int i = 0; i < 3; i++) {
				sum[i] += adc_value[i];
				measurements[i][index_mean] = adc_value[i];
			}
		} else {
			for (uint16_t i = 0; i < 3; i++) {
				sum[i] -= measurements[i][index_mean];
				sum[i] += adc_value[i];
				measurements[i][index_mean] = adc_value[i];
				mv[i] = (sum[i] * ADC_TO_MV_FACTOR) - MV_0G; // factor contain the window
				mv_buffer[i] = mv[i] * mv[i];
			}

//			log_message("MEAN : X : %" PRIu16 ", Y : %" PRIu16 ", Z : %" PRIu16, mv[0], mv[1], mv[2]);
//			log_message("mean_count : %u", mean_count);

			if (mean_count < RMS_WINDOW) {
				mean_count++;
				for (uint16_t i = 0; i < 3; i++) {
					mean_sum[i] += mv_buffer[i];
					mv_values[i][index_rms] = mv_buffer[i];
				}
			} else {
				for (uint16_t i = 0; i < 3; i++) {
					mean_sum[i] -= mv_values[i][index_rms];
					mv_values[i][index_rms] = mv_buffer[i];
					mean_sum[i] += mv_buffer[i];
					RMS[i] = sqrtf(mean_sum[i] / RMS_WINDOW); // utilise la FPU
				}

//				log_message("test");
//				log_message("RMS : X : %" PRIu16 ", Y : %" PRIu16 ", Z : %" PRIu16, RMS[0], RMS[1], RMS[2]);
			}

			index_rms = (index_rms + 1) % RMS_WINDOW;
		}

		index_mean = (index_mean + 1) % ADC_MEAN_WINDOW;

		for (uint16_t i = 0; i < 3; i++) {
			osMutexWait(SPIMutexHandle, osWaitForever);
			if (RMS[i] > total_self_max_values[i][index_min[i]].axes[i]) {
				Axis_acc_data_t value = { .x = RMS[0], .y = RMS[1], .z = RMS[2], .epoch = epoch };

				total_self_max_values[i][index_min[i]] = value;

				for (uint16_t j = 0; j < SELF_MAX_VALUES_COUNT; j++) {
					if (total_self_max_values[i][j].axes[i] < total_self_max_values[i][index_min[i]].axes[i]) {
						index_min[i] = j;
					}
				}

				uint32_t addr_FRAM = get_FRAM_addr(SELF_ID, i);

				SPI_req_t SPI_req = { .Read_NWrite = 0, .addr_FRAM = addr_FRAM, .length = 10 * AXIS_DATA_STRUCT_LEN, .ptr_data = (uint32_t*) total_self_max_values[i] };

				//			osMessagePut(SPIQueueHandle, (uint32_t*) &SPI_req, 2000);
				xQueueSend(SPIQueueHandle, &SPI_req, 0);
			}
			osMutexRelease(SPIMutexHandle);
		}

		uint16_t RMS_global = sqrtf((uint32_t) RMS[0] * RMS[0] + (uint32_t) RMS[1] * RMS[1] + (uint32_t) RMS[2] * RMS[2]);
//		log_message("Self global RMS value : %" PRIu16, RMS_global);

		osMutexWait(selfLastDataMutexHandle, 3);
		if (RMS_global > lasts_self_max_values[lasts_self_min_value_index].RMS) {
			Global_acc_data_t value = { .RMS = RMS_global, .epoch = epoch };
			lasts_self_max_values[lasts_self_min_value_index] = value;

			if (RMS_global > lasts_self_max_values[lasts_self_max_value_index].RMS) {
				lasts_self_max_value_index = lasts_self_min_value_index;
			}

			for (uint16_t j = 0; j < SELF_MAX_VALUES_COUNT; j++) {
				if (lasts_self_max_values[j].RMS < lasts_self_max_values[lasts_self_min_value_index].RMS) {
					lasts_self_min_value_index = j;
				}
			}
		}
		osMutexRelease(selfLastDataMutexHandle);
	}
	/* USER CODE END StartAcquisitionTask */
}

/* USER CODE BEGIN Header_StartmasterTask */
/**
 * @brief Function implementing the masterTask thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartmasterTask */
void StartmasterTask(void const *argument) {
	/* USER CODE BEGIN StartmasterTask */
	/* Infinite loop */
	osSemaphoreWait(pauseSemHandle, osWaitForever); // by default the semaphore is available
	for (;;) {
		osSemaphoreWait(pauseSemHandle, osWaitForever);
		if (pause == false) {
			pause = true;
			// pause on each task to prevent stopping in the middle of processing/communication
//			memset(lasts_self_max_values, 0, sizeof(lasts_self_max_values));
		} else {
			pause = false;
			osThreadResume(defaultTaskHandle);
			osThreadResume(logMessageTaskHandle);
			osThreadResume(clientTaskHandle);
			osThreadResume(serverTaskHandle);
			osThreadResume(heartBeatTaskHandle);
			osThreadResume(AcquisitionTaskHandle);
			osThreadResume(BroadcastSendTaHandle);
			osThreadResume(BroadcastReadTaHandle);
			osThreadResume(GatekeeperFRAMHandle);
			osThreadResume(RTCTaskHandle);
		}
	}
	/* USER CODE END StartmasterTask */
}

/* USER CODE BEGIN Header_StartBroadcastSendTask */
/**
 * @brief Function implementing the BroadcastSendTa thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartBroadcastSendTask */
void StartBroadcastSendTask(void const *argument) {
	/* USER CODE BEGIN StartBroadcastSendTask */
	/* Infinite loop */
	struct netconn *conn = NULL;
	struct netbuf *buf;
	ip_addr_t broadcast_ip;
	err_t err;
	IP4_ADDR(&broadcast_ip, 192, 168, 10, 255);

//	const char *msg = "Hello Broadcast Netconn!";
//	const uint16_t length = strlen(msg) + 1;

	char msg[128];

	while (!netif_is_up(&gnetif) || ip_addr_isany(&gnetif.ip_addr)) {
		osDelay(200);
	}

	while (!is_synced) {
	    osDelay(100);
	}


	for (;;) {
		if (pause == true) {
			osThreadSuspend(BroadcastSendTaHandle);
		}
		if (conn != NULL) {
			format_presence_json(msg, sizeof(msg));
			uint8_t length = strlen(msg) + 1;

			buf = netbuf_new(); // Create an empty buffer
			if (buf != NULL) {
				void *data = netbuf_alloc(buf, length); // Allocate a memory space for the message
				if (data != NULL) {


					memcpy(data, msg, length); // Copy the message in the buffer
					err = netconn_sendto(conn, buf, &broadcast_ip, 12347); // Send the message through broadcast
					if (err == ERR_OK) {
//						log_message("Broadcast sent");
					}
				}
				netbuf_delete(buf);
			}
		} else {
			conn = netconn_new(NETCONN_UDP); // New UDP connection
			if (conn != NULL) {
				ip_set_option(conn->pcb.ip, SOF_BROADCAST); // Enable broadcast on the connexion
				netconn_bind(conn, IP_ADDR_ANY, 0); // Any address, random free port
			}
		}
		osDelay(5000);
	}
	/* USER CODE END StartBroadcastSendTask */
}

/* USER CODE BEGIN Header_StartBroadcastReadTask */
/**
 * @brief Function implementing the BroadcastReadTa thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartBroadcastReadTask */
void StartBroadcastReadTask(void const *argument) {
	/* USER CODE BEGIN StartBroadcastReadTask */
	/* Infinite loop */
	struct netconn *conn = NULL;
	struct netbuf *buf;
	err_t err;
	char rx_buffer[128]; // Buffer

	while (!netif_is_up(&gnetif) || ip_addr_isany(&gnetif.ip_addr)) {
		osDelay(200);
	}

	while (!is_synced) {
	    osDelay(100);
	}


	for (;;) {
		if (pause == true) {
			osThreadSuspend(BroadcastReadTaHandle);
		}
		if (conn != NULL) {
			err = netconn_recv(conn, &buf); // Wait a message

			if (err == ERR_OK && buf != NULL) {
				memset(rx_buffer, 0, sizeof(rx_buffer)); // Fill the buffer with 0, \0
				u16_t len = netbuf_len(buf);
				if (len >= sizeof(rx_buffer)) { // check if the buffer is big enough
					len = sizeof(rx_buffer) - 1; // Cut the message
				}
				netbuf_copy(buf, rx_buffer, len); // copy the message in the buffer

//				log_message(rx_buffer);
//				ip_addr_t *sender_ip = netbuf_fromaddr(buf);
//				u16_t sender_port = netbuf_fromport(buf);
//				log_message(ipaddr_ntoa(sender_ip)); // !!!! ntoa utilise un buffer unique

				process_presence_message(rx_buffer, sizeof(rx_buffer), netbuf_fromaddr(buf));
//				if (! process_presence_message(rx_buffer, sizeof(rx_buffer))) {
//					log_message("BROAD : msg process error");
//				}

				netbuf_delete(buf); // Free the buffer
			} else {
				log_message("BROAD : recv error");
			}
		} else {
			conn = netconn_new(NETCONN_UDP); // New UDP connection
			if (conn != NULL) {
				ip_set_option(conn->pcb.ip, SOF_BROADCAST); // Enable broadcast on the connexion
				err_t err = netconn_bind(conn, IP_ADDR_ANY, 12347); // From any address at the port 12345
				if (err != ERR_OK) {
					log_message("BROAD : Error conn bind");
				}
			} else {
				osDelay(1000); // wait before retry
			}
		}
	}
	/* USER CODE END StartBroadcastReadTask */
}

/* USER CODE BEGIN Header_StartGatekeeperFRAM */
/**
 * @brief Function implementing the GatekeeperFRAM thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartGatekeeperFRAM */
void StartGatekeeperFRAM(void const *argument) {
	/* USER CODE BEGIN StartGatekeeperFRAM */
	SPI_req_t SPI_request;
	/* Infinite loop */
	for (;;) {
		if (pause == true) {
			osThreadSuspend(GatekeeperFRAMHandle);
		}

		xQueueReceive(SPIQueueHandle, &SPI_request, portMAX_DELAY);

		osMutexWait(SPIMutexHandle, osWaitForever);

		if (SPI_request.Read_NWrite == 0) { // Écriture FRAM
			FRAM_Write(SPI_request.addr_FRAM, (uint8_t*) SPI_request.ptr_data, SPI_request.length);
		} else { // Lecture FRAM
			FRAM_Read(SPI_request.addr_FRAM, (uint8_t*) SPI_request.ptr_data, SPI_request.length);
		}

		osMutexRelease(SPIMutexHandle);
	}
	/* USER CODE END StartGatekeeperFRAM */
}

/* USER CODE BEGIN Header_StartRTCTask */
/**
 * @brief Function implementing the RTCTask thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartRTCTask */
void StartRTCTask(void const *argument) {
	/* USER CODE BEGIN StartRTCTask */
	struct netconn *ntp_conn = NULL;
	ip_addr_t ntp_ip;
	IP4_ADDR(&ntp_ip, 192, 168, 10, 165);

	uint8_t ntp_request[48] = { 0 };
	ntp_request[0] = 0x1B; // LI = 0, VN = 3, Mode = 3 (client)
	uint16_t ntp_req_len = sizeof(ntp_request);

	ip_addr_t dnsserver;
	IP4_ADDR(&dnsserver, 8, 8, 8, 8); //ajout d'un DNS
	dns_setserver(0, &dnsserver);

	HAL_I2C_Master_Transmit(&hi2c1, RTC_write, RTC_CHARGE_CONFIG, RTC_charge_len, HAL_MAX_DELAY);

	/* Infinite loop */
	for (;;) {
		if (pause == true) {
			osThreadSuspend(RTCTaskHandle);
		}

		osDelay(1000);

		if (!is_synced || !netif_is_up(&gnetif) || ip_addr_isany(&gnetif.ip_addr)) {
			is_synced = sync_rtc_with_ntp(ntp_conn, &ntp_ip, ntp_request, ntp_req_len);
			if (is_synced) {
				config_RTC();
			}
		}
		if (is_synced) {
			epoch = read_RTC();
		}
	}
	/* USER CODE END StartRTCTask */
}

/**
 * @brief  Period elapsed callback in non blocking mode
 * @note   This function is called  when TIM6 interrupt took place, inside
 * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
 * a global variable "uwTick" used as application time base.
 * @param  htim : TIM handle
 * @retval None
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
	/* USER CODE BEGIN Callback 0 */

	/* USER CODE END Callback 0 */
	if (htim->Instance == TIM6) {
		HAL_IncTick();
	}
	/* USER CODE BEGIN Callback 1 */

	/* USER CODE END Callback 1 */
}

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void) {
	/* USER CODE BEGIN Error_Handler_Debug */
	/* User can add his own implementation to report the HAL error return state */
	__disable_irq();
	while (1) {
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
