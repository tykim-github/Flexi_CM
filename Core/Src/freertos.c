/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2023 STMicroelectronics.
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
#include "module.h"

/* ########################## WALKON5_CM_ENABLED ############################## */
#ifdef WALKON5_CM_ENABLED
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "WS_am_comm_hdlr.h"
// #include "data_ctrl.h"
#include "WS_ext_dev_ctrl.h"
#include "WS_gait_ctrl.h"
#include "WS_imu_ctrl.h"
#include "WS_system_ctrl.h"
#include "WS_whole_body_ctrl.h"
#include "WS_data_ctrl.h"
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
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for AM_Comm_Hdlr */
osThreadId_t AM_Comm_HdlrHandle;
const osThreadAttr_t AM_Comm_Hdlr_attributes = {
  .name = "AM_Comm_Hdlr",
  .stack_size = 2048 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Whole_Body_Ctrl */
osThreadId_t Whole_Body_CtrlHandle;
const osThreadAttr_t Whole_Body_Ctrl_attributes = {
  .name = "Whole_Body_Ctrl",
  .stack_size = 2048 * 4,
  .priority = (osPriority_t) osPriorityRealtime,
};
/* Definitions for Ext_Dev_Ctrl */
osThreadId_t Ext_Dev_CtrlHandle;
const osThreadAttr_t Ext_Dev_Ctrl_attributes = {
  .name = "Ext_Dev_Ctrl",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for System_Ctrl */
osThreadId_t System_CtrlHandle;
const osThreadAttr_t System_Ctrl_attributes = {
  .name = "System_Ctrl",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Gait_Task */
osThreadId_t Gait_CtrlHandle;
const osThreadAttr_t Gait_Ctrl_attributes = {
  .name = "Gait_Ctrl",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for Data_Ctrl */
osThreadId_t Data_CtrlHandle;
const osThreadAttr_t Data_Ctrl_attributes = {
  .name = "Data_Ctrl",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for BinSem_I2C1 */
osSemaphoreId_t BinSem_I2C1Handle;
const osSemaphoreAttr_t BinSem_I2C1_attributes = {
  .name = "BinSem_I2C1"
};
/* Definitions for BinSem_I2C2 */
osSemaphoreId_t BinSem_I2C2Handle;
const osSemaphoreAttr_t BinSem_I2C2_attributes = {
  .name = "BinSem_I2C2"
};
/* Definitions for BinSem_I2C3 */
osSemaphoreId_t BinSem_I2C3Handle;
const osSemaphoreAttr_t BinSem_I2C3_attributes = {
  .name = "BinSem_I2C3"
};
/* Definitions for BinSem_I2C4 */
osSemaphoreId_t BinSem_I2C4Handle;
const osSemaphoreAttr_t BinSem_I2C4_attributes = {
  .name = "BinSem_I2C4"
};
/* Definitions for BinSem_SPI1 */
osSemaphoreId_t BinSem_SPI1Handle;
const osSemaphoreAttr_t BinSem_SPI1_attributes = {
  .name = "BinSem_SPI1"
};
/* Definitions for BinSem_SPI2 */
osSemaphoreId_t BinSem_SPI2Handle;
const osSemaphoreAttr_t BinSem_SPI2_attributes = {
  .name = "BinSem_SPI2"
};
/* Definitions for BinSem_SPI3 */
osSemaphoreId_t BinSem_SPI3Handle;
const osSemaphoreAttr_t BinSem_SPI3_attributes = {
  .name = "BinSem_SPI3"
};
/* Definitions for BinSem_UART7 */
osSemaphoreId_t BinSem_UART7Handle;
const osSemaphoreAttr_t BinSem_UART7_attributes = {
  .name = "BinSem_UART7"
};
/* Definitions for BinSem_SDMMC1 */
osSemaphoreId_t BinSem_SDMMC1Handle;
const osSemaphoreAttr_t BinSem_SDMMC1_attributes = {
  .name = "BinSem_SDMMC1"
};
/* Definitions for BinSem_SAI1 */
osSemaphoreId_t BinSem_SAI1Handle;
const osSemaphoreAttr_t BinSem_SAI1_attributes = {
  .name = "BinSem_SAI1"
};
/* Definitions for BinSem_FDCAN1 */
osSemaphoreId_t BinSem_FDCAN1Handle;
const osSemaphoreAttr_t BinSem_FDCAN1_attributes = {
  .name = "BinSem_FDCAN1"
};
/* Definitions for BinSem_FDCAN2 */
osSemaphoreId_t BinSem_FDCAN2Handle;
const osSemaphoreAttr_t BinSem_FDCAN2_attributes = {
  .name = "BinSem_FDCAN2"
};
/* Definitions for BinSem_SPI4 */
osSemaphoreId_t BinSem_SPI4Handle;
const osSemaphoreAttr_t BinSem_SPI4_attributes = {
  .name = "BinSem_SPI4"
};
/* Definitions for BinSem_SPI5 */
osSemaphoreId_t BinSem_SPI5Handle;
const osSemaphoreAttr_t BinSem_SPI5_attributes = {
  .name = "BinSem_SPI5"
};
/* Definitions for BinSem_SPI6 */
osSemaphoreId_t BinSem_SPI6Handle;
const osSemaphoreAttr_t BinSem_SPI6_attributes = {
  .name = "BinSem_SPI6"
};
osSemaphoreId_t sdio_sync_semaphore;
const osSemaphoreAttr_t sdio_sync_semaphoreHandle_attributes = {
  .name = "SDIO_Sync"
};

/* Definitions for SDIOmutex */
osMutexId_t SDIOmutexHandle;
const osMutexAttr_t SDIOmutex_attributes = {
  .name = "SDIOmutex"
};
/* Definitions for SoundMutex */
osMutexId_t SoundMutexHandle;
const osMutexAttr_t SoundMutex_attributes = {
  .name = "SoundMutex"
};

/* Definitions for SD Buffering Mutex */
osMutexId_t mutex_sd_buffering;
const osMutexAttr_t mutex_sd_buffering_attributes = {
  .name = "Mutex_SD_Buffering"
};
/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartAMCommHdlr(void *argument);
void StartWholeBodyCtrl(void *argument);
void StartExtDevCtrl(void *argument);
void StartSystemCtrl(void *argument);
void StartGaitCtrl(void *argument);
void StartDataCtrl(void *argument);

extern void MX_LWIP_Init(void);
extern void MX_USB_DEVICE_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
	SDIOmutexHandle = osMutexNew(&SDIOmutex_attributes);

	/* creation of SoundMutex */
	SoundMutexHandle = osMutexNew(&SoundMutex_attributes);

	/* creation of SD Buffering Mutex */
	mutex_sd_buffering = osMutexNew(&mutex_sd_buffering_attributes);
  /* USER CODE END RTOS_MUTEX */
  /* USER CODE END RTOS_MUTEX */

  /* Create the semaphores(s) */
  /* creation of BinSem_I2C1 */
  BinSem_I2C1Handle = osSemaphoreNew(1, 1, &BinSem_I2C1_attributes);

  /* creation of BinSem_I2C2 */
  BinSem_I2C2Handle = osSemaphoreNew(1, 1, &BinSem_I2C2_attributes);

  /* creation of BinSem_I2C3 */
  BinSem_I2C3Handle = osSemaphoreNew(1, 1, &BinSem_I2C3_attributes);

  /* creation of BinSem_I2C4 */
  BinSem_I2C4Handle = osSemaphoreNew(1, 1, &BinSem_I2C4_attributes);

  /* creation of BinSem_SPI1 */
  BinSem_SPI1Handle = osSemaphoreNew(1, 1, &BinSem_SPI1_attributes);

  /* creation of BinSem_SPI2 */
  BinSem_SPI2Handle = osSemaphoreNew(1, 1, &BinSem_SPI2_attributes);

  /* creation of BinSem_SPI3 */
  BinSem_SPI3Handle = osSemaphoreNew(1, 1, &BinSem_SPI3_attributes);

  /* creation of BinSem_UART7 */
  BinSem_UART7Handle = osSemaphoreNew(1, 1, &BinSem_UART7_attributes);

  /* creation of BinSem_SDMMC1 */
  BinSem_SDMMC1Handle = osSemaphoreNew(1, 1, &BinSem_SDMMC1_attributes);

  /* creation of BinSem_SAI1 */
  BinSem_SAI1Handle = osSemaphoreNew(1, 1, &BinSem_SAI1_attributes);

  /* creation of BinSem_FDCAN1 */
  BinSem_FDCAN1Handle = osSemaphoreNew(1, 1, &BinSem_FDCAN1_attributes);

  /* creation of BinSem_FDCAN2 */
  BinSem_FDCAN2Handle = osSemaphoreNew(1, 1, &BinSem_FDCAN2_attributes);

  /* creation of BinSem_SPI4 */
  BinSem_SPI4Handle = osSemaphoreNew(1, 1, &BinSem_SPI4_attributes);

  /* creation of BinSem_SPI5 */
  BinSem_SPI5Handle = osSemaphoreNew(1, 1, &BinSem_SPI5_attributes);

  /* creation of BinSem_SPI6 */
  BinSem_SPI6Handle = osSemaphoreNew(1, 1, &BinSem_SPI6_attributes);

  /* creation of SDIO sync semaphore*/
  sdio_sync_semaphore = osSemaphoreNew(1, 0, &sdio_sync_semaphoreHandle_attributes);

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of AM_Comm_Hdlr */
  AM_Comm_HdlrHandle = osThreadNew(StartAMCommHdlr, NULL, &AM_Comm_Hdlr_attributes);

  /* creation of Whole_Body_Ctrl */
  Whole_Body_CtrlHandle = osThreadNew(StartWholeBodyCtrl, NULL, &Whole_Body_Ctrl_attributes);

  /* creation of Ext_Dev_Ctrl */
  Ext_Dev_CtrlHandle = osThreadNew(StartExtDevCtrl, NULL, &Ext_Dev_Ctrl_attributes);

  /* creation of System_Ctrl */
  System_CtrlHandle = osThreadNew(StartSystemCtrl, NULL, &System_Ctrl_attributes);

  /* creation of Gait_Ctrl */
  Gait_CtrlHandle = osThreadNew(StartGaitCtrl, NULL, &Gait_Ctrl_attributes);

  /* creation of DataStore */
  Data_CtrlHandle = osThreadNew(StartDataCtrl, NULL, &Data_Ctrl_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartAMCommHdlr */
TickType_t xAMCommHdlrLastWakeTime;
const TickType_t xAMCommHdlrTimeIncrement = pdMS_TO_TICKS(1); // 1ms interval for AMCommHdlr
/**
  * @brief  Function implementing the AM_Comm_Hdlr thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartAMCommHdlr */
void StartAMCommHdlr(void *argument)
{
  /* init code for LWIP */
  MX_LWIP_Init();

  /* USER CODE BEGIN StartAMCommHdlr */
  InitAMCommHdlr();

  // Initialize xAMCommHdlrLastWakeTime with the current FreeRTOS time
  xAMCommHdlrLastWakeTime = xTaskGetTickCount();

  /* Infinite loop */
  for(;;)
  {
    RunAMCommHdlr();
    // Wait for the next task
	  vTaskDelayUntil(&xAMCommHdlrLastWakeTime, xAMCommHdlrTimeIncrement);
  }
  /* USER CODE END StartAMCommHdlr */
}

/* USER CODE BEGIN Header_StartWholeBodyCtrl */
TickType_t xWholeBodyCtrlLastWakeTime;
const TickType_t xWholeBodyCtrlTimeIncrement = pdMS_TO_TICKS(1); // 1ms interval for WholeBodyCtrl
/**
* @brief Function implementing the Whole_Body_Ctrl thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartWholeBodyCtrl */
void StartWholeBodyCtrl(void *argument)
{
  /* USER CODE BEGIN StartWholeBodyCtrl */
  InitWholeBodyCtrl();

  // Initialize xWholeBodyCtrlLastWakeTime with the current FreeRTOS time
  xWholeBodyCtrlLastWakeTime = xTaskGetTickCount();

  /* Infinite loop */
  for(;;)
  {
    RunWholeBodyCtrl();
    // Wait for the next task
	  vTaskDelayUntil(&xWholeBodyCtrlLastWakeTime, xWholeBodyCtrlTimeIncrement);
  }
  /* USER CODE END StartWholeBodyCtrl */
}

/* USER CODE BEGIN Header_StartExtDevCtrl */
TickType_t xExtDevCtrlLastWakeTime;
const TickType_t xExtDevCtrlTimeIncrement = pdMS_TO_TICKS(100); // 100ms interval for ExtDevCtrl
/**
* @brief Function implementing the Ext_Dev_Ctrl thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartExtDevCtrl */
void StartExtDevCtrl(void *argument)
{
  /* USER CODE BEGIN StartExtDevCtrl */
  InitExtDevCtrl();

  // Initialize xExtDevCtrlLastWakeTime with the current FreeRTOS time
  xExtDevCtrlLastWakeTime = xTaskGetTickCount();

  /* Infinite loop */
  for(;;)
  {
    RunExtDevCtrl();
    // Wait for the next task
	  vTaskDelayUntil(&xExtDevCtrlLastWakeTime, xExtDevCtrlTimeIncrement);
  }
  /* USER CODE END StartExtDevCtrl */
}

/* USER CODE BEGIN Header_StartSystemCtrl */
TickType_t xSystemCtrlLastWakeTime;
const TickType_t xSystemCtrlTimeIncrement = pdMS_TO_TICKS(10); // 10ms interval for SystemCtrl
/**
* @brief Function implementing the System_Ctrl thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartSystemCtrl */
void StartSystemCtrl(void *argument)
{
  /* USER CODE BEGIN StartSystemCtrl */
  InitSysCtrl();

  // Initialize xSystemCtrlLastWakeTime with the current FreeRTOS time
  xSystemCtrlLastWakeTime = xTaskGetTickCount();

  /* Infinite loop */
  for(;;)
  {
    RunSysCtrl();
    // Wait for the next task
	  vTaskDelayUntil(&xSystemCtrlLastWakeTime, xSystemCtrlTimeIncrement);
  }
  /* USER CODE END StartSystemCtrl */
}

/* USER CODE BEGIN Header_StartGaitCtrl */
TickType_t xGaitCtrlLastWakeTime;
const TickType_t xGaitCtrlTimeIncrement = pdMS_TO_TICKS(1); // 1ms interval for GaitCtrl
/**
* @brief Function implementing the Gait_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartGaitCtrl */
void StartGaitCtrl(void *argument)
{
  /* USER CODE BEGIN StartGaitTask */
  InitGaitCtrl();

  // Initialize xGaitCtrlLastWakeTime with the current FreeRTOS time
  xGaitCtrlLastWakeTime = xTaskGetTickCount();

  /* Infinite loop */
  for(;;)
  {
    RunGaitCtrl();
    // Wait for the next task
	  vTaskDelayUntil(&xGaitCtrlLastWakeTime, xGaitCtrlTimeIncrement);
  }
  /* USER CODE END StartGaitTask */
}

/* USER CODE BEGIN Header_StartDataCtrl */
TickType_t xDataCtrlLastWakeTime;
const TickType_t xDataCtrlTimeIncrement = pdMS_TO_TICKS(45); // 45ms interval for GaitCtrl
/**
* @brief Function implementing the DataCtrl thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartDataCtrl */
void StartDataCtrl(void *argument)
{
  /* USER CODE BEGIN Start_DataStore */
  /* init code for USB_DEVICE (For Test) */
  // MX_USB_DEVICE_Init();

  //IOIF_InitUSB(IOIF_USBH_MSC, IOIF_USB_TIM_NULL);   // USB Host : MSC
  //IOIF_InitUSB(IOIF_USBD_CDC, IOIF_USB_TIM_NULL);		// USB Device : CDC

   InitDataCtrl();

  // Initialize xDataCtrlLastWakeTime with the current FreeRTOS time
   xDataCtrlLastWakeTime = xTaskGetTickCount();

  /* Infinite loop */
  for(;;)
  {
     RunDataCtrl();
    // Wait for the next task
	   vTaskDelayUntil(&xDataCtrlLastWakeTime, xDataCtrlTimeIncrement);
  }
  /* USER CODE END Start_DataStore */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

#endif /* WALKON5_CM_ENABLED */

/* ########################## L30_CM_ENABLED ############################## */
#ifdef L30_CM_ENABLED
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "L30_am_comm_hdlr.h"
#include "L30_data_ctrl.h"
#include "L30_dev_comm_hdlr.h"
#include "L30_ext_dev_ctrl.h"
#include "L30_gait_ctrl.h"
#include "L30_imu_ctrl.h"
#include "L30_system_ctrl.h"
#include "L30_whole_body_ctrl.h"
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
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for System_Ctrl */
/* Definitions for AM_Comm_Hdlr */
osThreadId_t AM_Comm_HdlrHandle;
const osThreadAttr_t AM_Comm_Hdlr_attributes = {
  .name = "AM_Comm_Hdlr",
  .stack_size = 2048 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Dev_Comm_Hdlr */
osThreadId_t Dev_Comm_HdlrHandle;
const osThreadAttr_t Dev_Comm_Hdlr_attributes = {
  .name = "Dev_Comm_Hdlr",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Whole_Body_Ctrl */
osThreadId_t Whole_Body_CtrlHandle;
const osThreadAttr_t Whole_Body_Ctrl_attributes = {
  .name = "Whole_Body_Ctrl",
  .stack_size = 2048 * 4,
  .priority = (osPriority_t) osPriorityRealtime,
};
/* Definitions for Ext_Dev_Ctrl */
osThreadId_t Ext_Dev_CtrlHandle;
const osThreadAttr_t Ext_Dev_Ctrl_attributes = {
  .name = "Ext_Dev_Ctrl",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for System_Ctrl */
osThreadId_t System_CtrlHandle;
const osThreadAttr_t System_Ctrl_attributes = {
  .name = "System_Ctrl",
  .stack_size = 1024 * 8,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Gait_Task */
osThreadId_t Gait_CtrlHandle;
const osThreadAttr_t Gait_Ctrl_attributes = {
  .name = "Gait_Ctrl",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for Data_Ctrl */
osThreadId_t Data_CtrlHandle;
const osThreadAttr_t Data_Ctrl_attributes = {
  .name = "Data_Ctrl",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};

/* Definitions for BinSem_I2C1 */
osSemaphoreId_t BinSem_I2C1Handle;
const osSemaphoreAttr_t BinSem_I2C1_attributes = {
  .name = "BinSem_I2C1"
};
/* Definitions for BinSem_I2C2 */
osSemaphoreId_t BinSem_I2C2Handle;
const osSemaphoreAttr_t BinSem_I2C2_attributes = {
  .name = "BinSem_I2C2"
};
/* Definitions for BinSem_I2C3 */
osSemaphoreId_t BinSem_I2C3Handle;
const osSemaphoreAttr_t BinSem_I2C3_attributes = {
  .name = "BinSem_I2C3"
};
/* Definitions for BinSem_I2C4 */
osSemaphoreId_t BinSem_I2C4Handle;
const osSemaphoreAttr_t BinSem_I2C4_attributes = {
  .name = "BinSem_I2C4"
};
/* Definitions for BinSem_SPI1 */
osSemaphoreId_t BinSem_SPI1Handle;
const osSemaphoreAttr_t BinSem_SPI1_attributes = {
  .name = "BinSem_SPI1"
};
/* Definitions for BinSem_SPI2 */
osSemaphoreId_t BinSem_SPI2Handle;
const osSemaphoreAttr_t BinSem_SPI2_attributes = {
  .name = "BinSem_SPI2"
};
/* Definitions for BinSem_SPI3 */
osSemaphoreId_t BinSem_SPI3Handle;
const osSemaphoreAttr_t BinSem_SPI3_attributes = {
  .name = "BinSem_SPI3"
};
/* Definitions for BinSem_UART7 */
osSemaphoreId_t BinSem_UART7Handle;
const osSemaphoreAttr_t BinSem_UART7_attributes = {
  .name = "BinSem_UART7"
};
/* Definitions for BinSem_SDMMC1 */
osSemaphoreId_t BinSem_SDMMC1Handle;
const osSemaphoreAttr_t BinSem_SDMMC1_attributes = {
  .name = "BinSem_SDMMC1"
};
/* Definitions for BinSem_SAI1 */
osSemaphoreId_t BinSem_SAI1Handle;
const osSemaphoreAttr_t BinSem_SAI1_attributes = {
  .name = "BinSem_SAI1"
};
/* Definitions for BinSem_FDCAN1 */
osSemaphoreId_t BinSem_FDCAN1Handle;
const osSemaphoreAttr_t BinSem_FDCAN1_attributes = {
  .name = "BinSem_FDCAN1"
};
/* Definitions for BinSem_FDCAN2 */
osSemaphoreId_t BinSem_FDCAN2Handle;
const osSemaphoreAttr_t BinSem_FDCAN2_attributes = {
  .name = "BinSem_FDCAN2"
};
/* Definitions for BinSem_SPI4 */
osSemaphoreId_t BinSem_SPI4Handle;
const osSemaphoreAttr_t BinSem_SPI4_attributes = {
  .name = "BinSem_SPI4"
};
/* Definitions for BinSem_SPI5 */
osSemaphoreId_t BinSem_SPI5Handle;
const osSemaphoreAttr_t BinSem_SPI5_attributes = {
  .name = "BinSem_SPI5"
};
/* Definitions for BinSem_SPI6 */
osSemaphoreId_t BinSem_SPI6Handle;
const osSemaphoreAttr_t BinSem_SPI6_attributes = {
  .name = "BinSem_SPI6"
};
osSemaphoreId_t sdio_sync_semaphore;
const osSemaphoreAttr_t sdio_sync_semaphoreHandle_attributes = {
  .name = "SDIO_Sync"
};

/* Definitions for SDIOmutex */
osMutexId_t SDIOmutexHandle;
const osMutexAttr_t SDIOmutex_attributes = {
  .name = "SDIOmutex"
};
/* Definitions for SoundMutex */
osMutexId_t SoundMutexHandle;
const osMutexAttr_t SoundMutex_attributes = {
  .name = "SoundMutex"
};

/* Definitions for SD Buffering Mutex */
osMutexId_t mutex_sd_buffering;
const osMutexAttr_t mutex_sd_buffering_attributes = {
  .name = "Mutex_SD_Buffering"
};
/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartSystemCtrl(void *argument);
void StartExtDevCtrl(void *argument);
void StartGaitCtrl(void *argument);
void StartWholeBodyCtrl(void *argument);
void StartDevCommHdlr(void *argument);
void StartAMCommHdlr(void *argument);
void StartDataCtrl(void *argument);

extern void MX_USB_DEVICE_Init(void);
extern void MX_LWIP_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
	SDIOmutexHandle = osMutexNew(&SDIOmutex_attributes);

	/* creation of SoundMutex */
	SoundMutexHandle = osMutexNew(&SoundMutex_attributes);

	/* creation of SD Buffering Mutex */
	mutex_sd_buffering = osMutexNew(&mutex_sd_buffering_attributes);
  /* USER CODE END RTOS_MUTEX */

  /* Create the semaphores(s) */
  /* creation of BinSem_I2C1 */
  BinSem_I2C1Handle = osSemaphoreNew(1, 1, &BinSem_I2C1_attributes);

  /* creation of BinSem_I2C2 */
  BinSem_I2C2Handle = osSemaphoreNew(1, 1, &BinSem_I2C2_attributes);

  /* creation of BinSem_I2C3 */
  BinSem_I2C3Handle = osSemaphoreNew(1, 1, &BinSem_I2C3_attributes);

  /* creation of BinSem_I2C4 */
  BinSem_I2C4Handle = osSemaphoreNew(1, 1, &BinSem_I2C4_attributes);

  /* creation of BinSem_SPI1 */
  BinSem_SPI1Handle = osSemaphoreNew(1, 1, &BinSem_SPI1_attributes);

  /* creation of BinSem_SPI2 */
  BinSem_SPI2Handle = osSemaphoreNew(1, 1, &BinSem_SPI2_attributes);

  /* creation of BinSem_SPI3 */
  BinSem_SPI3Handle = osSemaphoreNew(1, 1, &BinSem_SPI3_attributes);

  /* creation of BinSem_UART7 */
  BinSem_UART7Handle = osSemaphoreNew(1, 1, &BinSem_UART7_attributes);

  /* creation of BinSem_SDMMC1 */
  BinSem_SDMMC1Handle = osSemaphoreNew(1, 1, &BinSem_SDMMC1_attributes);

  /* creation of BinSem_SAI1 */
  BinSem_SAI1Handle = osSemaphoreNew(1, 1, &BinSem_SAI1_attributes);

  /* creation of BinSem_FDCAN1 */
  BinSem_FDCAN1Handle = osSemaphoreNew(1, 1, &BinSem_FDCAN1_attributes);

  /* creation of BinSem_FDCAN2 */
  BinSem_FDCAN2Handle = osSemaphoreNew(1, 1, &BinSem_FDCAN2_attributes);

  /* creation of BinSem_SPI4 */
  BinSem_SPI4Handle = osSemaphoreNew(1, 1, &BinSem_SPI4_attributes);

  /* creation of BinSem_SPI5 */
  BinSem_SPI5Handle = osSemaphoreNew(1, 1, &BinSem_SPI5_attributes);

  /* creation of BinSem_SPI6 */
  BinSem_SPI6Handle = osSemaphoreNew(1, 1, &BinSem_SPI6_attributes);

  /* creation of SDIO sync semaphore*/
     sdio_sync_semaphore = osSemaphoreNew(1, 0, &sdio_sync_semaphoreHandle_attributes);			// sync semaphore create

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of System_Ctrl */
  System_CtrlHandle = osThreadNew(StartSystemCtrl, NULL, &System_Ctrl_attributes);

  /* creation of Ext_Dev_Ctrl */
  Ext_Dev_CtrlHandle = osThreadNew(StartExtDevCtrl, NULL, &Ext_Dev_Ctrl_attributes);

  /* creation of Gait_Ctrl */
  Gait_CtrlHandle = osThreadNew(StartGaitCtrl, NULL, &Gait_Ctrl_attributes);

  /* creation of Whole_Body_Ctrl */
  Whole_Body_CtrlHandle = osThreadNew(StartWholeBodyCtrl, NULL, &Whole_Body_Ctrl_attributes);

  /* creation of Dev_Comm_Hdlr */
  Dev_Comm_HdlrHandle = osThreadNew(StartDevCommHdlr, NULL, &Dev_Comm_Hdlr_attributes);

  /* creation of AM_Comm_Hdlr */
  AM_Comm_HdlrHandle = osThreadNew(StartAMCommHdlr, NULL, &AM_Comm_Hdlr_attributes);

  Data_CtrlHandle = osThreadNew(StartDataCtrl, NULL, &Data_Ctrl_attributes);


  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartAMCommHdlr */
TickType_t xAMCommHdlrLastWakeTime;
const TickType_t xAMCommHdlrTimeIncrement = pdMS_TO_TICKS(1); // 1ms interval for AMCommHdlr
/**
  * @brief  Function implementing the AM_Comm_Hdlr thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartAMCommHdlr */
void StartAMCommHdlr(void *argument)
{
  /* init code for LWIP */
  MX_LWIP_Init();

  /* USER CODE BEGIN StartAMCommHdlr */
  InitAMCommHdlr();

  // Initialize xAMCommHdlrLastWakeTime with the current FreeRTOS time
  xAMCommHdlrLastWakeTime = xTaskGetTickCount();

  /* Infinite loop */
  for(;;)
  {
    RunAMCommHdlr();
    // Wait for the next task
	  vTaskDelayUntil(&xAMCommHdlrLastWakeTime, xAMCommHdlrTimeIncrement);
  }
  /* USER CODE END StartAMCommHdlr */
}

/* USER CODE BEGIN Header_StartDevCommHdlr */
TickType_t xDevCommHdlrLastWakeTime;
const TickType_t xDevCommHdlrTimeIncrement = pdMS_TO_TICKS(1); // 1ms interval for AMCommHdlr
/**
* @brief Function implementing the Dev_Comm_Hdlr thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartDevCommHdlr */
void StartDevCommHdlr(void *argument)
{
  /* USER CODE BEGIN StartDevCommHdlr */
  InitDevCommHdlr();

  // Initialize xDevCommHdlrLastWakeTime with the current FreeRTOS time
  xDevCommHdlrLastWakeTime = xTaskGetTickCount();

  /* Infinite loop */
  for(;;)
  {
    RunDevCommHdlr();
    // Wait for the next task
	  vTaskDelayUntil(&xDevCommHdlrLastWakeTime, xDevCommHdlrTimeIncrement);
  }
  /* USER CODE END StartDevCommHdlr */
}


/* USER CODE BEGIN Header_StartWholeBodyCtrl */
TickType_t xWholeBodyCtrlLastWakeTime;
const TickType_t xWholeBodyCtrlTimeIncrement = pdMS_TO_TICKS(1); // 1ms interval for WholeBodyCtrl
/**
* @brief Function implementing the Whole_Body_Ctrl thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartWholeBodyCtrl */
void StartWholeBodyCtrl(void *argument)
{
  /* USER CODE BEGIN StartWholeBodyCtrl */
  InitWholeBodyCtrl();

  // Initialize xWholeBodyCtrlLastWakeTime with the current FreeRTOS time
  xWholeBodyCtrlLastWakeTime = xTaskGetTickCount();

  /* Infinite loop */
  for(;;)
  {
    RunWholeBodyCtrl();
    // Wait for the next task
	  vTaskDelayUntil(&xWholeBodyCtrlLastWakeTime, xWholeBodyCtrlTimeIncrement);
  }
  /* USER CODE END StartWholeBodyCtrl */
}

/* USER CODE BEGIN Header_StartExtDevCtrl */
TickType_t xExtDevCtrlLastWakeTime;
const TickType_t xExtDevCtrlTimeIncrement = pdMS_TO_TICKS(100); // 100ms interval for ExtDevCtrl
/**
* @brief Function implementing the Ext_Dev_Ctrl thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartExtDevCtrl */
void StartExtDevCtrl(void *argument)
{
  /* USER CODE BEGIN StartExtDevCtrl */
  InitExtDevCtrl();

  // Initialize xExtDevCtrlLastWakeTime with the current FreeRTOS time
  xExtDevCtrlLastWakeTime = xTaskGetTickCount();

  /* Infinite loop */
  for(;;)
  {
    RunExtDevCtrl();
    // Wait for the next task
	  vTaskDelayUntil(&xExtDevCtrlLastWakeTime, xExtDevCtrlTimeIncrement);
  }
  /* USER CODE END StartExtDevCtrl */
}

/* USER CODE BEGIN Header_StartSystemCtrl */
TickType_t xSystemCtrlLastWakeTime;
const TickType_t xSystemCtrlTimeIncrement = pdMS_TO_TICKS(10); // 10ms interval for SystemCtrl
/**
* @brief Function implementing the System_Ctrl thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartSystemCtrl */
void StartSystemCtrl(void *argument)
{
  /* USER CODE BEGIN StartSystemCtrl */
  InitSysCtrl();

  // Initialize xSystemCtrlLastWakeTime with the current FreeRTOS time
  xSystemCtrlLastWakeTime = xTaskGetTickCount();

  /* Infinite loop */
  for(;;)
  {
    RunSysCtrl();
    // Wait for the next task
	  vTaskDelayUntil(&xSystemCtrlLastWakeTime, xSystemCtrlTimeIncrement);
  }
  /* USER CODE END StartSystemCtrl */
}

/* USER CODE BEGIN Header_StartGaitCtrl */
TickType_t xGaitCtrlLastWakeTime;
const TickType_t xGaitCtrlTimeIncrement = pdMS_TO_TICKS(1); // 1ms interval for GaitCtrl
/**
* @brief Function implementing the Gait_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartGaitCtrl */
void StartGaitCtrl(void *argument)
{
  /* USER CODE BEGIN StartGaitTask */
  InitGaitCtrl();

  // Initialize xGaitCtrlLastWakeTime with the current FreeRTOS time
  xGaitCtrlLastWakeTime = xTaskGetTickCount();

  /* Infinite loop */
  for(;;)
  {
    RunGaitCtrl();
    // Wait for the next task
	  vTaskDelayUntil(&xGaitCtrlLastWakeTime, xGaitCtrlTimeIncrement);
  }
  /* USER CODE END StartGaitTask */
}

/* USER CODE BEGIN Header_StartDataCtrl */
TickType_t xDataCtrlLastWakeTime;
const TickType_t xDataCtrlTimeIncrement = pdMS_TO_TICKS(45); // 45ms interval for GaitCtrl
/**
* @brief Function implementing the DataCtrl thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartDataCtrl */
void StartDataCtrl(void *argument)
{
  /* USER CODE BEGIN Start_DataStore */
  /* init code for USB_DEVICE (For Test) */
//   MX_USB_DEVICE_Init();

  //IOIF_InitUSB(IOIF_USBH_MSC, IOIF_USB_TIM_NULL);   // USB Host : MSC
  //IOIF_InitUSB(IOIF_USBD_CDC, IOIF_USB_TIM_NULL);		// USB Device : CDC

   InitDataCtrl();

  // Initialize xDataCtrlLastWakeTime with the current FreeRTOS time
   xDataCtrlLastWakeTime = xTaskGetTickCount();

  /* Infinite loop */
  for(;;)
  {
     RunDataCtrl();
    // Wait for the next task
	   vTaskDelayUntil(&xDataCtrlLastWakeTime, xDataCtrlTimeIncrement);
  }
  /* USER CODE END Start_DataStore */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

#endif /* L30_CM_ENABLED */

/* ########################## SUIT_MINICM_ENABLED ############################## */
#ifdef SUIT_MINICM_ENABLED
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "AS_ble_comm_hdlr.h"
#include "AS_debug_ctrl.h"
#include "AS_ext_dev_ctrl.h"
#include "AS_gait_ctrl.h"
#include "AS_imu_ctrl.h"
#include "AS_system_ctrl.h"
#include "AS_whole_body_ctrl.h"
#include "AS_data_ctrl.h"
#include "AS_Audio_Ctrl.h"
#include "AS_RiskMngt_Hdlr.h"
#include "AS_wifi_comm_hdlr.h"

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
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for Risk_Mng */
osThreadId_t Risk_MngHandle;
const osThreadAttr_t Risk_Mng_attributes = {
  .name = "Risk_Mng",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityRealtime,
};
/* Definitions for System_Ctrl */
osThreadId_t System_CtrlHandle;
const osThreadAttr_t System_Ctrl_attributes = {
  .name = "System_Ctrl",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Debug_Ctrl */
 osThreadId_t Debug_CtrlHandle;
 const osThreadAttr_t Debug_Ctrl_attributes = {
   .name = "Debug_Ctrl",
   .stack_size = 1024 * 4,
   .priority = (osPriority_t) osPriorityNormal,
   //.priority = (osPriority_t) osPriorityLow,
 };
/* Definitions for Ext_Dev_Ctrl */
osThreadId_t Ext_Dev_CtrlHandle;
const osThreadAttr_t Ext_Dev_Ctrl_attributes = {
	.name = "Ext_Dev_Ctrl",
	.stack_size = 256 * 4,
	.priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Gait_Ctrl */
osThreadId_t Gait_CtrlHandle;
const osThreadAttr_t Gait_Ctrl_attributes = {
  .name = "Gait_Ctrl",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for IMU_Ctrl */
osThreadId_t IMU_CtrlHandle;
const osThreadAttr_t IMU_Ctrl_attributes = {
  .name = "IMU_Ctrl",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Whole_Body_Ctrl */
osThreadId_t Whole_Body_CtrlHandle;
const osThreadAttr_t Whole_Body_Ctrl_attributes = {
  .name = "Whole_Body_Ctrl",
  .stack_size = 4096 * 6,
  .priority = (osPriority_t) osPriorityRealtime,
};
/* Definitions for BLE_Comm_Hdlr */
 osThreadId_t BLE_Comm_HdlrHandle;
 const osThreadAttr_t BLE_Comm_Hdlr_attributes = {
   .name = "BLE_Comm_Hdlr",
   .stack_size = 1024 * 4,
   .priority = (osPriority_t) osPriorityNormal,
 };
 /* Definitions for Data_Ctrl */
 osThreadId_t Data_CtrlHandle;
 const osThreadAttr_t Data_Ctrl_attributes = {
   .name = "Data_Ctrl",
   //.stack_size = 1024 * 1,
   .stack_size = 1024 * 2,
   .priority = (osPriority_t) osPriorityHigh,
 };

 /* Definitions for Audio_Ctrl */
 osThreadId_t Audio_CtrlHandle;
 const osThreadAttr_t Audio_Ctrl_attributes = {
   .name = "Audio_Ctrl",
   .stack_size = 512 * 1,
   .priority = (osPriority_t) osPriorityNormal,
   //.priority = (osPriority_t) osPriorityHigh,
 };

 osThreadId_t WiFi_Comm_HdlrHandle;
 const osThreadAttr_t WiFi_Comm_Hdlr_attributes = {
   .name = "WiFi_Comm_Hdlr",
   .stack_size = 1024 * 1,
   //.priority = (osPriority_t) osPriorityNormal,
   .priority = (osPriority_t) osPriorityHigh,
 };

/* Definitions for BinSem_I2C1 */
osSemaphoreId_t BinSem_I2C1Handle;
const osSemaphoreAttr_t BinSem_I2C1_attributes = {
  .name = "BinSem_I2C1"
};
/* Definitions for BinSem_I2C2 */
osSemaphoreId_t BinSem_I2C2Handle;
const osSemaphoreAttr_t BinSem_I2C2_attributes = {
  .name = "BinSem_I2C2"
};
/* Definitions for BinSem_I2C3 */
osSemaphoreId_t BinSem_I2C3Handle;
const osSemaphoreAttr_t BinSem_I2C3_attributes = {
  .name = "BinSem_I2C3"
};
/* Definitions for BinSem_I2C4 */
osSemaphoreId_t BinSem_I2C4Handle;
const osSemaphoreAttr_t BinSem_I2C4_attributes = {
  .name = "BinSem_I2C4"
};
/* Definitions for BinSem_SPI1 */
osSemaphoreId_t BinSem_PlaySoundHandle;
const osSemaphoreAttr_t BinSem_PlaySound_attributes = {
  .name = "BinSem_PlaySound"
};
/* Definitions for BinSem_SPI2 */
osSemaphoreId_t BinSem_SPI2Handle;
const osSemaphoreAttr_t BinSem_SPI2_attributes = {
  .name = "BinSem_SPI2"
};
/* Definitions for BinSem_SPI3 */
osSemaphoreId_t BinSem_SPI3Handle;
const osSemaphoreAttr_t BinSem_SPI3_attributes = {
  .name = "BinSem_SPI3"
};
/* Definitions for BinSem_UART1 */
osSemaphoreId_t BinSem_UART1Handle;
const osSemaphoreAttr_t BinSem_UART1_attributes = {
  .name = "BinSem_UART1"
};
///* Definitions for BinSem_SDMMC1 */
osSemaphoreId_t BinSem_PlayBeepHandle;
const osSemaphoreAttr_t BinSem_PlayBeep_attributes = {
  .name = "BinSem_PlayBeep"
};
///* Definitions for BinSem_SAI1 */
//osSemaphoreId_t BinSem_SAI1Handle;
//const osSemaphoreAttr_t BinSem_SAI1_attributes = {
//  .name = "BinSem_SAI1"
//};
/* Definitions for BinSem_FDCAN1 */
osSemaphoreId_t BinSem_FDCAN1Handle;
const osSemaphoreAttr_t BinSem_FDCAN1_attributes = {
  .name = "BinSem_FDCAN1"
};
/* Definitions for BinSem_FDCAN2 */
osSemaphoreId_t BinSem_FDCAN2Handle;
const osSemaphoreAttr_t BinSem_FDCAN2_attributes = {
  .name = "BinSem_FDCAN2"
};
/* Definitions for BinSem_SPI4 */
osSemaphoreId_t BinSem_SPI1Handle;
const osSemaphoreAttr_t BinSem_SPI1_attributes = {
  .name = "BinSem_SPI1"
};
/* Definitions for BinSem_SPI5 */
osSemaphoreId_t BinSem_SPI5Handle;
const osSemaphoreAttr_t BinSem_SPI5_attributes = {
  .name = "BinSem_SPI5"
};
/* Definitions for BinSem_SPI6 */
osSemaphoreId_t BinSem_SPI6Handle;
const osSemaphoreAttr_t BinSem_SPI6_attributes = {
  .name = "BinSem_SPI6"
};

osSemaphoreId_t sdio_sync_semaphore;
const osSemaphoreAttr_t sdio_sync_semaphoreHandle_attributes = {
  .name = "SDIO_Sync"
};

/* Definitions for SDIOmutex */
osMutexId_t SDIOmutexHandle;
const osMutexAttr_t SDIOmutex_attributes = {
  .name = "SDIOmutex"
};
/* Definitions for SoundMutex */
osMutexId_t SoundMutexHandle;
const osMutexAttr_t SoundMutex_attributes = {
  .name = "SoundMutex"
};

/* Definitions for SD Buffering Mutex */
osMutexId_t mutex_sd_buffering;
const osMutexAttr_t mutex_sd_buffering_attributes = {
  .name = "Mutex_SD_Buffering"
};


/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartSystemCtrl(void *argument);
void StartDebugCtrl(void *argument);
void StartExtDevCtrl(void *argument);
void StartGaitCtrl(void *argument);
void StartIMUCtrl(void *argument);
void StartWholeBodyCtrl(void *argument);
void StartBLEComm(void *argument);
void StartDataCtrl(void *argument);
void StartAudioCtrl(void *argument);
void StartRiskMngtCtrl(void *argument);
void StartWiFiComm(void *argument);

extern void MX_USB_DEVICE_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  
	/* Create the mutex(es) */
	/* creation of SDIOmutex */
	SDIOmutexHandle = osMutexNew(&SDIOmutex_attributes);

	/* creation of SoundMutex */
	SoundMutexHandle = osMutexNew(&SoundMutex_attributes);

  /* creation of SD Buffering Mutex */
	mutex_sd_buffering = osMutexNew(&mutex_sd_buffering_attributes);

  /* USER CODE END RTOS_MUTEX */

  /* Create the semaphores(s) */
  /* creation of BinSem_I2C1 */
  BinSem_I2C1Handle = osSemaphoreNew(1, 1, &BinSem_I2C1_attributes);

  /* creation of BinSem_I2C2 */
  BinSem_I2C2Handle = osSemaphoreNew(1, 1, &BinSem_I2C2_attributes);

  /* creation of BinSem_I2C3 */
  BinSem_I2C3Handle = osSemaphoreNew(1, 1, &BinSem_I2C3_attributes);

  /* creation of BinSem_I2C4 */
  BinSem_I2C4Handle = osSemaphoreNew(1, 1, &BinSem_I2C4_attributes);

  /* creation of BinSem_PlaySound */
  BinSem_PlaySoundHandle = osSemaphoreNew(1, 0, &BinSem_PlaySound_attributes);

  /* creation of BinSem_SPI2 */
  BinSem_SPI2Handle = osSemaphoreNew(1, 1, &BinSem_SPI2_attributes);

  /* creation of BinSem_SPI3 */
  BinSem_SPI3Handle = osSemaphoreNew(1, 1, &BinSem_SPI3_attributes);

  /* creation of BinSem_UART7 */
  BinSem_UART1Handle = osSemaphoreNew(1, 1, &BinSem_UART1_attributes);

//  /* creation of BinSem_SDMMC1 */
  BinSem_PlayBeepHandle = osSemaphoreNew(1, 0, &BinSem_PlayBeep_attributes);
//
//  /* creation of BinSem_SAI1 */
//  BinSem_SAI1Handle = osSemaphoreNew(1, 1, &BinSem_SAI1_attributes);

  /* creation of BinSem_FDCAN1 */
  BinSem_FDCAN1Handle = osSemaphoreNew(1, 1, &BinSem_FDCAN1_attributes);

  /* creation of BinSem_FDCAN2 */
  BinSem_FDCAN2Handle = osSemaphoreNew(1, 1, &BinSem_FDCAN2_attributes);

  /* creation of BinSem_SPI1 */
  BinSem_SPI1Handle = osSemaphoreNew(1, 1, &BinSem_SPI1_attributes);

  /* creation of BinSem_SPI5 */
  BinSem_SPI5Handle = osSemaphoreNew(1, 1, &BinSem_SPI5_attributes);

  /* creation of BinSem_SPI6 */
  BinSem_SPI6Handle = osSemaphoreNew(1, 1, &BinSem_SPI6_attributes);

  sdio_sync_semaphore = osSemaphoreNew(1, 0, &sdio_sync_semaphoreHandle_attributes);			// sync semaphore create

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
#ifdef _USE_DEBUG_CLI
  /* creation of Debug_Ctrl */
  Debug_CtrlHandle = osThreadNew(StartDebugCtrl, NULL, &Debug_Ctrl_attributes);
#else

  /* creation of Risk_Management_Ctrl */
  Risk_MngHandle = osThreadNew(StartRiskMngtCtrl, NULL, &Risk_Mng_attributes);

  /* creation of System_Ctrl */
  System_CtrlHandle = osThreadNew(StartSystemCtrl, NULL, &System_Ctrl_attributes);
  
  /* creation of Ext_Dev_Ctrl */
  Ext_Dev_CtrlHandle = osThreadNew(StartExtDevCtrl, NULL, &Ext_Dev_Ctrl_attributes);

  /* creation of Gait_Ctrl */
  Gait_CtrlHandle = osThreadNew(StartGaitCtrl, NULL, &Gait_Ctrl_attributes);

  /* creation of IMU_Ctrl */
//  IMU_CtrlHandle = osThreadNew(StartIMUCtrl, NULL, &IMU_Ctrl_attributes);

  /* creation of Whole_Body_Ctrl */
  Whole_Body_CtrlHandle = osThreadNew(StartWholeBodyCtrl, NULL, &Whole_Body_Ctrl_attributes);

  /* creation of BLE_Comm_Hdlr */
  BLE_Comm_HdlrHandle = osThreadNew(StartBLEComm, NULL, &BLE_Comm_Hdlr_attributes);

  /* creation of Data_Ctrl_Hdlr */
  Data_CtrlHandle = osThreadNew(StartDataCtrl, NULL, &Data_Ctrl_attributes);

  /* creation of Play_Sound_Hdlr */
  Audio_CtrlHandle = osThreadNew(StartAudioCtrl, NULL, &Audio_Ctrl_attributes);

  /* creation of WiFi_Comm_Hdlr */
  WiFi_Comm_HdlrHandle = osThreadNew(StartWiFiComm, NULL, &WiFi_Comm_Hdlr_attributes);

#endif /*_USE_DEBUG_CLI*/

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}


/* USER CODE BEGIN Header_StartSystemCtrl */
/**
  * @brief  Function implementing the System_Ctrl thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartSystemCtrl */
TickType_t xRiskMngtCtrlLastWakeTime;
const TickType_t xRiskMngtTimeIncrement = pdMS_TO_TICKS(10); // 1ms interval for RiskMng

void StartRiskMngtCtrl(void *argument)
{
  /* USER CODE BEGIN StartSystemCtrl */
	InitRiskMngtHdlr();

  // Initialize xWholeBodyCtrlLastWakeTime with the current FreeRTOS time
	xRiskMngtCtrlLastWakeTime = xTaskGetTickCount();

  /* Infinite loop */
  for(;;)
  {
	  RunRiskMngtHdlr();
    // Wait for the next task
	  vTaskDelayUntil(&xRiskMngtCtrlLastWakeTime, xRiskMngtTimeIncrement);
  }
  /* USER CODE END StartSystemCtrl */
}

TickType_t xSystemCtrlLastWakeTime;
const TickType_t xSystemCtrlTimeIncrement = pdMS_TO_TICKS(10); // 1ms interval for SystemCtrl

void StartSystemCtrl(void *argument)
{
  /* USER CODE BEGIN StartSystemCtrl */
  InitSysCtrl();

  // Initialize xWholeBodyCtrlLastWakeTime with the current FreeRTOS time
  xSystemCtrlLastWakeTime = xTaskGetTickCount();

  /* Infinite loop */
  for(;;)
  {
    RunSysCtrl();
    // Wait for the next task
	  vTaskDelayUntil(&xSystemCtrlLastWakeTime, xSystemCtrlTimeIncrement);
  }
  /* USER CODE END StartSystemCtrl */
}

/* USER CODE BEGIN Header_StartDebugCtrl */
TickType_t xDebugCtrlLastWakeTime;
const TickType_t xDebugCtrlTimeIncrement = pdMS_TO_TICKS(1); // 1ms interval for DebugCtrl, 바꾸지 말 것
/**
* @brief Function implementing the Debug_Ctrl thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartDebugCtrl */
void StartDebugCtrl(void *argument)
{
  /* USER CODE BEGIN StartDebugCtrl */
   InitDebugTask();

  // Initialize xDebugCtrlLastWakeTime with the current FreeRTOS time
  xDebugCtrlLastWakeTime = xTaskGetTickCount();

  /* Infinite loop */
  for(;;)
  {
     RunDebugTask();
    // Wait for the next task
	  vTaskDelayUntil(&xDebugCtrlLastWakeTime, xDebugCtrlTimeIncrement);
  }
  /* USER CODE END StartDebugCtrl */
}

/* USER CODE BEGIN Header_StartExtDevCtrl */
TickType_t xExtDevCtrlLastWakeTime;
const TickType_t xExtDevCtrlTimeIncrement = pdMS_TO_TICKS(10); // 10ms interval for ExtDevCtrl
/**
* @brief Function implementing the Ext_Dev_Ctrl thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartExtDevCtrl */
void StartExtDevCtrl(void *argument)
{
  /* USER CODE BEGIN StartExtDevCtrl */
   InitExtDevCtrl();

  // Initialize xExtDevCtrlLastWakeTime with the current FreeRTOS time
  xExtDevCtrlLastWakeTime = xTaskGetTickCount();

  /* Infinite loop */
  for(;;)
  {
     RunExtDevCtrl();
    // Wait for the next task
	  vTaskDelayUntil(&xExtDevCtrlLastWakeTime, xExtDevCtrlTimeIncrement);
  }
  /* USER CODE END StartExtDevCtrl */
}

/* USER CODE BEGIN Header_StartGaitCtrl */
TickType_t xGaitCtrlLastWakeTime;
const TickType_t xGaitCtrlTimeIncrement = pdMS_TO_TICKS(100); // 1ms interval for GaitCtrl
/**
* @brief Function implementing the Gait_Ctrl thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartGaitCtrl */
void StartGaitCtrl(void *argument)
{
  /* USER CODE BEGIN StartGaitCtrl */
  InitGaitCtrl();

  // Initialize xGaitCtrlLastWakeTime with the current FreeRTOS time
  xGaitCtrlLastWakeTime = xTaskGetTickCount();

  /* Infinite loop */
  for(;;)
  {
    RunGaitCtrl();
    // Wait for the next task
	  vTaskDelayUntil(&xGaitCtrlLastWakeTime, xGaitCtrlTimeIncrement);
  }
  /* USER CODE END StartGaitCtrl */
}

/* USER CODE BEGIN Header_StartIMUCtrl */
TickType_t xIMUCtrlLastWakeTime;
const TickType_t xIMUCtrlTimeIncrement = pdMS_TO_TICKS(1); // 1ms interval for IMUCtrl
/**
* @brief Function implementing the IMU_Ctrl thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartIMUCtrl */
void StartIMUCtrl(void *argument)
{
  /* USER CODE BEGIN StartIMUCtrl */
  InitIMUCtrl();

  // Initialize xIMUCtrlLastWakeTime with the current FreeRTOS time
  xIMUCtrlLastWakeTime = xTaskGetTickCount();

  /* Infinite loop */
  for(;;)
  {
    RunIMUCtrl();
    // Wait for the next task
	  vTaskDelayUntil(&xIMUCtrlLastWakeTime, xIMUCtrlTimeIncrement);
  }
  /* USER CODE END StartIMUCtrl */
}

/* USER CODE BEGIN Header_StartWholeBodyCtrl */
TickType_t xWholeBodyCtrlLastWakeTime;
const TickType_t xWholeBodyCtrlTimeIncrement = pdMS_TO_TICKS(1); // 1ms interval for WholeBodyCtrl
/**
* @brief Function implementing the Whole_Body_Ctrl thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartWholeBodyCtrl */
void StartWholeBodyCtrl(void *argument)
{
  /* USER CODE BEGIN StartWholeBodyCtrl */
  InitWholeBodyCtrl();

  // Initialize xWholeBodyCtrlLastWakeTime with the current FreeRTOS time
  xWholeBodyCtrlLastWakeTime = xTaskGetTickCount();
  
  /* Infinite loop */
  for(;;)
  {
    RunWholeBodyCtrl();
    // Wait for the next task
	  vTaskDelayUntil(&xWholeBodyCtrlLastWakeTime, xWholeBodyCtrlTimeIncrement);
  }
  /* USER CODE END StartWholeBodyCtrl */
}

/* USER CODE BEGIN Header_StartBLEComm */
TickType_t xBLECommHdlrLastWakeTime;
const TickType_t xBLECommHdlrPeriod = pdMS_TO_TICKS(100); // (x)ms period for BLECommHdlr
/**
* @brief Function implementing the BLE_Comm_Hdlr thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartBLEComm */
void StartBLEComm(void *argument)
{
  /* USER CODE BEGIN StartBLEComm */
  InitBLEComm();

  // Define the task's initial and period values
  xBLECommHdlrLastWakeTime = xTaskGetTickCount();

  /* Infinite loop */
  for(;;)
  {
    RunBLEComm();
    // Delay until the next period
	  vTaskDelayUntil(&xBLECommHdlrLastWakeTime, xBLECommHdlrPeriod);
  }
  /* USER CODE END StartBLEComm */
}

/* USER CODE BEGIN Header_StartDataCtrl */
TickType_t xDataCtrlLastWakeTime;
const TickType_t xDataCtrlPeriod = pdMS_TO_TICKS(100); // (x)ms period for DataCtrl
/**
* @brief Function implementing the Data_Ctrl thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartBLEComm */
void StartDataCtrl(void *argument)
{
  /* USER CODE BEGIN StartBLEComm */
  InitDataCtrl();

  // Define the task's initial and period values
  xDataCtrlLastWakeTime = xTaskGetTickCount();

  /* Infinite loop */
  for(;;)
  {
    RunDataCtrl();
    // Delay until the next period
	  vTaskDelayUntil(&xDataCtrlLastWakeTime, xDataCtrlPeriod);
  }
  /* USER CODE END StartBLEComm */
}

TickType_t xAudioCtrlLastWakeTime;
const TickType_t xAudioCtrlTimeIncrement = pdMS_TO_TICKS(10); // 10ms interval for SystemCtrl

void StartAudioCtrl(void *argument)
{
  /* USER CODE BEGIN StartSystemCtrl */
	InitAudioTask();

  // Initialize xWholeBodyCtrlLastWakeTime with the current FreeRTOS time
	xAudioCtrlLastWakeTime = xTaskGetTickCount();

  /* Infinite loop */
  for(;;)
  {
	  RunAudioTask();
    // Wait for the next task
	  vTaskDelayUntil(&xAudioCtrlLastWakeTime, xAudioCtrlTimeIncrement);
  }
  /* USER CODE END StartSystemCtrl */
}


TickType_t xWiFiCommLastWakeTime;
const TickType_t xWiFiCommTimeIncrement = pdMS_TO_TICKS(10);

void StartWiFiComm(void *argument)
{
  /* USER CODE BEGIN StartSystemCtrl */
	InitWiFiComm();

	xWiFiCommLastWakeTime = xTaskGetTickCount();
  /* Infinite loop */
  for(;;)
  {
	  RunWiFiComm();
    // Wait for the next task
	  vTaskDelayUntil(&xWiFiCommLastWakeTime, xWiFiCommTimeIncrement);
  }
  /* USER CODE END StartSystemCtrl */
}


/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

#endif /* SUIT_MINICM_ENABLED */

