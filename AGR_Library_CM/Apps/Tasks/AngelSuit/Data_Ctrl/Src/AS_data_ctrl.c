

#include "AS_data_ctrl.h"
#include "AS_Audio_Ctrl.h"

#ifdef SUIT_MINICM_ENABLED

/**
 *-----------------------------------------------------------
 *              TYPE DEFINITIONS AND ENUMERATIONS
 *-----------------------------------------------------------
 * @brief Enumerated types and structures central to this module.
 */

TaskObj_t dataCtrlTask;

SUIT_AudioState_t  SuitAudioState;

const char* SUITCM_AudioFiles[] = {
    "INVALID",
    "AudioFiles/001_system_init_volum_changed.wav",
    "AudioFiles/002_gait_start.wav",
	"AudioFiles/003_left_neutral_posture_not_cal.wav",
	"AudioFiles/004_right_neutral_posture_not_cal.wav",
	"AudioFiles/005_both_neutral_posture_not_cal.wav",
    "AudioFiles/006_left_comm_error.wav",
    "AudioFiles/007_right_comm_error.wav",
	"AudioFiles/008_both_comm_error.wav",
	"AudioFiles/009_left_imu_error.wav",
	"AudioFiles/010_right_imu_error.wav",
	"AudioFiles/011_both_imu_error.wav",
	"AudioFiles/012_neutral_completed.wav",
	"AudioFiles/013_battery5_alarm.wav",
	"AudioFiles/014_system_init_volum_changed.wav",
	"AudioFiles/015_system_exit.wav",
	"AudioFiles/016_audio_preview.wav",
	"AudioFiles/017_battery15_alarm.wav",
	"AudioFiles/018_safety_warning.wav",
	"AudioFiles/019_assist_to_standby.wav",
	"AudioFiles/020_gait_assist_mode.wav",
	"AudioFiles/021_resist_mode.wav",
	"AudioFiles/022_load_adjust_mode.wav",
	"AudioFiles/023_joint_limit_mode.wav",
	"INVALID", //24
	"AudioFiles/025_RM_init_fail.wav",
	"AudioFiles/026_RM_voltcurr_halt.wav",
	"AudioFiles/027_RM_temp_warning.wav",
	"AudioFiles/028_RM_temp_halt.wav",
	"AudioFiles/029_RM_MD_curr_sensor.wav",
	"AudioFiles/030_RM_MD_motor_OC.wav",
	"AudioFiles/031_RM_system_recovered.wav",
	"AudioFiles/032_RM_system_off.wav",
	"AudioFiles/033_RM_MD_temp_warning.wav",
	"AudioFiles/034_RM_battery_connect.wav",
	"AudioFiles/035_sts_mode.wav",
	"AudioFiles/036_sitting_ready.wav",
	"AudioFiles/037_sitting_start.wav",
	"AudioFiles/038_standing_ready.wav",
	"AudioFiles/039_standing_start.wav",
	"AudioFiles/040_standing.wav",
	"AudioFiles/041_sitting.wav",
};

extern osSemaphoreId_t BinSem_PlaySoundHandle;

/* FATFS basic fnc. test */
//IOIF_SD_Status_t initSDcardRes = IOIF_MSD_ERROR;
extern IOIF_SD_Status_t initSDcardRes;

IOIF_fCMD_res_t mountRes = FR_NOT_READY;
IOIF_fCMD_res_t openRes = FR_NOT_READY;
IOIF_fCMD_res_t readRes = FR_NOT_READY;
IOIF_fCMD_res_t writeRes = FR_NOT_READY;
IOIF_fCMD_res_t syncRes = FR_NOT_READY;

IOIF_fCMD_res_t loopend_FileClose_res = FR_NOT_READY;

FATFS		fatfsObj 	__attribute__((section(".FATFS_RAMD1_data")));
IOIF_FILE_t	fileObj		__attribute__((section(".FATFS_RAMD1_data")));

dataSaveFlag_t dataSaveMode = DATA_SAVE_ABORT;
audioType_t	   audioOutputMode = AUDIO_BEEP_MODE;

uint16_t audioVolume = 100;

/**
 *------------------------------------------------------------
 *                           VARIABLES
 *------------------------------------------------------------
 * @brief Variables accessible throughout the application.
 */

uint32_t dataCtrlLoopCnt;

uint32_t writeByte = 1;
uint32_t readByte;

uint32_t writeFailCnt;
uint32_t mountFailCnt;

uint32_t sdTotalStorageByte;						//size of storage byte
bool 	 fileConsecutiveWrite = false;

static uint16_t file_index = 1; 				// 파일 인덱스
static uint32_t current_row_count = 0; 			// 현재 파일의 행 수
static uint32_t current_file_size = 0; 			// 현재 파일 크기(바이트)


/**
 *------------------------------------------------------------
 *                 STATIC FUNCTION PROTOTYPES
 *------------------------------------------------------------
 * @brief Static Function prototypes for this module.
 */

/* -------------------- STATE FUNCTION -------------------- */
static void StateOff_Run(void);

static void StateStandby_Ent(void);
static void StateStandby_Run(void);

static void StateEnable_Ent(void);
static void StateEnable_Run(void);
static void StateEnable_Ext(void);

static void StateError_Run(void);

/* ----------------------- FUNCTION ----------------------- */
static const char* ConstantToString(int constant);

static void OpenNewFile(void);
static void UpdateRowCount(const uint8_t *buffer, uint_fast16_t bufferSize);

/* ----------------------- ROUTINE ------------------------ */
/* --------------------- SDO CALLBACK --------------------- */


/**
 *------------------------------------------------------------
 *                      PUBLIC FUNCTIONS
 *------------------------------------------------------------
 * @brief Functions that interface with this module.
 */

/* --------------------- SDO CALLBACK --------------------- */
DOP_COMMON_SDO_CB(dataCtrlTask)

/* ------------------------- MAIN ------------------------- */
void InitDataCtrl(void)
{
	/* Init Task */
    InitTask(&dataCtrlTask);
	DOPC_AssignTaskID(&dataCtrlTask, TASK_IDX_DATA_CTRL);

	/* Init Device */

	/* State Definition */
	TASK_CREATE_STATE(&dataCtrlTask, TASK_STATE_OFF,      NULL,				StateOff_Run,       NULL,				true);
	TASK_CREATE_STATE(&dataCtrlTask, TASK_STATE_STANDBY,  StateStandby_Ent,	StateStandby_Run,	NULL,       		false);
	TASK_CREATE_STATE(&dataCtrlTask, TASK_STATE_ENABLE,   StateEnable_Ent,	StateEnable_Run, 	NULL,  				false);
	TASK_CREATE_STATE(&dataCtrlTask, TASK_STATE_ERROR,    NULL,				StateError_Run,    	NULL,				false);

	/* Routine Definition */

	/* DOD Definition */
	// DOD
	// DOP_CreateDOD(TASK_IDX_DATA_CTRL);

   	// PDO
	// DOP_COMMON_PDO_CREATE(TASK_IDX_DATA_CTRL, dataCtrlTask);

	// SDO
	// DOP_COMMON_SDO_CREATE(TASK_IDX_DATA_CTRL)

	/* Test Log using USB */
//	IOIF_InitUSB(IOIF_USBD_CDC, IOIF_USB_TIM_NULL);
//    /* File-system_test */
//	IOIF_WriteGPIOPin(IOIF_GPIO_PORT_G, IOIF_GPIO_PIN_5, IOIF_GPIO_PIN_SET); //Enable SD Card Power On
//
//	osDelay(10);
//
//    initSDcardRes = IOIF_FATFS_SD_Init(IOIF_SD1, (uint8_t*) "0:");

	// if (initSDcardRes == IOIF_MSD_OK) {
	// 	mountRes = IOIF_FileMount(&fatfsObj, (uint8_t*)"0:");
	// }

	// if (mountRes == FR_OK) {
	// 	writeRes = IOIF_FileWrite(&fileObj, (uint8_t*)"0:SUIT_K10_DATA_01.csv", title_str, strlen(title_str), &writeByte);
	// }

	// if (mountRes == FR_OK) {
	// 	mountRes = IOIF_FileUnmount((uint8_t*)"0:");
	// }
	
	// osDelay(1);
}

void RunDataCtrl(void)
{
	RunTask(&dataCtrlTask);
}


/* ----------------------- FUNCTION ----------------------- */


/**
 *------------------------------------------------------------
 *                      STATIC FUNCTIONS
 *------------------------------------------------------------
 * @brief Functions intended for internal use within this module.
 */

/* -------------------- STATE MACHINE --------------------- */
static void StateOff_Run(void)
{
	dataCtrlLoopCnt = 0;

	uint8_t t_wholebodyCtrlState = DOPC_GetTaskState(TASK_IDX_WHOLE_BODY_CTRL);
	if (t_wholebodyCtrlState == TASK_STATE_STANDBY || t_wholebodyCtrlState == TASK_STATE_ENABLE) {

		if (initSDcardRes == IOIF_MSD_OK) {
			mountRes = IOIF_FileMount(&fatfsObj, (uint8_t*)"0:");	// Mount the file system
		}
		StateTransition(&dataCtrlTask.stateMachine, TASK_STATE_STANDBY);
	}

}

static void StateStandby_Ent(void)
{

}

static void StateStandby_Run(void)
{
	if (rm_power_off == true )
		audioOutputMode = AUDIO_INVALID; // 전원 꺼지기 전 md 저장을 위해 대기 시, 오디오 중복 재생 방지

	if(audioOutputMode == AUDIO_FILE_PLAY && dataSaveMode == DATA_SAVE_ABORT ){
		if(!(FSMMngrObj.state_curr >= 46 && FSMMngrObj.state_curr <= 63)) {
			if(osSemaphoreAcquire(BinSem_PlaySoundHandle, osWaitForever) == osOK) {
				if(SuitAudioState.audio_Isplay != true && SuitAudioState.audio_id != AUDIO_ID_INVALID) {
					//				SuitAudioState.audio_Isplay = true; //보류
					IOIF_SAI_PlayWaveFile((uint8_t*)"1:AudioFiles/", (uint8_t*)ConstantToString(SuitAudioState.audio_id), audioVolume);
					SuitAudioState.audio_Isplay = false;
					SuitAudioState.latest_played_audio_id = SuitAudioState.audio_id;

					if(SuitAudioState.latest_played_audio_id == AUDIO_ID_26 || SuitAudioState.latest_played_audio_id == AUDIO_ID_28) rm_power_off = true;
					//  RM에 선언되었으나 세마포어 때문인지 rm 수행이 늦어 오디오 중복되는 현상 방지
				}
			}
		}
	}

	if (dataSaveMode == DATA_SAVE_ON)
		StateTransition(&dataCtrlTask.stateMachine, TASK_STATE_ENABLE);
}

static void StateEnable_Ent(void)
{

}

static void StateEnable_Run(void)
{
	/* Data Storage Test : 20240128 */
	// if(dataSaveMode == DATA_SAVE_ON) {
		if(osSemaphoreAcquire(sdio_sync_semaphore, osWaitForever) == osOK) {
			// sync-up with sd buffer swap(switch),
			if (mountRes == FR_OK && fileConsecutiveWrite == false) {
				if (openRes == FR_OK) {  // 파일이 열려있다면 먼저 닫는다
					loopend_FileClose_res = IOIF_FileClose(&fileObj); // 기존 파일 닫기
				}
				OpenNewFile();
			}
			// if (mountRes == FR_OK && fileConsecutiveWrite == false)
			// 	openRes = IOIF_FileOpenCreateAppend(&fileObj, (uint8_t*)"0:RobotData/SUIT_DATA_SAVE.csv");

			if (openRes == FR_OK) {
				if (dataSaveMode == DATA_SAVE_ON) {
					osMutexAcquire(SDIOmutexHandle, BUFFER_SD_TIMEOUT);					// Mutex Lock

					if (openRes == FR_OK) {
						if(sd_buf_cur == sd_buf_1)
							writeRes = IOIF_fWrite(&fileObj, sd_buf_2, sizeof(sd_buf_2), &writeByte);
						else
							writeRes = IOIF_fWrite(&fileObj, sd_buf_1, sizeof(sd_buf_1), &writeByte);
					}

					syncRes = IOIF_FileSync(&fileObj);									// file-sync

					if (syncRes == FR_OK)
						fileConsecutiveWrite = true;
					else
						fileConsecutiveWrite = false;									// retry file new-open

					osMutexRelease(SDIOmutexHandle);									// Mutex un-lock

					if (writeRes != FR_OK) {
						writeFailCnt++;
					}

					dataCtrlLoopCnt++;
				} else if (dataSaveMode == DATA_SAVE_ABORT) {							// loop test abort
					loopend_FileClose_res = IOIF_FileClose(&fileObj);					// closed file if test is abort
					StateTransition(&dataCtrlTask.stateMachine, TASK_STATE_STANDBY);
				} else {																// loop test done
					loopend_FileClose_res = IOIF_FileClose(&fileObj);					// closed file if test is abort
					mountRes = IOIF_FileUnmount((uint8_t*)"0:");						// file un-mount
				}
			}
		}
	// }
}

/* ----------------------- FUNCTION ----------------------- */
static const char* ConstantToString(int constant) 
{
    if (constant >= AUDIO_ID_INVALID && constant <= AUDIO_ID_MAX - 1)
        return SUITCM_AudioFiles[constant];

    return NULL;
}

static void StateError_Run(void)
{
	// TODO : Error Handle
}

static void OpenNewFile(void) 
{
	// TODO : 데이터 저장 날짜와 시간 필요!?
    char filename[64];
    sprintf(filename, "0:RobotData/SUIT_LOGGED_DATA-%d.csv", file_index++);
    
    // 파일 열기
    openRes = IOIF_FileOpenCreateAppend(&fileObj, (uint8_t*)filename);
    fileConsecutiveWrite = (openRes == FR_OK); // 파일 열기 성공 시 연속 쓰기 활성화
    current_row_count = 0;
    current_file_size = 0;
}

// 데이터의 개행 문자 수 계산하여 행 수 업데이트
static void UpdateRowCount(const uint8_t *buffer, uint_fast16_t bufferSize) 
{
    for (int i = 0; i < bufferSize; i++) {
        if (buffer[i] == '\n') {
            current_row_count++;
        }
    }
}

/* ----------------------- ROUTINE ------------------------ */
/* --------------------- SDO CALLBACK --------------------- */


#endif /* SUIT_MINICM_ENABLED */
