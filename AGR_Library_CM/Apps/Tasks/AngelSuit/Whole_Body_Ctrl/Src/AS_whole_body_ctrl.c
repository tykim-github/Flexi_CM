/**
 * @file wholeBodyCtrlTask.c
 * @date Created on: Sep 21, 2023
 * @author AngelRobotics FW Team
 * @brief
 * @ref
 */
#include "AS_whole_body_ctrl.h"

#ifdef SUIT_MINICM_ENABLED

/**
 *-----------------------------------------------------------
 *              TYPE DEFINITIONS AND ENUMERATIONS
 *-----------------------------------------------------------
 * @brief Enumerated types and structures central to this module.
 */

/*--------------------------- For KWUniv ---------------------------*/
uint8_t ysw_cmd = 0;
KWUnivObj_t kwObj;
uint8_t ysw_debug = 0;
uint16_t pVecSendCnt = 0;
uint16_t fVecSendCnt = 0;

uint8_t motionMapIdx = 0;
uint8_t pVectorIdx = 0;
uint8_t fVectorIdx = 0;

int16_t yd_pvec = 0;
uint16_t L_pvec = 0;
uint8_t s0_pvec = 0;
uint8_t sd_pvec = 0;

uint8_t modeID_fvec = 0;
int16_t coe_fvec = 0;
uint16_t gvID_fvec = 0;
uint16_t delay_fvec = 0;

float u_test = 0.0;
/*-----------------------------------------------------------------*/

uint8_t ey_debug = 0;

TaskObj_t wholeBodyCtrlTask;
extern osSemaphoreId_t sdio_sync_semaphore;			//sdio transmit sync semaphore
extern osMutexId_t mutex_sd_buffering;				//buffering mutex
extern SUIT_AudioState_t SuitAudioState;
extern uint32_t total_error_code;
extern uint32_t p_total_error_code;

MotionAnalysisConditions MotionFlags;

SAM_Motion_Struct RH_Sagittal;
SAM_Motion_Struct LH_Sagittal;
SAM_Motion_Struct RK_Sagittal;
SAM_Motion_Struct LK_Sagittal;

/////////////////// Contents File System //////////////////////////////////////////////////////
/* File-system */
IOIF_SD_Status_t 	initSDcardRes = IOIF_MSD_ERROR;
IOIF_fCMD_res_t 	contentsfile_mountRes = FR_NOT_READY;

FATFS		contentsfsObj 	__attribute__((section(".FATFS_RAMD1_data")));
IOIF_FILE_t	contentsfileObj	__attribute__((section(".FATFS_RAMD1_data")));

/* Contents Files */
read_contents_status FSM_res = READ_CONTENTS_ERROR;
read_contents_status RS_res = READ_CONTENTS_ERROR;
read_contents_status MM_res = READ_CONTENTS_ERROR;
read_contents_status DMS_res = READ_CONTENTS_ERROR;

/* extern variables */
extern RobotSettingFileInfo RS_File;			// Info. Structure : Robot Setting File
extern FSMFileInfo 			FSM_File;			// Info. Structure : FSM File
extern DMSFileInfo 			DMS_File;			// Info. Structure : DMS File
extern MotionMapFileInfo 	MotionMap_File;		// Info. Structure : Motion Map File

extern osSemaphoreId_t BinSem_PlaySoundHandle;
extern audioType_t audioOutputMode;
extern MainSequence_Enum MD_state;

extern uint32_t mcu_temp;
/**
 *------------------------------------------------------------
 *                            VARIABLES
 *------------------------------------------------------------
 * @brief Variables accessible throughout the application.
 */

uint32_t wholeBodyCtrlLoopCnt;
uint32_t pwrOffCnt;
uint16_t StandbyCnt;
uint8_t standby_sw;
static uint8_t lastStateCurr;

//float   SittoStandDuration = 5;
//float   StandtoSitDuration = 2.5;
//uint8_t  StandtoSitAssistLevel = 0;
//uint8_t  SittoStandAssistLevel = 0;

uint16_t SUIT_totalDuration = 0;
uint16_t SUIT_Duration = 0;
uint16_t countFor1sec = 0; // 1초 카운트를 위한 변수
uint16_t countFor1secSTS = 0;	// STS Mode 상태분석을 위한 1초 카운트 변수

uint16_t is_start;
uint16_t extension_start;

/* For Data Save */
//////////////////////////////////////////////////////////////////////////////////////////////
uint8_t sd_buf_1[SWAP_SD_BUF_SIZE] __attribute__((section(".FATFS_RAMD1_data")));	// switching sd buffer 1
uint8_t sd_buf_2[SWAP_SD_BUF_SIZE] __attribute__((section(".FATFS_RAMD1_data")));	// switching sd buffer 2

uint_fast16_t* cur_buf_pos;
uint_fast16_t cur_buf_space;

uint_fast16_t sd_buf_1_pos = 0;     //sd buf 1 position(index)
uint_fast16_t sd_buf_2_pos = 0;     //sd buf 2 position(index)

uint8_t *sd_buf_cur = sd_buf_1;     //current buffer pointer : start with sd buf 1
uint8_t *sd_buf_next = sd_buf_2;    //next buffer pointer

uint8_t hexDataCursor = 0;
uint8_t sdSendDataToHex[HEX_BUF_SIZE]; // data buffer to hex

uint8_t test;
uint8_t pdo_test_0;
uint8_t pdo_test_1;
uint8_t pdo_test_2;
uint8_t pdo_test_3;

int convert_res = 0;
uint32_t dataSaveCnt = 0;

static uint32_t lastDataSaveTime = 0;
static uint8_t oneMinuteCnt = 0;

float inter_para[6] = {0, 0, 0, 5, 0, 1};

PIDObject MANU_RH = {0, };
PIDObject MANU_LH = {0, };

uint8_t oneTimeSave = 0;

uint8_t dataSaveFinished = 0;

//////////////////////////////////////////////////////////////////////////////////////////////
uint8_t isSUITReady = 0;
uint8_t neutralPosCalCMD = 0;
bool isNeutralCalCompleted = true;
bool isNeutralSaved = true;

uint8_t canOperate = 0;

float STS_torque = 0;
float f_STS_torque = 0;
uint16_t STS_cnt = 0;
uint8_t STS_odd = 0;
float RightHipSmartAssistGravityCompensation;
float LeftHipSmartAssistGravityCompensation;
float RightHipSmartAssistVelocityCompensation = 0.4;
float LeftHipSmartAssistVelocityCompensation = 0.4;

float RightKneeSmartAssistGravityCompensation;
float LeftKneeSmartAssistGravityCompensation;
float RightKneeSmartAssistVelocityCompensation;
float LeftKneeSmartAssistVelocityCompensation;

float RightHipAquaGravityCompensation;
float LeftHipAquaGravityCompensation;
float RightHipAquaVelocityCompensation;
float LeftHipAquaVelocityCompensation;

float RightKneeAquaGravityCompensation;
float LeftKneeAquaGravityCompensation;
float RightKneeAquaVelocityCompensation;
float LeftKneeAquaVelocityCompensation;

float RightHipUnivGravityCompensation;
float LeftHipUnivGravityCompensation;
float RightHipUnivVelocityCompensation;
float LeftHipUnivVelocityCompensation;

float RightKneeUnivGravityCompensation;
float LeftKneeUnivGravityCompensation;
float RightKneeUnivVelocityCompensation;
float LeftKneeUnivVelocityCompensation;

float RightHipFlexionLimit;
float RightHipExtensionLimit;
float RightHipVelocityLimit;

float LeftHipFlexionLimit;
float LeftHipExtensionLimit;
float LeftHipVelocityLimit;

float RightKneeFlexionLimit;
float RightKneeExtensionLimit;
float RightKneeVelocityLimit;
float LeftKneeFlexionLimit;
float LeftKneeExtensionLimit;
float LeftKneeVelocityLimit;

float LeftHipMaxAngle;
float RightHipMaxAngle;
float LeftHipMinAngle;
float RightHipMinAngle;
float LeftHipMaxVelocity;
float RightHipMaxVelocity;
float LeftHipMinVelocity;
float RightHipMinVelocity;

uint8_t GaitStop = 0;
uint8_t FirstStep = 0;
uint8_t halfStep = 0;

uint32_t gaitCountLeft[2];
uint32_t gaitCountRight[2];
float gaitCount[2];
float gaitLapCount;
uint32_t LeftGaitCountOn = 0;
uint32_t RightGaitCountOn = 0;

float RHamplitude, RHamplitude_max[2], RHamplitude_min[2];
float LHamplitude, LHamplitude_max[2], LHamplitude_min[2];

float GaitRHThighSagittalAngle_max, GaitRHThighSagittalAngle_min;
float GaitLHThighSagittalAngle_max, GaitLHThighSagittalAngle_min;

float GaitRHThighSagittalVelocity_max, GaitRHThighSagittalVelocity_min;
float GaitLHThighSagittalVelocity_max, GaitLHThighSagittalVelocity_min;

uint8_t FSM_prev_state;

float Asymmetry[2];
float AsymmetryAvg = 0;
double AsymmetryAvgSum = 0;
uint32_t AsymmetryAvgCnt = 0;

float R_ThighSagittalAngle;
float L_ThighSagittalAngle;
float R_ThighSagittalVelocity;
float L_ThighSagittalVelocity;
float R_ThighSagittalVelocity_1;
float L_ThighSagittalVelocity_1;
float R_ThighSagittalVelocity_2;
float L_ThighSagittalVelocity_2;
float R_ThighSagittalVelocity_3;
float L_ThighSagittalVelocity_3;
float L_ShankSagittalAngle;
float R_ShankSagittalAngle;

float RH_PositionAct;
float LH_PositionAct;
float RH_EncoderVelocity;
float LH_EncoderVelocity;

float RH_IMU_TVCFDegree;
float LH_IMU_TVCFDegree;
float RH_IMU_TVCFDeg_sagittal, LH_IMU_TVCFDeg_sagittal;
float RH_IMU_TVCFDeg_frontal, LH_IMU_TVCFDeg_frontal;
float RK_PositionAct;
float LK_PositionAct;
float RK_EncoderVelocity;
float LK_EncoderVelocity;
float RK_IMU_TVCFDeg_sagittal, LK_IMU_TVCFDeg_sagittal;
float RK_IMU_TVCFDeg_frontal, LK_IMU_TVCFDeg_frontal;

float PelvicSagittalAngle, PelvicFrontalAngle;

float RH_ThighNeutralSagittalAngle;
float LH_ThighNeutralSagittalAngle;
float RK_ThighNeutralSagittalAngle;
float LK_ThighNeutralSagittalAngle;

float RH_accXCalib, RH_accYCalib, RH_accZCalib;
float LH_accXCalib, LH_accYCalib, LH_accZCalib;
float RH_gyroXCalib, RH_gyroYCalib, RH_gyroZCalib;
float LH_gyroXCalib, LH_gyroYCalib, LH_gyroZCalib;

float RK_accXCalib, RK_accYCalib, RK_accZCalib;
float LK_accXCalib, LK_accYCalib, LK_accZCalib;
float RK_gyroXCalib, RK_gyroYCalib, RK_gyroZCalib;
float LK_gyroXCalib, LK_gyroYCalib, LK_gyroZCalib;

float RH_accXGlobal[2], RH_accYGlobal[2], RH_accZGlobal[2];
float LH_accXGlobal[2], LH_accYGlobal[2], LH_accZGlobal[2];
float RH_gyroXGlobal[2], RH_gyroYGlobal[2], RH_gyroZGlobal[2];
float LH_gyroXGlobal[2], LH_gyroYGlobal[2], LH_gyroZGlobal[2];

float RK_accXGlobal[2], RK_accYGlobal[2], RK_accZGlobal[2];
float LK_accXGlobal[2], LK_accYGlobal[2], LK_accZGlobal[2];
float RK_gyroXGlobal[2], RK_gyroYGlobal[2], RK_gyroZGlobal[2];
float LK_gyroXGlobal[2], LK_gyroYGlobal[2], LK_gyroZGlobal[2];

/* 앉기 서기 보조 모드 테스트 */
uint8_t STSMode = 0;
uint8_t AssistMode = 0;

uint8_t PostureHold;
uint8_t SitReadyButton;
uint8_t StartSittingButton;
uint8_t StandReadyButton;
uint8_t StartStandingButton;

uint8_t STS_P_Vector_StartSittingDuration;
uint8_t STS_P_Vector_StartStandingDuration;

uint8_t STS_P_Vector_Duration_Completed_RH;
uint8_t STS_P_Vector_Duration_Completed_LH;
uint8_t STS_P_Vector_Duration_Completed_RK;
uint8_t STS_P_Vector_Duration_Completed_LK;

// STS Mode Pro App에 띄울 내용
uint16_t sitCount = 0;
uint16_t standCount = 0;
uint32_t sitTime =0;
uint32_t standTime=0;
uint32_t accumulateSitTime=0;
uint32_t accumulateStandTime=0;
uint8_t prev_state=0;
uint8_t prev_FSM_state=0;
float sumY_L;
float sumY_R;
float sumsumY_L;
float sumsumY_R;
uint8_t FSMStatePrev;

// Post Processing Save용
bool isFirstSaveData = true;
bool isSecondSaveData = false;
bool isThirdSaveData = false;

uint8_t secondSaveDataCnt;
uint8_t thirdSaveDataCnt;

uint32_t FirstDataSwapCnt;
uint32_t SecondDataSwapCnt;
uint32_t ThirdDataSwapCnt;

static bool isChangedMode = true;
static ControlMode lastMode = DEFAULT_CONTRL_MODE; // 이전 모드 추적

static bool isChangedAssistLevel = true;
static float lastAssitLevel = 0.0f; // 이전 보조력 추적

uint8_t H10_lastStateCurr = 0; // 0 means not set

uint8_t lastAckSignal = 0;
uint16_t sameSignalCnt = 0;
uint8_t isExtBoardConnected = 0;
uint8_t extensionBoardEnable = 1;

/**
 *------------------------------------------------------------
 *                 STATIC FUNCTION PROTOTYPES
 *------------------------------------------------------------
 * @brief Static Function prototypes for this module.
 */

/* -------------------- STATE FUNCTION -------------------- */
static void StateOff_Ent(void);
static void StateOff_Run(void);

static void StateStandby_Run(void);

static void StateEnable_Ent(void);
static void StateEnable_Run(void);
static void StateEnable_Ext(void);

static void StateError_Run(void);

/* ----------------------- FUNCTION ----------------------- */
static void CalculateDuration(AS_TrainingInfo_t* currentSession);
static void CheckSAMIMU(SAM_Motion_Struct* RH_MotionData, SAM_Motion_Struct* LH_MotionData);
static void CheckStateNSetCompGain(void);
static void CheckMDJointLimitRoutine(void);
static void SetMaxMinJointAngleVelocity(void);
static void CheckCanOperate(void);
static void CheckNeutralPostureCMD(void);

static float ScaleInt16ToFloat(int16_t value, float scaleFactor);
static float ScaleUInt16ToFloat(uint16_t value, float scaleFactor);

/* Data Storage For Battery Usage */
//static void SaveBatUsage(void);

/* For Data Save */
static inline void _SD_DBuffered_Transmit(uint8_t *data, uint_fast16_t data_len);			// Data buffering Transmission functions

/* Data Save To Hex */
static char Num2Str(uint8_t num);
static void Append_SD_Data_Float16(uint8_t t_size, float t_data, float conversion_constant);
static void Append_SD_Data_Uint8(uint8_t t_size, uint8_t t_data);
static void Append_SD_Data_Uint16(uint8_t t_size, uint16_t t_data);
static void Append_SD_Data_Uint32(uint8_t t_size, uint32_t t_data);
static void Append_SD_Data_Uint64(uint8_t t_size, uint64_t t_data);

static void SaveDataMassStorageToHex(void);
static void AppendSDData(SAM_Motion_Struct MotionData, int DevIdx);

static void InitSAMMotionData(SAM_Motion_Struct* SAM_MotionData);
static void UpdatePDOData(void);
static void CheckVoiceON(void);
static void UpdateMotionAnalysis_H10(void);
static void UpdateMotionAnalysis_K10(void);
static void GaitAnalysis(void);
static void STSAnalysis(void);

static void DecodingPDOData(SAM_Motion_Struct* MotionData, int DevIdx);
static void UpdateMotionData(void);

/* --------------------- SDO CALLBACK --------------------- */
static void Set_RH_NeutralPosture(DOP_SDOArgs_t* t_req, DOP_SDOArgs_t* t_res);
static void Set_LH_NeutralPosture(DOP_SDOArgs_t* t_req, DOP_SDOArgs_t* t_res);
static void Set_RK_NeutralPosture(DOP_SDOArgs_t* t_req, DOP_SDOArgs_t* t_res);
static void Set_LK_NeutralPosture(DOP_SDOArgs_t* t_req, DOP_SDOArgs_t* t_res);

static void Set_RH_P_Vector_Duration_Completed(DOP_SDOArgs_t* t_req, DOP_SDOArgs_t* t_res);
static void Set_LH_P_Vector_Duration_Completed(DOP_SDOArgs_t* t_req, DOP_SDOArgs_t* t_res);
static void Set_RK_P_Vector_Duration_Completed(DOP_SDOArgs_t* t_req, DOP_SDOArgs_t* t_res);
static void Set_LK_P_Vector_Duration_Completed(DOP_SDOArgs_t* t_req, DOP_SDOArgs_t* t_res);

/*------------------------------------------------------- Added by 1NE (Extension Board) ------------------------------------------------------*/
static void DecodingPDOData_expVer(SAM_Motion_Struct* MotionData, int DevIdx);
static void UpdatePDOData_1NE(void);
static void DetectConsecutiveAckSiganl(void);
static void SettingSendDataFromCMtoEXT_1NE(void);
static void Set_ExtensionBoardEnable(DOP_SDOArgs_t* t_req, DOP_SDOArgs_t* t_res);
static void Set_ExtensionBoardDisable(DOP_SDOArgs_t* t_req, DOP_SDOArgs_t* t_res);
/*---------------------------------------------------------------------------------------------------------------------------------------------*/


/**
 *------------------------------------------------------------
 *                      PUBLIC FUNCTIONS
 *------------------------------------------------------------
 * @brief Functions that interface with this module.
 */
/* --------------------- SDO CALLBACK --------------------- */
DOP_COMMON_SDO_CB(wholeBodyCtrlTask)

/* ------------------------- MAIN ------------------------- */
void InitWholeBodyCtrl(void)
{
	MANU_RH.Kp = 0.05;
	MANU_RH.Kd = 0.005;

	MANU_LH.Kp = 0.05;
	MANU_LH.Kd = 0.005;

	/* Init Task */
	InitTask(&wholeBodyCtrlTask);
	DOPC_AssignTaskID(&wholeBodyCtrlTask, TASK_IDX_WHOLE_BODY_CTRL);

	/* State Definition */
	TASK_CREATE_STATE(&wholeBodyCtrlTask,  TASK_STATE_OFF,      StateOff_Ent,	    StateOff_Run,     NULL,					true);
	TASK_CREATE_STATE(&wholeBodyCtrlTask,  TASK_STATE_STANDBY,  NULL,			    StateStandby_Run, NULL,					false);
	TASK_CREATE_STATE(&wholeBodyCtrlTask,  TASK_STATE_ENABLE,   StateEnable_Ent,	StateEnable_Run,  StateEnable_Ext,  	false);
	TASK_CREATE_STATE(&wholeBodyCtrlTask,  TASK_STATE_ERROR,    NULL,			    StateError_Run,   NULL,					false);

	/* Routine Definition */

	// DOD
	DOP_CreateDOD(TASK_IDX_WHOLE_BODY_CTRL);

	// SDO
	DOP_COMMON_SDO_CREATE(TASK_IDX_WHOLE_BODY_CTRL)

	DOP_CreateSDO(TASK_ID_WHOLEBODY,	SDO_ID_WHOLEBODY_RH_NeutralPosture,	DOP_FLOAT32,	Set_RH_NeutralPosture);
	DOP_CreateSDO(TASK_ID_WHOLEBODY,	SDO_ID_WHOLEBODY_LH_NeutralPosture,	DOP_FLOAT32,	Set_LH_NeutralPosture);
	DOP_CreateSDO(TASK_ID_WHOLEBODY,	SDO_ID_WHOLEBODY_RK_NeutralPosture,	DOP_FLOAT32,	Set_RK_NeutralPosture);
	DOP_CreateSDO(TASK_ID_WHOLEBODY,	SDO_ID_WHOLEBODY_LK_NeutralPosture,	DOP_FLOAT32,	Set_LK_NeutralPosture);

	DOP_CreateSDO(TASK_ID_WHOLEBODY,	SDO_ID_WHOLEBODY_RH_P_VECTOR_DURATION_COMPLETED,	DOP_UINT8,	Set_RH_P_Vector_Duration_Completed);
	DOP_CreateSDO(TASK_ID_WHOLEBODY,	SDO_ID_WHOLEBODY_LH_P_VECTOR_DURATION_COMPLETED,	DOP_UINT8,	Set_LH_P_Vector_Duration_Completed);
	DOP_CreateSDO(TASK_ID_WHOLEBODY,	SDO_ID_WHOLEBODY_RK_P_VECTOR_DURATION_COMPLETED,	DOP_UINT8,	Set_RK_P_Vector_Duration_Completed);
	DOP_CreateSDO(TASK_ID_WHOLEBODY,	SDO_ID_WHOLEBODY_LK_P_VECTOR_DURATION_COMPLETED,	DOP_UINT8,	Set_LK_P_Vector_Duration_Completed);
	
	/*------------------------------------------------------------------ 1NE added ------------------------------------------------------------------*/
	DOP_CreateSDO(TASK_ID_EXTDEV,	SDO_ID_EXTDEV_EXTENSION_BOARD_ENABLE,	DOP_UINT8,	Set_ExtensionBoardEnable);
	DOP_CreateSDO(TASK_ID_EXTDEV,	SDO_ID_EXTDEV_EXTENSION_BOARD_DISABLE,	DOP_UINT8,	Set_ExtensionBoardDisable);
	/*-----------------------------------------------------------------------------------------------------------------------------------------------*/

	// PDO
	// DOP_COMMON_PDO_CREATE(TASK_IDX_WHOLE_BODY_CTRL, wholeBodyCtrlTask);

	/* File-System Init. */
	IOIF_WriteGPIOPin(IOIF_GPIO_PORT_G, IOIF_GPIO_PIN_5, IOIF_GPIO_PIN_SET); //Enable SD Card Power On
	osDelay(10);

	/* SD Card & Audio play Init. */
	initSDcardRes = IOIF_FATFS_SD_Init(IOIF_SD1, (uint8_t*) "0:");
	if(initSDcardRes != IOIF_MSD_OK)
	{
		FaultArrange_t ID = {0, 4};
		FaultTaskCreate(ID.id, ID.category, FAULT_PRIORITY_REALTIME, FaultIDRegister, &ID, sizeof(ID));
	}

	if(IOIF_SAI_WavAudioFSInit((uint8_t*) "1:", IOIF_SAI_WAVPLAY_SD) != IOIF_SAI_WAV_STATUS_OK)
	{
		FaultArrange_t ID = {0, 3};
		FaultTaskCreate(ID.id, ID.category, FAULT_PRIORITY_REALTIME, FaultIDRegister, &ID, sizeof(ID));
	}


	/***** (1) Download FSM *****/
	// Load FSM File on Flash to RAM
	// Download_FSM1();
	//Download_Test_FSM(FSM2_File);

	/***** (2) Download MotionMap *****/
	/* (Begin) For File Save Unit Test */
	//Make_MotionMap_Examples();
	//Save_MotionMap();
	// Download_MotionMap();
	// Get_Max_PFI_Vectors_Length();
	//MM_SAVE_GOOD = Check_MM_Save();
	//Get_Max_PFI_Vectors_Length();
	/* (End) For File Save Unit Test */

	/***** (3) Download DMS *****/
	/* (Begin) For File Save Unit Test */
	//Make_DMS_Examples();
	//Save_DMS();
	// Download_DMS();
	//DMS_SAVE_GOOD = Check_DMS_Save();
	/* (End) For File Save Unit Test */
	//Download_Test_DMS(DMSFile1);

	/***** (4) Download RS *****/
	// Load Robot Setting File on Flash to RAM
	// Download_RobotSetting();
	/* (End) For File Save Unit Test */
	//Download_Test_RobotSetting(RS_File1);
	//    Download_Test_RobotSetting(RS_File_AS_Test);

	/* Initiation */
	// All_MD_Init();
	//    InitFDCANDevMngr();
	//    Make_Overall_PDODataList();
}

void RunWholeBodyCtrl(void)
{
	/* Run Device */
	RunTask(&wholeBodyCtrlTask);
}

/* ----------------------- FUNCTION ----------------------- */
float traj_calcul(float traj_para[], int time, float time_amp, float mag_amp, int time_offset)
{
	float traj_time_to_0 = (traj_para[0]) * 1000 * time_amp;
	float traj_time_to_1 = (traj_para[0] + traj_para[1]) * 1000 * time_amp;
	float traj_time_to_2 = (traj_para[0] + traj_para[1] + traj_para[2]) * 1000 * time_amp;
	float traj_time_to_3 = (traj_para[0] + traj_para[1] + traj_para[2] + traj_para[3]) * 1000 * time_amp;
	float traj_time_to_4 = (traj_para[0] + traj_para[1] + traj_para[2] + traj_para[3] + traj_para[4]) * 1000 * time_amp;
	float res = 0;
	float y_0;
	float y_d;
	float s_0;
	float s_d;
	float a_0;
	float a_1;
	float a_2;
	float a_3;
	float a_4;
	float a_5;

	if (time - time_offset < traj_time_to_0)
	{
		res = 0;
	}
	else if (time - time_offset >= traj_time_to_0 && time - time_offset < traj_time_to_1)
	{
		y_0 = 0;
		y_d = traj_para[5] * mag_amp;
		s_0 = 0;
		s_d = 0;
		a_0 = y_0;
		a_2 = 0.5 * s_0 * (y_d - y_0);
		a_3 = (10 - 1.5 * s_0 + 0.5 * s_d) * (y_d - y_0);
		a_4 = (-15 + 1.5 * s_0 - s_d) * (y_d - y_0);
		a_5 = (6 - 0.5 * s_0 + 0.5 * s_d) * (y_d - y_0);
		res = a_0 + a_2 * ((double)(time - traj_time_to_0 - time_offset) / (traj_para[1] * 1000 * time_amp)) * ((double)(time - traj_time_to_0 - time_offset) / (traj_para[1] * 1000 * time_amp)) + a_3 * ((double)(time - traj_time_to_0 - time_offset) / (traj_para[1] * 1000 * time_amp)) * ((double)(time - traj_time_to_0 - time_offset) / (traj_para[1] * 1000 * time_amp)) * ((double)(time - traj_time_to_0 - time_offset) / (traj_para[1] * 1000 * time_amp)) + a_4 * ((double)(time - traj_time_to_0 - time_offset) / (traj_para[1] * 1000 * time_amp)) * ((double)(time - traj_time_to_0 - time_offset) / (traj_para[1] * 1000 * time_amp)) * ((double)(time - traj_time_to_0 - time_offset) / (traj_para[1] * 1000 * time_amp)) * ((double)(time - traj_time_to_0 - time_offset) / (traj_para[1] * 1000 * time_amp)) + a_5 * ((double)(time - traj_time_to_0 - time_offset) / (traj_para[1] * 1000 * time_amp)) * ((double)(time - traj_time_to_0 - time_offset) / (traj_para[1] * 1000 * time_amp)) * ((double)(time - traj_time_to_0 - time_offset) / (traj_para[1] * 1000 * time_amp)) * ((double)(time - traj_time_to_0 - time_offset) / (traj_para[1] * 1000 * time_amp)) * ((double)(time - traj_time_to_0 - time_offset) / (traj_para[1] * 1000 * time_amp));
	}
	else if (time - time_offset >= traj_time_to_1 && time - time_offset < traj_time_to_2)
	{
		res = traj_para[5] * mag_amp;
	}
	else if (time - time_offset >= traj_time_to_2 && time - time_offset < traj_time_to_3)
	{
		y_0 = traj_para[5] * mag_amp;
		y_d = 0;
		s_0 = 0;
		s_d = 0;
		a_0 = y_0;
		a_2 = 0.5 * s_0 * (y_d - y_0);
		a_3 = (10 - 1.5 * s_0 + 0.5 * s_d) * (y_d - y_0);
		a_4 = (-15 + 1.5 * s_0 - s_d) * (y_d - y_0);
		a_5 = (6 - 0.5 * s_0 + 0.5 * s_d) * (y_d - y_0);
		res = a_0 + a_2 * ((double)(time - traj_time_to_2 - time_offset) / (traj_para[3] * 1000 * time_amp)) * ((double)(time - traj_time_to_2 - time_offset) / (traj_para[3] * 1000 * time_amp)) + a_3 * ((double)(time - traj_time_to_2 - time_offset) / (traj_para[3] * 1000 * time_amp)) * ((double)(time - traj_time_to_2 - time_offset) / (traj_para[3] * 1000 * time_amp)) * ((double)(time - traj_time_to_2 - time_offset) / (traj_para[3] * 1000 * time_amp)) + a_4 * ((double)(time - traj_time_to_2 - time_offset) / (traj_para[3] * 1000 * time_amp)) * ((double)(time - traj_time_to_2 - time_offset) / (traj_para[3] * 1000 * time_amp)) * ((double)(time - traj_time_to_2 - time_offset) / (traj_para[3] * 1000 * time_amp)) * ((double)(time - traj_time_to_2 - time_offset) / (traj_para[3] * 1000 * time_amp)) + a_5 * ((double)(time - traj_time_to_2 - time_offset) / (traj_para[3] * 1000 * time_amp)) * ((double)(time - traj_time_to_2 - time_offset) / (traj_para[3] * 1000 * time_amp)) * ((double)(time - traj_time_to_2 - time_offset) / (traj_para[3] * 1000 * time_amp)) * ((double)(time - traj_time_to_2 - time_offset) / (traj_para[3] * 1000 * time_amp)) * ((double)(time - traj_time_to_2 - time_offset) / (traj_para[3] * 1000 * time_amp));
	}
	else if (time - time_offset >= traj_time_to_3 && time - time_offset < traj_time_to_4)
	{
		res = 0;
	}

	if (traj_para[5] > 0)
	{
		if (res > traj_para[5] * mag_amp || res < -traj_para[5] * mag_amp)
		{
			res = 0;
		}
	}
	else
	{
		if (res > -traj_para[5] * mag_amp || res < traj_para[5] * mag_amp)
		{
			res = 0;
		}
	}
	return res;
}

void Run_MANU_PID_Control(PIDObject *t_PID_obj, float t_ref, float t_actual, float t_period)
{
	float t_err;

	t_PID_obj->ref = t_ref;
	t_PID_obj->act = t_actual;

	t_err = t_ref - t_actual;

	t_PID_obj->err_sum += t_err * t_period;
	t_PID_obj->err_diff = (t_err - t_PID_obj->err) / t_period;
	t_PID_obj->err = t_err;

	t_PID_obj->control_input = t_PID_obj->Kp * t_PID_obj->err + t_PID_obj->Ki * t_PID_obj->err_sum + t_PID_obj->Kd * t_PID_obj->err_diff;
	if (t_PID_obj->control_input > 2)
	{
		t_PID_obj->control_input = 2;
	}
	else if (t_PID_obj->control_input < -2)
	{
		t_PID_obj->control_input = -2;
	}
}


/**
 *------------------------------------------------------------
 *                      STATIC FUNCTIONS
 *------------------------------------------------------------
 * @brief Functions intended for internal use within this module.
 */

/* -------------------- STATE FUNCTION -------------------- */
static void StateOff_Ent(void)
{

}

static void StateOff_Run(void)
{
	wholeBodyCtrlLoopCnt = 0;
	is_start = 0;

	if (initSDcardRes == IOIF_MSD_OK) {
		contentsfile_mountRes = IOIF_FileMount(&contentsfsObj, (uint8_t*)"0:");	// Mount the file system

		FSM_res = ReadContentFile(&contentsfileObj, (uint8_t*)"ContentsFiles/SUIT_FSM_TEST.csv", OPERATION_FSM);

		RS_res = ReadContentFile(&contentsfileObj, (uint8_t*)"ContentsFiles/SUIT_RS.csv", ROBOT_SETTING);

		DMS_res = ReadContentFile(&contentsfileObj, (uint8_t*)"ContentsFiles/SUIT_DMS.csv", DMS);

		MM_res = ReadContentFile(&contentsfileObj, (uint8_t*)"ContentsFiles/SUIT_MM.csv", MOTION_MAP);

		if(!FSM_res || !RS_res || !DMS_res || !MM_res)
		{
			/* Copy to file for error check references file */
			//			memcpy(&RS_File_Read, &RS_File, sizeof(RS_File));
			//			memcpy(&FSM_File_Read, &FSM_File, sizeof(FSM_File));
			//			memcpy(&DMS_File_Read, &DMS_File, sizeof(DMS_File));
			//			memcpy(&MotionMap_File_Read, &MotionMap_File, sizeof(MotionMap_File));
		}
		Download_RobotSetting();
		InitFDCANDevMngr();
		Make_Overall_PDODataList();
	}

//	uint8_t t_sysCtrlState = DOPC_GetTaskState(TASK_IDX_SYSTEM_CTRL);
//	if (t_sysCtrlState == TASK_STATE_ENABLE && faultQueue.size == 0) {
//		StateTransition(&wholeBodyCtrlTask.stateMachine, TASK_STATE_STANDBY);
//	}

	/* changed by ysw for extension board initialization - KW Univ */
	// if (ysw_cmd == 1){
	// 	ysw_cmd = 0;
	// 	StateTransition(&wholeBodyCtrlTask.stateMachine, TASK_STATE_STANDBY);
	// }
	StateTransition(&wholeBodyCtrlTask.stateMachine, TASK_STATE_STANDBY);
}

static void StateStandby_Run(void)
{
	//	if (first_can_test == 0)	{
	//        Check_FD_CAN_COMMU_TX(NODE_ID_RH_SAG);
	//        Check_FD_CAN_COMMU_TX(NODE_ID_LH_SAG);
	//
	//        first_can_test = 1;
	//	}

	/* STEP 1) Activate MD & GRF CANFD */
	//	if (is_start == MSG_HDLR_ACTIVATE_CNT)	        { AllSetDevPDO(); }
	if (is_start == MSG_HDLR_ACTIVATE_CNT)	        {
		AllSetDevPDO_1NE();
	}	// 1NE_modified  (CNT should be larger than 500 when we use Expansion Board)

	/* STEP 2) Homing Incremental Encoder Angles using Absoulte Encoder Angles */
	/* STEP 3) Initialize All MD C vector as 0 */
	/* STEP 4) Send MotionMap for Initial Motion */
	/* STEP 5) Set Device Routines & State Enable */
	//	if (is_start == ALL_DEV_ROUTINE_ACTIVATE_CNT)	{ AllDevSetRoutines(); }
	if (is_start == ALL_DEV_ROUTINE_ACTIVATE_CNT)	{
		AllDevSetRoutines_1NE();
	}	// 1NE_modified

	//	if (is_start == ALL_DEV_TASK_STATE_CNT)	        { AllDevEnableStates(); }
	if (is_start == ALL_DEV_TASK_STATE_CNT)	        {
		AllDevEnableStates_1NE();
	}	// 1NE_modified

	/*-------------------------- 1NE added (P_vector SDO send) --------------------------*/
	if (is_start == P_VECTOR_SEND_CNT_1NE + (pVecSendCnt*P_VECTOR_SEND_DURATION_1NE)) {

		if (pVecSendCnt % 2 == 0) {		//RH send
			yd_pvec = MotionMap_File.MS[motionMapIdx].MD[0].p_vector[pVectorIdx].yd;
			L_pvec = MotionMap_File.MS[motionMapIdx].MD[0].p_vector[pVectorIdx].L;
			s0_pvec = MotionMap_File.MS[motionMapIdx].MD[0].p_vector[pVectorIdx].s0;
			sd_pvec = MotionMap_File.MS[motionMapIdx].MD[0].p_vector[pVectorIdx].sd;


			if (yd_pvec == 0 && L_pvec == 0 && s0_pvec == 0 && sd_pvec == 0) {

			}
			else {
//				Send_Pvector_to_EXT_1NE(RK_SAGITAL, motionMapIdx, yd_pvec, L_pvec, s0_pvec, sd_pvec, 2);
			}

			pVecSendCnt++;
		}
		else if (pVecSendCnt % 2 == 1) { // LH send
			yd_pvec = MotionMap_File.MS[motionMapIdx].MD[1].p_vector[pVectorIdx].yd;
			L_pvec = MotionMap_File.MS[motionMapIdx].MD[1].p_vector[pVectorIdx].L;
			s0_pvec = MotionMap_File.MS[motionMapIdx].MD[1].p_vector[pVectorIdx].s0;
			sd_pvec = MotionMap_File.MS[motionMapIdx].MD[1].p_vector[pVectorIdx].sd;


			if (yd_pvec == 0 && L_pvec == 0 && s0_pvec == 0 && sd_pvec == 0) {

			}
			else {
//				Send_Pvector_to_EXT_1NE(RK_SAGITAL, motionMapIdx, yd_pvec, L_pvec, s0_pvec, sd_pvec, 3);
			}

			pVecSendCnt++;
			pVectorIdx++;

			if (pVectorIdx == MAX_N_P_VECTORS) {
				pVectorIdx = 0;
				motionMapIdx++;
			}
		}


		if (motionMapIdx == MAX_N_MOTION_SET) {
			pVectorIdx = 0;
			pVecSendCnt = 0;
			motionMapIdx = 0;
		}
	}
	/*-------------------------- End of P_vector sending --------------------------*/

	/*-------------------------- F_vector SDO send --------------------------*/
	if (is_start == F_VECTOR_SEND_CNT + (fVecSendCnt*F_VECTOR_SEND_DURATION)) {

		if (fVecSendCnt % 2 == 0) {		//RH send
			modeID_fvec = MotionMap_File.MS[motionMapIdx].MD[0].f_vector[fVectorIdx].mode_idx;
			coe_fvec = MotionMap_File.MS[motionMapIdx].MD[0].f_vector[fVectorIdx].coefficient;
			gvID_fvec = MotionMap_File.MS[motionMapIdx].MD[0].f_vector[fVectorIdx].global_variable_index;
			delay_fvec = MotionMap_File.MS[motionMapIdx].MD[0].f_vector[fVectorIdx].delay;

			if (modeID_fvec == 0 && coe_fvec == 0 && gvID_fvec == 0 && delay_fvec == 0) {

			}
			else {
//				Send_Fvector_to_EXT(RK_SAGITAL, motionMapIdx, modeID_fvec, coe_fvec, gvID_fvec, delay_fvec, 2);
			}

			fVecSendCnt++;
		}
		else if (fVecSendCnt % 2 == 1) { // LH send
			modeID_fvec = MotionMap_File.MS[motionMapIdx].MD[1].f_vector[fVectorIdx].mode_idx;
			coe_fvec = MotionMap_File.MS[motionMapIdx].MD[1].f_vector[fVectorIdx].coefficient;
			gvID_fvec = MotionMap_File.MS[motionMapIdx].MD[1].f_vector[fVectorIdx].global_variable_index;
			delay_fvec = MotionMap_File.MS[motionMapIdx].MD[1].f_vector[fVectorIdx].delay;


			if (modeID_fvec == 0 && coe_fvec == 0 && gvID_fvec == 0 && delay_fvec == 0) {

			}
			else {
//				Send_Fvector_to_EXT(RK_SAGITAL, motionMapIdx, modeID_fvec, coe_fvec, gvID_fvec, delay_fvec, 3);
			}

			fVecSendCnt++;
			fVectorIdx++;

			if (fVectorIdx == MAX_N_F_VECTORS) {
				fVectorIdx = 0;
				motionMapIdx++;
			}
		}

		if (motionMapIdx == MAX_N_MOTION_SET) {
			fVectorIdx = 0;
			motionMapIdx = 0;
			fVecSendCnt = 0;

			uint8_t t_sysCtrlState = DOPC_GetTaskState(TASK_IDX_SYSTEM_CTRL);
			if (t_sysCtrlState == TASK_STATE_ENABLE) {
				StateTransition(&wholeBodyCtrlTask.stateMachine, TASK_STATE_ENABLE);
			}
		}
	}
	/*-------------------------- End of F_vector sending --------------------------*/

	is_start++;
}

static void StateEnable_Ent(void)
{
	is_start = 0;
	extension_start = 0;
	Init_FSM();
	InitSAMMotionData(&RH_Sagittal);
	InitSAMMotionData(&LH_Sagittal);
	InitSAMMotionData(&RK_Sagittal);
	InitSAMMotionData(&LK_Sagittal);

	wholeBodyCtrlLoopCnt = 0;
}

static void StateEnable_Run(void)
{
	/*RM*/
	if (md_error_flag == true) { //enable_ent시 초기화 됨 -> state 변경 x
		for (uint8_t i = 0; i < RM_MD_ERROR_ARRAY; i++) {
			FlagMDFault(i);
		}
		FaultTaskRun();

		memset(mdErrorBit, 0, sizeof(mdErrorBit));
		md_error_flag = false;
	}

	if (rm_fault_type == FaultType_Warning) {
		//제어 대기 상태
	}
	if(manu_mode==1 && prev_manu_mode == 0){
//		Send_I_Vector(2, 0, 250, 0, 0, 300);
//		Send_I_Vector(3, 0, 250, 0, 0, 300);

//		DOPI_SDOUnit_t sdoUnit;
//		DOPI_ClearSDO(&sdo_msg);

//		userCtrlObj[2].data.joint_limit_sw = 1;
//		sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[2].devObj, TASK_ID_LOWLEVEL, SDO_ID_LOWLEVEL_DISABLE_JOINT_LIMIT, SDO_REQU, 1);
//		DOPI_AppendSDO(&sdoUnit, &sdo_msg);
//
//		TxSDO(2);
//
//		DOPI_ClearSDO(&sdo_msg);
//		userCtrlObj[3].data.joint_limit_sw = 1;
//		sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[3].devObj, TASK_ID_LOWLEVEL, SDO_ID_LOWLEVEL_DISABLE_JOINT_LIMIT, SDO_REQU, 1);
//		DOPI_AppendSDO(&sdoUnit, &sdo_msg);
//
//		TxSDO(3);
	}

	if(standby_sw == 1)
	{
		StateTransition(&wholeBodyCtrlTask.stateMachine, TASK_STATE_STANDBY);
		standby_sw = 0;
	}

	DetectConsecutiveAckSiganl();

	/* Update Current Data */
	// UpdatePDOData();
	UpdatePDOData_1NE();	// 1NE_modified
	if (extensionBoardEnable == 1) {
		SettingSendDataFromCMtoEXT_1NE();	// 1NE_added
//		SendDataCMtoEXT_1NE(RK_SAGITAL, &kwObj);
	}

	if (isExtBoardConnected == 1) {
		if (extension_start == MSG_HDLR_ACTIVATE_CNT) {
			SetDevPDO_expVer(RK_SAGITAL);
		}

		if (extension_start == ALL_DEV_ROUTINE_ACTIVATE_CNT) {
			SetDevRoutine_expVer(RK_SAGITAL);
		}

		if (extension_start == ALL_DEV_TASK_STATE_CNT) {
			SetDevTaskState_expVer(RK_SAGITAL);
		}
		/*-------------------------- (P_vector SDO send) --------------------------*/
		if (extension_start == P_VECTOR_SEND_CNT_1NE + (pVecSendCnt*P_VECTOR_SEND_DURATION_1NE)) {

			if (pVecSendCnt % 2 == 0) {		//RH send
				yd_pvec = MotionMap_File.MS[motionMapIdx].MD[0].p_vector[pVectorIdx].yd;
				L_pvec = MotionMap_File.MS[motionMapIdx].MD[0].p_vector[pVectorIdx].L;
				s0_pvec = MotionMap_File.MS[motionMapIdx].MD[0].p_vector[pVectorIdx].s0;
				sd_pvec = MotionMap_File.MS[motionMapIdx].MD[0].p_vector[pVectorIdx].sd;


				if (yd_pvec == 0 && L_pvec == 0 && s0_pvec == 0 && sd_pvec == 0) {

				}
				else {
//					Send_Pvector_to_EXT_1NE(RK_SAGITAL, motionMapIdx, yd_pvec, L_pvec, s0_pvec, sd_pvec, 2);
				}

				pVecSendCnt++;
			}
			else if (pVecSendCnt % 2 == 1) { // LH send
				yd_pvec = MotionMap_File.MS[motionMapIdx].MD[1].p_vector[pVectorIdx].yd;
				L_pvec = MotionMap_File.MS[motionMapIdx].MD[1].p_vector[pVectorIdx].L;
				s0_pvec = MotionMap_File.MS[motionMapIdx].MD[1].p_vector[pVectorIdx].s0;
				sd_pvec = MotionMap_File.MS[motionMapIdx].MD[1].p_vector[pVectorIdx].sd;


				if (yd_pvec == 0 && L_pvec == 0 && s0_pvec == 0 && sd_pvec == 0) {

				}
				else {
//					Send_Pvector_to_EXT_1NE(RK_SAGITAL, motionMapIdx, yd_pvec, L_pvec, s0_pvec, sd_pvec, 3);
				}

				pVecSendCnt++;
				pVectorIdx++;

				if (pVectorIdx == MAX_N_P_VECTORS) {
					pVectorIdx = 0;
					motionMapIdx++;
				}
			}

			if (motionMapIdx == MAX_N_MOTION_SET) {
				pVectorIdx = 0;
				pVecSendCnt = 0;
				motionMapIdx = 0;
			}
		}
		/*-------------------------- End of P_vector sending --------------------------*/

		/*-------------------------- F_vector SDO send --------------------------*/
		if (extension_start == F_VECTOR_SEND_CNT + (fVecSendCnt*F_VECTOR_SEND_DURATION)) {

			if (fVecSendCnt % 2 == 0) {		//RH send
				modeID_fvec = MotionMap_File.MS[motionMapIdx].MD[0].f_vector[fVectorIdx].mode_idx;
				coe_fvec = MotionMap_File.MS[motionMapIdx].MD[0].f_vector[fVectorIdx].coefficient;
				gvID_fvec = MotionMap_File.MS[motionMapIdx].MD[0].f_vector[fVectorIdx].global_variable_index;
				delay_fvec = MotionMap_File.MS[motionMapIdx].MD[0].f_vector[fVectorIdx].delay;

				if (modeID_fvec == 0 && coe_fvec == 0 && gvID_fvec == 0 && delay_fvec == 0) {

				}
				else {
//					Send_Fvector_to_EXT(RK_SAGITAL, motionMapIdx, modeID_fvec, coe_fvec, gvID_fvec, delay_fvec, 2);
				}

				fVecSendCnt++;
			}
			else if (fVecSendCnt % 2 == 1) { // LH send
				modeID_fvec = MotionMap_File.MS[motionMapIdx].MD[1].f_vector[fVectorIdx].mode_idx;
				coe_fvec = MotionMap_File.MS[motionMapIdx].MD[1].f_vector[fVectorIdx].coefficient;
				gvID_fvec = MotionMap_File.MS[motionMapIdx].MD[1].f_vector[fVectorIdx].global_variable_index;
				delay_fvec = MotionMap_File.MS[motionMapIdx].MD[1].f_vector[fVectorIdx].delay;


				if (modeID_fvec == 0 && coe_fvec == 0 && gvID_fvec == 0 && delay_fvec == 0) {

				}
				else {
//					Send_Fvector_to_EXT(RK_SAGITAL, motionMapIdx, modeID_fvec, coe_fvec, gvID_fvec, delay_fvec, 3);
				}

				fVecSendCnt++;
				fVectorIdx++;

				if (fVectorIdx == MAX_N_F_VECTORS) {
					fVectorIdx = 0;
					motionMapIdx++;
				}
			}

			if (motionMapIdx == MAX_N_MOTION_SET) {
//				fVectorIdx = 0;
//				motionMapIdx = 0;
//				fVecSendCnt = 0;
//				isExtBoardConnected = 0;
//				extensionBoardEnable = 1;
//
//				DOPI_SDOUnit_t sdo_unit;
//				DOPI_ClearSDO(&sdo_msg);
//
//				userCtrlObj[4].data.FSM_curr = FSMMngrObj.state_curr;
//				sdo_unit = DOPI_CreateSDOUnit(&userCtrlObj[4].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_FSM_CURR, SDO_REQU, 1);
//				DOPI_AppendSDO(&sdo_unit, &sdo_msg);
//
//				TxSDO(4);
			}
		}
		/*-------------------------- End of F_vector sending --------------------------*/
		extension_start++;
	}
	
	UpdateMotionData();
	if (RS_File.vec[RH_SAGITAL].usage == 1 && RS_File.vec[LH_SAGITAL].usage == 1) {		// 1NE_modified
		UpdateMotionAnalysis_H10();
	}
	// if (RS_File.vec[RH_SAGITAL].usage == 1 && RS_File.vec[LH_SAGITAL].usage == 1 && RS_File.vec[RK_SAGITAL].usage == 0 && RS_File.vec[LK_SAGITAL].usage == 0) {
	// 	UpdateMotionAnalysis_H10();
	// }
	// if (RS_File.vec[RH_SAGITAL].usage == 1 && RS_File.vec[LH_SAGITAL].usage == 1 && RS_File.vec[RK_SAGITAL].usage == 1 && RS_File.vec[LK_SAGITAL].usage == 1) {
	// 	UpdateMotionAnalysis_K10();
	// }

	// GaitAnalysis();
	// GaitAnalysis_Improved();

	/* For Neutral Posture */
//	CheckNeutralPostureCMD();
	/* Check Can Operate */
//	CheckCanOperate();
	/* Check I2C Error(IMU TVCF) */
	if (FSMMngrObj.state_curr == 1) { // in Standby State
//		CheckSAMIMU(&RH_Sagittal, &LH_Sagittal);
	}

	/* FSM */
//	Run_FSM();

	// 모드 변경 감지
    if (RK_Sagittal.extension_control_mode != lastMode)
    {
        isChangedMode = true; // 모드 변경 시 초기화 블록 실행 준비
        lastMode = RK_Sagittal.extension_control_mode; // 현재 모드 저장
    }
	if (RK_Sagittal.extension_control_mode == DEFAULT_CONTRL_MODE) {
		if (isChangedMode) {
//			Send_AUX_Torque(RH_SAGITAL, 0);
//			Send_AUX_Torque(LH_SAGITAL, 0);
			H10_lastStateCurr = 0;
			isChangedMode = false;
		} else {
//			CheckStateNSetCompGain();
		}
	} else {
		if ((FSMMngrObj.state_curr >= 3 && FSMMngrObj.state_curr <= 17) || (FSMMngrObj.state_curr >= 33 && FSMMngrObj.state_curr <= 45) ||
			(FSMMngrObj.state_curr >= 66 && FSMMngrObj.state_curr <= 75)) {
			if (isChangedMode) {
//				Send_Comp_parameter(RH_SAGITAL, 0, 0, 1, 0);
//				Send_Comp_parameter(LH_SAGITAL, 0, 0, 1, 0);
				isChangedMode = false;
			} else {
//				Send_AUX_Torque(RH_SAGITAL, RK_Sagittal.control_input_RH);
//				Send_AUX_Torque(LH_SAGITAL, RK_Sagittal.control_input_LH);
			}

		}
	}

	// 보조력 변경 감지
	if (assistForcePctg != lastAssitLevel)
    {
		isChangedAssistLevel = true; // 보조력 변경 시 초기화 블록 실행 준비
		lastAssitLevel = assistForcePctg; // 현재 모드 저장
	}

	if (isChangedAssistLevel)
	{
//		DOPI_SDOUnit_t sdo_unit;
//		DOPI_ClearSDO(&sdo_msg);
//
//		userCtrlObj[4].data.assist_level = kwObj.assist_level;
//		sdo_unit = DOPI_CreateSDOUnit(&userCtrlObj[4].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_GET_ASSIST_LEVEL, SDO_REQU, 1);
//		DOPI_AppendSDO(&sdo_unit, &sdo_msg);

//		TxSDO(4);

        isChangedAssistLevel = false; // 보조력 변경 시 초기화 블록 실행 준비
	}

	/* MD 관절제한 루틴 On/Off */
	CheckMDJointLimitRoutine();
	/* 관절제한모드에서 관절(엔코더) 각(속)도 최대최소 업데이트 */
//	SetMaxMinJointAngleVelocity();

//	CheckVoiceON();

	if (STSMode == 1) {
		BFlag[70] = 1;
		STSMode = 0;
		AssistMode = STS_MODE;
	}

	/* Data Storage */
	SaveDataMassStorageToHex();
	/* Session Time Count */
	CalculateDuration(&trainingInfo[current_session]);

	if (AssistMode == STS_MODE){
		STSAnalysis();
	}
	if(FSMMngrObj.state_curr != prev_FSM_state){

//		DOPI_SDOUnit_t sdo_unit;
//		DOPI_ClearSDO(&sdo_msg);
//		userCtrlObj[2].data.FSM_curr = FSMMngrObj.state_curr;
//		sdo_unit = DOPI_CreateSDOUnit(&userCtrlObj[2].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_FSM_CURR, SDO_REQU, 1);
//		DOPI_AppendSDO(&sdo_unit, &sdo_msg);
//
//		TxSDO(2);
//
//		DOPI_ClearSDO(&sdo_msg);
//		userCtrlObj[3].data.FSM_curr = FSMMngrObj.state_curr;
//		sdo_unit = DOPI_CreateSDOUnit(&userCtrlObj[3].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_FSM_CURR, SDO_REQU, 1);
//		DOPI_AppendSDO(&sdo_unit, &sdo_msg);
//
//		TxSDO(3);
//
//		if (extensionBoardEnable == 1) {
//			DOPI_ClearSDO(&sdo_msg);
//			userCtrlObj[4].data.FSM_curr = FSMMngrObj.state_curr;
//			sdo_unit = DOPI_CreateSDOUnit(&userCtrlObj[4].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_FSM_CURR, SDO_REQU, 1);
//			DOPI_AppendSDO(&sdo_unit, &sdo_msg);
//
//			TxSDO(4);
//		}
	}

	if (wholeBodyCtrlLoopCnt % 2 == 0) {
		Send_pMMG1(RH_SAGITAL);
		Send_pMMG2(RH_SAGITAL);
	}
	else if (wholeBodyCtrlLoopCnt % 2 == 1) {
		Send_pMMG3(LH_SAGITAL);
		Send_pMMG4(LH_SAGITAL);

	}

	wholeBodyCtrlLoopCnt++;
	prev_manu_mode = manu_mode;
	prev_FSM_state = FSMMngrObj.state_curr;
}

static void StateEnable_Ext(void)
{
	wholeBodyCtrlLoopCnt = 0;
	AllDevOffStates();
}

static void StateError_Run(void)
{

}

/* ----------------------- FUNCTION ----------------------- */
static void CalculateDuration(AS_TrainingInfo_t* currentSession)
{
//	static uint16_t countFor1sec = 0; // 1초 카운트를 위한 변수
//	static uint16_t countFor1sec_standbyState = 0; // 대기모드 1초 카운트를 위한 변수
 
//	countFor1sec++; // 1밀리초마다 증가
//	if (countFor1sec >= 1000) { // 1000밀리초가 되면 1초
//		countFor1sec = 0;       // countFor1sec 초기화
//		if (ble_init_status == true && IOIF_BLE_IsConnected() == true) {
//			SUIT_totalDuration++; // 앱 연결 시 총 사용시간 카운트
//			if (FSMMngrObj.state_curr == 0 || FSMMngrObj.state_curr == 1) {
//				countFor1sec_standbyState++;
//			}
//			else
//			{
//				SUIT_Duration = SUIT_totalDuration - countFor1sec_standbyState;
//			}
//		}
//	}

	if (currentSession->isSessionActive == true
			&& !((FSMMngrObj.state_curr >= 0 && FSMMngrObj.state_curr <= 2)
					|| (FSMMngrObj.state_curr >= 46 && FSMMngrObj.state_curr <= 51))) {
		isOperationDuring = true;
	} else {
		isOperationDuring = false;
	}

	/* 신규 계산 방식으로 변경 */
	countFor1sec++;
	if (countFor1sec >= 1000) { // 1000밀리초가 되면 1초
		countFor1sec = 0;       // countFor1sec 초기화

		/* 현재 세션 진행 중인 상태일 때만 duration 증가 */

		if(currentSession->isSessionActive == true)
		{
			/* 1. Session Duration Calculation */
			// 조건문 : 현재 세션이 진행 중이라면,
			// 세션 사용 시간 카운트 증가
			currentSession->session_duration++;

			/* 2. Mode Duration Calculation */
			// 조건문 : 현재 지금 모드가 해당 모드일 때만 카운트 증가
			if (BLECtrlObj.data.AssistMode < ASSIST_MODE_MAX_NUM)
			{
				currentSession->mode_duration[BLECtrlObj.data.AssistMode]++;
			}

			/* 3. Operation Duration Calculation */
			// 조건문 : 현재 지금 로봇이 대기 중인 상태라면, standby count 증가
			if ((FSMMngrObj.state_curr >= 0 && FSMMngrObj.state_curr <= 2)
					|| (FSMMngrObj.state_curr >= 46 && FSMMngrObj.state_curr <= 51)) {
				currentSession->countFor1sec_standbyState++;
			}
			else	// 로봇 운용시간은 총 동작 시간에서 대기 시간을 빼는 것으로 계산
			{
				currentSession->operation_duration = currentSession->mode_duration[BLECtrlObj.data.AssistMode] - currentSession->countFor1sec_standbyState;
			}
		}
		else		// session 진행 중인 상태가 아닐 경우,
		{
			currentSession->countFor1sec_standbyState = 0;			// 대기시간 count 초기화
			/* 모든 훈련 파라메터 초기화 */
			memset(&currentSession[current_session], 0, sizeof(currentSession[current_session]));
		}
	}
}

static void CheckStateNSetCompGain(void)
{
	switch (BLECtrlObj.data.AssistMode) {
		case SMART_ASSIST_MODE : // 태블릿 앱 Nm 적용 필요
			// if (RS_File.vec[RH_SAGITAL].usage == 1 && RS_File.vec[LH_SAGITAL].usage == 1 && RS_File.vec[RK_SAGITAL].usage == 0 && RS_File.vec[LK_SAGITAL].usage == 0) {
			if (RS_File.vec[RH_SAGITAL].usage == 1 && RS_File.vec[LH_SAGITAL].usage == 1) {
				if ((FSMMngrObj.state_curr <= 2 || FSMMngrObj.state_curr == 7
						|| (FSMMngrObj.state_curr >= 18 && FSMMngrObj.state_curr <= 32)
						|| (FSMMngrObj.state_curr >= 46 && FSMMngrObj.state_curr <= 47)) // 대기모드 or 안전대책 오디오출력 스테이트
					&& H10_lastStateCurr != 1) // 초기,대기,에러,오디오출력 스테이트 -> 보상 게인 리셋
				{
					Send_Comp_parameter(RH_SAGITAL, 0, 0, 1, 0); // change code for add data of saturation and mode
					Send_Comp_parameter(LH_SAGITAL, 0, 0, 1, 0);
					H10_lastStateCurr = 1;
					assistmode = SMART_ASSIST_MODE;
				} else if ((FSMMngrObj.state_curr == 5 || FSMMngrObj.state_curr == 6) &&  // 5,6 중력 보상 제외
						H10_lastStateCurr != 2)
				{
					Send_Comp_parameter(RH_SAGITAL, -RightHipSmartAssistGravityCompensation, RightHipSmartAssistVelocityCompensation, 1, 1);
					Send_Comp_parameter(LH_SAGITAL, -LeftHipSmartAssistGravityCompensation, LeftHipSmartAssistVelocityCompensation, 1, 1);
					H10_lastStateCurr = 2;
				} else if (((FSMMngrObj.state_curr >= 3 && FSMMngrObj.state_curr < 5) ||
						(FSMMngrObj.state_curr > 7 && FSMMngrObj.state_curr <= 17) ||
						(FSMMngrObj.state_curr >= 33 && FSMMngrObj.state_curr <= 45) ||
						FSMMngrObj.state_curr == 48) // 보행보조 오디오출력 스테이트
						&& H10_lastStateCurr != 3) {
					Send_Comp_parameter(RH_SAGITAL, RightHipSmartAssistGravityCompensation, RightHipSmartAssistVelocityCompensation, 1, 1);
					Send_Comp_parameter(LH_SAGITAL, LeftHipSmartAssistGravityCompensation, LeftHipSmartAssistVelocityCompensation, 1 , 1);
					H10_lastStateCurr = 3;
				}
			}
			break;

		case AQUA_MODE :
			// if (RS_File.vec[RH_SAGITAL].usage == 1 && RS_File.vec[LH_SAGITAL].usage == 1 && RS_File.vec[RK_SAGITAL].usage == 0 && RS_File.vec[LK_SAGITAL].usage == 0) {
			if (RS_File.vec[RH_SAGITAL].usage == 1 && RS_File.vec[LH_SAGITAL].usage == 1) {
				if ((FSMMngrObj.state_curr <= 2 ||
						(FSMMngrObj.state_curr >= 18 && FSMMngrObj.state_curr <= 32) ||
						(FSMMngrObj.state_curr >= 46 && FSMMngrObj.state_curr <= 47)) // 대기모드 or 안전대책 오디오출력 스테이트
					&& H10_lastStateCurr != 1) // 초기,대기,에러,오디오출력 스테이트 -> 보상 게인 리셋
				{
					Send_Comp_parameter(RH_SAGITAL, 0, 0, 1, 0);
					Send_Comp_parameter(LH_SAGITAL, 0, 0, 1, 0);
					H10_lastStateCurr = 1;
				} else if (((FSMMngrObj.state_curr >= 3 && FSMMngrObj.state_curr <= 17) ||
						(FSMMngrObj.state_curr >= 33 && FSMMngrObj.state_curr <= 45) ||
						FSMMngrObj.state_curr == 49) // 저항훈련 오디오출력 스테이트
						&& (H10_lastStateCurr != 2 || pre_assistStage != assistStage))
				{
					Send_Comp_parameter(RH_SAGITAL, assistStage * 0.1 * RightHipAquaGravityCompensation, assistStage * 0.1 * RightHipAquaVelocityCompensation, 5, 2);
					Send_Comp_parameter(LH_SAGITAL, assistStage * 0.1 * LeftHipAquaGravityCompensation, assistStage * 0.1 * LeftHipAquaVelocityCompensation, 5, 2);
					H10_lastStateCurr = 2;
					pre_assistStage = assistStage;
				}
			}
			break;

		case UNIVERSE_MODE :
			// if (RS_File.vec[RH_SAGITAL].usage == 1 && RS_File.vec[LH_SAGITAL].usage == 1 && RS_File.vec[RK_SAGITAL].usage == 0 && RS_File.vec[LK_SAGITAL].usage == 0) {
			if (RS_File.vec[RH_SAGITAL].usage == 1 && RS_File.vec[LH_SAGITAL].usage == 1) {
				if ((FSMMngrObj.state_curr <= 2 ||
						(FSMMngrObj.state_curr >= 18 && FSMMngrObj.state_curr <= 32) ||
						(FSMMngrObj.state_curr >= 46 && FSMMngrObj.state_curr <= 47)) // 대기모드 or 안전대책 오디오출력 스테이트
					&& H10_lastStateCurr != 1) // 초기,대기,에러,오디오출력 스테이트 -> 보상 게인 리셋
				{
					Send_Comp_parameter(RH_SAGITAL, 0, 0, 1, 0);
					Send_Comp_parameter(LH_SAGITAL, 0, 0, 1, 0);
					H10_lastStateCurr = 1;
					pre_assistStage = assistStage;
				} else if (((FSMMngrObj.state_curr >= 3 && FSMMngrObj.state_curr <= 17) ||
						(FSMMngrObj.state_curr >= 33 && FSMMngrObj.state_curr <= 45) ||
						FSMMngrObj.state_curr == 50) // 부하조절 오디오출력 스테이트
						&& (H10_lastStateCurr != 2 || pre_assistStage != assistStage))
				{
					Send_Comp_parameter(RH_SAGITAL, assistStage * 0.1 * RightHipUnivGravityCompensation, assistStage * 0.1 * RightHipUnivVelocityCompensation, 1, 3);
					Send_Comp_parameter(LH_SAGITAL, assistStage * 0.1 * LeftHipUnivGravityCompensation, assistStage * 0.1 * LeftHipUnivVelocityCompensation, 1, 3);
					H10_lastStateCurr = 2;
					pre_assistStage = assistStage;
				}
			}
			break;

		case JOINT_LIMIT_MODE :
			// if (RS_File.vec[RH_SAGITAL].usage == 1 && RS_File.vec[LH_SAGITAL].usage == 1 && RS_File.vec[RK_SAGITAL].usage == 0 && RS_File.vec[LK_SAGITAL].usage == 0) {
			if (RS_File.vec[RH_SAGITAL].usage == 1 && RS_File.vec[LH_SAGITAL].usage == 1) {
				if ((FSMMngrObj.state_curr <= 2 ||
						(FSMMngrObj.state_curr >= 18 && FSMMngrObj.state_curr <= 32) ||
						(FSMMngrObj.state_curr >= 46 && FSMMngrObj.state_curr <= 47)) // 대기모드 or 안전대책 오디오출력 스테이트
					&& H10_lastStateCurr != 1) // 초기,대기,에러,오디오출력 스테이트 -> 보상 게인 리셋
				{
					Send_Comp_parameter(RH_SAGITAL, 0, 0, 1, 0);
					Send_Comp_parameter(LH_SAGITAL, 0, 0, 1, 0);
					H10_lastStateCurr = 1;
				} else if (((FSMMngrObj.state_curr >= 3 && FSMMngrObj.state_curr <= 17) ||
						(FSMMngrObj.state_curr >= 33 && FSMMngrObj.state_curr <= 45) ||
						FSMMngrObj.state_curr == 51) // 관절운동제한 오디오출력 스테이트
						&& H10_lastStateCurr != 2)
				{
					Send_Comp_parameter(RH_SAGITAL, 0, 0, 1, 0);
					Send_Comp_parameter(LH_SAGITAL, 0, 0, 1, 0);
					H10_lastStateCurr = 2;

					Send_Limit_parameter(RH_SAGITAL, RightHipFlexionLimit, RightHipExtensionLimit, RightHipVelocityLimit, 4);
					Send_Limit_parameter(LH_SAGITAL, LeftHipFlexionLimit, LeftHipExtensionLimit, LeftHipVelocityLimit, 4);
				}
			}
			break;

		default :
			if (H10_lastStateCurr != 4)
			{
				Send_Comp_parameter(RH_SAGITAL, 0, 0, 1, 0);
				Send_Comp_parameter(LH_SAGITAL, 0, 0, 1, 0);
				H10_lastStateCurr = 4;
			}
	}
}

static void CheckMDJointLimitRoutine(void)
{
	static uint8_t checkjointlimit = 0;

	if (((FSMMngrObj.state_curr >= 3 && FSMMngrObj.state_curr <= 17) ||
			(FSMMngrObj.state_curr >= 33 && FSMMngrObj.state_curr <= 45) ||
			FSMMngrObj.state_curr == 51)
		&& BLECtrlObj.data.AssistMode == JOINT_LIMIT_MODE &&
		checkjointlimit != 1)
	{
		AllDevSetJointLimitRoutine();
		checkjointlimit = 1;
	}
	else if (BLECtrlObj.data.AssistMode != JOINT_LIMIT_MODE && checkjointlimit != 2)
	{
		AllDevClearJointLimitRoutine();
		checkjointlimit = 2;
	}
	else if (((FSMMngrObj.state_curr >= 0 && FSMMngrObj.state_curr <= 2) ||
			(FSMMngrObj.state_curr >= 18 && FSMMngrObj.state_curr <= 32) ||
			(FSMMngrObj.state_curr >= 46 && FSMMngrObj.state_curr <= 47))
			&& checkjointlimit != 2)
	{
		AllDevClearJointLimitRoutine();
		checkjointlimit = 2;
	}
}


static void SetMaxMinJointAngleVelocity(void)
{
	static bool setOneTime = false;

	if (trainingInfo[current_session].isSessionActive == true
			&& !(FSMMngrObj.state_curr >= 0 && FSMMngrObj.state_curr <= 2)
			&& BLECtrlObj.data.AssistMode == JOINT_LIMIT_MODE)
	{
		if (!setOneTime) {
			LeftHipMaxAngle = LH_PositionAct;
			LeftHipMinAngle = LH_PositionAct;
			LeftHipMaxVelocity = LH_EncoderVelocity;
			LeftHipMinVelocity = LH_EncoderVelocity;
			RightHipMaxAngle = RH_PositionAct;
			RightHipMinAngle = RH_PositionAct;
			RightHipMaxVelocity = RH_EncoderVelocity;
			RightHipMinVelocity = RH_EncoderVelocity;
			setOneTime = true;
		} else {
			LeftHipMaxAngle = fmax(LeftHipMaxAngle, LH_PositionAct);
			LeftHipMinAngle = fmin(LeftHipMinAngle, LH_PositionAct);
			LeftHipMaxVelocity = fmax(LeftHipMaxVelocity, LH_EncoderVelocity);
			LeftHipMinVelocity = fmin(LeftHipMinVelocity, LH_EncoderVelocity);
			RightHipMaxAngle = fmax(RightHipMaxAngle, RH_PositionAct);
			RightHipMinAngle = fmin(RightHipMinAngle, RH_PositionAct);
			RightHipMaxVelocity = fmax(RightHipMaxVelocity, RH_EncoderVelocity);
			RightHipMinVelocity = fmin(RightHipMinVelocity, RH_EncoderVelocity);
		}
	} else if (setOneTime) {
		setOneTime = false;
	}
}

static void CheckSAMIMU(SAM_Motion_Struct* RH_MotionData, SAM_Motion_Struct* LH_MotionData)
{
	// 상태 유지 변수들
	static int count = 0;
	static float RH_initialThighSagittalAngle, RH_initialGyroZGlobal;
	static float LH_initialThighSagittalAngle, LH_initialGyroZGlobal;
	static bool RH_angleChanged = false;
	static bool LH_angleChanged = false;
	static bool RH_gyroZChanged = false;
	static bool LH_gyroZChanged = false;

	if (count == 0) {
		// 초기값 설정
		RH_initialThighSagittalAngle = RH_MotionData->ThighSagittalAngle;
		RH_initialGyroZGlobal = RH_MotionData->gyroZGlobal;
		LH_initialThighSagittalAngle = LH_MotionData->ThighSagittalAngle;
		LH_initialGyroZGlobal = LH_MotionData->gyroZGlobal;

		RH_angleChanged = false;
		LH_angleChanged = false;
		RH_gyroZChanged = false;
		LH_gyroZChanged = false;
	}

	// 각도 변화 확인
	if (fabsf(RH_MotionData->ThighSagittalAngle - RH_initialThighSagittalAngle) > CHECK_IMU_THRESHOLD) {
		RH_angleChanged = true;
	}

	if (fabsf(LH_MotionData->ThighSagittalAngle - LH_initialThighSagittalAngle) > CHECK_IMU_THRESHOLD) {
		LH_angleChanged = true;
	}

	// 자이로 Z 변화 확인
	if (RH_MotionData->gyroZGlobal != RH_initialGyroZGlobal) {
		RH_gyroZChanged = true;
	}

	if (LH_MotionData->gyroZGlobal != LH_initialGyroZGlobal) {
		LH_gyroZChanged = true;
	}

	count++;
	if (count >= CHECK_IMU_DURATION_MS) {
		// 3초 후 최종 결과 확인
		if (RH_angleChanged && !RH_gyroZChanged && LH_angleChanged && !LH_gyroZChanged) {
			BFlag[29] = 1; // 양쪽 다 문제가 있는 경우
		} else if (RH_angleChanged && !RH_gyroZChanged) {
			BFlag[28] = 1; // 오른쪽만 문제가 있는 경우
		} else if (LH_angleChanged && !LH_gyroZChanged) {
			BFlag[27] = 1; // 왼쪽만 문제가 있는 경우
		}
		count = 0; // 3초 후 초기화
	}
}

static void CheckCanOperate(void)
{
	static uint32_t power_cnt = 0;

	if (FSMMngrObj.state_curr >= 0 && FSMMngrObj.state_curr <= 17) { // 보행 가능 상태
		canOperate = 1; // 정상
	}
	if((MD_state != SAVE_PROPERTIES && MD_state != SAVE_PROPERTIES_NeutralPosture) && power_cnt > 500){
		if (FSMMngrObj.state_curr == 32) {
			IOIF_SYS_PwrOff(); //power off
		}
	}

	power_cnt++;
}

static void InitSAMMotionData(SAM_Motion_Struct* SAM_MotionData)
{
	for (int DevIdx = RH_SAGITAL; DevIdx < SUIT_MODULE_NUM; ++DevIdx) {
		uint8_t tUsage = RS_File.vec[DevIdx].usage;

		if (tUsage == 1) {
			memset(SAM_MotionData, 0, sizeof(SAM_Motion_Struct));
		}
	}
}

static void UpdatePDOData(void)
{
	for (int DevIdx = RH_SAGITAL; DevIdx < SUIT_MODULE_NUM; ++DevIdx) {
		uint8_t tUsage = RS_File.vec[DevIdx].usage;

		if (tUsage == 1) {
			switch (DevIdx) {
			case RH_SAGITAL:
				DecodingPDOData(&RH_Sagittal, DevIdx);
				break;
			case LH_SAGITAL:
				DecodingPDOData(&LH_Sagittal, DevIdx);
				break;
			case RK_SAGITAL:
				DecodingPDOData(&RK_Sagittal, DevIdx);
				break;
			case LK_SAGITAL:
				DecodingPDOData(&LK_Sagittal, DevIdx);
				break;
			default:
				break;
			}
		}
	}
}

/*------------------------------------------------------- Added by 1NE (Extension Board) ------------------------------------------------------*/
static void UpdatePDOData_1NE(void)
{
	for (int DevIdx = RH_SAGITAL; DevIdx < SUIT_MODULE_NUM; ++DevIdx) {
		uint8_t tUsage = RS_File.vec[DevIdx].usage;

		if (tUsage == 1) {
			switch (DevIdx) {
			case RH_SAGITAL:
				DecodingPDOData(&RH_Sagittal, DevIdx);
				break;
			case LH_SAGITAL:
				DecodingPDOData(&LH_Sagittal, DevIdx);
				break;
			case RK_SAGITAL:
//				DecodingPDOData(&RK_Sagittal, DevIdx);
				DecodingPDOData_expVer(&RK_Sagittal, DevIdx);		// 1NE_modified
				break;
			case LK_SAGITAL:
				DecodingPDOData(&LK_Sagittal, DevIdx);
				break;
			default:
				break;
			}
		}
	}
}
/*---------------------------------------------------------------------------------------------------------------------------------------------*/

static void CheckVoiceON(void)
{
	if (SuitAudioState.audio_Isplay != true && FSMMngrObj.state_curr == 2 && SuitAudioState.audio_id == AUDIO_ID_2 && audio_end == true) {
		BFlag[19] = 1;
	} else if (SuitAudioState.audio_Isplay != true && FSMMngrObj.state_curr == 27 && SuitAudioState.audio_id == AUDIO_ID_12 && audio_end == true) {
		BFlag[19] = 1;
	}
}

static void UpdateMotionAnalysis_H10(void)
{
	memset(&MotionFlags, 0, sizeof(MotionAnalysisConditions));

	/* Left Hip */
	/* 각 도 */
	if (L_ThighSagittalAngle >= 40.0f) { // 왼쪽 허벅지 각도가 매우 크면 (40도 이상)
		MotionFlags.ifLHHyperFlexion2 = true;
	}

	if (L_ThighSagittalAngle >= 28.0f && L_ThighSagittalAngle < 40.0f) { // 왼쪽 허벅지 각도가 28~40도 사이라면
		MotionFlags.ifLHHyperFlexion = true;
	}

	if (L_ThighSagittalAngle >= 15.0f && L_ThighSagittalAngle < 28.0f) { // 왼쪽 허벅지 각도가 15~28도 사이라면
		MotionFlags.ifLHFlexion = true;
	}

	if (L_ThighSagittalAngle >= -7.0f && L_ThighSagittalAngle < 15.0f) { // 왼쪽 허벅지 각도가 -7~15도사이라면
		MotionFlags.ifLHNeutral = true;
	}

	if (L_ThighSagittalAngle >= -7.0f && L_ThighSagittalAngle < 5.0f) { // 왼쪽 허벅지 각도가 -7~5도사이라면
		MotionFlags.ifLHNeutral2 = true;
	}

	if (L_ThighSagittalAngle < -7.0f) { // 왼쪽 허벅지 각도가 -7도 보다 작으면
		MotionFlags.ifLHExtension = true;
	}

	/* 각 속 도 */
	// ThighSagittalVelocity --> incVelDiff (엔코더 산술미분 각속도)
	if (LH_EncoderVelocity > 50.0f) { // 왼쪽 고관절 각속도가 50 이상이면
		MotionFlags.ifLHFlexionIsFast = true;
	}

	if (LH_EncoderVelocity > 30.0f) { // 왼쪽 고관절 각속도가 30 이상이면
		MotionFlags.ifLHFlexionIsOn = true;
	}

	if (LH_EncoderVelocity > 8.0f) { // 왼쪽 고관절 각속도가 8 이상이면
		MotionFlags.ifLHFlexionIsOn2 = true;
	}

	if (fabs(LH_EncoderVelocity) < 30.0f) { // 왼쪽 고관절 엔코더 각속도 크기가 30 이하이면
		MotionFlags.ifLHIsStationary = true;
	}

	if (LH_EncoderVelocity < -5.0f) { // 왼쪽 고관절 각속도가 -5 이하이면
		MotionFlags.ifLHExtensionIsOn = true;
	}

	if (LH_EncoderVelocity < -5.0f && LH_EncoderVelocity >= -30.0f) { // 왼쪽 고관절 각속도가 -30 이상 -5 이하이면
		MotionFlags.ifLHExtensionIsSlow = true;
	}

	if (LH_EncoderVelocity < -30.0f) { // 왼쪽 고관절 각속도가 -30 이하이면
		MotionFlags.ifLHExtensionIsFast = true;
	}

	/* Right Hip */
	/* 각 도 */
	if (R_ThighSagittalAngle >= 40.0f) { // 오른쪽 허벅지 각도가 매우 크면 (40도 이상)
		MotionFlags.ifRHHyperFlexion2 = true;
	}

	if (R_ThighSagittalAngle >= 28.0f && R_ThighSagittalAngle < 40.0f) { // 오른쪽 허벅지 각도가 15~40도 사이라면
		MotionFlags.ifRHHyperFlexion = true;
	}

	if (R_ThighSagittalAngle >= 15.0f && R_ThighSagittalAngle < 28.0f) { // 오른쪽 허벅지 각도가 15~28도 사이라면
		MotionFlags.ifRHFlexion = true;
	}

	if (R_ThighSagittalAngle >= -7.0f && R_ThighSagittalAngle < 15.0f) { // 오른쪽 허벅지 각도가 -7~15도사이라면
		MotionFlags.ifRHNeutral = true;
	}

	if (R_ThighSagittalAngle >= -7.0f && R_ThighSagittalAngle < 5.0f) { // 오른쪽 허벅지 각도가 -7~5도사이라면
		MotionFlags.ifRHNeutral2 = true;
	}

	if (R_ThighSagittalAngle < -7.0f) { // 오른쪽 허벅지 각도가 -7도보다 작으면
		MotionFlags.ifRHExtension = true;
	}

	/* 각 속 도 */
	if (fabs(RH_EncoderVelocity) < 30.0f) { // 오른쪽 고관절 엔코더 각속도가 30 이하이면
		MotionFlags.ifRHIsStationary = true;
	}

	if (RH_EncoderVelocity > 30.0f) { // 오른쪽 고관절 각속도가 30 이상이면
		MotionFlags.ifRHFlexionIsOn = true;
	}

	if (RH_EncoderVelocity > 8.0f) { // 오른쪽 고관절 각속도가 30 이상이면
		MotionFlags.ifRHFlexionIsOn2 = true;
	}

	if (RH_EncoderVelocity > 50.0f) { // 오른쪽 고관절 각속도가 50 이상이면
		MotionFlags.ifRHFlexionIsFast = true;
	}

	if (RH_EncoderVelocity < -5.0f) { // 오른쪽 고관절 각속도가 -5 이하이면
		MotionFlags.ifRHExtensionIsOn = true;
	}

	if (RH_EncoderVelocity < -5.0f && RH_EncoderVelocity >= -30.0f) { // 오른쪽 고관절 각속도가 -30 이상 -5 이하이면
		MotionFlags.ifRHExtensionIsSlow = true;
	}

	if (RH_EncoderVelocity < -30.0f) { // 오른쪽 고관절 각속도가 -30 이하이면
		MotionFlags.ifRHExtensionIsFast = true;
	}

	/* Right&Left Hip */
	/* 각 도 차 */
	if (fabs(L_ThighSagittalAngle - R_ThighSagittalAngle) <= 5) { // 좌우 허벅지 각도차이 크기가 5 이하라면
		MotionFlags.ifAbsHipAngleGapIsXS = true;
	}

	if ((fabs(L_ThighSagittalAngle - R_ThighSagittalAngle) > 5) && (fabs(L_ThighSagittalAngle - R_ThighSagittalAngle) <= 15)) { // 좌우 허벅지 각도차이 크기가 5~15 라면
		MotionFlags.ifAbsHipAngleGapIsS = true;
	}

	if (L_ThighSagittalAngle - R_ThighSagittalAngle > 50) { // 왼쪽 허벅지 각도가 오른쪽 허벅지 각도보다 50도 이상 크면
		MotionFlags.ifLeftHipAngleGapIsXXXL = true;
	}

	if ((L_ThighSagittalAngle - R_ThighSagittalAngle > 35) && (L_ThighSagittalAngle - R_ThighSagittalAngle <= 50)) { // 왼쪽 허벅지 각도가 오른쪽 허벅지 각도보다 35~50도 크면
		MotionFlags.ifLeftHipAngleGapIsXXL = true;
	}

	if ((L_ThighSagittalAngle - R_ThighSagittalAngle > 20) && (L_ThighSagittalAngle - R_ThighSagittalAngle <= 35)) { // 왼쪽 허벅지 각도가 오른쪽 허벅지 각도보다 20~35도 크면
		MotionFlags.ifLeftHipAngleGapIsXL = true;
	}

	if ((L_ThighSagittalAngle - R_ThighSagittalAngle > 15) && (L_ThighSagittalAngle - R_ThighSagittalAngle <= 20)) { // 왼쪽 허벅지 각도가 오른쪽 허벅지 각도보다 15~20도 크면
		MotionFlags.ifLeftHipAngleGapIsL = true;
	}

	if ((L_ThighSagittalAngle - R_ThighSagittalAngle > 5) && (L_ThighSagittalAngle - R_ThighSagittalAngle <= 15)) { // 왼쪽 허벅지 각도가 오른쪽 허벅지 각도보다 5~15도 크면
		MotionFlags.ifLeftHipAngleGapIsS = true;
	}

	if (L_ThighSagittalAngle - R_ThighSagittalAngle > 0) { // 왼쪽 허벅지 각도가 오른쪽 허벅지 각도보다 0도 이상 크면
		MotionFlags.ifLeftHipAngleGapIsOn = true;
	}

	if (R_ThighSagittalAngle - L_ThighSagittalAngle > 50) { // 오른쪽 허벅지 각도가 왼쪽 허벅지 각도보다 50도 이상 크면
		MotionFlags.ifRightHipAngleGapIsXXXL = true;
	}

	if ((R_ThighSagittalAngle - L_ThighSagittalAngle > 35) && (R_ThighSagittalAngle - L_ThighSagittalAngle <= 50)) { // 오른쪽 허벅지 각도가 왼쪽 허벅지 각도보다 35~50도 크면
		MotionFlags.ifRightHipAngleGapIsXXL = true;
	}

	if ((R_ThighSagittalAngle - L_ThighSagittalAngle > 20) && (R_ThighSagittalAngle - L_ThighSagittalAngle <= 35)) { // 오른쪽 허벅지 각도가 왼쪽 허벅지 각도보다 20~35도 크면
		MotionFlags.ifRightHipAngleGapIsXL = true;
	}

	if ((R_ThighSagittalAngle - L_ThighSagittalAngle > 15) && (R_ThighSagittalAngle - L_ThighSagittalAngle <= 20)) { // 오른쪽 허벅지 각도가 왼쪽 허벅지 각도보다 15~20도 크면
		MotionFlags.ifRightHipAngleGapIsL = true;
	}

	if ((R_ThighSagittalAngle - L_ThighSagittalAngle > 5) && (R_ThighSagittalAngle - L_ThighSagittalAngle <= 15)) { // 오른쪽 허벅지 각도가 왼쪽 허벅지 각도보다 5~15도 크면
		MotionFlags.ifRightHipAngleGapIsS = true;
	}

	if (R_ThighSagittalAngle - L_ThighSagittalAngle > 0) { // 오른쪽 허벅지 각도가 왼쪽 허벅지 각도보다 5도 이상 크면
		MotionFlags.ifRightHipAngleGapIsOn = true;
	}
	/* 각 도 합 */
	if (L_ThighSagittalAngle + R_ThighSagittalAngle > 47) { // 왼쪽 허벅지 각도와 오른쪽 허벅지 각도의 합이 47 이상 크면
		MotionFlags.ifThighAngleSumIsXXL = true;
	}

	if ((L_ThighSagittalAngle + R_ThighSagittalAngle > 30) && (L_ThighSagittalAngle + R_ThighSagittalAngle <= 47)) { // 왼쪽 허벅지 각도와 오른쪽 허벅지 각도 합이 30~47도
		MotionFlags.ifThighAngleSumIsXL = true;
	}

	if ((L_ThighSagittalAngle + R_ThighSagittalAngle > 15) && (L_ThighSagittalAngle + R_ThighSagittalAngle <= 30)) { // 왼쪽 허벅지 각도와 오른쪽 허벅지 각도 합이 15~30도
		MotionFlags.ifThighAngleSumIsL = true;
	}

	/* MD global 가속도 */
	if ((RH_accXGlobal[0] < 1.0f) && (RH_accXGlobal[0] > -1.0f)){ // 오른쪽 x 가속도가 -1 ~ 1
		MotionFlags.ifRightAccXIsS = true;
	}

	if ((RH_accYGlobal[0] > 9.0f) && (RH_accYGlobal[0] < 10.5f)){ // 오른쪽 Y 가속도가 9 ~ 10.5
		MotionFlags.ifRightAccYIsS = true;
	}

	if (RH_accYGlobal[0] > 8.0f){ // 오른쪽 Y 가속도가 8 보다 클때
		MotionFlags.ifRightAccYIsXS = true;
	}

	if ((LH_accXGlobal[0] < 1.0f) && (LH_accXGlobal[0] > -1.0f)){ // 왼쪽 x 가속도가 -1 ~ 1
		MotionFlags.ifLeftAccXIsS = true;
	}

	if ((LH_accYGlobal[0] > 9.0f) && (LH_accYGlobal[0] < 10.5f)){ // 왼쪽 Y 가속도가 9 ~ 10.5
		MotionFlags.ifLeftAccYIsS = true;
	}

	if (LH_accYGlobal[0] > 8.0f){ // 왼쪽 Y 가속도가 8 보다 클때
		MotionFlags.ifLeftAccYIsXS = true;
	}

	/* 앉기 서기 보조 모드 */
	if (PostureHold == 1) { // 프로앱 자세유지버튼 on 상태
		MotionFlags.ifProApp_PostureHoldOn = true;
	}
	if (PostureHold == 0) { // 프로앱 자세유지버튼 off 상태(default)
		MotionFlags.ifProApp_PostureHoldOff = true;
	}
	if (SitReadyButton == 1) { // 프로앱 앉기 준비 버튼 on
		MotionFlags.ifProApp_SitReady = true;
		SitReadyButton = 0;
	}
	if (SitReadyButton == 2) { // 프로앱 앉기 준비 취소 버튼 on
		MotionFlags.ifProApp_SitReadyCancel = true;
		SitReadyButton = 0;
	}
	if (StartSittingButton == 1) { // 프로앱 앉기 시작 버튼 on
		MotionFlags.ifProApp_SitStart = true;
		StartSittingButton = 0;
	}
	if (StandReadyButton == 1) { // 프로앱 서기 준비 버튼 on
		MotionFlags.ifProApp_StandReady = true;
		StandReadyButton = 0;
	}
	if (StandReadyButton == 2) { // 프로앱 서기 준비 취소 버튼 on
		MotionFlags.ifProApp_StandReadyCancel = true;
		StandReadyButton = 0;
	}
	if (StartStandingButton == 1) { // 프로앱 서기 시작 버튼 on
		MotionFlags.ifProApp_StandStart = true;
		StartStandingButton = 0;
	}

	// p_Sitting(70), p_p_Standing_Start(73), p_Standing(74), p_Standing_Hold(75)
	if (FSMMngrObj.state_curr == 70 || FSMMngrObj.state_curr == 73 || FSMMngrObj.state_curr == 74 ||
		FSMMngrObj.state_curr == 75) {
		if (STS_P_Vector_Duration_Completed_RH == 1 && STS_P_Vector_Duration_Completed_LH == 1) {
			MotionFlags.ifVectorEnd = true; // 지정된 p-vector 길이만큼 시간 흘렀을 때
		}
	} else {
		STS_P_Vector_Duration_Completed_RH = 0;
		STS_P_Vector_Duration_Completed_LH = 0;
	}
	
	/* 기준값을 앱에서 조정해야 하는 경우 변수 어떻게? */
	if (L_ThighSagittalAngle >= 30.0f) { // 왼쪽 허벅지 각도 앉기 시각 각도
		MotionFlags.ifLHHyperFlexion3 = true;
	}
	if (R_ThighSagittalAngle >= 30.0f) { // 오른쪽 허벅지 각도 앉기 시각 각도
		MotionFlags.ifRHHyperFlexion3 = true;
	}

	if (L_ThighSagittalAngle >= 70.0f) { // 왼쪽 허벅지 각도 앉기 완료 각도
		MotionFlags.ifLHHyperFlexion4 = true;
	}
	if (R_ThighSagittalAngle >= 70.0f) { // 오른쪽 허벅지 각도 앉기 완료 각도
		MotionFlags.ifRHHyperFlexion4 = true;
	}

	/* 특정 state들 동안에 가속도값 누적합하기 */
	if ((FSMMngrObj.state_curr == 11 && FSMStatePrev == 11) || 
		(FSMMngrObj.state_curr == 9 && FSMStatePrev == 9)   ||
		(FSMMngrObj.state_curr == 13 && FSMStatePrev == 13) ||
		(FSMMngrObj.state_curr == 16 && FSMStatePrev == 16) ||
		(FSMMngrObj.state_curr == 33 && FSMStatePrev == 33) ||
		(FSMMngrObj.state_curr == 35 && FSMStatePrev == 35) ||
		(FSMMngrObj.state_curr == 37 && FSMStatePrev == 37) ||
		(FSMMngrObj.state_curr == 39 && FSMStatePrev == 39)) {
		
		sumY_L += LH_accYGlobal[0] - 9.8;
		sumY_R += RH_accYGlobal[0] - 9.8;
		sumsumY_L += sumY_L;
		sumsumY_R += sumY_R;
	} else {
        sumY_L = 0.0f;
        sumY_R = 0.0f;
        sumsumY_L = 0.0f;
        sumsumY_R = 0.0f;
    }
 
    /* Y가속도 누적합 ISI 신규 */
    if ((sumY_L > 300.0f) && (sumY_R > 300.0f)) {
        MotionFlags.ifsumYPlus = true;
    }
    if ((sumY_L < -120.0f) && (sumY_R < -120.0f)) {
        MotionFlags.ifsumYMinus = true;
    }
    if (sumsumY_L + sumsumY_R > 70000.0f) {
        MotionFlags.ifsumsumYPlus = true;
    }
    if ((sumsumY_L + sumsumY_R < -80000.0f)) {
        MotionFlags.ifsumsumYMinus = true;
    }

	FSMStatePrev = FSMMngrObj.state_curr;
}


static void UpdateMotionAnalysis_K10(void)
{
	memset(&MotionFlags, 0, sizeof(MotionAnalysisConditions));

	/* Left Hip */
	/* 각 도 */
	if (L_ThighSagittalAngle >= 40.0f) { // 왼쪽 허벅지 각도가 매우 크면 (40도 이상)
		MotionFlags.ifLHHyperFlexion2 = true;
	}

	if (L_ThighSagittalAngle < 40.0f && L_ThighSagittalAngle >= 20.0f) { // 왼쪽 허벅지 각도가 20~40도 사이라면
		MotionFlags.ifLHHyperFlexion = true;
	}

	if (L_ThighSagittalAngle < 20.0f && L_ThighSagittalAngle >= 10.0f) { // 왼쪽 허벅지 각도가 10~20도 사이라면
		MotionFlags.ifLHFlexion = true;
	}

	if (L_ThighSagittalAngle < 10.0f && L_ThighSagittalAngle >= 0.0f) { // 왼쪽 허벅지 각도가 0~10도사이라면
		MotionFlags.ifLHNeutral = true;
	}

	if (L_ThighSagittalAngle < 0.0f) { // 왼쪽 허벅지 각도가 0도 보다 작으면
		MotionFlags.ifLHExtension = true;
	}

	/* 각 속 도 */
	if (L_ThighSagittalVelocity > 50.0f) { // 왼쪽 고관절 각속도가 50 이상이면
		MotionFlags.ifLHFlexionIsFast = true;
	}

	if (L_ThighSagittalVelocity > 30.0f) { // 왼쪽 고관절 각속도가 30 이상이면
		MotionFlags.ifLHFlexionIsOn = true;
	}

	if (L_ThighSagittalVelocity > 8.0f) { // 왼쪽 고관절 각속도가 8 이상이면
		MotionFlags.ifLHFlexionIsOn2 = true;
	}

	if (fabs(L_ThighSagittalVelocity) < 30.0f) { // 왼쪽 고관절 엔코더 각속도 크기가 30 이하이면
		MotionFlags.ifLHIsStationary = true;
	}

	if (L_ThighSagittalVelocity < -5.0f) { // 왼쪽 고관절 각속도가 -5 이하이면
		MotionFlags.ifLHExtensionIsOn = true;
	}

	if (L_ThighSagittalVelocity < -30.0f) { // 왼쪽 고관절 각속도가 -30 이하이면
		MotionFlags.ifLHExtensionIsFast = true;
	}

	/* Right Hip */
	/* 각 도 */
	if (R_ThighSagittalAngle >= 40.0f) { // 오른쪽 허벅지 각도가 매우 크면 (40도 이상)
		MotionFlags.ifRHHyperFlexion2 = true;
	}

	if (R_ThighSagittalAngle < 40.0f && R_ThighSagittalAngle >= 20.0f) { // 오른쪽 허벅지 각도가 20~40도 사이라면
		MotionFlags.ifRHHyperFlexion = true;
	}

	if (R_ThighSagittalAngle < 20.0f && R_ThighSagittalAngle >= 10.0f) { // 오른쪽 허벅지 각도가 10~20도 사이라면
		MotionFlags.ifRHFlexion = true;
	}

	if (R_ThighSagittalAngle < 10.0f && R_ThighSagittalAngle >= 0.0f) { // 오른쪽 허벅지 각도가 0~15도사이라면
		MotionFlags.ifRHNeutral = true;
	}

	if (R_ThighSagittalAngle < 0.0f) { // 오른쪽 허벅지 각도가 0도보다 작으면
		MotionFlags.ifRHExtension = true;
	}

	/* 각 속 도 */
	if (R_ThighSagittalVelocity > 50.0f) { // 오른쪽 고관절 각속도가 50 이상이면
		MotionFlags.ifRHFlexionIsFast = true;
	}

	if (R_ThighSagittalVelocity > 30.0f) { // 오른쪽 고관절 각속도가 30 이상이면
		MotionFlags.ifRHFlexionIsOn = true;
	}

	if (R_ThighSagittalVelocity > 8.0f) { // 오른쪽 고관절 각속도가 30 이상이면
		MotionFlags.ifRHFlexionIsOn2 = true;
	}

	if (fabs(R_ThighSagittalVelocity) < 30.0f) { // 오른쪽 고관절 엔코더 각속도가 30 이하이면
		MotionFlags.ifRHIsStationary = true;
	}

	if (R_ThighSagittalVelocity < -5.0f) { // 오른쪽 고관절 각속도가 -5 이하이면
		MotionFlags.ifRHExtensionIsOn = true;
	}

	if (R_ThighSagittalVelocity < -30.0f) { // 오른쪽 고관절 각속도가 -30 이하이면
		MotionFlags.ifRHExtensionIsFast = true;
	}

	/* Right&Left Hip */
	/* 각 도 차 */
	if (fabs(L_ThighSagittalAngle - R_ThighSagittalAngle) <= 5) { // 좌우 허벅지 각도차이 크기가 5 이하라면
		MotionFlags.ifAbsHipAngleGapIsXS = true;
	}
	
	if ((fabs(L_ThighSagittalAngle - R_ThighSagittalAngle) <= 15) && (fabs(L_ThighSagittalAngle - R_ThighSagittalAngle) > 5)) { // 좌우 허벅지 각도차이 크기가 5~15 라면
		MotionFlags.ifAbsHipAngleGapIsS = true;
	}

	if (L_ThighSagittalAngle - R_ThighSagittalAngle > 15) { // 왼쪽 허벅지 각도가 오른쪽 허벅지 각도보다 15도 이상 크면
		MotionFlags.ifLeftHipAngleGapIsL = true;
	}

	if ((L_ThighSagittalAngle - R_ThighSagittalAngle > 5) && (L_ThighSagittalAngle - R_ThighSagittalAngle <= 15)) { // 왼쪽 허벅지 각도가 오른쪽 허벅지 각도보다 5~15도 크면
		MotionFlags.ifLeftHipAngleGapIsS = true;
	}

	if (L_ThighSagittalAngle - R_ThighSagittalAngle > 0) { // 왼쪽 허벅지 각도가 오른쪽 허벅지 각도보다 0도 이상 크면
		MotionFlags.ifLeftHipAngleGapIsOn = true;
	}

	if (R_ThighSagittalAngle - L_ThighSagittalAngle > 15) { // 오른쪽 허벅지 각도가 왼쪽 허벅지 각도보다 15도 이상 크면
		MotionFlags.ifRightHipAngleGapIsL = true;
	}

	if ((R_ThighSagittalAngle - L_ThighSagittalAngle > 5) && (R_ThighSagittalAngle - L_ThighSagittalAngle <= 15)) { // 오른쪽 허벅지 각도가 왼쪽 허벅지 각도보다 5~15도 크면
		MotionFlags.ifRightHipAngleGapIsS = true;
	}
	
	if (R_ThighSagittalAngle - L_ThighSagittalAngle > 0) { // 오른쪽 허벅지 각도가 왼쪽 허벅지 각도보다 5도 이상 크면
		MotionFlags.ifRightHipAngleGapIsOn = true;
	}

	/* 각 도 합 */
	if (L_ThighSagittalAngle + R_ThighSagittalAngle > 16) { // 왼쪽 허벅지 각도와 오른쪽 허벅지 각도의 합이 16도 이상 크면
		MotionFlags.ifThighAngleSumIsL = true;
	}

	/* Left Knee */
	/* 각 도 */
	// Shank(종아리) 절대각도가 아닌 무릎 엔코더 각도로 적용합니다.
	if (LK_PositionAct >= 40.0f) { // 왼쪽 무릎 엔코더 각도가 매우 크면 (40도 이상)
		MotionFlags.ifLKHyperFlexion2 = true;
	}

	if (LK_PositionAct < 40.0f && LK_PositionAct >= 20.0f) { // 왼쪽 무릎 엔코더 각도가 20~40도 사이라면
		MotionFlags.ifLKHyperFlexion = true;
	}

	if (LK_PositionAct < 20.0f && LK_PositionAct >= 5.0f) { // 왼쪽 무릎 엔코더 각도가 5~20도 사이라면
		MotionFlags.ifLKFlexion = true;
	}

	if (LK_PositionAct < 5.0f) { // 왼쪽 무릎 엔코더 각도가 -7~5도사이라면
		MotionFlags.ifLKNeutral = true;
	}

	/* 각 속 도 */
	// 무릎 엔코더 산술미분 각속도로 적용합니다.
	if (LK_EncoderVelocity > 20.0f) { // 왼쪽 무릎 엔코더 각속도가 20 이상이면
		MotionFlags.ifLKFlexionIsFast = true;
	}

	if (fabs(LK_EncoderVelocity) <= 20.0f) { // 왼쪽 무릎 엔코더 엔코더 각속도 크기가 20 이하이면
		MotionFlags.ifLKIsStationary = true;
	}

	if (LK_EncoderVelocity < -5.0f) { // 왼쪽 무릎 엔코더 각속도가 -5 이하이면
		MotionFlags.ifLKExtensionIsOn = true;
	}

	if (LK_EncoderVelocity < -20.0f) { // 왼쪽 무릎 엔코더 각속도가 -20 이하이면
		MotionFlags.ifLKExtensionIsFast = true;
	}

	/* Right Shank */
	/* 각 도 */
	// Shank(종아리) 절대각도가 아닌 무릎 엔코더 각도로 적용합니다.
	if (RK_PositionAct >= 40.0f) { // 오른쪽 허벅지 각도가 매우 크면 (40도 이상)
		MotionFlags.ifRKHyperFlexion2 = true;
	}

	if (RK_PositionAct < 40.0f && RK_PositionAct >= 20.0f) { // 오른쪽 허벅지 각도가 20~40도 사이라면
		MotionFlags.ifRKHyperFlexion = true;
	}

	if (RK_PositionAct < 20.0f && RK_PositionAct >= 5.0f) { // 오른쪽 허벅지 각도가 5~20도 사이라면
		MotionFlags.ifRKFlexion = true;
	}

	if (RK_PositionAct < 5.0f) { // 오른쪽 허벅지 각도가 -7~5도사이라면
		MotionFlags.ifRKNeutral = true;
	}

	/* 각 속 도 */
	if (RK_EncoderVelocity > 20.0f) { // 오른쪽 고관절 각속도가 50 이상이면
		MotionFlags.ifRKFlexionIsFast = true;
	}

	if (fabs(RK_EncoderVelocity) <= 20.0f) { // 오른쪽 고관절 엔코더 각속도가 30 이하이면
		MotionFlags.ifRKIsStationary = true;
	}

	if (RK_EncoderVelocity < -5.0f) { // 오른쪽 고관절 각속도가 -5 이하이면
		MotionFlags.ifRKExtensionIsOn = true;
	}

	if (RK_EncoderVelocity < -20.0f) { // 오른쪽 고관절 각속도가 -30 이하이면
		MotionFlags.ifRKExtensionIsFast = true;
	}

	/* IMU 가속도 */
	if (fabs(LK_accXGlobal[0]) < 2.0f) {
		MotionFlags.ifLeftAccXIsS = true;
	}

	if (fabs(RK_accXGlobal[0]) < 2.0f) {
		MotionFlags.ifRightAccXIsS = true;
	}

	if (fabs(LK_accYGlobal[0]) < 8.5f) {
		MotionFlags.ifLeftAccYIsS = true;
	}

	if (fabs(RK_accYGlobal[0]) < 8.5f) {
		MotionFlags.ifRightAccYIsS = true;
	}
}

static void GaitAnalysis(void)
{
	if (FSMMngrObj.state_curr == 10 || FSMMngrObj.state_curr == 15 ||
			FSMMngrObj.state_curr == 36 || FSMMngrObj.state_curr == 40 ||
			FSMMngrObj.state_curr == 45) {
		if (LeftGaitCountOn == 0) {
			gaitCount[0] = gaitCount[0] + 0.5;
			gaitLapCount = gaitLapCount + 0.5;
			gaitCountRight[0]++;
			LeftGaitCountOn = 1;
			if (halfStep == 0) {
				halfStep = 1;
			}
			if (FirstStep == 0 && GaitStop == 1) {
				FirstStep = 1;
			}
			if (GaitStop == 1) {
				GaitStop = 0;
			}
		}
	}

	if (FSMMngrObj.state_curr == 11 || FSMMngrObj.state_curr == 16 ||
			FSMMngrObj.state_curr == 35 || FSMMngrObj.state_curr == 39) {
		LeftGaitCountOn = 0;
	}

	if (FSMMngrObj.state_curr == 8 || FSMMngrObj.state_curr == 12 ||
			FSMMngrObj.state_curr == 34 || FSMMngrObj.state_curr == 38 ||
			FSMMngrObj.state_curr == 44) {
		if (RightGaitCountOn == 0) {
			gaitCountLeft[0]++;
			RightGaitCountOn = 1;
			if (halfStep == 1) {
				halfStep = 0;
				gaitCount[0] = gaitCount[0] + 0.5;
				gaitLapCount = gaitLapCount + 0.5;

				if (FirstStep == 1) {
					FirstStep = 0;
				}
			}
		}
	}

	if (FSMMngrObj.state_curr == 9 || FSMMngrObj.state_curr == 13 ||
			FSMMngrObj.state_curr == 33 || FSMMngrObj.state_curr == 37) {
		RightGaitCountOn = 0;
	}

	if (FSMMngrObj.state_curr == 4 || FSMMngrObj.state_curr == 7) {
		GaitStop = 1;
		gaitLapCount = 0;
		RHamplitude = 0;
		LHamplitude = 0;
	}

	if (gaitLapCount == 1.5) {
		RHamplitude = GaitRHThighSagittalAngle_max - GaitRHThighSagittalAngle_min;
		LHamplitude = GaitLHThighSagittalAngle_max - GaitLHThighSagittalAngle_min;
	}
	if (gaitLapCount > 1.5) {
		RHamplitude = 0.9 * RHamplitude + 0.1 * (GaitRHThighSagittalAngle_max - GaitRHThighSagittalAngle_min);
		LHamplitude = 0.9 * LHamplitude + 0.1 * (GaitLHThighSagittalAngle_max - GaitLHThighSagittalAngle_min);
	}

	if (FSMMngrObj.state_curr != FSM_prev_state) {
		Asymmetry[0] = Asymmetry[1];
	} else if ((LHamplitude != 0 && RHamplitude != 0)) {
		Asymmetry[0] = 100*(RHamplitude - LHamplitude) / fmax(LHamplitude,RHamplitude);
	} else {
		Asymmetry[0] = 0;
	}
	Asymmetry[0] = fmax(-100, fmin(100, Asymmetry[0]));

	// 비대칭지수 평균값 계산
	AsymmetryAvgSum += Asymmetry[0]; // Asymmetry[0] 값을 누적

	// 평균값 계산
	if (AsymmetryAvgCnt > 0) {
	    AsymmetryAvg = AsymmetryAvgSum / AsymmetryAvgCnt;
	}

	// 카운터 증가 (1ms 단위로 수행됨)
	AsymmetryAvgCnt++;

	// 일정 주기마다 overflow 방지를 위해 초기화
	if (AsymmetryAvgCnt >= (3600000 * 3)) {  // 1ms * 3600000 = 1시간
	    AsymmetryAvgSum = 0;
	    AsymmetryAvgCnt = 1;
	}
	trainingInfo[current_session].asymmetric_level_avg[BLECtrlObj.data.AssistMode] = AsymmetryAvg;

	if (FSMMngrObj.state_curr == 8 || FSMMngrObj.state_curr == 9 || FSMMngrObj.state_curr == 12 ||
			FSMMngrObj.state_curr == 13 || FSMMngrObj.state_curr == 41 || FSMMngrObj.state_curr == 33 ||
			FSMMngrObj.state_curr == 34 || FSMMngrObj.state_curr == 37 || FSMMngrObj.state_curr == 38 ||
			FSMMngrObj.state_curr == 44 || FSMMngrObj.state_curr == 45) {
		RHamplitude_max[0] = RHamplitude_max[1];
		RHamplitude_min[0] = fmin(RHamplitude_min[1], R_ThighSagittalAngle);
		LHamplitude_max[0] = fmax(LHamplitude_max[1], L_ThighSagittalAngle);
		LHamplitude_min[0] = LHamplitude_min[1];
	}

	if (FSMMngrObj.state_curr == 10 || FSMMngrObj.state_curr == 11 || FSMMngrObj.state_curr == 15 ||
			FSMMngrObj.state_curr == 16 || FSMMngrObj.state_curr == 42 || FSMMngrObj.state_curr == 35 ||
			FSMMngrObj.state_curr == 36 || FSMMngrObj.state_curr == 39 || FSMMngrObj.state_curr == 40) {
		RHamplitude_max[0] = fmax(RHamplitude_max[1], R_ThighSagittalAngle);
		RHamplitude_min[0] = RHamplitude_min[1];
		LHamplitude_max[0] = LHamplitude_max[1];
		LHamplitude_min[0] = fmin(LHamplitude_min[1], L_ThighSagittalAngle);
	}

	if ((FSMMngrObj.state_curr == 8 || FSMMngrObj.state_curr == 9 || FSMMngrObj.state_curr == 12 ||
			FSMMngrObj.state_curr == 13 || FSMMngrObj.state_curr == 41 || FSMMngrObj.state_curr == 33 ||
			FSMMngrObj.state_curr == 34 || FSMMngrObj.state_curr == 37 || FSMMngrObj.state_curr == 38 ||
			FSMMngrObj.state_curr == 44 || FSMMngrObj.state_curr == 45)
			&& (FSM_prev_state == 10 || FSM_prev_state == 11 || FSM_prev_state == 15 ||
					FSM_prev_state == 16 || FSM_prev_state == 42 || FSM_prev_state == 35 ||
					FSM_prev_state == 36 || FSM_prev_state == 39 || FSM_prev_state == 40)) {
		GaitRHThighSagittalAngle_max = RHamplitude_max[0];
		GaitLHThighSagittalAngle_min = LHamplitude_min[0];
		RHamplitude_min[0] = 0;
		LHamplitude_max[0] = 0;
	}

	if ((FSMMngrObj.state_curr == 10 || FSMMngrObj.state_curr == 11 || FSMMngrObj.state_curr == 15 ||
			FSMMngrObj.state_curr == 16 || FSMMngrObj.state_curr == 42 || FSMMngrObj.state_curr == 35 ||
			FSMMngrObj.state_curr == 36 || FSMMngrObj.state_curr == 39 || FSMMngrObj.state_curr == 40)
		&& (FSM_prev_state == 8 || FSM_prev_state == 9 || FSM_prev_state == 12 ||
				FSM_prev_state == 13 || FSM_prev_state == 41 || FSM_prev_state == 33 ||
				FSM_prev_state == 34 || FSM_prev_state == 37 || FSM_prev_state == 38)) {
		GaitRHThighSagittalAngle_min = RHamplitude_min[0];
		GaitLHThighSagittalAngle_max = LHamplitude_max[0];
		RHamplitude_max[0] = 0;
		LHamplitude_min[0] = 0;
	}

	if (FSMMngrObj.state_curr == 4 || FSMMngrObj.state_curr == 7) {
		RHamplitude_max[0] = 0;
		RHamplitude_min[0] = 0;
		LHamplitude_max[0] = 0;
		LHamplitude_min[0] = 0;
	}

	gaitCount[1] = gaitCount[0];
	gaitCountRight[1] = gaitCountRight[0];
	gaitCountLeft[1] = gaitCountLeft[0];
	Asymmetry[1] = Asymmetry[0];
	RHamplitude_max[1] = RHamplitude_max[0];
	RHamplitude_min[1] = RHamplitude_min[0];
	LHamplitude_max[1] = LHamplitude_max[0];
	LHamplitude_min[1] = LHamplitude_min[0];
	FSM_prev_state = FSMMngrObj.state_curr;

}

static void STSAnalysis(void)
{

	countFor1secSTS++;
	// 보조 없이 Sit => Stand 갔을 때 Hold 풀어주기
	if (FSMMngrObj.state_curr == 66 && prev_state == 71)
	{
		BLECtrlObj.data.STSPostureHold = 0;
		PostureHold = 0;
	}
	//앉기 서기 count
	if (FSMMngrObj.state_curr == 71 && prev_state != 71 && prev_state != 65){sitCount++;}
	if ((((FSMMngrObj.state_curr == 66 ) || (FSMMngrObj.state_curr == 67)) &&( prev_state != 66 && prev_state != 67)) && prev_state != 65) {standCount++;}

	prev_state=FSMMngrObj.state_curr;

	if(countFor1secSTS >= 1000)
	{
		countFor1secSTS = 0;
		//Sit/Stand Time Count
		if (FSMMngrObj.state_curr >=66 && FSMMngrObj.state_curr <=68){
			standTime++;
			accumulateStandTime++;
		}
		else {
			standTime=0;
		}
		if (FSMMngrObj.state_curr >=71 && FSMMngrObj.state_curr <=72){
			sitTime++;
			accumulateSitTime++;
		}
		else {
			sitTime=0;
		}

	}

}

static void DecodingPDOData(SAM_Motion_Struct* MotionData, int DevIdx)
{
	/* Motion Data */
	MotionData->ThighSagittalAngle 				= ScaleInt16ToFloat((GetDevDataSet(DevIdx)->thighAngleDeg), DEG_SCALING_FACTOR);
	MotionData->ThighSagittalVelocity 			= ScaleInt16ToFloat((GetDevDataSet(DevIdx)->thighVelDeg), VELDEG_SCALING_FACTOR);

	MotionData->PositionAct 			= ScaleInt16ToFloat((GetDevDataSet(DevIdx)->incActualPosDeg), DEG_SCALING_FACTOR);
	MotionData->EncoderVelocity 		= ScaleInt16ToFloat((GetDevDataSet(DevIdx)->incActualVelDeg), VELDEG_SCALING_FACTOR);

	MotionData->IMU_TVCFDeg_sagittal 	= ScaleInt16ToFloat((GetDevDataSet(DevIdx)->IMU_TVCFDeg_sagittal), DEG_SCALING_FACTOR);
	MotionData->IMU_TVCFDeg_frontal 	= ScaleInt16ToFloat((GetDevDataSet(DevIdx)->IMU_TVCFDeg_frontal), DEG_SCALING_FACTOR);
	MotionData->IMU_TVCFDeg_yaw 		= ScaleInt16ToFloat((GetDevDataSet(DevIdx)->IMU_TVCFDeg_yaw), DEG_SCALING_FACTOR);
	
	/* Actuator Data */
	MotionData->MotorRefCurrent = ScaleInt16ToFloat((GetDevDataSet(DevIdx)->currentRef), CURRENT_SCALING_FACTOR);
	MotionData->MotorActCurrent = ScaleInt16ToFloat((GetDevDataSet(DevIdx)->currentAct), CURRENT_SCALING_FACTOR);

	MotionData->FvectorRef = GetDevDataSet(DevIdx)->f_vector_ref;
	MotionData->PvectorRef = ScaleInt16ToFloat((GetDevDataSet(DevIdx)->p_vector_ref), RAD_SCALING_FACTOR);
	MotionData->PvectorRef = MotionData->PvectorRef * 180.0f / M_PI;
	MotionData->IvectorEpsilon = ScaleInt16ToFloat((GetDevDataSet(DevIdx)->i_vector_epsilon), I_VECTOR_EPSILON_SCALING_FACTOR);
	MotionData->IvectorKp = ScaleInt16ToFloat((GetDevDataSet(DevIdx)->i_vector_kP), I_VECTOR_KPKD_GAIN_SCALING_FACTOR);
	MotionData->IvectorLambda = ScaleInt16ToFloat((GetDevDataSet(DevIdx)->i_vector_lambda), I_VECTOR_LAMBDA_SCALING_FACTOR);

	/* IMU Auto Calibration Check */
	MotionData->accXGlobal = ScaleInt16ToFloat((GetDevDataSet(DevIdx)->accXGlobal), ACC_SCALING_FACTOR);
	MotionData->accYGlobal = ScaleInt16ToFloat((GetDevDataSet(DevIdx)->accYGlobal), ACC_SCALING_FACTOR);
	MotionData->accZGlobal = ScaleInt16ToFloat((GetDevDataSet(DevIdx)->accZGlobal), ACC_SCALING_FACTOR);

	MotionData->gyroXGlobal = ScaleInt16ToFloat((GetDevDataSet(DevIdx)->gyrXGlobal), GYR_SCALING_FACTOR);
	MotionData->gyroYGlobal = ScaleInt16ToFloat((GetDevDataSet(DevIdx)->gyrYGlobal), GYR_SCALING_FACTOR);
	MotionData->gyroZGlobal = ScaleInt16ToFloat((GetDevDataSet(DevIdx)->gyrZGlobal), GYR_SCALING_FACTOR);

	MotionData->accXCalib = ScaleInt16ToFloat((GetDevDataSet(DevIdx)->accXCalib), ACC_SCALING_FACTOR);
	MotionData->accYCalib = ScaleInt16ToFloat((GetDevDataSet(DevIdx)->accYCalib), ACC_SCALING_FACTOR);
	MotionData->gyroZCalib = ScaleInt16ToFloat((GetDevDataSet(DevIdx)->gyrZCalib), GYR_SCALING_FACTOR);

	/* TVCF Check */
	// MotionData->wcTVCFCalib = ScaleUInt16ToFloat((GetDevDataSet(DevIdx)->wcTVCF_calib), WC_SCALING_FACTOR);
	// MotionData->accDegInit = ScaleInt16ToFloat((GetDevDataSet(DevIdx)->accDegInit), DEG_SCALING_FACTOR);
	// MotionData->accDegRaw = ScaleInt16ToFloat((GetDevDataSet(DevIdx)->accDegRaw), DEG_SCALING_FACTOR);
	// MotionData->accDeg = ScaleInt16ToFloat((GetDevDataSet(DevIdx)->accDeg), DEG_SCALING_FACTOR);
	// MotionData->gyrDeg = ScaleInt16ToFloat((GetDevDataSet(DevIdx)->gyrDeg), DEG_SCALING_FACTOR);

	/* FSR Data - in ext dev ctrl task */
	MotionData->MotorTemp = GetDevDataSet(DevIdx)->motor_temp;
	MotionData->MotorMCUTemp = GetDevDataSet(DevIdx)->motor_mcutemp;

	/* Test Data */
}


static void DecodingPDOData_expVer(SAM_Motion_Struct* MotionData, int DevIdx)
{
	/* Motion Data */
	MotionData->pMMG1A_press 	= ScaleUInt16ToFloat((GetDevDataSet(DevIdx)->pMMG_1A_scaled), PMMG_SCALING_FACTOR);
	MotionData->pMMG1B_press 	= ScaleUInt16ToFloat((GetDevDataSet(DevIdx)->pMMG_1B_scaled), PMMG_SCALING_FACTOR);
	MotionData->pMMG2A_press 	= ScaleUInt16ToFloat((GetDevDataSet(DevIdx)->pMMG_2A_scaled), PMMG_SCALING_FACTOR);
	MotionData->pMMG2B_press 	= ScaleUInt16ToFloat((GetDevDataSet(DevIdx)->pMMG_2B_scaled), PMMG_SCALING_FACTOR);
	MotionData->pMMG3A_press 	= ScaleUInt16ToFloat((GetDevDataSet(DevIdx)->pMMG_3A_scaled), PMMG_SCALING_FACTOR);
	MotionData->pMMG3B_press 	= ScaleUInt16ToFloat((GetDevDataSet(DevIdx)->pMMG_3B_scaled), PMMG_SCALING_FACTOR);
	MotionData->pMMG4A_press 	= ScaleUInt16ToFloat((GetDevDataSet(DevIdx)->pMMG_4A_scaled), PMMG_SCALING_FACTOR);
	MotionData->pMMG4B_press 	= ScaleUInt16ToFloat((GetDevDataSet(DevIdx)->pMMG_4B_scaled), PMMG_SCALING_FACTOR);

	/* [0,1] normalized & rectified */
//	MotionData->emg_L1 	= ScaleUInt16ToFloat((GetDevDataSet(DevIdx)->EMG_L1_scaled), EMG_NORM_SCALING_FACTOR);
//	MotionData->emg_L2 	= ScaleUInt16ToFloat((GetDevDataSet(DevIdx)->EMG_L2_scaled), EMG_NORM_SCALING_FACTOR);
//	MotionData->emg_L3 	= ScaleUInt16ToFloat((GetDevDataSet(DevIdx)->EMG_L3_scaled), EMG_NORM_SCALING_FACTOR);
//	MotionData->emg_L4 	= ScaleUInt16ToFloat((GetDevDataSet(DevIdx)->EMG_L4_scaled), EMG_NORM_SCALING_FACTOR);
//	MotionData->emg_R1 	= ScaleUInt16ToFloat((GetDevDataSet(DevIdx)->EMG_R1_scaled), EMG_NORM_SCALING_FACTOR);
//	MotionData->emg_R2 	= ScaleUInt16ToFloat((GetDevDataSet(DevIdx)->EMG_R2_scaled), EMG_NORM_SCALING_FACTOR);
//	MotionData->emg_R3 	= ScaleUInt16ToFloat((GetDevDataSet(DevIdx)->EMG_R3_scaled), EMG_NORM_SCALING_FACTOR);
//	MotionData->emg_R4 	= ScaleUInt16ToFloat((GetDevDataSet(DevIdx)->EMG_R4_scaled), EMG_NORM_SCALING_FACTOR);

	/* [-1,1] normalized & signing */
	MotionData->emg_L1 	= ScaleInt16ToFloat((GetDevDataSet(DevIdx)->EMG_L1_scaled), EMG_RAWSIGN_SCALING_FACTOR);
//	MotionData->emg_L2 	= ScaleInt16ToFloat((GetDevDataSet(DevIdx)->EMG_L2_scaled), EMG_RAWSIGN_SCALING_FACTOR);
//	MotionData->emg_L3 	= ScaleInt16ToFloat((GetDevDataSet(DevIdx)->EMG_L3_scaled), EMG_RAWSIGN_SCALING_FACTOR);
//	MotionData->emg_L4 	= ScaleInt16ToFloat((GetDevDataSet(DevIdx)->EMG_L4_scaled), EMG_RAWSIGN_SCALING_FACTOR);
	MotionData->emg_R1 	= ScaleInt16ToFloat((GetDevDataSet(DevIdx)->EMG_R1_scaled), EMG_RAWSIGN_SCALING_FACTOR);
//	MotionData->emg_R2 	= ScaleInt16ToFloat((GetDevDataSet(DevIdx)->EMG_R2_scaled), EMG_RAWSIGN_SCALING_FACTOR);
//	MotionData->emg_R3 	= ScaleInt16ToFloat((GetDevDataSet(DevIdx)->EMG_R3_scaled), EMG_RAWSIGN_SCALING_FACTOR);
//	MotionData->emg_R4 	= ScaleInt16ToFloat((GetDevDataSet(DevIdx)->EMG_R4_scaled), EMG_RAWSIGN_SCALING_FACTOR);

	MotionData->fsr_L1	= GetDevDataSet(DevIdx)->FSR_L1_scaled;
	MotionData->fsr_L2 	= GetDevDataSet(DevIdx)->FSR_L2_scaled;
//	MotionData->fsr_L3 	= GetDevDataSet(DevIdx)->FSR_L3_scaled;
//	MotionData->fsr_L4 	= GetDevDataSet(DevIdx)->FSR_L4_scaled;
	MotionData->fsr_R1 	= GetDevDataSet(DevIdx)->FSR_R1_scaled;
	MotionData->fsr_R2 	= GetDevDataSet(DevIdx)->FSR_R2_scaled;
//	MotionData->fsr_R3 	= GetDevDataSet(DevIdx)->FSR_R3_scaled;
//	MotionData->fsr_R4 	= GetDevDataSet(DevIdx)->FSR_R4_scaled;

	/* for HAR Demo4 */
//	MotionData->emg_R1 	= ScaleInt16ToFloat((GetDevDataSet(DevIdx)->EMG_RAWSIGN), EMG_RAWSIGN_SCALING_FACTOR);
//	MotionData->emg_R2 	= ScaleUInt16ToFloat((GetDevDataSet(DevIdx)->EMG_ENVELOPE), EMG_NORM_SCALING_FACTOR);
//	MotionData->emg_R3 	= ScaleUInt16ToFloat((GetDevDataSet(DevIdx)->EMG_MA), EMG_NORM_SCALING_FACTOR);

	MotionData->control_input_RH 	= ScaleInt16ToFloat((GetDevDataSet(DevIdx)->control_input_RH), CONTROL_INPUT_SCALING_FACTOR);
	MotionData->control_input_LH 	= ScaleInt16ToFloat((GetDevDataSet(DevIdx)->control_input_LH), CONTROL_INPUT_SCALING_FACTOR);
	// MotionData->emg_raw 			= ScaleInt16ToFloat((GetDevDataSet(DevIdx)->EMG_RAW), EMG_RAWSIGN_SCALING_FACTOR);
	// MotionData->emg_processed 		= ScaleUInt16ToFloat((GetDevDataSet(DevIdx)->EMG_PROCESSED), EMG_NORM_SCALING_FACTOR);

	MotionData->free_var1 	= GetDevDataSet(DevIdx)->free_var1;
	MotionData->free_var2 	= GetDevDataSet(DevIdx)->free_var2;
	
	MotionData->pvector_ref_RH 	= GetDevDataSet(DevIdx)->pvector_ref_RH;
	MotionData->pvector_ref_LH 	= GetDevDataSet(DevIdx)->pvector_ref_LH;

	MotionData->extension_control_mode = GetDevDataSet(DevIdx)->extension_control_mode;
	MotionData->ackSignal = GetDevDataSet(DevIdx)->ack_signal;
}

static void UpdateMotionData(void)
{
	if (RS_File.vec[RH_SAGITAL].usage == 1 && RS_File.vec[LH_SAGITAL].usage == 1) {
		R_ThighSagittalAngle = RH_Sagittal.ThighSagittalAngle;
		L_ThighSagittalAngle = LH_Sagittal.ThighSagittalAngle;
		R_ThighSagittalVelocity = RH_Sagittal.ThighSagittalVelocity;
		L_ThighSagittalVelocity = LH_Sagittal.ThighSagittalVelocity;

		RH_PositionAct = RH_Sagittal.PositionAct;
		LH_PositionAct = LH_Sagittal.PositionAct;
		RH_EncoderVelocity = RH_Sagittal.EncoderVelocity;
		LH_EncoderVelocity = LH_Sagittal.EncoderVelocity;

		RK_PositionAct = ThetaRK_Session;
		LK_PositionAct = ThetaLK_Session;
		RK_EncoderVelocity = (ThetaRK_Improved[0] - ThetaRK_Improved[1]) / WHOLEBODY_CONTROL_PERIOD;
		LK_EncoderVelocity = (ThetaLK_Improved[0] - ThetaLK_Improved[1]) / WHOLEBODY_CONTROL_PERIOD;

		R_ShankSagittalAngle = R_ThighSagittalAngle - RK_PositionAct;
		L_ShankSagittalAngle = L_ThighSagittalAngle - LK_PositionAct;

		RH_IMU_TVCFDeg_sagittal = RH_Sagittal.IMU_TVCFDeg_sagittal;
		LH_IMU_TVCFDeg_sagittal = LH_Sagittal.IMU_TVCFDeg_sagittal;
		RH_IMU_TVCFDeg_frontal = RH_Sagittal.IMU_TVCFDeg_frontal;
		LH_IMU_TVCFDeg_frontal = LH_Sagittal.IMU_TVCFDeg_frontal;
		PelvicSagittalAngle = (RH_IMU_TVCFDeg_sagittal + LH_IMU_TVCFDeg_sagittal)/2 - TrunkNeutralPostureBias;
		PelvicFrontalAngle = (RH_IMU_TVCFDeg_frontal + LH_IMU_TVCFDeg_frontal)/2;

		RH_ThighNeutralSagittalAngle = RH_Sagittal.ThighNeutralSagittalAngle;
		LH_ThighNeutralSagittalAngle = LH_Sagittal.ThighNeutralSagittalAngle;
		RK_ThighNeutralSagittalAngle = 0;
		LK_ThighNeutralSagittalAngle = 0;

//		RH_accXCalib = RH_Sagittal.accXCalib;
//		RH_accYCalib = RH_Sagittal.accYCalib;
//		RH_gyroZCalib = RH_Sagittal.gyroZCalib;
//		LH_accXCalib = LH_Sagittal.accXCalib;
//		LH_accYCalib = LH_Sagittal.accYCalib;
//		LH_gyroZCalib = LH_Sagittal.gyroZCalib;

		RH_accXGlobal[0] = RH_Sagittal.accXGlobal;
		RH_accYGlobal[0] = RH_Sagittal.accYGlobal;
		RH_accZGlobal[0] = RH_Sagittal.accZGlobal;
		RH_gyroXGlobal[0] = RH_Sagittal.gyroXGlobal;
		RH_gyroYGlobal[0] = RH_Sagittal.gyroYGlobal;
		RH_gyroZGlobal[0] = RH_Sagittal.gyroZGlobal;

		LH_accXGlobal[0] = LH_Sagittal.accXGlobal;
		LH_accYGlobal[0] = LH_Sagittal.accYGlobal;
		LH_accZGlobal[0] = LH_Sagittal.accZGlobal;
		LH_gyroXGlobal[0] = LH_Sagittal.gyroXGlobal;
		LH_gyroYGlobal[0] = LH_Sagittal.gyroYGlobal;
		LH_gyroZGlobal[0] = LH_Sagittal.gyroZGlobal;
	}

	if (RS_File.vec[RH_SAGITAL].usage == 0 && RS_File.vec[LH_SAGITAL].usage == 0 && RS_File.vec[RK_SAGITAL].usage == 1 && RS_File.vec[LK_SAGITAL].usage == 1) {
		R_ThighSagittalAngle = RK_Sagittal.ThighSagittalAngle;
		L_ThighSagittalAngle = LK_Sagittal.ThighSagittalAngle;
		R_ThighSagittalVelocity = RK_Sagittal.ThighSagittalVelocity;
		L_ThighSagittalVelocity = LK_Sagittal.ThighSagittalVelocity;

		RK_PositionAct = RK_Sagittal.PositionAct;
		LK_PositionAct = LK_Sagittal.PositionAct;
		RK_EncoderVelocity = RK_Sagittal.EncoderVelocity;
		LK_EncoderVelocity = LK_Sagittal.EncoderVelocity;

		R_ShankSagittalAngle = R_ThighSagittalAngle - RK_PositionAct;
		L_ShankSagittalAngle = L_ThighSagittalAngle - LK_PositionAct;

		RK_IMU_TVCFDeg_sagittal = RK_Sagittal.IMU_TVCFDeg_sagittal;
		LK_IMU_TVCFDeg_sagittal = LK_Sagittal.IMU_TVCFDeg_sagittal;
		RK_IMU_TVCFDeg_frontal = RK_Sagittal.IMU_TVCFDeg_frontal;
		LK_IMU_TVCFDeg_frontal = LK_Sagittal.IMU_TVCFDeg_frontal;
		PelvicSagittalAngle = (RK_IMU_TVCFDeg_sagittal + LK_IMU_TVCFDeg_sagittal)/2;
		PelvicFrontalAngle = (RK_IMU_TVCFDeg_frontal + LK_IMU_TVCFDeg_frontal)/2;

		RH_ThighNeutralSagittalAngle = RK_Sagittal.ThighNeutralSagittalAngle;
		LH_ThighNeutralSagittalAngle = LK_Sagittal.ThighNeutralSagittalAngle;
		RK_ThighNeutralSagittalAngle = RK_Sagittal.ShankNeutralSagittalAngle;
		LK_ThighNeutralSagittalAngle = LK_Sagittal.ShankNeutralSagittalAngle;

//		RK_accXCalib = RK_Sagittal.accXCalib;
//		RK_accYCalib = RK_Sagittal.accYCalib;
//		RK_gyroZCalib = RK_Sagittal.gyroZCalib;
//		LK_accXCalib = LK_Sagittal.accXCalib;
//		LK_accYCalib = LK_Sagittal.accYCalib;
//		LK_gyroZCalib = LK_Sagittal.gyroZCalib;

		RK_accXGlobal[0] = RK_Sagittal.accXGlobal;
		RK_accYGlobal[0] = RK_Sagittal.accYGlobal;
		RK_accZGlobal[0] = RK_Sagittal.accZGlobal;
		RK_gyroXGlobal[0] = RK_Sagittal.gyroYGlobal;
		RK_gyroYGlobal[0] = RK_Sagittal.gyroYGlobal;
		RK_gyroZGlobal[0] = RK_Sagittal.gyroZGlobal;

		LK_accXGlobal[0] = LK_Sagittal.accXGlobal;
		LK_accYGlobal[0] = LK_Sagittal.accYGlobal;
		LK_accZGlobal[0] = LK_Sagittal.accZGlobal;
		LK_gyroXGlobal[0] = LK_Sagittal.gyroXGlobal;
		LK_gyroYGlobal[0] = LK_Sagittal.gyroYGlobal;
		LK_gyroZGlobal[0] = LK_Sagittal.gyroZGlobal;
	}

	if (RS_File.vec[RH_SAGITAL].usage == 1 && RS_File.vec[LH_SAGITAL].usage == 1 && RS_File.vec[RK_SAGITAL].usage == 1 && RS_File.vec[LK_SAGITAL].usage == 1) {
		R_ThighSagittalAngle = RH_Sagittal.ThighSagittalAngle;
		L_ThighSagittalAngle = LH_Sagittal.ThighSagittalAngle;

		R_ThighSagittalVelocity_1 = RH_Sagittal.ThighSagittalVelocity;
		L_ThighSagittalVelocity_1 = LH_Sagittal.ThighSagittalVelocity;
		R_ThighSagittalVelocity = (R_ThighSagittalVelocity_1 + R_ThighSagittalVelocity_2 + R_ThighSagittalVelocity_3)/3;
		L_ThighSagittalVelocity = (L_ThighSagittalVelocity_1 + L_ThighSagittalVelocity_2 + L_ThighSagittalVelocity_3)/3;

		R_ThighSagittalVelocity_3 = R_ThighSagittalVelocity_2;
		R_ThighSagittalVelocity_2 = R_ThighSagittalVelocity_1;
		L_ThighSagittalVelocity_3 = L_ThighSagittalVelocity_2;
		L_ThighSagittalVelocity_2 = L_ThighSagittalVelocity_1;

		RH_PositionAct = RH_Sagittal.PositionAct;
		LH_PositionAct = LH_Sagittal.PositionAct;
		RH_EncoderVelocity = RH_Sagittal.EncoderVelocity;
		LH_EncoderVelocity = LH_Sagittal.EncoderVelocity;

		RH_IMU_TVCFDeg_sagittal = RH_Sagittal.IMU_TVCFDeg_sagittal;
		LH_IMU_TVCFDeg_sagittal = LH_Sagittal.IMU_TVCFDeg_sagittal;
		RH_IMU_TVCFDeg_frontal = RH_Sagittal.IMU_TVCFDeg_frontal;
		LH_IMU_TVCFDeg_frontal = LH_Sagittal.IMU_TVCFDeg_frontal;
		PelvicSagittalAngle = (RH_IMU_TVCFDeg_sagittal + LH_IMU_TVCFDeg_sagittal)/2;
		PelvicFrontalAngle = (RH_IMU_TVCFDeg_frontal + LH_IMU_TVCFDeg_frontal)/2;

		RH_ThighNeutralSagittalAngle = RH_Sagittal.ThighNeutralSagittalAngle;
		LH_ThighNeutralSagittalAngle = LH_Sagittal.ThighNeutralSagittalAngle;

//		RH_accXCalib = RH_Sagittal.accXCalib;
//		RH_accYCalib = RH_Sagittal.accYCalib;
//		RH_gyroZCalib = RH_Sagittal.gyroZCalib;
//		LH_accXCalib = LH_Sagittal.accXCalib;
//		LH_accYCalib = LH_Sagittal.accYCalib;
//		LH_gyroZCalib = LH_Sagittal.gyroZCalib;

		RH_accXGlobal[0] = RH_Sagittal.accXGlobal;
		RH_accYGlobal[0] = RH_Sagittal.accYGlobal;
		RH_accZGlobal[0] = RH_Sagittal.accZGlobal;
		RH_gyroXGlobal[0] = RH_Sagittal.gyroXGlobal;
		RH_gyroYGlobal[0] = RH_Sagittal.gyroYGlobal;
		RH_gyroZGlobal[0] = RH_Sagittal.gyroZGlobal;

		LH_accXGlobal[0] = LH_Sagittal.accXGlobal;
		LH_accYGlobal[0] = LH_Sagittal.accYGlobal;
		LH_accZGlobal[0] = LH_Sagittal.accZGlobal;
		LH_gyroXGlobal[0] = LH_Sagittal.gyroXGlobal;
		LH_gyroYGlobal[0] = LH_Sagittal.gyroYGlobal;
		LH_gyroZGlobal[0] = LH_Sagittal.gyroZGlobal;

//		R_ThighSagittalAngle = RK_Sagittal.ThighSagittalAngle;
//		L_ThighSagittalAngle = LK_Sagittal.ThighSagittalAngle;
//		R_ThighSagittalVelocity = RK_Sagittal.ThighSagittalVelocity;
//		L_ThighSagittalVelocity = LK_Sagittal.ThighSagittalVelocity;

		RK_PositionAct = RK_Sagittal.PositionAct;
		LK_PositionAct = LK_Sagittal.PositionAct;
		RK_EncoderVelocity = RK_Sagittal.EncoderVelocity;
		LK_EncoderVelocity = LK_Sagittal.EncoderVelocity;

		R_ShankSagittalAngle = R_ThighSagittalAngle - RK_PositionAct;
		L_ShankSagittalAngle = L_ThighSagittalAngle - LK_PositionAct;

		RK_IMU_TVCFDeg_sagittal = RK_Sagittal.IMU_TVCFDeg_sagittal;
		LK_IMU_TVCFDeg_sagittal = LK_Sagittal.IMU_TVCFDeg_sagittal;
		RK_IMU_TVCFDeg_frontal = RK_Sagittal.IMU_TVCFDeg_frontal;
		LK_IMU_TVCFDeg_frontal = LK_Sagittal.IMU_TVCFDeg_frontal;

//		RH_ThighNeutralSagittalAngle = RK_Sagittal.ThighNeutralSagittalAngle;
//		LH_ThighNeutralSagittalAngle = LK_Sagittal.ThighNeutralSagittalAngle;
		RK_ThighNeutralSagittalAngle = RK_Sagittal.ShankNeutralSagittalAngle;
		LK_ThighNeutralSagittalAngle = LK_Sagittal.ShankNeutralSagittalAngle;

//		RK_accXCalib = RK_Sagittal.accXCalib;
//		RK_accYCalib = RK_Sagittal.accYCalib;
//		RK_gyroZCalib = RK_Sagittal.gyroZCalib;
//		LK_accXCalib = LK_Sagittal.accXCalib;
//		LK_accYCalib = LK_Sagittal.accYCalib;
//		LK_gyroZCalib = LK_Sagittal.gyroZCalib;

		RK_accXGlobal[0] = RK_Sagittal.accXGlobal;
		RK_accYGlobal[0] = RK_Sagittal.accYGlobal;
		RK_accZGlobal[0] = RK_Sagittal.accZGlobal;
		RK_gyroXGlobal[0] = RK_Sagittal.gyroYGlobal;
		RK_gyroYGlobal[0] = RK_Sagittal.gyroYGlobal;
		RK_gyroZGlobal[0] = RK_Sagittal.gyroZGlobal;

		LK_accXGlobal[0] = LK_Sagittal.accXGlobal;
		LK_accYGlobal[0] = LK_Sagittal.accYGlobal;
		LK_accZGlobal[0] = LK_Sagittal.accZGlobal;
		LK_gyroXGlobal[0] = LK_Sagittal.gyroXGlobal;
		LK_gyroYGlobal[0] = LK_Sagittal.gyroYGlobal;
		LK_gyroZGlobal[0] = LK_Sagittal.gyroZGlobal;
	}
}

static void CheckNeutralPostureCMD(void)
{
    static bool CheckNeutralized = false;
    if (CheckNeutralized == false) {
        // for (int DevIdx = RH_SAGITAL; DevIdx < SUIT_MODULE_NUM; ++DevIdx) {
		for (int DevIdx = RH_SAGITAL; DevIdx < RK_SAGITAL; ++DevIdx) {		// 1NE_modified
			uint8_t tUsage = RS_File.vec[DevIdx].usage;
 
            if (tUsage == 1 && DevIdx != EXPANSION_BOARD_DEV_IDX) {
                SendIsNeutralized(DevIdx, (uint8_t)1);
                SendNeutralInitialDeg(DevIdx, (uint8_t)1);
            }
        }
        CheckNeutralized = true;
        isNeutralSaved = false;
    }
 
    if (isNeutralSaved == false) {
        UpdateNotiSignal();

		if (RS_File.vec[RH_SAGITAL].usage == 1 && RS_File.vec[LH_SAGITAL].usage == 1) {		// 1NE_modified
			if (RH_Sagittal.notiSignals == NEUTRAL_POSTURE_CALIBRATED && LH_Sagittal.notiSignals == NEUTRAL_POSTURE_CALIBRATED) {
				isNeutralSaved = true;
				RH_Sagittal.notiSignals = 0;
				LH_Sagittal.notiSignals = 0;
				for (int DevIdx = RH_SAGITAL; DevIdx < RK_SAGITAL; ++DevIdx) {
					userCtrlObj[DevIdx].devObj.noti = 0;
				}
			}
		}
 
		// if (RS_File.vec[RH_SAGITAL].usage == 1 && RS_File.vec[LH_SAGITAL].usage == 1 && RS_File.vec[RK_SAGITAL].usage == 0 && RS_File.vec[LK_SAGITAL].usage == 0) {
		// 	if (RH_Sagittal.notiSignals == NEUTRAL_POSTURE_CALIBRATED && LH_Sagittal.notiSignals == NEUTRAL_POSTURE_CALIBRATED) {
		// 		isNeutralSaved = true;
		// 		RH_Sagittal.notiSignals = 0;
		// 		LH_Sagittal.notiSignals = 0;
		// 		for (int DevIdx = RH_SAGITAL; DevIdx < RK_SAGITAL; ++DevIdx) {
		// 			userCtrlObj[DevIdx].devObj.noti = 0;
		// 		}
		// 	}
		// }
		
		// if (RS_File.vec[RH_SAGITAL].usage == 1 && RS_File.vec[LH_SAGITAL].usage == 1 && RS_File.vec[RK_SAGITAL].usage == 1 && RS_File.vec[LK_SAGITAL].usage == 1) {
		// 	if (RK_Sagittal.notiSignals == NEUTRAL_POSTURE_CALIBRATED && LK_Sagittal.notiSignals == NEUTRAL_POSTURE_CALIBRATED) {
		// 		isNeutralSaved = true;
		// 		RK_Sagittal.notiSignals = 0;
		// 		LK_Sagittal.notiSignals = 0;
		// 		for (int DevIdx = RK_SAGITAL; DevIdx < SUIT_MODULE_NUM; ++DevIdx) {
		// 			userCtrlObj[DevIdx].devObj.noti = 0;
		// 		}
		// 	}
		// }
    }

	if (RS_File.vec[RH_SAGITAL].usage == 1 && RS_File.vec[LH_SAGITAL].usage == 1) {		// 1NE_modified
		if (RH_Sagittal.notiSignals == NEUTRAL_POSTURE_CALIBRATED && LH_Sagittal.notiSignals == NEUTRAL_POSTURE_NOT_CALIBRATED) {
        	BFlag[20] = 1; // 왼쪽 허벅지만 중립 각도가 설정되지 않은 경우
		} else if (RH_Sagittal.notiSignals == NEUTRAL_POSTURE_NOT_CALIBRATED && LH_Sagittal.notiSignals == NEUTRAL_POSTURE_CALIBRATED) {
			BFlag[21] = 1; // 오른쪽 허벅지만 중립각도가 설정되지 않은 경우
		} else if (RH_Sagittal.notiSignals == NEUTRAL_POSTURE_NOT_CALIBRATED && LH_Sagittal.notiSignals == NEUTRAL_POSTURE_NOT_CALIBRATED) {
			BFlag[22] = 1; // 양쪽 허벅지 중립각도가 설정되지 않은 경우
		}
	}

	// if (RS_File.vec[RH_SAGITAL].usage == 1 && RS_File.vec[LH_SAGITAL].usage == 1 && RS_File.vec[RK_SAGITAL].usage == 0 && RS_File.vec[LK_SAGITAL].usage == 0) {
	// 	if (RH_Sagittal.notiSignals == NEUTRAL_POSTURE_CALIBRATED && LH_Sagittal.notiSignals == NEUTRAL_POSTURE_NOT_CALIBRATED) {
    //     	BFlag[20] = 1; // 왼쪽 허벅지만 중립 각도가 설정되지 않은 경우
	// 	} else if (RH_Sagittal.notiSignals == NEUTRAL_POSTURE_NOT_CALIBRATED && LH_Sagittal.notiSignals == NEUTRAL_POSTURE_CALIBRATED) {
	// 		BFlag[21] = 1; // 오른쪽 허벅지만 중립각도가 설정되지 않은 경우
	// 	} else if (RH_Sagittal.notiSignals == NEUTRAL_POSTURE_NOT_CALIBRATED && LH_Sagittal.notiSignals == NEUTRAL_POSTURE_NOT_CALIBRATED) {
	// 		BFlag[22] = 1; // 양쪽 허벅지 중립각도가 설정되지 않은 경우
	// 	}
	// }

	// if (RS_File.vec[RH_SAGITAL].usage == 1 && RS_File.vec[LH_SAGITAL].usage == 1 && RS_File.vec[RK_SAGITAL].usage == 1 && RS_File.vec[LK_SAGITAL].usage == 1) {
	// 	if (RK_Sagittal.notiSignals == NEUTRAL_POSTURE_CALIBRATED && LK_Sagittal.notiSignals == NEUTRAL_POSTURE_NOT_CALIBRATED) {
	// 		// BFlag[20] = 1; // 왼쪽 허벅지만 중립 각도가 설정되지 않은 경우
	// 	} else if (RK_Sagittal.notiSignals == NEUTRAL_POSTURE_NOT_CALIBRATED && LK_Sagittal.notiSignals == NEUTRAL_POSTURE_CALIBRATED) {
	// 		// BFlag[21] = 1; // 오른쪽 허벅지만 중립각도가 설정되지 않은 경우
	// 	} else if (RK_Sagittal.notiSignals == NEUTRAL_POSTURE_NOT_CALIBRATED && LK_Sagittal.notiSignals == NEUTRAL_POSTURE_NOT_CALIBRATED) {
	// 		// BFlag[22] = 1; // 양쪽 허벅지 중립각도가 설정되지 않은 경우
	// 	}
	// }

    static uint32_t neutralCalFailedCnt = 0;
    if (neutralPosCalCMD == 1) {
        for (int DevIdx = RH_SAGITAL; DevIdx < SUIT_MODULE_NUM; ++DevIdx) {
            uint8_t tUsage = RS_File.vec[DevIdx].usage;
 
            if (tUsage == 1 && DevIdx != EXPANSION_BOARD_DEV_IDX) {
                SendNeutralPostureCalCMD(DevIdx, (uint8_t)1);
            }
        }
        isNeutralCalCompleted = false;
        IOIF_LED24chAssist(ON, 0, 10, 0x20); // Assist LED 10ea ON
        neutralPosCalCMD = 0;
        neutralCalFailedCnt = 0;
		calTrunkNeutralPostureCmd = 1;
		TrunkNeutralPostureBias = 0.0f;
    }

    if (isNeutralCalCompleted == false) {
        UpdateNotiSignal();

		if (RS_File.vec[RH_SAGITAL].usage == 1 && RS_File.vec[LH_SAGITAL].usage == 1) {		// 1NE_modified
			if (RH_Sagittal.notiSignals == 1 && LH_Sagittal.notiSignals == 1) {
				isNeutralCalCompleted = true;
				BFlag[23] = 1;
				assistStage = 0;
				neutralCalFailedCnt = 0;
				IOIF_LED24chAssist(ON, 0, 10, 0x00);   // Assist LED 10ea OFF
				RH_Sagittal.notiSignals = 0;
				LH_Sagittal.notiSignals = 0;
				for (int DevIdx = RH_SAGITAL; DevIdx < RK_SAGITAL; ++DevIdx) {
					userCtrlObj[DevIdx].devObj.noti = 0;
				}

			} else if (RH_Sagittal.notiSignals == 1 && LH_Sagittal.notiSignals == 0 && neutralCalFailedCnt >= 15000) {   // 15초 이상 왼쪽 모터드라이버에서 계산 완료 신호가 오지 않았을 경우
				BFlag[24] = 1;
				neutralCalFailedCnt = 0;
				isNeutralCalCompleted = true;
			} else if (RH_Sagittal.notiSignals == 0 && LH_Sagittal.notiSignals == 1 && neutralCalFailedCnt >= 15000) {   // 15초 이상 오른쪽 모터드라이버에서 계산 완료 신호가 오지 않았을 경우
				BFlag[25] = 1;
				neutralCalFailedCnt = 0;
				isNeutralCalCompleted = true;
			} else if (RH_Sagittal.notiSignals == 0 && LH_Sagittal.notiSignals == 0 && neutralCalFailedCnt >= 15000) {   // 15초 이상 양쪽 모터드라이버에서 계산 완료 신호가 오지 않았을 경우
				BFlag[26] = 1;
				neutralCalFailedCnt = 0;
				isNeutralCalCompleted = true;
			}
		}

//		if (RS_File.vec[RH_SAGITAL].usage == 1 && RS_File.vec[LH_SAGITAL].usage == 1 && RS_File.vec[RK_SAGITAL].usage == 0 && RS_File.vec[LK_SAGITAL].usage == 0) {
//			if (RH_Sagittal.notiSignals == 1 && LH_Sagittal.notiSignals == 1) {
//				isNeutralCalCompleted = true;
//				BFlag[23] = 1;
//				assistStage = 0;
//				neutralCalFailedCnt = 0;
//				IOIF_LED24chAssist(ON, 0, 10, 0x00);   // Assist LED 10ea OFF
//				RH_Sagittal.notiSignals = 0;
//				LH_Sagittal.notiSignals = 0;
//				for (int DevIdx = RH_SAGITAL; DevIdx < RK_SAGITAL; ++DevIdx) {
//					userCtrlObj[DevIdx].devObj.noti = 0;
//				}
//
//			} else if (RH_Sagittal.notiSignals == 1 && LH_Sagittal.notiSignals == 0 && neutralCalFailedCnt >= 15000) {   // 15초 이상 왼쪽 모터드라이버에서 계산 완료 신호가 오지 않았을 경우
//				BFlag[24] = 1;
//				neutralCalFailedCnt = 0;
//				isNeutralCalCompleted = true;
//			} else if (RH_Sagittal.notiSignals == 0 && LH_Sagittal.notiSignals == 1 && neutralCalFailedCnt >= 15000) {   // 15초 이상 오른쪽 모터드라이버에서 계산 완료 신호가 오지 않았을 경우
//				BFlag[25] = 1;
//				neutralCalFailedCnt = 0;
//				isNeutralCalCompleted = true;
//			} else if (RH_Sagittal.notiSignals == 0 && LH_Sagittal.notiSignals == 0 && neutralCalFailedCnt >= 15000) {   // 15초 이상 양쪽 모터드라이버에서 계산 완료 신호가 오지 않았을 경우
//				BFlag[26] = 1;
//				neutralCalFailedCnt = 0;
//				isNeutralCalCompleted = true;
//			}
//		}

//		if (RS_File.vec[RH_SAGITAL].usage == 1 && RS_File.vec[LH_SAGITAL].usage == 1 && RS_File.vec[RK_SAGITAL].usage == 1 && RS_File.vec[LK_SAGITAL].usage == 1) {
//			if (RK_Sagittal.notiSignals == 1 && LK_Sagittal.notiSignals == 1) {
//				isNeutralCalCompleted = true;
//				BFlag[23] = 1;
//				assistStage = 0;
//				neutralCalFailedCnt = 0;
//				IOIF_LED24chAssist(ON, 0, 10, 0x00);   // Assist LED 10ea OFF
//				RK_Sagittal.notiSignals = 0;
//				LK_Sagittal.notiSignals = 0;
//				for (int DevIdx = RK_SAGITAL; DevIdx < SUIT_MODULE_NUM; ++DevIdx) {
//					userCtrlObj[DevIdx].devObj.noti = 0;
//				}
//
//			} else if (RK_Sagittal.notiSignals == 1 && LK_Sagittal.notiSignals == 0 && neutralCalFailedCnt >= 15000) {   // 15초 이상 왼쪽 모터드라이버에서 계산 완료 신호가 오지 않았을 경우
//				// BFlag[24] = 1;
//				neutralCalFailedCnt = 0;
//				isNeutralCalCompleted = true;
//			} else if (RK_Sagittal.notiSignals == 0 && LK_Sagittal.notiSignals == 1 && neutralCalFailedCnt >= 15000) {   // 15초 이상 오른쪽 모터드라이버에서 계산 완료 신호가 오지 않았을 경우
//				// BFlag[25] = 1;
//				neutralCalFailedCnt = 0;
//				isNeutralCalCompleted = true;
//			} else if (RK_Sagittal.notiSignals == 0 && LK_Sagittal.notiSignals == 0 && neutralCalFailedCnt >= 15000) {   // 15초 이상 양쪽 모터드라이버에서 계산 완료 신호가 오지 않았을 경우
//				// BFlag[26] = 1;
//				neutralCalFailedCnt = 0;
//				isNeutralCalCompleted = true;
//			}
//		}
       
        neutralCalFailedCnt++;
    }
}

void UpdateNotiSignal(void)
{
	for (int DevIdx = RH_SAGITAL; DevIdx < SUIT_MODULE_NUM; ++DevIdx) {
		uint8_t tUsage = RS_File.vec[DevIdx].usage;

		if (tUsage == 1) {
			switch (DevIdx) {
			case RH_SAGITAL:
				RH_Sagittal.notiSignals = userCtrlObj[DevIdx].devObj.noti;
				break;
			case LH_SAGITAL:
				LH_Sagittal.notiSignals = userCtrlObj[DevIdx].devObj.noti;
				break;
			case RK_SAGITAL:
				RK_Sagittal.notiSignals = userCtrlObj[DevIdx].devObj.noti;
				break;
			case LK_SAGITAL:
				LK_Sagittal.notiSignals = userCtrlObj[DevIdx].devObj.noti;
				break;
			default:
				break;
			}
		}
	}
}

// Function to scale int16 to a float type
static float ScaleInt16ToFloat(int16_t value, float scaleFactor)
{
	// Scale the float value
	float scaledValue = (float)(value * scaleFactor / DATA_CONV_CONST_INT16);

	return scaledValue;
}

// Function to scale uint16 to a float type
static float ScaleUInt16ToFloat(uint16_t value, float scaleFactor)
{
	// Scale the float value
	float scaledValue = (float)(value * scaleFactor / DATA_CONV_CONST_UINT16);

	return scaledValue;
}

/* Data Storage Functions(to hex data) */
static void SaveDataMassStorageToHex(void)
{
	static bool isDataSaveOn = false;
	if ((FSMMngrObj.state_curr >= 3 && FSMMngrObj.state_curr <= 17) || (FSMMngrObj.state_curr >= 33 && FSMMngrObj.state_curr <= 45) ||
		(FSMMngrObj.state_curr >= 66 && FSMMngrObj.state_curr <= 75) && isDataSaveOn == false) {
		dataSaveMode = DATA_SAVE_ON;
		isDataSaveOn = true;
	} else if (dataSaveMode == DATA_SAVE_ON && FSMMngrObj.state_curr == 1 && isDataSaveOn == true) {
		dataSaveMode = DATA_SAVE_ABORT;
		isDataSaveOn = false;
	}

	uint8_t t_dataCtrlState = DOPC_GetTaskState(TASK_IDX_DATA_CTRL);
	if (t_dataCtrlState == TASK_STATE_ENABLE) {
		if (dataSaveMode == DATA_SAVE_ON) { // Data Ctrl Task State Standby -> Enable : DOPC_SetTaskState(TASK_IDX_DATA_CTRL, TASK_STATE_ENABLE)
			hexDataCursor = 0;
			memset(sdSendDataToHex, 0, sizeof(sdSendDataToHex));

			/* CM Data */
			Append_SD_Data_Uint32(CONV_UINT32, dataSaveCnt);
			Append_SD_Data_Float16(CONV_FLOAT16, assistForcePctg, 100);
//			Append_SD_Data_Uint16(CONV_UINT16, FSMMngrObj.state_curr);
//			Append_SD_Data_Float16(CONV_FLOAT16, Theta_Trunk, DEG_ENC_CONSTANT);
//			Append_SD_Data_Float16(CONV_FLOAT16, R_ThighSagittalVelocity, VELDEG_ENC_CONSTANT);
//			Append_SD_Data_Float16(CONV_FLOAT16, L_ThighSagittalVelocity, VELDEG_ENC_CONSTANT);
//			Append_SD_Data_Float16(CONV_FLOAT16, dPLeftShank_X, 1000);
//			Append_SD_Data_Float16(CONV_FLOAT16, dPRightShank_X, 1000);
//			Append_SD_Data_Float16(CONV_FLOAT16, ThetaLShank[0], 200);
//			Append_SD_Data_Float16(CONV_FLOAT16, ThetaRShank[0], 200);
//			Append_SD_Data_Float16(CONV_FLOAT16, P2L_Y[0], 1000);
//			Append_SD_Data_Float16(CONV_FLOAT16, P2R_Y[0], 1000);
//			Append_SD_Data_Float16(CONV_FLOAT16, fLeftKnee_X, 1);
//			Append_SD_Data_Float16(CONV_FLOAT16, fRightKnee_X, 1);
//			Append_SD_Data_Float16(CONV_FLOAT16, velXEstimation, 100);
//			Append_SD_Data_Float16(CONV_FLOAT16, velYEstimation, 100);
//			Append_SD_Data_Float16(CONV_FLOAT16, velX[0], 2000);
//			Append_SD_Data_Float16(CONV_FLOAT16, velY[0], 2000);
//			Append_SD_Data_Float16(CONV_FLOAT16, posX[0], 100);
//			Append_SD_Data_Float16(CONV_FLOAT16, posY[0], 100);
//			Append_SD_Data_Uint8(CONV_UINT8, SingleStance);
//			Append_SD_Data_Uint8(CONV_UINT8, LeftFootContact);
//			Append_SD_Data_Uint8(CONV_UINT8, RightFootContact);
//			Append_SD_Data_Uint8(CONV_UINT8, ISI_Stationary[0]);
//			Append_SD_Data_Float16(CONV_FLOAT16, accSum, 1000);
//			Append_SD_Data_Float16(CONV_FLOAT16, MotionCheck, 1000);
//			Append_SD_Data_Float16(CONV_FLOAT16, RH_accXGlobal[0], 1500);
//			Append_SD_Data_Float16(CONV_FLOAT16, RH_accYGlobal[0], 1500);
//			Append_SD_Data_Float16(CONV_FLOAT16, LH_accXGlobal[0], 1500);
//			Append_SD_Data_Float16(CONV_FLOAT16, LH_accYGlobal[0], 1500);
//			Append_SD_Data_Uint32(CONV_UINT32, gaitCount[0]);
//			Append_SD_Data_Float16(CONV_FLOAT16, RHamplitude_max[0], 100);
//			Append_SD_Data_Float16(CONV_FLOAT16, RHamplitude_min[0], 100);
//			Append_SD_Data_Float16(CONV_FLOAT16, LHamplitude_max[0], 100);
//			Append_SD_Data_Float16(CONV_FLOAT16, LHamplitude_min[0], 100);
//			Append_SD_Data_Float16(CONV_FLOAT16, GaitPeriod, 100);
//			Append_SD_Data_Float16(CONV_FLOAT16, Cadence, 100);
//			Append_SD_Data_Uint64(CONV_UINT64, BFlagsSDData);   // B Flag
//			Append_SD_Data_Uint64(CONV_UINT64, ISISDData);      // ISI
			// CM Gyro & Magnetometer
			// Append_SD_Data_Float16(CONV_FLOAT16, widmSensorDataObj_sagittal.accGlobalX, ACC_CONSTANT);
			// Append_SD_Data_Float16(CONV_FLOAT16, widmSensorDataObj_sagittal.accGlobalY, ACC_CONSTANT);
			// Append_SD_Data_Float16(CONV_FLOAT16, widmSensorDataObj_sagittal.gyrGlobalX, GYRO_CONSTANT);
			// Append_SD_Data_Float16(CONV_FLOAT16, widmSensorDataObj_sagittal.gyrGlobalY, GYRO_CONSTANT);
			// Append_SD_Data_Float16(CONV_FLOAT16, CM_imu6AxisDataObj.gyrY, GYRO_CONSTANT);
			// Append_SD_Data_Float16(CONV_FLOAT16, CM_imu6AxisDataObj.gyrZ, GYRO_CONSTANT);
			// Append_SD_Data_Float16(CONV_FLOAT16, CM_magDataObj.magX, MAG_CONSTANT);
			// Append_SD_Data_Float16(CONV_FLOAT16, CM_magDataObj.magY, MAG_CONSTANT);
			// Append_SD_Data_Float16(CONV_FLOAT16, CM_magDataObj.magZ, MAG_CONSTANT);

			/* SAM Data */
			for (int DevIdx = RH_SAGITAL; DevIdx < SUIT_MODULE_NUM; ++DevIdx) {
				uint8_t tUsage = RS_File.vec[DevIdx].usage;

				if (tUsage == 1) {
					switch (DevIdx) {
					case RH_SAGITAL:
						AppendSDData(RH_Sagittal, DevIdx);
						break;
					case LH_SAGITAL:
						AppendSDData(LH_Sagittal, DevIdx);
						break;
					case RK_SAGITAL:							// 1NE_modified
						AppendSDData(RK_Sagittal, DevIdx);
						break;
					case LK_SAGITAL:
						AppendSDData(LK_Sagittal, DevIdx);
						break;
					default:
						break;
					}
				}
			}

			/* CRLF end line */
			sdSendDataToHex[hexDataCursor++] = '\r';
			sdSendDataToHex[hexDataCursor++] = '\n';

			_SD_DBuffered_Transmit(sdSendDataToHex, sizeof(sdSendDataToHex));

			dataSaveCnt++;
		} else if (dataSaveMode == DATA_SAVE_ABORT) {
			dataSaveCnt = 0;
			if(DOPC_GetTaskState(TASK_IDX_DATA_CTRL) == TASK_STATE_ENABLE)
				osSemaphoreRelease(sdio_sync_semaphore); // Data Ctrl Task Enable->Standby : DOPC_SetTaskState(TASK_IDX_DATA_CTRL, TASK_STATE_STANDBY)
		} else {
			dataSaveCnt = 0;
		}
	}
}

static void AppendSDData(SAM_Motion_Struct MotionData, int DevIdx)
{
	/* 1NE_modified: EMG data from Expansion Board */
	if (DevIdx == RK_SAGITAL) {
		Append_SD_Data_Float16(CONV_FLOAT16, MotionData.control_input_RH, CONTROL_INPUT_CONSTANT);
		Append_SD_Data_Float16(CONV_FLOAT16, MotionData.control_input_LH, CONTROL_INPUT_CONSTANT);
		// Append_SD_Data_Float16(CONV_FLOAT16, MotionData.emg_raw, EMG_RAWSIGN_CONSTANT);
		// Append_SD_Data_Float16(CONV_FLOAT16, MotionData.emg_processed, EMG_NORM_CONSTANT);
		Append_SD_Data_Float16(CONV_FLOAT16, MotionData.pvector_ref_RH, DEG_ENC_CONSTANT);
		Append_SD_Data_Float16(CONV_FLOAT16, MotionData.pvector_ref_LH, DEG_ENC_CONSTANT);
		Append_SD_Data_Uint8(CONV_UINT8, MotionData.extension_control_mode);
		Append_SD_Data_Float16(CONV_FLOAT16, MotionData.emg_R1, EMG_RAWSIGN_CONSTANT);
		Append_SD_Data_Float16(CONV_FLOAT16, MotionData.emg_L1, EMG_RAWSIGN_CONSTANT);
		Append_SD_Data_Uint16(CONV_UINT16, MotionData.fsr_R1);
		Append_SD_Data_Uint16(CONV_UINT16, MotionData.fsr_R2);
		Append_SD_Data_Uint16(CONV_UINT16, MotionData.fsr_L1);
		Append_SD_Data_Uint16(CONV_UINT16, MotionData.fsr_L2);
		Append_SD_Data_Float16(CONV_FLOAT16, MotionData.free_var1, VELDEG_ENC_CONSTANT);
		Append_SD_Data_Float16(CONV_FLOAT16, MotionData.free_var2, VELDEG_ENC_CONSTANT);
	}
	else {
	/* Motion Data */
		Append_SD_Data_Float16(CONV_FLOAT16, MotionData.ThighSagittalAngle, DEG_ENC_CONSTANT);
	//	Append_SD_Data_Float16(CONV_FLOAT16, MotionData.ThighSagittalVelocity, VELDEG_ENC_CONSTANT);

		Append_SD_Data_Float16(CONV_FLOAT16, MotionData.PositionAct, DEG_ENC_CONSTANT);
	//	Append_SD_Data_Float16(CONV_FLOAT16, MotionData.EncoderVelocity, VELDEG_ENC_CONSTANT);

	//	Append_SD_Data_Float16(CONV_FLOAT16, MotionData.IMU_TVCFDeg_sagittal, DEG_ENC_CONSTANT);
		// Append_SD_Data_Float16(CONV_FLOAT16, MotionData.ThighSagittalNeutralPosture, DEG_ENC_CONSTANT);

		/* Actuator Data */
		// Append_SD_Data_Float16(CONV_FLOAT16, MotionData.MotorRefCurrent, CURRENT_CONSTANT);
		Append_SD_Data_Float16(CONV_FLOAT16, MotionData.MotorActCurrent, CURRENT_CONSTANT);
		// Append_SD_Data_Float16(CONV_FLOAT16, MotionData.FvectorRef, CURRENT_CONSTANT);

		// Pvector Reference
		// Append_SD_Data_Float16(CONV_FLOAT16, MotionData.PvectorRef, DEG_ENC_CONSTANT);

		// Ivector Parameters
		// Append_SD_Data_Float16(CONV_FLOAT16, MotionData.IvectorEpsilon, I_VECTOR_EPSILON_CONSTANT);
		// Append_SD_Data_Float16(CONV_FLOAT16, MotionData.IvectorKp, I_VECTOR_KPKD_CONSTANT);
		// Append_SD_Data_Float16(CONV_FLOAT16, MotionData.IvectorLambda, I_VECTOR_LAMBDA_CONSTANT);

		/* IMU Auto Calibration Check */
		// Append_SD_Data_Float16(CONV_FLOAT16, MotionData.accXGlobal, ACC_CONSTANT);
		// Append_SD_Data_Float16(CONV_FLOAT16, MotionData.accYGlobal, ACC_CONSTANT);
	//	Append_SD_Data_Float16(CONV_FLOAT16, MotionData.accZGlobal, ACC_CONSTANT);

	//	Append_SD_Data_Float16(CONV_FLOAT16, MotionData.gyroXGlobal, GYRO_CONSTANT);
	//	Append_SD_Data_Float16(CONV_FLOAT16, MotionData.gyroYGlobal, GYRO_CONSTANT);
		// Append_SD_Data_Float16(CONV_FLOAT16, MotionData.gyroZGlobal, GYRO_CONSTANT);

		Append_SD_Data_Float16(CONV_FLOAT16, MotionData.accXCalib, ACC_CONSTANT);
		Append_SD_Data_Float16(CONV_FLOAT16, MotionData.accYCalib, ACC_CONSTANT);
		Append_SD_Data_Float16(CONV_FLOAT16, MotionData.gyroZCalib, GYRO_CONSTANT);

		/* TVCF Check */
		// Append_SD_Data_Float16(CONV_FLOAT16, MotionData.wcTVCFCalib, WC_CONSTANT);

		/* FSR Data */
		// Append_SD_Data_Uint16(CONV_UINT16, userCtrlObj[DevIdx].data.fsr_middleToe);
		// Append_SD_Data_Uint16(CONV_UINT16, userCtrlObj[DevIdx].data.fsr_bigToe);
		// Append_SD_Data_Uint16(CONV_UINT16, userCtrlObj[DevIdx].data.fsr_littleToe);
		// Append_SD_Data_Uint16(CONV_UINT16, userCtrlObj[DevIdx].data.fsr_heel);

	//	Append_SD_Data_Float16(CONV_FLOAT16, MotionData.MotorTemp, TEMP_CONSTANT);
	//	Append_SD_Data_Float16(CONV_FLOAT16, MotionData.MotorMCUTemp, TEMP_CONSTANT);

		/* Test Data */
	}
}

// /* Data Storage Functions(to hex data) */
// static void SaveDataMassStorageToHex(void)
// {
// 	static bool isDataSaveOn = false;
// 	static bool isDataSaveAbort = false;
// 	static bool isPostProcessedDataSaveOn1 = false;
// 	static bool isPostProcessedDataSaveOn2 = false;

// 	if ((FSMMngrObj.state_curr >= 4 && FSMMngrObj.state_curr <= 17) || (FSMMngrObj.state_curr >= 33 && FSMMngrObj.state_curr <= 45) ||
// 		(FSMMngrObj.state_curr >= 65 && FSMMngrObj.state_curr <= 75)) {
// 		dataSaveMode = DATA_SAVE_ON;

// 		if (dataSaveMode == DATA_SAVE_ON && !isDataSaveOn) {
// 			// isGaitAnalysisReady = true;
// 			isDataSaveOn = true;
// 			isDataSaveAbort = false;
// 			isPostProcessedDataSaveOn1 = true;
// 			isPostProcessedDataSaveOn2 = true;
// 		}
// 	} else if (dataSaveMode == DATA_SAVE_ON && FSMMngrObj.state_curr == 1 && isDataSaveOn == true) {
// 		// dataSaveMode = DATA_SAVE_ABORT;

// 		// if (dataSaveMode == DATA_SAVE_ABORT && !isDataSaveAbort) {
// 			// isGaitAnalysisFinish = true;
// 			isMotionAnalysisFinishedForDataSave = true;
// 			isFirstSaveData = true;
// 			isDataSaveOn = false;
// 			isDataSaveAbort = true;
// 		// }
// 	}

// 	uint8_t t_dataCtrlState = DOPC_GetTaskState(TASK_IDX_DATA_CTRL);
// 	if (t_dataCtrlState == TASK_STATE_ENABLE) {
// 		if (dataSaveMode == DATA_SAVE_ON) { // Data Ctrl Task State Standby -> Enable : DOPC_SetTaskState(TASK_IDX_DATA_CTRL, TASK_STATE_ENABLE)
// 			hexDataCursor = 0;
// 			memset(sdSendDataToHex, 0, sizeof(sdSendDataToHex));

// 			/* CM Data */
// 			Append_SD_Data_Uint32(CONV_UINT32, dataSaveCnt);
// 			Append_SD_Data_Uint16(CONV_UINT16, postProcessingCnt);

// 			// Append_SD_Data_Uint16(CONV_UINT16, FSMMngrObj.state_curr);
// 			// 개선된 동작 분석 데이터
// 			if (!isMotionAnalysisFinishedForDataSave) {
// 				Append_SD_Data_Float16(CONV_FLOAT16, Theta_Trunk_Improved, DEG_ENC_CONSTANT);
// 				Append_SD_Data_Float16(CONV_FLOAT16, ThetaLShank_Improved[0], DEG_ENC_CONSTANT);
// 				Append_SD_Data_Float16(CONV_FLOAT16, ThetaRShank_Improved[0], DEG_ENC_CONSTANT);
// 				Append_SD_Data_Float16(CONV_FLOAT16, ThetaLK_Improved[0], DEG_ENC_CONSTANT);
// 				Append_SD_Data_Float16(CONV_FLOAT16, ThetaRK_Improved[0], DEG_ENC_CONSTANT);
// 				Append_SD_Data_Uint16(CONV_UINT16, StrideCountLeft_Improved);
// 				Append_SD_Data_Uint16(CONV_UINT16, StrideCountRight_Improved);
// 				Append_SD_Data_Float16(CONV_FLOAT16, StepLengthLeft_Improved, 65535/100);
// 				Append_SD_Data_Float16(CONV_FLOAT16, StepLengthRight_Improved, 65535/100);
// 				Append_SD_Data_Float16(CONV_FLOAT16, StrideLengthLeft_Improved, 65535/100);
// 				Append_SD_Data_Float16(CONV_FLOAT16, StrideLengthRight_Improved, 65535/100);
// 				Append_SD_Data_Float16(CONV_FLOAT16, velXKinematics_Improved[0], 65535/2000);
// 				Append_SD_Data_Float16(CONV_FLOAT16, velX_Improved[0], 65535/2000);
// 				Append_SD_Data_Float16(CONV_FLOAT16, velXLPF_Improved[0], 1000);
// 				Append_SD_Data_Float16(CONV_FLOAT16, posX_Improved[0], 1000);
// 				Append_SD_Data_Float16(CONV_FLOAT16, Cadence_Improved, 65535/2000);
// 				Append_SD_Data_Uint8(CONV_UINT8, (uint8_t)LeftFootContact_Improved[0]);
// 				Append_SD_Data_Uint8(CONV_UINT8, (uint8_t)RightFootContact_Improved[0]);
// 				Append_SD_Data_Float16(CONV_FLOAT16, finishPos, 65535/100);
// 				Append_SD_Data_Float16(CONV_FLOAT16, leftHeelStrikeDeltaTime, 65535/60000);
// 				// Append_SD_Data_Uint8(CONV_UINT8, (uint8_t)isMotionAnalysisStart);
// 				// Append_SD_Data_Uint8(CONV_UINT8, (uint8_t)isMotionAnalysisFinish);

// 				/* SAM Data */
// 				for (int DevIdx = RH_SAGITAL; DevIdx < SUIT_MODULE_NUM; ++DevIdx) {
// 					uint8_t tUsage = RS_File.vec[DevIdx].usage;

// 					if (tUsage == 1) {
// 						switch (DevIdx) {
// 						case RH_SAGITAL:
// 							AppendSDData(RH_Sagittal, DevIdx);
// 							break;
// 						case LH_SAGITAL:
// 							AppendSDData(LH_Sagittal, DevIdx);
// 							break;
// 						case RK_SAGITAL:
// 							AppendSDData(RK_Sagittal, DevIdx);
// 							break;
// 						case LK_SAGITAL:
// 							AppendSDData(LK_Sagittal, DevIdx);
// 							break;
// 						default:
// 							break;
// 						}
// 					}
// 				}
// 			}

// 			if (isMotionAnalysisFinishedForDataSave == true) { // Post Processing 후
// 				if (isThirdSaveData) {
// 					// Save Gait Cycle Data
// 					if (thirdSaveDataCnt < FIXED_GAIT_SAMPLES) {
// 						Append_SD_Data_Float16(CONV_FLOAT16, meanResampledLeftHipAngles[thirdSaveDataCnt], DEG_ENC_CONSTANT);
// 						Append_SD_Data_Float16(CONV_FLOAT16, stdResampledLeftHipAngles[thirdSaveDataCnt], DEG_ENC_CONSTANT);

// 						Append_SD_Data_Float16(CONV_FLOAT16, meanResampledRightHipAngles[thirdSaveDataCnt], DEG_ENC_CONSTANT);
// 						Append_SD_Data_Float16(CONV_FLOAT16, stdResampledRightHipAngles[thirdSaveDataCnt], DEG_ENC_CONSTANT);

// 						Append_SD_Data_Float16(CONV_FLOAT16, meanResampledLeftHipTorques[thirdSaveDataCnt], CURRENT_CONSTANT);
// 						Append_SD_Data_Float16(CONV_FLOAT16, stdResampledLeftHipTorques[thirdSaveDataCnt], CURRENT_CONSTANT);

// 						Append_SD_Data_Float16(CONV_FLOAT16, meanResampledRightHipTorques[thirdSaveDataCnt], CURRENT_CONSTANT);
// 						Append_SD_Data_Float16(CONV_FLOAT16, stdResampledRightHipTorques[thirdSaveDataCnt], CURRENT_CONSTANT);
// 						thirdSaveDataCnt++;
// 					}

// 					if (thirdSaveDataCnt >= FIXED_GAIT_SAMPLES) {
// 						Append_SD_Data_Float16(CONV_FLOAT16, meanResampledLeftHipAngles[thirdSaveDataCnt], DEG_ENC_CONSTANT);
// 						Append_SD_Data_Float16(CONV_FLOAT16, stdResampledLeftHipAngles[thirdSaveDataCnt], DEG_ENC_CONSTANT);

// 						Append_SD_Data_Float16(CONV_FLOAT16, meanResampledRightHipAngles[thirdSaveDataCnt], DEG_ENC_CONSTANT);
// 						Append_SD_Data_Float16(CONV_FLOAT16, stdResampledRightHipAngles[thirdSaveDataCnt], DEG_ENC_CONSTANT);

// 						Append_SD_Data_Float16(CONV_FLOAT16, meanResampledLeftHipTorques[thirdSaveDataCnt], CURRENT_CONSTANT);
// 						Append_SD_Data_Float16(CONV_FLOAT16, stdResampledLeftHipTorques[thirdSaveDataCnt], CURRENT_CONSTANT);

// 						Append_SD_Data_Float16(CONV_FLOAT16, meanResampledRightHipTorques[thirdSaveDataCnt], CURRENT_CONSTANT);
// 						Append_SD_Data_Float16(CONV_FLOAT16, stdResampledRightHipTorques[thirdSaveDataCnt], CURRENT_CONSTANT);

// 						if (ThirdDataSwapCnt > 1000) {
// 							isThirdSaveData = false;
// 							isMotionAnalysisFinishedForDataSave = false;
// 							thirdSaveDataCnt = 0;
// 							ThirdDataSwapCnt = 0;
// 							dataSaveMode = DATA_SAVE_ABORT;
// 						}
// 						ThirdDataSwapCnt++;
// 					}
// 				}

// 				if (isSecondSaveData) {
// 					// Save Index Heel Strike[MAX_NUM_HEEL_EVENTS]
// 					float tempMaxVal = (numLeftHeelStrike > numRightHeelStrike) ? numLeftHeelStrike : numRightHeelStrike;
// 					if (secondSaveDataCnt < tempMaxVal) {
// 						Append_SD_Data_Uint32(CONV_UINT32, IndexLeftHeelStrikeCalibrated[secondSaveDataCnt]);
// 						Append_SD_Data_Uint32(CONV_UINT32, IndexRightHeelStrikeCalibrated[secondSaveDataCnt]);
// 						secondSaveDataCnt++;
// 					}

// 					if (secondSaveDataCnt >= tempMaxVal) {
// 						Append_SD_Data_Uint32(CONV_UINT32, IndexLeftHeelStrikeCalibrated[secondSaveDataCnt]);
// 						Append_SD_Data_Uint32(CONV_UINT32, IndexRightHeelStrikeCalibrated[secondSaveDataCnt]);

// 						if (SecondDataSwapCnt > 1000) {
// 							isSecondSaveData = false;
// 							isThirdSaveData = true;
// 							secondSaveDataCnt = 0;
// 							SecondDataSwapCnt = 0;
// 							dataSaveCnt = 0;
// 						}
// 						SecondDataSwapCnt++;
// 					}
// 				}

// 				if (isFirstSaveData) {
// 					Append_SD_Data_Float16(CONV_FLOAT16, finishPos, 65535/100);
// 					Append_SD_Data_Float16(CONV_FLOAT16, meanVelX, 1000);
// 					Append_SD_Data_Float16(CONV_FLOAT16, stdVelX, 1000);
// 					Append_SD_Data_Float16(CONV_FLOAT16, meanCadence, 100);
// 					Append_SD_Data_Float16(CONV_FLOAT16, stdCadence, 100);
// 					Append_SD_Data_Float16(CONV_FLOAT16, meanStepLengthLeft, 100);
// 					Append_SD_Data_Float16(CONV_FLOAT16, meanStepLengthRight, 100);
// 					Append_SD_Data_Float16(CONV_FLOAT16, meanStepLengthBoth, 100);
// 					Append_SD_Data_Float16(CONV_FLOAT16, meanStrideLengthBoth, 100);
// 					Append_SD_Data_Float16(CONV_FLOAT16, stdStrideLengthBoth, 100);
// 					Append_SD_Data_Float16(CONV_FLOAT16, LeftHipROMFlex_Improved, DEG_ENC_CONSTANT);
// 					Append_SD_Data_Float16(CONV_FLOAT16, LeftHipROMExt_Improved, DEG_ENC_CONSTANT);
// 					Append_SD_Data_Float16(CONV_FLOAT16, RightHipROMFlex_Improved, DEG_ENC_CONSTANT);
// 					Append_SD_Data_Float16(CONV_FLOAT16, RightHipROMExt_Improved, DEG_ENC_CONSTANT);
// 					// Append_SD_Data_Float16(CONV_FLOAT16, LeftHipMaxSpeed_Improved, VELDEG_ENC_CONSTANT);
// 					// Append_SD_Data_Float16(CONV_FLOAT16, RightHipMaxSpeed_Improved, VELDEG_ENC_CONSTANT);
// 					Append_SD_Data_Uint8(CONV_UINT8, numLeftHeelStrike);
// 					Append_SD_Data_Uint8(CONV_UINT8, numRightHeelStrike);
// 					// Append_SD_Data_Uint8(CONV_UINT8, numLeftToeOff);
// 					// Append_SD_Data_Uint8(CONV_UINT8, numRightToeOff);

// 					Append_SD_Data_Float16(CONV_FLOAT16, leftStancePhase, 100);
// 					Append_SD_Data_Float16(CONV_FLOAT16, leftSwingPhase, 100);
// 					Append_SD_Data_Float16(CONV_FLOAT16, rightStancePhase, 100);
// 					Append_SD_Data_Float16(CONV_FLOAT16, rightSwingPhase, 100);

// 					Append_SD_Data_Float16(CONV_FLOAT16, asymmetryStepLength, 100);
// 					Append_SD_Data_Float16(CONV_FLOAT16, asymmetryStancePhase, 100);
// 					Append_SD_Data_Float16(CONV_FLOAT16, asymmetrySwingPhase, 100);
// 					Append_SD_Data_Float16(CONV_FLOAT16, asymmetryHipAngle, 100);

// 					Append_SD_Data_Float16(CONV_FLOAT16, ResampledLeftHipROMFlex, DEG_ENC_CONSTANT);
// 					Append_SD_Data_Float16(CONV_FLOAT16, ResampledLeftHipROMExt, DEG_ENC_CONSTANT);
// 					Append_SD_Data_Float16(CONV_FLOAT16, ResampledRightHipROMFlex, DEG_ENC_CONSTANT);
// 					Append_SD_Data_Float16(CONV_FLOAT16, ResampledRightHipROMExt, DEG_ENC_CONSTANT);

// 					if (FirstDataSwapCnt > 1000) {
// 						isFirstSaveData = false;
// 						isSecondSaveData = true;
// 						FirstDataSwapCnt = 0;
// 						dataSaveCnt = 0;
// 					}
// 					FirstDataSwapCnt++;
// 				}
// 			}

// 			/* CRLF end line */
// 			sdSendDataToHex[hexDataCursor++] = '\r';
// 			sdSendDataToHex[hexDataCursor++] = '\n';

// 			_SD_DBuffered_Transmit(sdSendDataToHex, sizeof(sdSendDataToHex));

// 			dataSaveCnt++;
// 		} else if (dataSaveMode == DATA_SAVE_ABORT) {
// 			dataSaveCnt = 0;
// 			if(DOPC_GetTaskState(TASK_IDX_DATA_CTRL) == TASK_STATE_ENABLE)
// 				osSemaphoreRelease(sdio_sync_semaphore); // Data Ctrl Task Enable->Standby : DOPC_SetTaskState(TASK_IDX_DATA_CTRL, TASK_STATE_STANDBY)
// 		} else {
// 			dataSaveCnt = 0;
// 		}
// 	}
// }

// static void AppendSDData(SAM_Motion_Struct MotionData, int DevIdx)
// {
// 	/* Motion Data */
// 	Append_SD_Data_Float16(CONV_FLOAT16, MotionData.ThighSagittalAngle, DEG_ENC_CONSTANT);
// //	Append_SD_Data_Float16(CONV_FLOAT16, MotionData.ThighSagittalVelocity, VELDEG_ENC_CONSTANT);

// //	Append_SD_Data_Float16(CONV_FLOAT16, MotionData.PositionAct, DEG_ENC_CONSTANT);
// //	Append_SD_Data_Float16(CONV_FLOAT16, MotionData.EncoderVelocity, VELDEG_ENC_CONSTANT);

// //	Append_SD_Data_Float16(CONV_FLOAT16, MotionData.IMU_TVCFDeg_sagittal, DEG_ENC_CONSTANT);
// 	// Append_SD_Data_Float16(CONV_FLOAT16, MotionData.ThighSagittalNeutralPosture, DEG_ENC_CONSTANT);

// 	/* Actuator Data */
// //	Append_SD_Data_Float16(CONV_FLOAT16, MotionData.MotorRefCurrent, CURRENT_CONSTANT);
// 	Append_SD_Data_Float16(CONV_FLOAT16, MotionData.MotorActCurrent, CURRENT_CONSTANT);

// 	// Pvector Reference
// 	// Append_SD_Data_Float16(CONV_FLOAT16, MotionData.PvectorRef, DEG_ENC_CONSTANT);

// 	// Ivector Parameters
// 	// Append_SD_Data_Float16(CONV_FLOAT16, MotionData.IvectorEpsilon, I_VECTOR_EPSILON_CONSTANT);
// 	// Append_SD_Data_Float16(CONV_FLOAT16, MotionData.IvectorKp, I_VECTOR_KPKD_CONSTANT);
// 	// Append_SD_Data_Float16(CONV_FLOAT16, MotionData.IvectorLambda, I_VECTOR_LAMBDA_CONSTANT);

// 	/* IMU Auto Calibration Check */
// 	Append_SD_Data_Float16(CONV_FLOAT16, MotionData.accXGlobal, ACC_CONSTANT);
// 	Append_SD_Data_Float16(CONV_FLOAT16, MotionData.accYGlobal, ACC_CONSTANT);
// //	Append_SD_Data_Float16(CONV_FLOAT16, MotionData.accZGlobal, ACC_CONSTANT);

// //	Append_SD_Data_Float16(CONV_FLOAT16, MotionData.gyroXGlobal, GYRO_CONSTANT);
// //	Append_SD_Data_Float16(CONV_FLOAT16, MotionData.gyroYGlobal, GYRO_CONSTANT);
// //	Append_SD_Data_Float16(CONV_FLOAT16, MotionData.gyroZGlobal, GYRO_CONSTANT);

// 	/* TVCF Check */
// //	 Append_SD_Data_Float16(CONV_FLOAT16, MotionData.wcTVCFCalib, WC_CONSTANT);

// 	/* FSR Data */
// 	// Append_SD_Data_Uint16(CONV_UINT16, userCtrlObj[DevIdx].data.fsr_middleToe);
// 	// Append_SD_Data_Uint16(CONV_UINT16, userCtrlObj[DevIdx].data.fsr_bigToe);
// 	// Append_SD_Data_Uint16(CONV_UINT16, userCtrlObj[DevIdx].data.fsr_littleToe);
// 	// Append_SD_Data_Uint16(CONV_UINT16, userCtrlObj[DevIdx].data.fsr_heel);

// //	Append_SD_Data_Float16(CONV_FLOAT16, MotionData.MotorTemp, TEMP_CONSTANT);
// //	Append_SD_Data_Float16(CONV_FLOAT16, MotionData.MotorMCUTemp, TEMP_CONSTANT);

// 	/* Test Data */
// }

/* Data Storage Functions */
/* Data Storage For Battery Usage(2024.04.01) */
//static void SaveBatUsage(void)
//{
//	// For Battery Usage Time Check
//	if (dataSaveFinished == 0) {  // Battery Discharge ?
//		if (voltSampleIndex == 0 && oneTimeSave == 1) {
//			/* Data Conversion To String & Save Buffer */
//			memset(sdSendData, 0, sizeof(sdSendData));
//			// convert_res = snprintf((char*)sdSendData, sizeof(sdSendData), "%d; %.2f;\r\n", oneMinuteCnt, medianVolt);
//
//			/* Buffered Transmit to SD */
//			oneMinuteCnt++;
//			oneTimeSave = 0;
//			osSemaphoreRelease(sdio_sync_semaphore);    // release semaphore : start writing buffered data to SD card
//		}
//	}
//}

/* Key Function : SDIO Transmit with double buffer & swap(Switching) buffer algorithm */
static inline void _SD_DBuffered_Transmit(uint8_t *data, uint_fast16_t data_len) 
{
	cur_buf_pos = (sd_buf_cur == sd_buf_1) ? &sd_buf_1_pos : &sd_buf_2_pos;
	cur_buf_space = SWAP_SD_BUF_SIZE - *cur_buf_pos;

	// // 현재 버퍼의 남은 공간이 데이터 길이보다 작은 경우 바로 버퍼를 스왑
	// if (cur_buf_space < data_len) {
	//     // 새 버퍼로 스왑
	//     sd_buf_cur = (sd_buf_cur == sd_buf_1) ? sd_buf_2 : sd_buf_1;
	//     cur_buf_pos = (sd_buf_cur == sd_buf_1) ? &sd_buf_2_pos : &sd_buf_1_pos;
	//     *cur_buf_pos = 0; // 새 버퍼의 포지션 초기화

	//     // 새 버퍼에 전체 데이터 복사
	//     memcpy(sd_buf_cur, data, data_len);
	//     *cur_buf_pos = data_len; // 새 버퍼의 포지션 업데이트

	//     osSemaphoreRelease(sdio_sync_semaphore); // 세마포어 신호 발생 : 스왑 후 가득 찬 데이터 SDcard 전송을 위해
	// } else {
	//     // 현재 버퍼에 충분한 공간이 있을 경우
	//     memcpy(sd_buf_cur + *cur_buf_pos, data, data_len);
	//     *cur_buf_pos += data_len;
	// }

	if (cur_buf_space > data_len) {
		memcpy(sd_buf_cur + *cur_buf_pos, data, data_len);
		*cur_buf_pos += data_len;
	}else if(cur_buf_space == data_len){
		memcpy(sd_buf_cur + *cur_buf_pos, data, data_len);
		*cur_buf_pos += data_len;

		if (sd_buf_cur == sd_buf_1) {
			sd_buf_1_pos += cur_buf_space;
			sd_buf_cur = sd_buf_2;
			cur_buf_pos = &sd_buf_2_pos;
			sd_buf_2_pos = 0;
		} else {
			sd_buf_2_pos += cur_buf_space;
			sd_buf_cur = sd_buf_1;
			cur_buf_pos = &sd_buf_1_pos;
			sd_buf_1_pos = 0;
		}

		osSemaphoreRelease(sdio_sync_semaphore);							// release semaphore : start writing buffered data to SD card
	} else {
		memcpy(sd_buf_cur + *cur_buf_pos, data, cur_buf_space);
		uint_fast16_t remaining_data_len = data_len - cur_buf_space;

		if (sd_buf_cur == sd_buf_1) {
			sd_buf_1_pos += cur_buf_space;
			sd_buf_cur = sd_buf_2;
			cur_buf_pos = &sd_buf_2_pos;
			sd_buf_2_pos = 0;
		} else {
			sd_buf_2_pos += cur_buf_space;
			sd_buf_cur = sd_buf_1;
			cur_buf_pos = &sd_buf_1_pos;
			sd_buf_1_pos = 0;
		}

		memcpy(sd_buf_cur, data + cur_buf_space, remaining_data_len);
		*cur_buf_pos = remaining_data_len;

		osSemaphoreRelease(sdio_sync_semaphore);							// release semaphore : start writing buffered data to SD card
	}
}

static char Num2Str(uint8_t num)
{
	switch (num) {
	case 0:
		return '0';
	case 1:
		return '1';
	case 2:
		return '2';
	case 3:
		return '3';
	case 4:
		return '4';
	case 5:
		return '5';
	case 6:
		return '6';
	case 7:
		return '7';
	case 8:
		return '8';
	case 9:
		return '9';
	case 10:
		return 'A';
	case 11:
		return 'B';
	case 12:
		return 'C';
	case 13:
		return 'D';
	case 14:
		return 'E';
	case 15:
		return 'F';
	default:
		break;
	}
	return 0;
}

static void Set_RH_NeutralPosture(DOP_SDOArgs_t* t_req, DOP_SDOArgs_t* t_res)
{
	memcpy(&RH_Sagittal.ThighNeutralSagittalAngle, t_req->data, sizeof(RH_Sagittal.ThighNeutralSagittalAngle));

	t_res->dataSize = 0;
	t_res->status = DOP_SDO_SUCC;
}

static void Set_LH_NeutralPosture(DOP_SDOArgs_t* t_req, DOP_SDOArgs_t* t_res)
{
	memcpy(&LH_Sagittal.ThighNeutralSagittalAngle, t_req->data, sizeof(LH_Sagittal.ThighNeutralSagittalAngle));

	t_res->dataSize = 0;
	t_res->status = DOP_SDO_SUCC;
}

static void Set_RK_NeutralPosture(DOP_SDOArgs_t* t_req, DOP_SDOArgs_t* t_res)
{
	memcpy(&RK_Sagittal.ThighNeutralSagittalAngle, t_req->data, sizeof(RK_Sagittal.ThighNeutralSagittalAngle));

	t_res->dataSize = 0;
	t_res->status = DOP_SDO_SUCC;
}

static void Set_LK_NeutralPosture(DOP_SDOArgs_t* t_req, DOP_SDOArgs_t* t_res)
{
	memcpy(&LK_Sagittal.ThighNeutralSagittalAngle, t_req->data, sizeof(LK_Sagittal.ThighNeutralSagittalAngle));

	t_res->dataSize = 0;
	t_res->status = DOP_SDO_SUCC;
}

static void Set_RH_P_Vector_Duration_Completed(DOP_SDOArgs_t* t_req, DOP_SDOArgs_t* t_res)
{
	memcpy(&STS_P_Vector_Duration_Completed_RH, t_req->data, sizeof(STS_P_Vector_Duration_Completed_RH));

	t_res->dataSize = 0;
	t_res->status = DOP_SDO_SUCC;
}

static void Set_LH_P_Vector_Duration_Completed(DOP_SDOArgs_t* t_req, DOP_SDOArgs_t* t_res)
{
	memcpy(&STS_P_Vector_Duration_Completed_LH, t_req->data, sizeof(STS_P_Vector_Duration_Completed_LH));

	t_res->dataSize = 0;
	t_res->status = DOP_SDO_SUCC;
}

static void Set_RK_P_Vector_Duration_Completed(DOP_SDOArgs_t* t_req, DOP_SDOArgs_t* t_res)
{
	memcpy(&STS_P_Vector_Duration_Completed_RK, t_req->data, sizeof(STS_P_Vector_Duration_Completed_RK));

	t_res->dataSize = 0;
	t_res->status = DOP_SDO_SUCC;
}

static void Set_LK_P_Vector_Duration_Completed(DOP_SDOArgs_t* t_req, DOP_SDOArgs_t* t_res)
{
	memcpy(&STS_P_Vector_Duration_Completed_LK, t_req->data, sizeof(STS_P_Vector_Duration_Completed_LK));

	t_res->dataSize = 0;
	t_res->status = DOP_SDO_SUCC;
}

static void Append_SD_Data_Float16(uint8_t t_size, float t_data, float conversion_constant) // for float
{
	int16_t conv_data = 0;
	conv_data = (int16_t)(t_data * conversion_constant);

	if (hexDataCursor + t_size - 1 < HEX_BUF_SIZE) {
		sdSendDataToHex[hexDataCursor++]   = Num2Str((conv_data & 0xF000) >> 12);
		sdSendDataToHex[hexDataCursor++]   = Num2Str((conv_data & 0x0F00) >> 8);
		sdSendDataToHex[hexDataCursor++]   = Num2Str((conv_data & 0x00F0) >> 4);
		sdSendDataToHex[hexDataCursor++]   = Num2Str((conv_data & 0x000F));
	}
}

static void Append_SD_Data_Uint8(uint8_t t_size, uint8_t t_data)
{
	if (hexDataCursor + t_size - 1 < HEX_BUF_SIZE) {
		sdSendDataToHex[hexDataCursor++]   = Num2Str((t_data & 0xF0) >> 4);
		sdSendDataToHex[hexDataCursor++]   = Num2Str(t_data & 0x0F);
	}
}

static void Append_SD_Data_Uint16(uint8_t t_size, uint16_t t_data) // for uint16
{
	if (hexDataCursor + t_size - 1 < HEX_BUF_SIZE) {
		sdSendDataToHex[hexDataCursor++]   = Num2Str((t_data & 0xF000) >> 12);
		sdSendDataToHex[hexDataCursor++]   = Num2Str((t_data & 0x0F00) >> 8);
		sdSendDataToHex[hexDataCursor++]   = Num2Str((t_data & 0x00F0) >> 4);
		sdSendDataToHex[hexDataCursor++]   = Num2Str((t_data & 0x000F));
	}
}

static void Append_SD_Data_Uint32(uint8_t t_size, uint32_t t_data) // for uint32
{
	if (hexDataCursor + t_size - 1 < HEX_BUF_SIZE) {
		sdSendDataToHex[hexDataCursor++]   = Num2Str((t_data & 0xF0000000) >> 28);
		sdSendDataToHex[hexDataCursor++]   = Num2Str((t_data & 0x0F000000) >> 24);
		sdSendDataToHex[hexDataCursor++]   = Num2Str((t_data & 0x00F00000) >> 20);
		sdSendDataToHex[hexDataCursor++]   = Num2Str((t_data & 0x000F0000) >> 16);
		sdSendDataToHex[hexDataCursor++]   = Num2Str((t_data & 0x0000F000) >> 12);
		sdSendDataToHex[hexDataCursor++]   = Num2Str((t_data & 0x00000F00) >> 8);
		sdSendDataToHex[hexDataCursor++]   = Num2Str((t_data & 0x000000F0) >> 4);
		sdSendDataToHex[hexDataCursor++]   = Num2Str((t_data & 0x0000000F));
	}
}

static void Append_SD_Data_Uint64(uint8_t t_size, uint64_t t_data) // for uint64
{
	if (hexDataCursor + t_size - 1 < HEX_BUF_SIZE) {
		sdSendDataToHex[hexDataCursor++]   = Num2Str((t_data & 0xF000000000000000) >> 60);
		sdSendDataToHex[hexDataCursor++]   = Num2Str((t_data & 0x0F00000000000000) >> 56);
		sdSendDataToHex[hexDataCursor++]   = Num2Str((t_data & 0x00F0000000000000) >> 52);
		sdSendDataToHex[hexDataCursor++]   = Num2Str((t_data & 0x000F000000000000) >> 48);
		sdSendDataToHex[hexDataCursor++]   = Num2Str((t_data & 0x0000F00000000000) >> 44);
		sdSendDataToHex[hexDataCursor++]   = Num2Str((t_data & 0x00000F0000000000) >> 40);
		sdSendDataToHex[hexDataCursor++]   = Num2Str((t_data & 0x000000F000000000) >> 36);
		sdSendDataToHex[hexDataCursor++]   = Num2Str((t_data & 0x0000000F00000000) >> 32);
		sdSendDataToHex[hexDataCursor++]   = Num2Str((t_data & 0x0000000F00000000) >> 28);
		sdSendDataToHex[hexDataCursor++]   = Num2Str((t_data & 0x0000000F00000000) >> 24);
		sdSendDataToHex[hexDataCursor++]   = Num2Str((t_data & 0x0000000F00000000) >> 20);
		sdSendDataToHex[hexDataCursor++]   = Num2Str((t_data & 0x0000000F00000000) >> 16);
		sdSendDataToHex[hexDataCursor++]   = Num2Str((t_data & 0x0000000F00000000) >> 12);
		sdSendDataToHex[hexDataCursor++]   = Num2Str((t_data & 0x0000000F00000000) >> 8);
		sdSendDataToHex[hexDataCursor++]   = Num2Str((t_data & 0x0000000F00000000) >> 4);
		sdSendDataToHex[hexDataCursor++]   = Num2Str((t_data & 0x0000000F00000000));
	}
}

/* --------------------- SDO CALLBACK --------------------- */
/*--------------------------- For KWUniv ---------------------------*/
static void DetectConsecutiveAckSiganl(void) 
{
	if (RK_Sagittal.ackSignal == lastAckSignal) 
	{
		sameSignalCnt++;
		if (sameSignalCnt >= 2000)
		{
			extensionBoardEnable = 0;
			sameSignalCnt = 0;
		}
	} 
	else 
	{
		sameSignalCnt = 0;
	}
	lastAckSignal = RK_Sagittal.ackSignal;
}

static void SettingSendDataFromCMtoEXT_1NE(void)
{
	// RH = 2 //
	uint8_t DevIdxRH = 2;
	kwObj.thighTheta_RH = GetDevDataSet(DevIdxRH)->thighAngleDeg;
	kwObj.theta_RH = GetDevDataSet(DevIdxRH)->incActualPosDeg;
	kwObj.accX_RH = GetDevDataSet(DevIdxRH)->accXCalib;
	kwObj.accY_RH = GetDevDataSet(DevIdxRH)->accYCalib;
	kwObj.gyrZ_RH = GetDevDataSet(DevIdxRH)->gyrZCalib;

	// LH = 3 //
	uint8_t DevIdxLH = 3;
	kwObj.thighTheta_LH = GetDevDataSet(DevIdxLH)->thighAngleDeg;
	kwObj.theta_LH = GetDevDataSet(DevIdxLH)->incActualPosDeg;
	kwObj.accX_LH = GetDevDataSet(DevIdxLH)->accXCalib;
	kwObj.accY_LH = GetDevDataSet(DevIdxLH)->accYCalib;
	kwObj.gyrZ_LH = GetDevDataSet(DevIdxLH)->gyrZCalib;

	// CM //
	kwObj.assist_level = (int16_t)(assistForcePctg * 10); // 0.1 단위 0~1.0
}

static void Set_ExtensionBoardEnable(DOP_SDOArgs_t* t_req, DOP_SDOArgs_t* t_res)
{
	// memcpy(&isExtBoardConnected, t_req->data, sizeof(isExtBoardConnected));

	isExtBoardConnected = 1;
	t_res->dataSize = 0;
	t_res->status = DOP_SDO_SUCC;
}

static void Set_ExtensionBoardDisable(DOP_SDOArgs_t* t_req, DOP_SDOArgs_t* t_res)
{
	// memcpy(&isExtBoardConnected, t_req->data, sizeof(isExtBoardConnected));

	isExtBoardConnected = 0;
	extensionBoardEnable = 0;
	extension_start = 0;
	t_res->dataSize = 0;
	t_res->status = DOP_SDO_SUCC;
}

/*-------------------------------------------------------------------*/



#endif /* SUIT_MINICM_ENABLED */
