/*
 * AS_RiskMngt_Hdlr.c
 *
 *  Created on: Aug 30, 2024
 *      Author: Angelrobotics
 */

#include "AS_RiskMngt_Hdlr.h"

#ifdef SUIT_MINICM_ENABLED

/**
 *-----------------------------------------------------------
 *              TYPE DEFINITIONS AND ENUMERATIONS
 *-----------------------------------------------------------
 * @brief Enumerated types and structures central to this module.
 */



/**
 *------------------------------------------------------------
 *                      GLOBAL VARIABLES
 *------------------------------------------------------------
 * @brief Variables accessible throughout the application.
 */

TaskObj_t RiskMngtTask;
uint32_t RiskMngtloopcnt;

FaultArrange_t RMFlag[FAULT_QUEUE_SIZE_MAX];
uint8_t RMFlag_index = 0;
IOIF_LED24chCtrl_t RM_error_led_ctrl = OFF;

bool audio_check = false;
bool MD_recovery_flag = false;
bool rm_power_off = false;
bool isFaultOccurred = false;

extern SUIT_AudioState_t SuitAudioState;
/**
 *------------------------------------------------------------
 *                      STATIC VARIABLES
 *------------------------------------------------------------
 * @brief Variables local to this module.
 */



/**
 *------------------------------------------------------------
 *                 STATIC FUNCTION PROTOTYPES
 *------------------------------------------------------------
 * @brief Static Function prototypes for this module.
 */

/* -------------------- STATE FUNCTION -------------------- */
static void StateStandby_Ent(void);
static void StateStandby_Run(void);
static void StateEnable_Ent(void);
static void StateEnable_Run(void);
static void StateEnable_Ext(void);
static void StateError_Ent(void);
static void StateError_Run(void);
static void StateError_Ext(void);

/* ----------------------- FUNCTION ----------------------- */
static void HandleInitFault(void);
static bool RunSenarioForRMISI(void);

/**
 *------------------------------------------------------------
 *                      PUBLIC FUNCTIONS
 *------------------------------------------------------------
 * @brief Functions that interface with this module.
 */

/* ------------------------- MAIN ------------------------- */
void InitRiskMngtHdlr(void)
{
	/* Init Task */
	InitTask(&RiskMngtTask);
	DOPC_AssignTaskID(&RiskMngtTask, TASK_IDX_RISKMNGT_HDLR);

	/* State Definition */
	TASK_CREATE_STATE(&RiskMngtTask, TASK_STATE_OFF,     NULL,     		   NULL,            NULL,               false);
	TASK_CREATE_STATE(&RiskMngtTask, TASK_STATE_STANDBY, StateStandby_Ent, StateStandby_Run,NULL,               true);
	TASK_CREATE_STATE(&RiskMngtTask, TASK_STATE_ENABLE,  StateEnable_Ent,  StateEnable_Run, StateEnable_Ext,    false);
	TASK_CREATE_STATE(&RiskMngtTask, TASK_STATE_ERROR,   StateError_Ent,   StateError_Run,  StateError_Ext,     false);

	/* Fault Task Queue Initialization */
	FaultTaskQueueInit();
}

void RunRiskMngtHdlr(void)
{
	RunTask(&RiskMngtTask);
}


/* ----------------------- FUNCTION ----------------------- */
void FaultIDRegister(void* param)
{
	FaultArrange_t* faultParam = (FaultArrange_t*)param;

	if(RMFlag_index < 64)
	{
		RMFlag[RMFlag_index].category = faultParam->category;
		RMFlag[RMFlag_index].id = faultParam->id;
		RMFlag_index++;

		isFaultOccurred = true;
	} else
	{
		//Todo: queue 관리랑 연동,,,,
		RMFlag_index = 0;
	}
}


/**
 *------------------------------------------------------------
 *                      STATIC FUNCTIONS
 *------------------------------------------------------------
 * @brief Functions intended for internal use within this module.
 */

/* -------------------- STATE FUNCTION -------------------- */
static void StateStandby_Ent(void)
{

}

static void StateStandby_Run(void)
{
	uint8_t t_wholeBodyCtrlState = DOPC_GetTaskState(TASK_IDX_WHOLE_BODY_CTRL);

	FaultTaskRun(); //for init fault flag on

	if (t_wholeBodyCtrlState == TASK_STATE_ENABLE)
		StateTransition(&RiskMngtTask.stateMachine, TASK_STATE_ENABLE);	// robot FSM이 돌려면 whole body enable이 필수,,,
}

static void StateEnable_Ent(void)
{
	RiskMngtloopcnt = 0;
}

static void StateEnable_Run(void)
{
	FaultTaskRun();

	if (FSMMngrObj.state_curr == 61 || FSMMngrObj.state_curr == 62 ||FSMMngrObj.state_curr == 63 )
		StateTransition(&RiskMngtTask.stateMachine, TASK_STATE_ERROR);

	if (isFaultOccurred == true)
		StateTransition(&RiskMngtTask.stateMachine, TASK_STATE_ERROR);


	RiskMngtloopcnt++;
}

static void StateEnable_Ext(void)
{

}

static void StateError_Ent(void)
{
	IOIF_LED24chAll(OFF, 0x00);
	audio_check = false;
}

static void StateError_Run(void)
{	
	static uint8_t once = 0;

	if (once == 0) {
		HandleInitFault();
		once = 1;
	}

	if (RunSenarioForRMISI() == true) {
		isFaultOccurred = false;
		Flush_ISI();
		StateTransition(&RiskMngtTask.stateMachine, TASK_STATE_ENABLE);
	}

}

static void StateError_Ext(void)
{
	UpdateLED();
}


/* ----------------------- FUNCTION ----------------------- */
static void HandleInitFault(void)
{
	if (FSMMngrObj.state_curr == 61 || FSMMngrObj.state_curr == 62)
	{
		IOIF_LED24chError(ON, LED_NA, RED, 0x50);
		Run_Audio_Action(AUDIO_ID_25);

	} else if (FSMMngrObj.state_curr == 63)
	{
		IOIF_LED24chError(ON, LED_NA, RED, 0x50);
		//Todo : BLE 메세지
	}
}


static bool RunSenarioForRMISI(void)
{
	if (rm_vectors[RM1] == 1 )
	{
		RM_error_led_ctrl = ON;
		Run_Audio_Action(AUDIO_ID_26);
		if(SuitAudioState.latest_played_audio_id == AUDIO_ID_26) rm_power_off = true;

	} else if (rm_vectors[RM2] == 1)
	{
		RM_error_led_ctrl = BLINK;
		Run_Audio_Action(AUDIO_ID_27);
		audio_check = true;

	} else if (rm_vectors[RM3] == 1)
	{
		RM_error_led_ctrl = ON;
		Run_Audio_Action(AUDIO_ID_28);
		if(SuitAudioState.latest_played_audio_id == AUDIO_ID_28) rm_power_off = true;

	} else if (rm_vectors[RM4] == 1)
	{
		RM_error_led_ctrl = ON;
		Run_Audio_Action(AUDIO_ID_29);
		audio_check = true;

	} else if (rm_vectors[RM5] == 1 || rm_vectors[RM6] == 1)
	{
		static uint8_t audio_loop = 0;

		RM_error_led_ctrl = ON;
		if (audio_loop == 0)
			{
			Run_Audio_Action(AUDIO_ID_30);
			audio_loop = 1;
			}

		if(SuitAudioState.latest_played_audio_id == AUDIO_ID_30)
		{
			if(rm_vectors[RM6] == 1)
			{
				rm_vectors[RM6] = 0;
				Run_Audio_Action(AUDIO_ID_34); //Todo: Pop sound
			}

			SuitAudioState.latest_played_audio_id = AUDIO_ID_INVALID; //id 초기화 필요
			rm_vectors[RM5] = 0;
			rm_vectors[RM8] = 1;
			MD_recovery_flag = true;
			audio_check = false; // ISI flush 없이 함수 재진입

			audio_loop = 0;
		}

	} else if (rm_vectors[RM7] == 1)
	{
		RM_error_led_ctrl = BLINK;
		Run_Audio_Action(AUDIO_ID_33);
		audio_check = true;

	} else if (rm_vectors[RM8] == 1)
	{

		MD_recovery_flag = true;

//		if ()
//		{
//			IOIF_LED24chError(OFF, LED_NA, RED, 0x00);
//			Run_Audio_Action(AUDIO_ID_31);
//
//		} else if ()
//		{
//			//rm flag 기록
//			Run_Audio_Action(AUDIO_ID_32);
//			if(SuitAudioState.latest_played_audio_id == AUDIO_ID_32) IOIF_SYS_PwrOff();
//		}
		audio_check = true;
	}

	return audio_check;
}



#endif /* SUIT_MINICM_ENABLED */
