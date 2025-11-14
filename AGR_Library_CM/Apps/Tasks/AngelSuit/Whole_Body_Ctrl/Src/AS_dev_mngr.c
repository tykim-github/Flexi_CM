

#include "AS_dev_mngr.h"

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

extern int Check_FD_CAN_COMMU_RX(uint8_t* t_byte_arr, uint8_t MD_nodeID);

DOPI_SDOMsg_t sdo_msg;
DOPI_PDOMsg_t pdo_msg;
//AS_CtrlObj_t userCtrlObj[DEV_IDX_MD16];
AS_CtrlObj_t userCtrlObj[AS_DEV_IDX_MAX];
/*RM*/
FaultMD_t mdErrorBit[RM_MD_ERROR_ARRAY];
bool md_error_flag = false;

uint32_t total_error_code;
uint32_t p_total_error_code;

/* [MD->MiniCM] Raw Data version */
// RH //
float widmDegFinal_RH = 0;
float widmVelFinal_RH = 0;

// LH //
float widmDegFinal_LH = 0;
float widmVelFinal_LH = 0;

// RK //
float widmDegFinal_RK = 0;
float widmVelFinal_RK = 0;
float widmGyrZ_RK = 0;
float widmDegINC_RK = 0;
float widmVelINC_RK = 0;

// LK //
float widmDegFinal_LK = 0;
float widmVelFinal_LK = 0;
float widmGyrZ_LK = 0;
float widmDegINC_LK = 0;
float widmVelINC_LK = 0;

// Current Ref, Cur
float CurrentRef_RH = 0;
float CurrentRef_LH = 0;
float CurrentRef_RK = 0;
float CurrentRef_LK = 0;

float CurrentAct_RH = 0;
float CurrentAct_LH = 0;
float CurrentAct_RK = 0;
float CurrentAct_LK = 0;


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

static void SetRoutine(AS_TaskData_t* taskObj, uint8_t routine_id);
static void ClearRoutine(AS_TaskData_t* taskObj, uint8_t routine_id);

static void SetMDRoutines(int DevIdx);
static void StandbyStates(int DevIdx);
static void EnableStates(int DevIdx);
static void OffStates(int DevIdx);

static void SetupDOD(AS_CtrlObj_t* obj);
static int AS_FDCAN_CB(uint16_t wasp_id, uint8_t* rx_data);

/*RM*/
static bool ParsingMDErrorCode(uint8_t device_id, FaultLocationMD_t md_task, uint32_t error_bit);


/**
 *------------------------------------------------------------
 *                      PUBLIC FUNCTIONS
 *------------------------------------------------------------
 * @brief Functions that interface with this module.
 */

/**
 * @brief Initialize Motor Driver Object(CTRLObj) and FDCAN communication
 */
void InitFDCANDevMngr(void)
{
	static uint8_t isDevInit = 0;

	if (isDevInit == 0) {
		/* FDCAN Init */
		IOIF_InitFDCAN1(NODE_ID_CM);
		IOIF_InitFDCAN2(NODE_ID_CM);

    	/* Allocate RX Callback*/
		IOIF_SetFDCANRxCB(IOIF_FDCAN1, IOIF_FDCAN_RXFIFO0CALLBACK, AS_FDCAN_CB);
		IOIF_SetFDCANRxCB(IOIF_FDCAN2, IOIF_FDCAN_RXFIFO0CALLBACK, AS_FDCAN_CB);

		/* Driver Init */
		for (int DevIdx = DEV_IDX_MD1; DevIdx < DEV_IDX_MD16; DevIdx++) {
			uint8_t tUsage = RS_File.vec[DevIdx].usage;
			
			if (tUsage == 1) {
				uint16_t tempNodeID = RS_File.vec[DevIdx].FDCAN_ID;
				uint8_t  tempFDCANCH = RS_File.vec[DevIdx].FDCAN_CH;

				AS_FDCAN_TxFncPtr txfnc = NULL;

				if (tempFDCANCH == 1) {
					txfnc = IOIF_TransmitFDCAN1;
				} else if (tempFDCANCH == 2) {
					txfnc = IOIF_TransmitFDCAN2;
				} else {
					//error handler
				}

				userCtrlObj[DevIdx].sdo_tx_id = SDO | (NODE_ID_CM << 4) | tempNodeID;
				userCtrlObj[DevIdx].pdo_tx_id = PDO | (NODE_ID_CM << 4) | tempNodeID;
				userCtrlObj[DevIdx].tx_fnc = txfnc;

				memset(&userCtrlObj[DevIdx].data, 0, sizeof(userCtrlObj[DevIdx].data));
				DOPI_InitDevObj(&userCtrlObj[DevIdx].devObj, tempNodeID);
				SetupDOD(&userCtrlObj[DevIdx]);
			}
		}

		isDevInit = 1;
	}
}
/* For SUIT Data Collection */
/*void SendAuxInput(int DevIdx, float motorAuxIn, float assistPctg)
{
	DOPI_SDOUnit_t sdoUnit;
	DOPI_ClearSDO(&sdo_msg);

	userCtrlObj[DevIdx].data.motor_auxiliary_input = motorAuxIn * assistPctg;
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_LOWLEVEL, SDO_ID_LOWLEVEL_SET_AUX_INPUT, SDO_REQU, 1);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	TxSDO(DevIdx);
}

void Send_F_Vector(int DevIdx, uint8_t modeIdx, int16_t TauMax, uint16_t delay)
{
	DOPI_SDOUnit_t sdoUnit;
	DOPI_ClearSDO(&sdo_msg);

	userCtrlObj[DevIdx].data.ModeIdx = modeIdx;
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_F_VECTOR_MODE_IDX, SDO_REQU, 1);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	userCtrlObj[DevIdx].data.TauMax = TauMax * assistForcePctg;
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_F_VECTOR_TMAX, SDO_REQU, 1);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	userCtrlObj[DevIdx].data.Delay = delay;
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_F_VECTOR_DELAY, SDO_REQU, 1);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	TxSDO(DevIdx);
}*/

/*******************************************************************/
void AllDevOffStates(void)
{
	for (int DevIdx = DEV_IDX_MD1; DevIdx < DEV_IDX_MD16; DevIdx++) {
		if (RS_File.vec[DevIdx].usage == 1) {
			OffStates(DevIdx);
		}
	}
}

void AllDevStandbyStates(void)
{
	for (int DevIdx = DEV_IDX_MD1; DevIdx < DEV_IDX_MD16; DevIdx++) {
		if (RS_File.vec[DevIdx].usage == 1) {
			StandbyStates(DevIdx);
		}
	}
}

bool DevStandbyStates(int DevIdx)
{
	bool res = false;

	if (RS_File.vec[DevIdx].usage == 1){
		StandbyStates(DevIdx);
		res = true;
	}
	else	return res;
}

void AllDevEnableStates(void)
{
	for (int DevIdx = DEV_IDX_MD1; DevIdx < DEV_IDX_MD16; DevIdx++) {
		if (RS_File.vec[DevIdx].usage == 1) {
			SetDevTaskState(DevIdx);
		}
	}
}

void AllDevEnableStates_1NE(void)
{
	for (int DevIdx = DEV_IDX_MD1; DevIdx < DEV_IDX_MD16; DevIdx++) {
		if (RS_File.vec[DevIdx].usage == 1) {
			if (DevIdx == EXPANSION_BOARD_DEV_IDX) {					// 1NE set the NODEID of expansion board as 10;
				SetDevTaskState_expVer(DevIdx);
			}
			else {
				SetDevTaskState(DevIdx);
			}
		}
	}
}

void AllDevSetRoutines(void)
{
	for (int DevIdx = DEV_IDX_MD1; DevIdx < DEV_IDX_MD16; DevIdx++) {
		if (RS_File.vec[DevIdx].usage == 1) {
			SetDevRoutine(DevIdx);
		}
	}
}

void AllDevSetRoutines_1NE(void)
{
	for (int DevIdx = DEV_IDX_MD1; DevIdx < DEV_IDX_MD16; DevIdx++) {
		if (RS_File.vec[DevIdx].usage == 1) {
			if (DevIdx == EXPANSION_BOARD_DEV_IDX) {					// 1NE set the NODEID of expansion board as 10;
				SetDevRoutine_expVer(DevIdx);
			}
			else {
				SetDevRoutine(DevIdx);
			}
		}
	}
}

void AllDevSetJointLimitRoutine(void)
{
	for (int DevIdx = DEV_IDX_MD1; DevIdx < DEV_IDX_MD16; DevIdx++) {
		if (RS_File.vec[DevIdx].usage == 1 && DevIdx != EXPANSION_BOARD_DEV_IDX) {
			SetDevJointLimitRoutine(DevIdx);
		}
	}
}

void AllDevClearJointLimitRoutine(void)
{
	for (int DevIdx = DEV_IDX_MD1; DevIdx < DEV_IDX_MD16; DevIdx++) {
		if (RS_File.vec[DevIdx].usage == 1 && DevIdx != EXPANSION_BOARD_DEV_IDX) {
			ClearDevJointLimitRoutine(DevIdx);
		}
	}
}

void AllSetDevPDO(void)
{
	for (int DevIdx = DEV_IDX_MD1; DevIdx < DEV_IDX_MD16; DevIdx++) {
		if (RS_File.vec[DevIdx].usage == 1) {
			SetDevPDO(DevIdx);
		}
	}
}

void AllSetDevPDO_1NE(void)
{
	for (int DevIdx = DEV_IDX_MD1; DevIdx < DEV_IDX_MD16; DevIdx++) {
		if (RS_File.vec[DevIdx].usage == 1) {
			if (DevIdx == EXPANSION_BOARD_DEV_IDX) {					// 1NE set the NODEID of expansion board as 10;
				SetDevPDO_expVer(DevIdx);
			}
			else {
				SetDevPDO(DevIdx);
			}
		}
	}
}

void AllSyncPDOData(void)
{
	for (int DevIdx = DEV_IDX_MD1; DevIdx < DEV_IDX_MD16; DevIdx++) {
		if (RS_File.vec[DevIdx].usage == 1) {
			Send_PDO_Nothing(DevIdx);
		}
	}
}

void AllSetManuPDO(void)
{
	for (int DevIdx = DEV_IDX_MD1; DevIdx < DEV_IDX_MD16; DevIdx++) {
		if (RS_File.vec[DevIdx].usage == 1) {
			SetManuPDO(DevIdx);
		}
	}
}

void AllSetDevPDO_MANU(void)
{
	for (int DevIdx = DEV_IDX_MD1; DevIdx < DEV_IDX_MD16; DevIdx++) {
		if (RS_File.vec[DevIdx].usage == 1) {
			SetDevPDO(DevIdx);
		}
	}
}


AS_DevData_t* GetDevDataSet(int DevIdx)
{
    return &userCtrlObj[DevIdx].data;
}

/* For SUIT Data Collection */
void SetDevPDO(int DevIdx)
{
 	DOPI_SDOUnit_t sdoUnit;
 	DOPI_ClearSDO(&sdo_msg);

	/*(1) Set MSG PDO */
 	static uint8_t PDOList[30] = {
								  /* Actuator Data */
 								  TASK_ID_LOWLEVEL, PDO_ID_LOWLEVEL_TOTAL_CURRENT_INPUT,
								  TASK_ID_LOWLEVEL, PDO_ID_LOWLEVEL_CURRENT_OUTPUT,

								  /* Motion Data */
								  TASK_ID_MIDLEVEL, PDO_ID_MIDLEVEL_REF_POSITION,
								  TASK_ID_MIDLEVEL, PDO_ID_MIDLEVEL_F_VECTOR_INPUT,

								  TASK_ID_GAIT, PDO_ID_GAIT_THIGH_ANGLE_DEG,
								  TASK_ID_GAIT, PDO_ID_GAIT_THIGH_VEL_DEG,

								  TASK_ID_GAIT, PDO_ID_GAIT_INC_POS_DEG,
								  TASK_ID_GAIT, PDO_ID_GAIT_INC_VEL_DEG,

								  /* Acc & Gyro Axis Data */
								  TASK_ID_GAIT, PDO_ID_GAIT_ACC_X_GLOBAL,
								  TASK_ID_GAIT, PDO_ID_GAIT_ACC_Y_GLOBAL,
								//   TASK_ID_GAIT, PDO_ID_GAIT_ACC_Z_GLOBAL,

								//   TASK_ID_GAIT, PDO_ID_GAIT_GYR_X_GLOBAL,
								//   TASK_ID_GAIT, PDO_ID_GAIT_GYR_Y_GLOBAL,
								  TASK_ID_GAIT, PDO_ID_GAIT_GYR_Z_GLOBAL,

								  TASK_ID_GAIT, PDO_ID_GAIT_ACC_X_CALIB,
								  TASK_ID_GAIT, PDO_ID_GAIT_ACC_Y_CALIB,
								  TASK_ID_GAIT, PDO_ID_GAIT_GYR_Z_CALIB,

								//   TASK_ID_GAIT, PDO_ID_GAIT_IMU_TVCF_ROLL,
								  TASK_ID_GAIT, PDO_ID_GAIT_IMU_TVCF_PITCH,
								//   TASK_ID_GAIT, PDO_ID_GAIT_IMU_TVCF_YAW,
 								};

 	memcpy(userCtrlObj[DevIdx].data.pdo_list, PDOList, sizeof(PDOList));
 	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MSG, SDO_ID_MSG_PDO_LIST, SDO_REQU, sizeof(PDOList)/2);
 	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

 	TxSDO(DevIdx);
}

/* For SUIT Data Collection */
void SetManuPDO(int DevIdx)
{
 	DOPI_SDOUnit_t sdoUnit;
 	DOPI_ClearSDO(&sdo_msg);

	/*(1) Set MSG PDO */
 	static uint8_t PDOList[18] = {
								  /* Actuator Data */
 			TASK_ID_GAIT, PDO_ID_GAIT_ACC_MEAN_VALUE,
			TASK_ID_GAIT, PDO_ID_GAIT_GYRO_SCALING,
			TASK_ID_GAIT, PDO_ID_GAIT_GYRO_BIAS,
			TASK_ID_LOWLEVEL, PDO_ID_LOWLEVEL_POSITION,
			TASK_ID_MIDLEVEL, PDO_ID_MIDLEVEL_ABSENCODER1_POSITION,
			TASK_ID_MIDLEVEL, PDO_ID_MIDLEVEL_ABSENCODER2_POSITION,
			TASK_ID_LOWLEVEL, PDO_ID_LOWLEVEL_ACTUAL_VOLTAGE,
			TASK_ID_LOWLEVEL, PDO_ID_LOWLEVEL_ACTUAL_CURRENT,
			TASK_ID_EXTDEV, PDO_ID_EXTDEV_NTC_MOTOR_TEMP
 								};
 	memcpy(userCtrlObj[DevIdx].data.pdo_list, PDOList, sizeof(PDOList));
 	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MSG, SDO_ID_MSG_PDO_LIST, SDO_REQU, sizeof(PDOList)/2);
 	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

 	TxSDO(DevIdx);
}

void SetManu2PDO(int DevIdx)
{
 	DOPI_SDOUnit_t sdoUnit;
 	DOPI_ClearSDO(&sdo_msg);

	/*(1) Set MSG PDO */
 	static uint8_t PDOList[6] = {
								  /* Actuator Data */
			TASK_ID_MIDLEVEL, PDO_ID_MIDLEVEL_ABSENCODER1_VELOCITY,
			TASK_ID_MIDLEVEL, PDO_ID_MIDLEVEL_ABSENCODER2_VELOCITY,
			TASK_ID_MIDLEVEL, PDO_ID_MIDLEVEL_ACTUAL_VELOCITY_RAW,


 								};
 	memcpy(userCtrlObj[DevIdx].data.pdo_list, PDOList, sizeof(PDOList));
 	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MSG, SDO_ID_MSG_PDO_LIST, SDO_REQU, sizeof(PDOList)/2);
 	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

 	TxSDO(DevIdx);
}

void SetSerialSDO(int DevIdx)
{
 	DOPI_SDOUnit_t sdoUnit;
 	DOPI_ClearSDO(&sdo_msg);

	/*(1) Set MSG PDO */
 	static uint8_t SDOList[6] = {
								  /* Actuator Data */
 			TASK_ID_BLE_COMM_HDLR, SDO_ID_BLE_COMM_HDLR_SERIAL_1,
			TASK_ID_BLE_COMM_HDLR, SDO_ID_BLE_COMM_HDLR_SERIAL_2,
			TASK_ID_BLE_COMM_HDLR, SDO_ID_BLE_COMM_HDLR_SERIAL_3,

 								};
 	memcpy(userCtrlObj[DevIdx].data.sdo_list, SDOList, sizeof(SDOList));
 	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MSG, SDO_ID_MSG_SDO_LIST, SDO_REQU, sizeof(SDOList)/2);
 	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

 	TxSDO(DevIdx);
}

void SetVersionSDO(int DevIdx)
{
 	DOPI_SDOUnit_t sdoUnit;
 	DOPI_ClearSDO(&sdo_msg);

	/*(1) Set MSG PDO */
 	static uint8_t SDOList[10] = {
								  /* Actuator Data */
 			TASK_ID_BLE_COMM_HDLR, SDO_ID_BLE_COMM_HDLR_HW_VER,
 			TASK_ID_BLE_COMM_HDLR, SDO_ID_BLE_COMM_HDLR_SW_VER_MAJOR,
 			TASK_ID_BLE_COMM_HDLR, SDO_ID_BLE_COMM_HDLR_SW_VER_MINOR,
 			TASK_ID_BLE_COMM_HDLR, SDO_ID_BLE_COMM_HDLR_SW_VER_PATCH,
 			TASK_ID_BLE_COMM_HDLR, SDO_ID_BLE_COMM_HDLR_SW_VER_DEBUG,

 								};
 	memcpy(userCtrlObj[DevIdx].data.sdo_list, SDOList, sizeof(SDOList));
 	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MSG, SDO_ID_MSG_SDO_LIST, SDO_REQU, sizeof(SDOList)/2);
 	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

 	TxSDO(DevIdx);
}

void SetDevJointLimitRoutine(int DevIdx)
{
	DOPI_SDOUnit_t sdoUnit;
	DOPI_ClearSDO(&sdo_msg);

	SetRoutine(&userCtrlObj[DevIdx].data.mid_level_ctrl_task, ROUTINE_ID_MIDLEVEL_DEGREE_LIMIT);
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_SET_ROUTINE, SDO_REQU, userCtrlObj[DevIdx].data.mid_level_ctrl_task.n_routines);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	SetRoutine(&userCtrlObj[DevIdx].data.mid_level_ctrl_task, ROUTINE_ID_MIDLEVEL_VELOCITY_LIMIT);
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_SET_ROUTINE, SDO_REQU, userCtrlObj[DevIdx].data.mid_level_ctrl_task.n_routines);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

    TxSDO(DevIdx);
}

void ClearDevJointLimitRoutine(int DevIdx)
{
	DOPI_SDOUnit_t sdoUnit;
	DOPI_ClearSDO(&sdo_msg);

	ClearRoutine(&userCtrlObj[DevIdx].data.mid_level_ctrl_task, ROUTINE_ID_MIDLEVEL_DEGREE_LIMIT);
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_SET_ROUTINE, SDO_REQU, userCtrlObj[DevIdx].data.mid_level_ctrl_task.n_routines);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	ClearRoutine(&userCtrlObj[DevIdx].data.mid_level_ctrl_task, ROUTINE_ID_MIDLEVEL_VELOCITY_LIMIT);
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_SET_ROUTINE, SDO_REQU, userCtrlObj[DevIdx].data.mid_level_ctrl_task.n_routines);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

    TxSDO(DevIdx);
}

void SetDevRoutine(int DevIdx)
{
	DOPI_SDOUnit_t sdoUnit;
	DOPI_ClearSDO(&sdo_msg);

	/* (1) Set MSG Routines */
	SetRoutine(&userCtrlObj[DevIdx].data.msg_hdlr_task, ROUTINE_ID_MSG_PDO_SEND);
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MSG, SDO_ID_MSG_SET_ROUTINE, SDO_REQU, userCtrlObj[DevIdx].data.msg_hdlr_task.n_routines);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	/* (2) Set Low Level Ctrl Routines */
    // Activate low&mid Routine (Current Ctrl, Torque Generator)
	SetRoutine(&userCtrlObj[DevIdx].data.low_level_ctrl_task, ROUTINE_ID_LOWLEVEL_CURRENT_CTRL);
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_LOWLEVEL, SDO_ID_LOWLEVEL_SET_ROUTINE, SDO_REQU, userCtrlObj[DevIdx].data.low_level_ctrl_task.n_routines);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

//	SetRoutine(&userCtrlObj[DevIdx].data.low_level_ctrl_task, ROUTINE_ID_LOWLEVEL_ADV_FRICTION_COMPENSATION);
//	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_LOWLEVEL, SDO_ID_LOWLEVEL_SET_ROUTINE, SDO_REQU, userCtrlObj[DevIdx].data.low_level_ctrl_task.n_routines);
//	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	/* (3) Set Mid Level Ctrl Routines */
	//	 SetRoutine(&userCtrlObj[DevIdx].data.mid_level_ctrl_task, ROUTINE_ID_MIDLEVEL_IRC);
	//	 sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_SET_ROUTINE, SDO_REQU, userCtrlObj[DevIdx].data.mid_level_ctrl_task.n_routines);
	//	 DOPI_AppendSDO(&sdoUnit, &sdo_msg);

//	SetRoutine(&userCtrlObj[DevIdx].data.mid_level_ctrl_task, ROUTINE_ID_MIDLEVEL_GRAVITY_COMPENSATION);
//	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_SET_ROUTINE, SDO_REQU, userCtrlObj[DevIdx].data.mid_level_ctrl_task.n_routines);
//	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

//	SetRoutine(&userCtrlObj[DevIdx].data.mid_level_ctrl_task, ROUTINE_ID_MIDLEVEL_VELOCITY_COMPENSATION);
//	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_SET_ROUTINE, SDO_REQU, userCtrlObj[DevIdx].data.mid_level_ctrl_task.n_routines);
//	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

//	SetRoutine(&userCtrlObj[DevIdx].data.mid_level_ctrl_task, ROUTINE_ID_MIDLEVEL_F_VECTOR_DECODER);
//	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_SET_ROUTINE, SDO_REQU, userCtrlObj[DevIdx].data.mid_level_ctrl_task.n_routines);
//	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

//	SetRoutine(&userCtrlObj[DevIdx].data.mid_level_ctrl_task, ROUTINE_ID_MIDLEVEL_P_VECTOR_DECODER);
//	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_SET_ROUTINE, SDO_REQU, userCtrlObj[DevIdx].data.mid_level_ctrl_task.n_routines);
//	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

//	SetRoutine(&userCtrlObj[DevIdx].data.mid_level_ctrl_task, ROUTINE_ID_MIDLEVEL_IMPEDANCE_CONTROL);
//	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_SET_ROUTINE, SDO_REQU, userCtrlObj[DevIdx].data.mid_level_ctrl_task.n_routines);
//	DOPI_AppendSDO(&sdoUnit, &sdo_msg);
//
//	/* (5) Set Gait Ctrl Routines */
//	SetRoutine(&userCtrlObj[DevIdx].data.gait_ctrl_task, ROUTINE_ID_GAIT_TOTAL_FUNCTION);
//	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_GAIT, SDO_ID_GAIT_SET_ROUTINE, SDO_REQU, userCtrlObj[DevIdx].data.gait_ctrl_task.n_routines);
//	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

    TxSDO(DevIdx);
}

void SetDevTaskState(int DevIdx)
{
	DOPI_SDOUnit_t sdoUnit;
 	DOPI_ClearSDO(&sdo_msg);

	/* Set Low Level Ctrl State */
	userCtrlObj[DevIdx].data.low_level_ctrl_task.state = TASK_STATE_ENABLE;
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_LOWLEVEL, SDO_ID_LOWLEVEL_SET_STATE, SDO_REQU, 1);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	/* Set Mid Level Ctrl State */
	userCtrlObj[DevIdx].data.mid_level_ctrl_task.state = TASK_STATE_ENABLE;
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_SET_STATE, SDO_REQU, 1);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

//	/* Set Gait Ctrl State */
//	userCtrlObj[DevIdx].data.gait_ctrl_task.state = TASK_STATE_ENABLE;
//	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_GAIT, SDO_ID_GAIT_SET_STATE, SDO_REQU, 1);
//	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	/* Set Msg Hdlr State */
	userCtrlObj[DevIdx].data.msg_hdlr_task.state = TASK_STATE_ENABLE;
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MSG, SDO_ID_MSG_SET_STATE, SDO_REQU, 1);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	TxSDO(DevIdx);
}

void SendAuxInput(int DevIdx, float motorAuxIn, float assistPctg)
{
	DOPI_SDOUnit_t sdoUnit;
	DOPI_ClearSDO(&sdo_msg);

	userCtrlObj[DevIdx].data.motor_auxiliary_input = motorAuxIn * assistPctg;
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_LOWLEVEL, SDO_ID_LOWLEVEL_SET_AUX_INPUT, SDO_REQU, 1);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	TxSDO(DevIdx);
}

void SendIsNeutralized(int DevIdx, uint8_t t_isN)
{
	DOPI_SDOUnit_t sdoUnit;
	DOPI_ClearSDO(&sdo_msg);

	userCtrlObj[DevIdx].data.isNeutralized = t_isN;
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_GAIT, SDO_ID_GAIT_SET_IS_NEUTRALIZED, SDO_REQU, 1);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	TxSDO(DevIdx);
}

void SendNeutralInitialDeg(int DevIdx, uint8_t t_isN)
{
	DOPI_SDOUnit_t sdoUnit;
	DOPI_ClearSDO(&sdo_msg);

	userCtrlObj[DevIdx].data.isNeutralInit = t_isN;
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_GAIT, SDO_ID_GAIT_SET_NEUTRAL_INITIAL_DEG, SDO_REQU, 1);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	TxSDO(DevIdx);
}

void SendNeutralPostureCalCMD(int DevIdx, uint8_t t_Cmd)
{
	DOPI_SDOUnit_t sdoUnit;
	DOPI_ClearSDO(&sdo_msg);

	userCtrlObj[DevIdx].data.neutralBiasCmd = t_Cmd;
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_GAIT, SDO_ID_GAIT_SET_NEUTRAL_BIAS_CMD, SDO_REQU, 1);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	TxSDO(DevIdx);
}

void SendNeutralPostureOffset(int DevIdx, int16_t neutralPostureOffset)
{
	DOPI_SDOUnit_t sdoUnit;
	DOPI_ClearSDO(&sdo_msg);

	userCtrlObj[DevIdx].data.thighNeutralPostureOffset = neutralPostureOffset;
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_GAIT, SDO_ID_GAIT_SET_NEUTRAL_BIAS_OFFSET, SDO_REQU, 1);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	TxSDO(DevIdx);
}

/* PIF Vector */

// function description: send controller gain vector to MD
// param1: MD ID
// param2: desired feed-forward controller gain        [0,255] in CM = [0, 1] in MD
// param3: desired PD position controller gain         [0,255] in CM = [0, 1] in MD
// param4: desired Impedance controller gain           [0,255] in CM = [0, 1] in MD
// param5: desired Disturbance observer gain           [0,255] in CM = [0, 1] in MD
// param5: desired Impedance reduction controller gain [0,255] in CM = [0, 1] in MD
// param6: desired Friction compensator gain           [0,255] in CM = [0, 1] in MD
void Send_C_Vector(int obj_idx, uint8_t K_FF, uint8_t K_PD, uint8_t K_IC, uint8_t K_DOB, uint8_t K_IRC, uint8_t K_FC)
{
    DOPI_SDOUnit_t sdo_unit;
    DOPI_ClearSDO(&sdo_msg);

    userCtrlObj[obj_idx].data.c_vector.FF_gain  = K_FF;
    userCtrlObj[obj_idx].data.c_vector.PD_gain  = K_PD;
    userCtrlObj[obj_idx].data.c_vector.IC_gain  = K_IC;
    userCtrlObj[obj_idx].data.c_vector.DOB_gain = K_DOB;
    userCtrlObj[obj_idx].data.c_vector.IRC_gain = K_IRC;
    userCtrlObj[obj_idx].data.c_vector.FC_gain  = K_FC;

    sdo_unit = DOPI_CreateSDOUnit(&userCtrlObj[obj_idx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_C_VECTOR_FF_GAIN, SDO_REQU, 1);
    DOPI_AppendSDO(&sdo_unit, &sdo_msg);

    sdo_unit = DOPI_CreateSDOUnit(&userCtrlObj[obj_idx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_C_VECTOR_PD_GAIN, SDO_REQU, 1);
    DOPI_AppendSDO(&sdo_unit, &sdo_msg);

    sdo_unit = DOPI_CreateSDOUnit(&userCtrlObj[obj_idx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_C_VECTOR_IC_GAIN, SDO_REQU, 1);
    DOPI_AppendSDO(&sdo_unit, &sdo_msg);

    sdo_unit = DOPI_CreateSDOUnit(&userCtrlObj[obj_idx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_C_VECTOR_DOB_GAIN, SDO_REQU, 1);
    DOPI_AppendSDO(&sdo_unit, &sdo_msg);

    sdo_unit = DOPI_CreateSDOUnit(&userCtrlObj[obj_idx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_C_VECTOR_IRC_GAIN, SDO_REQU, 1);
    DOPI_AppendSDO(&sdo_unit, &sdo_msg);

    sdo_unit = DOPI_CreateSDOUnit(&userCtrlObj[obj_idx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_C_VECTOR_FC_GAIN, SDO_REQU, 1);
    DOPI_AppendSDO(&sdo_unit, &sdo_msg);

    TxSDO(obj_idx);
}

// function description: send P-vector to MD
// param1: MD ID
// param2: desired position (unit: deg)
// param3: duration         (unit: ms)
// param4: normalized acceleration (unit: deg/s^2)
// param5: normalized deceleration (unit: deg/s^2)
void Send_P_Vector(int obj_idx, int16_t yd, uint16_t L, uint8_t s0, uint8_t sd)
{
    DOPI_SDOUnit_t sdo_unit;
    DOPI_ClearSDO(&sdo_msg);

    userCtrlObj[obj_idx].data.p_vector.yd = 8.726646259971647 * yd;  // = 8.726646259971647 = M_PI*500 /180; (tx: x500, rx: x0.002 x0.1)

    sdo_unit = DOPI_CreateSDOUnit(&userCtrlObj[obj_idx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_P_VECTOR_YD, SDO_REQU, 1);
    DOPI_AppendSDO(&sdo_unit, &sdo_msg);

    userCtrlObj[obj_idx].data.p_vector.L = L;
    sdo_unit = DOPI_CreateSDOUnit(&userCtrlObj[obj_idx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_P_VECTOR_L, SDO_REQU, 1);
    DOPI_AppendSDO(&sdo_unit, &sdo_msg);

    userCtrlObj[obj_idx].data.p_vector.s0 = s0;
    sdo_unit = DOPI_CreateSDOUnit(&userCtrlObj[obj_idx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_P_VECTOR_S0, SDO_REQU, 1);
    DOPI_AppendSDO(&sdo_unit, &sdo_msg);

    userCtrlObj[obj_idx].data.p_vector.sd = sd;
    sdo_unit = DOPI_CreateSDOUnit(&userCtrlObj[obj_idx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_P_VECTOR_SD, SDO_REQU, 1);
    DOPI_AppendSDO(&sdo_unit, &sdo_msg);

    TxSDO(obj_idx);
}

// function description: send F-vector to MD
// param1: MD ID
// param2: torque mode idx (unit: -)
// param3: maximum torque  (unit: A)
// param4: delay           (unit: ms)
void Send_F_Vector(int DevIdx, uint8_t modeIdx, int16_t TauMax, uint16_t Delay)
{
	DOPI_SDOUnit_t sdoUnit;
	DOPI_ClearSDO(&sdo_msg);

	userCtrlObj[DevIdx].data.md_f_vector.mode_idx = modeIdx;
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_F_VECTOR_MODE_IDX, SDO_REQU, 1);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	userCtrlObj[DevIdx].data.md_f_vector.tau_max = TauMax;
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_F_VECTOR_TMAX, SDO_REQU, 1);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	userCtrlObj[DevIdx].data.md_f_vector.delay = Delay;
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_F_VECTOR_DELAY, SDO_REQU, 1);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	TxSDO(DevIdx);

}

void Send_F_Vector_Reset(int DevIdx)
{
	DOPI_SDOUnit_t sdoUnit;
	uint16_t zero =0;

	DOPI_ClearSDO(&sdo_msg);

	userCtrlObj[DevIdx].data.f_vector.zero = zero;
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_F_VECTOR_ZERO, SDO_REQU, 1);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	TxSDO(DevIdx);
}

// function description: send impedance controller setting to MD
// param1: MD ID
// param2: Half width of the Corridor      (unit: deg)
// param3: Magnitude of the Virtual Spring (unit: %)
// param4: Magnitude of the Virtual Damper (unit: %)
// param5: Impedance Ratio in the Corridor (0~2)
// param6: Duration for Transition         (unit: ms for dT = 1ms)
void Send_I_Vector(int obj_idx, uint8_t t_epsilon, uint8_t t_Kp, uint8_t t_Kd, uint8_t t_lambda, uint16_t duration)
{
    DOPI_SDOUnit_t sdo_unit;
    DOPI_ClearSDO(&sdo_msg);

    userCtrlObj[obj_idx].data.i_vector.epsilon_target = t_epsilon;
    sdo_unit = DOPI_CreateSDOUnit(&userCtrlObj[obj_idx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_I_VECTOR_EPSILON, SDO_REQU, 1);
    DOPI_AppendSDO(&sdo_unit, &sdo_msg);

    userCtrlObj[obj_idx].data.i_vector.Kp_target = t_Kp;
    sdo_unit = DOPI_CreateSDOUnit(&userCtrlObj[obj_idx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_I_VECTOR_KP, SDO_REQU, 1);
    DOPI_AppendSDO(&sdo_unit, &sdo_msg);

    userCtrlObj[obj_idx].data.i_vector.Kd_target = t_Kd;
    sdo_unit = DOPI_CreateSDOUnit(&userCtrlObj[obj_idx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_I_VECTOR_KD, SDO_REQU, 1);
    DOPI_AppendSDO(&sdo_unit, &sdo_msg);

    userCtrlObj[obj_idx].data.i_vector.lambda_target = t_lambda;
    sdo_unit = DOPI_CreateSDOUnit(&userCtrlObj[obj_idx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_I_VECTOR_LAMBDA, SDO_REQU, 1);
    DOPI_AppendSDO(&sdo_unit, &sdo_msg);

    userCtrlObj[obj_idx].data.i_vector.duration = duration;
    sdo_unit = DOPI_CreateSDOUnit(&userCtrlObj[obj_idx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_I_VECTOR_DURATION, SDO_REQU, 1);
    DOPI_AppendSDO(&sdo_unit, &sdo_msg);

    TxSDO(obj_idx);
}

void Set_I_Vector_Kp_Max(int obj_idx, float Kp_max)
{
    DOPI_SDOUnit_t sdo_unit;
    DOPI_ClearSDO(&sdo_msg);

    userCtrlObj[obj_idx].data.i_vector_Kp_max = Kp_max;
    sdo_unit = DOPI_CreateSDOUnit(&userCtrlObj[obj_idx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_I_VECTOR_KP_MAX, SDO_REQU, 1);
    DOPI_AppendSDO(&sdo_unit, &sdo_msg);
    TxSDO(obj_idx);
}

void Set_I_Vector_Kd_Max(int obj_idx, float Kd_max)
{
    DOPI_SDOUnit_t sdo_unit;
    DOPI_ClearSDO(&sdo_msg);

    userCtrlObj[obj_idx].data.i_vector_Kd_max = Kd_max;
    sdo_unit = DOPI_CreateSDOUnit(&userCtrlObj[obj_idx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_I_VECTOR_KD_MAX, SDO_REQU, 1);
    DOPI_AppendSDO(&sdo_unit, &sdo_msg);
    TxSDO(obj_idx);
}

void Send_AUX_Torque(int MD_idx, float torque)
{
    DOPI_PDOUnit_t pdo_unit;
    DOPI_ClearPDO(&pdo_msg);

    userCtrlObj[MD_idx].data.motor_auxiliary_input = torque;
    pdo_unit = DOPI_CreatePDOUnit(TASK_ID_LOWLEVEL, PDO_ID_LOWLEVEL_AUXILIARY_INPUT, &userCtrlObj[MD_idx].data.motor_auxiliary_input);
    DOPI_AppendPDO(&pdo_unit, &pdo_msg);

    TxPDO(MD_idx);
}

void Send_PDO_Nothing(int MD_idx)
{
    DOPI_ClearPDO(&pdo_msg);

	TxPDO(MD_idx);
}

void Send_Grav_Vel_Comp_Gain(int obj_idx, float gravCompGain, float velCompGain)
{
	DOPI_SDOUnit_t sdo_unit;
    DOPI_ClearSDO(&sdo_msg);

    userCtrlObj[obj_idx].data.gravCompGain = gravCompGain;
    sdo_unit = DOPI_CreateSDOUnit(&userCtrlObj[obj_idx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_GRAV_COMP_GAIN, SDO_REQU, 1);
    DOPI_AppendSDO(&sdo_unit, &sdo_msg);

	userCtrlObj[obj_idx].data.velCompGain = velCompGain;
    sdo_unit = DOPI_CreateSDOUnit(&userCtrlObj[obj_idx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_VEL_COMP_GAIN, SDO_REQU, 1);
    DOPI_AppendSDO(&sdo_unit, &sdo_msg);

    TxSDO(obj_idx);
}

void Send_Comp_parameter(int obj_idx, float gravCompGain, float velCompGain, float velCompSatu, uint8_t suit_mode)
{
	DOPI_SDOUnit_t sdo_unit;
    DOPI_ClearSDO(&sdo_msg);

    userCtrlObj[obj_idx].data.suit_mode = suit_mode;
    sdo_unit = DOPI_CreateSDOUnit(&userCtrlObj[obj_idx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_SET_SUIT_MODE, SDO_REQU, 1);
    DOPI_AppendSDO(&sdo_unit, &sdo_msg);

    userCtrlObj[obj_idx].data.gravCompGain = gravCompGain;
    sdo_unit = DOPI_CreateSDOUnit(&userCtrlObj[obj_idx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_GRAV_COMP_GAIN, SDO_REQU, 1);
    DOPI_AppendSDO(&sdo_unit, &sdo_msg);

	userCtrlObj[obj_idx].data.velCompGain = velCompGain;
    sdo_unit = DOPI_CreateSDOUnit(&userCtrlObj[obj_idx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_VEL_COMP_GAIN, SDO_REQU, 1);
    DOPI_AppendSDO(&sdo_unit, &sdo_msg);

	userCtrlObj[obj_idx].data.velCompSatu = velCompSatu;
    sdo_unit = DOPI_CreateSDOUnit(&userCtrlObj[obj_idx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_VEL_COMP_SATU, SDO_REQU, 1);
    DOPI_AppendSDO(&sdo_unit, &sdo_msg);

    TxSDO(obj_idx);
}

void Send_Limit_parameter(int obj_idx, float HipRoMUpperLimit, float HipRoMLowerLimit, float HipVelLimit, uint8_t suit_mode)
{
	DOPI_SDOUnit_t sdo_unit;
    DOPI_ClearSDO(&sdo_msg);

    userCtrlObj[obj_idx].data.suit_mode = suit_mode;
    sdo_unit = DOPI_CreateSDOUnit(&userCtrlObj[obj_idx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_SET_SUIT_MODE, SDO_REQU, 1);
    DOPI_AppendSDO(&sdo_unit, &sdo_msg);

    userCtrlObj[obj_idx].data.HipRoMUpperLimit = HipRoMUpperLimit;
    sdo_unit = DOPI_CreateSDOUnit(&userCtrlObj[obj_idx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_HIP_UPPER_LIMIT, SDO_REQU, 1);
    DOPI_AppendSDO(&sdo_unit, &sdo_msg);

	userCtrlObj[obj_idx].data.HipRoMLowerLimit = HipRoMLowerLimit;
    sdo_unit = DOPI_CreateSDOUnit(&userCtrlObj[obj_idx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_HIP_LOWER_LIMIT, SDO_REQU, 1);
    DOPI_AppendSDO(&sdo_unit, &sdo_msg);

	userCtrlObj[obj_idx].data.HipVelLimit = HipVelLimit;
    sdo_unit = DOPI_CreateSDOUnit(&userCtrlObj[obj_idx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_HIP_VEL_LIMIT, SDO_REQU, 1);
    DOPI_AppendSDO(&sdo_unit, &sdo_msg);

    TxSDO(obj_idx);
}

/**
 *------------------------------------------------------------
 *                      STATIC FUNCTIONS
 *------------------------------------------------------------
 * @brief Functions intended for internal use within this module.
 */

/* IO */
int TxSDO(int MD_idx)
{
    return userCtrlObj[MD_idx].tx_fnc(userCtrlObj[MD_idx].sdo_tx_id, sdo_msg.txBuf, sdo_msg.msgLength);
}

int TxPDO(int MD_idx)
{
    return userCtrlObj[MD_idx].tx_fnc(userCtrlObj[MD_idx].pdo_tx_id, pdo_msg.txBuf, pdo_msg.msgLength);
}

static void SetRoutine(AS_TaskData_t* taskObj, uint8_t routine_id)
{
    uint8_t idx = taskObj->n_routines;

    if (idx > 0) {
        for (int i = 0; i < idx; ++i) { // Check if the routine is already set
            if (taskObj->routines[i] == routine_id) {
                return;
            }
        }
    }

    if (idx < AS_DEV_MAX_ROUTINES) {
        taskObj->routines[idx] = routine_id;
        ++taskObj->n_routines;
    }
}

static void ClearRoutine(AS_TaskData_t* taskObj, uint8_t routine_id)
{
    for (int i = 0; i < AS_DEV_MAX_ROUTINES; ++i) {
        if (taskObj->routines[i] == routine_id) {
            taskObj->routines[i] = 0;
            --taskObj->n_routines;
            return;
        }
    }
}

//static void ClearRoutine(AS_TaskData_t* taskObj)
//{
//	memset(&taskObj->routines, 0, sizeof(taskObj->routines[0])*AS_DEV_MAX_ROUTINES);
//	taskObj->n_routines = 0;
//}

static void StandbyStates(int DevIdx)
{
    DOPI_SDOUnit_t sdoUnit;
    DOPI_ClearSDO(&sdo_msg);

    userCtrlObj[DevIdx].data.low_level_ctrl_task.state = TASK_STATE_STANDBY;
    sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_LOWLEVEL, SDO_ID_LOWLEVEL_SET_STATE, SDO_REQU, 1);
    DOPI_AppendSDO(&sdoUnit, &sdo_msg);

    userCtrlObj[DevIdx].data.mid_level_ctrl_task.state = TASK_STATE_STANDBY;
    sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_SET_STATE, SDO_REQU, 1);
    DOPI_AppendSDO(&sdoUnit, &sdo_msg);

    userCtrlObj[DevIdx].data.gait_ctrl_task.state = TASK_STATE_STANDBY;
    sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_GAIT, SDO_ID_GAIT_SET_STATE, SDO_REQU, 1);
    DOPI_AppendSDO(&sdoUnit, &sdo_msg);

    userCtrlObj[DevIdx].data.msg_hdlr_task.state = TASK_STATE_STANDBY;
    sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MSG, SDO_ID_MSG_SET_STATE, SDO_REQU, 1);
    DOPI_AppendSDO(&sdoUnit, &sdo_msg);

    TxSDO(DevIdx);
}

static void EnableStates(int DevIdx)
{
    DOPI_SDOUnit_t sdoUnit;
    DOPI_ClearSDO(&sdo_msg);

    userCtrlObj[DevIdx].data.low_level_ctrl_task.state = TASK_STATE_ENABLE;
    sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_LOWLEVEL, SDO_ID_LOWLEVEL_SET_STATE, SDO_REQU, 1);
    DOPI_AppendSDO(&sdoUnit, &sdo_msg);

    userCtrlObj[DevIdx].data.mid_level_ctrl_task.state = TASK_STATE_ENABLE;
    sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_SET_STATE, SDO_REQU, 1);
    DOPI_AppendSDO(&sdoUnit, &sdo_msg);

    userCtrlObj[DevIdx].data.gait_ctrl_task.state = TASK_STATE_ENABLE;
    sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_GAIT, SDO_ID_GAIT_SET_STATE, SDO_REQU, 1);
    DOPI_AppendSDO(&sdoUnit, &sdo_msg);

    userCtrlObj[DevIdx].data.msg_hdlr_task.state = TASK_STATE_ENABLE;
    sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MSG, SDO_ID_MSG_SET_STATE, SDO_REQU, 1);
    DOPI_AppendSDO(&sdoUnit, &sdo_msg);

    TxSDO(DevIdx);
}

static void OffStates(int DevIdx)
{
    DOPI_SDOUnit_t sdoUnit;
    DOPI_ClearSDO(&sdo_msg);

    userCtrlObj[DevIdx].data.low_level_ctrl_task.state = TASK_STATE_OFF;
    sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_LOWLEVEL, SDO_ID_LOWLEVEL_SET_STATE, SDO_REQU, 1);
    DOPI_AppendSDO(&sdoUnit, &sdo_msg);

    userCtrlObj[DevIdx].data.mid_level_ctrl_task.state = TASK_STATE_OFF;
    sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_SET_STATE, SDO_REQU, 1);
    DOPI_AppendSDO(&sdoUnit, &sdo_msg);

    userCtrlObj[DevIdx].data.gait_ctrl_task.state = TASK_STATE_OFF;
    sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_GAIT, SDO_ID_GAIT_SET_STATE, SDO_REQU, 1);
    DOPI_AppendSDO(&sdoUnit, &sdo_msg);

    userCtrlObj[DevIdx].data.msg_hdlr_task.state = TASK_STATE_OFF;
    sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MSG, SDO_ID_MSG_SET_STATE, SDO_REQU, 1);
    DOPI_AppendSDO(&sdoUnit, &sdo_msg);

    TxSDO(DevIdx);
}

/**
 * @brief Set the address of SDO/PDO which you want to use
 * @param MD Object
 */
static void SetupDOD(AS_CtrlObj_t* obj)
{
	// /* LOW LEVEL */
    // SDO
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_LOWLEVEL, SDO_ID_LOWLEVEL_SET_STATE,			&obj->data.low_level_ctrl_task.state);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_LOWLEVEL, SDO_ID_LOWLEVEL_SET_ROUTINE,		obj->data.low_level_ctrl_task.routines);

	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_LOWLEVEL, SDO_ID_LOWLEVEL_SET_AUX_INPUT,		&obj->data.motor_auxiliary_input);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_LOWLEVEL, SDO_ID_LOWLEVEL_DISABLE_JOINT_LIMIT,		&obj->data.joint_limit_sw);

	// PDO
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_LOWLEVEL,	PDO_ID_LOWLEVEL_TOTAL_CURRENT_INPUT,	&obj->data.currentRef);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_LOWLEVEL,	PDO_ID_LOWLEVEL_CURRENT_OUTPUT,  		&obj->data.currentAct);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_LOWLEVEL,	PDO_ID_LOWLEVEL_ACTUAL_VOLTAGE,			&obj->data.actual_volt);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_LOWLEVEL,	PDO_ID_LOWLEVEL_ACTUAL_CURRENT,  		&obj->data.actual_curr);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_LOWLEVEL,	PDO_ID_LOWLEVEL_POSITION,  				&obj->data.inc_enc);

    // /* MID LEVEL */
    // SDO
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_SET_STATE,			&obj->data.mid_level_ctrl_task.state);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_SET_ROUTINE,		obj->data.mid_level_ctrl_task.routines);

	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_F_VECTOR_MODE_IDX,	&obj->data.md_f_vector.mode_idx);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_F_VECTOR_TMAX,		&obj->data.md_f_vector.tau_max);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_F_VECTOR_DELAY,		&obj->data.md_f_vector.delay);
	//DOPI_SetSDOAddr(&obj->devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_F_VECTOR_ZERO,		&obj->data.f_vector.zero);

	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_GRAV_COMP_GAIN,		&obj->data.gravCompGain);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_VEL_COMP_GAIN,		&obj->data.velCompGain);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_SET_SUIT_MODE,		&obj->data.suit_mode);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_VEL_COMP_SATU,		&obj->data.velCompSatu);

	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_HIP_UPPER_LIMIT,	&obj->data.HipRoMUpperLimit);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_HIP_LOWER_LIMIT,	&obj->data.HipRoMLowerLimit);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_HIP_VEL_LIMIT,		&obj->data.HipVelLimit);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_FSM_CURR,			&obj->data.FSM_curr);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_SET_YD_F,			&obj->data.yd_f_dummy);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_SET_SITTOSTANCE_TOQUE,			&obj->data.SitToStance_Torque);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_SET_STANCETOSIT_TOQUE,			&obj->data.StanceToSit_Torque);

	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_P_VECTOR_YD,		&obj->data.p_vector.yd);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_P_VECTOR_L,			&obj->data.p_vector.L);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_P_VECTOR_S0,		&obj->data.p_vector.s0);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_P_VECTOR_SD,		&obj->data.p_vector.sd);

	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_I_VECTOR_EPSILON,	&obj->data.i_vector.epsilon_target);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_I_VECTOR_KP,		&obj->data.i_vector.Kp_target);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_I_VECTOR_KD,		&obj->data.i_vector.Kd_target);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_I_VECTOR_LAMBDA,	&obj->data.i_vector.lambda_target);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_I_VECTOR_DURATION,	&obj->data.i_vector.duration);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_I_VECTOR_KP_MAX,	&obj->data.i_vector_Kp_max);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_MIDLEVEL, SDO_ID_MIDLEVEL_I_VECTOR_KD_MAX,	&obj->data.i_vector_Kd_max);

    // PDO
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_MIDLEVEL,	PDO_ID_MIDLEVEL_ACTUAL_VELOCITY_RAW,  		&obj->data.inc_enc_velo);

	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_MIDLEVEL,	PDO_ID_MIDLEVEL_ABSENCODER1_POSITION,  		&obj->data.abs1_enc);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_MIDLEVEL,	PDO_ID_MIDLEVEL_ABSENCODER2_POSITION,  		&obj->data.abs2_enc);

	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_MIDLEVEL,	PDO_ID_MIDLEVEL_ABSENCODER1_VELOCITY,  		&obj->data.abs1_enc_velo);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_MIDLEVEL,	PDO_ID_MIDLEVEL_ABSENCODER2_VELOCITY,  		&obj->data.abs2_enc_velo);

	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_LOWLEVEL,	PDO_ID_LOWLEVEL_AUXILIARY_INPUT,  		&obj->data.motor_auxiliary_input);

	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_MIDLEVEL,	PDO_ID_MIDLEVEL_F_VECTOR_INPUT,			&obj->data.f_vector_ref);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_MIDLEVEL,	PDO_ID_MIDLEVEL_REF_POSITION,  			&obj->data.p_vector_ref);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_MIDLEVEL,	PDO_ID_MIDLEVEL_IMP_EPSILON,  			&obj->data.i_vector_epsilon);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_MIDLEVEL,	PDO_ID_MIDLEVEL_IMP_KP,  				&obj->data.i_vector_kP);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_MIDLEVEL,	PDO_ID_MIDLEVEL_IMP_LAMDA,  			&obj->data.i_vector_lambda);

	// /* Msg Hdlr */
    // SDO
    DOPI_SetSDOAddr(&obj->devObj, TASK_ID_MSG, SDO_ID_MSG_SET_STATE,	&obj->data.msg_hdlr_task.state);
    DOPI_SetSDOAddr(&obj->devObj, TASK_ID_MSG, SDO_ID_MSG_SET_ROUTINE,	obj->data.msg_hdlr_task.routines);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_MSG, SDO_ID_MSG_PDO_LIST,		obj->data.pdo_list);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_MSG, SDO_ID_MSG_SDO_LIST,		obj->data.sdo_list);

	// PDO

	// /* Gait Ctrl */
    // SDO
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_GAIT, SDO_ID_GAIT_SET_STATE,			&obj->data.gait_ctrl_task.state);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_GAIT, SDO_ID_GAIT_SET_ROUTINE,		obj->data.gait_ctrl_task.routines);

	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_GAIT, SDO_ID_GAIT_SET_IS_NEUTRALIZED,		&obj->data.isNeutralized);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_GAIT, SDO_ID_GAIT_SET_NEUTRAL_BIAS_CMD,	&obj->data.neutralBiasCmd);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_GAIT, SDO_ID_GAIT_SET_NEUTRAL_BIAS_OFFSET,	&obj->data.thighNeutralPostureOffset);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_GAIT, SDO_ID_GAIT_SET_AUTO_CALIB_SENSOR,		&obj->data.autoCalibSensorCmd);

	// PDO
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_GAIT,	PDO_ID_GAIT_THIGH_ANGLE_DEG,	&obj->data.thighAngleDeg);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_GAIT,	PDO_ID_GAIT_THIGH_VEL_DEG,		&obj->data.thighVelDeg);

	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_GAIT,	PDO_ID_GAIT_INC_POS_DEG,		&obj->data.incActualPosDeg);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_GAIT,	PDO_ID_GAIT_INC_VEL_DEG,		&obj->data.incActualVelDeg);

	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_GAIT,	PDO_ID_GAIT_IMU_TVCF_ROLL,		&obj->data.IMU_TVCFDeg_frontal);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_GAIT,	PDO_ID_GAIT_IMU_TVCF_PITCH,		&obj->data.IMU_TVCFDeg_sagittal);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_GAIT,	PDO_ID_GAIT_IMU_TVCF_YAW,		&obj->data.IMU_TVCFDeg_yaw);

	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_GAIT,	PDO_ID_GAIT_ACC_X,				&obj->data.accXRaw);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_GAIT,	PDO_ID_GAIT_ACC_Y,				&obj->data.accYRaw);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_GAIT,	PDO_ID_GAIT_ACC_Z,				&obj->data.accZRaw);

	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_GAIT,	PDO_ID_GAIT_GYR_X,				&obj->data.gyrXRaw);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_GAIT,	PDO_ID_GAIT_GYR_Y,				&obj->data.gyrYRaw);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_GAIT,	PDO_ID_GAIT_GYR_Z,				&obj->data.gyrZRaw);

	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_GAIT,	PDO_ID_GAIT_ACC_X_CALIB,			&obj->data.accXCalib);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_GAIT,	PDO_ID_GAIT_ACC_Y_CALIB,			&obj->data.accYCalib);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_GAIT,	PDO_ID_GAIT_ACC_Z_CALIB,			&obj->data.accZCalib);

	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_GAIT,	PDO_ID_GAIT_GYR_X_CALIB,			&obj->data.gyrXCalib);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_GAIT,	PDO_ID_GAIT_GYR_Y_CALIB,			&obj->data.gyrYCalib);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_GAIT,	PDO_ID_GAIT_GYR_Z_CALIB,			&obj->data.gyrZCalib);

	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_GAIT,	PDO_ID_GAIT_ACC_X_GLOBAL,			&obj->data.accXGlobal);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_GAIT,	PDO_ID_GAIT_ACC_Y_GLOBAL,			&obj->data.accYGlobal);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_GAIT,	PDO_ID_GAIT_ACC_Z_GLOBAL,			&obj->data.accZGlobal);

	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_GAIT,	PDO_ID_GAIT_GYR_X_GLOBAL,			&obj->data.gyrXGlobal);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_GAIT,	PDO_ID_GAIT_GYR_Y_GLOBAL,			&obj->data.gyrYGlobal);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_GAIT,	PDO_ID_GAIT_GYR_Z_GLOBAL,			&obj->data.gyrZGlobal);

	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_GAIT,	PDO_ID_GAIT_WC_TVCF_CALIB,			&obj->data.wcTVCF_calib);

	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_GAIT,	PDO_ID_GAIT_THIGH_NEUTRAL_POSTURE_DEG,	&obj->data.thighNeutralPostureDeg);

	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_GAIT,	PDO_ID_GAIT_ACC_MEAN_VALUE,				&obj->data.accMeanVal_calibrated);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_GAIT,	PDO_ID_GAIT_GYRO_SCALING,				&obj->data.scaling_gyro);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_GAIT,	PDO_ID_GAIT_GYRO_BIAS,					&obj->data.bias_gyro);

    // /* Imu Ctrl */
    // SDO
    // PDO

    /* System Mngt */
	// SDO
	// PDO

    /* Ext Dev Ctrl */
	// SDO
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_SET_STATE,		&obj->data.ext_dev_ctrl_task.state);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_SET_ROUTINE,	obj->data.ext_dev_ctrl_task.routines);
	/*------------------------------------------ Added by 1NE (Extension Board) ------------------------------------------*/
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_EXTDEV, 	SDO_ID_EXTDEV_GET_THIGH_THETA_RH,	&obj->data.thighTheta_RH);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_EXTDEV, 	SDO_ID_EXTDEV_GET_THIGH_THETA_LH,	&obj->data.thighTheta_LH);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_EXTDEV, 	SDO_ID_EXTDEV_GET_THETA_RH,		&obj->data.theta_RH);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_EXTDEV, 	SDO_ID_EXTDEV_GET_THETA_LH,		&obj->data.theta_LH);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_EXTDEV, 	SDO_ID_EXTDEV_GET_ACCX_RH,		&obj->data.accX_RH);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_EXTDEV, 	SDO_ID_EXTDEV_GET_ACCX_LH,		&obj->data.accX_LH);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_EXTDEV, 	SDO_ID_EXTDEV_GET_ACCY_RH,		&obj->data.accY_RH);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_EXTDEV, 	SDO_ID_EXTDEV_GET_ACCY_LH,		&obj->data.accY_LH);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_EXTDEV, 	SDO_ID_EXTDEV_GET_GYRZ_RH,		&obj->data.gyrZ_RH);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_EXTDEV, 	SDO_ID_EXTDEV_GET_GYRZ_LH,		&obj->data.gyrZ_LH);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_EXTDEV, 	SDO_ID_EXTDEV_GET_ASSIST_LEVEL,		&obj->data.assist_level);

	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_EXTDEV, 	SDO_ID_EXTDEV_MOTIONMAP_ID,			&obj->data.motionMapID);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_EXTDEV, 	SDO_ID_EXTDEV_P_VECTOR_YD_RH,		&obj->data.p_vector_yd_RH);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_EXTDEV, 	SDO_ID_EXTDEV_P_VECTOR_L_RH,		&obj->data.p_vector_L_RH);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_EXTDEV, 	SDO_ID_EXTDEV_P_VECTOR_S0_RH,		&obj->data.p_vector_s0_RH);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_EXTDEV, 	SDO_ID_EXTDEV_P_VECTOR_SD_RH,		&obj->data.p_vector_sd_RH);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_EXTDEV, 	SDO_ID_EXTDEV_P_VECTOR_YD_LH,		&obj->data.p_vector_yd_LH);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_EXTDEV, 	SDO_ID_EXTDEV_P_VECTOR_L_LH,		&obj->data.p_vector_L_LH);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_EXTDEV, 	SDO_ID_EXTDEV_P_VECTOR_S0_LH,		&obj->data.p_vector_s0_LH);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_EXTDEV, 	SDO_ID_EXTDEV_P_VECTOR_SD_LH,		&obj->data.p_vector_sd_LH);

	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_FSM_CURR,					&obj->data.FSM_curr);

	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_EXTDEV, 	SDO_ID_EXTDEV_F_VECTOR_MODEID_RH,		&obj->data.f_vector_modeID_RH);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_EXTDEV, 	SDO_ID_EXTDEV_F_VECTOR_COEFFICIENT_RH,	&obj->data.f_vector_coeff_RH);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_EXTDEV, 	SDO_ID_EXTDEV_F_VECTOR_GLOBALID_RH,		&obj->data.f_vector_globalID_RH);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_EXTDEV, 	SDO_ID_EXTDEV_F_VECTOR_DELAY_RH,		&obj->data.f_vector_delay_RH);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_EXTDEV, 	SDO_ID_EXTDEV_F_VECTOR_MODEID_LH,		&obj->data.f_vector_modeID_LH);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_EXTDEV, 	SDO_ID_EXTDEV_F_VECTOR_COEFFICIENT_LH,	&obj->data.f_vector_coeff_LH);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_EXTDEV, 	SDO_ID_EXTDEV_F_VECTOR_GLOBALID_LH,		&obj->data.f_vector_globalID_LH);
	DOPI_SetSDOAddr(&obj->devObj, TASK_ID_EXTDEV, 	SDO_ID_EXTDEV_F_VECTOR_DELAY_LH,		&obj->data.f_vector_delay_LH);
	/*--------------------------------------------------------------------------------------------------------------------*/

	// PDO
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_FSR_MIDDLE_TOE,	&obj->data.fsr_middleToe);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_FSR_BIG_TOE,		&obj->data.fsr_bigToe);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_FSR_LITTLE_TOE,	&obj->data.fsr_littleToe);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_FSR_HEEL,			&obj->data.fsr_heel);

	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_NTC_MOTOR_TEMP,	&obj->data.motor_temp);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_MCU_TEMP,			&obj->data.motor_mcutemp);

	/*------------------------------------------ Added by 1NE (Expansion Board) ------------------------------------------*/
	 DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_PMMG_1A,			&obj->data.pMMG_1A_scaled);
	 DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_PMMG_1B,			&obj->data.pMMG_1B_scaled);
	 DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_PMMG_2A,			&obj->data.pMMG_2A_scaled);
	 DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_PMMG_2B,			&obj->data.pMMG_2B_scaled);
	 DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_PMMG_3A,			&obj->data.pMMG_3A_scaled);
	 DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_PMMG_3B,			&obj->data.pMMG_3B_scaled);
	 DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_PMMG_4A,			&obj->data.pMMG_4A_scaled);
	 DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_PMMG_4B,			&obj->data.pMMG_4B_scaled);

	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_EMG_L1,			&obj->data.EMG_L1_scaled);
	// DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_EMG_L2,			&obj->data.EMG_L2_scaled);
	// DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_EMG_L3,			&obj->data.EMG_L3_scaled);
	// DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_EMG_L4,			&obj->data.EMG_L4_scaled);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_EMG_R1,			&obj->data.EMG_R1_scaled);
	// DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_EMG_R2,			&obj->data.EMG_R2_scaled);
	// DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_EMG_R3,			&obj->data.EMG_R3_scaled);
	// DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_EMG_R4,			&obj->data.EMG_R4_scaled);

	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_FSR_L1,			&obj->data.FSR_L1_scaled);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_FSR_L2,			&obj->data.FSR_L2_scaled);
	// DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_FSR_L3,			&obj->data.FSR_L3_scaled);
	// DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_FSR_L4,			&obj->data.FSR_L4_scaled);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_FSR_R1,			&obj->data.FSR_R1_scaled);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_FSR_R2,			&obj->data.FSR_R2_scaled);
	// DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_FSR_R3,			&obj->data.FSR_R3_scaled);
	// DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_FSR_R4,			&obj->data.FSR_R4_scaled);

	// DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_EMG_HARDEMO4_1,	&obj->data.EMG_RAWSIGN);
	// DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_EMG_HARDEMO4_2,	&obj->data.EMG_ENVELOPE);
	// DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_EMG_HARDEMO4_3,	&obj->data.EMG_MA);

	/* For KW_Univ */
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_CONTROL_INPUT_RH,	&obj->data.control_input_RH);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_CONTROL_INPUT_LH,	&obj->data.control_input_LH);
	// DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_EMG_RAW,			&obj->data.EMG_RAW);
	// DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_EMG_PROCESSED,	&obj->data.EMG_PROCESSED);

	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_FREE_VAR1,		&obj->data.free_var1);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_FREE_VAR2,		&obj->data.free_var2);

	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_PVECTOR_REF_RH,		&obj->data.pvector_ref_RH);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_PVECTOR_REF_LH,		&obj->data.pvector_ref_LH);

	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_CONTROL_MODE,		&obj->data.extension_control_mode);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_ACK_SIGNAL,		&obj->data.ack_signal);

	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_PMMG1_MD,  		&obj->data.pMMG_1A_scaled);
	DOPI_SetPDOAddr(&obj->devObj, TASK_ID_EXTDEV,	PDO_ID_EXTDEV_PMMG2_MD,  		&obj->data.pMMG_2A_scaled);
	/*--------------------------------------------------------------------------------------------------------------------*/
}

// uint8_t testRxData[128];
/**
 * @brief FDCAN RxCallback function which executes when the ori_node is matched
 * @param wasp_id = 11bit identifier of FDCAN, rx_data = data packet
 */
static int AS_FDCAN_CB(uint16_t wasp_id, uint8_t* rx_data)
{
    uint16_t fncCode = wasp_id & 0x700;
    uint16_t md_fdcan_idx = (wasp_id & 0x0F0)>>4;
    static uint8_t buffer_cnt = 0;
    // memcpy(testRxData, rx_data, 128);

    uint16_t tempDevIdx = 0;
    for (int DevIdx = DEV_IDX_MD1; DevIdx < DEV_IDX_MD16; DevIdx++) {
		uint8_t tUsage = RS_File.vec[DevIdx].usage;

		if (tUsage == 1) {
			if (RS_File.vec[DevIdx].FDCAN_ID == md_fdcan_idx) {
				tempDevIdx = DevIdx;
				break;
			}
		}
    }

    switch(fncCode) {
    	case EMCY:
    		DOPI_UnpackEMCY(&userCtrlObj[tempDevIdx].data.err_code, rx_data);
    		if (buffer_cnt == RM_MD_ERROR_ARRAY) buffer_cnt = 0;
    		mdErrorBit[buffer_cnt].device_id = tempDevIdx;
    		mdErrorBit[buffer_cnt].error_bit = userCtrlObj[tempDevIdx].data.err_code;
    		md_error_flag = true;
    		buffer_cnt ++;
    		break;
        case SDO: DOPI_UnpackSDO(&userCtrlObj[tempDevIdx].devObj, rx_data); break;
        case TRAJECTORY: Check_FD_CAN_COMMU_RX(rx_data, md_fdcan_idx); break;
        case PDO: DOPI_UnpackPDO(&userCtrlObj[tempDevIdx].devObj, rx_data); break;
		case NOTI: DOPI_UnpackNOTI(&userCtrlObj[tempDevIdx].devObj, rx_data); break;
        default: break;
    }

    return 0;
}

/*Risk Mngr*/
static bool ParsingMDErrorCode(uint8_t buffer_cnt, FaultLocationMD_t md_task, uint32_t error_bit)
{
	return ((((0xE0000000) & mdErrorBit[buffer_cnt].error_bit) == (md_task << RM_MD_FAULT_BIT)) &&  (((0x0FFFFFFF) & mdErrorBit[buffer_cnt].error_bit) == ((uint32_t)1U << error_bit)));
}

void FlagMDFault(uint8_t buffer_cnt)
{

	if(ParsingMDErrorCode(buffer_cnt, LOWLEVEL, CURRENT_OFFSET_ERROR_PHASE_A))
	{
		FaultArrange_t ID = {mdErrorBit[buffer_cnt].device_id,0};
		FaultTaskCreate(ID.id, ID.category, FAULT_PRIORITY_HIGH, FaultIDRegister, &ID, sizeof(ID));
		//flag 기록
	}

	if(ParsingMDErrorCode(buffer_cnt, LOWLEVEL, CURRENT_OFFSET_ERROR_PHASE_B))
	{
		FaultArrange_t ID = {mdErrorBit[buffer_cnt].device_id,1};
		FaultTaskCreate(ID.id, ID.category, FAULT_PRIORITY_HIGH, FaultIDRegister, &ID, sizeof(ID));
		//flag 기록
	}

	if(ParsingMDErrorCode(buffer_cnt, LOWLEVEL, CURRENT_OFFSET_ERROR_PHASE_C))
	{
		FaultArrange_t ID = {mdErrorBit[buffer_cnt].device_id,2};
		FaultTaskCreate(ID.id, ID.category, FAULT_PRIORITY_HIGH, FaultIDRegister, &ID, sizeof(ID));
		//flag 기록
	}

	if(ParsingMDErrorCode(buffer_cnt, LOWLEVEL, OVER_CURRENT_HW_FAULT))
	{
		FaultArrange_t ID = {mdErrorBit[buffer_cnt].device_id,3};
		FaultTaskCreate(ID.id, ID.category, FAULT_PRIORITY_REALTIME, FaultIDRegister, &ID, sizeof(ID));
		//flag 기록
	}

	if(ParsingMDErrorCode(buffer_cnt, LOWLEVEL, OVER_CURRENT_SW_FAULT))
	{
		FaultArrange_t ID = {mdErrorBit[buffer_cnt].device_id,4};
		FaultTaskCreate(ID.id, ID.category, FAULT_PRIORITY_REALTIME, FaultIDRegister, &ID, sizeof(ID));
		//flag 기록
	}

	if(ParsingMDErrorCode(buffer_cnt, LOWLEVEL, OVER_VOLTAGE_VDC))
	{
		FaultArrange_t ID = {mdErrorBit[buffer_cnt].device_id,5};
		FaultTaskCreate(ID.id, ID.category, FAULT_PRIORITY_REALTIME, FaultIDRegister, &ID, sizeof(ID));
		//flag 기록
	}

	if(ParsingMDErrorCode(buffer_cnt, LOWLEVEL, UNDER_VOLTAGE_VDC))
	{
		FaultArrange_t ID = {mdErrorBit[buffer_cnt].device_id,6};
		FaultTaskCreate(ID.id, ID.category, FAULT_PRIORITY_MID, FaultIDRegister, &ID, sizeof(ID));
		//flag 기록
	}

	if(ParsingMDErrorCode(buffer_cnt, SYSMNGT, OVER_TEMPERATURE_MOTOR))
	{
		FaultArrange_t ID = {mdErrorBit[buffer_cnt].device_id,7};
		FaultTaskCreate(ID.id, ID.category, FAULT_PRIORITY_REALTIME, FaultIDRegister, &ID, sizeof(ID));
		//flag 기록
	}

	if(ParsingMDErrorCode(buffer_cnt, WARNING, OVER_TEMPERATURE_MOTOR))
	{
		FaultArrange_t ID = {mdErrorBit[buffer_cnt].device_id,8};
		FaultTaskCreate(ID.id, ID.category, FAULT_PRIORITY_MID, FaultIDRegister, &ID, sizeof(ID));
		//flag 기록
	}

}



/* Added functions by 1NE for HAR demo with Expansion Board */
void SetDevPDO_expVer(int DevIdx)
{
 	DOPI_SDOUnit_t sdoUnit;
 	DOPI_ClearSDO(&sdo_msg);

	/*(1) Set MSG PDO */
 	static uint8_t PDOList[28] = {
								  /* pMMG Data */
								  TASK_ID_EXTDEV, PDO_ID_EXTDEV_PMMG_1A,
//								  TASK_ID_EXTDEV, PDO_ID_EXTDEV_PMMG_1B,
								  TASK_ID_EXTDEV, PDO_ID_EXTDEV_PMMG_2A,
//								  TASK_ID_EXTDEV, PDO_ID_EXTDEV_PMMG_2B,
								  TASK_ID_EXTDEV, PDO_ID_EXTDEV_PMMG_3A,
//								  TASK_ID_EXTDEV, PDO_ID_EXTDEV_PMMG_3B,
								  TASK_ID_EXTDEV, PDO_ID_EXTDEV_PMMG_4A,
//								  TASK_ID_EXTDEV, PDO_ID_EXTDEV_PMMG_4B,

								  /* EMG Data */
								  TASK_ID_EXTDEV, PDO_ID_EXTDEV_EMG_L1,
//								  TASK_ID_EXTDEV, PDO_ID_EXTDEV_EMG_L2,
//								  TASK_ID_EXTDEV, PDO_ID_EXTDEV_EMG_L3,
//								  TASK_ID_EXTDEV, PDO_ID_EXTDEV_EMG_L4,
								  TASK_ID_EXTDEV, PDO_ID_EXTDEV_EMG_R1,
//								  TASK_ID_EXTDEV, PDO_ID_EXTDEV_EMG_R2,
//								  TASK_ID_EXTDEV, PDO_ID_EXTDEV_EMG_R3,
//								  TASK_ID_EXTDEV, PDO_ID_EXTDEV_EMG_R4,
// 								  TASK_ID_EXTDEV, PDO_ID_EXTDEV_EMG_HARDEMO4_1,
//								  TASK_ID_EXTDEV, PDO_ID_EXTDEV_EMG_HARDEMO4_2,
//								  TASK_ID_EXTDEV, PDO_ID_EXTDEV_EMG_HARDEMO4_3,

								  /* FSR Data */
								  TASK_ID_EXTDEV, PDO_ID_EXTDEV_FSR_L1,
								  TASK_ID_EXTDEV, PDO_ID_EXTDEV_FSR_L2,
//								  TASK_ID_EXTDEV, PDO_ID_EXTDEV_FSR_L3,
//								  TASK_ID_EXTDEV, PDO_ID_EXTDEV_FSR_L4,
								  TASK_ID_EXTDEV, PDO_ID_EXTDEV_FSR_R1,
								  TASK_ID_EXTDEV, PDO_ID_EXTDEV_FSR_R2,
//								  TASK_ID_EXTDEV, PDO_ID_EXTDEV_FSR_R3,
//								  TASK_ID_EXTDEV, PDO_ID_EXTDEV_FSR_R4,

								  /* For KW Univ version */
	  	  	  	  	  	  	  	  TASK_ID_EXTDEV, PDO_ID_EXTDEV_CONTROL_INPUT_RH,
				  	  	  	  	  TASK_ID_EXTDEV, PDO_ID_EXTDEV_CONTROL_INPUT_LH,
			  	  	  	  	  	//   TASK_ID_EXTDEV, PDO_ID_EXTDEV_EMG_RAW,
								//   TASK_ID_EXTDEV, PDO_ID_EXTDEV_EMG_PROCESSED,

								  TASK_ID_EXTDEV, PDO_ID_EXTDEV_PVECTOR_REF_RH,
								  TASK_ID_EXTDEV, PDO_ID_EXTDEV_PVECTOR_REF_LH,

								  TASK_ID_EXTDEV, PDO_ID_EXTDEV_CONTROL_MODE,
								  TASK_ID_EXTDEV, PDO_ID_EXTDEV_ACK_SIGNAL,

//								  TASK_ID_EXTDEV, PDO_ID_EXTDEV_FREE_VAR1,
//								  TASK_ID_EXTDEV, PDO_ID_EXTDEV_FREE_VAR2,
 								};

 	memcpy(userCtrlObj[DevIdx].data.pdo_list, PDOList, sizeof(PDOList));
 	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MSG, SDO_ID_MSG_PDO_LIST, SDO_REQU, sizeof(PDOList)/2);
 	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

 	TxSDO(DevIdx);
}

void SetDevRoutine_expVer(int DevIdx)
{
	DOPI_SDOUnit_t sdoUnit;
	DOPI_ClearSDO(&sdo_msg);

	/* (1) Set MSG Routines */
	SetRoutine(&userCtrlObj[DevIdx].data.msg_hdlr_task, ROUTINE_ID_MSG_PDO_SEND);
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MSG, SDO_ID_MSG_SET_ROUTINE, SDO_REQU, userCtrlObj[DevIdx].data.msg_hdlr_task.n_routines);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	/* (2) Set EXTDEV Routines */
	SetRoutine(&userCtrlObj[DevIdx].data.ext_dev_ctrl_task, ROUTINE_ID_EXTDEV_P_VECTOR_DECODER_RH);
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_SET_ROUTINE, SDO_REQU, userCtrlObj[DevIdx].data.ext_dev_ctrl_task.n_routines);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	SetRoutine(&userCtrlObj[DevIdx].data.ext_dev_ctrl_task, ROUTINE_ID_EXTDEV_P_VECTOR_DECODER_LH);
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_SET_ROUTINE, SDO_REQU, userCtrlObj[DevIdx].data.ext_dev_ctrl_task.n_routines);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	SetRoutine(&userCtrlObj[DevIdx].data.ext_dev_ctrl_task, ROUTINE_ID_EXTDEV_F_VECTOR_DECODER_RH);
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_SET_ROUTINE, SDO_REQU, userCtrlObj[DevIdx].data.ext_dev_ctrl_task.n_routines);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	SetRoutine(&userCtrlObj[DevIdx].data.ext_dev_ctrl_task, ROUTINE_ID_EXTDEV_F_VECTOR_DECODER_LH);
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_SET_ROUTINE, SDO_REQU, userCtrlObj[DevIdx].data.ext_dev_ctrl_task.n_routines);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

    TxSDO(DevIdx);
}

void SetDevTaskState_expVer(int DevIdx)
{
	DOPI_SDOUnit_t sdoUnit;
 	DOPI_ClearSDO(&sdo_msg);

	/* Set Exppack Ctrl State */
	userCtrlObj[DevIdx].data.ext_dev_ctrl_task.state = TASK_STATE_ENABLE;
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_SET_STATE, SDO_REQU, 1);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	/* Set Msg Hdlr State */
	userCtrlObj[DevIdx].data.msg_hdlr_task.state = TASK_STATE_ENABLE;
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_MSG, SDO_ID_MSG_SET_STATE, SDO_REQU, 1);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	TxSDO(DevIdx);
}


void SendDataCMtoEXT_1NE(int DevIdx, KWUnivObj_t *kwObj)
{
	DOPI_SDOUnit_t sdoUnit;
	DOPI_ClearSDO(&sdo_msg);

	userCtrlObj[DevIdx].data.thighTheta_RH = kwObj->thighTheta_RH;
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_GET_THIGH_THETA_RH, SDO_REQU, 1);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	userCtrlObj[DevIdx].data.thighTheta_LH = kwObj->thighTheta_LH;
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_GET_THIGH_THETA_LH, SDO_REQU, 1);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	userCtrlObj[DevIdx].data.theta_RH = kwObj->theta_RH;
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_GET_THETA_RH, SDO_REQU, 1);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	userCtrlObj[DevIdx].data.theta_LH = kwObj->theta_LH;
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_GET_THETA_LH, SDO_REQU, 1);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	userCtrlObj[DevIdx].data.accX_RH = kwObj->accX_RH;
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_GET_ACCX_RH, SDO_REQU, 1);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	userCtrlObj[DevIdx].data.accX_LH = kwObj->accX_LH;
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_GET_ACCX_LH, SDO_REQU, 1);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	userCtrlObj[DevIdx].data.accY_RH = kwObj->accY_RH;
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_GET_ACCY_RH, SDO_REQU, 1);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	userCtrlObj[DevIdx].data.accY_LH = kwObj->accY_LH;
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_GET_ACCY_LH, SDO_REQU, 1);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	userCtrlObj[DevIdx].data.gyrZ_RH = kwObj->gyrZ_RH;
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_GET_GYRZ_RH, SDO_REQU, 1);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	userCtrlObj[DevIdx].data.gyrZ_LH = kwObj->gyrZ_LH;
	sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_GET_GYRZ_LH, SDO_REQU, 1);
	DOPI_AppendSDO(&sdoUnit, &sdo_msg);

	// userCtrlObj[DevIdx].data.assist_level = kwObj->assist_level;
	// sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_GET_ASSIST_LEVEL, SDO_REQU, 1);
	// DOPI_AppendSDO(&sdoUnit, &sdo_msg);
	
	TxSDO(DevIdx);
}


void Send_Pvector_to_EXT_1NE(int DevIdx, uint8_t MS_ID, int16_t yd, uint16_t L, uint8_t s0, uint8_t sd, uint8_t MD_DevIdx)
{
	DOPI_SDOUnit_t sdoUnit;
	DOPI_ClearSDO(&sdo_msg);

	/* RH = 2 */
	if (MD_DevIdx == 2) {
		userCtrlObj[DevIdx].data.motionMapID = MS_ID;
		sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_MOTIONMAP_ID, SDO_REQU, 1);
		DOPI_AppendSDO(&sdoUnit, &sdo_msg);

		userCtrlObj[DevIdx].data.p_vector_yd_RH = yd;
		sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_P_VECTOR_YD_RH, SDO_REQU, 1);
		DOPI_AppendSDO(&sdoUnit, &sdo_msg);

		userCtrlObj[DevIdx].data.p_vector_L_RH = L;
		sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_P_VECTOR_L_RH, SDO_REQU, 1);
		DOPI_AppendSDO(&sdoUnit, &sdo_msg);

		userCtrlObj[DevIdx].data.p_vector_s0_RH = s0;
		sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_P_VECTOR_S0_RH, SDO_REQU, 1);
		DOPI_AppendSDO(&sdoUnit, &sdo_msg);

		userCtrlObj[DevIdx].data.p_vector_sd_RH = sd;
		sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_P_VECTOR_SD_RH, SDO_REQU, 1);
		DOPI_AppendSDO(&sdoUnit, &sdo_msg);
	}

	/* LH = 3 */
	else if (MD_DevIdx == 3) {
		userCtrlObj[DevIdx].data.motionMapID = MS_ID;
		sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_MOTIONMAP_ID, SDO_REQU, 1);
		DOPI_AppendSDO(&sdoUnit, &sdo_msg);

		userCtrlObj[DevIdx].data.p_vector_yd_LH = yd;
		sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_P_VECTOR_YD_LH, SDO_REQU, 1);
		DOPI_AppendSDO(&sdoUnit, &sdo_msg);

		userCtrlObj[DevIdx].data.p_vector_L_LH = L;
		sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_P_VECTOR_L_LH, SDO_REQU, 1);
		DOPI_AppendSDO(&sdoUnit, &sdo_msg);

		userCtrlObj[DevIdx].data.p_vector_s0_LH = s0;
		sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_P_VECTOR_S0_LH, SDO_REQU, 1);
		DOPI_AppendSDO(&sdoUnit, &sdo_msg);

		userCtrlObj[DevIdx].data.p_vector_sd_LH = sd;
		sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_P_VECTOR_SD_LH, SDO_REQU, 1);
		DOPI_AppendSDO(&sdoUnit, &sdo_msg);
	}

	TxSDO(DevIdx);
}

void Send_Fvector_to_EXT(int DevIdx, uint8_t MS_ID, uint8_t modeID, int16_t coefficient, uint16_t globalID, uint16_t delay, uint8_t MD_DevIdx)
{
	DOPI_SDOUnit_t sdoUnit;
	DOPI_ClearSDO(&sdo_msg);
	
	/* RH = 2 */
	if (MD_DevIdx == 2) {
		userCtrlObj[DevIdx].data.motionMapID = MS_ID;
		sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_MOTIONMAP_ID, SDO_REQU, 1);
		DOPI_AppendSDO(&sdoUnit, &sdo_msg);

		userCtrlObj[DevIdx].data.f_vector_modeID_RH = modeID;
		sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_F_VECTOR_MODEID_RH, SDO_REQU, 1);
		DOPI_AppendSDO(&sdoUnit, &sdo_msg);

		userCtrlObj[DevIdx].data.f_vector_coeff_RH = coefficient;
		sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_F_VECTOR_COEFFICIENT_RH, SDO_REQU, 1);
		DOPI_AppendSDO(&sdoUnit, &sdo_msg);

		userCtrlObj[DevIdx].data.f_vector_globalID_RH = globalID;
		sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_F_VECTOR_GLOBALID_RH, SDO_REQU, 1);
		DOPI_AppendSDO(&sdoUnit, &sdo_msg);

		userCtrlObj[DevIdx].data.f_vector_delay_RH = delay;
		sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_F_VECTOR_DELAY_RH, SDO_REQU, 1);
		DOPI_AppendSDO(&sdoUnit, &sdo_msg);
	}

	/* LH = 3 */
	else if (MD_DevIdx == 3) {
		userCtrlObj[DevIdx].data.motionMapID = MS_ID;
		sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_MOTIONMAP_ID, SDO_REQU, 1);
		DOPI_AppendSDO(&sdoUnit, &sdo_msg);

		userCtrlObj[DevIdx].data.f_vector_modeID_LH = modeID;
		sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_F_VECTOR_MODEID_LH, SDO_REQU, 1);
		DOPI_AppendSDO(&sdoUnit, &sdo_msg);

		userCtrlObj[DevIdx].data.f_vector_coeff_LH = coefficient;
		sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_F_VECTOR_COEFFICIENT_LH, SDO_REQU, 1);
		DOPI_AppendSDO(&sdoUnit, &sdo_msg);

		userCtrlObj[DevIdx].data.f_vector_globalID_LH = globalID;
		sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_F_VECTOR_GLOBALID_LH, SDO_REQU, 1);
		DOPI_AppendSDO(&sdoUnit, &sdo_msg);

		userCtrlObj[DevIdx].data.f_vector_delay_LH = delay;
		sdoUnit = DOPI_CreateSDOUnit(&userCtrlObj[DevIdx].devObj, TASK_ID_EXTDEV, SDO_ID_EXTDEV_F_VECTOR_DELAY_LH, SDO_REQU, 1);
		DOPI_AppendSDO(&sdoUnit, &sdo_msg);
	}

	TxSDO(DevIdx);
}

void Send_pMMG1n2(int MD_idx)
{
    DOPI_PDOUnit_t pdo_unit;
    DOPI_ClearPDO(&pdo_msg);

//    userCtrlObj[MD_idx].data.motor_auxiliary_input = pMMG;
    pdo_unit = DOPI_CreatePDOUnit(TASK_ID_MIDLEVEL, PDO_ID_MIDLEVEL_PMMG1, &RK_Sagittal.pMMG1A_press);
    DOPI_AppendPDO(&pdo_unit, &pdo_msg);

    pdo_unit = DOPI_CreatePDOUnit(TASK_ID_MIDLEVEL, PDO_ID_MIDLEVEL_PMMG1, &RK_Sagittal.pMMG1A_press);
    DOPI_AppendPDO(&pdo_unit, &pdo_msg);

    TxPDO(MD_idx);
}

void Send_pMMG3n4(int MD_idx)
{
    DOPI_PDOUnit_t pdo_unit;
    DOPI_ClearPDO(&pdo_msg);

//    userCtrlObj[MD_idx].data.motor_auxiliary_input = pMMG;
    pdo_unit = DOPI_CreatePDOUnit(TASK_ID_MIDLEVEL, PDO_ID_MIDLEVEL_PMMG3, &RK_Sagittal.pMMG3A_press);
    DOPI_AppendPDO(&pdo_unit, &pdo_msg);

    pdo_unit = DOPI_CreatePDOUnit(TASK_ID_MIDLEVEL, PDO_ID_MIDLEVEL_PMMG4, &RK_Sagittal.pMMG4A_press);
    DOPI_AppendPDO(&pdo_unit, &pdo_msg);

    TxPDO(MD_idx);
}

void Send_pMMG1(int MD_idx)
{
    DOPI_PDOUnit_t pdo_unit;
    DOPI_ClearPDO(&pdo_msg);

//    userCtrlObj[MD_idx].data.motor_auxiliary_input = pMMG;
    pdo_unit = DOPI_CreatePDOUnit(TASK_ID_MIDLEVEL, PDO_ID_MIDLEVEL_PMMG1, &RK_Sagittal.pMMG1A_press);
    DOPI_AppendPDO(&pdo_unit, &pdo_msg);

    TxPDO(MD_idx);
}

void Send_pMMG2(int MD_idx)
{
    DOPI_PDOUnit_t pdo_unit;
    DOPI_ClearPDO(&pdo_msg);

//    userCtrlObj[MD_idx].data.motor_auxiliary_input = pMMG;
    pdo_unit = DOPI_CreatePDOUnit(TASK_ID_MIDLEVEL, PDO_ID_MIDLEVEL_PMMG2, &RK_Sagittal.pMMG2A_press);
    DOPI_AppendPDO(&pdo_unit, &pdo_msg);

    TxPDO(MD_idx);
}

void Send_pMMG3(int MD_idx)
{
    DOPI_PDOUnit_t pdo_unit;
    DOPI_ClearPDO(&pdo_msg);

//    userCtrlObj[MD_idx].data.motor_auxiliary_input = pMMG;
    pdo_unit = DOPI_CreatePDOUnit(TASK_ID_MIDLEVEL, PDO_ID_MIDLEVEL_PMMG3, &RK_Sagittal.pMMG3A_press);
    DOPI_AppendPDO(&pdo_unit, &pdo_msg);

    TxPDO(MD_idx);
}

void Send_pMMG4(int MD_idx)
{
    DOPI_PDOUnit_t pdo_unit;
    DOPI_ClearPDO(&pdo_msg);

//    userCtrlObj[MD_idx].data.motor_auxiliary_input = pMMG;
    pdo_unit = DOPI_CreatePDOUnit(TASK_ID_MIDLEVEL, PDO_ID_MIDLEVEL_F_VECTOR_INPUT, &RK_Sagittal.pMMG4A_press);
    DOPI_AppendPDO(&pdo_unit, &pdo_msg);

    TxPDO(MD_idx);
}

void Send_pMMG5(int MD_idx)
{
    DOPI_PDOUnit_t pdo_unit;
    DOPI_ClearPDO(&pdo_msg);

//    userCtrlObj[MD_idx].data.motor_auxiliary_input = pMMG;
    pdo_unit = DOPI_CreatePDOUnit(TASK_ID_MIDLEVEL, PDO_ID_MIDLEVEL_PMMG4, &RK_Sagittal.pMMG4A_press);
    DOPI_AppendPDO(&pdo_unit, &pdo_msg);

    TxPDO(MD_idx);
}

#endif /* SUIT_MINICM_ENABLED */
