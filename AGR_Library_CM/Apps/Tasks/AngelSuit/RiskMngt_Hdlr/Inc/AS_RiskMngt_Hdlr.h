/*
 * AS_RiskMngt_Hdlr.h
 *
 *  Created on: Aug 30, 2024
 *      Author: Angelrobotics
 */

#ifndef APPS_TASKS_ANGELSUIT_RISKMNGT_HDLR_INC_AS_RISKMNGT_HDLR_H_
#define APPS_TASKS_ANGELSUIT_RISKMNGT_HDLR_INC_AS_RISKMNGT_HDLR_H_

#include "module.h"

#ifdef SUIT_MINICM_ENABLED

/*CDI*/
#include "data_object_common.h"
#include "risk_mngr.h"
/*IOIF*/
#include "ioif_pca9957hnmp.h"
/*App*/
#include "AS_ISI.h"
#include "AS_system_ctrl.h"

/**
 *-----------------------------------------------------------
 *              MACROS AND PREPROCESSOR DIRECTIVES
 *-----------------------------------------------------------
 * @brief Directives and macros for readability and efficiency.
 */
#define RM_RECOVERY_TRY 3
#define RM_CM_VOLT_TRESHOLD 25.2
#define RM_CM_CURR_TRESHOLD 12.5
#define RM_CM_TEMP_TRESHOLD 110
#define RM_CM_TEMP_WARNING  100
#define RM_CM_MCU_TEMP_TRESHOLD 120
#define RM_CM_MCU_TEMP_WARNING  110


/**
 *------------------------------------------------------------
 *                     TYPE DECLARATIONS
 *------------------------------------------------------------
 * @brief Custom data types and structures for the module.
 */

typedef struct _FaultArrange_t { //Service FSM을 고려하여 작성
	uint8_t  category;
	uint8_t  id;

} FaultArrange_t;

/**
 *------------------------------------------------------------
 *                      GLOBAL VARIABLES
 *------------------------------------------------------------
 * @brief Extern declarations for global variables.
 */
extern FaultArrange_t RMFlag[FAULT_QUEUE_SIZE_MAX];
extern uint8_t RM_error_led_ctrl;
extern bool rm_power_off;
/**
 *------------------------------------------------------------
 *                     FUNCTION PROTOTYPES
 *------------------------------------------------------------
 * @brief Function prototypes declaration for this module.
 */
void InitRiskMngtHdlr(void);
void RunRiskMngtHdlr(void);

void FaultIDRegister(void* param);

#endif /* SUIT_MINICM_ENABLED */

#endif /* APPS_TASKS_ANGELSUIT_RISKMNGT_HDLR_INC_AS_RISKMNGT_HDLR_H_ */
