

#ifndef DATA_CTRL_INC_AS_DATA_CTRL_H_
#define DATA_CTRL_INC_AS_DATA_CTRL_H_

#include <inttypes.h>

#include "main.h"

#include "module.h"

#ifdef SUIT_MINICM_ENABLED

#include "data_object_common.h"
#include "ioif_sai_wavplay.h"
#include "ioif_fatfs.h"
#include "ring_buffer.h"

#include "AS_whole_body_ctrl.h"
#include "ioif_pca9957hnmp.h"

#include "ioif_usb_common.h"
#include "csv_parser.h"


/**
 *-----------------------------------------------------------
 *              MACROS AND PREPROCESSOR DIRECTIVES
 *-----------------------------------------------------------
 * @brief Directives and macros for readability and efficiency.
 */

#define CONSTANT_TO_STRING(constant) ConstantToString(constant)


/**
 *------------------------------------------------------------
 *                     TYPE DECLARATIONS
 *------------------------------------------------------------
 * @brief Custom data types and structures for the module.
 */

typedef enum {
    DATA_SAVE_OFF,
    DATA_SAVE_ON,
    DATA_SAVE_ABORT
} dataSaveFlag_t;

typedef enum {
	AUDIO_INVALID,
	AUDIO_BEEP_MODE,
	AUDIO_FILE_PLAY,
} audioType_t;


/**
 *------------------------------------------------------------
 *                      GLOBAL VARIABLES
 *------------------------------------------------------------
 * @brief Extern declarations for global variables.
 */


extern osMutexId_t SDIOmutexHandle;

extern FATFS        fatfsObj;
extern IOIF_FILE_t  fileObj;

extern dataSaveFlag_t dataSaveMode;

extern uint16_t audioVolume;
extern audioType_t audioOutputMode;

/**
 *------------------------------------------------------------
 *                     FUNCTION PROTOTYPES
 *------------------------------------------------------------
 * @brief Function prototypes declaration for this module.
 */

void InitDataCtrl(void);
void RunDataCtrl(void);


#endif /* SUIT_MINICM_ENABLED */

#endif /* APPS_TASKS_ANGELSUIT_DATA_CTRL_INC_AS_DATA_CTRL_H_ */
