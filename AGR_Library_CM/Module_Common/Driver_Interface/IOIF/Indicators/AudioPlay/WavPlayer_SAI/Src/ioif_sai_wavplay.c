/**
 *-----------------------------------------------------------
 *                      WAV File Play
 *-----------------------------------------------------------
 * @file ioif_sai_wavplay.h
 * @date Created on: Sep 19, 2023
 * @author AngelRobotics FW Team
 * @brief Code for WAV file play with SAI interface.
 *
 * Todo: Add Annotation
 *
 * @ref SAI Datasheet
 */

#include "ioif_sai_wavplay.h"


#ifdef IOIF_AUDIO_WAV_SAI_ENABLED

/**
 *-----------------------------------------------------------
 *              TYPE DEFINITIONS AND ENUMERATIONS
 *-----------------------------------------------------------
 * @brief Enumerated types and structures central to this module.
 */
#define IOIF_SD_PORT	BSP_SD1


/**
 *------------------------------------------------------------
 *                      GLOBAL VARIABLES
 *------------------------------------------------------------
 * @brief Variables accessible throughout the application.
 */

FRESULT sc_mount_res, sc_read_res, sc_write_res;

/* Declaration : FATFS variable */
FATFS 	audio_fs   __attribute__((section(".FATFS_RAMD1_data")));		//FATFS data structure works in RAM_D1(AXIRAM) with D-cache
FIL	  	audio_file __attribute__((section(".FATFS_RAMD1_data")));		//FATFS data structure works in RAM_D1(AXIRAM) with D-cache

/* Extern : Link driver (USB,SD CARD) */
extern const Diskio_drvTypeDef SD_Driver;
extern const Diskio_drvTypeDef USBH_Driver;

/* Extern : Mutex */
extern osMutexId_t SoundMutexHandle;
//extern SUIT_AudioState_t SuitAudioState;

/* Declaration : WaveFile Header */
IOIF_SAIWavFileHeader_t w_header;

bool IsAudio_Start = false;
bool audio_end = false;
/**
 *------------------------------------------------------------
 *                      STATIC VARIABLES
 *------------------------------------------------------------
 * @brief Variables local to this module.
 */

#ifdef _USE_STM32H7_DCACHE
static void DcacheForcedWT_Enable(void);
static void DcacheForcedWT_Disable(void);
#endif

static uint32_t audio_r_byte = 0;
//static uint32_t audio_w_byte = 0;

extern volatile uint32_t sai_sample_rate;
extern volatile uint32_t sai_qbuf_in;				// queue buffer index : head
extern volatile uint32_t sai_qbuf_out;				// queue buffer index : tail
extern volatile uint32_t sai_q_buf_len;			// sampling data queue buffer length calculation
extern volatile uint32_t sai_qbuf_len; 				// total size of queue buffer

extern int16_t sai_q_buf_zero[IOIF_SAI_BUF_LEN*2] __attribute__((section(".Sai1_RxBuff")));		// queue buffer for SAI
extern IOIF_SAIChannel_t sai_q_buf[IOIF_SAI_BUF_LEN]__attribute__((section(".Sai1_RxBuff")));		// 2-channel queue buffer for SAI

extern bool sai_stop;							// SAI DMA transmit start/stop (no use in DMA circular, only normal mode)
extern uint8_t sai_r_buf_dummy;

/**
 *------------------------------------------------------------
 *                 STATIC FUNCTION PROTOTYPES
 *------------------------------------------------------------
 * @brief Static Function prototypes for this module.
 */



/**
 *------------------------------------------------------------
 *                      PUBLIC FUNCTIONS
 *------------------------------------------------------------
 * @brief Functions that interface with this module.
 */


IOIF_SAIWavState_t IOIF_SAI_WavAudioFSInit(uint8_t* DrivePath, IOIF_SAIWavPlayerType_t IoType)
{
	IOIF_SAIWavState_t res = IOIF_SAI_WAV_STATUS_ERROR;
	BSP_SD_Status_t sd_status = BSP_MSD_ERROR;
	IOIF_USBState usbh_status = IOIF_USB_FAIL;

#ifdef _USE_STM32H7_DCACHE
	DcacheForcedWT_Enable();
#endif


	if(IoType == IOIF_SAI_WAVPLAY_SD)
	{
		sd_status = BSP_InitSD(IOIF_SD_PORT); 				// SD driver Init.
		if(sd_status != BSP_MSD_OK)
			return res;
		/* Linked SD Driver */
		FATFS_LinkDriver(&SD_Driver, (char*)DrivePath);		// IO driver link
	}
	else if(IoType == IOIF_SAI_WAVPLAY_USB)
	{
		usbh_status = IOIF_InitUSB(IOIF_USBH_MSC, IOIF_USB_TIM_NULL);
		if(usbh_status != IOIF_USB_OK)
			return res;
		/* Linked USB Driver */
		FATFS_LinkDriver(&USBH_Driver, (char*)DrivePath);		// IO driver link
	}
	else if(IoType == IOIF_SAI_WAVPLAY_RAM)
	{
		//Todo : will be implemented
	}
	else
		return res;


	sc_mount_res = f_mount(&audio_fs, (const TCHAR*)DrivePath, 1);									// File-system Mount
	if(sc_mount_res != FR_OK)
		return res;

#ifndef _USE_DEBUG_CLI
	res = (IOIF_SAIWavState_t)IOIF_SAI_PlaySoundInit();
#endif /*_USE_DEBUG_CLI*/

#ifdef _USE_STM32H7_DCACHE
	DcacheForcedWT_Disable();
#endif

	IOIF_WriteGPIOPin(IOIF_MAX98357_SDMODE_GPIO_PORT, IOIF_MAX98357_SDMODE_GPIO_PIN, IOIF_GPIO_PIN_RESET);	//mute off

	return res;
}


IOIF_SAIWavState_t IOIF_SAI_WavAudioFSDeInit(uint8_t* DrivePath)
{
	IOIF_SAIWavState_t res = IOIF_SAI_WAV_STATUS_ERROR;
	//bool sd_status;
	BSP_SD_Status_t sd_status;

	//sd_status = BSP_SD_DeInit();										// SD driver Init.
	sd_status = BSP_DeInitSD(IOIF_SD_PORT);
	if(sd_status != BSP_MSD_OK)
		return res;

	sc_mount_res = f_mount(NULL, (const TCHAR*)DrivePath, 0);				// File-system Unmount
	if(sc_mount_res != FR_OK)
		return res;

	return res;
}


IOIF_SAIWavState_t IOIF_SAI_GetWavFileInfo(uint8_t* DrivePath, uint8_t* filename, IOIF_SAIWavFileHeader_t* wav_header)
{
	IOIF_SAIWavState_t res = IOIF_SAI_WAV_STATUS_ERROR;

	if(!filename ||!wav_header)			//if filename or received header structure is not assigned,
		return res;

	FRESULT wavfile_open_res, wavfile_read_res;

	wavfile_open_res = f_open(&audio_file, (const TCHAR*)filename, FA_READ);
	if(wavfile_open_res == FR_OK)
	{
		wavfile_read_res = f_read(&audio_file, wav_header, sizeof(IOIF_SAIWavFileHeader_t), (unsigned int*)&audio_r_byte);		// reading header file
		if(wavfile_read_res == FR_OK)
			return res = IOIF_SAI_WAV_STATUS_OK;
	}
	return res;
}


IOIF_SAIWavState_t IOIF_SAI_PlayWaveFile(uint8_t* DrivePath, uint8_t* filename, uint16_t volume)
{
	IOIF_SAIWavState_t res = IOIF_SAI_WAV_STATUS_ERROR;
	bool IsMute = false;
	float volume_out = 0;

	if(!filename)			//filename is not assigned,
		return res;
	/* Mute On */
	IOIF_WriteGPIOPin(IOIF_MAX98357_SDMODE_GPIO_PORT, IOIF_MAX98357_SDMODE_GPIO_PIN, IOIF_GPIO_PIN_RESET);

	bool audio_first_transmit = true;
	IsAudio_Start = true;

	FRESULT wavfile_close_res, wavfile_open_res, wavfile_read_res, wavfile_seek_res;

	volatile uint32_t r_len = sai_q_buf_len;
	int16_t sound_buf_frame[sai_q_buf_len*2] ;

	/* volume control */
	volume = (volume < 0) ? 0 : ((volume > 100) ? 100 : volume);
	volume_out = volume * 0.01;

	if(volume == 0)
		IsMute = true;

#ifdef _USE_STM32H7_DCACHE
	DcacheForcedWT_Enable();
#endif

	osMutexAcquire(SoundMutexHandle, 3000);			// Mutex Lock

	//sc_mount_res = f_mount(&audio_fs, (const TCHAR*)DrivePath, 1); //mount driver

	//BSP_RunSAIDMA(BSP_SAI1, (uint8_t*) sai_q_buf_zero, &sai_r_buf_dummy, sai_q_buf_len*2, BSP_SAI_TRANSMIT_DMA);

	wavfile_open_res = f_open(&audio_file, (const TCHAR*)filename, FA_READ);
	if(wavfile_open_res == FR_OK)
	{
		wavfile_read_res = f_read(&audio_file, &w_header, sizeof(IOIF_SAIWavFileHeader_t), (unsigned int*)&audio_r_byte);		// reading header file
		wavfile_seek_res = f_lseek(&audio_file, sizeof(IOIF_SAIWavFileHeader_t));												// move the file pointer to start of voice data

		if(wavfile_read_res != FR_OK || wavfile_seek_res !=FR_OK)
			return res;

		audio_end = false;

#ifdef _USE_DEBUG_CLI
		while(audio_r_byte && CLI_KeepLoop())
#else
			while(audio_r_byte)
#endif
			{
				uint32_t buf_len;
				int32_t len;
				uint32_t q_offset;

				buf_len = ((sai_qbuf_len + sai_qbuf_in - sai_qbuf_out) % sai_qbuf_len);											//check the queue buffer available space
				buf_len = (sai_qbuf_len - buf_len) - 1;

				if (buf_len > 0)
				{
					wavfile_read_res = f_read(&audio_file, &sound_buf_frame, r_len *(2*w_header.NumChannels), (unsigned int*)&audio_r_byte);		//wave file read

					len = audio_r_byte;																								//length : number of read byte from file

					if (len != r_len*(2*w_header.NumChannels))																	//if not match the real length with calculated length
					{
						break;
					}

					q_offset = sai_qbuf_in*sai_q_buf_len;																		//queue buffer offset : head * queue buffer length

					for (uint32_t i=0; i<r_len; i++)
					{
						if (w_header.NumChannels == 2)																			//number of channel check (mono or stereo)
						{
							sai_q_buf[q_offset + i].left  = (int16_t) (volume_out * sound_buf_frame[i*2 + 0]);
							sai_q_buf[q_offset + i].right = (int16_t) (volume_out * sound_buf_frame[i*2 + 1]);
						}
						else {
							sai_q_buf[q_offset + i].left  = (int16_t) (volume_out * sound_buf_frame[i]);
							sai_q_buf[q_offset + i].right = (int16_t) (volume_out * sound_buf_frame[i]);
						}
					}

					if (((sai_qbuf_in + 1) % sai_qbuf_len) != sai_qbuf_out)														//queue buffer overflow check
					{
						sai_qbuf_in = (sai_qbuf_in+1) % sai_qbuf_len;
					}

					if(audio_first_transmit == true && IsMute == false)
					{
						/* Mute off */
						osDelay(40);
						//for(int i=0; i<10000; i++){};	//sequential delay
						IOIF_WriteGPIOPin(IOIF_MAX98357_SDMODE_GPIO_PORT, IOIF_MAX98357_SDMODE_GPIO_PIN, IOIF_GPIO_PIN_SET);
						audio_first_transmit = false;
					}
				}
			}
		//sai_stop = true;				// SAI TX complete callback stop
	}

	wavfile_close_res = f_close(&audio_file);
	if(wavfile_close_res == FR_OK)
		res = IOIF_SAI_WAV_STATUS_OK;

	//sc_mount_res = f_mount(NULL, (const TCHAR*)DrivePath, 0);				// File-system Unmount

#ifdef _USE_STM32H7_DCACHE
	DcacheForcedWT_Disable();
#endif

	osMutexRelease(SoundMutexHandle);

	audio_end = true;
	sai_stop = true;

	//	/* Mute on */
	//IOIF_WriteGPIOPin(IOIF_MAX98357_SDMODE_GPIO_PORT, IOIF_MAX98357_SDMODE_GPIO_PIN, IOIF_GPIO_PIN_RESET);

	return res;
}


/**
 *------------------------------------------------------------
 *                      STATIC FUNCTIONS
 *------------------------------------------------------------
 * @brief Functions intended for internal use within this module.
 */

#ifdef _USE_STM32H7_DCACHE
static void DcacheForcedWT_Enable(void)
{
	_CACHE_CACR |= _CACHE_FORCEWT;
}

static void DcacheForcedWT_Disable(void)
{
	_CACHE_CACR &= ~(_CACHE_FORCEWT);
}
#endif



#ifdef _USE_DEBUG_CLI
/**
 *------------------------------------------------------------
 *                      CLI FUNCTIONS
 *------------------------------------------------------------
 * @brief Functions are supported Commmand Line Interface (CLI).
 */

void CLI_RunSAIWav(cli_args_t *args)
{
	bool ret = false;

	char* filenamepStr;
	uint16_t vol = 0;
	//IOIF_SAIWavFileHeader_t* cliWavefile = {0,};
	FRESULT cliaudiomount_res = f_mount(&audio_fs, (const TCHAR*) "0:", 1);

	/* Function : Play Beep [start/error/off] */
	if(args->argc == 2 && args->cmpStr(0, "getinfo") == true)
	{
		CLI_Delay(10); //debug task 주기 1ms라서 바로 실행 시 audio fail 발생
		/* Function : Play Beep Functions */
		//if(f_mount(&audio_fs, "0:", 1) == FR_OK)
		if(cliaudiomount_res == FR_OK)
		{

			filenamepStr = args->getStr(1); // filename parser

			if(IOIF_SAI_GetWavFileInfo((uint8_t *)"0:", (uint8_t*) filenamepStr, &w_header) == IOIF_SAI_WAV_STATUS_OK)
			{
				CLI_Printf("\r\n");
				CLI_Printf(" - File Type : %s \r\n", w_header.Format);
				CLI_Printf(" - Audio Format : %d (1: PCM, 2: MS ADPCM, ...)\r\n", w_header.AudioFormat);
				CLI_Printf(" - Audio Channels : %d (1: Mono, 2: Stereo, 3: left, center, right, ...) \r\n", w_header.NumChannels);
				CLI_Printf(" - Audio Sampling Rate : %d \r\n", w_header.SampleRate);
				CLI_Printf(" - Audio Sample Frame Size : %d \r\n", w_header.BlockAlign);
				CLI_Printf(" - Audio Bits Per Sample : %d bps \r\n", w_header.BitsPerSample);
				CLI_Printf("\r\n");
			}
			else
			{
				CLI_Printf(" * File Read Fail! *  \r\n");
			}
			ret = true;
		}
		else
		{
			CLI_Printf(" * File-system Mount Fail! *  \r\n");
			ret = true;
		}
	} else if(args->argc == 3 && args->cmpStr(0, "playfile") == true)
	{
		/* Function : Play Wavefile Info. */
		CLI_Delay(10); //debug task 주기 1ms라서 바로 실행 시 audio fail 발생

		if(cliaudiomount_res == FR_OK)
		{
			filenamepStr = args->getStr(1); // filename parser
			vol = args->getData(2);

			if(IOIF_SAI_PlayWaveFile((uint8_t *)"0:", (uint8_t*)filenamepStr, vol) == IOIF_SAI_WAV_STATUS_OK)
				CLI_Printf(" * Audio Play Done *  \r\n");
			else
				CLI_Printf(" * Audio Play Fails! *  \r\n");

			ret = true;
		}
		else
		{
			CLI_Printf(" * File-system Mount Fail! *  \r\n");
			ret = true;
		}
	}

	if(ret == false)		//help
	{
		CLI_Printf(" * Audio Play - FATFS* \r\n");
		CLI_Printf("   Playing WAV audio file or beep or note through SAI \r\n");
		CLI_Printf(" * Usage * \r\n");
		CLI_Printf("   sai_fatfs getinfo [filename] \r\n");
		CLI_Printf("   sai_fatfs playfile [filename] [volume(0-100)] \r\n");
		CLI_Printf(" * Command Example * \r\n");
		CLI_Printf("   sai_fatfs playfile AudioFiles|002_gait_start.wav 50 \r\n");
	}
}

#endif /*_USE_DEBUG_CLI*/
#endif /*IOIF_AUDIO_WAV_SAI_ENABLED*/
