/*
    The MIT License
    Copyright (c) 2025 ElmueSoft / Nakanishi Kiyomaro / Normadotcom
    https://netcult.ch/elmue/CANable Firmware Update
*/

#pragma once
#include "settings.h"

bool HAL_PCD_Is_Suspended();
bool HAL_PCD_Consume_Suspend_Event();
bool HAL_PCD_Consume_Disconnect_Event();
void HAL_PCD_Set_Disconnect_Event();
bool USBD_LL_ConfigurePMA(uint8_t endpoint, bool doublebuf, uint32_t* pmaadress, uint32_t bufsize);

#define USBD_DEBUG_LEVEL    0

/* #define for FS and HS identification */
#define DEVICE_FS 		    0


/** Alias for delay. */
#define USBD_Delay          HAL_Delay

/* DEBUG macros */

#if (USBD_DEBUG_LEVEL > 0)
#define USBD_UsrLog(...)    printf(__VA_ARGS__);\
                            printf("\n");
#else
#define USBD_UsrLog(...)
#endif

#if (USBD_DEBUG_LEVEL > 1)

#define USBD_ErrLog(...)    printf("ERROR: ") ;\
                            printf(__VA_ARGS__);\
                            printf("\n");
#else
#define USBD_ErrLog(...)
#endif

#if (USBD_DEBUG_LEVEL > 2)
#define USBD_DbgLog(...)    printf("DEBUG : ") ;\
                            printf(__VA_ARGS__);\
                            printf("\n");
#else
#define USBD_DbgLog(...)
#endif



