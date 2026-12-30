/*
    The MIT License
    Copyright (c) 2025 ElmueSoft / Nakanishi Kiyomaro / Normadotcom
    https://netcult.ch/elmue/CANable Firmware Update
*/

#pragma once

#include "settings.h"

#define PROFILE_MAGIC               0x504E4143u // "CANP"
#define PROFILE_VERSION             1u
#define FAILSAFE_FLASH_INDEX        0u          // Reserved flash page 0

typedef enum
{
    PRF_FlagApplyOnBoot    = 0x01,
    PRF_FlagApplyOnSuspend = 0x02,
    PRF_FlagRestoreOnClose = 0x04,
    PRF_FlagDefault        = PRF_FlagApplyOnBoot | PRF_FlagApplyOnSuspend | PRF_FlagRestoreOnClose,
} eProfileFlags;

typedef enum
{
    PRF_ChOff = 0,
    PRF_ChListenOnly,
    PRF_ChNormal,
} eProfileChMode;

typedef enum
{
    PRF_ChFlagFD        = 0x01,
    PRF_ChFlagTerm      = 0x02,
    PRF_ChFlagOneShot   = 0x04,
} eProfileChFlags;

typedef enum
{
    PRF_RuleEnabled     = 0x01,
    PRF_RuleExtended    = 0x02,
    PRF_RuleBlock       = 0x04,
} eProfileRuleFlags;

typedef struct
{
    uint32_t prop;
    uint32_t seg1;
    uint32_t seg2;
    uint32_t sjw;
    uint32_t brp;
} __packed kProfileBitTiming;

typedef struct
{
    kProfileBitTiming nominal;
    kProfileBitTiming data;
    uint8_t           channel_id;
    uint8_t           mode;
    uint8_t           flags;
    uint8_t           reserved;
} __packed kProfileChannel;

typedef struct
{
    uint32_t filter;
    uint32_t mask;
    uint8_t  src_channel;
    uint8_t  dest_channel;
    uint8_t  flags;
    uint8_t  reserved;
} __packed kProfileBridgeRule;

typedef struct
{
    uint32_t magic;
    uint16_t version;
    uint16_t size;
    uint16_t channel_count;
    uint16_t rule_count;
    uint32_t flags;         // eProfileFlags (0 treated as PRF_FlagDefault)
    uint32_t crc32;         // IEEE 802.3 CRC-32 computed with this field = 0
} __packed kProfileHeader;

bool      failsafe_has_valid_profile();
eFeedback failsafe_get_profile_raw(const uint8_t** data_ptr, uint16_t* data_len);
eFeedback failsafe_set_profile_raw(uint8_t* buffer, uint16_t data_len);
bool      failsafe_apply_boot();
bool      failsafe_apply_suspend();
void      failsafe_restore_channel(uint8_t channel);
