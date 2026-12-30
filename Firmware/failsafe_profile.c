/*
    The MIT License
    Copyright (c) 2025 ElmueSoft / Nakanishi Kiyomaro / Normadotcom
    https://netcult.ch/elmue/CANable Firmware Update
*/

#include <stddef.h>
#include "failsafe_profile.h"
#include "system.h"
#include "can.h"
#include "utils.h"

extern eUserFlags GLB_UserFlags[CHANNEL_COUNT];

static uint32_t failsafe_effective_flags(uint32_t flags)
{
    return (flags == 0) ? PRF_FlagDefault : flags;
}

// Compute IEEE 802.3 CRC-32 over data[0..len-1], treating kProfileHeader.crc32 as zero.
// Byte-by-byte access is alignment-safe for flash addresses at (flash_addr + 2) on Cortex-M0+.
static uint32_t failsafe_calc_crc32(const uint8_t* data, uint16_t len)
{
    uint32_t crc = 0xFFFFFFFFu;
    const uint16_t crc_off = (uint16_t)offsetof(kProfileHeader, crc32);

    for (uint16_t i = 0; i < len; i++)
    {
        uint8_t byte = (i >= crc_off && i < crc_off + 4u) ? 0u : data[i];
        crc ^= byte;
        for (int b = 0; b < 8; b++)
        {
            if (crc & 1u) crc = (crc >> 1) ^ 0xEDB88320u;
            else          crc >>= 1;
        }
    }
    return ~crc;
}

static eFeedback failsafe_validate(const uint8_t* data, uint16_t len, bool allow_zero_crc)
{
    if (data == NULL || len < sizeof(kProfileHeader) || len > MAX_FLASH_DATA_LEN)
        return FBK_InvalidParameter;

    kProfileHeader hdr;
    memcpy(&hdr, data, sizeof(hdr));

    if (hdr.magic != PROFILE_MAGIC || hdr.version != PROFILE_VERSION)
        return FBK_InvalidParameter;

    if (hdr.size != len)
        return FBK_InvalidParameter;

    if ((hdr.flags & ~(uint32_t)PRF_FlagDefault) != 0)
        return FBK_InvalidParameter;

    if (hdr.channel_count > CHANNEL_COUNT)
        return FBK_ParamOutOfRange;

#if CHANNEL_COUNT > 1
    if (hdr.rule_count > CHANNEL_COUNT * MAX_BRIDGE_FILTERS)
        return FBK_ParamOutOfRange;
#else
    if (hdr.rule_count > 0)
        return FBK_UnsupportedFeature;
#endif

    uint32_t expected_size = sizeof(kProfileHeader)
                           + (uint32_t)hdr.channel_count * sizeof(kProfileChannel)
                           + (uint32_t)hdr.rule_count    * sizeof(kProfileBridgeRule);
    if (expected_size != hdr.size)
        return FBK_InvalidParameter;

    if (!allow_zero_crc || hdr.crc32 != 0)
    {
        if (failsafe_calc_crc32(data, len) != hdr.crc32)
            return FBK_InvalidParameter;
    }

    // Validate channels
    uint32_t seen_channels = 0;
    const uint8_t* ch_base = data + sizeof(kProfileHeader);
    for (uint16_t i = 0; i < hdr.channel_count; i++)
    {
        kProfileChannel ch;
        memcpy(&ch, ch_base + i * sizeof(kProfileChannel), sizeof(ch));

        if (ch.channel_id >= CHANNEL_COUNT || ch.reserved != 0)
            return FBK_ParamOutOfRange;

        if (seen_channels & (1u << ch.channel_id))
            return FBK_InvalidParameter; // duplicate channel entry
        seen_channels |= (1u << ch.channel_id);

        if (ch.mode > PRF_ChNormal)
            return FBK_InvalidParameter;

        if ((ch.flags & ~(PRF_ChFlagFD | PRF_ChFlagTerm | PRF_ChFlagOneShot)) != 0)
            return FBK_InvalidParameter;

        if (ch.mode != PRF_ChOff)
        {
            if (ch.nominal.prop > 0xFFFFu || ch.nominal.seg1 > 0xFFFFu)
                return FBK_ParamOutOfRange;

            eFeedback fbk = can_validate_bit_timing(false, ch.nominal.brp,
                                                    ch.nominal.prop + ch.nominal.seg1,
                                                    ch.nominal.seg2, ch.nominal.sjw);
            if (fbk != FBK_Success)
                return fbk;

            if (ch.flags & PRF_ChFlagFD)
            {
                if (ch.data.prop > 0xFFFFu || ch.data.seg1 > 0xFFFFu)
                    return FBK_ParamOutOfRange;

                fbk = can_validate_bit_timing(true, ch.data.brp,
                                              ch.data.prop + ch.data.seg1,
                                              ch.data.seg2, ch.data.sjw);
                if (fbk != FBK_Success)
                    return fbk;
            }
        }
    }

    // Validate bridge rules
#if CHANNEL_COUNT > 1
    uint8_t src_rule_count[CHANNEL_COUNT] = {0};
    const uint8_t* rule_base = ch_base + hdr.channel_count * sizeof(kProfileChannel);
    for (uint16_t i = 0; i < hdr.rule_count; i++)
    {
        kProfileBridgeRule rule;
        memcpy(&rule, rule_base + i * sizeof(kProfileBridgeRule), sizeof(rule));

        if (rule.src_channel >= CHANNEL_COUNT ||
            rule.dest_channel >= CHANNEL_COUNT ||
            rule.src_channel == rule.dest_channel ||
            rule.reserved != 0)
            return FBK_ParamOutOfRange;

        if ((rule.flags & ~(PRF_RuleEnabled | PRF_RuleExtended | PRF_RuleBlock)) != 0)
            return FBK_InvalidParameter;

        if (rule.flags & PRF_RuleEnabled)
        {
            if (src_rule_count[rule.src_channel] >= MAX_BRIDGE_FILTERS)
                return FBK_ParamOutOfRange;
            src_rule_count[rule.src_channel]++;
        }

        uint32_t max_id = (rule.flags & PRF_RuleExtended) ? 0x1FFFFFFFu : 0x7FFu;
        if (rule.filter > max_id || rule.mask > max_id)
            return FBK_ParamOutOfRange;
    }
#endif

    return FBK_Success;
}

static bool failsafe_load_from_flash(const uint8_t** data_ptr, kProfileHeader* hdr_out)
{
    uint32_t flash_addr = system_get_reserved_flash_addr(FAILSAFE_FLASH_INDEX);
    if (flash_addr == 0)
        return false;

    uint16_t stored_len = ((const uint16_t*)flash_addr)[0];
    if (stored_len == 0xFFFFu || stored_len < sizeof(kProfileHeader) || stored_len > MAX_FLASH_DATA_LEN)
        return false;

    const uint8_t* data = (const uint8_t*)(flash_addr + 2);
    if (failsafe_validate(data, stored_len, false) != FBK_Success)
        return false;

    if (data_ptr) *data_ptr = data;
    if (hdr_out)  memcpy(hdr_out, data, sizeof(*hdr_out));
    return true;
}

static void failsafe_apply_channel(const uint8_t* data, const kProfileHeader* hdr, uint8_t channel)
{
    const uint8_t* ch_base = data + sizeof(kProfileHeader);
    bool found = false;
    kProfileChannel ch = {0};

    for (uint16_t i = 0; i < hdr->channel_count; i++)
    {
        memcpy(&ch, ch_base + i * sizeof(kProfileChannel), sizeof(ch));
        if (ch.channel_id == channel)
        {
            found = true;
            break;
        }
    }

    if (!found || ch.mode == PRF_ChOff)
    {
        can_close(channel);
        can_set_termination(channel, false);
        return;
    }

    // Prepare clean staged config for autonomous open
    can_detach_host(channel);

    // Autonomous failsafe always enables auto bus-off recovery; retransmit unless OneShot
    GLB_UserFlags[channel] = USR_AutoRecover | ((ch.flags & PRF_ChFlagOneShot) ? 0u : USR_Retransmit);

    if (can_set_bit_timing(channel, false, ch.nominal.brp,
                           ch.nominal.prop + ch.nominal.seg1,
                           ch.nominal.seg2, ch.nominal.sjw) != FBK_Success)
    {
        can_close(channel);
        return;
    }

    if (ch.flags & PRF_ChFlagFD)
    {
        if (can_set_bit_timing(channel, true, ch.data.brp,
                               ch.data.prop + ch.data.seg1,
                               ch.data.seg2, ch.data.sjw) != FBK_Success)
        {
            can_close(channel);
            return;
        }
    }

    // Best-effort termination (ignored if board has no hardware termination pin)
    can_set_termination(channel, (ch.flags & PRF_ChFlagTerm) != 0);

    uint32_t open_mode = (ch.mode == PRF_ChListenOnly) ? FDCAN_MODE_BUS_MONITORING : FDCAN_MODE_NORMAL;
    if (can_open(channel, open_mode, false) != FBK_Success)
    {
        can_close(channel);
        return;
    }

#if CHANNEL_COUNT > 1
    // Replace bridge rules for this source channel
    can_set_bridge_filter(channel, 0, 0xFF, false, false, false, 0, 0);

    uint8_t next_idx = 0;
    const uint8_t* rule_base = ch_base + hdr->channel_count * sizeof(kProfileChannel);
    for (uint16_t i = 0; i < hdr->rule_count; i++)
    {
        kProfileBridgeRule rule;
        memcpy(&rule, rule_base + i * sizeof(kProfileBridgeRule), sizeof(rule));

        if (rule.src_channel == channel && (rule.flags & PRF_RuleEnabled))
        {
            can_set_bridge_filter(channel, rule.dest_channel, next_idx++, true,
                                  (rule.flags & PRF_RuleExtended) != 0,
                                  (rule.flags & PRF_RuleBlock)    != 0,
                                  rule.filter, rule.mask);
        }
    }
#endif

    // Mark channel as running the exact failsafe profile
    can_mark_failsafe(channel, true);
}

// ===================================================================================================
//                                          Public API
// ===================================================================================================

bool failsafe_has_valid_profile()
{
    return failsafe_load_from_flash(NULL, NULL);
}

eFeedback failsafe_get_profile_raw(const uint8_t** data_ptr, uint16_t* data_len)
{
    uint32_t flash_addr = system_get_reserved_flash_addr(FAILSAFE_FLASH_INDEX);
    if (flash_addr == 0)
        return FBK_ParamOutOfRange;

    const uint8_t* data = NULL;
    kProfileHeader hdr;
    if (!failsafe_load_from_flash(&data, &hdr))
    {
        *data_ptr = NULL;
        *data_len = 0;
        return FBK_Success;
    }

    *data_ptr = data;
    *data_len = hdr.size;
    return FBK_Success;
}

eFeedback failsafe_set_profile_raw(uint8_t* buffer, uint16_t data_len)
{
    eFeedback fbk;
    if (data_len == 0)
    {
        fbk = system_write_reserved_flash(FAILSAFE_FLASH_INDEX, buffer, 0);
    }
    else
    {
        fbk = failsafe_validate(buffer, data_len, true);
        if (fbk != FBK_Success)
            return fbk;

        kProfileHeader hdr;
        memcpy(&hdr, buffer, sizeof(hdr));
        if (hdr.crc32 == 0)
        {
            hdr.crc32 = failsafe_calc_crc32(buffer, data_len);
            memcpy(buffer + offsetof(kProfileHeader, crc32), &hdr.crc32, sizeof(hdr.crc32));
        }

        fbk = system_write_reserved_flash(FAILSAFE_FLASH_INDEX, buffer, data_len);
    }

    if (fbk == FBK_Success)
    {
        // Stored profile changed: invalidate cached in_failsafe state so future restore/suspend re-applies
        for (uint8_t C = 0; C < CHANNEL_COUNT; C++)
        {
            can_mark_failsafe(C, false);
        }
    }
    return fbk;
}

bool failsafe_apply_boot()
{
    const uint8_t* data = NULL;
    kProfileHeader hdr;
    if (!failsafe_load_from_flash(&data, &hdr))
        return false;

    if ((failsafe_effective_flags(hdr.flags) & PRF_FlagApplyOnBoot) == 0)
        return false;

    for (uint8_t C = 0; C < CHANNEL_COUNT; C++)
    {
        failsafe_apply_channel(data, &hdr, C);
    }
    return can_is_any_open();
}

bool failsafe_apply_suspend()
{
    can_detach_all_hosts();

    const uint8_t* data = NULL;
    kProfileHeader hdr;
    if (!failsafe_load_from_flash(&data, &hdr))
    {
        can_close_all();
        return false;
    }

    if ((failsafe_effective_flags(hdr.flags) & PRF_FlagApplyOnSuspend) == 0)
    {
        // Do not apply failsafe to host-opened channels on suspend,
        // but preserve channels already running autonomous failsafe (e.g. from boot without USB).
        for (uint8_t C = 0; C < CHANNEL_COUNT; C++)
        {
            if (can_is_open(C) && !can_is_in_failsafe(C))
                can_close(C);
        }
        return can_is_any_open();
    }

    for (uint8_t C = 0; C < CHANNEL_COUNT; C++)
    {
        if (can_is_open(C) && can_is_in_failsafe(C))
            continue; // already in exact failsafe state

        failsafe_apply_channel(data, &hdr, C);
    }
    return can_is_any_open();
}

void failsafe_restore_channel(uint8_t channel)
{
    can_detach_host(channel);

    const uint8_t* data = NULL;
    kProfileHeader hdr;
    if (failsafe_load_from_flash(&data, &hdr) &&
        (failsafe_effective_flags(hdr.flags) & PRF_FlagRestoreOnClose) != 0)
    {
        if (can_is_open(channel) && can_is_in_failsafe(channel))
            return; // already in exact failsafe state

        failsafe_apply_channel(data, &hdr, channel);
    }
    else
    {
        can_close(channel);
    }
}
