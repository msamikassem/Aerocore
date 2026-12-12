/******************************************************************************
 * Copyright (C) 2026 by Mohammed Kassem
 *
 * This software is provided for educational purposes.
 *
 *****************************************************************************/
/**
 * @file crsf.c
 * @brief CRSF (Crossfire) radio receiver parser
 *
 * This file parses the CRSF byte stream coming from the radio receiver.
 * Bytes are fed in one at a time. When a complete RC channels packet
 * (type 0x16) has been received, the 16 channels, each 11 bits wide and
 * packed one after the other, are unpacked and stored. The channel
 * values can then be read with CRSF_get_channel() or CRSF_get_channels().
 *
 * Packet layout:
 * byte 0      : address (CRSF_ADDRESS)
 * byte 1      : length (type + payload + CRC)
 * byte 2      : type (0x16 = RC_CHANNELS_PACKED)
 * bytes 3..24 : 22 bytes of packed channel data (16 channels x 11 bits)
 * byte 25     : CRC
 *
 * @author Mohammed Kassem
 * @date 10/09/2026
 *
 */


#include "manual_tune.h"




#include "crsf.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>

// Parser state
static uint8_t packet[CRSF_MAX_PACKET_SIZE];    // packet being received
static uint8_t packet_index = 0;                       // next free position in packet
static uint8_t length = 0;                      // length byte of the packet

// Latest decoded channel values (11 bits each)
static uint16_t channels[CRSF_RC_CHANNEL_COUNT];

static uint8_t CRSF_crc8(const uint8_t *data, uint8_t length);   // defined further down


static void CRSF_decode_channels(void)
{
    // Channels start at byte 4
    uint8_t *data = &packet[3];

    for (int i = 0; i < CRSF_RC_CHANNEL_COUNT; i++)
    {
        // Each channel uses 11 bits
        // Find where this channel starts
        uint16_t bit_position = i * 11;

        // Find which byte contains the start of the channel
        uint8_t byte_position = bit_position / 8;

        // Find the bit location from the byte
        uint8_t bit_offset = bit_position % 8;

        // Read 3 bytes
        // 11 bit channel can cross into 3 bytes
        uint32_t value = data[byte_position] | ((uint32_t)data[byte_position + 1] << 8) | ((uint32_t)data[byte_position + 2] << 16);

        // Move the channel bits to the right and keep the lowest 11 bits
        channels[i] =
            (value >> bit_offset) & 0x07FF;
    }
}


uint8_t CRSF_process_byte(uint8_t byte)
{
    // Waiting for the start of a packet.
    if (packet_index == 0)
    {
        if (byte != CRSF_ADDRESS)
        {
            return 0;
        }

        packet[packet_index++] = byte;

        return 0;
    }


    // Second byte contains the packet length.
    if (packet_index == 1)
    {
        length = byte;

        /*
         A CRSF packet cannot be shorter
         than 2 bytes after the length byte,
         or larger than 62 bytes
        */
        if (length < 2 || length > 62)
        {
        	packet_index = 0;

            return 0;
        }

        packet[packet_index++] = byte;

        return 0;
    }


    // Store the rest of the packet.
    packet[packet_index++] = byte;


    // Check if the complete packet has been received
    if (packet_index == length + 2)
    {
        /*
         Check if this is an RC channel packet
         0x16 = RC_CHANNELS_PACKED
         length 24 = 1 type + 22 channel bytes + 1 CRC
         */
        if (packet[2] == CRSF_RC_CHANNELS &&
            length == 24)
        {
            packet_index = 0;

            // Drop corrupted frames: the CRC covers type + payload
            if (CRSF_crc8(&packet[2], length - 1) != packet[length + 1])
            {
                return 0;
            }

            CRSF_decode_channels();

            return 1;
        }

        // Packet was valid, but it was a different CRSF packet type
        packet_index = 0;

        return 0;
    }


    return 0;
}


uint16_t CRSF_get_channel(uint8_t channel)
{
    // Channel numbers are 1 to 16
    if (channel < 1 || channel > 16)
    {
        return 0;
    }

    return channels[channel - 1];
}


void CRSF_get_channels(uint16_t output[16])
{
    for (int i = 0; i < 16; i++)
    {
        output[i] = channels[i];
    }
}

/**
 * @brief Calculate the CRSF CRC-8 checksum
 */
static uint8_t CRSF_crc8(const uint8_t *data, uint8_t length)
{
    uint8_t crc = 0;

    for (uint8_t i = 0; i < length; i++)
    {
        crc ^= data[i];

        for (uint8_t bit = 0; bit < 8; bit++)
        {
            if (crc & 0x80)
            {
                crc = (crc << 1) ^ 0xD5;
            }
            else
            {
                crc = crc << 1;
            }
        }
    }

    return crc;
}



uint8_t CRSF_build_attitude(uint8_t *packet, float roll_rad, float pitch_rad, float yaw_rad)
{
    // Convert radians to CRSF attitude units
    int16_t roll  = (int16_t)(roll_rad  * 10000.0f);
    int16_t pitch = (int16_t)(pitch_rad * 10000.0f);
    int16_t yaw   = (int16_t)(yaw_rad   * 10000.0f);

    // Packet header
    packet[0] = CRSF_ADDRESS;  	// Flight controller address
    packet[1] = 8;      		// Type + payload + CRC
    packet[2] = CRSF_RC_TELEM;  // Attitude telemetry

    // Pitch: high byte first
    packet[3] = (uint8_t)(pitch >> 8);
    packet[4] = (uint8_t)pitch;

    // Roll: high byte first
    packet[5] = (uint8_t)(roll >> 8);
    packet[6] = (uint8_t)roll;

    // Yaw: high byte first
    packet[7] = (uint8_t)(yaw >> 8);
    packet[8] = (uint8_t)yaw;

    // CRC covers the type and payload
    packet[9] = CRSF_crc8(&packet[2], 7);

    //length
    return 10;
}

#define CRSF_PID_PACKET_SIZE 56U
#define CRSF_TYPE_ARDUPILOT  0x80U
#define CRSF_SUBTYPE_TEXT    0xF1U



#define CRSF_ADDR_FC        0xC8U
#define CRSF_TYPE_FLIGHT_MODE 0x21U

// Integer -> text. D is tiny (max 0.002), so it gets more decimals.
void CRSF_pid_text(char *out, size_t size, pid_sel_t sel, const Control *c)
{
    switch (sel)
    {
    case PID_SEL_P:
    	snprintf(out, size, "P: %.3f", c->roll_rate.kp);

    	break;
    case PID_SEL_I:
    	snprintf(out, size, "I: %.3f", c->roll_rate.ki);

    	break;
    default:
    	snprintf(out, size, "D: %.5f", c->roll_rate.kd);

    	break;
    }
}

// Generic text -> FM frame. Reusable for flight mode or anything else
uint8_t CRSF_build_fm_frame(uint8_t *packet, const char *text)
{
    size_t n = strlen(text);
    if (n > 40U) n = 40U;                       // stay well under the 64-byte limit

    packet[0] = CRSF_ADDR_FC;
    packet[1] = (uint8_t)(n + 3U);              // type + text + NUL + CRC
    packet[2] = CRSF_TYPE_FLIGHT_MODE;
    memcpy(&packet[3], text, n);
    packet[3U + n] = 0U;                        // NUL terminator
    packet[4U + n] = CRSF_crc8(&packet[2], (uint8_t)(n + 2U));

    return (uint8_t)(n + 5U);                   // total bytes to send
}
