/* SPDX-License-Identifier: Apache-2.0 */

#include "gse/protocol.h"

#include <string.h>

static uint32_t read_le32(const uint8_t *data)
{
    return (uint32_t)data[0] |
           ((uint32_t)data[1] << 8) |
           ((uint32_t)data[2] << 16) |
           ((uint32_t)data[3] << 24);
}

static uint16_t read_le16(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

static void write_le32(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
    data[2] = (uint8_t)(value >> 16);
    data[3] = (uint8_t)(value >> 24);
}

static void write_le16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
}

uint16_t gse_crc16_ccitt_false(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xffffu;

    for (size_t i = 0; i < length; ++i) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (unsigned int bit = 0; bit < 8; ++bit) {
            crc = (crc & 0x8000u) != 0u
                      ? (uint16_t)((uint16_t)(crc << 1) ^ 0x1021u)
                      : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

bool gse_command_encode(const gse_command_packet_t *packet,
                        uint8_t out[GSE_COMMAND_WIRE_SIZE])
{
    if (packet == NULL || out == NULL || packet->magic != GSE_PACKET_MAGIC ||
        packet->token == 0u || packet->mode > 1u) {
        return false;
    }

    write_le32(out + 0, packet->magic);
    write_le32(out + 4, packet->token);
    out[8] = packet->cmd;
    out[9] = packet->mode;
    write_le16(out + 10, packet->hold_ms);
    write_le16(out + 12, packet->servo0_pulse_us);
    write_le16(out + 14, packet->servo1_pulse_us);
    write_le16(out + 16, gse_crc16_ccitt_false(out, 16));
    return true;
}

bool gse_command_decode(const uint8_t *data, size_t length,
                        gse_command_packet_t *packet)
{
    if (data == NULL || packet == NULL || length != GSE_COMMAND_WIRE_SIZE) {
        return false;
    }

    gse_command_packet_t decoded = {
        .magic = read_le32(data),
        .token = read_le32(data + 4),
        .cmd = data[8],
        .mode = data[9],
        .hold_ms = read_le16(data + 10),
        .servo0_pulse_us = read_le16(data + 12),
        .servo1_pulse_us = read_le16(data + 14),
    };

    if (decoded.magic != GSE_PACKET_MAGIC || decoded.token == 0u ||
        decoded.mode > 1u ||
        read_le16(data + 16) != gse_crc16_ccitt_false(data, 16)) {
        return false;
    }

    *packet = decoded;
    return true;
}

bool gse_ack_encode(const gse_ack_packet_t *packet, uint8_t out[GSE_ACK_WIRE_SIZE])
{
    if (packet == NULL || out == NULL || packet->magic != GSE_ACK_MAGIC ||
        packet->accepted > 1u) {
        return false;
    }

    write_le32(out + 0, packet->magic);
    write_le32(out + 4, packet->token);
    out[8] = packet->cmd;
    out[9] = packet->accepted;
    write_le16(out + 10, gse_crc16_ccitt_false(out, 10));
    return true;
}

bool gse_ack_decode(const uint8_t *data, size_t length, gse_ack_packet_t *packet)
{
    if (data == NULL || packet == NULL || length != GSE_ACK_WIRE_SIZE) {
        return false;
    }

    gse_ack_packet_t decoded = {
        .magic = read_le32(data),
        .token = read_le32(data + 4),
        .cmd = data[8],
        .accepted = data[9],
    };

    if (decoded.magic != GSE_ACK_MAGIC || decoded.token == 0u ||
        decoded.accepted > 1u ||
        read_le16(data + 10) != gse_crc16_ccitt_false(data, 10)) {
        return false;
    }

    *packet = decoded;
    return true;
}

bool gse_telemetry_encode(const gse_telemetry_packet_t *packet,
                          uint8_t out[GSE_TELEMETRY_WIRE_SIZE])
{
    if (packet == NULL || out == NULL || packet->magic != GSE_TELEMETRY_MAGIC ||
        packet->length == 0u || packet->length > GSE_TELEMETRY_MAX) {
        return false;
    }

    write_le32(out + 0, packet->magic);
    write_le32(out + 4, packet->sequence);
    write_le32(out + 8, packet->uptime_ms);
    out[12] = packet->length;
    memcpy(out + 13, packet->data, packet->length);
    /* Match the ESP32 packet: bytes after length are zero padded. */
    memset(out + 13 + packet->length, 0,
           GSE_TELEMETRY_MAX - packet->length + 2u);
    write_le16(out + 13 + GSE_TELEMETRY_MAX,
               gse_crc16_ccitt_false(out, 13u + GSE_TELEMETRY_MAX));
    return true;
}

bool gse_telemetry_decode(const uint8_t *data, size_t length,
                          gse_telemetry_packet_t *packet)
{
    if (data == NULL || packet == NULL || length != GSE_TELEMETRY_WIRE_SIZE) {
        return false;
    }

    gse_telemetry_packet_t decoded = {
        .magic = read_le32(data),
        .sequence = read_le32(data + 4),
        .uptime_ms = read_le32(data + 8),
        .length = data[12],
    };

    if (decoded.magic != GSE_TELEMETRY_MAGIC || decoded.length == 0u ||
        decoded.length > GSE_TELEMETRY_MAX ||
        read_le16(data + 13 + GSE_TELEMETRY_MAX) !=
            gse_crc16_ccitt_false(data, 13u + GSE_TELEMETRY_MAX)) {
        return false;
    }

    memcpy(decoded.data, data + 13, GSE_TELEMETRY_MAX);
    decoded.data[GSE_TELEMETRY_MAX] = '\0';
    for (size_t i = 0; i < decoded.length; ++i) {
        if ((uint8_t)decoded.data[i] < 32u || (uint8_t)decoded.data[i] > 126u) {
            return false;
        }
    }

    *packet = decoded;
    return true;
}
