/*
 * GSE Ethernet wire protocol.
 *
 * This is the same packed little-endian packet layout used by ground/ground.ino
 * and vehicle/vehicle.ino.  Keeping the bytes identical lets the Nucleo and
 * ESP-NOW implementations share command IDs, CRC validation, ACK semantics and
 * telemetry framing.
 */
#ifndef GSE_PROTOCOL_H
#define GSE_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define GSE_PACKET_MAGIC 0x314B4352u /* "RCK1" little endian */
#define GSE_ACK_MAGIC    0x314B4341u /* "ACK1" little endian */
#define GSE_TELEMETRY_MAGIC 0x314D4C54u /* "TLM1" little endian */

#define GSE_COMMAND_WIRE_SIZE 18u
#define GSE_ACK_WIRE_SIZE 12u
#define GSE_TELEMETRY_MAX 200u
#define GSE_TELEMETRY_WIRE_SIZE (13u + GSE_TELEMETRY_MAX + 2u)

/* Command IDs are part of the ESP-NOW protocol; do not renumber them. */
enum gse_command {
    GSE_CMD_SERVO0 = 1,
    GSE_CMD_SERVO1 = 2,
    GSE_CMD_BOTH = 3,
    GSE_CMD_IGN = 4,
    GSE_CMD_SV0_OFF = 10,
    GSE_CMD_SV0_ON = 11,
    GSE_CMD_SV1_OFF = 12,
    GSE_CMD_SV1_ON = 13,
    GSE_CMD_BOTH_OFF = 14,
    GSE_CMD_BOTH_ON = 15,
    GSE_CMD_IGN_OFF = 16,
    GSE_CMD_IGN_ARM = 17,
    GSE_CMD_IGN_ON = 18,
    GSE_CMD_ALL_OFF = 19
};

typedef struct {
    uint32_t magic;
    uint32_t token;
    uint8_t cmd;
    uint8_t mode; /* 0 = timed TEST pulse, 1 = latched LIVE state */
    uint16_t hold_ms;
    uint16_t servo0_pulse_us;
    uint16_t servo1_pulse_us;
} gse_command_packet_t;

typedef struct {
    uint32_t magic;
    uint32_t token;
    uint8_t cmd;
    uint8_t accepted;
} gse_ack_packet_t;

typedef struct {
    uint32_t magic;
    uint32_t sequence;
    uint32_t uptime_ms;
    uint8_t length;
    char data[GSE_TELEMETRY_MAX];
} gse_telemetry_packet_t;

uint16_t gse_crc16_ccitt_false(const uint8_t *data, size_t length);

bool gse_command_encode(const gse_command_packet_t *packet,
                        uint8_t out[GSE_COMMAND_WIRE_SIZE]);
bool gse_command_decode(const uint8_t *data, size_t length,
                        gse_command_packet_t *packet);

bool gse_ack_encode(const gse_ack_packet_t *packet, uint8_t out[GSE_ACK_WIRE_SIZE]);
bool gse_ack_decode(const uint8_t *data, size_t length, gse_ack_packet_t *packet);

bool gse_telemetry_encode(const gse_telemetry_packet_t *packet,
                          uint8_t out[GSE_TELEMETRY_WIRE_SIZE]);
bool gse_telemetry_decode(const uint8_t *data, size_t length,
                          gse_telemetry_packet_t *packet);

#ifdef __cplusplus
}
#endif

#endif /* GSE_PROTOCOL_H */
