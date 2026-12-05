/* SPDX-License-Identifier: Apache-2.0 */

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "gse/protocol.h"

static void test_crc_known_vector(void)
{
	static const uint8_t input[] = "123456789";
	assert(gse_crc16_ccitt_false(input, sizeof(input) - 1u) == 0x29b1u);
}

static void test_command_fixture_matches_python(void)
{
	/* Produced by controller/src/ethernet_protocol.py for
	 * SV0_ON:1860,1860 with token 0x12345678.
	 */
	static uint8_t fixture[GSE_COMMAND_WIRE_SIZE] = {
		0x52, 0x43, 0x4b, 0x31, 0x78, 0x56, 0x34, 0x12,
		0x0b, 0x01, 0xf4, 0x01, 0x44, 0x07, 0x44, 0x07,
		0x06, 0x56,
	};
	gse_command_packet_t packet;

	assert(gse_command_decode(fixture, sizeof(fixture), &packet));
	assert(packet.magic == GSE_PACKET_MAGIC);
	assert(packet.token == 0x12345678u);
	assert(packet.cmd == GSE_CMD_SV0_ON);
	assert(packet.mode == 1u);
	assert(packet.hold_ms == 500u);
	assert(packet.servo0_pulse_us == 1860u);
	assert(packet.servo1_pulse_us == 1860u);

	uint8_t encoded[GSE_COMMAND_WIRE_SIZE];
	assert(gse_command_encode(&packet, encoded));
	assert(memcmp(encoded, fixture, sizeof(fixture)) == 0);

	fixture[16] ^= 1u;
	assert(!gse_command_decode(fixture, sizeof(fixture), &packet));
}

static void test_ack_round_trip(void)
{
	gse_ack_packet_t input = {
		.magic = GSE_ACK_MAGIC,
		.token = 0x12345678u,
		.cmd = GSE_CMD_SV0_ON,
		.accepted = 1u,
	};
	gse_ack_packet_t output;
	uint8_t data[GSE_ACK_WIRE_SIZE];

	assert(gse_ack_encode(&input, data));
	assert(gse_ack_decode(data, sizeof(data), &output));
	assert(output.token == input.token && output.cmd == input.cmd);
	assert(output.accepted == input.accepted);
	data[10] ^= 1u;
	assert(!gse_ack_decode(data, sizeof(data), &output));
}

static void test_telemetry_round_trip(void)
{
	gse_telemetry_packet_t input = {
		.magic = GSE_TELEMETRY_MAGIC,
		.sequence = 42u,
		.uptime_ms = 1000u,
		.length = 3u,
		.data = "a,b",
	};
	gse_telemetry_packet_t output;
	uint8_t data[GSE_TELEMETRY_WIRE_SIZE];

	assert(gse_telemetry_encode(&input, data));
	assert(gse_telemetry_decode(data, sizeof(data), &output));
	assert(output.sequence == 42u && output.uptime_ms == 1000u);
	assert(output.length == 3u && memcmp(output.data, "a,b", 3u) == 0);
	data[13] = 0x1fu;
	assert(!gse_telemetry_decode(data, sizeof(data), &output));
}

int main(void)
{
	test_crc_known_vector();
	test_command_fixture_matches_python();
	test_ack_round_trip();
	test_telemetry_round_trip();
	puts("protocol tests passed");
	return 0;
}
