/* SPDX-License-Identifier: Apache-2.0 */

#include <assert.h>
#include <stdint.h>
#include <stdio.h>

#include "gse/control.h"

static gse_command_packet_t command(uint8_t cmd, uint16_t hold_ms,
				    uint16_t fill_us, uint16_t srv_us)
{
	gse_command_packet_t packet = {
		.magic = GSE_PACKET_MAGIC,
		.token = 1u,
		.cmd = cmd,
		.mode = 0u,
		.hold_ms = hold_ms,
		.servo0_pulse_us = fill_us,
		.servo1_pulse_us = srv_us,
	};
	return packet;
}

static void test_boot_and_fill_interlocks(void)
{
	gse_control_state_t state;
	gse_control_outputs_t outputs;
	gse_command_packet_t packet = command(GSE_CMD_SV0_ON, 0u, 1860u, 1860u);

	gse_control_init(&state);
	gse_control_outputs(&state, &outputs);
	assert(outputs.fill_us == GSE_SERVO_HOME_US);
	assert(outputs.srv_us == GSE_SERVO_HOME_US);
	assert(!outputs.ignition);

	assert(gse_control_handle(&state, &packet, 100u));
	gse_control_outputs(&state, &outputs);
	assert(outputs.fill_us == 1860u);
	/* A new token may repeat SV0_ON; duplicate suppression is transport-level. */
	assert(gse_control_handle(&state, &packet, 101u));

	packet = command(GSE_CMD_SV1_ON, 0u, 1860u, 1860u);
	assert(!gse_control_handle(&state, &packet, 102u));
	packet = command(GSE_CMD_IGN_ARM, 5000u, 1860u, 1860u);
	assert(!gse_control_handle(&state, &packet, 103u));
	packet = command(GSE_CMD_SV0_OFF, 0u, 1860u, 1860u);
	assert(gse_control_handle(&state, &packet, 104u));
}

static void test_ignition_sequence_and_reset(void)
{
	gse_control_state_t state;
	gse_control_outputs_t outputs;
	gse_command_packet_t packet;

	gse_control_init(&state);
	packet = command(GSE_CMD_IGN_ARM, 5000u, 1860u, 1900u);
	packet.mode = 1u;
	assert(gse_control_handle(&state, &packet, 1000u));

	packet = command(GSE_CMD_IGN_ON, 0u, 1860u, 1900u);
	packet.mode = 1u;
	assert(!gse_control_handle(&state, &packet, 5999u));
	assert(gse_control_handle(&state, &packet, 6000u));
	gse_control_outputs(&state, &outputs);
	assert(outputs.srv_us == 1900u);
	assert(outputs.ignition);

	packet = command(GSE_CMD_IGN_OFF, 0u, 1860u, 1900u);
	packet.mode = 1u;
	assert(gse_control_handle(&state, &packet, 6001u));
	gse_control_outputs(&state, &outputs);
	assert(!outputs.ignition);
	assert(outputs.srv_us == 1900u); /* IGN_OFF leaves SRV open. */

	packet = command(GSE_CMD_ALL_OFF, 0u, 1860u, 1900u);
	packet.mode = 1u;
	assert(gse_control_handle(&state, &packet, 6002u));
	gse_control_outputs(&state, &outputs);
	assert(outputs.srv_us == GSE_SERVO_HOME_US);
}

static void test_timed_pulses_and_busy_rejection(void)
{
	gse_control_state_t state;
	gse_control_outputs_t outputs;
	gse_command_packet_t packet = command(GSE_CMD_BOTH, 500u, 1800u, 1900u);

	gse_control_init(&state);
	assert(gse_control_handle(&state, &packet, 100u));
	gse_control_outputs(&state, &outputs);
	assert(outputs.fill_us == 1800u && outputs.srv_us == 1900u);
	assert(!gse_control_handle(&state, &packet, 101u));

	gse_control_tick(&state, 599u);
	gse_control_outputs(&state, &outputs);
	assert(outputs.fill_us == 1800u);
	gse_control_tick(&state, 600u);
	gse_control_outputs(&state, &outputs);
	assert(outputs.fill_us == GSE_SERVO_HOME_US);
	assert(outputs.srv_us == GSE_SERVO_HOME_US);

	packet = command(GSE_CMD_IGN, 60000u, 1800u, 1900u);
	assert(gse_control_handle(&state, &packet, 1000u));
	gse_control_outputs(&state, &outputs);
	assert(outputs.ignition);
	gse_control_tick(&state, 3000u);
	gse_control_outputs(&state, &outputs);
	assert(!outputs.ignition); /* Clamped to 2000 ms. */
}

static void test_timed_pulse_across_uptime_wrap(void)
{
	gse_control_state_t state;
	gse_control_outputs_t outputs;
	gse_command_packet_t packet = command(GSE_CMD_SERVO0, 500u, 1800u, 1900u);

	gse_control_init(&state);
	assert(gse_control_handle(&state, &packet, UINT32_MAX - 200u));
	gse_control_tick(&state, UINT32_MAX - 200u);
	gse_control_outputs(&state, &outputs);
	assert(outputs.fill_us == 1800u);
	gse_control_tick(&state, 299u); /* 500 ms later, after wrapping to 299. */
	gse_control_outputs(&state, &outputs);
	assert(outputs.fill_us == GSE_SERVO_HOME_US);
}

static void test_both_on_and_invalid_pulses_are_rejected(void)
{
	gse_control_state_t state;
	gse_command_packet_t packet = command(GSE_CMD_BOTH_ON, 0u, 1800u, 1900u);

	gse_control_init(&state);
	packet.mode = 1u;
	assert(!gse_control_handle(&state, &packet, 0u));
	packet = command(GSE_CMD_SV0_ON, 0u, 499u, 1900u);
	packet.mode = 1u;
	assert(!gse_control_handle(&state, &packet, 1u));
	packet = command(255u, 0u, 1800u, 1900u);
	assert(!gse_control_handle(&state, &packet, 2u));
}

static void test_duplicate_tokens(void)
{
	gse_token_result_t seen[GSE_TOKEN_RESULT_COUNT];
	bool accepted;

	gse_tokens_reset(seen);
	assert(!gse_token_already_seen(seen, 10u));
	gse_token_remember(seen, 10u, false);
	assert(gse_token_already_seen(seen, 10u));
	assert(gse_token_was_accepted(seen, 10u, &accepted));
	assert(!accepted); /* A rejected command keeps its rejected ACK. */
	gse_token_remember(seen, 11u, true);
	assert(gse_token_was_accepted(seen, 11u, &accepted));
	assert(accepted);
	for (uint32_t token = 12u; token < GSE_TOKEN_RESULT_COUNT + 10u; ++token) {
		gse_token_remember(seen, token, true);
	}
	assert(gse_token_already_seen(seen, 10u)); /* Still in the ring. */
	gse_token_remember(seen, GSE_TOKEN_RESULT_COUNT + 10u, true);
	assert(!gse_token_already_seen(seen, 10u)); /* Oldest token evicted. */
	assert(!gse_token_was_accepted(seen, 10u, &accepted));
}

int main(void)
{
	test_boot_and_fill_interlocks();
	test_ignition_sequence_and_reset();
	test_timed_pulses_and_busy_rejection();
	test_timed_pulse_across_uptime_wrap();
	test_both_on_and_invalid_pulses_are_rejected();
	test_duplicate_tokens();
	puts("control tests passed");
	return 0;
}
