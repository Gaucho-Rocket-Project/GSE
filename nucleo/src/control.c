/* SPDX-License-Identifier: Apache-2.0 */

#include "gse/control.h"

#include <string.h>

static bool valid_pulse(uint16_t pulse_us)
{
    return pulse_us >= GSE_SERVO_MIN_US && pulse_us <= GSE_SERVO_MAX_US;
}

static uint16_t clamp_u16(uint16_t value, uint16_t maximum)
{
    return value > maximum ? maximum : value;
}

static void clear_latched(gse_control_state_t *state)
{
    state->fill_open = false;
    state->srv_open = false;
    state->ign_on = false;
    state->ign_armed = false;
}

void gse_control_init(gse_control_state_t *state)
{
    if (state == NULL) {
        return;
    }
    memset(state, 0, sizeof(*state));
    state->phase = GSE_PHASE_IDLE;
    state->fill_open_us = GSE_DEFAULT_OPEN_US;
    state->srv_open_us = GSE_DEFAULT_OPEN_US;
    state->test_servo0_us = GSE_SERVO_HOME_US;
    state->test_servo1_us = GSE_SERVO_HOME_US;
}

bool gse_control_handle(gse_control_state_t *state,
                        const gse_command_packet_t *packet, uint32_t now_ms)
{
    if (state == NULL || packet == NULL || state->phase != GSE_PHASE_IDLE) {
        return false;
    }

    switch ((enum gse_command)packet->cmd) {
    case GSE_CMD_SERVO0:
    case GSE_CMD_SERVO1:
    case GSE_CMD_BOTH:
        if (!valid_pulse(packet->servo0_pulse_us) ||
            !valid_pulse(packet->servo1_pulse_us)) {
            return false;
        }
        clear_latched(state);
        state->servo0_active = packet->cmd == GSE_CMD_SERVO0 ||
                               packet->cmd == GSE_CMD_BOTH;
        state->servo1_active = packet->cmd == GSE_CMD_SERVO1 ||
                               packet->cmd == GSE_CMD_BOTH;
        state->test_servo0_us = packet->servo0_pulse_us;
        state->test_servo1_us = packet->servo1_pulse_us;
        state->phase = GSE_PHASE_SERVO_HOLD;
        state->phase_start_ms = now_ms;
        state->phase_duration_ms = clamp_u16(packet->hold_ms,
                                             GSE_MAX_SERVO_HOLD_MS);
        state->phase_deadline_ms = now_ms + state->phase_duration_ms;
        return true;

    case GSE_CMD_IGN:
        if (state->fill_open || state->srv_open) {
            return false;
        }
        clear_latched(state);
        state->phase = GSE_PHASE_IGN_HOLD;
        state->phase_start_ms = now_ms;
        state->phase_duration_ms = packet->hold_ms == 0u
                                       ? 1u
                                       : clamp_u16(packet->hold_ms,
                                                   GSE_MAX_IGN_ON_MS);
        state->phase_deadline_ms = now_ms + state->phase_duration_ms;
        return true;

    case GSE_CMD_SV0_ON:
        if (state->srv_open || state->ign_on || state->ign_armed ||
            !valid_pulse(packet->servo0_pulse_us)) {
            return false;
        }
        state->fill_open = true;
        state->fill_open_us = packet->servo0_pulse_us;
        return true;

    case GSE_CMD_SV0_OFF:
        state->fill_open = false;
        return true;

    case GSE_CMD_SV1_ON:
        if (state->fill_open || state->ign_armed ||
            !valid_pulse(packet->servo1_pulse_us)) {
            return false;
        }
        state->srv_open = true;
        state->srv_open_us = packet->servo1_pulse_us;
        return true;

    case GSE_CMD_SV1_OFF:
        state->srv_open = false;
        return true;

    case GSE_CMD_BOTH_ON:
        /* FILL must be closed before SRV opens, so combined LIVE ON is denied. */
        return false;

    case GSE_CMD_BOTH_OFF:
        state->fill_open = false;
        state->srv_open = false;
        return true;

    case GSE_CMD_IGN_ARM:
        if (state->fill_open || state->srv_open || state->ign_on) {
            return false;
        }
        state->ign_on = false;
        state->ign_armed = true;
        state->ign_arm_start_ms = now_ms;
        state->ign_arm_required_ms = clamp_u16(packet->hold_ms,
                                               GSE_MAX_IGN_ARM_MS);
        return true;

    case GSE_CMD_IGN_ON:
        if (state->fill_open || state->srv_open || !state->ign_armed ||
            (uint32_t)(now_ms - state->ign_arm_start_ms) <
                state->ign_arm_required_ms ||
            !valid_pulse(packet->servo1_pulse_us)) {
            return false;
        }
        state->srv_open_us = packet->servo1_pulse_us;
        state->srv_open = true;
        state->ign_armed = false;
        state->ign_on = true;
        return true;

    case GSE_CMD_IGN_OFF:
        state->ign_armed = false;
        state->ign_on = false;
        return true;

    case GSE_CMD_ALL_OFF:
        clear_latched(state);
        return true;

    default:
        return false;
    }
}

void gse_control_tick(gse_control_state_t *state, uint32_t now_ms)
{
    if (state == NULL || state->phase == GSE_PHASE_IDLE) {
        return;
    }

    /* Absolute deadline avoids a one-ms wrap extension at the 49.7-day
     * uptime rollover. Hold durations are bounded well below UINT32_MAX.
     */
    if ((int32_t)(now_ms - state->phase_deadline_ms) < 0) {
        return;
    }

    if (state->phase == GSE_PHASE_SERVO_HOLD) {
        state->servo0_active = false;
        state->servo1_active = false;
    }
    /* For IGN_HOLD, ign_on was cleared when the test pulse started. */
    state->phase = GSE_PHASE_IDLE;
}

void gse_control_outputs(const gse_control_state_t *state,
                         gse_control_outputs_t *outputs)
{
    if (state == NULL || outputs == NULL) {
        return;
    }

    outputs->fill_us = GSE_SERVO_HOME_US;
    outputs->srv_us = GSE_SERVO_HOME_US;
    outputs->ignition = false;

    if (state->phase == GSE_PHASE_SERVO_HOLD) {
        if (state->servo0_active) {
            outputs->fill_us = state->test_servo0_us;
        }
        if (state->servo1_active) {
            outputs->srv_us = state->test_servo1_us;
        }
    } else {
        outputs->fill_us = state->fill_open ? state->fill_open_us
                                            : GSE_SERVO_HOME_US;
        outputs->srv_us = state->srv_open ? state->srv_open_us
                                          : GSE_SERVO_HOME_US;
    }
    outputs->ignition = state->ign_on || state->phase == GSE_PHASE_IGN_HOLD;
}

static uint8_t token_index;

void gse_tokens_reset(gse_token_result_t seen[GSE_TOKEN_RESULT_COUNT])
{
    memset(seen, 0, sizeof(*seen) * GSE_TOKEN_RESULT_COUNT);
    token_index = 0u;
}

bool gse_token_already_seen(const gse_token_result_t seen[GSE_TOKEN_RESULT_COUNT],
                            uint32_t token)
{
    if (token == 0u) {
        return true;
    }
    for (size_t i = 0; i < GSE_TOKEN_RESULT_COUNT; ++i) {
        if (seen[i].token == token) {
            return true;
        }
    }
    return false;
}

void gse_token_remember(gse_token_result_t seen[GSE_TOKEN_RESULT_COUNT],
                        uint32_t token, bool accepted)
{
    if (token == 0u) {
        return;
    }
    seen[token_index].token = token;
    seen[token_index].accepted = accepted;
    token_index = (uint8_t)((token_index + 1u) % GSE_TOKEN_RESULT_COUNT);
}

bool gse_token_was_accepted(const gse_token_result_t seen[GSE_TOKEN_RESULT_COUNT],
                            uint32_t token, bool *accepted)
{
    if (token == 0u) {
        return false;
    }
    for (size_t i = 0; i < GSE_TOKEN_RESULT_COUNT; ++i) {
        if (seen[i].token == token) {
            *accepted = seen[i].accepted;
            return true;
        }
    }
    return false;
}
