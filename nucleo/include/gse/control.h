/* SPDX-License-Identifier: Apache-2.0 */

#ifndef GSE_CONTROL_H
#define GSE_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#include "gse/protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

#define GSE_SERVO_MIN_US 500u
#define GSE_SERVO_MAX_US 2500u
#define GSE_SERVO_HOME_US 2500u
#define GSE_DEFAULT_OPEN_US 2000u
#define GSE_MAX_SERVO_HOLD_MS 5000u
#define GSE_MAX_IGN_ON_MS 2000u
#define GSE_MAX_IGN_ARM_MS 60000u
#define GSE_SEEN_TOKEN_COUNT 64u

typedef enum {
    GSE_PHASE_IDLE,
    GSE_PHASE_SERVO_HOLD,
    GSE_PHASE_IGN_HOLD
} gse_phase_t;

typedef struct {
    bool fill_open;
    bool srv_open;
    bool ign_on;
    bool ign_armed;
    uint32_t ign_arm_start_ms;
    uint32_t ign_arm_required_ms;
    uint16_t fill_open_us;
    uint16_t srv_open_us;

    gse_phase_t phase;
    uint32_t phase_start_ms;
    uint32_t phase_duration_ms;
    uint32_t phase_deadline_ms;
    bool servo0_active;
    bool servo1_active;
    uint16_t test_servo0_us;
    uint16_t test_servo1_us;
} gse_control_state_t;

typedef struct {
    uint16_t fill_us;
    uint16_t srv_us;
    bool ignition;
} gse_control_outputs_t;

void gse_control_init(gse_control_state_t *state);
bool gse_control_handle(gse_control_state_t *state,
                        const gse_command_packet_t *packet, uint32_t now_ms);
void gse_control_tick(gse_control_state_t *state, uint32_t now_ms);
void gse_control_outputs(const gse_control_state_t *state,
                         gse_control_outputs_t *outputs);

/* Duplicate-token filter shared by the command path and host tests. */
typedef struct {
    uint32_t token;
    bool accepted;
} gse_token_result_t;

#define GSE_TOKEN_RESULT_COUNT GSE_SEEN_TOKEN_COUNT

void gse_tokens_reset(gse_token_result_t seen[GSE_TOKEN_RESULT_COUNT]);
bool gse_token_already_seen(const gse_token_result_t seen[GSE_TOKEN_RESULT_COUNT],
                            uint32_t token);
void gse_token_remember(gse_token_result_t seen[GSE_TOKEN_RESULT_COUNT],
                        uint32_t token, bool accepted);
bool gse_token_was_accepted(const gse_token_result_t seen[GSE_TOKEN_RESULT_COUNT],
                            uint32_t token, bool *accepted);

#ifdef __cplusplus
}
#endif

#endif /* GSE_CONTROL_H */
