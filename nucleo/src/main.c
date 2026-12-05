/* SPDX-License-Identifier: Apache-2.0 */

#include <zephyr/sys/util.h>

/*
 * Direct Ethernet actuator firmware for the STM32H753ZI Nucleo-144.
 *
 * Laptop --TCP/IPv4--> Nucleo RJ45
 *   FILL servo signal: PA8 / TIM1 CH1
 *   SRV  servo signal: PB1 / TIM3 CH4
 *   IGN output:        PB2, active HIGH
 *   Telemetry UART:    PD6 RX / PD5 TX (USART2), 115200 8N1
 *
 * The control state machine and packet codec intentionally mirror
 * vehicle/vehicle.ino so both actuator interfaces have the same TEST/LIVE
 * behavior, interlocks, ACKs, duplicate filtering and telemetry format.
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/devicetree.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_ip.h>
#include <zephyr/net/socket.h>
#include <zephyr/posix/sys/select.h>

#include "gse/control.h"
#include "gse/protocol.h"

LOG_MODULE_REGISTER(gse_nucleo, LOG_LEVEL_INF);

#define SERVO_PERIOD_US 20000u
#define FILL_PWM_CHANNEL 1u
#define SRV_PWM_CHANNEL 4u
#define TELEMETRY_BAUD 115200u
#define TCP_RX_BUFFER_SIZE 512u
#define NETWORK_CHECK_INTERVAL_MS 500

static const struct device *const fill_pwm = DEVICE_DT_GET(DT_ALIAS(fill_servo_pwm));
static const struct device *const srv_pwm = DEVICE_DT_GET(DT_ALIAS(srv_servo_pwm));
static const struct device *const telemetry_uart =
	DEVICE_DT_GET(DT_ALIAS(telemetry_uart));
static const struct gpio_dt_spec ignition_gpio =
		GPIO_DT_SPEC_GET(DT_CHILD(DT_ALIAS(ignition_gpio), ignition_gpio),
				 gpios);

static gse_control_state_t control;
static gse_token_result_t seen_tokens[GSE_TOKEN_RESULT_COUNT];
static gse_control_outputs_t applied_outputs;
static bool outputs_ready;
static bool output_fault;
static struct in_addr allowed_client;
static bool client_valid;
static uint8_t tcp_rx_buffer[TCP_RX_BUFFER_SIZE];
static size_t tcp_rx_length;

static char telemetry_line[GSE_TELEMETRY_MAX + 1];
static char telemetry_latest[GSE_TELEMETRY_MAX + 1];
static size_t telemetry_length;
static bool telemetry_overflow;
static bool telemetry_pending;
static uint32_t telemetry_sequence;
static uint32_t last_telemetry_send_ms;

static void force_ignition_off(void)
{
	if (outputs_ready) {
		(void)gpio_pin_set_dt(&ignition_gpio, 0);
		applied_outputs.ignition = false;
	}
}

static int init_outputs(void)
{
	int ret;

	/* Ignition is made safe before PWM or networking is initialized. */
	if (!device_is_ready(ignition_gpio.port)) {
		return -ENODEV;
	}
	ret = gpio_pin_configure_dt(&ignition_gpio, GPIO_OUTPUT_INACTIVE);
	if (ret < 0) {
		return ret;
	}
	outputs_ready = true;

	if (!device_is_ready(fill_pwm) || !device_is_ready(srv_pwm)) {
		return -ENODEV;
	}
	ret = pwm_set(fill_pwm, FILL_PWM_CHANNEL, PWM_USEC(SERVO_PERIOD_US),
		      PWM_USEC(GSE_SERVO_HOME_US), PWM_POLARITY_NORMAL);
	if (ret < 0) {
		return ret;
	}
	ret = pwm_set(srv_pwm, SRV_PWM_CHANNEL, PWM_USEC(SERVO_PERIOD_US),
		      PWM_USEC(GSE_SERVO_HOME_US), PWM_POLARITY_NORMAL);
	if (ret < 0) {
		return ret;
	}

	applied_outputs.fill_us = GSE_SERVO_HOME_US;
	applied_outputs.srv_us = GSE_SERVO_HOME_US;
	applied_outputs.ignition = false;
	return 0;
}

static void apply_outputs(void)
{
	gse_control_outputs_t outputs;
	int ret;

	if (!outputs_ready || output_fault) {
		return;
	}
	gse_control_outputs(&control, &outputs);

	/* Enforce ignition-off on any actuation that is not an explicit ignition
	 * ON (including timed TEST pulses). This keeps IGN OFF / ALL OFF safe.
	 */
	if (!outputs.ignition && applied_outputs.ignition) {
		ret = gpio_pin_set_dt(&ignition_gpio, 0);
		if (ret < 0) {
			LOG_ERR("IGN output reset failed: %d", ret);
			output_fault = true;
			force_ignition_off();
			return;
		}
		applied_outputs.ignition = false;
	}

	if (outputs.fill_us != applied_outputs.fill_us) {
		ret = pwm_set(fill_pwm, FILL_PWM_CHANNEL,
			      PWM_USEC(SERVO_PERIOD_US), PWM_USEC(outputs.fill_us),
			      PWM_POLARITY_NORMAL);
		if (ret < 0) {
			LOG_ERR("FILL PWM update failed: %d", ret);
			output_fault = true;
			force_ignition_off();
			return;
		}
	}
	if (outputs.srv_us != applied_outputs.srv_us) {
		ret = pwm_set(srv_pwm, SRV_PWM_CHANNEL,
			      PWM_USEC(SERVO_PERIOD_US), PWM_USEC(outputs.srv_us),
			      PWM_POLARITY_NORMAL);
		if (ret < 0) {
			LOG_ERR("SRV PWM update failed: %d", ret);
			output_fault = true;
			force_ignition_off();
			return;
		}
	}
	if (outputs.ignition) {
		ret = gpio_pin_set_dt(&ignition_gpio, 1);
		if (ret < 0) {
			LOG_ERR("IGN output update failed: %d", ret);
			output_fault = true;
			force_ignition_off();
			return;
		}
	}
	applied_outputs = outputs;
}

static int tcp_send_all(int sock, const void *data, size_t length)
{
	const uint8_t *cursor = data;
	size_t sent = 0u;

	while (sent < length) {
		int ret = zsock_send(sock, cursor + sent, length - sent, 0);

		if (ret < 0) {
			if (errno == EINTR) {
				continue;
			}
			return ret;
		}
		if (ret == 0) {
			return -EPIPE;
		}
		sent += (size_t)ret;
	}
	return (int)sent;
}

static bool network_has_ipv4(struct net_if *iface, char address[40])
{
	struct net_if_ipv4 *ipv4 = NULL;
	bool ready = false;

	if (iface == NULL || !net_if_is_up(iface)) {
		return false;
	}
	if (net_if_config_ipv4_get(iface, &ipv4) != 0 || ipv4 == NULL) {
		return false;
	}
	if (ipv4->unicast[0].ipv4.address.family == AF_INET &&
	    ipv4->unicast[0].ipv4.address.in_addr.s_addr != 0u) {
		if (address != NULL &&
		    net_addr_ntop(AF_INET, &ipv4->unicast[0].ipv4.address.in_addr,
				  address, 40) == NULL) {
			address[0] = '\0';
		}
		ready = true;
	}
	/* net_if_config_ipv4_get() returns interface-owned configuration; it is
	 * not a refcounted object and must not be released with *_put() here.
	 */
	return ready;
}

static void handle_ping(int client_sock)
{
	static const char pong[] = "PONG\n";
	int sent;

	LOG_INF("PING received from allowed TCP client");
	client_valid = true;
	sent = tcp_send_all(client_sock, pong, sizeof(pong) - 1u);
	if (sent != (int)(sizeof(pong) - 1u)) {
		LOG_ERR("PONG send failed: %d", sent);
	}
}

static void handle_command(int client_sock, const uint8_t *data, size_t length,
			   uint32_t now_ms)
{
	gse_command_packet_t packet;
	bool accepted;

	if (!gse_command_decode(data, length, &packet)) {
		return;
	}

	if (gse_token_already_seen(seen_tokens, packet.token)) {
		/* Retransmissions use the same token. Re-send the original ACK
		 * without executing the command again; this keeps a lost first ACK
		 * from confusing the operator. The 64-entry ring covers the three
		 * attempts plus a burst of operator commands.
		 */
		bool was_accepted;
		gse_ack_packet_t ack = {
			.magic = GSE_ACK_MAGIC,
			.token = packet.token,
			.cmd = packet.cmd,
		};
		if (!gse_token_was_accepted(seen_tokens, packet.token,
					    &was_accepted)) {
			return;
		}
		ack.accepted = was_accepted ? 1u : 0u;
		uint8_t ack_data[GSE_ACK_WIRE_SIZE];
		if (gse_ack_encode(&ack, ack_data) &&
		    tcp_send_all(client_sock, ack_data, sizeof(ack_data)) < 0) {
			LOG_WRN("Could not send cached command ACK");
		}
		return;
	}
	if (output_fault) {
		accepted = false;
	} else {
		accepted = gse_control_handle(&control, &packet, now_ms);
		apply_outputs();
	}

	gse_token_remember(seen_tokens, packet.token, accepted);

	gse_ack_packet_t ack = {
		.magic = GSE_ACK_MAGIC,
		.token = packet.token,
		.cmd = packet.cmd,
		.accepted = accepted ? 1u : 0u,
	};
	uint8_t ack_data[GSE_ACK_WIRE_SIZE];
	if (gse_ack_encode(&ack, ack_data) &&
	    tcp_send_all(client_sock, ack_data, sizeof(ack_data)) < 0) {
		LOG_WRN("Could not send command ACK");
	}
}

static void consume_tcp_frames(int client_sock, uint32_t now_ms)
{
	static const uint8_t command_magic[] = { 'R', 'C', 'K', '1' };

	while (tcp_rx_length > 0u) {
		if (tcp_rx_length >= 4u &&
		    memcmp(tcp_rx_buffer, "PING", 4u) == 0) {
			size_t line_length = 0u;

			while (line_length < tcp_rx_length &&
			       tcp_rx_buffer[line_length] != '\n') {
				line_length++;
			}
			if (line_length == tcp_rx_length) {
				if (tcp_rx_length <= 5u) {
					return;
				}
			} else {
				if (line_length == 4u ||
				    (line_length == 5u && tcp_rx_buffer[4] == '\r')) {
					handle_ping(client_sock);
				}
				line_length++;
				memmove(tcp_rx_buffer, tcp_rx_buffer + line_length,
					tcp_rx_length - line_length);
				tcp_rx_length -= line_length;
				continue;
			}
		}

		if (tcp_rx_length >= sizeof(command_magic) &&
		    memcmp(tcp_rx_buffer, command_magic, sizeof(command_magic)) == 0) {
			if (tcp_rx_length < GSE_COMMAND_WIRE_SIZE) {
				return;
			}
			handle_command(client_sock, tcp_rx_buffer,
				       GSE_COMMAND_WIRE_SIZE, now_ms);
			memmove(tcp_rx_buffer,
				tcp_rx_buffer + GSE_COMMAND_WIRE_SIZE,
				tcp_rx_length - GSE_COMMAND_WIRE_SIZE);
			tcp_rx_length -= GSE_COMMAND_WIRE_SIZE;
			continue;
		}

		/* Retain incomplete magic prefixes across recv() calls. */
		if (tcp_rx_length < sizeof(command_magic) &&
		    (memcmp(tcp_rx_buffer, "PING", tcp_rx_length) == 0 ||
		     memcmp(tcp_rx_buffer, command_magic, tcp_rx_length) == 0)) {
			return;
		}
		memmove(tcp_rx_buffer, tcp_rx_buffer + 1u, tcp_rx_length - 1u);
		tcp_rx_length--;
	}
}

static void close_tcp_client(int *client_sock)
{
	if (*client_sock >= 0) {
		zsock_close(*client_sock);
		*client_sock = -1;
	}
	tcp_rx_length = 0u;
	client_valid = false;
	LOG_INF("TCP client disconnected");
}

static void process_tcp(int listen_sock, int *client_sock)
{
	zsock_fd_set read_fds;
	struct zsock_timeval timeout = {
		.tv_sec = 0,
		.tv_usec = 10000,
	};
	int watched_sock = *client_sock >= 0 ? *client_sock : listen_sock;
	int ready;

	ZSOCK_FD_ZERO(&read_fds);
	ZSOCK_FD_SET(watched_sock, &read_fds);
	ready = zsock_select(watched_sock + 1, &read_fds, NULL, NULL, &timeout);
	if (ready <= 0) {
		return;
	}

	if (*client_sock < 0) {
		struct sockaddr_in source;
		socklen_t source_length = sizeof(source);
		int accepted = zsock_accept(listen_sock,
					    (struct sockaddr *)&source,
					    &source_length);

		if (accepted < 0) {
			LOG_WRN("TCP accept failed: %d", errno);
			return;
		}
		if (source_length != sizeof(source) ||
		    source.sin_addr.s_addr != allowed_client.s_addr) {
			char source_ip[40] = "unknown";

			if (source_length == sizeof(source)) {
				(void)net_addr_ntop(AF_INET, &source.sin_addr, source_ip,
						    sizeof(source_ip));
			}
			LOG_WRN("Rejecting TCP client %s; allowed IP is %s",
				source_ip, CONFIG_NET_CONFIG_PEER_IPV4_ADDR);
			zsock_close(accepted);
			return;
		}
		*client_sock = accepted;
		tcp_rx_length = 0u;
		client_valid = false;
		LOG_INF("TCP client connected from allowed laptop");
		return;
	}

	uint8_t incoming[128];
	int length = zsock_recv(*client_sock, incoming, sizeof(incoming), 0);

	if (length <= 0) {
		if (length < 0 && (errno == EAGAIN || errno == EWOULDBLOCK ||
				   errno == EINTR)) {
			return;
		}
		close_tcp_client(client_sock);
		return;
	}
	if ((size_t)length > sizeof(tcp_rx_buffer) - tcp_rx_length) {
		LOG_WRN("TCP receive buffer overflow; resetting stream parser");
		tcp_rx_length = 0u;
		if ((size_t)length > sizeof(tcp_rx_buffer)) {
			return;
		}
	}
	memcpy(tcp_rx_buffer + tcp_rx_length, incoming, (size_t)length);
	tcp_rx_length += (size_t)length;
	consume_tcp_frames(*client_sock, (uint32_t)k_uptime_get());
}

static void poll_telemetry_uart(void)
{
	unsigned char byte;

	if (!device_is_ready(telemetry_uart)) {
		return;
	}

	while (uart_poll_in(telemetry_uart, &byte) == 0) {
		if (byte == '\n') {
			if (!telemetry_overflow && telemetry_length > 0u) {
				telemetry_line[telemetry_length] = '\0';
				strcpy(telemetry_latest, telemetry_line);
				telemetry_pending = true;
			}
			telemetry_length = 0u;
			telemetry_overflow = false;
		} else if (byte == '\r') {
			/* Accept CRLF without storing the carriage return. */
		} else if (byte < 32u || byte > 126u ||
			   telemetry_length >= GSE_TELEMETRY_MAX) {
			telemetry_overflow = true;
		} else if (!telemetry_overflow) {
			telemetry_line[telemetry_length++] = (char)byte;
		}
	}
}

static void maybe_send_telemetry(int client_sock, uint32_t now_ms)
{
	gse_telemetry_packet_t packet;
	uint8_t data[GSE_TELEMETRY_WIRE_SIZE];

	if (!telemetry_pending || !client_valid || client_sock < 0 ||
	    (uint32_t)(now_ms - last_telemetry_send_ms) <
		    CONFIG_GSE_TELEMETRY_INTERVAL_MS) {
		return;
	}

	packet.magic = GSE_TELEMETRY_MAGIC;
	packet.sequence = ++telemetry_sequence;
	packet.uptime_ms = now_ms;
	packet.length = (uint8_t)strlen(telemetry_latest);
	memcpy(packet.data, telemetry_latest, packet.length);
	if (!gse_telemetry_encode(&packet, data)) {
		return;
	}
	if (tcp_send_all(client_sock, data, sizeof(data)) ==
	    (int)sizeof(data)) {
		telemetry_pending = false;
	}
	last_telemetry_send_ms = now_ms;
}

int main(void)
{
	struct sockaddr_in local_address = {
		.sin_family = AF_INET,
		.sin_port = htons(CONFIG_GSE_TCP_PORT),
		.sin_addr.s_addr = htonl(INADDR_ANY),
	};
	bool network_ready = false;
	uint32_t last_network_check = 0u;
	uint32_t last_network_warning = 0u;
	int listen_sock;
	int client_sock = -1;
	int reuse_address = 1;
	int ret;

	gse_control_init(&control);
	gse_tokens_reset(seen_tokens);

	ret = init_outputs();
	if (ret < 0) {
		/* Keep TCP diagnostics available, but inhibit all actuation. */
		output_fault = true;
		force_ignition_off();
		LOG_ERR("Output initialization failed: %d; actuation disabled, "
			"TCP diagnostics remain available", ret);
	}

	if (zsock_inet_pton(AF_INET, CONFIG_NET_CONFIG_PEER_IPV4_ADDR,
			    &allowed_client) != 1) {
		LOG_ERR("Invalid allowed-client IP: %s",
			CONFIG_NET_CONFIG_PEER_IPV4_ADDR);
		while (1) {
			k_sleep(K_MSEC(1000));
		}
	}

	if (device_is_ready(telemetry_uart)) {
		struct uart_config config = {
			.baudrate = TELEMETRY_BAUD,
			.parity = UART_CFG_PARITY_NONE,
			.stop_bits = UART_CFG_STOP_BITS_1,
			.data_bits = UART_CFG_DATA_BITS_8,
			.flow_ctrl = UART_CFG_FLOW_CTRL_NONE,
		};
		ret = uart_configure(telemetry_uart, &config);
		if (ret < 0) {
			LOG_ERR("Telemetry UART configuration failed: %d", ret);
		}
	} else {
		LOG_WRN("Telemetry UART is not ready; telemetry is disabled");
	}

	listen_sock = zsock_socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
	if (listen_sock < 0) {
		LOG_ERR("TCP socket creation failed: %d", errno);
		while (1) {
			k_sleep(K_MSEC(1000));
		}
	}
	(void)zsock_setsockopt(listen_sock, SOL_SOCKET, SO_REUSEADDR,
			      &reuse_address, sizeof(reuse_address));
	if (zsock_bind(listen_sock, (struct sockaddr *)&local_address,
		       sizeof(local_address)) < 0) {
		LOG_ERR("TCP bind on port %d failed: %d", CONFIG_GSE_TCP_PORT,
			errno);
		zsock_close(listen_sock);
		while (1) {
			k_sleep(K_MSEC(1000));
		}
	}
	if (zsock_listen(listen_sock, 1) < 0) {
		LOG_ERR("TCP listen on port %d failed: %d", CONFIG_GSE_TCP_PORT,
			errno);
		zsock_close(listen_sock);
		while (1) {
			k_sleep(K_MSEC(1000));
		}
	}

	LOG_INF("GSE Nucleo-H753ZI Ethernet actuator ready");
	LOG_INF("TCP port %d; clients accepted only from %s",
		CONFIG_GSE_TCP_PORT, CONFIG_NET_CONFIG_PEER_IPV4_ADDR);
	LOG_INF("FILL PA8/TIM1CH1, SRV PB1/TIM3CH4, IGN PB2 active-HIGH");
	LOG_INF("TEST WITH IGNITION DISCONNECTED FIRST");

	while (1) {
		uint32_t now_ms = (uint32_t)k_uptime_get();

		gse_control_tick(&control, now_ms);
		apply_outputs();
		poll_telemetry_uart();
		maybe_send_telemetry(client_sock, now_ms);

		if ((uint32_t)(now_ms - last_network_check) >=
		    NETWORK_CHECK_INTERVAL_MS) {
			char address[40];
			bool ready = network_has_ipv4(net_if_get_default(), address);

			if (ready && !network_ready) {
				LOG_INF("Ethernet link/IP ready: %s", address);
				network_ready = true;
			} else if (!ready && network_ready) {
				LOG_WRN("Ethernet link/IP lost; outputs keep their last state");
				network_ready = false;
			}
			last_network_check = now_ms;
		}
		if (!network_ready &&
		    (uint32_t)(now_ms - last_network_warning) >= 5000u) {
			LOG_WRN("Default network interface is down or has no IPv4; "
				"TCP listener is still being serviced");
			last_network_warning = now_ms;
		}

		process_tcp(listen_sock, &client_sock);
	}
}
