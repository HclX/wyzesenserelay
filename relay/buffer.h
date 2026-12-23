// Keeping the gateway's reports through an outage (issue #22): a layer around the relay that understands the host
// protocol (firmware/common/host_proto.c, the gateway's own code). Every alarm (0x5319, a leak sensor's 0x5355) from
// the gateway is kept here until the server has ACKed it. While the connection is up it goes straight on, and the
// server's ACK goes back to the gateway. When that ACK is late, or the connection is down, the relay ACKs the alarm
// in the host's place, so that the gateway does not give up on it after its 4 sends. A connection can be dead for up to
// 40 s before anyone notices (#32): what was sent into it without an ACK is sent again on the next one. Once that has
// had time for the server's handshake with the gateway, the queue goes out, one alarm at a time, and the server's ACKs
// for alarms the gateway had an ACK for are kept from it. An alarm can arrive twice; the server drops copies.
// The alarms carry the gateway's clock, so their times stay right. Everything else passes as it is; while down, other
// packets are dropped as before.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "host_proto.h"
#include "relay.h"

#define BUFFER_ALARMS             32    // queued at most (the oldest go first when full)
#define BUFFER_ALARM_MAX          80    // bytes of one queued packet (an alarm is ~40)
#define BUFFER_SENSORS            32    // passive last-heard sensor telemetry (LRU when full)
#define BUFFER_REPLAY_AFTER       3000  // ms after connecting before the queue is sent (handshake first)
#define BUFFER_REPLAY_EVERY       200   // ms between queued alarms
#define BUFFER_HOST_ACK_MS        400   // ms without the server's ACK before the relay ACKs the gateway itself
#define BUFFER_ACK_TIMEOUT        2000  // ... before an alarm counts as received if the server still talks
#define BUFFER_MIN_VALID_EPOCH_MS 1577836800000ULL  // 2020-01-01T00:00:00Z: earlier alarms cold-booted without time

typedef struct {
    uint32_t last_seen_ms;  // monotonic now_ms of most recent 0x5319
    uint16_t last_bat_mv;   // mV from 1/32 V BATMON (0 if only 0xAB/0xAD seen so far)
    int8_t last_rssi;       // dBm (e.g. -65)
    uint8_t type;           // wyze_app.h SENSOR_*
    char mac[9];            // 8-char ASCII hex MAC + NUL
} buffer_sensor_t;

typedef struct {
    uint8_t pkt[BUFFER_ALARM_MAX];
    uint8_t len;
    uint8_t copies;     // how many of its sends the server has not ACKed yet (it ACKs each one)
    bool sent;          // on this connection
    bool server_acked;  // the server has it; only here until the ACKs of its other copies came
    bool gw_acked;      // the gateway had its ACK from the relay: keep the server's from it
    uint32_t at_ms;     // when it came
    uint32_t sent_ms;   // when it was sent
} buffer_alarm_t;

typedef struct {
    relay_t *relay;
    void (*uart_write)(void *ctx, const uint8_t *data, size_t len);  // the real UART
    void *ctx;
    host_rx_t up, down;                   // packets from the gateway, and from the server
    buffer_alarm_t queue[BUFFER_ALARMS];  // oldest first; the ones sent come before the ones not sent
    unsigned count;
    uint32_t connects_seen, open_since_ms, next_replay_ms, now_ms;
    uint32_t last_app_rx_ms;  // when the last complete host packet arrived from the server (not WS ping/pong)
    bool has_app_rx;
    uint8_t up_pending[HOST_MAX_PACKET * 2];  // gateway bytes held until we know whether the packet is an alarm
    size_t up_len;
    uint8_t down_pending[HOST_MAX_PACKET * 2];  // server bytes not yet passed on (a packet in progress)
    size_t down_len;
    uint32_t queued_total, dropped_total, replayed_total;  // for the status page
    buffer_sensor_t sensors[BUFFER_SENSORS];
    unsigned sensor_count;
    char gateway_mac[9];
    char ch554_mac[9];  // with translate_sync: the MAC the relay answers Get MAC with itself, as a dongle's CH554 does
    bool translate_sync;  // CH554 0x43 <-> 0x53 sync command translation for stock CC1310 gateway firmware
    bool sync_pending;
    uint8_t sync_cmd;
} buffer_t;

// uart_write(ctx, ...): the real UART. The platform's relay_io_t uart_write callback calls buffer_from_server(), and
// the platform hands the gateway's bytes to buffer_from_gateway() instead of relay_on_uart().
void buffer_init(buffer_t *b, relay_t *r, void (*uart_write)(void *, const uint8_t *, size_t), void *ctx);

// Bytes the gateway sent (instead of relay_on_uart)
void buffer_from_gateway(buffer_t *b, const uint8_t *data, size_t len, uint32_t now_ms);

// Bytes the relay has for the gateway (the platform's relay uart_write callback calls this)
void buffer_from_server(buffer_t *b, const uint8_t *data, size_t len);

// Time passes (after relay_tick; call it at least every 100 ms): sends queued alarms and late ACKs when due
void buffer_tick(buffer_t *b, uint32_t now_ms);
