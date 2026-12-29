#include "buffer.h"

#include <string.h>

void buffer_init(buffer_t *b, relay_t *r, void (*uart_write)(void *, const uint8_t *, size_t), void *ctx)
{
    memset(b, 0, sizeof *b);
    b->relay = r;
    b->uart_write = uart_write;
    b->ctx = ctx;
    host_rx_init(&b->up);
    host_rx_init(&b->down);
}

static uint16_t alarm_cmd(const buffer_alarm_t *q)
{
    return (uint16_t)((uint16_t)q->pkt[2] << 8 | q->pkt[4]);
}

static void drop_at(buffer_t *b, unsigned i)
{
    b->count--;
    if (i < b->count) {
        memmove(&b->queue[i], &b->queue[i + 1], (b->count - i) * sizeof b->queue[0]);
    }
}

static unsigned count_sent(const buffer_t *b)
{
    unsigned n = 0;
    while (n < b->count && b->queue[n].sent) {
        n++;
    }
    return n;
}

static void ack_gateway(buffer_t *b, uint16_t cmd)  // in the host's place
{
    uint8_t ack[16];
    b->uart_write(b->ctx, ack, host_build_ack(ack, cmd, false));
}

// Keeps a packet from the gateway: one just sent to the server, or one that has to wait (ACKed at once then).
// just_unsent: unsend() already ran in this call (after relay_on_uart failed), so existing entries were just ACKed.
static void keep(buffer_t *b, const uint8_t *p, size_t n, bool sent, bool just_unsent, uint32_t now_ms)
{
    uint16_t cmd = (uint16_t)((uint16_t)p[2] << 8 | p[4]);
    for (unsigned i = 0; i < b->count; i++) {
        buffer_alarm_t *q = &b->queue[i];
        if (q->len == n && !memcmp(q->pkt, p, n) && now_ms - q->at_ms < BUFFER_ACK_TIMEOUT) {  // the gateway's resend
            if (!just_unsent && (!sent || q->gw_acked)) {
                q->gw_acked = true;
                ack_gateway(b, cmd);
            }
            if (sent && q->copies < UINT8_MAX) {
                q->copies++;
            }
            return;
        }
    }
    if (!sent) {
        ack_gateway(b, cmd);
        b->queued_total++;
    }
    if (n > BUFFER_ALARM_MAX) {
        b->dropped_total += !sent;
        return;
    }
    if (b->count == BUFFER_ALARMS) {  // full: the oldest goes
        drop_at(b, 0);
        b->dropped_total++;
    }
    buffer_alarm_t *q = &b->queue[b->count++];
    memcpy(q->pkt, p, n);
    q->len = (uint8_t)n;
    q->sent = sent;
    q->copies = sent;
    q->server_acked = false;
    q->gw_acked = !sent;
    q->at_ms = q->sent_ms = now_ms;
}

// The connection is gone, or a new one: what the server has not ACKed has to go again
static void unsend(buffer_t *b)
{
    for (unsigned i = 0; i < b->count;) {
        buffer_alarm_t *q = &b->queue[i];
        if (q->server_acked) {
            drop_at(b, i);
            continue;
        }
        if (!q->gw_acked) {
            q->gw_acked = true;
            ack_gateway(b, alarm_cmd(q));
        }
        if (q->sent) {
            q->sent = false;
            q->copies = 0;
            b->queued_total++;
        }
        i++;
    }
}

static uint64_t read_be64(const uint8_t *p)
{
    uint64_t v = 0;
    for (int i = 0; i < 8; i++) {
        v = (v << 8) | p[i];
    }
    return v;
}

static void rebase_queued_alarms(buffer_t *b, uint64_t server_epoch_ms, uint32_t sync_rx_ms)
{
    if (server_epoch_ms < BUFFER_MIN_VALID_EPOCH_MS) {
        return;
    }
    for (unsigned i = 0; i < b->count; i++) {
        uint8_t *q = b->queue[i].pkt;
        size_t qlen = b->queue[i].len;
        if (alarm_cmd(&b->queue[i]) != HOST_ALARM || b->queue[i].sent || qlen < 15 ||
            read_be64(q + 5) >= BUFFER_MIN_VALID_EPOCH_MS) {
            continue;
        }
        uint32_t age_ms = sync_rx_ms - b->queue[i].at_ms;
        uint64_t rebased = server_epoch_ms - (uint64_t)age_ms;
        for (int k = 0; k < 8; k++) {
            q[5 + k] = (uint8_t)(rebased >> (56 - 8 * k));
        }
        uint16_t sum = 0;
        for (size_t k = 0; k < qlen - 2; k++) {
            sum += q[k];
        }
        q[qlen - 2] = (uint8_t)(sum >> 8);
        q[qlen - 1] = (uint8_t)sum;
    }
}

static void sync_state(buffer_t *b, uint32_t now_ms)
{
    b->now_ms = now_ms;
    if (b->relay->state != RELAY_OPEN) {
        unsend(b);
        b->up_len = 0;
        b->sync_pending = false;
        b->has_app_rx = false;
        return;
    }
    if (b->relay->connects != b->connects_seen) {  // just connected: the server's handshake first
        b->connects_seen = b->relay->connects;
        b->open_since_ms = now_ms;
        b->next_replay_ms = now_ms + BUFFER_REPLAY_AFTER;
        unsend(b);
        b->up_len = 0;
        b->sync_pending = false;
        b->has_app_rx = false;
    }
}

static bool settled(const buffer_t *b, uint32_t now_ms)
{
    return b->relay->state == RELAY_OPEN && (uint32_t)(now_ms - b->open_since_ms) >= BUFFER_REPLAY_AFTER;
}

static bool is_hex_mac(const uint8_t mac[8])
{
    for (int i = 0; i < 8; i++) {
        uint8_t c = mac[i];
        bool ok = (c >= '0' && c <= '9') || (c >= 'A' && c <= 'F') || (c >= 'a' && c <= 'f');
        if (!ok) {
            return false;
        }
    }
    return true;
}

static void record_gateway_mac(buffer_t *b, const host_pkt_t *p)
{
    if (p->len < 8 || !is_hex_mac(p->payload)) {
        return;
    }
    char tmp[9];
    for (int i = 0; i < 8; i++) {
        uint8_t c = p->payload[i];
        tmp[i] = (char)(c >= 'a' && c <= 'f' ? c - 'a' + 'A' : c);
    }
    tmp[8] = '\0';
    if (memcmp(tmp, "00000000", 8) != 0) {
        memcpy(b->gateway_mac, tmp, 9);
    }
}

static void record_sensor(buffer_t *b, const host_pkt_t *p, uint32_t now_ms)
{
    if (p->len < 26) {  // time_ms(8) + min pt(17) + rssi(1)
        return;
    }
    const uint8_t *pt = p->payload + 8;
    uint8_t op = pt[0];
    if (op != 0xA1 && op != 0xA2 && op != 0xE8 && op != 0xAB) {
        return;
    }
    if (op == 0xAB && p->len < 32) {
        return;
    }
    if (!is_hex_mac(pt + 1)) {
        return;
    }
    unsigned idx = b->sensor_count;
    for (unsigned i = 0; i < b->sensor_count; i++) {
        if (!memcmp(b->sensors[i].mac, pt + 1, 8)) {
            idx = i;
            break;
        }
    }
    if (idx == b->sensor_count) {
        if (b->sensor_count < BUFFER_SENSORS) {
            idx = b->sensor_count++;
        } else {
            idx = 0;
            for (unsigned i = 1; i < BUFFER_SENSORS; i++) {
                if ((int32_t)(b->sensors[i].last_seen_ms - b->sensors[idx].last_seen_ms) < 0) {
                    idx = i;
                }
            }
        }
        memset(&b->sensors[idx], 0, sizeof b->sensors[idx]);
        memcpy(b->sensors[idx].mac, pt + 1, 8);
        b->sensors[idx].mac[8] = '\0';
    }
    uint8_t rssi_mag = p->payload[p->len - 1];
    b->sensors[idx].type = pt[9];
    b->sensors[idx].last_rssi = rssi_mag > 127 ? (int8_t)-128 : (int8_t)-(int)rssi_mag;
    if (op != 0xAB && pt[11] != 0) {
        b->sensors[idx].last_bat_mv = (uint16_t)(((uint32_t)pt[11] * 1000u + 16u) / 32u);
    }
    b->sensors[idx].last_seen_ms = now_ms;
}

static bool is_sync_req_ack(const buffer_t *b, uint16_t acked)
{
    if ((acked >> 8) != HOST_ASYNC) {
        return false;
    }
    // only the request this relay translated: an async one the host sent itself keeps its ACK
    return b->sync_pending && (uint8_t)acked == b->sync_cmd;
}

static bool is_sync_rsp(const buffer_t *b, uint16_t pkt_cmd)
{
    if ((pkt_cmd >> 8) != HOST_ASYNC) {
        return false;
    }
    // only the reply to the request this relay translated: the same reply ID to an async request stays async
    return b->sync_pending && (uint8_t)pkt_cmd == (uint8_t)(b->sync_cmd + 1);
}

static bool is_buffered_ows_event(const host_pkt_t *p)
{
    if (p->cmd != HOST_OWS_RSP || p->len < 1) {
        return false;
    }
    switch (p->payload[0]) {
        case OWS_SUB_SENSOR_INFO:
        case OWS_SUB_OTA_DONE:
        case OWS_SUB_SENSOR_CMD_RSP:
        case OWS_SUB_GW_BOOT:
            return true;
        default:
            return false;
    }
}

// Not a keypad's (type 0x05): these packets carry no time, so a PIN sent minutes late would count as just typed
static bool is_alarm(const host_pkt_t *p)
{
    return p->cmd == HOST_ALARM || (p->cmd == HOST_ALARM2 && p->len > 9 && p->payload[9] != 0x05);
}

static bool is_buffered_event(const host_pkt_t *p)
{
    return is_alarm(p) || is_buffered_ows_event(p);
}

void buffer_from_gateway(buffer_t *b, const uint8_t *data, size_t len, uint32_t now_ms)
{
    bool unsent_in_call = false;
    sync_state(b, now_ms);
    if (settled(b, now_ms) && count_sent(b) == b->count && !b->up_len && !b->translate_sync) {
        relay_on_uart(b->relay, data, len, now_ms);
        bool sent = b->relay->state == RELAY_OPEN;
        if (!sent) {
            unsend(b);
            unsent_in_call = true;
        }
        for (size_t i = 0; i < len; i++) {  // keep the gateway parser in step; not sent if that just closed the link
            host_pkt_t p;
            if (!host_rx_feed(&b->up, data[i], &p) || !p.to_host) {
                continue;
            }
            if (p.cmd == 0x4305) {
                record_gateway_mac(b, &p);
                continue;
            }
            if (p.cmd == HOST_ALARM) {
                record_sensor(b, &p, now_ms);
            }
            if (!is_buffered_event(&p) || (sent && !is_alarm(&p))) {
                continue;
            }
            keep(b, p.payload - 5, p.len + 7, sent, unsent_in_call, now_ms);
        }
        return;
    }
    for (size_t i = 0; i < len; i++) {
        host_pkt_t p;
        if (b->up_len == sizeof b->up_pending) {
            if (b->relay->state == RELAY_OPEN) {
                relay_on_uart(b->relay, b->up_pending, b->up_len, now_ms);
            }
            b->up_len = 0;
        }
        if (b->relay->state == RELAY_OPEN) {
            b->up_pending[b->up_len++] = data[i];
        }
        if (!host_rx_feed(&b->up, data[i], &p)) {
            continue;
        }
        size_t n = p.len + 7;  // magic 2, type, b2, cmd, payload, checksum 2
        if (b->translate_sync && p.to_host) {
            if (p.cmd == HOST_ACK && is_sync_req_ack(b, p.acked)) {
                if (b->relay->state == RELAY_OPEN && n <= b->up_len) {
                    b->up_len -= n;
                    if (b->up_len) {
                        relay_on_uart(b->relay, b->up_pending, b->up_len, now_ms);
                    }
                }
                b->up_len = 0;
                continue;
            }
            if (p.cmd != HOST_ACK && is_sync_rsp(b, p.cmd)) {
                uint8_t ack[16];
                b->uart_write(b->ctx, ack, host_build_ack(ack, p.cmd, false));
                p.cmd = (uint16_t)((uint16_t)HOST_SYNC << 8 | (p.cmd & 0xFF));
                b->sync_pending = false;
                if (b->relay->state == RELAY_OPEN && n <= b->up_len) {
                    host_build(b->up_pending + b->up_len - n, p.cmd, p.payload, p.len, true);
                }
            }
        }
        if (p.to_host && p.cmd == 0x4305) {
            record_gateway_mac(b, &p);
        }
        if (p.to_host && p.cmd == HOST_ALARM) {
            record_sensor(b, &p, now_ms);
        }
        if (p.to_host && is_buffered_event(&p) && (!settled(b, now_ms) || count_sent(b) < b->count)) {
            if (b->relay->state == RELAY_OPEN && n < b->up_len) {
                relay_on_uart(b->relay, b->up_pending, b->up_len - n, now_ms);
            }
            keep(b, p.payload - 5, n, false, unsent_in_call, now_ms);
        } else if (b->relay->state == RELAY_OPEN) {
            relay_on_uart(b->relay, b->up_pending, b->up_len, now_ms);
            bool sent = b->relay->state == RELAY_OPEN;
            if (!sent) {
                unsend(b);
                unsent_in_call = true;
            }
            if (p.to_host && (sent ? is_alarm(&p) : is_buffered_event(&p))) {
                keep(b, p.payload - 5, n, sent, unsent_in_call, now_ms);
            }
        }
        b->up_len = 0;
    }
}

static bool packet_in_progress(const host_rx_t *rx)
{
    if (!rx->n) {
        return false;
    }
    if (rx->buf[rx->n - 1] == 0xAA) {
        return true;
    }
    for (size_t s = 0; s + 2 <= rx->n; s++) {
        const uint8_t *b = rx->buf + s;
        if (b[0] != 0xAA || b[1] != 0x55) {
            continue;
        }
        if (rx->n - s < 5) {
            return true;
        }
        size_t need = b[4] == 0xFF ? 7 : (b[3] >= 3 ? (size_t)b[3] + 4 : 0);
        if (need >= 7 && need <= HOST_MAX_PACKET && rx->n - s < need) {
            return true;
        }
    }
    return false;
}

static bool drop_from_server(const host_pkt_t *p)
{
    if (p->to_host) {
        return false;
    }
    if (p->cmd == HOST_UPDATE_MODE) {
        return true;
    }
    return p->cmd == HOST_OWS_CMD && p->len >= 1 && p->payload[0] == OWS_SUB_ENTER_SBL;
}

// The server's ACK: it has the oldest alarm of that kind it was sent. True if the gateway must not see this ACK.
static bool server_has(buffer_t *b, uint16_t cmd)
{
    for (unsigned i = 0; i < b->count && b->queue[i].sent; i++) {
        if (alarm_cmd(&b->queue[i]) == cmd) {
            buffer_alarm_t *q = &b->queue[i];
            bool gw_acked = q->gw_acked;
            q->gw_acked = q->server_acked = true;
            if (--q->copies == 0) {
                drop_at(b, i);
            }
            return gw_acked;
        }
    }
    return false;
}

void buffer_from_server(buffer_t *b, const uint8_t *data, size_t len)
{
    uint32_t rx_ms = b->relay ? b->relay->last_rx_ms : b->now_ms;
    if ((int32_t)(rx_ms - b->now_ms) > 0) {
        b->now_ms = rx_ms;
    }
    for (size_t i = 0; i < len; i++) {
        host_pkt_t p;
        if (b->down_len == sizeof b->down_pending) {  // not packets: pass them on
            b->uart_write(b->ctx, b->down_pending, b->down_len);
            b->down_len = 0;
        }
        b->down_pending[b->down_len++] = data[i];
        if (!host_rx_feed(&b->down, data[i], &p)) {
            continue;
        }
        b->has_app_rx = true;
        b->last_app_rx_ms = b->now_ms;
        size_t n = p.len + 7;
        if (!p.to_host && p.cmd == HOST_TIME_SYNC && p.len == 8 && b->count) {
            rebase_queued_alarms(b, read_be64(p.payload), b->now_ms);
        }
        // remote /ws/bridge clients may never drop the attached CC1310 into raw SBL; or the gateway had its ACK already
        bool stays_here = drop_from_server(&p) || (!p.to_host && p.cmd == HOST_ACK && server_has(b, p.acked));
        if (stays_here && n <= b->down_len) {
            b->down_len -= n;
        } else if (b->translate_sync && !p.to_host && (p.cmd >> 8) == HOST_SYNC && n <= b->down_len) {
            uint8_t cmd_lo = (uint8_t)p.cmd;
            if (cmd_lo == 0xFF) {
                b->down_len -= n;  // 0x43FF ACK: already ACKed as 0x53FF on the UART when the reply arrived
            } else if (cmd_lo == (uint8_t)HOST_GET_MAC && b->ch554_mac[0]) {
                // Get MAC: on a dongle the CH554 answers it from its own memory, never the CC1310 (FACTS.md: the
                // stock CC1310 answers zeros); the relay answers with the contact's MAC instead
                b->down_len -= n;
                uint8_t rsp[24];
                size_t m = host_build(rsp, (uint16_t)((uint16_t)HOST_SYNC << 8 | (cmd_lo + 1)),
                                      (const uint8_t *)b->ch554_mac, 8, true);
                if (b->relay->state == RELAY_OPEN) {
                    relay_on_uart(b->relay, rsp, m, b->now_ms);
                }
                memcpy(b->gateway_mac, b->ch554_mac, sizeof b->gateway_mac);
            } else {
                host_build(b->down_pending + b->down_len - n, (uint16_t)((uint16_t)HOST_ASYNC << 8 | cmd_lo), p.payload,
                           p.len, false);
                b->sync_cmd = cmd_lo;
                b->sync_pending = true;
            }
        }
        b->uart_write(b->ctx, b->down_pending, b->down_len);
        b->down_len = 0;
    }
    if (b->down_len && !count_sent(b) && !b->translate_sync && !packet_in_progress(&b->down)) {
        b->uart_write(b->ctx, b->down_pending, b->down_len);
        b->down_len = 0;
    }
}

void buffer_tick(buffer_t *b, uint32_t now_ms)
{
    sync_state(b, now_ms);
    if (b->relay->state != RELAY_OPEN) {
        return;
    }
    // A real host packet from the server well after an alarm was sent: the server is alive and past it, ACK or not.
    // Transport frames (WS ping/pong) never update last_app_rx_ms, so they cannot drop an un-ACKed alarm.
    while (b->count && b->queue[0].sent && b->has_app_rx &&
           (int32_t)(b->last_app_rx_ms - b->queue[0].sent_ms) >= BUFFER_ACK_TIMEOUT) {
        drop_at(b, 0);
    }
    unsigned sent = count_sent(b);
    for (unsigned i = 0; i < sent; i++) {
        buffer_alarm_t *q = &b->queue[i];
        if (!q->gw_acked && now_ms - q->sent_ms >= BUFFER_HOST_ACK_MS) {
            q->gw_acked = true;
            ack_gateway(b, alarm_cmd(q));
        }
    }
    if (sent == b->count || (int32_t)(now_ms - b->next_replay_ms) < 0) {
        return;
    }
    buffer_alarm_t *q = &b->queue[sent];
    relay_on_uart(b->relay, q->pkt, q->len, now_ms);
    if (b->relay->state == RELAY_OPEN) {
        q->sent = true;
        q->copies = 1;
        q->sent_ms = now_ms;
        b->replayed_total++;
    } else {
        unsend(b);
    }
    b->next_replay_ms = now_ms + BUFFER_REPLAY_EVERY;
}
