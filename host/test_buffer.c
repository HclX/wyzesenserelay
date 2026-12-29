// Native tests of the outage buffer (esp32/relay/buffer.c) around the relay, with a fake socket and UART: alarms ACKed
// and queued while down (nothing else), sent after the reconnect and the handshake delay, their server ACKs kept from
// the gateway, other server packets passed on, alarms passed straight through while up, the oldest dropped when full;
// an alarm sent into a connection that turns out to be dead is sent again on the next one (#32).
#include <stdio.h>
#include <string.h>

#include "buffer.h"
#include "host_proto.h"
#include "relay.h"

static int failures, checks;

#define CHECK(cond)                                                                  \
    do {                                                                             \
        checks++;                                                                    \
        if (!(cond)) {                                                               \
            failures++;                                                              \
            fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
        }                                                                            \
    } while (0)

static struct {
    bool up;
    uint8_t sent[16384];
    size_t sent_len;
    uint8_t uart[4096];
    size_t uart_len;
    uint32_t rnd;
} f;

static buffer_t buf;

static bool t_connect(void *c, const char *h, uint16_t p)
{
    (void)c, (void)h, (void)p;
    return f.up = true;
}

static bool t_send(void *c, const uint8_t *d, size_t n)
{
    (void)c;
    memcpy(f.sent + f.sent_len, d, n);
    f.sent_len += n;
    return f.up;
}

static void t_close(void *c)
{
    (void)c;
    f.up = false;
}

static void real_uart(void *c, const uint8_t *d, size_t n)
{
    (void)c;
    memcpy(f.uart + f.uart_len, d, n);
    f.uart_len += n;
}

static void relay_uart(void *c, const uint8_t *d, size_t n)  // the relay's uart_write: through the buffer
{
    (void)c;
    buffer_from_server(&buf, d, n);
}

static uint32_t t_rand(void *c)
{
    (void)c;
    return f.rnd = f.rnd * 1103515245u + 12345u;
}

static const relay_io_t io = {t_connect, t_send, t_close, relay_uart, t_rand, NULL, NULL};
static const char ok101[] = "HTTP/1.1 101 Switching Protocols\r\n\r\n";

static void handshake(relay_t *r, uint32_t now)
{
    relay_tick(r, now);
    relay_on_tcp(r, (const uint8_t *)ok101, strlen(ok101), now);
    buffer_tick(&buf, now);
    f.sent_len = 0;
}

static size_t alarm_at(uint8_t *out, uint8_t n, uint64_t time_ms)
{
    uint8_t pl[33] = {0};
    for (int i = 0; i < 8; i++) {
        pl[i] = (uint8_t)(time_ms >> (56 - 8 * i));
    }
    pl[8] = 0xA2, pl[30] = n;
    return host_build(out, HOST_ALARM, pl, sizeof pl, true);
}

static size_t alarm(uint8_t *out, uint8_t n)  // a gateway alarm (0x5319) with counter n
{
    return alarm_at(out, n, 0);
}

static uint64_t be64(const uint8_t *p)
{
    uint64_t v = 0;
    for (int i = 0; i < 8; i++) {
        v = (v << 8) | p[i];
    }
    return v;
}

static void server_says(relay_t *r, const uint8_t *p, size_t n, uint32_t now)  // one unmasked binary frame
{
    uint8_t fr[300] = {0x82, (uint8_t)n};
    memcpy(fr + 2, p, n);
    relay_on_tcp(r, fr, n + 2, now);
}

// the payloads of the binary frames the relay sent (unmasked, concatenated)
static size_t to_server(uint8_t *out)
{
    size_t n = 0;
    for (size_t at = 0; at + 6 <= f.sent_len;) {
        const uint8_t *b = f.sent + at;
        size_t len = b[1] & 127, h = 2;
        if (len == 126) {
            len = (size_t)b[2] << 8 | b[3], h = 4;
        }
        for (size_t i = 0; i < len; i++) {
            out[n++] = b[h + 4 + i] ^ b[h + (i & 3)];
        }
        at += h + 4 + len;
    }
    return n;
}

static unsigned waiting(void)  // kept and not sent yet
{
    unsigned n = 0;
    for (unsigned i = 0; i < buf.count; i++) {
        n += !buf.queue[i].sent;
    }
    return n;
}

static void start(relay_t *r, uint32_t now)  // connected and past the settle time
{
    memset(&f, 0, sizeof f);
    f.rnd = 3;
    CHECK(relay_init(r, "ws://h:1/b", "d", NULL, &io));
    buffer_init(&buf, r, real_uart, NULL);
    handshake(r, now);
    buffer_tick(&buf, now + BUFFER_REPLAY_AFTER);
}

// Runs the platform's loop from *now to `until`, 10 ms a step; answers the WebSocket upgrade if `accept`
static void run(relay_t *r, uint32_t *now, uint32_t until, bool accept)
{
    for (; *now < until; *now += 10) {
        relay_tick(r, *now);
        if (accept && r->state == RELAY_HANDSHAKE) {
            relay_on_tcp(r, (const uint8_t *)ok101, strlen(ok101), *now);
            f.sent_len = 0;
        }
        buffer_tick(&buf, *now);
    }
}

// #32: the link dies without a sign. The relay's sends go on "working" until its ping stays unanswered, up to 40 s
// later. Every alarm of that time is ACKed to the gateway before it gives up and reaches the server once it is back.
static void dead_link(void)
{
    relay_t r;
    uint8_t a[80], got[4096], ack[16], ack2[16], l[80];
    size_t an = 0, ackn = host_build_ack(ack, HOST_ALARM, false), ack2n = host_build_ack(ack2, HOST_ALARM2, false);
    uint32_t now = 3010;
    start(&r, 0);
    run(&r, &now, 10000, false);
    for (uint8_t k = 1; k <= 3; k++) {
        an = alarm(a, k);
        buffer_from_gateway(&buf, a, an, now);
        run(&r, &now, now + BUFFER_HOST_ACK_MS, false);
        CHECK(f.uart_len == (k - 1) * ackn);  // the server has its time
        run(&r, &now, now + 20, false);
        CHECK(f.uart_len == k * ackn && !memcmp(f.uart + (k - 1) * ackn, ack, ackn));  // before the gateway gives up
    }
    uint8_t leak[33] = {0};
    leak[0] = 0xEA, leak[9] = 0x03;
    size_t ln = host_build(l, HOST_ALARM2, leak, sizeof leak, true);
    buffer_from_gateway(&buf, l, ln, now);
    run(&r, &now, now + BUFFER_HOST_ACK_MS + 20, false);
    CHECK(f.uart_len == 3 * ackn + ack2n && !memcmp(f.uart + 3 * ackn, ack2, ack2n));

    leak[9] = 0x05;  // a keypad's: a PIN that arrives late must not count as just typed
    ln = host_build(l, HOST_ALARM2, leak, sizeof leak, true);
    buffer_from_gateway(&buf, l, ln, now);
    run(&r, &now, now + BUFFER_HOST_ACK_MS + 20, false);
    CHECK(f.uart_len == 3 * ackn + ack2n && buf.count == 4);
    leak[9] = 0x03;
    ln = host_build(l, HOST_ALARM2, leak, sizeof leak, true);

    CHECK(r.state == RELAY_OPEN);
    run(&r, &now, 41000, false);
    CHECK(r.state != RELAY_OPEN && waiting() == 4 && buf.queued_total == 4 && buf.dropped_total == 0);
    f.uart_len = 0;
    leak[9] = 0x05;
    an = host_build(a, HOST_ALARM2, leak, sizeof leak, true);
    buffer_from_gateway(&buf, a, an, now);
    CHECK(buf.count == 4 && f.uart_len == 0);
    run(&r, &now, 41000 + RELAY_RECONNECT_MS + BUFFER_REPLAY_AFTER + 4 * BUFFER_REPLAY_EVERY, true);
    CHECK(to_server(got) == 3 * an + ln && waiting() == 0 && f.uart_len == 0);
    CHECK(got[35] == 1 && got[an + 35] == 2 && got[2 * an + 35] == 3 && !memcmp(got + 3 * an, l, ln));
    for (int k = 0; k < 3; k++) {
        server_says(&r, ack, ackn, now);
    }
    server_says(&r, ack2, ack2n, now);
    CHECK(buf.count == 0 && f.uart_len == 0);
}

// The new connection dies too, half way through the replay: what the server ACKed is done, the rest goes again
static void dead_during_replay(void)
{
    relay_t r;
    uint8_t a[80], got[4096], ack[16];
    size_t an = 0, ackn = host_build_ack(ack, HOST_ALARM, false);
    uint32_t now = 5010;
    start(&r, 0);
    relay_on_tcp_closed(&r, 5000);
    for (uint8_t k = 1; k <= 4; k++) {
        an = alarm(a, k);
        buffer_from_gateway(&buf, a, an, 5000);
    }
    run(&r, &now, 5000 + RELAY_RECONNECT_MS + BUFFER_REPLAY_AFTER + 2 * BUFFER_REPLAY_EVERY + 100, true);
    CHECK(waiting() == 1 && buf.count == 4);
    server_says(&r, ack, ackn, now);
    CHECK(buf.count == 3);
    relay_on_tcp_closed(&r, now);
    run(&r, &now, now + RELAY_RECONNECT_MS + BUFFER_REPLAY_AFTER + 1000, true);
    CHECK(to_server(got) == 3 * an && got[35] == 2 && got[an + 35] == 3 && got[2 * an + 35] == 4);
    CHECK(buf.dropped_total == 0);
}

// The server is slow, so the gateway resends: one entry here, the first ACK goes to the gateway, the ACKs of the
// copies stay here (the gateway would take them for the next alarm's), and they do not free the next alarm either
static void resends_and_late_acks(void)
{
    relay_t r;
    uint8_t a[80], ack[16];
    size_t an = alarm(a, 1), ackn = host_build_ack(ack, HOST_ALARM, false);
    uint32_t now = 10000;
    start(&r, 0);
    buffer_from_gateway(&buf, a, an, now);
    buffer_from_gateway(&buf, a, an, now + 120);
    CHECK(buf.count == 1 && f.uart_len == 0);
    server_says(&r, ack, ackn, now + 200);
    CHECK(f.uart_len == ackn);
    an = alarm(a, 2);
    buffer_from_gateway(&buf, a, an, now + 210);
    server_says(&r, ack, ackn, now + 320);  // of the copy
    CHECK(f.uart_len == ackn && buf.count == 1 && buf.queue[0].pkt[35] == 2);

    // a resend after the relay's own ACK (lost on the UART): ACKed again
    buffer_tick(&buf, now + 210 + BUFFER_HOST_ACK_MS);
    CHECK(f.uart_len == 2 * ackn);
    buffer_from_gateway(&buf, a, an, now + 700);
    CHECK(f.uart_len == 3 * ackn && buf.count == 1);

    // the link goes when the server has ACKed one of the two copies: not sent again
    server_says(&r, ack, ackn, now + 710);
    CHECK(buf.count == 1);
    relay_on_tcp_closed(&r, now + 720);
    buffer_tick(&buf, now + 720);
    CHECK(buf.count == 0 && f.uart_len == 3 * ackn);
}

// WS ping/pong frames update relay->last_rx_ms, but must NOT expire un-ACKed alarms (#32); only a real host packet does
static void ws_ping_pong_does_not_drop_alarm(void)
{
    relay_t r;
    uint8_t a[80], other[16], ping[2] = {0x89, 0x00}, pong[2] = {0x8A, 0x00};
    size_t an = alarm(a, 7), tn = host_build(other, HOST_TIME_SYNC, (const uint8_t *)"\0\0\0\0\0\0\0\1", 8, false);
    uint32_t now = 10000;
    start(&r, 0);
    buffer_from_gateway(&buf, a, an, now);
    CHECK(buf.count == 1 && f.uart_len == 0);

    // ping and pong well past BUFFER_ACK_TIMEOUT: relay ACKs gateway locally, but keeps alarm for resend
    relay_on_tcp(&r, ping, sizeof ping, now + BUFFER_ACK_TIMEOUT + 500);
    buffer_tick(&buf, now + BUFFER_ACK_TIMEOUT + 500);
    CHECK(buf.count == 1 && buf.queue[0].sent && !buf.queue[0].server_acked);
    relay_on_tcp(&r, pong, sizeof pong, now + BUFFER_ACK_TIMEOUT + 1000);
    buffer_tick(&buf, now + BUFFER_ACK_TIMEOUT + 1000);
    CHECK(buf.count == 1);

    // a real host packet from the server well after sent_ms does expire the un-ACKed alarm
    server_says(&r, other, tn, now + BUFFER_ACK_TIMEOUT + 1500);
    buffer_tick(&buf, now + BUFFER_ACK_TIMEOUT + 1500);
    CHECK(buf.count == 0);

    // after reconnect, stale last_app_rx_ms from the old connection must not expire a new alarm
    relay_on_tcp_closed(&r, now + BUFFER_ACK_TIMEOUT + 1600);
    buffer_tick(&buf, now + BUFFER_ACK_TIMEOUT + 1600);
    CHECK(!buf.has_app_rx);
}

// Link closes during a gateway resend (relay_on_uart fails): unsend() ACKs the queued entry once, and keep() must not
// send a second local ACK for that same entry in the same call
static void no_double_ack_on_link_close_during_resend(void)
{
    relay_t r;
    uint8_t a[80], ack[16], pad[16];
    size_t an = alarm(a, 9), ackn = host_build_ack(ack, HOST_ALARM, false);
    size_t pn = host_build(pad, 0x4305, (const uint8_t *)"77AA5511", 8, true);
    uint32_t now = 20000;
    start(&r, 0);
    buffer_from_gateway(&buf, a, an, now);
    CHECK(buf.count == 1 && f.uart_len == 0 && !buf.queue[0].gw_acked);

    // fast path: socket write fails on gateway resend
    f.up = false;
    buffer_from_gateway(&buf, a, an, now + 100);
    CHECK(r.state != RELAY_OPEN && buf.count == 1 && waiting() == 1 && buf.queue[0].gw_acked);
    CHECK(f.uart_len == ackn && !memcmp(f.uart, ack, ackn));

    // slow/per-byte path (translate_sync forces per-byte; non-alarm packet closes link before resend): also one ACK
    start(&r, 0);
    buf.translate_sync = true;
    buffer_from_gateway(&buf, a, an, now);
    CHECK(buf.count == 1 && f.uart_len == 0);
    uint8_t combo[128];
    memcpy(combo, pad, pn);
    memcpy(combo + pn, a, an);
    f.up = false;
    buffer_from_gateway(&buf, combo, pn + an, now + 100);
    CHECK(r.state != RELAY_OPEN && buf.count == 1 && waiting() == 1 && buf.queue[0].gw_acked);
    CHECK(f.uart_len == ackn && !memcmp(f.uart, ack, ackn));
    buf.translate_sync = false;
}

int main(void)
{
    relay_t r;
    uint8_t a[80], ack[16], got[4096], other[16];
    size_t an, ackn = host_build_ack(ack, HOST_ALARM, false);
    f.rnd = 3;
    CHECK(relay_init(&r, "ws://h:1/b", "d", NULL, &io));
    buffer_init(&buf, &r, real_uart, NULL);
    handshake(&r, 0);

    // up (past post-connect settle): an alarm goes straight on, no ACK from the relay, nothing queued
    an = alarm(a, 1);
    buffer_from_gateway(&buf, a, an, BUFFER_REPLAY_AFTER + 10);
    CHECK(to_server(got) == an && !memcmp(got, a, an) && f.uart_len == 0 && buf.count == 1);
    server_says(&r, ack, ackn, BUFFER_REPLAY_AFTER + 20);  // the server has it: not kept any more, the gateway's ACK
    CHECK(buf.count == 0 && f.uart_len == ackn && !memcmp(f.uart, ack, ackn));
    f.uart_len = 0;

    // down: alarms ACKed in the host's place and queued; a scan result is neither
    relay_on_tcp_closed(&r, 3100);
    f.sent_len = 0;
    for (uint8_t k = 2; k <= 4; k++) {
        an = alarm(a, k);
        buffer_from_gateway(&buf, a, an, 3200);
    }
    size_t sn = host_build(other, HOST_SCAN_RESULT, (const uint8_t *)"\xa3", 1, true);
    buffer_from_gateway(&buf, other, sn, 3210);
    CHECK(buf.count == 3 && f.uart_len == 3 * ackn && !memcmp(f.uart, ack, ackn) && f.sent_len == 0);

    // up again: nothing for BUFFER_REPLAY_AFTER, then one alarm each BUFFER_REPLAY_EVERY, in order
    handshake(&r, 3100 + RELAY_RECONNECT_MS);
    uint32_t t0 = 3100 + RELAY_RECONNECT_MS;
    buffer_tick(&buf, t0 + BUFFER_REPLAY_AFTER - 1);
    CHECK(f.sent_len == 0);
    buffer_tick(&buf, t0 + BUFFER_REPLAY_AFTER);
    an = alarm(a, 2);
    CHECK(to_server(got) == an && !memcmp(got, a, an) && waiting() == 2);
    buffer_tick(&buf, t0 + BUFFER_REPLAY_AFTER + 1);  // not yet
    CHECK(to_server(got) == an);
    buffer_tick(&buf, t0 + BUFFER_REPLAY_AFTER + BUFFER_REPLAY_EVERY);
    buffer_tick(&buf, t0 + BUFFER_REPLAY_AFTER + 2 * BUFFER_REPLAY_EVERY);
    CHECK(waiting() == 0 && buf.replayed_total == 3 && to_server(got) == 3 * an && got[2 * an + 35] == 4);

    // the server's ACKs of the 3 replays are kept from the gateway; a time sync (0x5333) passes; then ACKs pass again
    f.uart_len = 0;
    for (int k = 0; k < 3; k++) {
        server_says(&r, ack, ackn, t0 + 4000);
    }
    CHECK(f.uart_len == 0 && buf.count == 0);
    size_t tn = host_build(other, HOST_TIME_SYNC, (const uint8_t *)"\0\0\0\0\0\0\0\1", 8, false);
    server_says(&r, other, tn, t0 + 4000);
    CHECK(f.uart_len == tn && !memcmp(f.uart, other, tn));
    server_says(&r, ack, ackn, t0 + 4000);
    CHECK(f.uart_len == tn + ackn);  // an ACK of a live alarm: the gateway's

    // full: the oldest go
    relay_on_tcp_closed(&r, t0 + 5000);
    for (uint8_t k = 0; k < BUFFER_ALARMS + 3; k++) {
        an = alarm(a, k);
        buffer_from_gateway(&buf, a, an, t0 + 5000);
    }
    CHECK(buf.count == BUFFER_ALARMS && buf.dropped_total == 3 && buf.queue[0].pkt[5 + 30] == 3);

    // FIFO ordering during post-connect settle and mid-drain, plus the end of the wait for lost ACKs (TASK-02)
    buffer_init(&buf, &r, real_uart, NULL);
    relay_on_tcp_closed(&r, 10000);
    f.sent_len = f.uart_len = 0;
    an = alarm(a, 10);
    buffer_from_gateway(&buf, a, an, 10100);
    an = alarm(a, 11);
    buffer_from_gateway(&buf, a, an, 10200);
    CHECK(buf.count == 2 && f.uart_len == 2 * ackn);

    uint32_t t1 = 10000 + RELAY_RECONNECT_MS;
    handshake(&r, t1);
    f.uart_len = 0;
    // during the 3 s settle window: handshake replies pass straight through, while live alarms queue at the tail
    size_t inqn = host_build(other, 0x4328, (const uint8_t *)"\x01", 1, true);
    buffer_from_gateway(&buf, other, inqn, t1 + 500);
    CHECK(to_server(got) == inqn && !memcmp(got, other, inqn));
    f.sent_len = 0;
    an = alarm(a, 12);
    buffer_from_gateway(&buf, a, an, t1 + 1000);
    CHECK(f.sent_len == 0 && buf.count == 3 && f.uart_len == ackn);

    // start draining #10, then #13 arrives mid-drain (50 ms later) and must queue behind #11 and #12
    buffer_tick(&buf, t1 + BUFFER_REPLAY_AFTER);
    CHECK(waiting() == 2 && to_server(got) == an && got[35] == 10);
    an = alarm(a, 13);
    buffer_from_gateway(&buf, a, an, t1 + BUFFER_REPLAY_AFTER + 50);
    CHECK(waiting() == 3 && f.uart_len == 2 * ackn && to_server(got) == an);

    // finish draining #11, #12, #13 in strict chronological FIFO order
    for (int step = 1; step <= 3; step++) {
        buffer_tick(&buf, t1 + BUFFER_REPLAY_AFTER + (uint32_t)step * BUFFER_REPLAY_EVERY);
    }
    CHECK(waiting() == 0 && buf.count == 4 && to_server(got) == 4 * an);
    CHECK(got[0 * an + 35] == 10 && got[1 * an + 35] == 11 && got[2 * an + 35] == 12 && got[3 * an + 35] == 13);

    // once none waits, live alarm #14 passes straight through with no local ACK
    f.sent_len = f.uart_len = 0;
    an = alarm(a, 14);
    uint32_t last_rep = t1 + BUFFER_REPLAY_AFTER + 3 * BUFFER_REPLAY_EVERY;
    buffer_from_gateway(&buf, a, an, last_rep + 50);
    CHECK(to_server(got) == an && got[35] == 14 && f.uart_len == 0 && buf.count == 5);

    // server drops 3 of the 5 ACKs: once it says anything BUFFER_ACK_TIMEOUT after the last send, it had them all, and
    // the ACK of the next live alarm reaches the UART
    server_says(&r, ack, ackn, last_rep + 100);
    server_says(&r, ack, ackn, last_rep + 100);
    CHECK(buf.count == 3 && f.uart_len == 0);
    buffer_tick(&buf, last_rep + 50 + BUFFER_ACK_TIMEOUT);  // silence proves nothing
    CHECK(buf.count == 3 && f.uart_len == ackn);            // (#14 ACKed in the host's place by now)
    tn = host_build(other, HOST_TIME_SYNC, (const uint8_t *)"\0\0\0\0\0\0\0\1", 8, false);
    server_says(&r, other, tn, last_rep + 50 + BUFFER_ACK_TIMEOUT);
    buffer_tick(&buf, last_rep + 50 + BUFFER_ACK_TIMEOUT);
    CHECK(buf.count == 0);
    f.uart_len = 0;
    an = alarm(a, 15);
    buffer_from_gateway(&buf, a, an, last_rep + 3000);
    server_says(&r, ack, ackn, last_rep + 3010);
    CHECK(f.uart_len == ackn && !memcmp(f.uart, ack, ackn) && buf.count == 0);

    dead_link();
    dead_during_replay();
    resends_and_late_acks();
    ws_ping_pong_does_not_drop_alarm();
    no_double_ack_on_link_close_during_resend();

    // cold-boot 1970 timestamps rebased on 0x5333 time sync; post-2020 timestamps untouched; checksums valid
    buffer_init(&buf, &r, real_uart, NULL);
    relay_on_tcp_closed(&r, 0);
    f.sent_len = f.uart_len = 0;
    an = alarm_at(a, 20, 200);
    buffer_from_gateway(&buf, a, an, 200);
    an = alarm_at(a, 21, 1200);
    buffer_from_gateway(&buf, a, an, 1200);
    an = alarm_at(a, 22, 1700000001500ULL);
    buffer_from_gateway(&buf, a, an, 1500);

    handshake(&r, 6200);
    uint8_t ts_pl[8];
    uint64_t srv_epoch = 1700000006700ULL;
    for (int i = 0; i < 8; i++) {
        ts_pl[i] = (uint8_t)(srv_epoch >> (56 - 8 * i));
    }
    tn = host_build(other, HOST_TIME_SYNC, ts_pl, 8, false);
    server_says(&r, other, tn, 6700);

    for (int step = 0; step < 3; step++) {
        buffer_tick(&buf, 6200 + BUFFER_REPLAY_AFTER + (uint32_t)step * BUFFER_REPLAY_EVERY);
    }
    CHECK(to_server(got) == 3 * an);
    host_pkt_t p0, p1, p2;
    CHECK(host_parse(got + 0 * an, an, &p0) && be64(p0.payload) == 1700000000200ULL);
    CHECK(host_parse(got + 1 * an, an, &p1) && be64(p1.payload) == 1700000001200ULL);
    CHECK(host_parse(got + 2 * an, an, &p2) && be64(p2.payload) == 1700000001500ULL);

    // remote /ws/bridge SBL filter (TASK-11): 0x4312 and OWS_SUB_ENTER_SBL are dropped (whole or split byte-by-byte),
    // while benign commands (Inquiry 0x4327, OWS_SUB_FLAGS) pass straight through to UART.
    buffer_init(&buf, &r, real_uart, NULL);
    relay_on_tcp_closed(&r, 15000);
    handshake(&r, 15000 + RELAY_RECONNECT_MS);
    f.uart_len = 0;
    uint8_t upd[16], sbl_cmd[16], inq[16], flg[16];
    size_t updn = host_build(upd, HOST_UPDATE_MODE, NULL, 0, false);
    static const uint8_t sbl_pl[5] = {OWS_SUB_ENTER_SBL, 'O', 'S', 'B', 'L'};
    size_t sbln = host_build(sbl_cmd, HOST_OWS_CMD, sbl_pl, sizeof sbl_pl, false);
    size_t inq_req_n = host_build(inq, HOST_INQUIRY, NULL, 0, false);
    static const uint8_t flg_pl[1] = {OWS_SUB_FLAGS};
    size_t flgn = host_build(flg, HOST_OWS_CMD, flg_pl, sizeof flg_pl, false);

    server_says(&r, upd, updn, 20100);
    server_says(&r, sbl_cmd, sbln, 20110);
    CHECK(f.uart_len == 0);
    for (size_t i = 0; i < updn; i++) {
        server_says(&r, upd + i, 1, 20200 + (uint32_t)i);
    }
    for (size_t i = 0; i < sbln; i++) {
        server_says(&r, sbl_cmd + i, 1, 20300 + (uint32_t)i);
    }
    CHECK(f.uart_len == 0);
    server_says(&r, inq, inq_req_n, 20400);
    server_says(&r, flg, flgn, 20410);
    CHECK(f.uart_len == inq_req_n + flgn && !memcmp(f.uart, inq, inq_req_n) && !memcmp(f.uart + inq_req_n, flg, flgn));

    // Passive sensor telemetry (TASK-17): tracks MAC, type, RSSI, battery mV, and last_seen_ms on both fast & queued
    // paths; preserves prior battery across 0xAB/0xAD (bat_raw=0); LRU-evicts oldest when BUFFER_SENSORS is full.
    buffer_init(&buf, &r, real_uart, NULL);
    relay_on_tcp_closed(&r, 30000);
    handshake(&r, 30000 + RELAY_RECONNECT_MS);

    uint8_t pt_v1[17] = {0xA2, '7', '7', '7', 'B', '4', '2', 'D', 'F', 0x01, 24, 96, 0, 1, 1, 0, 1};
    uint8_t pl_s[40];
    size_t pl_len = host_alarm_payload(pl_s, pt_v1, sizeof pt_v1, 1700000030000ULL, 65);
    an = host_build(a, HOST_ALARM, pl_s, pl_len, true);
    buffer_from_gateway(&buf, a, an, 40000);
    CHECK(buf.sensor_count == 1 && !strcmp(buf.sensors[0].mac, "777B42DF") && buf.sensors[0].type == 0x01);
    CHECK(buf.sensors[0].last_rssi == -65 && buf.sensors[0].last_bat_mv == 3000 &&
          buf.sensors[0].last_seen_ms == 40000);

    // 0xAB motion summary (no battery byte) and 0xAD replay (bat_raw=0) while offline update RSSI/seen, keep bat_mv
    relay_on_tcp_closed(&r, 40500);
    uint8_t pt_ab[23] = {0xAB, '7', '7', '7', 'B', '4', '2', 'D', 'F', 0x02};
    pt_ab[22] = 0x01;
    pl_len = host_alarm_payload(pl_s, pt_ab, sizeof pt_ab, 1700000031000ULL, 78);
    an = host_build(a, HOST_ALARM, pl_s, pl_len, true);
    buffer_from_gateway(&buf, a, an, 41000);
    CHECK(buf.sensor_count == 1 && buf.sensors[0].type == 0x02 && buf.sensors[0].last_rssi == -78);
    CHECK(buf.sensors[0].last_bat_mv == 3000 && buf.sensors[0].last_seen_ms == 41000);

    uint8_t pt_ad[17] = {0xA2, '7', '7', '7', 'B', '4', '2', 'D', 'F', 0x02, 0, 0, 0, 1, 0, 0, 2};
    pl_len = host_alarm_payload(pl_s, pt_ad, sizeof pt_ad, 1700000032000ULL, 81);
    an = host_build(a, HOST_ALARM, pl_s, pl_len, true);
    buffer_from_gateway(&buf, a, an, 42000);
    CHECK(buf.sensors[0].last_rssi == -81 && buf.sensors[0].last_bat_mv == 3000 &&
          buf.sensors[0].last_seen_ms == 42000);

    // Fill remaining 31 slots + 1 overflow: oldest (42000 ms vs 43000+ ms) is evicted unless refreshed first
    for (unsigned idx = 1; idx < BUFFER_SENSORS; idx++) {
        uint8_t pt_k[17] = {0xA1, '7', '7', 'C', 'C', '0', '0', 0, 0, 0x0E, 22, 41, 0, 1, 0, 0, 1};
        pt_k[7] = (uint8_t)("0123456789ABCDEF"[(idx >> 4) & 15]);
        pt_k[8] = (uint8_t)("0123456789ABCDEF"[idx & 15]);
        pl_len = host_alarm_payload(pl_s, pt_k, sizeof pt_k, 1700000040000ULL, 55);
        an = host_build(a, HOST_ALARM, pl_s, pl_len, true);
        buffer_from_gateway(&buf, a, an, 43000 + idx * 10);
    }
    CHECK(buf.sensor_count == BUFFER_SENSORS && buf.sensors[1].last_bat_mv == 1281);
    // Refresh 777B42DF at 50000 ms so slot 1 ("77CC0001" at 43010 ms) becomes the LRU victim
    pl_len = host_alarm_payload(pl_s, pt_v1, sizeof pt_v1, 1700000050000ULL, 60);
    an = host_build(a, HOST_ALARM, pl_s, pl_len, true);
    buffer_from_gateway(&buf, a, an, 50000);

    uint8_t pt_new[17] = {0xE8, '7', '7', 'D', 'D', '9', '9', '9', '9', 0x07, 25, 48, 0, 3, 21, 50, 45};
    uint8_t pt_e8[19];
    memcpy(pt_e8, pt_new, 17);
    pt_e8[17] = 0;
    pt_e8[18] = 5;
    pl_len = host_alarm_payload(pl_s, pt_e8, sizeof pt_e8, 1700000051000ULL, 70);
    an = host_build(a, HOST_ALARM, pl_s, pl_len, true);
    buffer_from_gateway(&buf, a, an, 51000);
    CHECK(buf.sensor_count == BUFFER_SENSORS && !strcmp(buf.sensors[0].mac, "777B42DF"));
    CHECK(!strcmp(buf.sensors[1].mac, "77DD9999") && buf.sensors[1].type == 0x07 && buf.sensors[1].last_bat_mv == 1500);

    // Empty-queue post-connect settle window: when count == 0 at RELAY_OPEN, 0x5315 (FinishAuth) at open + 200 ms
    // passes straight through, while 0x5319 at open + 500 ms is locally ACKed and held until open + 3000 ms.
    buffer_init(&buf, &r, real_uart, NULL);
    relay_on_tcp_closed(&r, 60000);
    uint32_t t_open = 60000 + RELAY_RECONNECT_MS;
    handshake(&r, t_open);
    f.sent_len = f.uart_len = 0;
    CHECK(buf.count == 0);

    size_t authn = host_build(other, 0x5315, (const uint8_t *)"\x01", 1, true);
    buffer_from_gateway(&buf, other, authn, t_open + 200);
    CHECK(to_server(got) == authn && !memcmp(got, other, authn) && f.uart_len == 0 && buf.count == 0);
    f.sent_len = 0;

    size_t macn = host_build(other, 0x4305, (const uint8_t *)"777B42DF", 8, true);
    buffer_from_gateway(&buf, other, macn, t_open + 250);
    CHECK(to_server(got) == macn && !strcmp(buf.gateway_mac, "777B42DF"));
    f.sent_len = 0;

    an = alarm(a, 99);
    buffer_from_gateway(&buf, a, an, t_open + 500);
    CHECK(f.sent_len == 0 && buf.count == 1 && f.uart_len == ackn && !memcmp(f.uart, ack, ackn));

    buffer_tick(&buf, t_open + BUFFER_REPLAY_AFTER - 1);
    CHECK(f.sent_len == 0 && buf.count == 1);
    buffer_tick(&buf, t_open + BUFFER_REPLAY_AFTER);
    CHECK(to_server(got) == an && !memcmp(got, a, an) && waiting() == 0 && buf.count == 1);

    // CH554 sync translation (0x43 <-> 0x53) for stock CC1310 gateway firmware:
    // 1. Server 0x4327 (INQUIRY) -> UART 0x5327; gateway 0x53FF (ACK 0x27) dropped; gateway 0x5328 -> UART ACK 0x5328 + server 0x4328
    // 2. Server 0x4304 (GET_MAC) -> UART 0x5304; gateway 0x53FF (ACK 0x04) dropped; gateway 0x5305 -> UART ACK 0x5305 + server 0x4305 + records gateway_mac
    // 3. Server 0x4302 (GET_ENR) -> UART 0x5302; gateway 0x53FF (ACK 0x02) dropped; gateway 0x5303 -> UART ACK 0x5303 + server 0x4303
    // 4. Server 0x43FF ACK is dropped (already ACKed on UART)
    buffer_init(&buf, &r, real_uart, NULL);
    buf.translate_sync = true;
    relay_on_tcp_closed(&r, 70000);
    uint32_t t_stock = 70000 + RELAY_RECONNECT_MS;
    handshake(&r, t_stock);
    f.sent_len = f.uart_len = 0;

    uint8_t req43[32], exp53[32], gw_ack[16], gw_rsp53[32], exp_ack53[16], exp_rsp43[32];
    size_t n_req = host_build(req43, HOST_INQUIRY, NULL, 0, false);
    size_t n_exp53 = host_build(exp53, 0x5327, NULL, 0, false);
    server_says(&r, req43, n_req, t_stock + 4000);
    CHECK(f.uart_len == n_exp53 && !memcmp(f.uart, exp53, n_exp53));
    f.uart_len = 0;

    size_t n_gw_ack = host_build_ack(gw_ack, 0x5327, true);
    size_t n_gw_rsp = host_build(gw_rsp53, 0x5328, (const uint8_t *)"\x01", 1, true);
    size_t n_exp_ack = host_build_ack(exp_ack53, 0x5328, false);
    size_t n_exp_rsp = host_build(exp_rsp43, 0x4328, (const uint8_t *)"\x01", 1, true);
    buffer_from_gateway(&buf, gw_ack, n_gw_ack, t_stock + 4010);
    CHECK(f.sent_len == 0 && f.uart_len == 0);
    buffer_from_gateway(&buf, gw_rsp53, n_gw_rsp, t_stock + 4020);
    CHECK(f.uart_len == n_exp_ack && !memcmp(f.uart, exp_ack53, n_exp_ack));
    CHECK(to_server(got) == n_exp_rsp && !memcmp(got, exp_rsp43, n_exp_rsp));
    f.sent_len = f.uart_len = 0;

    // GET_MAC (0x4304 -> 0x5304 -> 0x5305 -> 0x4305)
    n_req = host_build(req43, HOST_GET_MAC, NULL, 0, false);
    n_exp53 = host_build(exp53, 0x5304, NULL, 0, false);
    server_says(&r, req43, n_req, t_stock + 4100);
    CHECK(f.uart_len == n_exp53 && !memcmp(f.uart, exp53, n_exp53));
    f.uart_len = 0;

    n_gw_ack = host_build_ack(gw_ack, 0x5304, true);
    n_gw_rsp = host_build(gw_rsp53, 0x5305, (const uint8_t *)"77A85A36", 8, true);
    n_exp_ack = host_build_ack(exp_ack53, 0x5305, false);
    n_exp_rsp = host_build(exp_rsp43, 0x4305, (const uint8_t *)"77A85A36", 8, true);
    buffer_from_gateway(&buf, gw_ack, n_gw_ack, t_stock + 4110);
    buffer_from_gateway(&buf, gw_rsp53, n_gw_rsp, t_stock + 4120);
    CHECK(f.uart_len == n_exp_ack && !memcmp(f.uart, exp_ack53, n_exp_ack));
    CHECK(to_server(got) == n_exp_rsp && !memcmp(got, exp_rsp43, n_exp_rsp));
    CHECK(!strcmp(buf.gateway_mac, "77A85A36"));
    f.sent_len = f.uart_len = 0;

    // Server 0x43FF ACK is suppressed on UART
    uint8_t ack43[16];
    size_t n_ack43 = host_build_ack(ack43, 0x4305, false);
    server_says(&r, ack43, n_ack43, t_stock + 4130);
    CHECK(f.uart_len == 0);

    // GET_ENR (0x4302 -> 0x5302 -> 0x5303 -> 0x4303)
    static const uint8_t enr_chal[16] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16};
    static const uint8_t enr_ans[16] = {16, 15, 14, 13, 12, 11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1};
    n_req = host_build(req43, HOST_GET_ENR, enr_chal, sizeof enr_chal, false);
    n_exp53 = host_build(exp53, 0x5302, enr_chal, sizeof enr_chal, false);
    server_says(&r, req43, n_req, t_stock + 4200);
    CHECK(f.uart_len == n_exp53 && !memcmp(f.uart, exp53, n_exp53));
    f.uart_len = 0;

    n_gw_ack = host_build_ack(gw_ack, 0x5302, true);
    n_gw_rsp = host_build(gw_rsp53, 0x5303, enr_ans, sizeof enr_ans, true);
    n_exp_ack = host_build_ack(exp_ack53, 0x5303, false);
    n_exp_rsp = host_build(exp_rsp43, 0x4303, enr_ans, sizeof enr_ans, true);
    buffer_from_gateway(&buf, gw_ack, n_gw_ack, t_stock + 4210);
    buffer_from_gateway(&buf, gw_rsp53, n_gw_rsp, t_stock + 4220);
    CHECK(f.uart_len == n_exp_ack && !memcmp(f.uart, exp_ack53, n_exp_ack));
    CHECK(to_server(got) == n_exp_rsp && !memcmp(got, exp_rsp43, n_exp_rsp));
    f.sent_len = f.uart_len = 0;

    // An async request the host sends itself (0x5306, Get ENR key) is not translated: it goes out as it is, its
    // 0x53FF ACK and its 0x5307 reply go to the host unchanged, and the relay does not ACK the reply itself
    uint8_t req53[16], key[32];
    size_t n_req53 = host_build(req53, 0x5306, NULL, 0, false);
    server_says(&r, req53, n_req53, t_stock + 4300);
    CHECK(f.uart_len == n_req53 && !memcmp(f.uart, req53, n_req53));
    f.uart_len = 0;
    n_gw_ack = host_build_ack(gw_ack, 0x5306, true);
    size_t n_key = host_build(key, 0x5307, (const uint8_t *)"WYZE098765432101", 16, true);
    buffer_from_gateway(&buf, gw_ack, n_gw_ack, t_stock + 4310);
    buffer_from_gateway(&buf, key, n_key, t_stock + 4320);
    CHECK(f.uart_len == 0);
    size_t n_got = to_server(got);
    CHECK(n_got == n_gw_ack + n_key && !memcmp(got, gw_ack, n_gw_ack) && !memcmp(got + n_gw_ack, key, n_key));
    f.sent_len = f.uart_len = 0;

    // With the contact's MAC known, Get MAC is answered by the relay itself, as a dongle's CH554 does (the stock
    // CC1310 answers zeros): nothing on the UART, 0x4305 with the MAC to the host
    memcpy(buf.ch554_mac, "7779749A", 9);
    n_req = host_build(req43, HOST_GET_MAC, NULL, 0, false);
    n_exp_rsp = host_build(exp_rsp43, 0x4305, (const uint8_t *)"7779749A", 8, true);
    server_says(&r, req43, n_req, t_stock + 4400);
    CHECK(f.uart_len == 0);
    CHECK(to_server(got) == n_exp_rsp && !memcmp(got, exp_rsp43, n_exp_rsp));
    CHECK(!strcmp(buf.gateway_mac, "7779749A"));

    // Outage buffer keeps OTA_DONE, GW_BOOT, and SENSOR_CMD_RSP alongside SENSOR_INFO (#16), while still dropping
    // OVERHEARD_SEALED and SENSOR_DEBUG.
    buffer_init(&buf, &r, real_uart, NULL);
    relay_on_tcp_closed(&r, 20000);
    f.sent_len = f.uart_len = 0;
    uint8_t ev_ota[32], ev_boot[16], ev_rsp[32], ev_oh[24], ev_dbg[24];
    static const uint8_t pl_ota[14] = {OWS_SUB_OTA_DONE, 'A', 'B', 'C', 'D', '1', '2', '3', '4', 0, 0, 0, 0, 2};
    static const uint8_t pl_boot[3] = {OWS_SUB_GW_BOOT, 2, 1};
    static const uint8_t pl_rsp[14] = {OWS_SUB_SENSOR_CMD_RSP, 0, 0, 0, 0, 0, 0, 0, 1, 7, 1, 0, 0, 40};
    static const uint8_t pl_oh[6] = {OWS_SUB_OVERHEARD_SEALED, 1, 2, 60, 0xAA, 0xBB};
    static const uint8_t pl_dbg[6] = {OWS_SUB_SENSOR_DEBUG, 0, 0, 0, 0, 1};
    size_t n_ota = host_build(ev_ota, HOST_OWS_RSP, pl_ota, sizeof pl_ota, true);
    size_t n_boot = host_build(ev_boot, HOST_OWS_RSP, pl_boot, sizeof pl_boot, true);
    size_t n_rsp = host_build(ev_rsp, HOST_OWS_RSP, pl_rsp, sizeof pl_rsp, true);
    size_t n_oh = host_build(ev_oh, HOST_OWS_RSP, pl_oh, sizeof pl_oh, true);
    size_t n_dbg = host_build(ev_dbg, HOST_OWS_RSP, pl_dbg, sizeof pl_dbg, true);
    buffer_from_gateway(&buf, ev_ota, n_ota, 20010);
    buffer_from_gateway(&buf, ev_oh, n_oh, 20020);
    buffer_from_gateway(&buf, ev_boot, n_boot, 20030);
    buffer_from_gateway(&buf, ev_dbg, n_dbg, 20040);
    buffer_from_gateway(&buf, ev_rsp, n_rsp, 20050);
    CHECK(buf.count == 3);
    uint32_t t_ev = 20000 + RELAY_RECONNECT_MS;
    handshake(&r, t_ev);
    for (int step = 0; step < 3; step++) {
        buffer_tick(&buf, t_ev + BUFFER_REPLAY_AFTER + (uint32_t)step * BUFFER_REPLAY_EVERY);
    }
    size_t n_ev = to_server(got);
    CHECK(n_ev == n_ota + n_boot + n_rsp);
    CHECK(!memcmp(got, ev_ota, n_ota) && !memcmp(got + n_ota, ev_boot, n_boot) &&
          !memcmp(got + n_ota + n_boot, ev_rsp, n_rsp));

    printf("%d checks, %d failed\n", checks, failures);
    return failures != 0;
}
