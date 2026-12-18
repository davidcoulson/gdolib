/* GdoLib - A library for controlling garage door openers.
 * Copyright (C) 2024  Konnected Inc.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/*
 * Sec+ v2 RX framing tests (PR #36). gdo.c is included directly so the real, unmodified
 * gdo_main_task() runs against the fake UART in idf_fake.c. Each test scripts what the
 * opener puts on the wire; the script is fed to the task one step at a time whenever it
 * would otherwise block, so task-local state (rx_pending) carries across the whole scenario.
 */

#include "../../gdo.c"

static int g_failures;
static int g_checks;

#define CHECK(cond) do { \
    g_checks++; \
    if (!(cond)) { \
        g_failures++; \
        printf("    FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    } \
} while (0)

#define CHECK_EQ(actual, expected) do { \
    long long a_ = (long long)(actual), e_ = (long long)(expected); \
    g_checks++; \
    if (a_ != e_) { \
        g_failures++; \
        printf("    FAIL %s:%d: %s == %lld, expected %lld\n", __FILE__, __LINE__, #actual, a_, e_); \
    } \
} while (0)

/* ---------------------------------------------------------------- opener script */

#define OPENER_ID 0x00ABCDEF12ULL
#define FRAME_SIZE 19
#define MAX_STEPS 32

typedef struct {
    uint32_t at_ms;        // clock value when this step happens
    uint8_t bytes[64];     // bytes appended to the UART RX buffer
    size_t len;
    uint8_t breaks;        // UART_BREAK events posted
    uint16_t data_size;    // size of the UART_DATA event posted (0 = none)
    void (*before)(void);  // optional state change applied first
} step_t;

static step_t s_steps[MAX_STEPS];
static int s_step_count, s_next_step;
static uint32_t s_base_ms;
static uint32_t s_opener_rolling = 0x1000;

static int s_get_status_queued;

static void post_uart_event(uart_event_type_t type, size_t size) {
    gdo_event_t ev = {0};
    ev.uart_event.type = type;
    ev.uart_event.size = size;
    xQueueSend(gdo_event_queue, &ev, 0);
}

static bool feed_next_step(void) {
    if (s_next_step >= s_step_count) {
        return false;
    }
    step_t *s = &s_steps[s_next_step++];
    fake_set_time_ms(s_base_ms + s->at_ms);
    if (s->before) {
        s->before();
    }
    fake_uart_rx(s->bytes, s->len);
    for (int i = 0; i < s->breaks; i++) {
        post_uart_event(UART_BREAK, 0);
    }
    if (s->data_size) {
        post_uart_event(UART_DATA, s->data_size);
    }
    return true;
}

static void on_queue_send(QueueHandle_t q, const void *item) {
    if (q == gdo_tx_queue && ((const gdo_tx_message_t *)item)->cmd == GDO_CMD_GET_STATUS) {
        s_get_status_queued++;
    }
}

/* Builds the 19-byte wireline STATUS frame an opener sends for a door state. */
static void status_frame(uint8_t out[FRAME_SIZE], gdo_door_state_t door) {
    uint8_t byte1 = 0x40; // obstruction bit is active-low: set = clear
    uint32_t data = (byte1 << 16) | ((uint32_t)door << 8) | (GDO_CMD_STATUS & 0xff);
    uint64_t fixed = ((uint64_t)(GDO_CMD_STATUS & ~0xff) << 24) | OPENER_ID;
    if (encode_wireline(s_opener_rolling++, fixed, data, out) != 0) {
        printf("encode_wireline failed\n");
        exit(2);
    }
}

static step_t *add_step(uint32_t at_ms) {
    step_t *s = &s_steps[s_step_count++];
    memset(s, 0, sizeof(*s));
    s->at_ms = at_ms;
    return s;
}

static void add_bytes(step_t *s, const uint8_t *bytes, size_t len) {
    memcpy(s->bytes + s->len, bytes, len);
    s->len += len;
}

/* A well-formed frame on the wire: break, then 19 bytes. */
static void opener_sends(uint32_t at_ms, gdo_door_state_t door) {
    uint8_t frame[FRAME_SIZE];
    status_frame(frame, door);
    step_t *s = add_step(at_ms);
    add_bytes(s, frame, FRAME_SIZE);
    s->breaks = 1;
    s->data_size = FRAME_SIZE;
}

/* Stray bytes left in the ring buffer with no event of their own (noise fragment, or the
 * tail of a frame whose events were lost). This is the field-reported stuck state. */
static void stray_bytes(uint32_t at_ms, size_t len) {
    static const uint8_t junk[] = {0xde, 0xad, 0xbe, 0xef, 0x13, 0x37, 0x42, 0x99, 0x01, 0x02};
    step_t *s = add_step(at_ms);
    add_bytes(s, junk, len);
}

/* ---------------------------------------------------------------- harness */

static int s_cb_door_events;

static void record_cb(const gdo_status_t *status, gdo_cb_event_t event, void *arg) {
    (void)status; (void)arg;
    if (event == GDO_CB_EVENT_DOOR_POSITION) {
        s_cb_door_events++;
    }
}

static void setup(bool synced) {
    fake_reset();
    fake_on_idle = feed_next_step;
    fake_on_queue_send = on_queue_send;
    if (gdo_event_queue) {
        vQueueDelete(gdo_event_queue);
    }
    if (gdo_tx_queue) {
        gdo_tx_message_t m;
        while (xQueueReceive(gdo_tx_queue, &m, 0) == pdTRUE) {
            free(m.packet);
        }
        vQueueDelete(gdo_tx_queue);
    }
    gdo_event_queue = xQueueCreate(64, sizeof(gdo_event_t));
    gdo_tx_queue = xQueueCreate(16, sizeof(gdo_tx_message_t));
    g_event_callback = record_cb;
    g_status.protocol = GDO_PROTOCOL_SEC_PLUS_V2;
    g_status.synced = synced;
    g_status.door = GDO_DOOR_STATE_UNKNOWN;

    s_step_count = s_next_step = 0;
    s_get_status_queued = 0;
    s_cb_door_events = 0;
    // Start every test an hour after the last so no rate limiter carries over.
    s_base_ms += 3600 * 1000;
    fake_set_time_ms(s_base_ms);
}

static void run(void) {
    fake_run_until_idle(gdo_main_task, NULL);
}

/* RX flushes other than the one transmit_packet() does after every frame it sends. */
static int rx_resyncs(void) {
    return fake_uart_flush_count - fake_uart_frames_written;
}

static uint32_t tx_queue_depth(void) {
    return fake_queue_depth(gdo_tx_queue);
}

/* ---------------------------------------------------------------- tests */

static void test_aligned_frames_decode_without_resync(void) {
    setup(true);
    opener_sends(0, GDO_DOOR_STATE_OPENING);
    opener_sends(74, GDO_DOOR_STATE_OPENING);
    opener_sends(5000, GDO_DOOR_STATE_OPEN);
    run();

    CHECK_EQ(g_status.door, GDO_DOOR_STATE_OPEN);
    CHECK_EQ(rx_resyncs(), 0);
    CHECK_EQ(s_get_status_queued, 0);
}

static void test_stray_bytes_realign_and_request_status(void) {
    setup(true);
    // 7 stray bytes: every following 19-byte read straddles two frames. On master this
    // never recovers until the device transmits.
    stray_bytes(0, 7);
    opener_sends(1000, GDO_DOOR_STATE_CLOSING);
    opener_sends(1074, GDO_DOOR_STATE_CLOSING);  // opener's retransmit
    opener_sends(15000, GDO_DOOR_STATE_CLOSED);
    run();

    CHECK_EQ(rx_resyncs(), 1);
    CHECK_EQ(s_get_status_queued, 1);
    // rx_pending was cleared by the resync, so the GET_STATUS was not held back as a collision.
    CHECK_EQ(tx_queue_depth(), 0);
    CHECK_EQ(g_status.door, GDO_DOOR_STATE_CLOSED);
    CHECK_EQ(fake_uart_rx_available(), 0);
}

static void test_retransmit_after_resync_is_decoded(void) {
    setup(true);
    stray_bytes(0, 7);
    opener_sends(1000, GDO_DOOR_STATE_CLOSING); // lost to the misalignment
    opener_sends(1074, GDO_DOOR_STATE_CLOSING); // the retransmit carries it
    run();

    CHECK_EQ(g_status.door, GDO_DOOR_STATE_CLOSING);
}

static void test_status_request_is_rate_limited(void) {
    setup(true);
    stray_bytes(0, 7);
    opener_sends(100, GDO_DOOR_STATE_OPENING);
    stray_bytes(1000, 5);
    opener_sends(1100, GDO_DOOR_STATE_OPENING); // within 3s of the first request
    stray_bytes(2900, 3);
    opener_sends(2950, GDO_DOOR_STATE_OPENING); // still within 3s
    run();

    CHECK_EQ(s_get_status_queued, 1);
    CHECK_EQ(rx_resyncs(), 3); // every error still realigns

    // Past the interval another request is allowed.
    stray_bytes(3200, 7);
    opener_sends(3300, GDO_DOOR_STATE_OPEN);
    run();
    CHECK_EQ(s_get_status_queued, 2);
}

static void test_unsynced_resync_flushes_without_status(void) {
    setup(false);
    stray_bytes(0, 7);
    opener_sends(1000, GDO_DOOR_STATE_CLOSING);
    opener_sends(1074, GDO_DOOR_STATE_CLOSING);
    run();

    CHECK_EQ(rx_resyncs(), 1);
    CHECK_EQ(s_get_status_queued, 0); // the sync task owns status queries until synced
    CHECK_EQ(g_status.door, GDO_DOOR_STATE_CLOSING);
}

static void become_synced(void) {
    g_status.synced = true;
}

static void test_unsynced_resync_does_not_request_status_once_synced(void) {
    setup(false);
    stray_bytes(0, 7);
    opener_sends(1000, GDO_DOOR_STATE_CLOSING);
    // Sync completes later; the error seen before it must not trigger a late GET_STATUS.
    add_step(4000)->before = become_synced;
    opener_sends(5000, GDO_DOOR_STATE_CLOSED);
    run();

    CHECK_EQ(s_get_status_queued, 0);
    CHECK_EQ(g_status.door, GDO_DOOR_STATE_CLOSED);
}

static void test_short_read_realigns(void) {
    setup(true);
    // Two breaks are counted but only one whole frame plus a fragment is buffered, so the
    // second read comes up short and would leave the stream mid-frame.
    uint8_t frame[FRAME_SIZE], next[FRAME_SIZE];
    status_frame(frame, GDO_DOOR_STATE_OPENING);
    status_frame(next, GDO_DOOR_STATE_OPENING);
    step_t *s = add_step(0);
    add_bytes(s, frame, FRAME_SIZE);
    add_bytes(s, next, 7);
    s->breaks = 2;
    s->data_size = FRAME_SIZE;
    opener_sends(3000, GDO_DOOR_STATE_OPEN);
    run();

    CHECK_EQ(rx_resyncs(), 1);
    CHECK_EQ(s_get_status_queued, 1);
    CHECK_EQ(tx_queue_depth(), 0);
    CHECK_EQ(g_status.door, GDO_DOOR_STATE_OPEN);
}

static void test_empty_read_does_not_resync(void) {
    setup(true);
    // Noise breaks over-count rx_pending; the buffer holds exactly one aligned frame.
    uint8_t frame[FRAME_SIZE];
    status_frame(frame, GDO_DOOR_STATE_CLOSED);
    step_t *s = add_step(0);
    add_bytes(s, frame, FRAME_SIZE);
    s->breaks = 3;
    s->data_size = FRAME_SIZE;
    run();

    CHECK_EQ(g_status.door, GDO_DOOR_STATE_CLOSED);
    CHECK_EQ(rx_resyncs(), 0);
    CHECK_EQ(s_get_status_queued, 0);

    // The over-count drained to zero, so a command is transmitted, not held as a collision.
    queue_command(GDO_CMD_LIGHT, 1, 0, 0);
    run();
    CHECK_EQ(tx_queue_depth(), 0);
}

static void test_short_packet_event_is_ignored(void) {
    setup(true);
    // A UART_DATA event smaller than a frame is a fragment; it is consumed and dropped,
    // and the next good frame decodes.
    step_t *s = add_step(0);
    static const uint8_t frag[] = {0x00, 0x00, 0x00};
    add_bytes(s, frag, sizeof(frag));
    s->breaks = 1;
    s->data_size = sizeof(frag);
    opener_sends(500, GDO_DOOR_STATE_STOPPED);
    run();

    CHECK_EQ(g_status.door, GDO_DOOR_STATE_STOPPED);
    CHECK_EQ(s_get_status_queued, 0);
}

static void test_oversized_packet_drops_leading_bytes(void) {
    setup(true);
    // A break read as a leading 0x00 makes a 20-byte event; the extra byte is discarded.
    uint8_t frame[FRAME_SIZE];
    status_frame(frame, GDO_DOOR_STATE_OPEN);
    step_t *s = add_step(0);
    static const uint8_t zero = 0x00;
    add_bytes(s, &zero, 1);
    add_bytes(s, frame, FRAME_SIZE);
    s->breaks = 1;
    s->data_size = FRAME_SIZE + 1;
    run();

    CHECK_EQ(g_status.door, GDO_DOOR_STATE_OPEN);
    CHECK_EQ(rx_resyncs(), 0);
    CHECK_EQ(s_get_status_queued, 0);
}

/* ---------------------------------------------------------------- Sec+ 1.0 TX */

/* A synced V1 smart-panel bus with a press and its release queued; scheduled TX events fire. */
static void setup_v1_press_release(void) {
    setup(true);
    fake_on_idle = fake_fire_next_timer;
    g_status.protocol = GDO_PROTOCOL_SEC_PLUS_V1_WITH_SMART_PANEL;
    g_v1_release_cmd = 0;
    CHECK_EQ(queue_v1_command(V1_CMD_TOGGLE_DOOR_PRESS), ESP_OK);
    CHECK_EQ(queue_v1_command(V1_CMD_TOGGLE_DOOR_RELEASE), ESP_OK);
}

static void check_sent(const uint8_t *bytes, int len) {
    CHECK_EQ(fake_uart_tx_len, len);
    for (int i = 0; i < len && i < fake_uart_tx_len; i++) {
        CHECK_EQ(fake_uart_tx_log[i], bytes[i]);
    }
    CHECK_EQ(tx_queue_depth(), 0);
}

/* An RX overflow resets the event queue; the waiting press and release must still go out. */
static void test_v1_commands_survive_event_queue_reset(void) {
    setup_v1_press_release();
    reset_event_queue();
    run();
    check_sent((const uint8_t[]){V1_CMD_TOGGLE_DOOR_PRESS, V1_CMD_TOGGLE_DOOR_RELEASE}, 2);
}

/* A lost TX_PENDING event must not strand the release behind it. */
static void test_v1_lost_tx_event_does_not_strand_release(void) {
    setup_v1_press_release();
    gdo_event_t lost;
    CHECK(xQueueReceive(gdo_event_queue, &lost, 0) == pdTRUE);
    run();
    check_sent((const uint8_t[]){V1_CMD_TOGGLE_DOOR_PRESS, V1_CMD_TOGGLE_DOOR_RELEASE}, 2);
}

/* Past the 3 s limit a press is dropped, but its release is still sent. */
static void test_v1_stale_release_is_still_sent(void) {
    setup_v1_press_release();
    fake_set_time_ms(s_base_ms + 5000);
    run();
    check_sent((const uint8_t[]){V1_CMD_TOGGLE_DOOR_RELEASE}, 1);
}

/* Panel traffic just before a press: the press waits for the gap after it, then goes out. */
static void test_v1_tx_waits_for_rx_quiet(void) {
    setup_v1_press_release();
    xQueueReset(gdo_event_queue);
    fake_uart_rx((const uint8_t[]){V1_CMD_QUERY_DOOR_STATUS, 0x05}, 2);
    post_uart_event(UART_DATA, 2);
    queue_event((gdo_event_t){GDO_EVENT_TX_PENDING});
    uint32_t rx_ms = esp_timer_get_time() / 1000;

    fake_on_idle = NULL; // no timers fire: the press must not go out yet
    run();
    CHECK_EQ(fake_uart_tx_len, 0);

    fake_on_idle = fake_fire_next_timer;
    run();
    CHECK(esp_timer_get_time() / 1000 - rx_ms >= V1_RX_QUIET_MS);
    check_sent((const uint8_t[]){V1_CMD_TOGGLE_DOOR_PRESS, V1_CMD_TOGGLE_DOOR_RELEASE}, 2);
}

/* A parity error right after a release resends it, at most twice; a late one does not. */
static void test_v1_release_resent_after_parity_error(void) {
    setup_v1_press_release();
    run();
    check_sent((const uint8_t[]){V1_CMD_TOGGLE_DOOR_PRESS, V1_CMD_TOGGLE_DOOR_RELEASE}, 2);

    for (int i = 0; i < 3; i++) {
        post_uart_event(UART_PARITY_ERR, 0);
        run();
    }
    check_sent((const uint8_t[]){V1_CMD_TOGGLE_DOOR_PRESS, V1_CMD_TOGGLE_DOOR_RELEASE,
                                 V1_CMD_TOGGLE_DOOR_RELEASE, V1_CMD_TOGGLE_DOOR_RELEASE}, 4);

    // Next press resets the count; a parity error long after its release changes nothing.
    CHECK_EQ(queue_v1_command(V1_CMD_TOGGLE_DOOR_PRESS), ESP_OK);
    CHECK_EQ(queue_v1_command(V1_CMD_TOGGLE_DOOR_RELEASE), ESP_OK);
    run();
    fake_set_time_ms(esp_timer_get_time() / 1000 + 500);
    post_uart_event(UART_PARITY_ERR, 0);
    run();
    CHECK_EQ(fake_uart_tx_len, 6);
}

/* ---------------------------------------------------------------- Sec+ 1.0 door press verify */

static uint8_t s_v1_door_reply;   // the opener's reply to the panel's door query; 0 = none arrives
static int s_v1_door_replies;
static uint8_t s_v1_door_reply_then; // a second reply half a second after the first; 0 = none

/* Fires timers; a second after each press/release pair is on the wire, the panel's next door
 * query and the opener's reply arrive. */
static bool idle_v1_door_status_after_press(void) {
    if (s_v1_door_reply && s_v1_door_replies < fake_uart_tx_len / 2) {
        s_v1_door_replies++;
        fake_set_time_ms(esp_timer_get_time() / 1000 + 1000);
        fake_uart_rx((const uint8_t[]){V1_CMD_QUERY_DOOR_STATUS, s_v1_door_reply}, 2);
        post_uart_event(UART_DATA, 2);
        return true;
    }
    if (s_v1_door_reply_then && s_v1_door_replies) {
        fake_set_time_ms(esp_timer_get_time() / 1000 + 500);
        fake_uart_rx((const uint8_t[]){V1_CMD_QUERY_DOOR_STATUS, s_v1_door_reply_then}, 2);
        post_uart_event(UART_DATA, 2);
        s_v1_door_reply_then = 0;
        return true;
    }
    return fake_fire_next_timer();
}

/* A synced V1 smart-panel bus with the door at rest and the opener answering door queries. */
static void setup_v1_door(gdo_door_state_t door, uint8_t door_reply) {
    setup(true);
    fake_on_idle = idle_v1_door_status_after_press;
    g_status.protocol = GDO_PROTOCOL_SEC_PLUS_V1_WITH_SMART_PANEL;
    g_status.toggle_only = false;
    g_status.door = door;
    g_v1_release_cmd = 0;
    s_v1_door_reply = door_reply;
    s_v1_door_replies = 0;
    s_v1_door_reply_then = 0;
}

#define V1_PRESS V1_CMD_TOGGLE_DOOR_PRESS, V1_CMD_TOGGLE_DOOR_RELEASE

/* The opener ignored the press (door still reports closed): press again, twice at most. */
static void test_v1_ignored_door_press_is_pressed_again(void) {
    setup_v1_door(GDO_DOOR_STATE_CLOSED, 0x05);
    uint32_t start_ms = esp_timer_get_time() / 1000;
    CHECK_EQ(gdo_door_open(), ESP_OK);
    run();
    check_sent((const uint8_t[]){V1_PRESS, V1_PRESS, V1_PRESS}, 6);
    CHECK_EQ(g_status.door, GDO_DOOR_STATE_CLOSED);
    // Each press gets a few seconds to show in the door status before the next one.
    CHECK(esp_timer_get_time() / 1000 - start_ms >= 6000);
}

/* The door reports opening after the press: no second press, which would stop it. */
static void test_v1_door_press_not_repeated_once_door_moves(void) {
    setup_v1_door(GDO_DOOR_STATE_CLOSED, 0x01);
    CHECK_EQ(gdo_door_open(), ESP_OK);
    run();
    check_sent((const uint8_t[]){V1_PRESS}, 2);
    CHECK_EQ(g_status.door, GDO_DOOR_STATE_OPENING);
}

/* The door started closing and came straight back open (the beam reversed it) before the
 * check: the press worked, so it is not pressed again into the obstruction. */
static void test_v1_door_press_not_repeated_after_reversal(void) {
    setup_v1_door(GDO_DOOR_STATE_OPEN, 0x04);
    s_v1_door_reply_then = 0x02;
    CHECK_EQ(gdo_door_close(), ESP_OK);
    run();
    check_sent((const uint8_t[]){V1_PRESS}, 2);
    CHECK_EQ(g_status.door, GDO_DOOR_STATE_OPEN);
}

/* No door status since the press: the door may be moving unseen, so never press blind. */
static void test_v1_door_press_not_repeated_without_fresh_status(void) {
    setup_v1_door(GDO_DOOR_STATE_OPEN, 0);
    CHECK_EQ(gdo_door_close(), ESP_OK);
    run();
    check_sent((const uint8_t[]){V1_PRESS}, 2);
}

/* A press on a moving door is a stop or a reversal; only presses from open or closed are verified. */
static void test_v1_press_on_moving_door_not_repeated(void) {
    setup_v1_door(GDO_DOOR_STATE_OPENING, 0x01);
    CHECK_EQ(gdo_door_stop(), ESP_OK);
    run();
    check_sent((const uint8_t[]){V1_PRESS}, 2);
}

/* Open, then close while the door still reports closed: the close wins, so no retry opens it. */
static void test_v1_new_door_command_cancels_retry(void) {
    setup_v1_door(GDO_DOOR_STATE_CLOSED, 0x05);
    CHECK_EQ(gdo_door_open(), ESP_OK);
    CHECK_EQ(gdo_door_close(), ESP_OK);
    run();
    check_sent((const uint8_t[]){V1_PRESS}, 2);
}

/* The raw V1 trace dumps 3 back-to-back windows after boot, then goes idle until an event. */
static void test_v1_trace_windows(void) {
    g_v1_trace_countdown = V1_TRACE_LEN;
    g_v1_trace_dumps = 0;
    for (int i = 0; i < 4 * V1_TRACE_LEN; i++) {
        v1_trace_byte(0x38 + (i & 1), 1000 + i * 10);
    }
    CHECK_EQ(g_v1_trace_dumps, 3);
    CHECK_EQ(g_v1_trace_countdown, -1);
    v1_trace_request();
    for (int i = 0; i < V1_TRACE_LEN / 2; i++) {
        v1_trace_byte(0x30, 5000);
    }
    CHECK_EQ(g_v1_trace_dumps, 4);
}

/* Sec+ 1.0 RX, fed in the given chunks, one UART_DATA event each. */
static void v1_rx(const uint8_t *bytes, const size_t *chunks, int n) {
    for (int i = 0; i < n; i++) {
        fake_uart_rx(bytes, chunks[i]);
        post_uart_event(UART_DATA, chunks[i]);
        bytes += chunks[i];
    }
    run();
}

static void setup_v1_rx(void) {
    setup(true);
    g_status.protocol = GDO_PROTOCOL_SEC_PLUS_V1_WITH_SMART_PANEL;
    g_v1_rx_query = 0;
    g_v1_rx_queries = 0;
    g_status.door = GDO_DOOR_STATE_UNKNOWN;
    g_status.light = GDO_LIGHT_STATE_MAX;
    g_status.button = GDO_BUTTON_STATE_MAX;
}

/* A wall press (lone 0x30) between polls must not shift the replies after it, however the
 * bytes are split into events. This is the 07:06 log: 30 | 39 01 | 31 read as [30 39][01 31]. */
static void test_v1_wall_press_keeps_replies_aligned(void) {
    static const uint8_t wire[] = {0x38, 0x05, 0x30, 0x39, 0x00, 0x31, 0x3a, 0x04, 0x38, 0x01};
    static const size_t splits[][4] = {{10}, {1, 2, 3, 4}, {3, 3, 3, 1}, {2, 2, 2, 4}};
    for (size_t k = 0; k < sizeof(splits) / sizeof(splits[0]); k++) {
        setup_v1_rx();
        int n = 0;
        while (n < 4 && splits[k][n]) n++;
        v1_rx(wire, splits[k], n);
        CHECK_EQ(g_status.door, GDO_DOOR_STATE_OPENING); // last reply: 0x38 -> 0x01
        CHECK_EQ(g_status.light, GDO_LIGHT_STATE_ON);    // 0x3a -> 0x04
        CHECK_EQ(g_status.obstruction, GDO_OBSTRUCTION_STATE_CLEAR);
        CHECK_EQ(g_status.button, GDO_BUTTON_STATE_RELEASED);
        CHECK_EQ(g_v1_rx_query, 0);
        CHECK_EQ(g_v1_rx_queries, 4); // sync's "panel present" signal
    }
}

/* Stray bytes are skipped, and a parity error drops a query whose reply was lost. */
static void test_v1_stray_bytes_and_lost_reply(void) {
    setup_v1_rx();
    v1_rx((const uint8_t[]){0x01, 0x5c, 0x38, 0x05}, (const size_t[]){4}, 1);
    CHECK_EQ(g_status.door, GDO_DOOR_STATE_CLOSED);

    v1_rx((const uint8_t[]){0x38}, (const size_t[]){1}, 1);
    post_uart_event(UART_PARITY_ERR, 0);
    run();
    v1_rx((const uint8_t[]){0x3a, 0x00}, (const size_t[]){2}, 1); // not a reply to the lost 0x38
    CHECK_EQ(g_status.door, GDO_DOOR_STATE_CLOSED);
    CHECK_EQ(g_status.light, GDO_LIGHT_STATE_OFF);
}

/* ---------------------------------------------------------------- main */

typedef struct {
    const char *name;
    void (*fn)(void);
} test_case_t;

#define TEST(fn) { #fn, fn }

int main(void) {
    fake_log_enabled = getenv("GDO_TEST_LOG") != NULL;

    static const test_case_t tests[] = {
        TEST(test_aligned_frames_decode_without_resync),
        TEST(test_stray_bytes_realign_and_request_status),
        TEST(test_retransmit_after_resync_is_decoded),
        TEST(test_status_request_is_rate_limited),
        TEST(test_unsynced_resync_flushes_without_status),
        TEST(test_unsynced_resync_does_not_request_status_once_synced),
        TEST(test_short_read_realigns),
        TEST(test_empty_read_does_not_resync),
        TEST(test_short_packet_event_is_ignored),
        TEST(test_oversized_packet_drops_leading_bytes),
        TEST(test_v1_commands_survive_event_queue_reset),
        TEST(test_v1_lost_tx_event_does_not_strand_release),
        TEST(test_v1_stale_release_is_still_sent),
        TEST(test_v1_tx_waits_for_rx_quiet),
        TEST(test_v1_release_resent_after_parity_error),
        TEST(test_v1_ignored_door_press_is_pressed_again),
        TEST(test_v1_door_press_not_repeated_once_door_moves),
        TEST(test_v1_door_press_not_repeated_after_reversal),
        TEST(test_v1_door_press_not_repeated_without_fresh_status),
        TEST(test_v1_press_on_moving_door_not_repeated),
        TEST(test_v1_new_door_command_cancels_retry),
        TEST(test_v1_trace_windows),
        TEST(test_v1_wall_press_keeps_replies_aligned),
        TEST(test_v1_stray_bytes_and_lost_reply),
    };

    int failed_tests = 0;
    for (size_t i = 0; i < sizeof(tests) / sizeof(tests[0]); i++) {
        int before = g_failures;
        tests[i].fn();
        bool ok = g_failures == before;
        failed_tests += !ok;
        printf("%s %s\n", ok ? "PASS" : "FAIL", tests[i].name);
    }

    printf("\n%zu tests, %d failed (%d checks)\n", sizeof(tests) / sizeof(tests[0]), failed_tests, g_checks);
    return failed_tests ? 1 : 0;
}
