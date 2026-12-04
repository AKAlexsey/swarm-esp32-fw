#include "sw_session.h"

#include <string.h>

static void send_line(sw_session_t *s, int n)
{
    if (n > 0) {
        s->hal->tx(s->hctx, (const uint8_t *)s->out, (size_t)n);
    }
}

/* Leave OTA mode: reply has already been queued; wait for it, then go back to 115200 and normal parsing. */
static void mesh_pause(sw_session_t *s, bool paused)
{
    if (s->mesh != NULL && s->mesh->pause != NULL) {
        s->mesh->pause(s->mctx, paused);
    }
}

static void ota_leave_link(sw_session_t *s)
{
    s->ota_active = false;
    mesh_pause(s, false);
    s->hal->tx_drain(s->hctx);
    if (s->cur_baud != SW_BAUD_DEFAULT) {
        s->hal->set_baud(s->hctx, SW_BAUD_DEFAULT);
        s->cur_baud = SW_BAUD_DEFAULT;
    }
    sw_lp_set_normal(&s->lp);
}

/* Any failing OTA path: esp_ota_abort, error reply at the current baud, drain, back to 115200. */
static void ota_fail(sw_session_t *s, const char *reason, int64_t rid)
{
    if (s->ota_active) {
        s->hal->ota_abort(s->hctx);
    }
    send_line(s, sw_fmt_ota_error(s->out, sizeof s->out, reason, rid));
    ota_leave_link(s);
}

/* Contract 5.5: after 10 s of silence the ESP32 aborts by itself, DROPS BACK TO 115200 and only then sends
 * ota_error timeout (the Pi may already have given up on the transfer baud). Unlike ota_fail(), which answers at
 * the current baud first. */
static void ota_timeout(sw_session_t *s)
{
    s->hal->ota_abort(s->hctx);
    s->ota_active = false;
    mesh_pause(s, false);
    s->hal->tx_drain(s->hctx);
    if (s->cur_baud != SW_BAUD_DEFAULT) {
        s->hal->set_baud(s->hctx, SW_BAUD_DEFAULT);
        s->cur_baud = SW_BAUD_DEFAULT;
    }
    sw_lp_set_normal(&s->lp);
    send_line(s, sw_fmt_ota_error(s->out, sizeof s->out, "timeout", -1));
    s->hal->tx_drain(s->hctx);
}

static void send_error(sw_session_t *s, const sw_perr_t *e)
{
    send_line(s, sw_fmt_error(s->out, sizeof s->out, sw_perr_reason(e->kind), e->has_cmd ? e->cmd : NULL,
                              e->field, e->rid));
}

static void handle_begin(sw_session_t *s, const sw_cmd_t *c)
{
    const sw_hal_t *h = s->hal;

    if (s->ota_active) {
        send_line(s, sw_fmt_ota_error(s->out, sizeof s->out, "busy", c->rid));
        return;
    }
    if (h->ota_pending(s->hctx)) {      /* esp_ota_begin would fail with ESP_ERR_OTA_ROLLBACK_INVALID_STATE */
        send_line(s, sw_fmt_ota_error(s->out, sizeof s->out, "begin", c->rid));
        return;
    }
    uint32_t part = h->ota_part_size(s->hctx);
    sw_otl_params_t p;
    if (part == 0) {
        send_line(s, sw_fmt_ota_error(s->out, sizeof s->out, "begin", c->rid));
        return;
    }
    switch (sw_otl_check_begin(c->size, part, c->baud, c->chunk, &p)) {
    case SW_OTL_BEGIN_SIZE:
        send_line(s, sw_fmt_ota_error(s->out, sizeof s->out, "size", c->rid));
        return;
    case SW_OTL_BEGIN_BAUD:
        send_line(s, sw_fmt_ota_error(s->out, sizeof s->out, "baud", c->rid));
        return;
    default:
        break;
    }
    if (!h->ota_begin(s->hctx, p.size)) {
        send_line(s, sw_fmt_ota_error(s->out, sizeof s->out, "begin", c->rid));
        return;
    }
    h->sha_start(s->hctx);
    strcpy(s->sha_expect, c->sha256);
    sw_otl_start(&s->xfer, p.size, p.chunk);
    s->ota_active = true;
    mesh_pause(s, true);                /* before ota_ready: nothing from the mesh may follow it, at any baud */

    /* reply at the current baud, wait for it to leave the FIFO, then switch */
    send_line(s, sw_fmt_ota_ready(s->out, sizeof s->out, p.baud, p.chunk, c->rid));
    h->tx_drain(s->hctx);
    if (p.baud != s->cur_baud) {
        h->set_baud(s->hctx, p.baud);
        s->cur_baud = p.baud;
        h->rx_flush(s->hctx);           /* drop glitches produced by the switch; the Pi waits 100 ms */
    }
    sw_lp_set_ota(&s->lp, p.chunk);
    s->last_rx_ms = h->now_ms(s->hctx);
}

static void handle_end(sw_session_t *s, const sw_cmd_t *c)
{
    const sw_hal_t *h = s->hal;
    char got[65];

    if (!s->ota_active) {
        send_line(s, sw_fmt_ota_error(s->out, sizeof s->out, "begin", c->rid));
        return;
    }
    if (s->xfer.received != s->xfer.size) {
        ota_fail(s, "size", c->rid);
        return;
    }
    h->sha_finish_hex(s->hctx, got);
    if (strcmp(got, s->sha_expect) != 0) {
        ota_fail(s, "sha256", c->rid);
        return;
    }
    if (!h->ota_commit(s->hctx, got)) {
        /* the backend already rolled back whatever it had touched; its slot state is closed */
        send_line(s, sw_fmt_ota_error(s->out, sizeof s->out, "write", c->rid));
        ota_leave_link(s);
        return;
    }
    s->ota_active = false;
    send_line(s, sw_fmt_ota_ok(s->out, sizeof s->out, c->rid));
    h->tx_drain(s->hctx);
    h->reboot(s->hctx);
}

/* The identity block for hello/info: from the HAL, plus `caps`. "mesh" is only claimed when a mesh link is installed and says it is up
 * (contract 3, 11: the Pi treats a firmware without "mesh" as degraded, so a dead radio must not advertise it). */
static bool mesh_is_up(const sw_session_t *s)
{
    return s->mesh != NULL && s->mesh->cmd != NULL && (s->mesh->up == NULL || s->mesh->up(s->mctx));
}

static void get_ident(sw_session_t *s, sw_ident_t *id)
{
    s->hal->get_ident(s->hctx, id);
    id->mesh = mesh_is_up(s);
}

/* Contract 8.2a: during an OTA every mesh command gets `busy`. Without a mesh (no radio, queue full) it does too. */
static void handle_mesh(sw_session_t *s, const sw_cmd_t *c)
{
    if (s->ota_active || !mesh_is_up(s) || !s->mesh->cmd(s->mctx, c)) {
        send_line(s, sw_fmt_error(s->out, sizeof s->out, "busy", sw_cmd_name(c->kind), NULL, c->rid));
    }
}

static void handle_cmd(sw_session_t *s, const sw_cmd_t *c)
{
    const sw_hal_t *h = s->hal;
    sw_ident_t id;

    switch (c->kind) {
    case SW_CMD_INFO:
        get_ident(s, &id);
        send_line(s, sw_fmt_info(s->out, sizeof s->out, &id, h->now_ms(s->hctx), c->rid));
        break;
    case SW_CMD_PING:
        send_line(s, sw_fmt_pong(s->out, sizeof s->out, h->now_ms(s->hctx), c->rid));
        break;
    case SW_CMD_SET_ID:
        if (h->set_id(s->hctx, c->id)) {
            send_line(s, sw_fmt_id(s->out, sizeof s->out, c->id, c->rid));
        } else {
            send_line(s, sw_fmt_error(s->out, sizeof s->out, "storage", "set_id", NULL, c->rid));
        }
        break;
    case SW_CMD_REBOOT:
        if (s->ota_active) {            /* a reboot during an OTA aborts it first */
            h->ota_abort(s->hctx);
            s->ota_active = false;
        }
        send_line(s, sw_fmt_rebooting(s->out, sizeof s->out, c->rid));
        h->tx_drain(s->hctx);
        h->reboot(s->hctx);
        break;
    case SW_CMD_OTA_BEGIN:
        handle_begin(s, c);
        break;
    case SW_CMD_OTA_END:
        handle_end(s, c);
        break;
    case SW_CMD_OTA_ABORT:
        if (s->ota_active) {
            h->ota_abort(s->hctx);
        }
        send_line(s, sw_fmt_ota_aborted(s->out, sizeof s->out, c->rid));
        ota_leave_link(s);
        break;
    case SW_CMD_MESH_CONFIG:
    case SW_CMD_SEND:
    case SW_CMD_SET_STATE:
    case SW_CMD_PEERS:
    case SW_CMD_STATUS:
        handle_mesh(s, c);
        break;
    case SW_CMD_OTA_CONFIRM:
        if (h->ota_pending(s->hctx) && !h->confirm(s->hctx)) {
            send_line(s, sw_fmt_ota_error(s->out, sizeof s->out, "write", c->rid));
        } else {
            send_line(s, sw_fmt_ota_confirmed(s->out, sizeof s->out, c->rid));
        }
        break;
    }
}

static void on_line(void *ctx, const char *line, size_t len)
{
    sw_session_t *s = ctx;
    sw_cmd_t cmd;
    sw_perr_t err;

    size_t i = 0;
    while (i < len && (line[i] == ' ' || line[i] == '\t')) {
        i++;
    }
    if (i == len) {
        return;                         /* blank line */
    }
    if (sw_cmd_parse(&s->doc, line, len, &cmd, &err) != SW_PERR_NONE) {
        send_error(s, &err);
        return;
    }
    handle_cmd(s, &cmd);
}

static void on_bad_line(void *ctx)
{
    sw_session_t *s = ctx;
    send_line(s, sw_fmt_error(s->out, sizeof s->out, "bad_line", NULL, NULL, -1));
}

static void on_frame(void *ctx, uint32_t seq, const uint8_t *data, uint16_t len)
{
    sw_session_t *s = ctx;
    const sw_hal_t *h = s->hal;

    if (!s->ota_active) {
        return;
    }
    switch (sw_otl_decide(&s->xfer, seq, len)) {
    case SW_OTL_WRITE:
        if (!h->ota_write(s->hctx, data, len)) {
            send_line(s, sw_fmt_ota_nak(s->out, sizeof s->out, seq, "write", -1));
            return;
        }
        h->sha_update(s->hctx, data, len);
        sw_otl_advance(&s->xfer, len);
        send_line(s, sw_fmt_ota_ack(s->out, sizeof s->out, seq));
        break;
    case SW_OTL_REACK:
        send_line(s, sw_fmt_ota_ack(s->out, sizeof s->out, seq));
        break;
    case SW_OTL_NAK_SEQ:
        send_line(s, sw_fmt_ota_nak(s->out, sizeof s->out, seq, "seq", s->xfer.expected));
        break;
    case SW_OTL_FATAL_SIZE:
        ota_fail(s, "size", -1);
        break;
    }
}

static void on_frame_crc(void *ctx, uint32_t seq)
{
    sw_session_t *s = ctx;
    if (s->ota_active) {
        send_line(s, sw_fmt_ota_nak(s->out, sizeof s->out, seq, "crc", -1));
    }
}

static const sw_lp_cb_t k_cb = {
    .on_line = on_line,
    .on_bad_line = on_bad_line,
    .on_frame = on_frame,
    .on_frame_crc = on_frame_crc,
};

void sw_session_init(sw_session_t *s, const sw_hal_t *hal, void *hctx)
{
    memset(s, 0, sizeof *s);
    s->hal = hal;
    s->hctx = hctx;
    s->cur_baud = SW_BAUD_DEFAULT;
    sw_lp_init(&s->lp, &k_cb, s);
}

void sw_session_set_mesh(sw_session_t *s, const sw_mesh_link_t *mesh, void *mctx)
{
    s->mesh = mesh;
    s->mctx = mctx;
}

void sw_session_send_hello(sw_session_t *s)
{
    sw_ident_t id;
    get_ident(s, &id);
    send_line(s, sw_fmt_hello(s->out, sizeof s->out, &id));
}

void sw_session_feed(sw_session_t *s, const uint8_t *data, size_t n)
{
    if (n == 0) {
        return;
    }
    uint32_t now = s->hal->now_ms(s->hctx);
    s->last_rx_ms = now;
    sw_lp_feed(&s->lp, data, n, now);
}

void sw_session_tick(sw_session_t *s)
{
    if (s->ota_active && (uint32_t)(s->hal->now_ms(s->hctx) - s->last_rx_ms) > SW_OTA_SILENCE_MS) {
        ota_timeout(s);
    }
}

bool sw_session_ota_active(const sw_session_t *s)
{
    return s->ota_active;
}

uint32_t sw_session_baud(const sw_session_t *s)
{
    return s->cur_baud;
}
