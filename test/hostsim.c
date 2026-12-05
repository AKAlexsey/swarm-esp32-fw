/* Host simulator: the REAL sw_session/parser/OTA logic behind a pseudo-terminal, with a simulated pair of OTA
 * slots, NVS id, pending-verify and the 30 s rollback. It lets tools/smoke.py and tools/ota_send.py be exercised
 * on the laptop without any serial hardware. Not part of the firmware.
 *
 *   build/hostsim [--deadline-ms N] [--rom-banner] [--stray TEXT] [--ctl FIFO] [--no-peers] [--id NAME] [--release-slave]
 *                                       prints "PTY /dev/pts/N" on stdout, then serves until killed
 *   --rom-banner   print the ROM boot lines before `hello` on every reboot (not on the first boot: no client yet)
 *   --hello-delay-ms N  every boot (the first one too) sends `hello` N ms after it starts and ignores every byte written before that,
 *                  like the real board behind a USB-serial chip that resets it on open (hello about 560 ms after the reset)
 *   --stray TEXT   print TEXT + newline every 250 ms from 0.5 s after start (an injected log line: smoke.py must FAIL)
 *   --id NAME      start with this drone id in NVS (default: none, so the mesh is silent until set_id)
 *   --release-slave  do not keep a slave open (esp32ctl refuses a port that another process holds open); output is lost while
 *                  no client is connected
 *   --ctl FIFO     read test controls from this FIFO (one command per line, see ctl_line()); --no-peers: an empty air
 *   --no-mesh      the radio bring-up failed: hello/info say caps ["ota"], every mesh command answers `busy`, nothing is
 *                  ticked, sent or written by the mesh (the v1 firmware running on)
 *
 * UART v2: the session runs the REAL adapter (components/link/sw_mesh_uart.c) on a real engine (components/mesh), on a
 * simulated air with two simulated peers, SIM1 and SIM2 (real engines too). Everything runs in this one thread; the lines the
 * adapter queues are written to the pty at the pace of the UART (10 bits per byte at the current baud rate) by the same
 * loop that would be the link task. The mesh is paused during an OTA exactly as on the ESP32.
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include "sha256.h"
#include "sw_mesh.h"
#include "sw_mesh_uart.h"
#include "sw_session.h"

#define SLOT_SIZE 0x1F0000u

typedef struct {
    int      master;
    uint64_t boot_ns;
    uint32_t deadline_ms;
    /* simulated flash */
    int      running, prev;             /* slot index */
    bool     pending;
    char     slot_sha[2][65];
    uint8_t  *slot_data[2];
    uint32_t slot_len[2];
    /* OTA in progress */
    bool     open;
    int      target;
    uint32_t written;
    t_sha256_t sha;
    /* persistent across simulated reboots */
    char     id[17];
    int      boots;
    bool     want_reboot;
    bool     rollback_reboot;
    int      next_slot;                  /* slot selected by set_boot_partition, -1 none */
    const char *reset;
    uint32_t baud;
    bool     rom_banner;
    const char *stray;
    uint32_t stray_next_ms;
    uint32_t hello_delay_ms;             /* --hello-delay-ms: the boot takes this long; input is lost until `hello` is sent */
    bool     hello_wait;
} sim_t;

static sim_t G;
static sw_session_t S;
static sw_mesh_t DUT;                 /* the device's mesh engine (UART v2) */

static uint64_t ns_now(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}
static uint32_t now_ms(void *c) { (void)c; return (uint32_t)((ns_now() - G.boot_ns) / 1000000ull); }

static void h_tx(void *c, const uint8_t *b, size_t n)
{
    (void)c;
    size_t off = 0;
    while (off < n) {
        ssize_t w = write(G.master, b + off, n - off);
        if (w < 0) { if (errno == EAGAIN || errno == EINTR) { usleep(1000); continue; } return; }
        off += (size_t)w;
    }
}
static void h_drain(void *c) { (void)c; }
static void h_baud(void *c, uint32_t b) { (void)c; G.baud = b; fprintf(stderr, "[sim] baud -> %u\n", b); }
static void h_flush(void *c)
{
    (void)c;
    uint8_t tmp[512];
    while (read(G.master, tmp, sizeof tmp) > 0) {}
}
static void h_ident(void *c, sw_ident_t *o)
{
    (void)c;
    memset(o, 0, sizeof *o);
    if (G.slot_sha[G.running][0]) snprintf(o->fw, sizeof o->fw, "sim-%.7s", G.slot_sha[G.running]);
    else snprintf(o->fw, sizeof o->fw, "sim-base");
    snprintf(o->sha256, sizeof o->sha256, "%s", G.slot_sha[G.running]);
    snprintf(o->id, sizeof o->id, "%s", G.id);
    snprintf(o->mac, sizeof o->mac, "02:00:00:00:00:01");
    snprintf(o->partition, sizeof o->partition, "ota_%d", G.running);
    o->ota_pending = G.pending;
    snprintf(o->reset, sizeof o->reset, "%s", G.reset);
}
static bool h_set_id(void *c, const char *id)
{
    (void)c;
    snprintf(G.id, sizeof G.id, "%s", id);
    sw_mesh_set_id(&DUT, id);
    return true;
}
static void h_reboot(void *c) { (void)c; G.want_reboot = true; }
static uint32_t h_part(void *c) { (void)c; return SLOT_SIZE; }
static bool h_pending(void *c) { (void)c; return G.pending; }
static bool h_begin(void *c, uint32_t size)
{
    (void)c; (void)size;
    G.target = 1 - G.running;
    G.open = true;
    G.written = 0;
    return true;
}
static bool h_write(void *c, const uint8_t *d, size_t n)
{
    (void)c;
    if (!G.open || G.written + n > SLOT_SIZE) return false;
    memcpy(G.slot_data[G.target] + G.written, d, n);
    G.written += (uint32_t)n;
    return true;
}
static void h_abort(void *c) { (void)c; G.open = false; }
static bool h_commit(void *c, const char *hex)
{
    (void)c;
    G.open = false;
    snprintf(G.slot_sha[G.target], 65, "%s", hex);
    G.slot_len[G.target] = G.written;
    G.next_slot = G.target;
    return true;
}
static bool h_confirm(void *c) { (void)c; G.pending = false; return true; }
static void h_sstart(void *c) { (void)c; t_sha256_init(&G.sha); }
static void h_supd(void *c, const uint8_t *d, size_t n) { (void)c; t_sha256_update(&G.sha, d, n); }
static void h_sfin(void *c, char o[65]) { (void)c; t_sha256_hex(&G.sha, o); }


/* ------------------------------------------------------------------ simulated air: the device (node 0) and two peers */

#define NODES 3
#define AIR_MAX 128
typedef struct {
    uint32_t at;
    int      from, to;                 /* node indexes; to < 0: a send status for `from` */
    bool     ok;
    uint16_t len;
    uint8_t  data[SW_AIR_FRAME_MAX];
    uint8_t  dst[SW_MAC_LEN];
} flight_t;

typedef struct {
    sw_mesh_t m;
    uint8_t   mac[SW_MAC_LEN];
    char      name[8];
    bool      silent;
    unsigned  lose_status;             /* the next N send statuses of this peer are lost (the driver never calls back) */
    uint32_t  next_state_ms;
    unsigned  n;
} peer_t;

static sw_mesh_uart_t  MU;
static peer_t          PEER[2];
static flight_t        AIR[AIR_MAX];
static int             nair;
static bool            peers_enabled = true, noack;
static bool            mesh_up = true;        /* false: --no-mesh */
static uint8_t         chan_dut = 1;               /* the device's radio channel; the simulated peers stay on channel 1 */
static int             power_dbm = 7;              /* read-back of the device's TX power */
static uint64_t        tx_busy_until_ns;
static uint64_t        proc_ns0;
static const uint8_t   DUT_MAC[SW_MAC_LEN] = {0x02, 0, 0, 0, 0, 0x01};

static uint32_t abs_ms(void) { return (uint32_t)((ns_now() - proc_ns0) / 1000000ull) + 5000u; }
static uint32_t node_now(void *c) { (void)c; return abs_ms(); }

static const uint8_t *node_mac(int i) { return i == 0 ? DUT_MAC : PEER[i - 1].mac; }
static bool node_silent(int i) { return i != 0 && PEER[i - 1].silent; }
static uint8_t node_chan(int i) { return i == 0 ? chan_dut : 1; }

static void air_put(uint32_t at, int from, int to, bool ok, const uint8_t *buf, size_t len, const uint8_t *dst)
{
    if (nair >= AIR_MAX) return;
    flight_t *f = &AIR[nair++];
    memset(f, 0, sizeof *f);
    f->at = at; f->from = from; f->to = to; f->ok = ok; f->len = (uint16_t)len;
    if (len) memcpy(f->data, buf, len);
    if (dst) memcpy(f->dst, dst, SW_MAC_LEN);
}

static bool node_send(int from, const uint8_t *dst, const uint8_t *buf, size_t len)
{
    uint32_t t = abs_ms();
    int heard = 0;
    for (int j = 0; j < NODES; j++) {
        if (j == from || (dst != NULL && memcmp(dst, node_mac(j), SW_MAC_LEN) != 0)) continue;
        if (node_silent(j) || node_silent(from) || node_chan(j) != node_chan(from) || (!peers_enabled && (j > 0 || from > 0))) continue;
        air_put(t + 3, from, j, true, buf, len, NULL);
        heard++;
    }
    bool ok = dst == NULL || (heard > 0 && !(from == 0 && noack));
    static const uint8_t bc[SW_MAC_LEN] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    if (from > 0 && PEER[from - 1].lose_status > 0) {
        PEER[from - 1].lose_status--;                           /* the frame went out, its status never comes back */
    } else {
        air_put(t + 5, from, -1, ok, NULL, 0, dst != NULL ? dst : bc);
    }
    return true;
}
static bool dut_send(void *c, const uint8_t *dst, const uint8_t *buf, size_t len) { (void)c; return node_send(0, dst, buf, len); }
static bool peer_send(void *c, const uint8_t *dst, const uint8_t *buf, size_t len)
{
    peer_t *p = c;
    return node_send(1 + (int)(p - PEER), dst, buf, len);
}
static void dut_mac(void *c, uint8_t out[SW_MAC_LEN]) { (void)c; memcpy(out, DUT_MAC, SW_MAC_LEN); }
static void peer_mac(void *c, uint8_t out[SW_MAC_LEN]) { memcpy(out, ((peer_t *)c)->mac, SW_MAC_LEN); }
static const sw_mesh_hal_t DUT_HAL = {dut_send, now_ms, dut_mac};
static const sw_mesh_hal_t PEER_HAL = {peer_send, node_now, peer_mac};

static void air_step(void)
{
    uint32_t t = abs_ms();
    for (;;) {
        int best = -1;
        for (int k = 0; k < nair; k++) {
            if ((int32_t)(t - AIR[k].at) >= 0 && (best < 0 || (int32_t)(AIR[best].at - AIR[k].at) > 0)) best = k;
        }
        if (best < 0) break;
        flight_t f = AIR[best];
        memmove(&AIR[best], &AIR[best + 1], (size_t)(nair - best - 1) * sizeof AIR[0]);
        nair--;
        if (f.to < 0) {                                          /* the status of a frame `from` sent */
            if (f.from == 0) sw_mesh_on_send_status(&DUT, f.dst, f.ok);
            else sw_mesh_on_send_status(&PEER[f.from - 1].m, f.dst, f.ok);
        } else if (node_silent(f.to) || node_chan(f.to) != node_chan(f.from)) {
            continue;
        } else if (f.to == 0) {
            int8_t rssi = (int8_t)(-50 - 5 * f.from);
            sw_mesh_uart_radio_rx(&MU, node_mac(f.from), rssi, f.data, f.len);
        } else {
            int8_t rssi = (int8_t)(-50 - 5 * (f.from > f.to ? f.from - f.to : f.to - f.from));
            sw_mesh_on_radio_rx(&PEER[f.to - 1].m, node_mac(f.from), rssi, f.data, f.len);
        }
    }
    for (int i = 0; i < 2; i++) {
        peer_t *p = &PEER[i];
        if (!peers_enabled || p->silent) continue;
        if ((int32_t)(t - p->next_state_ms) >= 0) {              /* each peer reports a state, 5 times a second */
            char blob[48];
            int n = snprintf(blob, sizeof blob, "{\"sim\":\"%s\",\"n\":%u}", p->name, p->n++);
            sw_mesh_set_state(&p->m, (const uint8_t *)blob, (size_t)n);
            p->next_state_ms = t + 200;
        }
        sw_mesh_tick(&p->m);
    }
}

static void peers_init(void)
{
    sw_mesh_cfg_t cfg;
    sw_mesh_cfg_default(&cfg);
    for (int i = 0; i < 2; i++) {
        peer_t *p = &PEER[i];
        memset(p, 0, sizeof *p);
        snprintf(p->name, sizeof p->name, "SIM%c", (char)('1' + i));
        uint8_t mac[SW_MAC_LEN] = {0x02, 0, 0, 0, 0, (uint8_t)(0x51 + i)};
        memcpy(p->mac, mac, SW_MAC_LEN);
        sw_mesh_init(&p->m, &cfg, &PEER_HAL, p, NULL, NULL);
        sw_mesh_set_id(&p->m, p->name);
    }
}

/* what the ESP32 driver does with a TX power request (ESP-IDF 5.5.3, measured on hardware in F3b, evidence 76): the request in dBm
 * (index) -> the read-back in quarter dBm, reported in whole dBm by `mesh_config` and `status` (/ 4). 2 and 3 read 0, 19 and 20 read 18. */
static int quantised_dbm(unsigned dbm)
{
    static const int qdbm[] = {2, 2, 2, 2, 14, 14, 22, 28, 28, 28, 38, 38, 46, 50, 54, 60, 60, 66, 72, 72, 72};   /* index = request dBm */
    if (dbm >= sizeof qdbm / sizeof qdbm[0]) dbm = (unsigned)(sizeof qdbm / sizeof qdbm[0]) - 1;
    return qdbm[dbm] / 4;
}
static bool u_configure(void *c, const sw_mesh_cfg_t *cfg) { (void)c; chan_dut = cfg->channel; power_dbm = quantised_dbm(cfg->tx_power_dbm); return true; }
static int u_power(void *c) { (void)c; return power_dbm; }
static const sw_mesh_uart_hal_t U_HAL = {NULL, NULL, u_configure, u_power, NULL};

static bool l_cmd(void *c, const sw_cmd_t *cmd) { (void)c; return mesh_up && sw_mesh_uart_submit(&MU, cmd); }
static void l_pause(void *c, bool p) { (void)c; sw_mesh_uart_pause(&MU, p); }
static bool l_up(void *c) { (void)c; return mesh_up; }
static const sw_mesh_link_t LINK = {l_cmd, l_pause, l_up};

static int from_hex(const char *h, uint8_t *out, size_t cap)
{
    size_t n = strlen(h) / 2;
    if (n > cap) return -1;
    for (size_t i = 0; i < n; i++) { unsigned v; if (sscanf(h + 2 * i, "%2x", &v) != 1) return -1; out[i] = (uint8_t)v; }
    return (int)n;
}

/* test controls, one per line on the --ctl FIFO:
 *   silent SIM1 1|0        the peer stops transmitting and hearing (and starts again)
 *   losestatus SIM1 N      the next N send statuses of the peer's frames are lost (a dead driver callback): the peer's engine must
 *                          give the marker up after SW_CFG_STATUS_LOST_MS and resume (F2b 1b)
 *   noack 1|0              the device's unicast frames get no MAC ACK
 *   id SIM2 NAME           the peer announces under another id (a duplicate id when NAME is an active peer's)
 *   msg SIM1 uni|bcast HEX the peer sends this raw payload (hex) as a message to the device (invalid JSON is allowed)
 *   state SIM1 HEX         the peer broadcasts this raw state blob once */
static void ctl_line(char *l)
{
    char a[16] = "", b[16] = "", c[600] = "", h[600] = "";
    int n = sscanf(l, "%15s %15s %599s %599s", a, b, c, h);
    peer_t *p = (n >= 2 && strncmp(b, "SIM", 3) == 0 && (b[3] == '1' || b[3] == '2')) ? &PEER[b[3] - '1'] : NULL;
    if (strcmp(a, "silent") == 0 && p && n >= 3) p->silent = c[0] == '1';
    else if (strcmp(a, "losestatus") == 0 && p && n >= 3) p->lose_status = (unsigned)atoi(c);
    else if (strcmp(a, "noack") == 0 && n >= 2) noack = b[0] == '1';
    else if (strcmp(a, "id") == 0 && p && n >= 3) sw_mesh_set_id(&p->m, c);
    else if ((strcmp(a, "msg") == 0 || strcmp(a, "state") == 0) && p) {
        bool msg = a[0] == 'm';
        const char *hex = msg ? h : c;
        uint8_t pl[SW_AIR_PAYLOAD_MAX];
        int len = from_hex(hex, pl, sizeof pl);
        if (len < 0 || (msg && n < 4)) { fprintf(stderr, "[sim] bad ctl line: %s\n", l); return; }
        uint8_t buf[SW_AIR_FRAME_MAX];
        sw_air_frame_t f;
        memset(&f, 0, sizeof f);
        strcpy(f.id, sw_mesh_get_id(&p->m));
        bool uni = msg && c[0] == 'u';
        f.seq = sw_mesh_next_seq(&p->m, uni);
        f.data = pl; f.len = (size_t)len;
        if (msg) { f.type = SW_AIR_MSG; f.flags = uni ? SW_AIR_F_UNICAST : 0; }
        else { f.type = SW_AIR_STATE; f.age_ms = 1; }
        int r = sw_air_encode(buf, sizeof buf, SW_CFG_SWARM_ID_DEF, &f);
        if (r > 0) {
            node_send(1 + (int)(p - PEER), uni ? DUT_MAC : NULL, buf, (size_t)r);
            if (uni) p->m.useq++; else p->m.bseq++;              /* keep the peer's own counters in step */
        }
    } else fprintf(stderr, "[sim] bad ctl line: %s\n", l);
}
static int ctl_fd = -1;
static bool release_slave;                  /* esp32ctl refuses a port another process holds open: hostsim must not hold the slave */
static void ctl_poll(void)
{
    static char acc[1024]; static size_t an;
    if (ctl_fd < 0) return;
    char tmp[256];
    ssize_t n = read(ctl_fd, tmp, sizeof tmp);
    for (ssize_t i = 0; i < n; i++) {
        if (tmp[i] == '\n') { acc[an] = 0; an = 0; ctl_line(acc); }
        else if (an + 1 < sizeof acc) acc[an++] = tmp[i];
    }
}

/* mesh lines go out at the UART's pace, only while no OTA runs (the adapter is paused then and offers nothing) */
static void mesh_out(void)
{
    char line[SW_MSG_MAX];
    for (int i = 0; i < 2 && !sw_session_ota_active(&S) && ns_now() >= tx_busy_until_ns; i++) {
        int n = sw_mesh_uart_poll(&MU, line, sizeof line);
        if (n <= 0) break;
        h_tx(NULL, (const uint8_t *)line, (size_t)n);
        tx_busy_until_ns = ns_now() + (uint64_t)n * 10ull * 1000000000ull / (G.baud ? G.baud : 115200u);
    }
}

static const sw_hal_t HAL = {
    h_tx, h_drain, h_baud, h_flush, now_ms, h_ident, h_set_id, h_reboot,
    h_part, h_pending, h_begin, h_write, h_abort, h_commit, h_confirm, h_sstart, h_supd, h_sfin,
};

/* The device reboots, the simulated peers do not. Whatever was in flight to or from the device is gone, but the send
 * statuses of the PEERS' frames must still arrive: the engine allows one outstanding frame per destination and waits
 * for its status, so a status lost here would silence that peer for good (a bug of the fixture, not of the engine). */
static void air_device_reboot(void)
{
    int keep = 0;
    for (int k = 0; k < nair; k++) {
        const flight_t *f = &AIR[k];
        bool device_involved = f->from == 0 || f->to == 0;
        if (!device_involved) AIR[keep++] = AIR[k];
    }
    nair = keep;
}

static void boot(void)
{
    G.boot_ns = ns_now();
    G.boots++;
    G.baud = 115200;
    G.open = false;
    if (G.rom_banner && G.boots > 1) {
        static const char b[] =
            "\r\nets Jun  8 2016 00:22:57\r\n\r\nrst:0xc (SW_CPU_RESET),boot:0x13 (SPI_FAST_FLASH_BOOT)\r\n"
            "configsip: 0, SPIWP:0xee\r\nclk_drv:0x00,q_drv:0x00,d_drv:0x00,cs0_drv:0x00,hd_drv:0x00,wp_drv:0x00\r\n"
            "mode:DIO, clock div:2\r\nload:0x3fff0030,len:7176\r\nho 0 tail 12 room 4\r\nentry 0x400805f8\r\n";
        h_tx(NULL, (const uint8_t *)b, sizeof b - 1);
    }
    sw_session_init(&S, &HAL, NULL);
    sw_session_set_mesh(&S, &LINK, NULL);
    {
        sw_mesh_cfg_t cfg;
        sw_mesh_cfg_default(&cfg);
        chan_dut = 1;
        power_dbm = quantised_dbm(cfg.tx_power_dbm);
        air_device_reboot();
        sw_mesh_uart_init(&MU, &DUT, &U_HAL);
        sw_mesh_init(&DUT, &cfg, &DUT_HAL, NULL, &sw_mesh_uart_sink, &MU);
        if (G.id[0]) sw_mesh_set_id(&DUT, G.id);
    }
    if (G.hello_delay_ms) {
        G.hello_wait = true;                             /* the main loop sends `hello` when the boot time is over */
    } else {
        sw_session_send_hello(&S);
    }
    fprintf(stderr, "[sim] boot #%d slot ota_%d pending=%d reset=%s\n", G.boots, G.running, G.pending, G.reset);
}

static void do_reboot(bool via_rollback)
{
    if (via_rollback || G.pending) {                 /* unconfirmed image + any reset => bootloader rolls back */
        G.running = G.prev;
        G.pending = false;
        fprintf(stderr, "[sim] rollback to ota_%d\n", G.running);
    } else if (G.next_slot >= 0 && G.next_slot != G.running) {
        G.prev = G.running;
        G.running = G.next_slot;
        G.pending = true;
    }
    G.next_slot = -1;
    G.reset = "sw";
    boot();
}

int main(int argc, char **argv)
{
    G.deadline_ms = 30000;
    G.stray_next_ms = 500;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--deadline-ms") == 0 && i + 1 < argc) G.deadline_ms = (uint32_t)atoi(argv[i + 1]);
        if (strcmp(argv[i], "--rom-banner") == 0) G.rom_banner = true;
        if (strcmp(argv[i], "--stray") == 0 && i + 1 < argc) G.stray = argv[i + 1];
        if (strcmp(argv[i], "--hello-delay-ms") == 0 && i + 1 < argc) G.hello_delay_ms = (uint32_t)atoi(argv[i + 1]);
        if (strcmp(argv[i], "--no-peers") == 0) peers_enabled = false;
        if (strcmp(argv[i], "--no-mesh") == 0) mesh_up = false;
        if (strcmp(argv[i], "--release-slave") == 0) release_slave = true;
        if (strcmp(argv[i], "--id") == 0 && i + 1 < argc) snprintf(G.id, sizeof G.id, "%s", argv[i + 1]);   /* an id stored in NVS */
        if (strcmp(argv[i], "--ctl") == 0 && i + 1 < argc) {
            ctl_fd = open(argv[i + 1], O_RDWR | O_NONBLOCK);
            if (ctl_fd < 0) { perror("ctl"); return 1; }
        }
    }
    proc_ns0 = ns_now();
    peers_init();
    for (int i = 0; i < 2; i++) G.slot_data[i] = calloc(1, SLOT_SIZE);
    G.next_slot = -1;
    G.reset = "poweron";

    G.master = posix_openpt(O_RDWR | O_NOCTTY);
    if (G.master < 0 || grantpt(G.master) || unlockpt(G.master)) { perror("pty"); return 1; }
    int slave = open(ptsname(G.master), O_RDWR | O_NOCTTY);   /* keep one slave open: no EIO when a client closes */
    struct termios t;
    tcgetattr(slave, &t);
    cfmakeraw(&t);
    tcsetattr(slave, TCSANOW, &t);
    if (release_slave) {
        close(slave);
        slave = -1;
    }
    fcntl(G.master, F_SETFL, fcntl(G.master, F_GETFL) | O_NONBLOCK);
    printf("PTY %s\n", ptsname(G.master));
    fflush(stdout);

    boot();
    uint8_t buf[1024];
    for (;;) {
        struct pollfd p = { G.master, POLLIN, 0 };
        poll(&p, 1, 10);
        if ((p.revents & POLLHUP) && !(p.revents & POLLIN)) usleep(5000);    /* no client has the port open (--release-slave) */
        if (p.revents & POLLIN) {
            ssize_t n = read(G.master, buf, sizeof buf);
            if (n > 0 && !G.hello_wait) sw_session_feed(&S, buf, (size_t)n);      /* still booting: the bytes are lost */
        }
        if (G.hello_wait && now_ms(NULL) >= G.hello_delay_ms) {
            G.hello_wait = false;
            sw_session_send_hello(&S);
        }
        sw_session_tick(&S);
        ctl_poll();
        if (mesh_up) {
            air_step();
            sw_mesh_uart_cycle(&MU);
            mesh_out();
        }
        if (G.stray && G.boots == 1 && now_ms(NULL) > G.stray_next_ms) {
            G.stray_next_ms = now_ms(NULL) + 250;
            h_tx(NULL, (const uint8_t *)G.stray, strlen(G.stray));
            h_tx(NULL, (const uint8_t *)"\r\n", 2);
        }
        if (G.want_reboot) {
            G.want_reboot = false;
            usleep(150000);                              /* ROM + bootloader time */
            do_reboot(false);
        }
        if (G.pending && now_ms(NULL) > G.deadline_ms) {
            fprintf(stderr, "[sim] confirm deadline passed -> rollback\n");
            usleep(150000);
            do_reboot(true);
        }
    }
}
