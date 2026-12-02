/* Host simulator: the REAL sw_session/parser/OTA logic behind a pseudo-terminal, with a simulated pair of OTA
 * slots, NVS id, pending-verify and the 30 s rollback. It lets tools/smoke.py and tools/ota_send.py be exercised
 * on the laptop without any serial hardware. Not part of the firmware.
 *
 *   build/hostsim [--deadline-ms N] [--rom-banner] [--stray TEXT]
 *                                       prints "PTY /dev/pts/N" on stdout, then serves until killed
 *   --rom-banner   print the ROM boot lines before `hello` on every reboot (not on the first boot: no client yet)
 *   --stray TEXT   print TEXT + newline every 250 ms from 0.5 s after start (an injected log line: smoke.py must FAIL)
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
} sim_t;

static sim_t G;
static sw_session_t S;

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
static bool h_set_id(void *c, const char *id) { (void)c; snprintf(G.id, sizeof G.id, "%s", id); return true; }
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

static const sw_hal_t HAL = {
    h_tx, h_drain, h_baud, h_flush, now_ms, h_ident, h_set_id, h_reboot,
    h_part, h_pending, h_begin, h_write, h_abort, h_commit, h_confirm, h_sstart, h_supd, h_sfin,
};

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
    sw_session_send_hello(&S);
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
    }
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
    fcntl(G.master, F_SETFL, fcntl(G.master, F_GETFL) | O_NONBLOCK);
    printf("PTY %s\n", ptsname(G.master));
    fflush(stdout);

    boot();
    uint8_t buf[1024];
    for (;;) {
        struct pollfd p = { G.master, POLLIN, 0 };
        poll(&p, 1, 20);
        if (p.revents & POLLIN) {
            ssize_t n = read(G.master, buf, sizeof buf);
            if (n > 0) sw_session_feed(&S, buf, (size_t)n);
        }
        sw_session_tick(&S);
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
