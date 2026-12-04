/* sw_air: the air frame codec. */
#include <stdlib.h>
#include <string.h>

#include "sw_air.h"
#include "t.h"

#define SWARM 0x5357

static void hdr(uint8_t *b, uint16_t swarm, uint8_t ver, uint8_t type, uint8_t flags, uint16_t seq)
{
    b[0] = (uint8_t)(swarm & 0xFF);
    b[1] = (uint8_t)(swarm >> 8);
    b[2] = ver;
    b[3] = type;
    b[4] = flags;
    b[5] = (uint8_t)(seq & 0xFF);
    b[6] = (uint8_t)(seq >> 8);
    b[7] = 0;                                  /* id_len 0 */
}

static void roundtrip_announce(const char *id, uint8_t flags, uint16_t caps)
{
    sw_air_frame_t f, g;
    uint8_t buf[SW_AIR_FRAME_MAX];
    memset(&f, 0, sizeof f);
    f.type = SW_AIR_ANNOUNCE;
    f.flags = flags;
    f.seq = 0xBEEF;
    f.mesh_time_ms = 0xDEADBEEFu;
    f.caps = caps;
    strcpy(f.id, id);
    int n = sw_air_encode(buf, sizeof buf, SWARM, &f);
    CHECK_INT(n, 8 + (int)strlen(id) + 6);
    CHECK_INT(sw_air_decode(buf, (size_t)n, SWARM, &g), SW_AIR_OK);
    CHECK_INT(g.type, SW_AIR_ANNOUNCE);
    CHECK_INT(g.flags, flags);
    CHECK_INT(g.seq, 0xBEEF);
    CHECK_INT(g.mesh_time_ms, 0xDEADBEEFu);
    CHECK_INT(g.caps, caps);
    CHECK_STR(g.id, id);
}

static void roundtrip_blob(uint8_t type, uint8_t flags, size_t len, const char *id)
{
    sw_air_frame_t f, g;
    uint8_t buf[SW_AIR_FRAME_MAX], pl[SW_AIR_PAYLOAD_MAX];
    for (size_t i = 0; i < len; i++) {
        pl[i] = (uint8_t)(i * 7 + 3);
    }
    memset(&f, 0, sizeof f);
    f.type = type;
    f.flags = flags;
    f.seq = 0x1234;
    f.age_ms = 0x0A0B;
    f.data = pl;
    f.len = len;
    strcpy(f.id, id);
    int n = sw_air_encode(buf, sizeof buf, SWARM, &f);
    size_t hdr_len = SW_AIR_HDR_MIN + strlen(id) + (type == SW_AIR_STATE ? SW_AIR_STATE_HDR : 0);
    CHECK_INT(n, (int)(hdr_len + len));
    CHECK_INT(sw_air_decode(buf, (size_t)n, SWARM, &g), SW_AIR_OK);
    CHECK_INT(g.type, type);
    CHECK_STR(g.id, id);
    CHECK_INT(g.flags, flags);
    CHECK_INT(g.seq, 0x1234);
    CHECK_INT(g.len, len);
    CHECK(len == 0 || memcmp(g.data, pl, len) == 0);
    if (type == SW_AIR_STATE) {
        CHECK_INT(g.age_ms, 0x0A0B);
    }
    CHECK(len == 0 || (g.data >= buf && g.data + g.len <= buf + n));   /* points into the input, inside it */
}

void test_mesh_air(void)
{
    /* the constants the README documents (air version 2: the sender id is in every header) */
    CHECK_INT(SW_AIR_VERSION, 2);
    CHECK_INT(SW_AIR_FRAME_MAX, 250);
    CHECK_INT(SW_AIR_HDR_MIN, 8);
    CHECK_INT(SW_AIR_HDR_MAX, 24);
    CHECK_INT(SW_AIR_PAYLOAD_MAX, 226);
    CHECK_INT(SW_AIR_STATE_MAX, 224);
    CHECK_INT(SW_AIR_DATA_MAX, 180);

    /* byte-exact layout (little endian) */
    {
        sw_air_frame_t f;
        uint8_t buf[SW_AIR_FRAME_MAX];
        memset(&f, 0, sizeof f);
        f.type = SW_AIR_ANNOUNCE;
        f.flags = SW_AIR_F_TIME_VALID;
        f.seq = 0x0102;
        f.mesh_time_ms = 0x12345678u;
        f.caps = 0x0001;
        strcpy(f.id, "AB");
        const uint8_t want[] = {0x57, 0x53, 0x02, 0x01, 0x02, 0x02, 0x01, 0x02, 'A', 'B',   /* swarm, ver, type, flags, seq, id_len, id */
                                0x78, 0x56, 0x34, 0x12, 0x01, 0x00};                          /* mesh_time, caps */
        int n = sw_air_encode(buf, sizeof buf, 0x5357, &f);
        CHECK_INT(n, sizeof want);
        CHECK(memcmp(buf, want, sizeof want) == 0);

        uint8_t blob[3] = {9, 8, 7};
        memset(&f, 0, sizeof f);
        f.type = SW_AIR_STATE;
        f.seq = 0xFFFE;
        f.age_ms = 0x0203;
        f.data = blob;
        f.len = 3;
        strcpy(f.id, "DRONE_1");
        const uint8_t want2[] = {0x57, 0x53, 0x02, 0x02, 0x00, 0xFE, 0xFF, 0x07, 'D', 'R', 'O', 'N', 'E', '_', '1',
                                 0x03, 0x02, 9, 8, 7};                                       /* age_ms, blob */
        n = sw_air_encode(buf, sizeof buf, 0x5357, &f);
        CHECK_INT(n, sizeof want2);
        CHECK(memcmp(buf, want2, sizeof want2) == 0);

        memset(&f, 0, sizeof f);
        f.type = SW_AIR_MSG;
        f.flags = SW_AIR_F_UNICAST;
        f.seq = 7;
        f.data = blob;
        f.len = 1;
        strcpy(f.id, "X");
        const uint8_t want3[] = {0x57, 0x53, 0x02, 0x03, 0x01, 0x07, 0x00, 0x01, 'X', 9};
        n = sw_air_encode(buf, sizeof buf, 0x5357, &f);
        CHECK_INT(n, sizeof want3);
        CHECK(memcmp(buf, want3, sizeof want3) == 0);

        /* an empty id: id_len 0, nothing between the header and the payload */
        f.id[0] = '\0';
        const uint8_t want4[] = {0x57, 0x53, 0x02, 0x03, 0x01, 0x07, 0x00, 0x00, 9};
        n = sw_air_encode(buf, sizeof buf, 0x5357, &f);
        CHECK_INT(n, sizeof want4);
        CHECK(memcmp(buf, want4, sizeof want4) == 0);
    }

    /* round trip of every type, with ids of every length class */
    roundtrip_announce("DRONE_1", 0, 0);
    roundtrip_announce("", SW_AIR_F_TIME_VALID, 1);
    roundtrip_announce("ABCDEFGHIJKLMNOP", SW_AIR_F_TIME_VALID, 0xFFFF);   /* 16 chars */
    roundtrip_announce("A_0", 0x80, 0);                                       /* unknown flag bits are carried, not rejected */
    const char *ids[] = {"", "A", "DRONE_5", "ABCDEFGHIJKLMNOP"};
    size_t sizes[] = {0, 1, 2, 100, SW_AIR_DATA_MAX, SW_AIR_STATE_MAX};
    size_t msizes[] = {0, 1, 100, SW_AIR_DATA_MAX, SW_AIR_PAYLOAD_MAX};
    for (size_t k = 0; k < sizeof ids / sizeof ids[0]; k++) {
        for (size_t i = 0; i < sizeof sizes / sizeof sizes[0]; i++) {
            roundtrip_blob(SW_AIR_STATE, 0, sizes[i], ids[k]);
        }
        for (size_t i = 0; i < sizeof msizes / sizeof msizes[0]; i++) {
            roundtrip_blob(SW_AIR_MSG, 0, msizes[i], ids[k]);
            roundtrip_blob(SW_AIR_MSG, SW_AIR_F_UNICAST, msizes[i], ids[k]);
            for (uint8_t t = SW_AIR_RANGING_FIRST; t <= SW_AIR_RANGING_LAST; t++) {
                roundtrip_blob(t, 0, msizes[i], ids[k]);
            }
        }
    }

    /* the contract's biggest message: STATE with 180 bytes of data and the LONGEST id is 24 + 2 + 180 = 206 bytes,
     * far below 250. Test at the exact limit, for every frame type that carries `data`. */
    {
        uint8_t buf[SW_AIR_FRAME_MAX], pl[SW_AIR_DATA_MAX];
        sw_air_frame_t f, g;
        memset(pl, 0xC3, sizeof pl);
        memset(&f, 0, sizeof f);
        strcpy(f.id, "ABCDEFGHIJKLMNOP");
        f.type = SW_AIR_STATE;
        f.data = pl;
        f.len = SW_AIR_DATA_MAX;
        CHECK_INT(sw_air_encode(buf, sizeof buf, SWARM, &f), SW_AIR_HDR_MAX + SW_AIR_STATE_HDR + 180);
        CHECK_INT(SW_AIR_HDR_MAX + SW_AIR_STATE_HDR + SW_AIR_DATA_MAX, 206);
        CHECK(SW_AIR_HDR_MAX + SW_AIR_STATE_HDR + SW_AIR_DATA_MAX <= SW_AIR_FRAME_MAX);
        CHECK_INT(sw_air_decode(buf, 206, SWARM, &g), SW_AIR_OK);
        CHECK_INT(g.len, 180);
        CHECK(memcmp(g.data, pl, 180) == 0);
        f.type = SW_AIR_MSG;
        CHECK_INT(sw_air_encode(buf, sizeof buf, SWARM, &f), SW_AIR_HDR_MAX + 180);
    }

    /* size limits: exactly 250 bytes is fine (with the longest id), 251 is not */
    {
        uint8_t buf[300], pl[SW_AIR_PAYLOAD_MAX + 1];
        sw_air_frame_t f, g;
        memset(pl, 0x5A, sizeof pl);
        memset(&f, 0, sizeof f);
        strcpy(f.id, "ABCDEFGHIJKLMNOP");
        f.type = SW_AIR_MSG;
        f.data = pl;
        f.len = SW_AIR_PAYLOAD_MAX;
        CHECK_INT(sw_air_encode(buf, sizeof buf, SWARM, &f), 250);
        CHECK_INT(sw_air_decode(buf, 250, SWARM, &g), SW_AIR_OK);
        CHECK_INT(g.len, SW_AIR_PAYLOAD_MAX);
        f.len = SW_AIR_PAYLOAD_MAX + 1;
        CHECK_INT(sw_air_encode(buf, sizeof buf, SWARM, &f), -SW_AIR_E_ARG);
        hdr(buf, SWARM, SW_AIR_VERSION, SW_AIR_MSG, 0, 0);
        memset(buf + 8, 0, 243);
        CHECK_INT(sw_air_decode(buf, 251, SWARM, &g), SW_AIR_E_LONG);
        CHECK_INT(sw_air_decode(buf, 300, SWARM, &g), SW_AIR_E_LONG);
        CHECK_INT(sw_air_decode(buf, 8, SWARM, &g), SW_AIR_OK);              /* empty MSG, empty id */
        f.type = SW_AIR_STATE;
        f.len = SW_AIR_STATE_MAX + 1;
        CHECK_INT(sw_air_encode(buf, sizeof buf, SWARM, &f), -SW_AIR_E_ARG);
        f.len = SW_AIR_STATE_MAX;
        CHECK_INT(sw_air_encode(buf, sizeof buf, SWARM, &f), 250);
        CHECK_INT(sw_air_encode(buf, 249, SWARM, &f), -SW_AIR_E_ARG);        /* output buffer too small */
        f.id[0] = '\0';                                                      /* a short id leaves room, but the limit is fixed */
        f.len = SW_AIR_STATE_MAX;
        CHECK_INT(sw_air_encode(buf, sizeof buf, SWARM, &f), 8 + 2 + 224);
        f.len = SW_AIR_STATE_MAX + 1;
        CHECK_INT(sw_air_encode(buf, sizeof buf, SWARM, &f), -SW_AIR_E_ARG);
        /* the decoder is as strict as the encoder: a payload this firmware never sends (possible only with a short id)
         * is rejected, so decode -> encode is always the identity */
        memset(buf, 0, sizeof buf);
        hdr(buf, SWARM, SW_AIR_VERSION, SW_AIR_MSG, 0, 0);
        CHECK_INT(sw_air_decode(buf, 8 + SW_AIR_PAYLOAD_MAX, SWARM, &g), SW_AIR_OK);
        CHECK_INT(sw_air_decode(buf, 8 + SW_AIR_PAYLOAD_MAX + 1, SWARM, &g), SW_AIR_E_PAYLOAD);
        hdr(buf, SWARM, SW_AIR_VERSION, SW_AIR_STATE, 0, 0);
        CHECK_INT(sw_air_decode(buf, 8 + 2 + SW_AIR_STATE_MAX, SWARM, &g), SW_AIR_OK);
        CHECK_INT(sw_air_decode(buf, 8 + 2 + SW_AIR_STATE_MAX + 1, SWARM, &g), SW_AIR_E_PAYLOAD);
    }

    /* truncated header, and every prefix of a valid frame never reads out of bounds */
    {
        uint8_t buf[SW_AIR_FRAME_MAX];
        sw_air_frame_t f, g;
        memset(&f, 0, sizeof f);
        f.type = SW_AIR_ANNOUNCE;
        strcpy(f.id, "DRONE_5");
        int n = sw_air_encode(buf, sizeof buf, SWARM, &f);
        CHECK_INT(n, 8 + 7 + 6);
        CHECK_INT(sw_air_decode(buf, 0, SWARM, &g), SW_AIR_E_SHORT);
        CHECK_INT(sw_air_decode(NULL, 20, SWARM, &g), SW_AIR_E_SHORT);
        CHECK_INT(sw_air_decode(buf, (size_t)n, SWARM, NULL), SW_AIR_E_SHORT);
        for (int k = 0; k < SW_AIR_HDR_MIN; k++) {
            CHECK_INT(sw_air_decode(buf, (size_t)k, SWARM, &g), SW_AIR_E_SHORT);
        }
        for (int k = SW_AIR_HDR_MIN; k < 8 + 7; k++) {   /* the id is cut short */
            uint8_t *copy = malloc((size_t)k);           /* exact-size heap block: ASan catches any over-read */
            memcpy(copy, buf, (size_t)k);
            CHECK_INT(sw_air_decode(copy, (size_t)k, SWARM, &g), SW_AIR_E_ID);
            free(copy);
        }
        for (int k = 8 + 7; k < n; k++) {                /* header and id ok, announce payload truncated */
            uint8_t *copy = malloc((size_t)k);
            memcpy(copy, buf, (size_t)k);
            CHECK_INT(sw_air_decode(copy, (size_t)k, SWARM, &g), SW_AIR_E_PAYLOAD);
            free(copy);
        }
        CHECK_INT(sw_air_decode(buf, (size_t)n, SWARM, &g), SW_AIR_OK);
        CHECK_INT(sw_air_decode(buf, (size_t)n + 1, SWARM, &g), SW_AIR_E_PAYLOAD);   /* trailing byte: strict */
    }

    /* bad swarm id / version / type */
    {
        uint8_t b[SW_AIR_HDR_MIN + 8];
        sw_air_frame_t g;
        memset(b, 0, sizeof b);
        hdr(b, SWARM ^ 1, SW_AIR_VERSION, SW_AIR_MSG, 0, 0);
        CHECK_INT(sw_air_decode(b, sizeof b, SWARM, &g), SW_AIR_E_SWARM);
        hdr(b, SWARM, 0, SW_AIR_MSG, 0, 0);
        CHECK_INT(sw_air_decode(b, sizeof b, SWARM, &g), SW_AIR_E_VERSION);
        hdr(b, SWARM, 1, SW_AIR_MSG, 0, 0);                  /* air version 1 (the F1 frame, no sender id) is rejected */
        CHECK_INT(sw_air_decode(b, sizeof b, SWARM, &g), SW_AIR_E_VERSION);
        hdr(b, SWARM, SW_AIR_VERSION + 1, SW_AIR_MSG, 0, 0);
        CHECK_INT(sw_air_decode(b, sizeof b, SWARM, &g), SW_AIR_E_VERSION);
        hdr(b, SWARM ^ 1, 9, 0xEE, 0, 0);                    /* swarm is checked first: another swarm's frame is "swarm" */
        CHECK_INT(sw_air_decode(b, sizeof b, SWARM, &g), SW_AIR_E_SWARM);
        uint8_t bad_types[] = {0x00, 0x04, 0x0F, 0x20, 0x80, 0xFF};
        for (size_t i = 0; i < sizeof bad_types; i++) {
            hdr(b, SWARM, SW_AIR_VERSION, bad_types[i], 0, 0);
            CHECK_INT(sw_air_decode(b, sizeof b, SWARM, &g), SW_AIR_E_TYPE);
            CHECK(!sw_air_type_valid(bad_types[i]));
        }
        for (uint8_t t = SW_AIR_RANGING_FIRST; t <= SW_AIR_RANGING_LAST; t++) {   /* reserved types decode as reserved */
            hdr(b, SWARM, SW_AIR_VERSION, t, 0, 0);
            CHECK_INT(sw_air_decode(b, sizeof b, SWARM, &g), SW_AIR_OK);
            CHECK_INT(g.type, t);
            CHECK(sw_air_type_is_ranging(t));
            CHECK_INT(g.len, 8);
            CHECK(!sw_air_in_stream(t, 0));
        }
        CHECK(!sw_air_type_is_ranging(SW_AIR_MSG));
        CHECK(sw_air_type_valid(SW_AIR_ANNOUNCE) && sw_air_type_valid(SW_AIR_STATE) && sw_air_type_valid(SW_AIR_MSG));
    }

    /* the sender id in the header: length and characters */
    {
        uint8_t b[SW_AIR_FRAME_MAX];
        sw_air_frame_t g;
        memset(b, 0, sizeof b);
        hdr(b, SWARM, SW_AIR_VERSION, SW_AIR_MSG, 0, 0);
        b[7] = 17;                                           /* id_len 17 */
        memset(b + 8, 'A', 40);
        CHECK_INT(sw_air_decode(b, 8 + 17, SWARM, &g), SW_AIR_E_ID);
        CHECK_INT(sw_air_decode(b, 8 + 40, SWARM, &g), SW_AIR_E_ID);
        b[7] = 0xFF;
        CHECK_INT(sw_air_decode(b, 8 + 40, SWARM, &g), SW_AIR_E_ID);
        b[7] = 3;                                            /* id_len 3 but 2 chars follow */
        CHECK_INT(sw_air_decode(b, 8 + 2, SWARM, &g), SW_AIR_E_ID);
        CHECK_INT(sw_air_decode(b, 8 + 3, SWARM, &g), SW_AIR_OK);            /* an MSG with an empty payload */
        CHECK_STR(g.id, "AAA");
        CHECK_INT(g.len, 0);
        CHECK_INT(sw_air_decode(b, 8 + 4, SWARM, &g), SW_AIR_OK);            /* the 4th byte is payload for a MSG */
        CHECK_INT(g.len, 1);
        b[8] = 'a';                                          /* lower case */
        CHECK_INT(sw_air_decode(b, 8 + 3, SWARM, &g), SW_AIR_E_ID);
        b[8] = 'A';
        b[9] = ' ';
        CHECK_INT(sw_air_decode(b, 8 + 3, SWARM, &g), SW_AIR_E_ID);
        b[9] = 'A';
        b[10] = '\0';                                        /* embedded NUL */
        CHECK_INT(sw_air_decode(b, 8 + 3, SWARM, &g), SW_AIR_E_ID);
        b[10] = '"';                                         /* would need JSON escaping later */
        CHECK_INT(sw_air_decode(b, 8 + 3, SWARM, &g), SW_AIR_E_ID);
        b[10] = (char)0xC3;                                  /* non-ASCII */
        CHECK_INT(sw_air_decode(b, 8 + 3, SWARM, &g), SW_AIR_E_ID);
        b[7] = 0;
        CHECK_INT(sw_air_decode(b, 8, SWARM, &g), SW_AIR_OK);
        CHECK_STR(g.id, "");
    }

    /* ANNOUNCE payload: exactly mesh_time + caps */
    {
        uint8_t b[SW_AIR_FRAME_MAX];
        sw_air_frame_t g;
        memset(b, 0, sizeof b);
        hdr(b, SWARM, SW_AIR_VERSION, SW_AIR_ANNOUNCE, 0, 0);
        CHECK_INT(sw_air_decode(b, 8 + 5, SWARM, &g), SW_AIR_E_PAYLOAD);
        CHECK_INT(sw_air_decode(b, 8 + 6, SWARM, &g), SW_AIR_OK);
        CHECK_INT(sw_air_decode(b, 8 + 7, SWARM, &g), SW_AIR_E_PAYLOAD);
        CHECK_INT(sw_air_decode(b, 8 + 40, SWARM, &g), SW_AIR_E_PAYLOAD);
        b[7] = 2;
        b[8] = 'A';
        b[9] = 'B';
        CHECK_INT(sw_air_decode(b, 8 + 2 + 6, SWARM, &g), SW_AIR_OK);
        CHECK_STR(g.id, "AB");
        CHECK_INT(sw_air_decode(b, 8 + 2 + 5, SWARM, &g), SW_AIR_E_PAYLOAD);
    }

    /* STATE shorter than its age field */
    {
        uint8_t b[SW_AIR_HDR_MIN + 2];
        sw_air_frame_t g;
        memset(b, 0, sizeof b);
        hdr(b, SWARM, SW_AIR_VERSION, SW_AIR_STATE, 0, 0);
        CHECK_INT(sw_air_decode(b, 8, SWARM, &g), SW_AIR_E_PAYLOAD);
        CHECK_INT(sw_air_decode(b, 9, SWARM, &g), SW_AIR_E_PAYLOAD);
        CHECK_INT(sw_air_decode(b, 10, SWARM, &g), SW_AIR_OK);
        CHECK_INT(g.len, 0);
    }

    /* encode argument checks */
    {
        uint8_t buf[SW_AIR_FRAME_MAX];
        sw_air_frame_t f;
        memset(&f, 0, sizeof f);
        f.type = 0x55;
        CHECK_INT(sw_air_encode(buf, sizeof buf, SWARM, &f), -SW_AIR_E_ARG);
        CHECK_INT(sw_air_encode(NULL, sizeof buf, SWARM, &f), -SW_AIR_E_ARG);
        CHECK_INT(sw_air_encode(buf, sizeof buf, SWARM, NULL), -SW_AIR_E_ARG);
        f.type = SW_AIR_ANNOUNCE;
        strcpy(f.id, "bad");
        CHECK_INT(sw_air_encode(buf, sizeof buf, SWARM, &f), -SW_AIR_E_ARG);
        f.type = SW_AIR_MSG;                                 /* the id is checked on every type, not only on ANNOUNCE */
        CHECK_INT(sw_air_encode(buf, sizeof buf, SWARM, &f), -SW_AIR_E_ARG);
        memset(f.id, 'A', 17);                               /* 17 chars, no terminator within the buffer */
        CHECK_INT(sw_air_encode(buf, sizeof buf, SWARM, &f), -SW_AIR_E_ARG);
        f.id[0] = '\0';
        f.len = 5;
        f.data = NULL;
        CHECK_INT(sw_air_encode(buf, sizeof buf, SWARM, &f), -SW_AIR_E_ARG);
        f.type = SW_AIR_STATE;
        CHECK_INT(sw_air_encode(buf, sizeof buf, SWARM, &f), -SW_AIR_E_ARG);
    }

    /* helpers */
    CHECK(sw_air_id_valid(""));
    CHECK(sw_air_id_valid("DRONE_1"));
    CHECK(sw_air_id_valid("0123456789ABCDEF"));
    CHECK(!sw_air_id_valid("0123456789ABCDEFG"));
    CHECK(!sw_air_id_valid("drone"));
    CHECK(!sw_air_id_valid("A-B"));
    CHECK(!sw_air_id_valid(NULL));
    CHECK(sw_air_in_stream(SW_AIR_ANNOUNCE, 0) && sw_air_in_stream(SW_AIR_STATE, 0));
    CHECK(sw_air_in_stream(SW_AIR_MSG, 0) && !sw_air_in_stream(SW_AIR_MSG, SW_AIR_F_UNICAST));
    uint8_t a[6] = {1, 2, 3, 4, 5, 6}, b[6] = {1, 2, 3, 4, 5, 7};
    CHECK(sw_mac_equal(a, a) && !sw_mac_equal(a, b));
    CHECK(sw_mac_cmp(a, b) < 0 && sw_mac_cmp(b, a) > 0 && sw_mac_cmp(a, a) == 0);
    a[0] = 0xFF;
    CHECK(sw_mac_cmp(a, b) > 0);                             /* unsigned, most significant byte first */
}
