#include "sw_mj.h"

#include <string.h>

typedef struct {
    const uint8_t *p;
    const uint8_t *end;
    sw_mj_doc_t   *doc;
} rd_t;

static void skip_ws(rd_t *r)
{
    while (r->p < r->end && (*r->p == ' ' || *r->p == '\t' || *r->p == '\r' || *r->p == '\n')) {
        r->p++;
    }
}

/* Length of the well-formed UTF-8 sequence at p (1..4), or 0 if malformed. */
static size_t utf8_len(const uint8_t *p, const uint8_t *end)
{
    uint8_t c = p[0];
    size_t need;
    uint32_t cp;
    if (c < 0x80) {
        return 1;
    } else if (c >= 0xC2 && c <= 0xDF) {
        need = 2; cp = c & 0x1F;
    } else if (c >= 0xE0 && c <= 0xEF) {
        need = 3; cp = c & 0x0F;
    } else if (c >= 0xF0 && c <= 0xF4) {
        need = 4; cp = c & 0x07;
    } else {
        return 0;
    }
    if ((size_t)(end - p) < need) {
        return 0;
    }
    for (size_t i = 1; i < need; i++) {
        if ((p[i] & 0xC0) != 0x80) {
            return 0;
        }
        cp = (cp << 6) | (p[i] & 0x3F);
    }
    if ((need == 3 && cp < 0x800) || (need == 4 && cp < 0x10000) ||
        cp > 0x10FFFF || (cp >= 0xD800 && cp <= 0xDFFF)) {
        return 0;
    }
    return need;
}

static int hex4(const uint8_t *p, uint32_t *out)
{
    uint32_t v = 0;
    for (int i = 0; i < 4; i++) {
        uint8_t c = p[i];
        v <<= 4;
        if (c >= '0' && c <= '9') v |= c - '0';
        else if (c >= 'a' && c <= 'f') v |= c - 'a' + 10;
        else if (c >= 'A' && c <= 'F') v |= c - 'A' + 10;
        else return -1;
    }
    *out = v;
    return 0;
}

static size_t put_utf8(char *d, uint32_t cp)
{
    if (cp < 0x80) { d[0] = (char)cp; return 1; }
    if (cp < 0x800) { d[0] = (char)(0xC0 | (cp >> 6)); d[1] = (char)(0x80 | (cp & 0x3F)); return 2; }
    if (cp < 0x10000) {
        d[0] = (char)(0xE0 | (cp >> 12)); d[1] = (char)(0x80 | ((cp >> 6) & 0x3F));
        d[2] = (char)(0x80 | (cp & 0x3F)); return 3;
    }
    d[0] = (char)(0xF0 | (cp >> 18)); d[1] = (char)(0x80 | ((cp >> 12) & 0x3F));
    d[2] = (char)(0x80 | ((cp >> 6) & 0x3F)); d[3] = (char)(0x80 | (cp & 0x3F));
    return 4;
}

/* Parse a string at r->p (which is a double quote). If store, the unescaped text goes to the pool and
 * is described by out/outlen. Returns 0 on success. */
static int parse_string(rd_t *r, bool store, const char **out, size_t *outlen)
{
    sw_mj_doc_t *d = r->doc;
    char *dst = d->pool + d->pool_used;
    size_t room = SW_MJ_POOL - d->pool_used;
    size_t n = 0;

    r->p++; /* opening quote */
    for (;;) {
        if (r->p >= r->end) return -1;
        uint8_t c = *r->p;
        if (c == '"') { r->p++; break; }
        if (c < 0x20) return -1;
        if (c == '\\') {
            r->p++;
            if (r->p >= r->end) return -1;
            uint8_t e = *r->p++;
            char tmp[4];
            size_t tl = 1;
            switch (e) {
            case '"': tmp[0] = '"'; break;
            case '\\': tmp[0] = '\\'; break;
            case '/': tmp[0] = '/'; break;
            case 'b': tmp[0] = '\b'; break;
            case 'f': tmp[0] = '\f'; break;
            case 'n': tmp[0] = '\n'; break;
            case 'r': tmp[0] = '\r'; break;
            case 't': tmp[0] = '\t'; break;
            case 'u': {
                uint32_t cp, lo;
                if (r->end - r->p < 4 || hex4(r->p, &cp) != 0) return -1;
                r->p += 4;
                if (cp >= 0xD800 && cp <= 0xDBFF) {
                    if (r->end - r->p < 6 || r->p[0] != '\\' || r->p[1] != 'u' || hex4(r->p + 2, &lo) != 0 ||
                        lo < 0xDC00 || lo > 0xDFFF) {
                        return -1;
                    }
                    r->p += 6;
                    cp = 0x10000 + ((cp - 0xD800) << 10) + (lo - 0xDC00);
                } else if (cp >= 0xDC00 && cp <= 0xDFFF) {
                    return -1;
                }
                if (cp == 0) return -1;
                tl = put_utf8(tmp, cp);
                break;
            }
            default: return -1;
            }
            if (store) {
                if (n + tl + 1 > room) return -1;
                memcpy(dst + n, tmp, tl);
            }
            n += tl;
            continue;
        }
        size_t ul = utf8_len(r->p, r->end);
        if (ul == 0) return -1;
        if (store) {
            if (n + ul + 1 > room) return -1;
            memcpy(dst + n, r->p, ul);
        }
        n += ul;
        r->p += ul;
    }
    if (store) {
        dst[n] = '\0';
        d->pool_used += n + 1;
        *out = dst;
        *outlen = n;
    }
    return 0;
}

static int parse_number(rd_t *r, sw_mj_type_t *type, int64_t *val, bool *ovf)
{
    bool neg = false, is_int = true;
    uint64_t mag = 0;
    bool over = false;

    if (r->p < r->end && *r->p == '-') { neg = true; r->p++; }
    if (r->p >= r->end) return -1;
    if (*r->p == '0') {
        r->p++;
    } else if (*r->p >= '1' && *r->p <= '9') {
        while (r->p < r->end && *r->p >= '0' && *r->p <= '9') {
            unsigned dgt = *r->p - '0';
            if (mag > (UINT64_MAX - dgt) / 10) over = true; else mag = mag * 10 + dgt;
            r->p++;
        }
    } else {
        return -1;
    }
    if (r->p < r->end && *r->p == '.') {
        is_int = false;
        r->p++;
        if (r->p >= r->end || *r->p < '0' || *r->p > '9') return -1;
        while (r->p < r->end && *r->p >= '0' && *r->p <= '9') r->p++;
    }
    if (r->p < r->end && (*r->p == 'e' || *r->p == 'E')) {
        is_int = false;
        r->p++;
        if (r->p < r->end && (*r->p == '+' || *r->p == '-')) r->p++;
        if (r->p >= r->end || *r->p < '0' || *r->p > '9') return -1;
        while (r->p < r->end && *r->p >= '0' && *r->p <= '9') r->p++;
    }
    if (!is_int) {
        *type = SW_MJ_NUM; *val = 0; *ovf = false;
        return 0;
    }
    *type = SW_MJ_INT;
    *ovf = false;
    if (neg) {
        if (over || mag > (uint64_t)INT64_MAX + 1u) { *val = INT64_MIN; *ovf = true; }
        else if (mag == (uint64_t)INT64_MAX + 1u) *val = INT64_MIN;
        else *val = -(int64_t)mag;
    } else {
        if (over || mag > (uint64_t)INT64_MAX) { *val = INT64_MAX; *ovf = true; }
        else *val = (int64_t)mag;
    }
    return 0;
}

static int skip_value(rd_t *r, int depth, sw_mj_type_t *type);

static int skip_container(rd_t *r, int depth, char open)
{
    char close = open == '[' ? ']' : '}';
    if (depth >= SW_MJ_MAX_DEPTH) return -1;
    r->p++;
    skip_ws(r);
    if (r->p < r->end && *r->p == close) { r->p++; return 0; }
    for (;;) {
        skip_ws(r);
        if (open == '{') {
            if (r->p >= r->end || *r->p != '"') return -1;
            if (parse_string(r, false, NULL, NULL) != 0) return -1;
            skip_ws(r);
            if (r->p >= r->end || *r->p != ':') return -1;
            r->p++;
            skip_ws(r);
        }
        if (skip_value(r, depth + 1, NULL) != 0) return -1;
        skip_ws(r);
        if (r->p >= r->end) return -1;
        if (*r->p == ',') { r->p++; continue; }
        if (*r->p == close) { r->p++; return 0; }
        return -1;
    }
}

static bool lit(rd_t *r, const char *word)
{
    size_t n = strlen(word);
    if ((size_t)(r->end - r->p) < n || memcmp(r->p, word, n) != 0) return false;
    r->p += n;
    return true;
}

/* Validate and skip one value; report its type. */
static int skip_value(rd_t *r, int depth, sw_mj_type_t *type)
{
    sw_mj_type_t t;
    int64_t v; bool ovf;
    if (r->p >= r->end) return -1;
    switch (*r->p) {
    case '"': t = SW_MJ_STR; if (parse_string(r, false, NULL, NULL) != 0) return -1; break;
    case '{': t = SW_MJ_OBJ; if (skip_container(r, depth, '{') != 0) return -1; break;
    case '[': t = SW_MJ_ARR; if (skip_container(r, depth, '[') != 0) return -1; break;
    case 't': t = SW_MJ_BOOL; if (!lit(r, "true")) return -1; break;
    case 'f': t = SW_MJ_BOOL; if (!lit(r, "false")) return -1; break;
    case 'n': t = SW_MJ_NULL; if (!lit(r, "null")) return -1; break;
    default:
        if (parse_number(r, &t, &v, &ovf) != 0) return -1;
        break;
    }
    if (type) *type = t;
    return 0;
}

sw_mj_err_t sw_mj_parse(sw_mj_doc_t *doc, const char *text, size_t len)
{
    rd_t r = { (const uint8_t *)text, (const uint8_t *)text + len, doc };

    doc->nfields = 0;
    doc->pool_used = 0;
    skip_ws(&r);
    if (r.p >= r.end || *r.p != '{') {
        return SW_MJ_ERR_NOT_OBJECT;
    }
    r.p++;
    skip_ws(&r);
    if (r.p < r.end && *r.p == '}') {
        r.p++;
    } else {
        for (;;) {
            sw_mj_field_t fld;
            memset(&fld, 0, sizeof fld);
            skip_ws(&r);
            if (r.p >= r.end || *r.p != '"') return SW_MJ_ERR_SYNTAX;
            size_t klen;
            if (parse_string(&r, true, &fld.key, &klen) != 0) return SW_MJ_ERR_SYNTAX;
            skip_ws(&r);
            if (r.p >= r.end || *r.p != ':') return SW_MJ_ERR_SYNTAX;
            r.p++;
            skip_ws(&r);
            if (r.p >= r.end) return SW_MJ_ERR_SYNTAX;
            fld.raw = (const char *)r.p;
            switch (*r.p) {
            case '"':
                fld.type = SW_MJ_STR;
                if (parse_string(&r, true, &fld.s, &fld.slen) != 0) return SW_MJ_ERR_SYNTAX;
                break;
            case '{': case '[':
                fld.type = *r.p == '{' ? SW_MJ_OBJ : SW_MJ_ARR;
                if (skip_container(&r, 1, *r.p) != 0) return SW_MJ_ERR_SYNTAX;
                break;
            case 't': fld.type = SW_MJ_BOOL; fld.b = true; if (!lit(&r, "true")) return SW_MJ_ERR_SYNTAX; break;
            case 'f': fld.type = SW_MJ_BOOL; fld.b = false; if (!lit(&r, "false")) return SW_MJ_ERR_SYNTAX; break;
            case 'n': fld.type = SW_MJ_NULL; if (!lit(&r, "null")) return SW_MJ_ERR_SYNTAX; break;
            default:
                if (parse_number(&r, &fld.type, &fld.i, &fld.ovf) != 0) return SW_MJ_ERR_SYNTAX;
                break;
            }
            fld.raw_len = (size_t)((const char *)r.p - fld.raw);
            (void)klen;
            if (doc->nfields < SW_MJ_MAX_FIELDS) {
                doc->f[doc->nfields++] = fld;
            }
            skip_ws(&r);
            if (r.p >= r.end) return SW_MJ_ERR_SYNTAX;
            if (*r.p == ',') { r.p++; continue; }
            if (*r.p == '}') { r.p++; break; }
            return SW_MJ_ERR_SYNTAX;
        }
    }
    skip_ws(&r);
    if (r.p != r.end) return SW_MJ_ERR_SYNTAX;
    return SW_MJ_OK;
}

const sw_mj_field_t *sw_mj_find(const sw_mj_doc_t *doc, const char *key)
{
    for (size_t i = doc->nfields; i > 0; i--) {
        if (strcmp(doc->f[i - 1].key, key) == 0) {
            return &doc->f[i - 1];
        }
    }
    return NULL;
}
