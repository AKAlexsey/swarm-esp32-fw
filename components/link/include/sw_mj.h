/* Minimal strict JSON reader for one control line.
 *
 * Validates the whole text (RFC 8259 grammar, UTF-8 strings, nesting <= SW_MJ_MAX_DEPTH) and
 * keeps the TOP-LEVEL members of an object. Nested arrays/objects are validated and skipped.
 * Strings are stored unescaped and NUL-terminated in an internal pool. \u0000 and lone
 * surrogates are rejected (they cannot be represented in a C string / valid UTF-8).
 * Duplicate keys: sw_mj_find() returns the LAST occurrence.
 * Pure C, no ESP-IDF dependency. */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SW_MJ_MAX_FIELDS 32
#define SW_MJ_POOL       520
#define SW_MJ_MAX_DEPTH  8

typedef enum {
    SW_MJ_STR = 1,
    SW_MJ_INT,   /* integer literal (no fraction / exponent) */
    SW_MJ_NUM,   /* any other number */
    SW_MJ_BOOL,
    SW_MJ_NULL,
    SW_MJ_ARR,
    SW_MJ_OBJ,
} sw_mj_type_t;

typedef struct {
    const char  *key;   /* NUL-terminated, unescaped */
    sw_mj_type_t type;
    int64_t      i;     /* SW_MJ_INT: value, saturated to INT64_MIN/MAX when ovf */
    bool         ovf;   /* integer did not fit in int64 */
    bool         b;     /* SW_MJ_BOOL */
    const char  *s;     /* SW_MJ_STR: NUL-terminated, unescaped */
    size_t       slen;
    const char  *raw;    /* exact serialized value in the input; valid while that input lives */
    size_t       raw_len;
} sw_mj_field_t;

typedef struct {
    size_t        nfields;     /* members beyond SW_MJ_MAX_FIELDS are validated but not kept */
    sw_mj_field_t f[SW_MJ_MAX_FIELDS];
    char          pool[SW_MJ_POOL];
    size_t        pool_used;
} sw_mj_doc_t;

typedef enum {
    SW_MJ_OK = 0,
    SW_MJ_ERR_SYNTAX,      /* not valid JSON (or too deep / bad UTF-8 / bad escape) */
    SW_MJ_ERR_NOT_OBJECT,  /* first token is not '{' */
} sw_mj_err_t;

sw_mj_err_t sw_mj_parse(sw_mj_doc_t *doc, const char *text, size_t len);
const sw_mj_field_t *sw_mj_find(const sw_mj_doc_t *doc, const char *key);

#ifdef __cplusplus
}
#endif
