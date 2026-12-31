// SPDX-License-Identifier: BSD-2-Clause-Patent
// Pure C11/C++17 NFC Forum NDEF validation, Type 2/4 TLV framing for the cover's
// volatile 0x3a/0x10 command, and RTD-URI / RTD-Text encoders.
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

// Cover firmware 0x41aee4 checks inner_len < 0xfc (<= 251 bytes) for
// [0x03, ndef_len, <NDEF...>, 0xFE]; 251 - 3 = 248 bytes of NDEF message.
enum {
    ERHAI_NDEF_MAX_BYTES = 248,
    ERHAI_NFC_WRITE_MAX_PAYLOAD = 2 + 3 + ERHAI_NDEF_MAX_BYTES, // 253
    ERHAI_NFC_SWITCH_PAYLOAD_LEN = 3,
};

// RFC 3629 UTF-8 structural check (rejects overlongs, surrogates, and > U+10FFFF).
static inline bool erhai_utf8_valid(const uint8_t *s, size_t len) {
    size_t i = 0;
    while (i < len) {
        const uint8_t b0 = s[i];
        if (b0 <= 0x7fu) {
            ++i;
        } else if (b0 >= 0xc2u && b0 <= 0xdfu) {
            if (len - i < 2 || (s[i + 1] & 0xc0u) != 0x80u) return false;
            i += 2;
        } else if (b0 >= 0xe0u && b0 <= 0xefu) {
            if (len - i < 3 || (s[i + 1] & 0xc0u) != 0x80u || (s[i + 2] & 0xc0u) != 0x80u) return false;
            if (b0 == 0xe0u && s[i + 1] < 0xa0u) return false; // overlong
            if (b0 == 0xedu && s[i + 1] >= 0xa0u) return false; // surrogate
            i += 3;
        } else if (b0 >= 0xf0u && b0 <= 0xf4u) {
            if (len - i < 4 || (s[i + 1] & 0xc0u) != 0x80u || (s[i + 2] & 0xc0u) != 0x80u ||
                (s[i + 3] & 0xc0u) != 0x80u)
                return false;
            if (b0 == 0xf0u && s[i + 1] < 0x90u) return false; // overlong
            if (b0 == 0xf4u && s[i + 1] > 0x8fu) return false; // > U+10FFFF
            i += 4;
        } else {
            return false;
        }
    }
    return true;
}

static inline bool erhai_ndef_lang_valid(const char *lang, size_t len) {
    if (!lang || len == 0 || len > 63 || lang[0] == '-' || lang[len - 1] == '-') return false;
    for (size_t i = 0; i < len; ++i) {
        const unsigned char c = (unsigned char)lang[i];
        const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                        (c >= '0' && c <= '9') || c == '-';
        if (!ok) return false;
    }
    return true;
}

// Strictly validates an unchunked NFC Forum NDEF message chain (<= ERHAI_NDEF_MAX_BYTES).
static inline bool erhai_ndef_validate(const uint8_t *data, size_t len) {
    if (!data || len == 0 || len > ERHAI_NDEF_MAX_BYTES) return false;
    size_t pos = 0;
    bool first = true;
    bool saw_me = false;
    while (pos < len) {
        if (len - pos < 3) return false;
        const uint8_t flags = data[pos++];
        const bool mb = (flags & 0x80u) != 0;
        const bool me = (flags & 0x40u) != 0;
        const bool cf = (flags & 0x20u) != 0;
        const bool sr = (flags & 0x10u) != 0;
        const bool il = (flags & 0x08u) != 0;
        const uint8_t tnf = (uint8_t)(flags & 0x07u);
        if (first != mb || cf || tnf == 0x06u || tnf == 0x07u) return false;
        first = false;
        const uint8_t type_len = data[pos++];
        uint32_t payload_len = 0;
        if (sr) {
            payload_len = data[pos++];
        } else {
            if (len - pos < 4) return false;
            payload_len = ((uint32_t)data[pos] << 24) |
                          ((uint32_t)data[pos + 1] << 16) |
                          ((uint32_t)data[pos + 2] << 8) |
                          (uint32_t)data[pos + 3];
            pos += 4;
        }
        uint8_t id_len = 0;
        if (il) {
            if (len - pos < 1) return false;
            id_len = data[pos++];
        }
        // NDEF 1.0 §3.2.6: Empty has no type/ID/payload; Unknown has no type; typed TNFs require a type.
        if (tnf == 0x00u && (type_len != 0 || id_len != 0 || payload_len != 0)) return false;
        if (tnf == 0x05u && type_len != 0) return false;
        if (tnf >= 0x01u && tnf <= 0x04u && type_len == 0) return false;
        if ((size_t)type_len > len - pos) return false;
        pos += type_len;
        if ((size_t)id_len > len - pos) return false;
        pos += id_len;
        if ((size_t)payload_len > len - pos) return false;
        pos += payload_len;
        if (me) {
            saw_me = true;
            break;
        }
    }
    return saw_me && pos == len;
}

// Encodes a UTF-8 URI into a single short-record RTD-URI NDEF message with NFC Forum prefix compression.
// Returns the written byte count, or 0 if invalid or exceeding ERHAI_NDEF_MAX_BYTES.
static inline size_t erhai_ndef_encode_uri(uint8_t out[ERHAI_NDEF_MAX_BYTES], const char *uri, size_t uri_len) {
    static const struct {
        uint8_t code;
        const char *prefix;
        size_t len;
    } kPrefixes[] = {
        {0x01, "http://www.", 11},
        {0x02, "https://www.", 12},
        {0x03, "http://", 7},
        {0x04, "https://", 8},
        {0x05, "tel:", 4},
        {0x06, "mailto:", 7},
    };
    if (!out || !uri || uri_len == 0 || !erhai_utf8_valid((const uint8_t *)uri, uri_len)) return 0;
    uint8_t code = 0x00;
    size_t skip = 0;
    for (size_t i = 0; i < sizeof(kPrefixes) / sizeof(kPrefixes[0]); ++i) {
        if (uri_len >= kPrefixes[i].len && memcmp(uri, kPrefixes[i].prefix, kPrefixes[i].len) == 0) {
            code = kPrefixes[i].code;
            skip = kPrefixes[i].len;
            break;
        }
    }
    const size_t suffix_len = uri_len - skip;
    if (suffix_len > ERHAI_NDEF_MAX_BYTES - 5) return 0;
    out[0] = 0xd1; // MB=1, ME=1, CF=0, SR=1, IL=0, TNF=0x01 (well-known)
    out[1] = 0x01;
    out[2] = (uint8_t)(1 + suffix_len);
    out[3] = 'U';
    out[4] = code;
    if (suffix_len) memcpy(out + 5, uri + skip, suffix_len);
    return 5 + suffix_len;
}

// Encodes UTF-8 text into a single short-record RTD-Text NDEF message.
// Requires a non-null ASCII BCP-47 language tag (1..63 bytes) and valid UTF-8 text.
static inline size_t erhai_ndef_encode_text(uint8_t out[ERHAI_NDEF_MAX_BYTES], const char *text, size_t text_len,
                                            const char *lang) {
    if (!out || !text || !lang) return 0;
    const size_t lang_len = strlen(lang);
    if (!erhai_ndef_lang_valid(lang, lang_len) || !erhai_utf8_valid((const uint8_t *)text, text_len)) return 0;
    if (text_len > ERHAI_NDEF_MAX_BYTES - 5 - lang_len) return 0;
    out[0] = 0xd1;
    out[1] = 0x01;
    out[2] = (uint8_t)(1 + lang_len + text_len);
    out[3] = 'T';
    out[4] = (uint8_t)lang_len; // bit 7 = 0 -> UTF-8
    memcpy(out + 5, lang, lang_len);
    if (text_len) memcpy(out + 5 + lang_len, text, text_len);
    return 5 + lang_len + text_len;
}

// Builds the Pogo 0x3a/0x10 volatile SRAM NDEF write payload from an already-validated NDEF message:
// [0x10, ndef_len + 3, 0x03, ndef_len, <NDEF...>, 0xFE].
static inline unsigned erhai_nfc_build_write_payload(uint8_t out[ERHAI_NFC_WRITE_MAX_PAYLOAD],
                                                     const uint8_t *ndef, size_t ndef_len) {
    if (!out || !ndef || ndef_len == 0 || ndef_len > ERHAI_NDEF_MAX_BYTES) return 0;
    const size_t inner_len = ndef_len + 3;
    out[0] = 0x10;
    out[1] = (uint8_t)inner_len;
    out[2] = 0x03;
    out[3] = (uint8_t)ndef_len;
    memcpy(out + 4, ndef, ndef_len);
    out[4 + ndef_len] = 0xfe;
    return (unsigned)(inner_len + 2);
}

// Builds the Pogo 0x3a/0x06 NFC enable/disable payload: [0x06, 0x01, enable].
static inline unsigned erhai_nfc_build_switch_payload(uint8_t out[ERHAI_NFC_SWITCH_PAYLOAD_LEN], bool enable) {
    out[0] = 0x06;
    out[1] = 0x01;
    out[2] = enable ? 1u : 0u;
    return ERHAI_NFC_SWITCH_PAYLOAD_LEN;
}

#ifdef __cplusplus
}
#endif
