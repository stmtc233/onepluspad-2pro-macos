// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests for cover NFC protocol events/replies, max-size Pogo frame emit/parse round-trip,
// strict NDEF validation/encoding (with full byte-for-byte assertions), and NfcControl.h policy.
#include "../PogoProtocol.h"
#include "../NfcControl.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

static void check_uri(const char *uri, uint8_t code, const char *suffix) {
    uint8_t got[ERHAI_NDEF_MAX_BYTES]{};
    const size_t slen = strlen(suffix);
    const size_t n = erhai_ndef_encode_uri(got, uri, strlen(uri));
    std::vector<uint8_t> want = {0xd1, 0x01, uint8_t(1 + slen), 'U', code};
    want.insert(want.end(), suffix, suffix + slen);
    assert(n == want.size());
    assert(memcmp(got, want.data(), n) == 0);
    assert(erhai_ndef_validate(got, n));
}

int main() {
    MockTask root{0, 501, true}, console{501, 501, true}, other{502, 501, true};

    // 0x2f NFC presence events require >= 4 bytes (vendor pogo_keyboard_core.c:561,636-645).
    const uint8_t nearEvt[] = {0x07, 0xe0, 0x00, 0x00};
    const uint8_t farEvt[] = {0x08, 0xe1, 0xe1, 0xe1};
    const uint8_t syncEvt[] = {0x01, 0x02, 0x02, 0x00};
    const uint8_t truncNear2[] = {0x07, 0xe0};
    const uint8_t truncFar3[] = {0x08, 0xe1, 0xe1};
    const uint8_t badNear[] = {0x07, 0xe1, 0x00, 0x00};
    assert(erhaiwire::nfcEvent(nearEvt, sizeof(nearEvt)) == 1);
    assert(erhaiwire::nfcEvent(farEvt, sizeof(farEvt)) == 0);
    assert(erhaiwire::nfcEvent(syncEvt, sizeof(syncEvt)) == -1);
    assert(erhaiwire::nfcEvent(truncNear2, sizeof(truncNear2)) == -1);
    assert(erhaiwire::nfcEvent(truncFar3, sizeof(truncFar3)) == -1);
    assert(erhaiwire::nfcEvent(badNear, sizeof(badNear)) == -1);

    // 0x3b NFC switch (0x06) and NDEF write (0x10) replies must be exact 3-byte frames.
    const uint8_t swOk[] = {0x06, 0x01, 0x01};
    const uint8_t swFail[] = {0x06, 0x01, 0x00};
    const uint8_t swTrail[] = {0x06, 0x01, 0x01, 0x00};
    const uint8_t wrOk[] = {0x10, 0x01, 0x01};
    const uint8_t wrFail[] = {0x10, 0x01, 0x00};
    const uint8_t wrTrail[] = {0x10, 0x01, 0x01, 0x99};
    const uint8_t shortAck[] = {0x10, 0x01};
    assert(erhaiwire::nfcSwitchAck(swOk, sizeof(swOk)) == 1);
    assert(erhaiwire::nfcSwitchAck(swFail, sizeof(swFail)) == 0);
    assert(erhaiwire::nfcSwitchAck(swTrail, sizeof(swTrail)) == -1);
    assert(erhaiwire::nfcSwitchAck(wrOk, sizeof(wrOk)) == -1);
    assert(erhaiwire::nfcWriteAck(wrOk, sizeof(wrOk)) == 1);
    assert(erhaiwire::nfcWriteAck(wrFail, sizeof(wrFail)) == 0);
    assert(erhaiwire::nfcWriteAck(wrTrail, sizeof(wrTrail)) == -1);
    assert(erhaiwire::nfcWriteAck(shortAck, sizeof(shortAck)) == -1);
    assert(erhaiwire::nfcWriteAck(swOk, sizeof(swOk)) == -1);

    // RTD-URI prefix compression with full byte-for-byte assertions.
    check_uri("http://www.example.org/1", 0x01, "example.org/1");
    check_uri("https://www.example.com/a", 0x02, "example.com/a");
    check_uri("http://example.org", 0x03, "example.org");
    check_uri("https://example.org/b", 0x04, "example.org/b");
    check_uri("tel:+1234567890", 0x05, "+1234567890");
    check_uri("mailto:test@example.org", 0x06, "test@example.org");
    check_uri("custom://scheme/path", 0x00, "custom://scheme/path");
    uint8_t ndef[ERHAI_NDEF_MAX_BYTES]{};
    assert(erhai_ndef_encode_uri(ndef, "", 0) == 0);
    assert(erhai_ndef_encode_uri(ndef, "\xff", 1) == 0);

    // RTD-Text encoding with full byte-for-byte assertion and UTF-8/lang checks.
    const uint8_t wantText[] = {0xd1, 0x01, 0x08, 'T', 2, 'e', 'n', 'h', 'e', 'l', 'l', 'o'};
    size_t n = erhai_ndef_encode_text(ndef, "hello", 5, "en");
    assert(n == sizeof(wantText));
    assert(memcmp(ndef, wantText, n) == 0);
    assert(erhai_ndef_validate(ndef, n));
    assert(erhai_ndef_encode_text(ndef, "hello", 5, nullptr) == 0);
    assert(erhai_ndef_encode_text(ndef, "hello", 5, "") == 0);
    assert(erhai_ndef_encode_text(ndef, "hello", 5, "!") == 0);
    assert(erhai_ndef_encode_text(ndef, "hello", 5, "-en") == 0);
    assert(erhai_ndef_encode_text(ndef, "hello", 5, "en-") == 0);
    std::string longLang(64, 'a');
    assert(erhai_ndef_encode_text(ndef, "hello", 5, longLang.c_str()) == 0);
    assert(erhai_ndef_encode_text(ndef, "\xff", 1, "en") == 0);
    assert(erhai_ndef_encode_text(ndef, "\xc0\xaf", 2, "en") == 0); // overlong UTF-8
    assert(erhai_ndef_encode_text(ndef, "\xed\xa0\x80", 3, "en") == 0); // UTF-16 surrogate
    assert(erhai_ndef_encode_text(ndef, "\xf4\x90\x80\x80", 4, "en") == 0); // > U+10FFFF

    // Multi-record chain, IL=1 ID field, SR=0 32-bit length, and Empty records (with/without zero ID length).
    const uint8_t multi[] = {
        0x91, 0x01, 0x02, 'U', 0x04, 'a',
        0x59, 0x01, 0x02, 0x01, 'T', 'i', 0x01, 'x'
    };
    assert(erhai_ndef_validate(multi, sizeof(multi)));
    const uint8_t longRec[] = {0xc1, 0x01, 0x00, 0x00, 0x00, 0x02, 'U', 0x04, 'b'};
    assert(erhai_ndef_validate(longRec, sizeof(longRec)));
    const uint8_t emptyRec[] = {0xd0, 0x00, 0x00};
    assert(erhai_ndef_validate(emptyRec, sizeof(emptyRec)));
    const uint8_t emptyIlZero[] = {0xd8, 0x00, 0x00, 0x00};
    assert(erhai_ndef_validate(emptyIlZero, sizeof(emptyIlZero)));

    // Negative NDEF validation cases (including NDEF 1.0 §3.2.6 TNF/type rules).
    assert(!erhai_ndef_validate(nullptr, 1));
    assert(!erhai_ndef_validate(ndef, 0));
    const uint8_t noMb[] = {0x51, 0x01, 0x01, 'U', 0x00};
    const uint8_t dupMb[] = {0x91, 0x01, 0x01, 'U', 0x00, 0xd1, 0x01, 0x01, 'U', 0x00};
    const uint8_t noMe[] = {0x91, 0x01, 0x01, 'U', 0x00};
    const uint8_t trailing[] = {0xd1, 0x01, 0x01, 'U', 0x00, 0xaa};
    const uint8_t truncated[] = {0xd1, 0x01, 0x05, 'U', 0x00, 'a'};
    const uint8_t chunked[] = {0xf1, 0x01, 0x01, 'U', 0x00};
    const uint8_t tnfReserved[] = {0xd7, 0x01, 0x01, 'U', 0x00};
    const uint8_t tnfUnchanged[] = {0xd6, 0x00, 0x00};
    const uint8_t tnfUnknownWithType[] = {0xd5, 0x01, 0x00, 'X'};
    const uint8_t tnfRtdNoType[] = {0xd1, 0x00, 0x00};
    const uint8_t badEmpty[] = {0xd0, 0x00, 0x01, 'x'};
    const uint8_t badEmptyIl[] = {0xd8, 0x00, 0x00, 0x01, 'i'};
    const uint8_t hugeLen[] = {0xc1, 0x01, 0xff, 0xff, 0xff, 0xff, 'U'};
    const uint8_t truncLongHdr[] = {0xc1, 0x01, 0x00, 0x00};
    const uint8_t truncIl[] = {0xd9, 0x01, 0x00};
    assert(!erhai_ndef_validate(noMb, sizeof(noMb)));
    assert(!erhai_ndef_validate(dupMb, sizeof(dupMb)));
    assert(!erhai_ndef_validate(noMe, sizeof(noMe)));
    assert(!erhai_ndef_validate(trailing, sizeof(trailing)));
    assert(!erhai_ndef_validate(truncated, sizeof(truncated)));
    assert(!erhai_ndef_validate(chunked, sizeof(chunked)));
    assert(!erhai_ndef_validate(tnfReserved, sizeof(tnfReserved)));
    assert(!erhai_ndef_validate(tnfUnchanged, sizeof(tnfUnchanged)));
    assert(!erhai_ndef_validate(tnfUnknownWithType, sizeof(tnfUnknownWithType)));
    assert(!erhai_ndef_validate(tnfRtdNoType, sizeof(tnfRtdNoType)));
    assert(!erhai_ndef_validate(badEmpty, sizeof(badEmpty)));
    assert(!erhai_ndef_validate(badEmptyIl, sizeof(badEmptyIl)));
    assert(!erhai_ndef_validate(hugeLen, sizeof(hugeLen)));
    assert(!erhai_ndef_validate(truncLongHdr, sizeof(truncLongHdr)));
    assert(!erhai_ndef_validate(truncIl, sizeof(truncIl)));

    // Exact maximum size: 248-byte NDEF accepted, structurally valid 249-byte NDEF rejected.
    std::string maxSuffix(ERHAI_NDEF_MAX_BYTES - 5, 'a');
    n = erhai_ndef_encode_uri(ndef, maxSuffix.c_str(), maxSuffix.size());
    assert(n == ERHAI_NDEF_MAX_BYTES && erhai_ndef_validate(ndef, n));
    std::vector<uint8_t> valid249 = {0xd1, 0x01, 245, 'U', 0x00};
    valid249.insert(valid249.end(), 244, 'a');
    assert(valid249.size() == ERHAI_NDEF_MAX_BYTES + 1);
    assert(!erhai_ndef_validate(valid249.data(), valid249.size()));
    std::string overUri(ERHAI_NDEF_MAX_BYTES - 4, 'a');
    assert(erhai_ndef_encode_uri(ndef, overUri.c_str(), overUri.size()) == 0);

    // 0x3a/0x10 payload builder must copy the entire NDEF body verbatim.
    uint8_t payload[ERHAI_NFC_WRITE_MAX_PAYLOAD]{};
    const unsigned payloadLen = erhai_nfc_build_write_payload(payload, ndef, n);
    assert(payloadLen == 253);
    assert(payload[0] == 0x10 && payload[1] == 251 && payload[2] == 0x03 && payload[3] == 248);
    assert(memcmp(payload + 4, ndef, n) == 0);
    assert(payload[252] == 0xfe);

    // Exact wire framing boundary: kMaxPayload (255) into kMaxWire (275) succeeds; 274 and 256 fail.
    uint8_t wire[erhaiwire::kMaxWire]{};
    uint16_t crc = 0;
    const unsigned wireLen = erhaiwire::emit(wire, 0x3a, payload, payloadLen, crc);
    assert(wireLen == 273);
    erhaiwire::Parser parser{};
    unsigned frames = 0;
    for (unsigned i = 0; i < wireLen; ++i)
        if (parser.push(wire[i])) ++frames;
    assert(frames == 1 && parser.crcErrors == 0 && parser.badTail == 0);
    assert(parser.frame[1] == erhaiwire::host && parser.frame[2] == erhaiwire::cover);
    assert(parser.frame[3] == 0x3a && parser.frame[4] == 253);
    assert(memcmp(parser.frame + 5, payload, payloadLen) == 0);

    uint8_t maxPayload[erhaiwire::kMaxPayload]{};
    memset(maxPayload, 0x5a, sizeof(maxPayload));
    assert(erhaiwire::emit(wire, 0x3a, maxPayload, sizeof(maxPayload), crc) == erhaiwire::kMaxWire);
    uint8_t shortWire[erhaiwire::kMaxWire - 1]{};
    assert(erhaiwire::emit(shortWire, 0x3a, maxPayload, sizeof(maxPayload), crc) == 0);
    uint8_t tiny[32]{};
    assert(erhaiwire::emit(tiny, 0x3a, payload, payloadLen, crc) == 0);
    uint8_t oversize[erhaiwire::kMaxPayload + 1]{};
    assert(erhaiwire::emit(wire, 0x3a, oversize, sizeof(oversize), crc) == 0);

    // Switch payload builder.
    uint8_t sw[ERHAI_NFC_SWITCH_PAYLOAD_LEN]{};
    assert(erhai_nfc_build_switch_payload(sw, true) == 3 && sw[0] == 0x06 && sw[1] == 1 && sw[2] == 1);
    assert(erhai_nfc_build_switch_payload(sw, false) == 3 && sw[0] == 0x06 && sw[1] == 1 && sw[2] == 0);

    // NfcControl.h policy: root-only until RFC #1244 resolves console-user authorization.
    erhaiwire::NfcControlRequest req{};
    req.keyCount = 1;
    req.hasEnable = true;
    req.enableIsBool = true;
    req.enableValue = true;
    assert(erhaiwire::judgeNfcControl(req, callerPrivilege(&other)) == erhaiwire::NfcControlAnswer::NotPrivileged);
    assert(erhaiwire::judgeNfcControl(req, callerPrivilege(&console)) == erhaiwire::NfcControlAnswer::NotPrivileged);
    assert(erhaiwire::judgeNfcControl(req, callerPrivilege(&root)) == erhaiwire::NfcControlAnswer::ApplySwitch);
    req.enableIsBool = false;
    assert(erhaiwire::judgeNfcControl(req, callerPrivilege(&root)) == erhaiwire::NfcControlAnswer::BadArgument);
    req.enableIsBool = true;
    req.keyCount = 2;
    assert(erhaiwire::judgeNfcControl(req, callerPrivilege(&root)) == erhaiwire::NfcControlAnswer::BadArgument);

    erhaiwire::NfcControlRequest ndefReq{};
    ndefReq.keyCount = 1;
    ndefReq.hasNdef = true;
    ndefReq.ndefIsData = true;
    ndefReq.ndefBytes = ndef;
    ndefReq.ndefLength = n;
    assert(erhaiwire::judgeNfcControl(ndefReq, callerPrivilege(&other)) == erhaiwire::NfcControlAnswer::NotPrivileged);
    assert(erhaiwire::judgeNfcControl(ndefReq, callerPrivilege(&console)) == erhaiwire::NfcControlAnswer::NotPrivileged);
    assert(erhaiwire::judgeNfcControl(ndefReq, callerPrivilege(&root)) == erhaiwire::NfcControlAnswer::ApplyNdef);
    ndefReq.ndefIsData = false;
    assert(erhaiwire::judgeNfcControl(ndefReq, callerPrivilege(&root)) == erhaiwire::NfcControlAnswer::BadArgument);
    ndefReq.ndefIsData = true;
    ndefReq.ndefBytes = trailing;
    ndefReq.ndefLength = sizeof(trailing);
    assert(erhaiwire::judgeNfcControl(ndefReq, callerPrivilege(&root)) == erhaiwire::NfcControlAnswer::BadArgument);

    erhaiwire::NfcControlRequest bothReq{};
    bothReq.keyCount = 1; // isolate exclusive-presence check from keyCount != 1
    bothReq.hasEnable = bothReq.hasNdef = true;
    assert(erhaiwire::judgeNfcControl(bothReq, callerPrivilege(&root)) == erhaiwire::NfcControlAnswer::BadArgument);

    puts("keyboard nfc PASS");
}
