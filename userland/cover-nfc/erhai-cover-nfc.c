// SPDX-License-Identifier: BSD-2-Clause-Patent
// erhai-cover-nfc: inspect and configure the OnePlus Pad 2 Pro keyboard cover's dynamic NFC tag
// through ErhaiKeyboard's IORegistry properties.
//   erhai-cover-nfc status
//   erhai-cover-nfc watch
//   erhai-cover-nfc on | off
//   erhai-cover-nfc write-uri <uri>
//   erhai-cover-nfc write-text <text> [lang]
//   erhai-cover-nfc write-ndef <hex>
#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOKitLib.h>
#include <ctype.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "../../drivers/board/erhai/keyboard/Ndef.h"

static bool get_bool_prop(io_service_t service, CFStringRef key, bool *out) {
    CFTypeRef v = IORegistryEntryCreateCFProperty(service, key, kCFAllocatorDefault, 0);
    if (!v) return false;
    const bool ok = CFGetTypeID(v) == CFBooleanGetTypeID();
    if (ok) *out = CFBooleanGetValue((CFBooleanRef)v);
    CFRelease(v);
    return ok;
}

static bool get_u64_prop(io_service_t service, CFStringRef key, uint64_t *out) {
    CFTypeRef v = IORegistryEntryCreateCFProperty(service, key, kCFAllocatorDefault, 0);
    if (!v) return false;
    const bool ok = CFGetTypeID(v) == CFNumberGetTypeID() &&
                    CFNumberGetValue((CFNumberRef)v, kCFNumberSInt64Type, (int64_t *)out);
    CFRelease(v);
    return ok;
}

static io_service_t find_keyboard(void) {
    return IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("ErhaiKeyboard"));
}

static void print_status(io_service_t s) {
    bool attached = false, near = false, enabled = false;
    uint64_t taps = 0;
    printf("attached: %s\n", get_bool_prop(s, CFSTR("erhai-keyboard-attached"), &attached) ? (attached ? "true" : "false") : "unknown");
    printf("nfc-near: %s\n", get_bool_prop(s, CFSTR("CoverNfcNear"), &near) ? (near ? "true" : "false") : "unknown");
    if (get_u64_prop(s, CFSTR("CoverNfcTapCount"), &taps)) printf("nfc-taps: %llu\n", (unsigned long long)taps);
    else printf("nfc-taps: unknown\n");
    printf("nfc-enabled: %s\n", get_bool_prop(s, CFSTR("CoverNfcEnabled"), &enabled) ? (enabled ? "true" : "false") : "unknown");
}

static bool g_last_near_known = false;
static bool g_last_near = false;

static void on_interest(void *refcon, io_service_t service, natural_t msg_type, void *msg_arg) {
    (void)refcon;
    (void)msg_type;
    (void)msg_arg;
    bool is_near = false;
    if (!get_bool_prop(service, CFSTR("CoverNfcNear"), &is_near)) return;
    if (g_last_near_known && is_near == g_last_near) return;
    g_last_near_known = true;
    g_last_near = is_near;
    puts(is_near ? "near" : "far");
    fflush(stdout);
}

static int cmd_watch(io_service_t s) {
    IONotificationPortRef port = IONotificationPortCreate(kIOMainPortDefault);
    if (!port) {
        fprintf(stderr, "erhai-cover-nfc: IONotificationPortCreate failed\n");
        return 1;
    }
    CFRunLoopAddSource(CFRunLoopGetCurrent(), IONotificationPortGetRunLoopSource(port), kCFRunLoopDefaultMode);
    io_object_t notif = 0;
    const kern_return_t kr = IOServiceAddInterestNotification(port, s, kIOGeneralInterest, on_interest, NULL, &notif);
    if (kr != KERN_SUCCESS) {
        fprintf(stderr, "erhai-cover-nfc: IOServiceAddInterestNotification failed: %#x\n", kr);
        IONotificationPortDestroy(port);
        return 1;
    }
    on_interest(NULL, s, 0, NULL);
    CFRunLoopRun();
    IOObjectRelease(notif);
    IONotificationPortDestroy(port);
    return 0;
}

static int set_single_prop(io_service_t s, CFStringRef key, CFTypeRef value) {
    const void *keys[] = {key};
    const void *vals[] = {value};
    CFDictionaryRef dict = CFDictionaryCreate(kCFAllocatorDefault, keys, vals, 1,
                                              &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
    if (!dict) {
        fprintf(stderr, "erhai-cover-nfc: CFDictionaryCreate failed\n");
        return 1;
    }
    const kern_return_t kr = IORegistryEntrySetCFProperties(s, dict);
    CFRelease(dict);
    if (kr != KERN_SUCCESS) {
        fprintf(stderr, "erhai-cover-nfc: request failed: %#x\n", kr);
        return 1;
    }
    return 0;
}

static int write_ndef_bytes(io_service_t s, const uint8_t *ndef, size_t n) {
    CFDataRef data = CFDataCreate(kCFAllocatorDefault, ndef, (CFIndex)n);
    if (!data) {
        fprintf(stderr, "erhai-cover-nfc: CFDataCreate failed\n");
        return 1;
    }
    const int rc = set_single_prop(s, CFSTR("CoverNfcNdef"), data);
    CFRelease(data);
    return rc;
}

static int hex_nibble(int c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static size_t parse_hex(const char *hex, uint8_t out[ERHAI_NDEF_MAX_BYTES]) {
    size_t n = 0;
    while (*hex) {
        while (isspace((unsigned char)*hex) || *hex == ':' || *hex == '-') ++hex;
        if (!*hex) break;
        const int hi = hex_nibble((unsigned char)hex[0]);
        const int lo = hex[1] ? hex_nibble((unsigned char)hex[1]) : -1;
        if (hi < 0 || lo < 0 || n >= ERHAI_NDEF_MAX_BYTES) return 0;
        out[n++] = (uint8_t)((hi << 4) | lo);
        hex += 2;
    }
    return n;
}

static void usage(void) {
    fprintf(stderr,
            "usage: erhai-cover-nfc <status|watch|on|off|write-uri <uri>|write-text <text> [lang]|write-ndef <hex>>\n");
}

int main(int argc, char *argv[]) {
    if (argc < 2) {
        usage();
        return 2;
    }
    const char *cmd = argv[1];
    io_service_t s = find_keyboard();
    if (!s) {
        fprintf(stderr, "erhai-cover-nfc: ErhaiKeyboard service not found\n");
        return 1;
    }
    int rc = 2;
    if (strcmp(cmd, "status") == 0 && argc == 2) {
        print_status(s);
        rc = 0;
    } else if (strcmp(cmd, "watch") == 0 && argc == 2) {
        rc = cmd_watch(s);
    } else if ((strcmp(cmd, "on") == 0 || strcmp(cmd, "off") == 0) && argc == 2) {
        rc = set_single_prop(s, CFSTR("CoverNfcEnabled"), strcmp(cmd, "on") == 0 ? kCFBooleanTrue : kCFBooleanFalse);
    } else if (strcmp(cmd, "write-uri") == 0 && argc == 3) {
        uint8_t ndef[ERHAI_NDEF_MAX_BYTES];
        const size_t n = erhai_ndef_encode_uri(ndef, argv[2], strlen(argv[2]));
        if (!n) {
            fprintf(stderr, "erhai-cover-nfc: URI invalid or exceeds %d-byte NDEF limit\n", ERHAI_NDEF_MAX_BYTES);
            rc = 2;
        } else {
            rc = write_ndef_bytes(s, ndef, n);
        }
    } else if (strcmp(cmd, "write-text") == 0 && (argc == 3 || argc == 4)) {
        uint8_t ndef[ERHAI_NDEF_MAX_BYTES];
        const char *lang = argc == 4 ? argv[3] : "en";
        const size_t n = erhai_ndef_encode_text(ndef, argv[2], strlen(argv[2]), lang);
        if (!n) {
            fprintf(stderr, "erhai-cover-nfc: text/lang invalid or exceeds %d-byte NDEF limit\n", ERHAI_NDEF_MAX_BYTES);
            rc = 2;
        } else {
            rc = write_ndef_bytes(s, ndef, n);
        }
    } else if (strcmp(cmd, "write-ndef") == 0 && argc == 3) {
        uint8_t ndef[ERHAI_NDEF_MAX_BYTES];
        const size_t n = parse_hex(argv[2], ndef);
        if (!n || !erhai_ndef_validate(ndef, n)) {
            fprintf(stderr, "erhai-cover-nfc: invalid NDEF hex payload\n");
            rc = 2;
        } else {
            rc = write_ndef_bytes(s, ndef, n);
        }
    } else {
        usage();
        rc = 2;
    }
    IOObjectRelease(s);
    return rc;
}
