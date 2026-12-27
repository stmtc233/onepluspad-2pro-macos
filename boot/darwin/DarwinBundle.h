// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#ifndef DARWIN_IDENTITY_HOST_TEST
#include <Uefi.h>
#endif

struct mailbox;
struct boot_bundle;

enum {
    DARWIN_IDENTITY_V2_BYTES = 64,
    DARWIN_SERIAL_LEN = 10,
    DARWIN_MLB_LEN = 17,
    DARWIN_ROM_LEN = 6,
    DARWIN_ADT_EXTRA_BYTES = 8192,
    // XNU pexpert/pexpert/arm64/boot.h kBootVideoDepth*; pexpert/pexpert/pexpert.h knows no scale above kPEScaleFactor2x.
    DARWIN_VIDEO_DEPTH_MASK = 0xFFU,
    DARWIN_VIDEO_SCALE_SHIFT = 16U,
    DARWIN_VIDEO_SCALE_MAX = 2U,
};

// Packs framebuffer bit depth and UI scale into Boot_Video.v_depth (scale stored as display_scale - 1).
UINT64 darwin_boot_video_depth(UINT32 depth_bits, UINT32 display_scale);

enum {
    // Progress meter range matches XNU osfmk/console/video_console.c kProgressMeterMax (kernel owns 0..512).
    DARWIN_PROGRESS_MAX = 1024U,
    DARWIN_PROGRESS_READ_END = 130U,
    DARWIN_PROGRESS_KC_END = 145U,
    DARWIN_PROGRESS_UEFI_END = 154U,
    // Geometry matches XNU osfmk/console/video_console.c and macOS Installer Progress.app (1x dimensions).
    DARWIN_PBAR_WIDTH_1X = 234U,
    DARWIN_PBAR_HEIGHT_1X = 18U,
    DARWIN_PBAR_TRACK_TOP_1X = 6U,
    DARWIN_PBAR_TRACK_H_1X = 6U,
    DARWIN_PBAR_Y_PCT = 94U,
    DARWIN_PBAR_Y_OFFSET_1X = 34U,
    DARWIN_SPLASH_HDR_BYTES = 16U,
    DARWIN_SPLASH_VERSION = 1U,
    DARWIN_SPLASH_MAX_DIM = 512U,
    DARWIN_SPLASH_MAX_RLE = 262144U,
};

typedef struct {
    UINT32 BarX;
    UINT32 BarY;
    UINT32 BarW;
    UINT32 BarH;
    UINT32 TrackY;
    UINT32 TrackH;
    UINT32 Scale;
} DARWIN_PROGRESS_LAYOUT;

// Optional EFI/DARWIN/SPLASH.BIN header: "DSPL" magic, u16 LE version (1), u16 LE width/height,
// u16 LE reserved (0), u32 LE RLE byte length, followed by 2-bit RLE bytes ((run - 1) << 2 | alpha2).
typedef struct {
    UINT16 Width;
    UINT16 Height;
    UINT32 RleBytes;
    const UINT8 *Rle;
} DARWIN_SPLASH_INFO;

BOOLEAN darwin_progress_compute_layout(UINT32 screen_w, UINT32 screen_h, UINT32 scale,
                                       DARWIN_PROGRESS_LAYOUT *out);
UINT32 darwin_progress_fill_px(UINT32 bar_w, UINT32 value_1024);
UINT32 darwin_progress_scale_read(UINT64 done, UINT64 total, UINT32 max_val);
BOOLEAN darwin_progress_render_bar_bgra(const DARWIN_PROGRESS_LAYOUT *layout,
                                        UINT32 value_1024, UINT32 *bgra_out, UINTN pixel_cap);
const CHAR8 *darwin_splash_parse(const UINT8 *data, UINTN bytes, DARWIN_SPLASH_INFO *out);
BOOLEAN darwin_splash_decode_bgra(const DARWIN_SPLASH_INFO *info, UINT32 *bgra_out, UINTN pixel_cap);

// This tablet's identity from EFI/DARWIN/IDENTITY.BIN (v2 layout in DarwinBundle.c). Present is FALSE when the file is
// missing or invalid; the device tree then keeps the build's placeholders.
typedef struct {
    BOOLEAN Present;
    UINT8 Ecid[8];      // /chosen/unique-chip-id
    UINT8 WifiMac[6];   // /chosen/mac-address-wifi0 and NVRAM ROM
    CHAR8 Serial[11];   // ADT root /serial-number (NUL-terminated)
    CHAR8 Mlb[18];      // ADT root /mlb-serial-number and NVRAM MLB (NUL-terminated)
} DEVICE_IDENTITY;

// Validates a 64-byte v2 IDENTITY.BIN record into out; returns NULL on success or a short reason string.
const CHAR8 *darwin_identity_parse(const UINT8 *data, UINTN bytes, DEVICE_IDENTITY *out);

// Parses an Apple Silicon V3 NVRAM image (/chosen/nvram-proxy-data), routes the key by GUID and
// IONVRAMSystemVariableList, replaces an existing variable or appends a new one with IEEE CRC-32, and fills the free
// tail with 0xFF. Leaves nv untouched on failure.
BOOLEAN darwin_nvram_set_var(UINT8 *nv, UINTN sz, const CHAR8 *name, const UINT8 *val, UINTN vlen);

// Inserts or replaces a property on ADT root (/). Leaves the tree untouched on failure.
BOOLEAN darwin_adt_set_root_property(UINT8 *tree, UINTN *tlen, UINTN cap,
                                     const CHAR8 *key, const UINT8 *val, UINTN vlen);

// Inserts or replaces a property on ADT /chosen. Leaves the tree untouched on failure.
BOOLEAN darwin_adt_set_chosen_property(UINT8 *tree, UINTN *tlen, UINTN cap,
                                       const CHAR8 *key, const UINT8 *val, UINTN vlen);

#ifndef DARWIN_IDENTITY_HOST_TEST
// Feeds the Gunyah watchdog: EFI_SUCCESS when the hypervisor accepted it.
EFI_STATUS DarwinPingWatchdog(VOID);

#define DARWIN_PREV_BUNDLE_PATH L"\\EFI\\DARWIN\\BOOT.PREV.BIN"
#define DARWIN_SPLASH_PATH L"\\EFI\\DARWIN\\SPLASH.BIN"

typedef VOID (*DARWIN_PROGRESS_FN)(VOID *Ctx, UINT64 Done, UINT64 Total);

// Reads only EFI/DARWIN/IDENTITY.BIN from a FAT volume (used when booting an embedded RAM bundle with an ESP).
VOID DarwinReadIdentity(struct mailbox *Box, EFI_HANDLE VolumeHandle, DEVICE_IDENTITY *Identity);

// Reads optional EFI/DARWIN/SPLASH.BIN into a pool buffer; returns FALSE silently when absent or unreadable.
BOOLEAN DarwinReadSplash(EFI_HANDLE VolumeHandle, VOID **OutBuf, UINTN *OutSize);

// Reads BundlePath (EFI/DARWIN/BOOT.BIN when NULL or empty) and the identity from the volume into allocated pages.
// ProgressFn is called after each chunk.
EFI_STATUS DarwinReadBundle(
    struct mailbox *Box,
    EFI_HANDLE VolumeHandle,
    CONST CHAR16 *BundlePath,
    const struct boot_bundle **Out,
    UINTN *OutPages,
    DEVICE_IDENTITY *Identity,
    DARWIN_PROGRESS_FN ProgressFn,
    VOID *ProgressCtx);
#endif
