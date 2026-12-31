// SPDX-License-Identifier: BSD-2-Clause-Patent
// Control policy for ErhaiKeyboard's cover NFC properties ("CoverNfcEnabled" boolean and
// "CoverNfcNdef" validated NDEF message). Restricted to root until RFC #1244 settles whether
// console users may also modify externally readable cover NFC state.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include "Ndef.h"
#include "../../../common/privilege/CallerPrivilege.h"

namespace erhaiwire {
struct NfcControlRequest {
    unsigned keyCount = 0;
    bool hasEnable = false, enableIsBool = false, enableValue = false;
    bool hasNdef = false, ndefIsData = false;
    const uint8_t *ndefBytes = nullptr;
    size_t ndefLength = 0;
};

enum class NfcControlAnswer { ApplySwitch, ApplyNdef, BadArgument, NotPrivileged };

inline NfcControlAnswer judgeNfcControl(const NfcControlRequest &r, CallerPrivilege who) {
    if (r.keyCount != 1 || (r.hasEnable == r.hasNdef)) return NfcControlAnswer::BadArgument;
    if (who != CallerPrivilege::Root) return NfcControlAnswer::NotPrivileged;
    if (r.hasEnable) return r.enableIsBool ? NfcControlAnswer::ApplySwitch : NfcControlAnswer::BadArgument;
    if (!r.ndefIsData || !erhai_ndef_validate(r.ndefBytes, r.ndefLength)) return NfcControlAnswer::BadArgument;
    return NfcControlAnswer::ApplyNdef;
}
}
