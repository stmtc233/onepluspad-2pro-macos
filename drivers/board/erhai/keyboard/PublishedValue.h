// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
namespace erhaiwire {
// Tracks the last value published to IORegistry so unchanged periodic snapshots skip setProperty/removeProperty.
template<class T>
struct Published {
    bool valid = false;
    T value{};
    bool update(const T &next) {
        if (valid && value == next) return false;
        value = next;
        valid = true;
        return true;
    }
    void reset() { valid = false; }
};
}
