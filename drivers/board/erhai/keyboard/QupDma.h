// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>
#include "PogoProtocol.h"
class IOService;
namespace erhaikbdma {
// One 4 KB IOVA page in the wrapper's own stage-1 domain. RX and TX keep disjoint cache lines (2048 + 275 <= 4096).
constexpr unsigned rxBus=0x40000000, rxSize=2048, txBus=rxBus+rxSize, txSize=erhaiwire::kMaxWire;
bool prepare(IOService *owner);
void armRx();
void fetchRx(uint8_t *out,unsigned n);
void putTx(const uint8_t *data,unsigned n);
void publishFault(IOService *owner);
}
