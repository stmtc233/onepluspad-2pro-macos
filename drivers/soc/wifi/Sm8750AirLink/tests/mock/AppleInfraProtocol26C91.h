// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host stand-in for the generated 26C91 header: the base-class members Sm8750AirLinkInfra uses.
#pragma once

#include <cstdint>
#include <cstdio>
#include <cstring>

typedef int IOReturn;
constexpr IOReturn kIOReturnSuccess = 0;
constexpr IOReturn kIOReturnBadArgument = -1;
constexpr IOReturn kIOReturnUnsupported = -2;
constexpr IOReturn kIOReturnNotReady = -3;

enum IO80211LinkState : unsigned int {};
class IO80211Controller;
struct __ifnet {
  const char *name;
  unsigned int unit;
  int references;
};

struct mloAddrArray;
struct apple80211_scan_data;
struct apple80211_interface_availability;
struct apple80211_channel_data;
struct apple80211_opmode_data;
struct apple80211_sup_channel_data;
struct apple80211_ht_capability;
struct apple80211_vht_capability;
struct apple80211_channels_info;
struct apple80211_sib_coex_status;

class IO80211SkywalkInterface {
public:
  virtual ~IO80211SkywalkInterface() = default;
  virtual void free() {}
  virtual __ifnet *getBSDInterface() const { return nullptr; }
  virtual void postMessage(unsigned int, void *, unsigned long, bool) {}
  virtual void postMessageOutOfOrder(unsigned int, void *, unsigned long, bool) {}
  virtual IO80211LinkState linkState() = 0;
  virtual void setScanningState(unsigned int, bool, apple80211_scan_data *, int) {}
  virtual void setDataPathState(bool) {}
  virtual IO80211Controller *getController() = 0;
  virtual IOReturn updateLinkParameters(apple80211_interface_availability *) = 0;
  virtual void updateInterfaceCoexRiskPct(unsigned long long) {}
  virtual void setLQM(unsigned long long) {}
  virtual void updateLinkStatus() {}
  virtual void updateLinkStatusGated() {}
  virtual bool getAssocState() = 0;

  char cachedName[16] = {};
};

class IO80211InfraInterface : public IO80211SkywalkInterface {
public:
  bool init() { return true; }
  virtual IOReturn setMacAddress(mloAddrArray &) = 0;
};

class IO80211InfraProtocol : public IO80211InfraInterface {
public:
  virtual IOReturn getCHANNEL(apple80211_channel_data *) = 0;
  virtual IOReturn getOP_MODE(apple80211_opmode_data *) = 0;
  virtual IOReturn getSUPPORTED_CHANNELS(apple80211_sup_channel_data *) = 0;
  virtual IOReturn getHW_SUPPORTED_CHANNELS(apple80211_sup_channel_data *) = 0;
  virtual IOReturn getHT_CAPABILITY(apple80211_ht_capability *) = 0;
  virtual IOReturn getVHT_CAPABILITY(apple80211_vht_capability *) = 0;
  virtual IOReturn getCHANNELS_INFO(apple80211_channels_info *) = 0;
  virtual IOReturn getCOUNTRY_CHANNELS_INFO(apple80211_channels_info *) = 0;
  virtual IOReturn getSIB_COEX_STATUS(apple80211_sib_coex_status *) = 0;
};

#define OSDeclareDefaultStructors(cls)
#define OSDefineMetaClassAndStructors(cls, base)
