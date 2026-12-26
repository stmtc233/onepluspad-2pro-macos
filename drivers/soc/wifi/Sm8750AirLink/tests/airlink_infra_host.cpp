// SPDX-License-Identifier: BSD-2-Clause-Patent
// Builds the real Sm8750AirLinkInfra.cpp against a stand-in family and checks the parent name awdl0 reports.
#include "Sm8750AirLinkInfra.h"
#include "Sm8750WifiRadio.h"

static __ifnet gEn0{"en", 0u, 0};

extern "C" int ifnet_find_by_name(const char *name, ifnet_t *ifp)
{
  if (strcmp(name, "en0") != 0) return 6;
  ++gEn0.references;
  *ifp = &gEn0;
  return 0;
}

extern "C" int ifnet_release(ifnet_t ifp)
{
  --ifp->references;
  return 0;
}

extern "C" void hostSetInterfaceRole(IO80211SkywalkInterface *, unsigned int)
    __asm__("__ZN23IO80211SkywalkInterface16setInterfaceRoleEj");
extern "C" void hostSetInterfaceRole(IO80211SkywalkInterface *, unsigned int) {}

// 26C91 IO80211SkywalkInterface::getBSDName(): a name already held wins, else "%s%u" of getBSDInterface().
extern "C" const char *hostBSDName(IO80211SkywalkInterface *) __asm__("__ZN23IO80211SkywalkInterface10getBSDNameEv");
extern "C" const char *hostBSDName(IO80211SkywalkInterface *iface)
{
  if (iface->cachedName[0] == '\0') {
    if (const __ifnet *ifp = iface->getBSDInterface()) {
      snprintf(iface->cachedName, sizeof iface->cachedName, "%s%u", ifp->name, ifp->unit);
    }
  }
  return iface->cachedName;
}

extern "C" int sm8750_wifi_awdl_get_sta_state(sm8750_wifi_sta_state *) { return -1; }

#define CHECK(x) do { if (!(x)) { printf("airlink_infra_host: line %d: %s\n", __LINE__, #x); return 1; } } while (0)

int main()
{
  int controller = 0;
  Sm8750AirLinkInfra infra;
  CHECK(infra.initShadow(reinterpret_cast<IO80211Controller *>(&controller)));

  CHECK(!infra.adoptBSDName("en9"));
  CHECK(strcmp(hostBSDName(&infra), "") == 0);

  CHECK(infra.adoptBSDName("en0"));
  CHECK(strcmp(hostBSDName(&infra), "en0") == 0);  // what getVIRTUAL_IF_PARENT copies out for awdl0
  CHECK(infra.getBSDInterface() == nullptr);       // en0 stays out of the shadow's reach afterwards
  CHECK(gEn0.references == 0);

  CHECK(infra.adoptBSDName("en0"));  // a create retried after a failed activation
  CHECK(gEn0.references == 0);
  printf("airlink_infra_host: PASS\n");
  return 0;
}
