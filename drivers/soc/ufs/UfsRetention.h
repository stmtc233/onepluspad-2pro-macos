// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <Sm8750CpuQos.h>

// UFS drains before suspend. Use the shared hold, timer and power lifecycle,
// but serialize zero crossings here: a guest can end work even during resume.
// Port::bootRet(handle, only) changes the scope of an existing RET veto.
// The UFS SPI targets the boot CPU (Sm8750Irq.h). Delivery threads can run anywhere.
// While the queue is empty only that IRQ cluster needs the RET veto. Restore it for
// all CPUs before publishing the first in-flight command, including during linger.
// A concurrent submit can join a nonempty queue without taking the transition lock.
template <class Port>
static inline void ufsCpuQosBegin (Port &port, Sm8750CpuQos &q)
{
  uint32_t n = __atomic_load_n (&q.inflight, __ATOMIC_ACQUIRE);
  if (n && __atomic_load_n (&q.handle, __ATOMIC_ACQUIRE) >= 0 &&
      __atomic_compare_exchange_n (&q.inflight, &n, n + 1, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) return;

  port.lock ();
  if (q.handle >= 0 && !__atomic_load_n (&q.inflight, __ATOMIC_RELAXED)) port.bootRet (q.handle, false);
  __atomic_add_fetch (&q.inflight, 1U, __ATOMIC_RELEASE);
  if (q.handle < 0) sm8750CpuQosTakeLocked (port, q);
  port.unlock ();
}

// Serialize the last departure with the next first submission and the linger timer.
template <class Port>
static inline void ufsCpuQosEnd (Port &port, Sm8750CpuQos &q)
{
  uint32_t n = __atomic_load_n (&q.inflight, __ATOMIC_ACQUIRE);
  if (n > 1 && __atomic_compare_exchange_n (&q.inflight, &n, n - 1, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) return;

  port.lock ();
  bool arm = false;
  if (!__atomic_sub_fetch (&q.inflight, 1U, __ATOMIC_ACQ_REL) && q.handle >= 0) {
    __atomic_store_n (&q.lastIdle, port.now (), __ATOMIC_SEQ_CST);
    port.bootRet (q.handle, true);
    arm = !__atomic_exchange_n (&q.armed, true, __ATOMIC_SEQ_CST);
  }
  port.unlock ();
  if (arm) port.arm (port.ticks (q.lingerUs));
}
