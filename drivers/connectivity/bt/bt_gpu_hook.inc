// SPDX-License-Identifier: BSD-2-Clause-Patent
// Persistent Adreno 825 KMD + 24A446 IOAcceleratorES + NativeAdrenoABI v2 Hook
#include "Tb376fcAdreno825Runtime.h"

static int b5RpmhVoteCallback(
    void *cookie,
    const uint32_t *addrs,
    const uint32_t *datas,
    const bool *waits,
    uint32_t count) {
    const Tb376fcBtMmioOps *ops = static_cast<const Tb376fcBtMmioOps *>(cookie);
    if (!ops || !addrs || !datas || !waits || count == 0u) return -1;
    return rpmhSendActiveCmds(ops, addrs, datas, waits, count);
}

static void runBatch5PhaseC_PersistentAdreno825(void) {
    IOLog("[tb376fc-gpu] === PHASE C: Persistent Adreno 825 (Gen8.6.0) KMD + 24A446 IOGPUFamily + UserClient ===\n");
    gGpuRpmhOps = gXnuCtrl.ops;
    const int regRc = tb376fc_a825_register_bridge(gXnuHw.gcc.virt, &gGpuRpmhOps, b5RpmhVoteCallback);
    if (regRc != 0) {
        IOLog("[tb376fc-gpu] ERROR: tb376fc_a825_register_bridge rc=%d\n", regRc);
        return;
    }
    __atomic_store_n(&gGpuBridgeRegistered, 1u, __ATOMIC_RELEASE);
    const int rc = tb376fc_a825_publish_service_and_selftest();
    IOLog("[tb376fc-gpu] tb376fc_a825_publish_service_and_selftest rc=%d\n", rc);
}

static void logBatch5GpuHeartbeat(uint32_t sec) {
    Tb376fcA825Stats st{};
    tb376fc_a825_get_stats(&st);
    IOLog("[tb376fc-gpu][hb] t=%us on=%u sub=%u f=%u/%u rptr=%u wptr=%u bo=%u(%lluB) faults=%u rbbm=0x%x smmu=(g=0x%x,cb0=0x%x,cb5=0x%x)\n",
          sec, st.started, st.submits, st.observedFence, st.lastFence, st.rptr, st.wptr,
          st.boLiveCount, static_cast<unsigned long long>(st.boLiveBytes), st.faults,
          st.rbbmStatus, st.sgfsr, st.cb0Fsr, st.cb5Fsr);
}
