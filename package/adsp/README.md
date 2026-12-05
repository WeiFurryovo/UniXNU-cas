# Audio DSP protocol cores

From [UniXNU-sheng](https://github.com/UniXNU/UniXNU-sheng) `package/` at 08cde20, BSD-2-Clause-Patent (see `LICENSE` here),
used by `package/AdspProbe.cpp` (cas-adsp) and built into the boot progress archive by `scripts/build-boot-progress.py`.

| File | What |
| --- | --- |
| QcomMdt | signed firmware images (.mbn): PAS metadata, segment placement |
| QcomSmem | shared memory partitions and items |
| QcomSmp2p | SMP2P entries (the DSP's ready/fatal/handover bits) |
| QcomGlink | native GLINK over SMEM FIFOs |
| QcomQmp | the AOSS QMP mailbox (load_state) |
| QcomRpmh | cmd-db lookup and active-only TCS requests |
| QcomScm.h | PAS SCM call encoding, IPCC doorbell ids |
| QcomQrtr | the IPC router and the service locator answer |
| ShengQrtr.c | the IPCRTR link and locator on the DSP thread |
| ShengAdsp.h | the client interface of AdspProbe.cpp |

Unchanged except ShengQrtr.c, which declares `sheng_adsp_channel` and `sheng_adsp_send` weak (they live in the display archive) and
names cas's boot argument.
