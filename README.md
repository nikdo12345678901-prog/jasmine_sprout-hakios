# HakiOS / Darwin Port for Xiaomi Mi A2 (`jasmine_sprout`)

Experimental HakiOS/Darwin (XNU) port for the **Xiaomi Mi A2 (`jasmine_sprout`)**.

## Hardware Overview
* **SoC:** Qualcomm Snapdragon 660 (SDM660)
* **GPU:** Adreno 512
* **RAM / Storage:** 6 GB LPDDR4X / 128 GB
* **Display:** 5.99" IPS LCD (1080x2160, 60 Hz)
* **Wi-Fi / BT:** WCN3990

## Current Status
| Component | Status | Notes |
| --- | --- | --- |
| **Boot to UI** | Working | Boots to home screen |
| **Display (60 Hz)** | Working | Occasional artifacts on delayed screen updates (timing/sync related) |
| **Touchscreen (Novatek)** | Working | Input latency spikes under heavy memory pressure |
| **Hardware Buttons** | Working | Power & volume buttons functional |
| **Battery** | Working | Basic battery reporting |
| **Wi-Fi (WCN3990)** | Working | Scanning and connection confirmed using required `.mbn` firmware |
| **GPU (Adreno 512)** | Partial | Basic rendering; sync/vsync and cache coherency still need work |
| **RAM Management** | Partial | Currently restricted to ~1.5 GB usable (6 GB hardware) |
| **Face ID** | Not supported | Hardware limitation (no IR dot projector / TrueDepth sensors) |

## Repository Notes
* Large boot/system test images (e.g. the ~2.6 GB test image) are **excluded** from this repository via `.gitignore`.
* Only source files, build scripts, configs, and required WCN3990 `.mbn` firmware files are tracked here.

## Known Issues
* **Low available RAM (~1.5 GB):** Causes memory pressure and occasional keyboard/UI input lag when loading large images or running heavier tasks.
* **Graphics artifacts:** Minor artifacts can appear when frame updates are delayed due to partial Adreno 512 driver synchronization.
