# HakiOS — Xiaomi Mi A2 (`jasmine_sprout` / SDM660)

Experimental HakiOS/Darwin (XNU) port for the **Xiaomi Mi A2 (`jasmine_sprout`)**.

**Apple's open-source Darwin kernel (XNU, xnu-8796.121.2) on the Xiaomi Mi A2 (`jasmine_sprout`, Qualcomm Snapdragon 660).**
Fork of [oosexgang/hakios-xnu-kernel](https://github.com/oosexgang/hakios-xnu-kernel) targeting the **Mi A2 (`jasmine_sprout`)** — boots from RAM by default so a reboot returns straight to Android.

## Xiaomi Mi A2 (`jasmine_sprout`) Status

| Subsystem | Status | Details |
|---|---|---|
| **Boot / UEFI** | Working | U-Boot + `efi_qcom_usb` → `xnuloader` (`~3,968 MB` contiguous RAM window) |
| **Display** | Working | Locked **60 FPS** MDP5 beam-synced framebuffer (`1080×2160`, 6-thread copy) + IOSurface updates |
| **GPU** | Working | **Adreno 512** (`600 MHz`, `gpu=1 gpu_div=1`) — hardware-accelerated CoreAnimation / OpenGL ES |
| **CPU & RPM Clocks** | Working | Kryo 260 Gold `1.96 GHz` / Silver `1.73 GHz` (`cpufreq=2 perf_l=102 pwr_l=90`) + optional GLINK/SMD-RPM |
| **Touch & Buttons** | Working | Novatek `nt36672` touchscreen (`touchscreen=1`) + Power / Volume Up / Volume Down (`buttons=1`) |
| **Wi-Fi** | Working | Qualcomm **WCN3990** (`wifi=1`, `ath10k` → `en0`): scan, WPA2 join, DHCP & internet verified |
| **Battery & Charging** | Working | PM660 Fuel Gauge (SOC, voltage, current) & SMB2 USB charging status (`pmic_battery=1`) |
| **eMMC Storage** | Experimental (read-only) | `sdhci-msm-v5` @ `0x0c0c4000` (`drivers/storage/hakios.sdhci_msm.c`, `emmc=1`), exposes `/dev/emmc_*` read-only |
| **Audio & BT Bring-Up** | Experimental | `drivers/audio/hakios.sdm660_audio.c` (`sdm660_audio=1/2`): TI TAS2557 I2C probe, ADSP PAS/SMP2P/GLINK & BT UART pin bring-up |
| **Cellular / Cameras / Haptics** | Not ported | — |

See [devices/jasmine-sprout/README.md](devices/jasmine-sprout/README.md) for the full device configuration and bring-up notes.

### Quick Run Command (60 FPS + Wi-Fi + Clocks + Buttons + Battery)

```bash
DEVICE=jasmine-sprout XL_FIRMWARE=u-boot XL_FOLLOW= XL_SECS=300 \
  XL_CMDLINE="bootcpu=4 cpus=7 cpufreq=2 perf_l=102 pwr_l=90 gpu_div=1 no_fc_thrash=1 fb_hz=60 fb_ca_hz=120 fb_beat=1 fb_threads=6 fb_filter=0 fb_queue=2 ax_rt=1 anim_max=1 ui_lite=1 buttons=1 pmic_battery=1 touchscreen=1 gpu=1 wifi=1" \
  ./xl run
```

*(Add `emmc=1` to test the read-only SDHCI eMMC driver or `sdm660_audio=1` for the audio/BT probe. Requires your own phone's firmware extracted into `fw-wifi/` — never committed.)*

---

## About Upstream HakiOS

The same kernel runs in QEMU with nothing of Apple's and nothing of any phone's (`make qemu-open`). A research bench, not a ROM: by default it runs from RAM, and a reboot gives the phone back to Android.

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
