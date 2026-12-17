# Device: Xiaomi Mi A2 (jasmine-sprout)

Made by `tools/new-device.py` on 2026-11-19, from the file jasmine_sprout.dtb. Edit it as the port goes.

| What | Value |
|---|---|
| Board (the tree's `model`) | Xiaomi Mi A2 |
| Compatible | `xiaomi,jasmine qcom,sdm660` |

## The SoC addresses

No reference tree to compare with (devices/redwood/prebuilt/device-tree.dtb is missing).

| Argument | Value | Against the reference |
|---|---|---|
| `soc_ipa_base` | `(not found)` | **missing**: the tree has no node this was read from; see the table in devices/redwood/README.md |
| `soc_gsi_base` | `(not found)` | **missing**: the tree has no node this was read from; see the table in devices/redwood/README.md |
| `soc_ipcc` | `(not found)` | **missing**: the tree has no node this was read from; see the table in devices/redwood/README.md |
| `soc_aoss` | `(not found)` | **missing**: the tree has no node this was read from; see the table in devices/redwood/README.md |
| `soc_rsc` | `(not found)` | **missing**: the tree has no node this was read from; see the table in devices/redwood/README.md |
| `soc_apps_smmu` | `(not found)` | **missing**: the tree has no node this was read from; see the table in devices/redwood/README.md |
| `soc_cmd_db` | `(not found)` | **missing**: the tree has no node this was read from; see the table in devices/redwood/README.md |
| `soc_mpss_mem` | `0x8ac00000` |  |
| `modem_ipa_fw_at` | `(not found)` | **missing**: the tree has no node this was read from; see the table in devices/redwood/README.md |
| `soc_smem` | `0x86000000` |  |
| `soc_imem` | `(not found)` | **missing**: the tree has no node this was read from; see the table in devices/redwood/README.md |
| `soc_ipa_stream` | `(not found)` | **missing**: the tree has no node this was read from; see the table in devices/redwood/README.md |
| `soc_ipa_stream_uc` | `(not found)` | **missing**: the tree has no node this was read from; see the table in devices/redwood/README.md |
| `soc_pas_mpss` | `(not found)` | **missing**: the tree has no node this was read from; see the table in devices/redwood/README.md |
| `soc_pas_ipa` | `(not found)` | **missing**: the tree has no node this was read from; see the table in devices/redwood/README.md |
| `soc_ipa_fw` | `(not found)` | **missing**: the tree has no node this was read from; see the table in devices/redwood/README.md |

`soc.args` is what `tools/soc-args.py` read out of the tree; `pull-soc.sh` makes it again from the phone on
adb. The run scripts add it to the kernel command line. Where each argument comes from in the tree:
`devices/redwood/README.md`.

## What is this phone's own

The kernel, loader and user space know nothing about a phone: addresses, interrupts, rails and firmware
come from its tree and its Android. What is written for one phone is the list below. The head of each file
says where its numbers came from; that is the map of what to rewrite.

- [x] **UEFI / Bootloader**: U-Boot with `efi_qcom_usb` starting `xnuloader` (`u-boot/build-jasmine-sprout/u-boot.bin`, `XL_FIRMWARE=u-boot`), trimmed malloc pool (`32 MiB`) and skipped unused Linux `booti` LMB buffers (`devices/jasmine-sprout/u-boot/ram-reclaim.patch`) so XNU gets a **3,968 MB** contiguous RAM window (`4,003 MB` UEFI free block, ~1.5 GB free after `system.apfs`)
- [x] **Display, buttons & touch**: UEFI simple framebuffer (`MiniIOMobileFramebuffer`, SDM660 MDP5 hardware scanline sync at `0x0c96b800`, 6-thread row-staged copy ~1.0–1.5 ms/share, locked 60 FPS), Novatek touchscreen (`drivers/input/hakios.nvt_ts.c`, `touchscreen=1`), and Power/Volume Up/Volume Down buttons (`drivers/input/hakios.sdm660_buttons.c`, `buttons=1`)
- [ ] **Storage**: eMMC driver not ported yet; boots from `md0` RAM disk (`no_fc_thrash=1` avoids false filecache-thrashing jetsam kills)
- [x] **CPU clocks & RPM**: SDM660 Huayra PLL slew & perfcl RCG switch (`cpufreq=2 perf_l=102 pwr_l=90`: Gold 1.96 GHz, Silver 1.73 GHz) + optional GLINK-RPM / SMD-RPM (`rpm_ddr=2`: `bimc_clk`, `snoc_clk`, `cnoc_clk`) in `drivers/gpu/hakios.adreno512.c`
- [x] **GPU**: Adreno 512 (`drivers/gpu/hakios.adreno512.c`, `gpu=1 gpu_div=1`, 600 MHz) with hardware-accelerated CoreAnimation / OpenGL ES (Metal via Turnip is Adreno 6xx+ only)
- [x] **Wi-Fi**: Qualcomm WCN3990 SNOC (`drivers/wifi/hakios.wcn3990.c` + `wifi/lx-ath10k/` built via `tools/mk-ath10k.sh`, `wifi=1`): MPSS QDSP6 boot + GLINK/QRTR (`RMTFS`/`TFTP`/`DIAG`/`WLFW`) + Linux `ath10k` → Apple80211 `en0` (Settings → Wi-Fi scan, WPA2 join, DHCP, and Safari internet verified)
- [x] **Battery & charging**: PM660 Fuel Gauge (SOC, voltage, current) & SMB2 USB charging status over SPMI (`drivers/input/hakios.sdm660_buttons.c` -> `HakiosBattery`, `pmic_battery=1`); audio not ported yet
- [ ] **Cellular**: not ported yet
- [ ] **Haptics and cameras**: not ported yet

## Recommended Run Command (60 FPS MDP5 Beam-Synced GPU + Wi-Fi + Full Clocks + Buttons + Battery)

```bash
DEVICE=jasmine-sprout XL_FIRMWARE=u-boot XL_FOLLOW= XL_SECS=300 \
  XL_CMDLINE="bootcpu=4 cpus=7 cpufreq=2 perf_l=102 pwr_l=90 gpu_div=1 no_fc_thrash=1 fb_hz=60 fb_ca_hz=120 fb_beat=1 fb_threads=6 fb_filter=0 fb_queue=2 ax_rt=1 anim_max=1 ui_lite=1 buttons=1 pmic_battery=1 touchscreen=1 gpu=1 wifi=1" \
  ./xl run
```

Notes:
- `XL_FOLLOW=` keeps the `[oosexgang]` live log overlay off the phone screen while still saving the full USB log to `logs/`.
- `ui_lite=1` turns on iOS *Reduce Transparency* and *Reduce Motion* (eliminating Dock/Folder real-time blur passes and cutting Home Screen GPU submissions by ~10×).
- Avoid `fbscale=2` (triggers UIKit's red `rdar://45025538` fallback status bar in apps and prevents PosterBoard from matching screen scale). Omit `wallpaper_freeze=2` to keep the normal wallpaper (or add `wallpaper_freeze=2` for a plain black Home Screen background).
- `wifi=1` requires the stock Mi A2 firmware files in `fw-wifi/` (`mba.mbn`, `modem.mdt`, `modem.b00..b28`, `wlanmdsp.mbn`, `bdwlan.bin` — never committed) packaged into `userland/root.apfs` (`make images`), and `xnu-deps/build/ath10k/out/ath10k.o` built via `tools/mk-ath10k.sh`.
- `rpm_ddr=2` enables SDM660 GLINK-RPM / SMD-RPM clock votes (`bimc_clk`, `snoc_clk`, `cnoc_clk`); omit it to leave RPM untouched (`rpm_ddr=1` does a read-only probe of `rpm-msg-ram`).
- Remaining performance bottlenecks: CPU copy to boot framebuffer (no MDP5 hardware scanout yet) and eMMC storage (currently `system.apfs` resides in RAM `md0`, leaving ~1.5 GB free out of the 3,968 MB XNU window).

## Configuration

The kernel's settings are layered the way an Android kernel's are: the common kernel, the SoC's, this phone's
(`docs/configs.md`). Two short files make this phone a configuration:

    configs/jasmine-sprout.config          CONFIG_DEVICE="jasmine-sprout"   and whatever is true of this phone only
    configs/jasmine-sprout_defconfig       #include common_defconfig
                                   #include <the SoC's fragment: sc7280.config for the SC7280 family>
                                   #include jasmine-sprout.config

Then `make jasmine-sprout_defconfig`. Turn on only what this phone has been shown to do; `tools/hakios-config.py check` says what the
choice needs.

The drivers are part of the configuration too (`docs/drivers-config.md`): every one is built unless a configuration leaves it out,
and the addresses, pins and rails in each are the reference phone's. Leave out in `configs/jasmine-sprout.config` what has not been
ported to this phone yet (`# CONFIG_HAKIOS_GOODIX is not set`, ...; `configs/qemu_defconfig` leaves out all of them), and put
each one back when it has been made to work here. `tools/hakios-config.py show` lists what is built in.

## Firmware

Pulled from your own phone, never committed: `devices/redwood/pull-firmware.sh`, or
`pull-firmware-root.sh` where the firmware is readable by root only. Check with `make doctor`.

## Before you open a pull request

`tools/provenance-check.py` must pass: no vendor firmware, no UEFI drivers, no Apple files in the tree.

## The repository

A HakiOS device repository: what is true of this device and of no other. The kernel, the loader, the drivers and the tools are
the common repository's; the sdm660 family's facts are in `soc/`, carried with the device. How the three are put together:
[docs/porting/repositories.md](https://github.com/oosexgang/hakios-xnu-kernel/blob/main/docs/porting/repositories.md).

| File | What |
|---|---|
| `metal.args` | what `tools/metal-run.sh` gives this phone: its cores, its panel's rate, the threads that copy frames, the touch poll |
| `device.conf` | what the device is, and how far each part of it works: its page in the documentation is made from it |
| `configs/jasmine-sprout_defconfig` | the common kernel, the SoC's fragment, this device's: `make jasmine-sprout_defconfig` |
| `configs/jasmine-sprout.config` | what is this device's own: the drivers built in, the arguments it needs |
| `soc/` | its SoC family's layer (sdm660): `soc.conf`, `configs/sdm660.config`, the SoC's drivers; carried here so that this one repository is all the device needs |
| `drivers/` | drivers of its own, if it needs any (`drivers/<subsystem>/conf`, as in the common repository) |

Every phone driver of the common repository is left out to begin with: their addresses and pins are the phone they were written
for. Put one back in `configs/jasmine-sprout.config` when it has been made to work here, and say so in `device.conf`.

Check with `tools/hakios-device.py check jasmine-sprout`.
