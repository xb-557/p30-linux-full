# Teclast P30 Mainline Linux — full kernel source fork

Complete Linux 7.1.0-rc1 kernel source based on `ums9230-mainline`, with the Teclast P30 (P5Y6 / Unisoc UMS9230 / T606) board support applied.

- Base tree: `ums9230-mainline` Linux 7.1.0-rc1 (Codeberg `ums9230-mainline/linux`, branch `ums9230`)
- Includes 71 P30 patches through reference build `276eac491`. Patches 62 and 63 work together to preserve battery state across warm boots. Patch 64 drains pending vblank waits before display shutdown. Patch 65 retries unpublished SC23xx TX batches. Patch 66 restores ISP state on rapid stream restarts.

Patch 71 retains DMA buffers after an unconfirmed interface close and retries the close before reopening. It does not address all radio packet loss.

Patches 67–70 close network interfaces before unregistering the radio,
preserve SBLOCK pool credits, retry unpublished RX/TX descriptors and defer
P30 firmware sleep while TX buffers are outstanding. The root-only
`sc23xx_wlan` parameters `p30_tx_guard` (default on) and `p30_no_agg`
(default off) allow independent testing. The latter requests unaggregated
station TX frames only. It does not disable RX aggregation or change Bluetooth
pairing. Keep a working boot backup. Wi-Fi and Bluetooth coexistence still
requires sustained hardware testing.

**Wi-Fi testing** — Build `8bf16518f` showed intermittent gateway and HTTPS failures on both bands without a TX timeout. Patch 65 covers unpublished batches only. Keep a known-good boot backup.

## Quick start

Requirements: `gcc-aarch64-linux-gnu` (or clang), `make`, `bison`, `flex`, `bc`, `libssl-dev`, `libelf-dev`, `libfdt-dev`, `dtc`, `cpio`.

```bash
export ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu-
mkdir -p ../build-p30
make O=../build-p30 defconfig
scripts/kconfig/merge_config.sh -m -O ../build-p30 ../build-p30/.config arch/arm64/configs/p30.config
make O=../build-p30 olddefconfig
make O=../build-p30 sprd/ums9230-teclast-p30.dtb
# Generate the board handoff header with the p30-mainline build helper first.
test -s arch/arm64/kernel/p30_board_dtb.h || exit 1
make O=../build-p30 -j"$(nproc)" Image
```

The board DTS is `arch/arm64/boot/dts/sprd/ums9230-teclast-p30.dts`; the hand-off header `arch/arm64/kernel/p30_board_dtb.h` is generated during build and is not committed. The built-in initramfs source is set by `p30.config`; supply a P30 initramfs or point `CONFIG_INITRAMFS_SOURCE` at your own cpio for a different userland.

## Repository layout

- `patches/` in the sibling `p30-linux-build` repository contains the same 71 patches with `PATCHES.md` and `base.rev`
- Board support files: DTS, `arch/arm64/configs/p30.config`, build hooks, drivers (display/P5Y6, VSP IP20, Trusts, Wi-Fi SC23xx, audio, charger, camera, etc.)

Flash only `boot_b` (`boot_a`, `vbmeta*`, `super` and firmware partitions must never be written). See the `p30-mainline` repository for flashing and device-layer recipes.

## License

GPL-2.0 WITH Linux-syscall-note; see `COPYING` and `LICENSES/`. Individual files keep their upstream SPDX notices.

Patches 65 and 66 address SC23xx TX queue recovery and ISP stream
restart. Keep the CPU7 deep idle guard and HS200 settings enabled.
