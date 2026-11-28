# PortaPack Quartz Radar

A native **2.4 GHz BLE Quartz Crystal Offset Radar** external app (`.ppma`) with a custom Cortex-M4 CFO baseband (`PQRZ`) for **HackRF One + PortaPack running Mayhem `v2.4.0`**.

Plot nearby Bluetooth Low Energy transmitters on a polar radar by their **physical quartz crystal frequency offset (CFO in ppm)** and **signal strength (dBm)** — and automatically link rotating random BLE MAC addresses that come from the same physical radio crystal.

<p align="center">
  <img src="docs/screenshot.jpg" alt="PortaPack Quartz Radar running live on HackRF PortaPack Mayhem v2.4.0" width="420">
</p>

*Running live on HackRF + PortaPack Mayhem `v2.4.0` — 6 physical quartz crystals detected across 21 rotating BLE MAC addresses (`6X 21M`), with magenta halos marking linked MAC-rotation clusters.*

---

## Why Quartz Crystal Fingerprinting?

Every BLE device synthesizes its 2.4 GHz carrier from a physical quartz crystal oscillator. Manufacturing tolerances and temperature give each board a unique, stable carrier frequency offset (typically **±1 to ±40 ppm**, i.e., **±2.4 kHz to ±96 kHz** at 2402 MHz).

Even when phones, AirTags, or wearables rotate their Resolvable Private MAC Address (RPA), **their physical crystal does not change**. Quartz Radar measures the carrier frequency offset of every valid BLE advertising packet directly on the PortaPack's Cortex-M4F DSP core and clusters transmissions that share the same oscillator signature.

---

## Quick Install (Stock Mayhem `v2.4.0` — No Reflash Needed)

> Built against unmodified official **Mayhem `v2.4.0`** (`VERSION_MD5 = 0xa6685c6b`) with zero firmware modifications required.

1. Download **`quartz_radar.ppma`** from the [Releases](../../releases) page.
2. Copy it onto your PortaPack SD card at:
   ```
   /APPS/quartz_radar.ppma
   ```
3. Insert the SD card into your PortaPack (running official **Mayhem `v2.4.0`**).
4. Open **Receive -> Quartz Radar**.

---

## Controls & Display

### Top Controls
| Control | Function |
|---|---|
| **`Auto` / `Ch.37` / `Ch.38` / `Ch.39`** | Auto-hops BLE advertising channels `37 (2402 MHz) -> 38 (2426 MHz) -> 39 (2480 MHz)` every ~400 ms, or locks to a single channel. |
| **Amp / LNA / VGA** | Standard PortaPack RF gain controls (defaults to `LNA 32`, `VGA 32`). |
| **`1.0p` / `1.5p` / `2.5p` / `4.0p`** | Crystal clustering tolerance (`±ppm`) used to group rotating MACs onto the same physical crystal. |
| **`Ref 0` / `Raw`** | Locks the currently selected crystal as `0.0 ppm` reference (canceling HackRF's own TCXO/crystal offset), or returns to raw offset. |
| **`<` / `>`** | Step through detected crystal clusters (or turn the rotary encoder / Left & Right keys / tap any blip on screen). |
| **`Clr`** | Clear all tracked clusters. |
| **`NX MM`** | Live count of unique physical crystals (`X`) and total unique BLE MAC addresses (`M`). |

### Polar Radar Scope
- **Angle (`-150°` to `+150°`)**: Crystal frequency offset (`-40 ppm` left -> `0 ppm` top -> `+40 ppm` right).
- **Radius (center -> edge)**: Per-packet RF signal strength (`-30 dBm` near center -> `-95 dBm` near outer ring).
- **Blip colors**:
  - **Magenta halo + dot**: **MAC rotation linked** (`>= 2` distinct BLE MACs clustered to the same physical crystal).
  - **Cyan dot**: Identified device name or vendor beacon (`Apple AirTag`, `AirPods`, `iBeacon`, `Apple BLE`, `Samsung`, `SmartTag`, `Tile`, `Google`, `FastPair`, `Microsoft`, `Xiaomi`, `Garmin`, `Nordic`, or advertised BLE Local Name).
  - **Bright green dot**: Active unnamed BLE transmitter.
  - **Yellow square reticle**: Currently selected target shown in the bottom telemetry panel.

---

## Architecture

### 1. Custom Cortex-M4F Baseband (`baseband/proc_quartz_ble.{hpp,cpp}`, Tag `PQRZ`)
- Runs at **4 MSPS**, decimated 4× to **1 MSPS** (`1 sample/symbol`) via `FIRC8xR16x24FS4Decim4`.
- Maintains continuous sample phase across 512-sample DMA block boundaries (prevents dropping packets that straddle DMA chunks).
- Detects the BLE advertising Access Address (`0x8E89BED6`), computes an initial CFO slice threshold from the 32 Access Address symbols (improving decode sensitivity on far-offset crystals), and validates the full 24-bit BLE CRC.
- Estimates per-packet CFO using a balanced mark/space phase-difference average across the Access Address + PDU header + payload + CRC:
  $$\hat{\phi}_{\text{CFO}} = \frac{1}{2}\left(\overline{\Delta\phi}_{b=1} + \overline{\Delta\phi}_{b=0}\right), \qquad f_{\text{CFO}} = \hat{\phi}_{\text{CFO}} \cdot \frac{1{,}000{,}000}{2\pi}$$
  This cancels GFSK modulation index variation and bit-pattern imbalance cleanly.
- Computes per-packet RMS RF power from the packet's own 4 MSPS samples so nearby Wi-Fi/BT bursts in the same DMA block do not corrupt a device's RSSI.
- Packs `(magic 'Q','R', int32 cfo_hz, uint8 channel, uint8 sym_count/2)` into the unused tail bytes `BlePacketData::data[32..39]` (valid BLE advertising payloads are `<= 31` bytes), preserving 100% stock Mayhem `v2.4.0` message ABI compatibility.

### 2. Native Cortex-M0 UI App (`app/ui_quartz_radar.{hpp,cpp}`, `app/main.cpp`)
- Pure fixed-point integer math (`0.01 ppm` centi-ppm internal precision, Q14 trig LUT) for zero soft-float overhead on Cortex-M0.
- Flicker-free incremental sweep and blip rendering directly on the ILI9341 display.
- Bundled with `PQRZ.bin` inside a single **~27.6 KB** `.ppma` file (fits comfortably inside Mayhem's 32 KB external-app RAM budget with >5 KB headroom).
- Linked directly against unmodified official Mayhem `v2.4.0` core symbols (`--just-symbols`) so the `.ppma` works on stock firmware with zero reflashing.

---

## Build From Source

### Requirements
- Linux x86_64 with `cmake`, `ninja`, `python3`, `lz4`, `curl`, `git`, `tar`, `bzip2`
- Official ARM GCC `9-2019-q4-major` (`9.2.1`) — automatically downloaded into `.toolchain/` by `build.sh` if not already installed.

### One-Command Build
```bash
git clone https://github.com/mein9/portapack-quartz-radar.git
cd portapack-quartz-radar
./build.sh
```

Output:
```
dist/quartz_radar.ppma
```

To reuse an existing Mayhem `v2.4.0` checkout or ARM GCC 9.2.1 directory:
```bash
MAYHEM_DIR=/path/to/mayhem-v2.4.0 ARM_GCC_DIR=/path/to/gcc-arm-none-eabi-9-2019-q4-major ./build.sh
```

---

## Caveats & Limitations

Crystal CFO fingerprinting is a real physical-layer signal, not magic — keep these limits in mind:

- **Temperature drift:** Crystal frequency shifts with temperature (typically **2–10 ppm** as a phone warms up in a pocket or under load). Adjust the tolerance (`1.0p`–`4.0p`) if a warming device splits across two clusters.
- **Crowd collisions:** Most consumer BLE crystals fall within `±20 ppm`. In dense environments, two unrelated devices can naturally share a nearly identical offset and merge into one cluster.
- **HackRF oscillator drift:** Without an external TCXO, the HackRF's own crystal drifts a few ppm during warmup, rotating all blips together. Select a stationary nearby beacon and press **`Ref 0`** to cancel receiver drift.
- **Spoofing on custom hardware / SDRs:** Standard consumer phones and beacons cannot alter their PLL offset per packet from the OS, so their crystal signature remains stable across MAC rotations. However, an SDR (like another HackRF) or low-level custom SoC firmware with PLL / crystal load-capacitor (`CTUNE`) control can intentionally shift or randomize its carrier frequency offset.

---

## Compatibility
- **Target Firmware:** Official PortaPack Mayhem **`v2.4.0`** (HackRF One + PortaPack H1/H2/H2+/H4M).
- External `.ppma` apps are ABI-bound to their Mayhem firmware version (`VERSION_MD5`). For future Mayhem releases, re-run `./build.sh` with `MAYHEM_VERSION=<tag>`.

## License
GNU General Public License v2.0 or later — see [LICENSE](LICENSE).
