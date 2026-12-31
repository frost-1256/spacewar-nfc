# spacewar-nfc (`EpiNfc`)

Open-source Windows 11 ARM64 UMDF 2.x + `NfcCx` 1.0 client driver (`EpiNfc.dll`) for the NXP PN557 / SNxxx NCI 2.0 NFC controller on the Nothing Phone (1) (`spacewar`, SM7325) over I²C `0x28` (`\_SB.IC10`, `QUP1 SE1`, `EpiI2cSpb.sys` 1.0.0.6+).

## Architecture

- **`src/core/nci_core.hxx`** — Pure C++17 header-only core (zero WDK dependencies, 100% host-testable):
  - NCI 1.0 / 2.0 packet framing parser and bounds validator (`3..258` bytes).
  - Split I²C RX reassembler (`3 B` header + `0..255 B` payload) and single-write TX validator.
  - `CORE_RESET_CMD` (`20 00 01 00`), `CORE_RESET_RSP` (NCI 2.0 1-byte vs NCI 1.x 3-byte), `CORE_RESET_NTF` (`60 00 ...`) chip family & firmware version decoder (distinguishing NXP PN557 vs SN100T/SN110T vs SN220x).
  - `CORE_INIT_CMD` (NCI 2.0 / 1.x), `NXP_ACT_PROP_EXTN` (`2F 02 00`), and clean `CORE_SET_CONFIG` (`20 02 ...`) builder for PLL 19.2 MHz clock (`A0 03` / `A0 04`) + optional registry-supplied TVDD (`A0 0E`) and RF config blocks (`RfConfig0..7`).
  - VEN hard-reset state machine (`DWL_REQ=0`, `VEN 1 -> 10ms -> 0 -> 10ms -> 1 -> 10ms`) and standby I²C write retry (up to 5 attempts, 1 ms backoff).
- **`src/driver/driver.cxx`** — UMDF 2.x + `NfcCx` 1.0 (`NfcCx0102`) driver:
  - Registers `NFC_CX_TRANSPORT_I2C`, `EvtNfcCxWriteNciPacket`, `EvtNfcCxDeviceIoControl`, `NFC_CX_DRIVER_DISABLE_NFCEE_DISCOVERY | NFC_CX_DRIVER_ISODEP_RNAK_PRESENCE_CHK_SUPPORTED`.
  - Sequence handlers via `NfcCxRegisterSequenceHandler`: `SequencePreInit` (VEN reset), `SequenceInitComplete` (`NXP_ACT_PROP_EXTN` + clock + optional registry TVDD/RF configs), `SequencePreShutdown` (VEN LOW).
  - Opens I²C SPB target via `\\.\RESOURCE_HUB\<id>` (`EpiI2cSpb.sys`), handles GPIO 41 (`Level ActiveHigh`) in a passive-level `WDFINTERRUPT`, and controls `VEN` / `DWL_REQ` via explicit `GpioIo` resources if exposed in `_CRS` or ACPI `_DSM` `{a2e7f6c4-9638-4485-9f12-6b4e20b60d63}` (fn 1 `SETFWMODE`, fn 2 `SETPOWERMODE`).
- **`src/driver/EpiNfc.inf`** — `Class = Proximity`, matches `ACPI\NXP1001` and `ACPI\VEN_NXP&DEV_1001`, binds `WUDFRd.sys` + `NfcCx0102`.

> **Clean-room policy:** Zero proprietary NXP firmware binaries (`libpn557_fw.so`, `libsn100u_fw.so`) or vendor `.conf` files are included in this repository. Optional antenna-tuned `CORE_SET_CONFIG` blocks can be supplied locally via `Device Parameters` (`ExtTvddCfg`, `RfConfig0..7`) and are strictly TLV-validated before transmission.

## Build & Host Tests

Requires EWDK `10.0.28000.0` (default `H:`, override with `EWDK=<drive>`):

```cmd
tests\build_host_tests.cmd
src\build_epinfc.cmd
```

`src\build_epinfc.cmd` compiles ARM64 Release `EpiNfc.dll` (`/W4 /WX`), runs `InfVerif /w /v`, generates `epinfc.cat` via `Inf2Cat`, and test-signs using `%CERT%` (or dynamically resolves a `spacewar` test-signing certificate from `CurrentUser\My`). Output is placed in `build\driver\`.

## Live Verification (Nothing Phone (1) / SM7325, Windows 11 ARM64)

Verified live on silicon (`EpiNfc v1.0.0.2` + `EpiI2cSpb v1.0.0.9` + [`acpi/nfcd_ssdt.asl`](acpi/nfcd_ssdt.asl)):
- **Controller bring-up:** `ACPI\NXP1001\1` (`Status: OK`), `VEN=GpioIo` (GPIO 38), `DWL=GpioIo` (GPIO 40), `IRQ` (GPIO 41), I²C `0x28` over `\_SB.IC10` (`400 kHz`).
- **NCI 2.0 init:** Received `CORE_RESET_NTF` (`nci=0x20`, NXP `mfg=0x04`, `trig=2`, `cfg=0`) and completed `NXP_ACT_PROP_EXTN` (`2F 02 00`) + 19.2 MHz PLL `CORE_SET_CONFIG` with zero errors.
- **Windows 11 NFC stack:** Both `Windows.Networking.Proximity.ProximityDevice` (`MaxMsg=10240`) and PC/SC Smart Card reader (`SCardListReaders` -> `Microsoft IFD 0`) are live alongside Touch (`FT3680`) and Fingerprint (`SpacewarFpWbdi`).
- **Real card tap detection:**
  - **NFC-A / ISO-DEP** (contactless EMV / Smart Card): `RF_INTF_ACTIVATED_NTF (intf=0x02, proto=0x04, techMode=0x00)` + Windows 11 tap chime + clean `RF_DEACTIVATE_NTF` on removal.
  - **NFC-F / T3T (FeliCa)** (transit IC card): `RF_INTF_ACTIVATED_NTF (intf=0x01, proto=0x03, techMode=0x02)` + clean `RF_DEACTIVATE_NTF` on removal.
- **Host tests:** `nfc_test` **136/136 pass**; `InfVerif VALID`, `Inf2Cat` 0 errors / 0 warnings.

## Live Bring-Up Prerequisites (Stage 0 / Stage 1)

1. **Install updated `EpiI2cSpb.sys` (v1.0.0.9+)** with the 560-byte SPB transfer limit (`spacewar-qup`).
2. **Expose `ACPI\NXP1001`:** Either deploy [`acpi/nfcd_ssdt.asl`](acpi/nfcd_ssdt.asl) compiled to `%SystemRoot%\System32\ACPITABL.DAT` (test-signing, no UEFI reflash needed) or enable `Device (NFCD)` (`_STA` = `0x0F`, `_DEP { \_SB.IC10, \_SB.GIO0, \_SB.PEP0 }`, explicit `GpioIo` for `NFCP`/`NFCF`) in `DSDT.dsl`.
3. **Inspect `%SystemRoot%\ServiceProfiles\LocalService\AppData\Local\EpiNfc.log`** for `CORE_RESET_NTF`, `SequenceInitComplete`, and privacy-safe `RF_INTF_ACTIVATED_NTF` protocol logs (zero card UIDs/payloads logged).
