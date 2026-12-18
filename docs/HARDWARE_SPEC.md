# XP-Pen Deco Mini 7 (`PIC32MX230F128H`) — Hardware & Protocol Specification

All addresses, register values, tables, and USB descriptors below were reverse-engineered and verified against a Deco Mini 7 v01 Rev C (`PIC32MX230F128H` / `IC-901`) board and validated on live hardware.

---

## 1. MCU, Memory Map, Fuses & Clocks

| Item | Value | Notes |
|---|---|---|
| **MCU** | Microchip `PIC32MX230F128H` (MIPS32r2 M4K, LE, 64-pin TQFP) | Soft-float, 128 KiB Program Flash, 16 KiB SRAM |
| **System Clocks** | `SYSCLK = 60 MHz`, `PBCLK = 60 MHz`, `USBCLK = 48 MHz` | Verified via `PR4 = 0xEA60` (60,000 = 1 ms @ 1:1) and delay loop `us * 60` (`0x9D01AD98`) |
| **DEVCFG3..0** (`0x1FC00BF0..0x1FC00BFC`) | `0x0FFFFFFF`, `0xFFF87A8A`, `0xFC67CEDB`, `0x6EFFFFFB` | Configured by bootloader flash; app does not reprogram fuses |
| **Bootloader Region** | `0x9D000000..0x9D005FFF` | Jumps to app entry `0x9D007000` unless DFU trigger matches |
| **App Flash Region** | `0x9D006000..0x9D01EFFF` (`102,400` bytes = `0x19000`) | Physical `0x1D006000..0x1D01EFFF` |
| **IVT Base (`EBASE`)** | `0x9D006000` (`IntCtl.VS = 1` → 32-byte spacing `0x20`) | Vectors start at `0x9D006200 + vec * 0x20` (`Cause.IV = 1`, `INTCON.MVEC = 1`) |
| **App Reset Entry** | `0x9D007000` | NMI check in `Status.NMI` (`bit 19`); sets `$sp = 0xA0003FF0` (or `0xA0003FF8`) |
| **DFU Magic Page** | `0x9D01E000..0x9D01EFFF` (4 KiB page) | Bootloader (`0x9D002308`) checks `*(u16*)0x9D01E000 == 0x1212` for DFU mode; **keep erased (`0xFF`) in app images!** |
| **Factory Info Word** | `0x9D005F00` (in bootloader area below app) | Checked by `GET_DESCRIPTOR(String, 0x03)` and `EP03 OUT cmd 0xDA` |
| **SRAM** | `0xA0000000..0xA0003FFF` (16 KiB) | Physical `0x00000000..0x00003FFF` (`virt & 0x1FFF_FFFF`); USB BDT needs **512-byte alignment** |

---

## 2. GPIO, PPS, Timers, PWM, ADC, Comparators & Interrupts

KSEG1 SFR base is `0xBF800000` (Peripherals) and `0xBF880000` (Interrupts, USB OTG, Ports B–G).
Port register stride (`0xBF886100 + port_off`): `+0x00 ANSEL`, `+0x10 TRIS`, `+0x20 PORT`, `+0x30 LAT`, `+0x40 ODC`, `+0x50 CNPU` (`+0x04 CLR`, `+0x08 SET`, `+0x0C INV`).
Port offsets: `PORTB = 0x6100`, `PORTC = 0x6200`, `PORTD = 0x6300`, `PORTE = 0x6400`, `PORTF = 0x6500`, `PORTG = 0x6600`.

### 2.1 GPIO & Express Keys Initialization (`0x9D00C944`, `0x9D01AE6C`, `0x9D00C7B0`, `0x9D007B04`)

1. Safe reset baseline (`0x9D00C944`):
   - `TRISB..TRISG = 0xFFFF` (all inputs initially)
   - `ANSELB..ANSELG = 0x0000` (all digital initially)
   - Pull-ups enabled: `CNPUB = 0x0003`, `CNPUC = 0x0000`, `CNPUD = 0x0700`, `CNPUE = 0x003F`, `CNPUF = 0x0003`, `CNPUG = 0x0300`.
2. Express Keys (`0x9D0088FC`, active-low inputs, bit = `!pin`):
   - **Key bit 0 (`K1`)**: `RF0` (`PORTF[0]`)
   - **Key bit 1 (`K2`)**: `RF1` (`PORTF[1]`)
   - **Key bits 2..7 (`K3..K8`)**: `RE0..RE5` (`PORTE[5:0]`)
3. Digital outputs configured after reset:
   - `RB2` (`0x0004`): **Status LED** (`TRISBCLR/ANSELBCLR = 0x0004`; `LATBSET = 0x0004` ON / `LATBCLR = 0x0004` OFF).
   - `RB[15:8]` (`0xFF00`) & `RB5` (`0x0020`): `TRISBCLR/ANSELBCLR = 0xFF20` (`RB[15:8]` = X coil `74HC4051` muxes; `LATBSET = 0xFF00` disables all X muxes).
   - `RD[6:0]` & `RD8`, `RD9` (`0x037F`): `TRISDCLR/ANSELDCLR = 0x037F` (`RD[5:0]` = Y coil `74HC4051` muxes; `LATDSET = 0x00FF` disables all Y muxes).
   - `RD8` (`0x0100`), `RD9` (`0x0200`): **AFE / TX-RX front-end switches** (`0x9D01AD80..0x9D01AE64` toggles `RD8` SET/CLR for TX burst vs RX/discharge window; `RD9` controlled by `gp[-0x7f98] == 1`). Keep **`RD8 = 0`**, **`RD9 = 0`** when TX is disabled (`LATDCLR = 0x0300`).
   - `RD11` (`0x0800`): `TRISDCLR/ANSELDCLR = 0x0800`, driven `HIGH` (`LATD.11 = 1` at `0x9D007B08`, `0x9D01C0B8`).
   - `RB6` (`0x0040`), `RB7` (`0x0080`), `RF3` (`0x0008`): Digital outputs cleared in `0x9D01AE6C`; toggled in idle/calibration (`0x9D01AD58` / `0x9D01AEDC` drives `RB7` & `RF3`). Safe idle default: `RB7 = 0`, `RF3 = 0`.
4. Analog input:
   - `RE6` (`0x0040` = **`AN23`**): `TRISESET = 0x0040`, `ANSELESET = 0x0040` (`0x9D0079F4..0x9D007A04`).

### 2.2 Peripheral Pin Select (PPS) & Analog Comparators / Reference

| Peripheral Signal | PPS Register Address | Value Written | Notes |
|---|---|---|---|
| **`U1RX`** (Input) | `0xBF80FA50` (`[3:0]`) | `0x3` | `0x9D007A58` |
| **`OC3`** (Output) | `0xBF80FB48` (`[3:0]`) | `0xB` (`11`) | `0x9D007870` |
| **`OC1`** (Output, carrier TX) | `0xBF80FB58` (`[3:0]`) | `0xC` (`12`) | `0x9D007A40` |
| **`U1TX`** (Output) | `0xBF80FBEC` (`[3:0]`) | `0x3` | `0x9D007A6C` |

- **Comparator Voltage Reference (`CVRCON` at `0xBF809800`):** `0x8020` (`0x9D00CA84` — ON, CVRSS/CVRR/CVR=0? Note `0x8020` sets `ON=1` and `CVRR/VREF` bit 5).
- **Comparator Control (`CM1CON` / `CM3CON` at `0xBF80A020`):** `0x4051` (`0x9D00CA90`).

### 2.3 Timers, Output Compare, ADC1 & UART1

| Peripheral | Registers & Init Values (`0x9D007838..0x9D007B20`, `0x9D00C9E8`) | Function |
|---|---|---|
| **Timer2** (`0xBF800800`) | `T2CON = 0x0000`, `TMR2 = 0`, `PR2 = 0x0077` (overwritten by sweep), `T2CONSET = 0x8000` (ON, 1:1 @ 60 MHz) | Carrier timebase for `OC1`; ISR vector `8` (`IPC2`) |
| **OC1** (`0xBF803000`) | `OC1CON = 0x8006` (ON, PWM no fault), `OC1R = 0`, `OC1RS = 0` | Carrier PWM excitation |
| **Timer3** (`0xBF800A00`) | `T3CON = 0`, `TMR3 = 0`, `PR3 = 0x1770` (6000 = `100 µs`), `T3CONSET = 0x8000` | `OC3` timebase; ISR vector `12` |
| **OC3** (`0xBF803800`) | `OC3CON = 0x800E` (ON, Timer3, PWM), `OC3R = 0x1770`, `OC3RS = 0x1770` | Helper PWM / timing (`0x9D007898` sets % of `6000`) |
| **Timer4** (`0xBF800C00`) | `T4CON = 0`, `TMR4 = 0`, `PR4 = 0xEA60` (60,000 = `1.000 ms`), `T4CONSET = 0x8000` | Microsecond delay & `1 ms` tick; ISR vector `16` (`IPC4`) |
| **Timer5** (`0xBF800E00`) | `T5CON = 0`, `TMR5 = 0`, `PR5 = 0x1770` (6000 = `100 µs`), `T5CONSET = 0x8000` | Scan cadence timer; ISR vector `20` (`IPC5`) |
| **ADC1** (`0xBF809000`) | `AD1CHS = 0x00170000` (`CH0SA = AN23 / RE6`), `AD1CON1 = 0xA000` (`ON=1`, `SSRC=0`), `AD1CON2 = 0`, `AD1CON3 = 0x0701` (`SAMC=7`, `ADCS=1` → `T_AD = 4 * T_PBCLK = 66.67 ns`), `AD1CSSL = 0` | Envelope / coil ADC sampling (`T_AD >= 65 ns` minimum spec!) |
| **UART1** (`0xBF806000`) | `U1BRG = 0x1F` (31 → `60M / (4*32) = 468,750 baud`), `U1MODE = 0x8808` (`ON=1`, `BRGH=1`), `U1STA = 0x9400` (`UTXEN=1`) | Debug UART (must turn OFF bit 15 before DFU reboot) |

### 2.4 Interrupt Controller (`0xBF881000`)

- `INTCONSET = 0x1000` (`MVEC = 1`), CP0 `Cause.IV = 1`, `EBASE = 0x9D006000`, `IntCtl.VS = 1` (`0x20` spacing).
- Verified IVT Vectors (`0x9D006200 + vec * 0x20`):
  - **Vec 8** (`0x9D006300`): **Timer2** (`IFS0/IEC0` bit `9`, `IPC2` pri `5`, sub `0`: CLR `0x1C`, SET `0x14`)
  - **Vec 12** (`0x9D006380`): **Timer3**
  - **Vec 16** (`0x9D006400`): **Timer4** (`IFS0/IEC0` bit `19`, `IPC4` pri `3`, sub `0`: CLR `0x1C00_0000`? Look at `0x9D007950`: `IPC4CLR=0x1C` / `SET=0x0C` & `CLR=3` -> `T4` in `IPC4[4:0]` = pri `3`, sub `0`)
  - **Vec 20** (`0x9D006480`): **Timer5** (`IFS0/IEC0` bit `20`, `IPC5` CLR `0x1C00_0000`, later `IPC5` pri `4` in `0x9D00CA20`: `CLR 0x1C`, `SET 0x10` -> `IPC5[4:0]`)
  - **Vec 29** (`0x9D0065A0`): **USB** (`IFS1/IEC1` bit `2`, `IPC7` `[28:24]` -> CLR `0x1F00_0000` or `0xFF00`? Note `0x9D014548` sets `IPC7[12:8] = 7` via `CLR 0xFF00 / SET 0x0700`, and `0x9D007AA4` sets `IPC7[28:24]`! Wait: USB IP field in PIC32MX230F128H is `IPC7[12:8]` = Vec 29 (`29 % 4 = 1 -> bits [12:8]`! `0x9D014554` writes `0x0700` to `IPC7SET` = IPL 7 sub 0 for Vec 29 USB!))
  - **Vec 31** (`0x9D0065E0`): **UART1** (`IFS1/IEC1` bits `6/7/8`, `29` is `IPC7[12:8]`, `31` is `IPC7[28:24]` = pri `3`, sub `3` written at `0x9D007AA4`!).

---

## 3. Sensor Grid Multiplexer Map & Carrier Frequency Tables

### 3.1 `74HC4051` Coil Matrix (`33 X × 21 Y`)

- **X-axis (`33` coils, `5` banks of `74HC4051`):** controlled via `LATB[15:8]` (`0x9D017E6C`, `0x9D017F9C`).
  - `RB[10:8]` = `74HC4051` `A/B/C` select lines (with board routing permutation `perm = [2, 1, 0, 3, 5, 7, 6, 4]`).
  - `RB[15:11]` = Active-low `~EN` for banks `4..0` (`RB11` = Bank 0 coils `1..8`, `RB12` = Bank 1 `9..16`, `RB13` = Bank 2 `17..24`, `RB14` = Bank 3 `25..32`, `RB15` = Bank 4 `33`).
  - All X muxes disabled: **`LATB[15:8] = 0xF8`** (`RB[15:11] = 11111`, `LATBSET = 0xFF00`).
- **Y-axis (`21` coils, `3` banks of `74HC4051`):** controlled via `LATD[5:0]` (`0x9D017E6C`, `0x9D018058`).
  - `RD[2:0]` = `74HC4051` `A/B/C` select lines (`perm = [2, 1, 0, 3, 5, 7, 6, 4]`).
  - `RD[5:3]` = Active-low `~EN` for banks `2..0` (`RD3` = Bank 0 `1..8`, `RD4` = Bank 1 `9..16`, `RD5` = Bank 2 `17..21`).
  - All Y muxes disabled: **`LATD[5:0] = 0x38`** (`LATDSET = 0x00FF`).

Exact verified 1-based coil lookup bytes:
- **X[1..33] (`LATB[15:8]`):**
  `[0xF2, 0xF1, 0xF0, 0xF3, 0xF5, 0xF7, 0xF6, 0xF4,  0xEA, 0xE9, 0xE8, 0xEB, 0xED, 0xEF, 0xEE, 0xEC,  0xDA, 0xD9, 0xD8, 0xDB, 0xDD, 0xDF, 0xDE, 0xDC,  0xBA, 0xB9, 0xB8, 0xBB, 0xBD, 0xBF, 0xBE, 0xBC,  0x7A]`
- **Y[1..21] (`LATD[5:0]`):**
  `[0x32, 0x31, 0x30, 0x33, 0x35, 0x37, 0x36, 0x34,  0x2A, 0x29, 0x28, 0x2B, 0x2D, 0x2F, 0x2E, 0x2C,  0x1A, 0x19, 0x18, 0x1B, 0x1D]`

### 3.2 Carrier PWM Sweep Tables (`0x9D01785C..0x9D017990`)

Timer2 frequency: \(f_{\text{PWM}} = \frac{60\,\text{MHz}}{\text{PR2} + 1}\).
- **Set 0 (`0..31`):**
  - `OC1RS` (`0x9D01785C`, 32B): `[0x42,0x42,0x41,0x41,0x40,0x40,0x3F,0x3F,0x3E,0x3E,0x3D,0x3D,0x3C,0x3C,0x3B,0x3B, 0x3A,0x3A,0x39,0x39,0x38,0x38,0x37,0x37,0x36,0x36,0x35,0x35,0x34,0x34,0x33,0x33]` (`66..51`)
  - `PR2` (`0x9D01787C`, 32B): `[0x85,0x84,0x83,0x82,0x81,0x80,0x7F,0x7E,0x7D,0x7C,0x7B,0x7A,0x79,0x78,0x77,0x76, 0x75,0x74,0x73,0x72,0x71,0x70,0x6F,0x6E,0x6D,0x6C,0x6B,0x6A,0x69,0x68,0x67,0x66]` (`133..102` → `447.8..582.5 kHz`)
- **Set 1 (`0..31`):**
  - `OC1RS` (`0x9D01789C`, 32B): `[0x46,0x46,0x45,0x45,0x44,0x44,0x43,0x43,0x42,0x42,0x41,0x41,0x40,0x40,0x3F,0x3F, 0x3E,0x3E,0x3D,0x3D,0x3C,0x3C,0x3B,0x3B,0x3A,0x3A,0x39,0x39,0x38,0x38,0x37,0x37]` (`70..55`)
  - `PR2` (`0x9D0178BC`, 32B): `[0x8D,0x8C,0x8B,0x8A,0x89,0x88,0x87,0x86,0x85,0x84,0x83,0x82,0x81,0x80,0x7F,0x7E, 0x7D,0x7C,0x7B,0x7A,0x79,0x78,0x77,0x76,0x75,0x74,0x73,0x72,0x71,0x70,0x6F,0x6E]` (`141..110` → `422.5..540.5 kHz`)
- Additional AFC/frequency helper arrays reside at `0x9D0178DC..0x9D017990`.

---

## 4. USB OTG SIE & OpenTabletDriver Protocol

### 4.1 PIC32MX USB OTG SIE (`0xBF885000..0xBF885330`)

Verified PIC32MX230F128H USB OTG register map (note: USB SFRs do **not** have atomic `+0x04 CLR`/`+0x08 SET`/`+0x0C INV` aliases):
- `U1OTGCON` = `0xBF885070`
- `U1PWRC` = `0xBF885080` (`bit 0 = USBPWR`, `bit 1 = USUSPND`) — note DFU clears `USBPWR` (`bit 0`) at `0x9D015808`.
- `U1IR` / `U1IE` = `0xBF885200` / `0xBF885210` (`URST=0x01`, `UERR=0x02`, `SOF=0x04`, `TRN=0x08`, `IDLE=0x10`, `RESUME=0x20`, `STALL=0x80`; write 1 to `U1IR` bits to clear).
- `U1EIR` / `U1EIE` = `0xBF885220` / `0xBF885230` (write `0xFF` to clear all error flags).
- `U1STAT` = `0xBF885240` (`ENDPT=[7:4]`, `DIR=[3]` `1=TX/IN`, `PPBI=[2]`).
- `U1CON` = `0xBF885250` (`USBEN=[0]`, `PPBRST=[1]`, `URESUME=[2]`, `PKTDIS=[5]` cleared via bit 5 after `SETUP`).
- `U1ADDR` = `0xBF885260` (7-bit USB address `[6:0]`, written AFTER `SET_ADDRESS` Status ZLP completes).
- `U1BDTP1` / `U1BDTP2` / `U1BDTP3` = `0xBF885270` / `0xBF8852C0` / `0xBF8852D0` (512-byte aligned physical BDT base).
- `U1CNFG1` = `0xBF8852E0` (`0x00` = ping-pong disabled).
- `U1EP0..U1EP3` = `0xBF885300, 0x5310, 0x5320, 0x5330`:
  - `EP0`: `0x0D` (`EPRXEN | EPTXEN | EPHSHK`)
  - `EP1`, `EP2` (IN): `0x15` or `0x1D` (`EPCONDIS | EPTXEN | EPHSHK`)
  - `EP3` (IN + OUT): `0x1D` (`EPCONDIS | EPRXEN | EPTXEN | EPHSHK`).
- **BDT (`U1CNFG1 = 0x00`, no ping-pong):** `BD[ep][dir]` index = `(ep << 1) | dir` (`dir=0` OUT/RX, `dir=1` IN/TX), 8 bytes per entry:
  - Word 0: `(byte_count[9:0] << 16) | flags[7:0]` (`UOWN = 0x80`, `DTS = 0x40`, `DTSEN = 0x08`; on completion SIE writes received `byte_count` in `[25:16]` and `PID` in `[5:2]`, where `PID == 0x0D` is `SETUP`).
  - Word 1: `paddr` (`&buf[0] as u32 & 0x1FFF_FFFF`).

### 4.2 USB Descriptors

- **Device Descriptor (18 bytes, `0x9D0190A4`):**
  `12 01 10 01 00 00 00 40 BD 28 28 09 00 00 01 02 03 01`
  (`VID = 0x28BD`, `PID = 0x0928`, `bMaxPacketSize0 = 64`, `iManuf = 1`, `iProd = 2`, `iSer = 3`, `bNumConfig = 1`).
- **Configuration Descriptor (91 bytes = `0x5B`, `0x9D0190B8`, patched to `bInterval = 1` for 1000 Hz):**
  - **IF0 (`EP81 IN`, Int, 8B, `bInterval = 1`):** Mouse/Keyboard (`wDescriptorLength = 0x00B1` = 177 bytes).
  - **IF1 (`EP82 IN`, Int, 64B, `bInterval = 1`):** Standard Digitizer (`wDescriptorLength = 0x006D` = 109 bytes).
  - **IF2 (`EP83 IN`, Int, 12B, `bInterval = 1`; `EP03 OUT`, Int, 12B, `bInterval = 1`):** Vendor (`wDescriptorLength = 0x0024` = 36 bytes).
- **String Descriptors (UTF-16LE except vendor binary strings):**
  - `0x00`: `04 03 09 04` (en-US)
  - `0x01`: `"UGTABLET"` (18B)
  - `0x02`: `"6 inch PenTablet"` (34B)
  - `0x03`: `"000000"` (14B; or factory serial from `0x9D005F00`)
  - `0x04`: `"UG901_BPU0605L_A"` (34B — firmware ID string)
  - `0x05`: `"21-08-17_Release01"` (38B — build/release string)
  - `0x64` (`100`): `0E 03 E8 8A CB 56 08 00 FF 1F D8 13 00 00`
    - `MaxX = 35560` (`0x8AE8`), `MaxY = 22219` (`0x56CB`), `Keys = 8`, `MaxPressure = 8191` (`0x1FFF`), `LPI = 5080` (`0x13D8`).
  - `0x65`: `04 03 00 67` | `0x66`: `"UGEE Technology Corp."` (44B) | `0x6D`: `04 03 64 00` | `0x6E`: `0B 03 00 10 00 01 08 01 00 00 00` | `0x6F`: `05 03 05 00 FF` | `0x79`: `10 03` + 14×`0x20` | `0x7A`: `08 03 00 00 00 00 00 00` | `0x7B`: `"HK On"` | `0x7C`: `"HK Off"` | `0x83`: `06 03 01 04 00 01` | `0xA8`: `"20180104"` | `0x14..0x1D`: `"Test Mode0"`..`"Test Mode9"`.
  - **`0xC8` (`200`, DFU Reboot Handler at `0x9D0157F0`):**
    1. Disable UART1 (`U1MODECLR = 0x8000`) & USB (`U1CON.USBEN = 0`)
    2. NVM Page Erase `0x1D01E000` (`NVMOP = 0x4004`)
    3. NVM Word Write `0x00001212` to `0x1D01E000` (`NVMOP = 0x4001`)
    4. Jump to `0xBFC00000` (Bootloader enters DFU mode).

### 4.3 `EP03 OUT` Vendor Commands & 12-Byte `EP83 IN` Report Format

- **Vendor Mode Activation (`EP03 OUT`, Report ID `0x02`):**
  - Host sends `[0x02, 0xB0, mode, ...]` (`mode = 0x04` for OpenTabletDriver full vendor mode; OpenTabletDriver typically sends 10 bytes `[02, B0, 04, 00..]` or 12 bytes).
  - Firmware sets active mode `mode & 0x7F` and replies on `EP83 IN`: `[0x02, 0xB1, raw_mode, 0, 0, 0, 0, 0, 0, 0, 0, 0]` (stock sends 10B; 12B or 10B fits EP83 `wMaxPacketSize = 12`).
- **Pen Data Packet (`EP83 IN`, 12 bytes, `0x9D00C514`):**
  - `[0]`: `0x02` (Report ID)
  - `[1]`: Status (`0xA0` hover in-range, `0xA1` tip touch, `0xA2`/`0xA3` barrel btn 1, `0xA4`/`0xA5` barrel btn 2; `0xC0` pen out-of-range)
  - `[2..3]`: `X: u16` LE (`0..35560`)
  - `[4..5]`: `Y: u16` LE (`0..22219`)
  - `[6..7]`: `Pressure: u16` LE (`0..8191`)
  - `[8]`: `TiltX: i8` (signed, typically `-60..+60`)
  - `[9]`: `TiltY: i8` (signed, typically `-60..+60`)
  - `[10..11]`: `0x00, 0x00`
- **Express Keys Packet (`EP83 IN`, 12 bytes, `0x9D008B30`):**
  - `[0]`: `0x02`, `[1]`: `0xF0`, `[2]`: `key_mask` (bits `0..7` = `K1..K8`), `[3..6]`: `0`, `[7]`: wheel/aux, `[8..11]`: `0`.
