import argparse
import struct
import subprocess
import tempfile
from pathlib import Path

OPTR_ADDR = 0x40022020

# ANSI terminal highlight helpers
GREEN_BOLD = "\033[1;32m"
YELLOW_BOLD = "\033[1;33m"
RESET = "\033[0m"

# RM0444 Table 8 (Boot modes) rows:
# (boot_lock, nboot1, boot0_pin, nboot_sel, nboot0, selected_boot_area)
# None in a bit field means "don't care / x"
BOOT_MODE_TABLE = [
    (1, None, None, None, None, "Main Flash memory"),
    (0, 0,    0,    0,    None, "Main Flash memory"),
    (0, 0,    None, 1,    1,    "Main Flash memory"),
    (0, 1,    0,    0,    None, "Main Flash memory"),
    (0, 1,    None, 1,    1,    "Main Flash memory"),
    (0, 1,    1,    0,    None, "System memory"),
    (0, 1,    None, 1,    0,    "System memory"),
    (0, 0,    1,    0,    None, "Embedded SRAM"),
    (0, 0,    None, 1,    0,    "Embedded SRAM"),
]


def read_optr_via_stflash(addr: int = OPTR_ADDR) -> int:
    with tempfile.TemporaryDirectory() as tmpdir:
        bin_path = Path(tmpdir) / "optr.bin"
        cmd = [
            "st-flash",
            "read",
            str(bin_path),
            f"0x{addr:08X}",
            "4",
        ]
        result = subprocess.run(cmd, capture_output=True, text=True, check=False)
        if result.returncode != 0:
            raise RuntimeError(
                f"st-flash failed (exit {result.returncode}).\n"
                f"STDOUT:\n{result.stdout}\nSTDERR:\n{result.stderr}"
            )
        data = bin_path.read_bytes()
        if len(data) != 4:
            raise RuntimeError(f"Expected 4 bytes, got {len(data)} bytes.")
        (value,) = struct.unpack("<I", data)
        return value


def bit_range(val: int, high: int, low: int) -> int:
    mask = (1 << (high - low + 1)) - 1
    return (val >> low) & mask


def print_boot_modes_table(
    boot_lock: int | None,
    nboot1: int,
    boot0_pin: int | None,
    nboot_sel: int,
    nboot0: int,
) -> None:
    print("\nRM0444 Boot Modes Table (highlighted row(s) match current configuration):")
    header = (
        f"{'Status':<13} | {'BOOT_LOCK':<9} | {'nBOOT1':<6} | {'BOOT0':<5} | "
        f"{'nBOOT_SEL':<9} | {'nBOOT0':<6} | {'Selected boot area'}"
    )
    print(header)
    print("-" * len(header))

    def fmt_cell(val: int | None) -> str:
        return "x" if val is None else str(val)

    for row_lock, row_nboot1, row_pin, row_sel, row_nboot0, area in BOOT_MODE_TABLE:
        non_pin_match = True
        if row_lock is not None and boot_lock is not None and row_lock != boot_lock:
            non_pin_match = False
        if row_nboot1 is not None and row_nboot1 != nboot1:
            non_pin_match = False
        if row_sel is not None and row_sel != nboot_sel:
            non_pin_match = False
        if row_nboot0 is not None and row_nboot0 != nboot0:
            non_pin_match = False

        status_label = ""
        color = ""
        pin_suffix = ""

        if not non_pin_match:
            if row_pin is not None and boot0_pin is None:
                pin_suffix = f" (if BOOT0 pin == {row_pin})"
        else:
            if row_pin is not None:
                if boot0_pin is None:
                    status_label = ">>> POSSIBLE"
                    color = YELLOW_BOLD
                    pin_suffix = f" (if BOOT0 pin == {row_pin})"
                elif row_pin == boot0_pin:
                    status_label = ">>> ACTIVE"
                    color = GREEN_BOLD
            else:
                lock_known = row_lock is None or boot_lock is not None
                if lock_known:
                    status_label = ">>> ACTIVE"
                    color = GREEN_BOLD
                else:
                    status_label = ">>> POSSIBLE"
                    color = YELLOW_BOLD

        line = (
            f"{status_label:<13} | {fmt_cell(row_lock):<9} | {fmt_cell(row_nboot1):<6} | "
            f"{fmt_cell(row_pin):<5} | {fmt_cell(row_sel):<9} | {fmt_cell(row_nboot0):<6} | "
            f"{area}{pin_suffix}"
        )
        if color:
            print(f"{color}{line}{RESET}")
        else:
            print(line)


def decode_optr(
    val: int,
    boot0_pin: int | None = None,
    boot_lock: int | None = 0,
    show_bit_dump: bool = False,
) -> None:
    print(f"FLASH_OPTR (0x{OPTR_ADDR:08X}) = 0x{val:08X} (0b{val:032b})\n")

    rdp = bit_range(val, 7, 0)
    if rdp == 0xAA:
        rdp_desc = "Level 0 (No read protection)"
    elif rdp == 0xCC:
        rdp_desc = "Level 2 (Chip readout protection, irreversible)"
    else:
        rdp_desc = "Level 1 (Read protection active; flash erase on level regression)"

    nboot_sel = bit_range(val, 24, 24)
    nboot1 = bit_range(val, 25, 25)
    nboot0 = bit_range(val, 26, 26)

    fields = [
        ("7:0", "RDP", rdp, rdp_desc),
        ("10:8", "BOR_LEV / BOR_EN", bit_range(val, 10, 8), "Brownout reset threshold/enable configuration"),
        ("12", "nRST_STOP", bit_range(val, 12, 12), "0: Reset when entering Stop mode | 1: No reset"),
        ("13", "nRST_STDBY", bit_range(val, 13, 13), "0: Reset when entering Standby mode | 1: No reset"),
        ("14", "nRST_SHDW", bit_range(val, 14, 14), "0: Reset when entering Shutdown mode | 1: No reset"),
        ("16", "IWDG_SW", bit_range(val, 16, 16), "0: Hardware independent watchdog | 1: Software IWDG"),
        ("17", "IWDG_STOP", bit_range(val, 17, 17), "0: IWDG frozen in Stop mode | 1: Running in Stop mode"),
        ("18", "IWDG_STDBY", bit_range(val, 18, 18), "0: IWDG frozen in Standby mode | 1: Running in Standby"),
        ("19", "WWDG_SW", bit_range(val, 19, 19), "0: Hardware window watchdog | 1: Software WWDG"),
        ("22", "RAM_PARITY_CHECK", bit_range(val, 22, 22), "0: SRAM parity check enabled | 1: Disabled"),
        ("24", "nBOOT_SEL", nboot_sel, "0: BOOT0 pin selects boot | 1: nBOOT0 option bit selects boot"),
        ("25", "nBOOT1", nboot1, "System memory / SRAM boot configuration alongside nBOOT0 / BOOT0"),
        ("26", "nBOOT0", nboot0, "Option bit BOOT0 value when nBOOT_SEL = 1"),
        ("28:27", "NRST_MODE", bit_range(val, 28, 27), "NRST pin mode (reset I/O, reset input only, or GPIO)"),
        ("29", "IRHEN", bit_range(val, 29, 29), "0: Simple pulse on NRST | 1: Internal reset holder enabled"),
    ]

    for bits, name, raw_field, desc in fields:
        width = int(bits.split(":")[0]) - int(bits.split(":")[-1]) + 1
        bin_str = f"0b{raw_field:0{width}b}"
        print(f"Bits [{bits:>5}] {name:<18} = {raw_field} ({bin_str}, 0x{raw_field:X}) -> {desc}")

    print_boot_modes_table(
        boot_lock=boot_lock,
        nboot1=nboot1,
        boot0_pin=boot0_pin,
        nboot_sel=nboot_sel,
        nboot0=nboot0,
    )

    if show_bit_dump:
        print("\nIndividual bit dump (LSB bit 0 -> MSB bit 31):")
        for b in range(32):
            bit_val = (val >> b) & 1
            print(f"  Bit {b:2d}: {bit_val}")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Read STM32G0 FLASH_OPTR via st-flash, decode bits, and highlight boot mode."
    )
    parser.add_argument(
        "--boot0-pin",
        type=int,
        choices=[0, 1],
        default=None,
        help="Optional measured BOOT0 pin state (0 or 1) when nBOOT_SEL=0.",
    )
    parser.add_argument(
        "--boot-lock",
        type=int,
        choices=[0, 1],
        default=0,
        help="Optional BOOT_LOCK bit value from FLASH_SECR (default: 0).",
    )
    parser.add_argument(
        "--raw-hex",
        type=lambda x: int(x, 0),
        default=None,
        help="Skip st-flash and decode a supplied 32-bit hex value (e.g., 0xDFFFEAA8).",
    )
    parser.add_argument(
        "--bit-dump",
        action="store_true",
        help="Also print individual bits 0..31.",
    )
    return parser.parse_args()


if __name__ == "__main__":
    args = parse_args()
    optr_val = args.raw_hex if args.raw_hex is not None else read_optr_via_stflash()
    decode_optr(
        optr_val,
        boot0_pin=args.boot0_pin,
        boot_lock=args.boot_lock,
        show_bit_dump=args.bit_dump,
    )