# Copyright (c) 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0

"""Convert the two west flash inputs into a SiFli Lab Agent package."""

import binascii
import json
import struct
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import NamedTuple

from lab.runner import firmware


class Target(NamedTuple):
    platform: str
    chip: str
    soc: str


TARGETS = {
    "sf32lb52_devkit_lcd": Target("sf32lb52-lcd_n16r8", "SF32LB52", "sf32lb525uc6"),
    "sf32lb57_devkit_lcd_n16r16": Target("sf32lb57-lcd_n16r16_qspi", "SF32LB57", "sf32lb57gyd7n6"),
}

# Both LCD devicetrees reserve 64 KiB for ptable, followed by the HCPU image.
# Pin the full output of soc/sifli/sf32/gen_ftab.py for this partition layout.
FTAB_START = 0x12000000
CODE_START = 0x12010000
FLASH_END = 0x13000000
FTAB_SHA256 = "5a08fd8b535b3dfbb5a0652270392d218d74e8023c75c5e0153886d8c2b211ef"


def read_hex(path: Path, start: int, end: int) -> bytes:
    """Accept ordered Intel HEX records from objcopy and the FTAB generator."""
    if path.is_symlink() or not path.is_file() or path.stat().st_size > 4 * (end - start):
        raise ValueError(f"Missing, oversized or unsafe image: {path}")

    image = bytearray()
    upper = 0
    with path.open("rb") as source:
        for number, line in enumerate(source, 1):
            where = f"{path}:{number}"
            if not line.startswith(b":") or len(line) > 523:
                raise ValueError(f"{where}: malformed HEX record")
            try:
                record = binascii.unhexlify(line[1:].rstrip(b"\r\n"))
            except binascii.Error as exc:
                raise ValueError(f"{where}: malformed HEX data") from exc
            if len(record) < 5 or len(record) != record[0] + 5 or sum(record) % 256:
                raise ValueError(f"{where}: invalid HEX length or checksum")
            size, offset, kind = struct.unpack_from(">BHB", record)
            data = record[4:-1]
            if kind == 0 and size:
                address = upper + offset
                next_address = start + len(image)
                if not image and address != start:
                    raise ValueError(f"{where}: expected first byte at {start:#x}")
                if address < next_address or address + size > end or offset + size > 0x10000:
                    raise ValueError(f"{where}: overlapping or out-of-range data at {address:#x}")
                image.extend(b"\xff" * (address - next_address))
                image.extend(data)
            elif kind == 4 and offset == 0 and size == 2:
                upper = int.from_bytes(data, "big") << 16
            elif kind == 5 and offset == 0 and size == 4:
                if not start <= int.from_bytes(data, "big") < end:
                    raise ValueError(f"{where}: invalid entry point")
            elif kind == 1 and offset == 0 and size == 0 and image and not source.read(1):
                return bytes(image)
            else:
                raise ValueError(f"{where}: invalid or unsupported HEX record")
    raise ValueError(f"{path}: missing HEX end-of-file record")


def package(directory: Path, board: str, banner: str) -> bytes:
    target = TARGETS[board]
    if directory.is_symlink() or directory.parent.is_symlink():
        raise ValueError(f"Unexpected symlink: {directory}")
    ftab = read_hex(directory / f"{target.chip.lower()}x_ftab.hex", FTAB_START, CODE_START)
    if firmware.digest(ftab) != FTAB_SHA256:
        raise ValueError(f"{board}: unexpected FTAB partition layout or content")
    app = read_hex(directory / "zephyr.hex", CODE_START, FLASH_END)
    if len(app) < 8 or banner.encode("ascii") not in app:
        raise ValueError(f"Expected firmware banner: {banner}")
    stack, reset = struct.unpack_from("<II", app)
    if not 0x20000000 < stack <= 0x2007FC00 or stack % 8:
        raise ValueError("Invalid initial stack for HPSYS SRAM")
    if not reset & 1 or not CODE_START + 8 <= reset < CODE_START + len(app):
        raise ValueError("Invalid Cortex-M reset vector")

    # Never pass artifact-supplied commands or addresses to a flash transport.
    # All three manifests refer to the same two validated binary payloads.
    jlink_device = f"{target.chip}X_NOR"
    files = [
        {"path": "ftab.bin", "address": hex(FTAB_START)},
        {"path": "zephyr.bin", "address": hex(CODE_START)},
    ]
    config = {"chip": target.chip, "memory": "NOR", "write_flash": {"verify": True, "files": files}}
    jlink = ""
    uart = f"[FILE_INFO]\nDEV_TYPE={jlink_device}\nFILE_NUM={len(files)}\n"
    for index, item in enumerate(files):
        jlink += f"loadbin {item['path']} {item['address']}\n"
        uart += f"FILE_NAME_{index}={item['path']}\nFILE_ADDR_{index}={item['address']}\n"
    with TemporaryDirectory() as tmp:
        root = Path(tmp)
        (root / "ftab.bin").write_bytes(ftab)
        (root / "zephyr.bin").write_bytes(app)
        (root / "sftool_param.json").write_text(json.dumps(config), encoding="utf-8")
        (root / "download.jlink").write_text(jlink, encoding="utf-8")
        (root / "downfile.ini").write_text(uart, encoding="utf-8")
        return firmware.build_package(
            tmp, {"platform": target.platform, "board": board, "jlink_device": jlink_device}
        )
