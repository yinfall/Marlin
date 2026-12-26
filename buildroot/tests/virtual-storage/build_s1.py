#!/usr/bin/env python3
"""Build the S1 F401 integration profile without modifying the working configs."""
from hashlib import sha256
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import urllib.request

ROOT = Path(__file__).resolve().parents[3]
REV = "d87024602c33cc8511d8d5a6e4a3b3de1e3b20b1"
BASE = f"https://raw.githubusercontent.com/MarlinFirmware/Configurations/{REV}/config/examples/Creality/Ender-3%20S1/STM32F4/"
HASHES = {
    "Configuration.h": "92d72c858253477e6345d30f6d4afc2f4124d548b571ad00dcd96bcec7431dbf",
    "Configuration_adv.h": "ff1f15daef5b78d94ed23c3a9ec11c2e2ce677bba1fbdeb1d7ffe829d07eb5c4",
}
ENV = "STM32F401RC_creality"


def configure(dest, cache):
    cache.mkdir(parents=True, exist_ok=True)
    for name, digest in HASHES.items():
        path = cache / name
        if path.is_file():
            data = path.read_bytes()
        else:
            with urllib.request.urlopen(BASE + name, timeout=30) as response:
                data = response.read()
        if sha256(data).hexdigest() != digest:
            raise ValueError(f"Unexpected upstream configuration contents: {path}")
        path.write_bytes(data)
        text = data.decode("utf-8")
        if name == "Configuration.h":
            text = text.replace('"Ender-3 S1 - ABL F4"', '"Ender-3 S1 VS01"')
            # A first boot must not overwrite incompatible factory settings.
            for key in ("EEPROM_AUTO_INIT", "EEPROM_INIT_NOW"):
                text = text.replace("#define " + key, "//#define " + key)
            text = text.replace("#define DWIN_CREALITY_LCD_JYERSUI", "//#define DWIN_CREALITY_LCD_JYERSUI")
            text = text.replace("#define LCD_BED_TRAMMING", "//#define LCD_BED_TRAMMING")
            # CR Touch: 3 mm travel clearance + 1 mm in HS mode, 2 mm on the second tap.
            # Keep G28's initial lift independent of the reduced G29 travel clearance.
            text = text.replace("//#define Z_CLEARANCE_FOR_HOMING  4", "#define Z_CLEARANCE_FOR_HOMING  5")
            text = text.replace("#define Z_CLEARANCE_BETWEEN_PROBES  5", "#define Z_CLEARANCE_BETWEEN_PROBES  3")
            text = text.replace("#define Z_CLEARANCE_MULTI_PROBE     5", "#define Z_CLEARANCE_MULTI_PROBE     2")
            text = text.replace("#define Z_PROBE_FEEDRATE_FAST  (4*60)", "#define Z_PROBE_FEEDRATE_FAST  (8*60)")
            text = text.replace("#define Z_PROBE_FEEDRATE_SLOW (Z_PROBE_FEEDRATE_FAST / 2)", "#define Z_PROBE_FEEDRATE_SLOW (2*60)")
            text = text.replace("#define DEFAULT_MAX_FEEDRATE          { 500, 500, 5, 50 }",
                                "#define DEFAULT_MAX_FEEDRATE          { 500, 500, 12, 50 }")
            # High-speed motion ceiling (controlled per-feature via slicer M204 / M493 / M900)
            text = text.replace("#define S_CURVE_ACCELERATION", "//#define S_CURVE_ACCELERATION")
            text = text.replace(
                "#define DEFAULT_MAX_ACCELERATION      { 1000, 1000, 200, 2500 }",
                "#define DEFAULT_MAX_ACCELERATION      { 4000, 3000, 400, 5000 }",
            )
            # M201 uses an independent ceiling, including when restoring existing machines.
            text = text.replace("#define MAX_ACCEL_EDIT_VALUES       { 6000, 6000, 200, 20000 }",
                                "#define MAX_ACCEL_EDIT_VALUES       { 6000, 6000, 400, 20000 }")
            text = text.replace("#define DEFAULT_ACCELERATION           500", "#define DEFAULT_ACCELERATION          2000")
            text = text.replace("#define DEFAULT_RETRACT_ACCELERATION   500", "#define DEFAULT_RETRACT_ACCELERATION  1500")
            text = text.replace("#define DEFAULT_TRAVEL_ACCELERATION   1000", "#define DEFAULT_TRAVEL_ACCELERATION   2500")
            text = text.replace("#define DEFAULT_EJERK  5.0", "#define DEFAULT_EJERK 10.0")
        else:
            text = text.replace("#define BLTOUCH_HS_EXTRA_CLEARANCE    7", "#define BLTOUCH_HS_EXTRA_CLEARANCE    1")
            # No auto#.g at boot and no automatic XY homing on a lost link.
            text = text.replace("//#define NO_SD_AUTOSTART", "#define NO_SD_AUTOSTART")
            text = text.replace(r'#define EVENT_GCODE_SD_ABORT "G28XY\nM84"', '#define EVENT_GCODE_SD_ABORT "M84"')
            text = text.replace("#define SDCARD_SORT_ALPHA", "//#define SDCARD_SORT_ALPHA")
            # Hold a worst-case escaped frame even if idle is delayed during a read.
            text = text.replace("//#define RX_BUFFER_SIZE 1024", "#define RX_BUFFER_SIZE 2048")
            # Largest escaped VS request is 226 bytes including both flags.
            text = text.replace("#define TX_BUFFER_SIZE 32", "#define TX_BUFFER_SIZE 256")
            # Enable stable Marlin 2.1.3 Input Shaping (M593) + Smooth Linear Advance (E-sync)
            text = text.replace("//#define INPUT_SHAPING_X", "#define INPUT_SHAPING_X")
            text = text.replace("//#define INPUT_SHAPING_Y", "#define INPUT_SHAPING_Y")
            text = text.replace("#define SHAPING_FREQ_X  40.0", "#define SHAPING_FREQ_X  45.0")
            text = text.replace("#define SHAPING_FREQ_Y  40.0", "#define SHAPING_FREQ_Y  35.0")
            text = text.replace("//#define SHAPING_MIN_FREQ  20.0", "#define SHAPING_MIN_FREQ  20.0")
            text = text.replace("//#define SHAPING_MAX_STEPRATE 10000", "#define SHAPING_MAX_STEPRATE 24000")
            text = text.replace("//#define SMOOTH_LIN_ADVANCE", "#define SMOOTH_LIN_ADVANCE")
            text = text.replace("#define BLOCK_BUFFER_SIZE 16", "#define BLOCK_BUFFER_SIZE 32")
            text = text.replace("#define BUFSIZE 4", "#define BUFSIZE 8")
            text += """
#define LONG_FILENAME_WRITE_SUPPORT
#define VIRTUAL_STORAGE
#define VIRTUAL_STORAGE_SERIAL_PORT 2
#define VIRTUAL_STORAGE_BAUDRATE 250000
#define VIRTUAL_STORAGE_ENCODER
#define VIRTUAL_STORAGE_PULSES 4
"""
        (dest / name).write_bytes(text.encode("utf-8"))


def main():
    out = ROOT / ".pio" / "s1-virtual-storage"
    out.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="s1-vs-") as tmp:
        work = Path(tmp)
        for folder in ("Marlin", "ini", "buildroot"):
            shutil.copytree(ROOT / folder, work / folder, ignore=shutil.ignore_patterns("__pycache__", ".pio"))
        shutil.copy2(ROOT / "platformio.ini", work)
        configure(work / "Marlin", out / REV)
        subprocess.run([sys.executable, "-m", "platformio", "run", "-e", ENV, "-j", "10"],
                       cwd=work, check=True)
        image, = (work / ".pio" / "build" / ENV).glob("firmware*.bin")
        for name in HASHES:
            shutil.copy2(work / "Marlin" / name, out)
        shutil.copy2(image, out / "s1-f401-integration.bin")
        print(f"Integration build only. Verify machine settings before deployment: {out}")


if __name__ == "__main__":
    main()
