#!/bin/bash
set -euo pipefail
cd -- "$(dirname -- "$0")"

host="${1:-jetson@10.10.16.180}"
if [[ ! "$host" =~ ^[A-Za-z0-9_][A-Za-z0-9_.-]*@[A-Za-z0-9][A-Za-z0-9.-]*$ ]]; then
    echo "Expected a Jetson SSH address in USER@HOST format." >&2
    exit 1
fi

bundles="$HOME/Library/Application Support/stm32cube/bundles"
toolchain="$bundles/gnu-tools-for-stm32/14.3.1+st.2/bin"
cmake="$bundles/cmake/4.3.1+st.1/CMake.app/Contents/bin/cmake"
export PATH="$toolchain:$bundles/ninja/1.13.2+st.1/bin:$PATH"

"$cmake" --preset Debug
"$cmake" --build --preset Debug
image=build/Debug/f411.bin
"$toolchain/arm-none-eabi-objcopy" -O binary build/Debug/f411.elf "$image"

# SSH carries the binary on stdin. The temporary Jetson files are cleaned up on exit.
remote_program=$(cat <<'PY'
from pathlib import Path
import subprocess
import sys
import tempfile

if subprocess.run(["pgrep", "-x", "serial_bridge"], stdout=subprocess.DEVNULL).returncode == 0:
    raise SystemExit("Stop serial_bridge before updating the STM32.")

serial, address = sys.argv[1:]
image = sys.stdin.buffer.read(512 * 1024 + 1)
if not 0 < len(image) <= 512 * 1024:
    raise SystemExit("Invalid STM32F411RE firmware size.")

with tempfile.TemporaryDirectory(prefix="f411-flash-") as directory:
    source = Path(directory) / "firmware.bin"
    readback = Path(directory) / "readback.bin"
    source.write_bytes(image)
    commands = ["st-flash", "--serial", serial]
    subprocess.run(commands + ["write", str(source), address], check=True)
    subprocess.run(commands + ["read", str(readback), address, hex(len(image))], check=True)
    if readback.read_bytes() != image:
        raise SystemExit("Flash readback differs from the firmware image.")
    subprocess.run(commands + ["reset"], check=True)
    print(f"STM32 flash verified: {len(image)} bytes at {address}.")
PY
)

/usr/bin/ssh -T -o StrictHostKeyChecking=yes -o ConnectTimeout=5 "$host" \
    "python3 -c '$remote_program' 066DFF3134584B3043195748 0x08000000" < "$image"
