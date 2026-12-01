#!/usr/bin/env bash
# Initialise / refresh the T2 west workspace in /workdir. Idempotent.
set -euo pipefail

sudo chown "$(id -u):$(id -g)" /workdir
cd /workdir

if [ ! -d .west ]; then
    west init -l spin
fi

west update --narrow --fetch-opt=--depth=1
west zephyr-export

# STM32C5 target support for pyOCD (flashing; the board's default runner,
# STM32CubeProgrammer, is not in the image). Needs network; skip on failure.
pyocd pack install stm32c542rct6 || echo "pyocd pack install failed; flashing needs it"

# VS Code config lives in the repo (spin/.vscode); the workspace folder is /workdir.
rm -rf /workdir/.vscode
ln -s spin/.vscode /workdir/.vscode

# Register view for the debugger (cortex-debug svdFile), from the pack installed above.
pack=$(ls ~/.local/share/cmsis-pack-manager/STMicroelectronics/stm32c5xx_dfp/*.pack 2>/dev/null | tail -1 || true)
if [ -n "$pack" ]; then
    unzip -o -j -q "$pack" SVD/STM32C542.svd -d /workdir/spin/.vscode
else
    echo "STM32C5 pack not found; no SVD for the debugger"
fi
