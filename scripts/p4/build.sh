#!/usr/bin/env bash
# Build an ArceOS ROM-direct image for ESP32-P4 v3.x.
set -euo pipefail
cd "$(dirname "$(realpath "$0")")/../.."

target_dir=$(realpath -m "${CARGO_TARGET_DIR:-target}")
case "${1:-shell}" in
    hello) preset=esp32p4; package=arceos-esp32p4-hello; image_name=arceos-esp32p4 ;;
    shell) preset=esp32p4-shell; package=arceos-shell; image_name=arceos-esp32p4-shell ;;
    *) echo "Usage: $0 [hello|shell] [1|2]" >&2; exit 2 ;;
esac
smp_args=()
case "${2:-}" in
    "") ;;
    1|2)
        smp_args=(--smp "$2")
        image_name="${image_name}-${2}cpu"
        ;;
    *) echo "Usage: $0 [hello|shell] [1|2]" >&2; exit 2 ;;
esac
elf="$target_dir/riscv32imac-unknown-none-elf/release/$package"
image="$target_dir/p4/$image_name.bin"
host=$(rustc -vV | sed -n 's/^host: //p')
objcopy="$(rustc --print sysroot)/lib/rustlib/$host/bin/llvm-objcopy"

mkdir -p "$(dirname "$image")"
AXBUILD_NO_SNAPSHOT=1 CARGO_TARGET_DIR="$target_dir" cargo xtask arceos build --preset "$preset" "${smp_args[@]}"

"$objcopy" -O binary "$elf" "$image"
if [[ $(od -An -tx1 -N8 "$image" | tr -d ' \n') != 1d04dbae1d04dbae ]] ||
   [[ $(od -An -tx1 -j8192 -N1 "$image" | tr -d ' \n') == e9 ]]; then
    echo "Invalid ESP32-P4 ROM-direct image header" >&2
    exit 1
fi
printf 'ELF: %s\nImage: %s\n' "$elf" "$image"
