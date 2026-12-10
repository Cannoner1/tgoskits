#!/usr/bin/env bash
set -euo pipefail

MANIFEST="os/arceos/rv32-mmode-rtos/Cargo.toml"
TARGET="riscv32imac-unknown-none-elf"
ELF="os/arceos/rv32-mmode-rtos/target/${TARGET}/release/rv32-mmode-rtos"

if ! command -v qemu-system-riscv32 >/dev/null 2>&1; then
  apt_get=(apt-get)
  if [[ "$(id -u)" != "0" ]]; then
    apt_get=(sudo -n apt-get)
  fi
  "${apt_get[@]}" update
  DEBIAN_FRONTEND=noninteractive "${apt_get[@]}" install -y --no-install-recommends qemu-system-misc
fi

if ! rustup target list --installed | grep -qx "${TARGET}"; then
  rustup target add "${TARGET}"
fi

qemu-system-riscv32 --version

echo "==> Clippy, build, and QEMU smoke for RV32 M-mode RTOS (qemu-virt)"
cargo clippy --manifest-path "${MANIFEST}" --target "${TARGET}" -- -D warnings
cargo build --manifest-path "${MANIFEST}" --target "${TARGET}" --release
rust-size "${ELF}" || size "${ELF}" || true

timeout 30 qemu-system-riscv32 \
  -machine virt \
  -bios none \
  -nographic \
  -kernel "${ELF}" \
  | tee rv32-qemu.log
grep -q "RV32_MMODE_RTOS_PASSED" rv32-qemu.log

echo "==> Clippy, build, and ELF layout verification for ESP32-P4 (HP L2MEM 768KB)"
cargo clippy --manifest-path "${MANIFEST}" --target "${TARGET}" \
  --no-default-features --features esp32p4 -- -D warnings
cargo build --manifest-path "${MANIFEST}" --target "${TARGET}" \
  --release --no-default-features --features esp32p4
rust-size "${ELF}" || size "${ELF}" || true

python3 - "${ELF}" <<'PY'
import struct
import sys

elf_path = sys.argv[1]
with open(elf_path, "rb") as fh:
    data = fh.read()

HP_L2MEM_ORIGIN = 0x4FF0_0000
HP_L2MEM_END = HP_L2MEM_ORIGIN + 768 * 1024  # 0x4FFC_0000
PT_LOAD = 1
PF_X = 1
EM_RISCV = 243

if len(data) < 52 or data[:4] != b"\x7fELF":
    raise SystemExit(f"ERROR: {elf_path} is not a valid ELF binary")

ei_class, ei_data = data[4], data[5]
if ei_class != 1 or ei_data != 1:
    raise SystemExit(f"ERROR: expected ELF32 little-endian, got class={ei_class} data={ei_data}")

_, e_machine, _, e_entry, e_phoff, _, _, _, e_phentsize, e_phnum = struct.unpack_from(
    "<HHIIIIIHHH", data, 16
)
if e_machine != EM_RISCV:
    raise SystemExit(f"ERROR: expected EM_RISCV ({EM_RISCV}), got {e_machine}")
if e_entry != HP_L2MEM_ORIGIN:
    raise SystemExit(
        f"ERROR: expected ESP32-P4 entry 0x{HP_L2MEM_ORIGIN:08x}, got 0x{e_entry:08x}"
    )

load_segments = []
entry_covered_exec = False
for i in range(e_phnum):
    off = e_phoff + i * e_phentsize
    p_type, p_offset, p_vaddr, p_paddr, p_filesz, p_memsz, p_flags, _ = struct.unpack_from(
        "<IIIIIIII", data, off
    )
    if p_type != PT_LOAD:
        continue
    load_segments.append((p_vaddr, p_paddr, p_filesz, p_memsz, p_flags))
    if p_vaddr != p_paddr:
        raise SystemExit(
            f"ERROR: no-MMU ESP32-P4 PT_LOAD expects vaddr == paddr, got 0x{p_vaddr:08x} != 0x{p_paddr:08x}"
        )
    if p_vaddr < HP_L2MEM_ORIGIN or (p_vaddr + p_memsz) > HP_L2MEM_END:
        raise SystemExit(
            f"ERROR: PT_LOAD [0x{p_vaddr:08x}, 0x{p_vaddr + p_memsz:08x}) escapes HP_L2MEM "
            f"[0x{HP_L2MEM_ORIGIN:08x}, 0x{HP_L2MEM_END:08x})"
        )
    if (p_flags & PF_X) and p_vaddr <= e_entry < (p_vaddr + p_memsz):
        entry_covered_exec = True

if not load_segments:
    raise SystemExit("ERROR: ELF image contains no PT_LOAD segments")
if not entry_covered_exec:
    raise SystemExit(f"ERROR: entry 0x{e_entry:08x} is not inside an executable PT_LOAD segment")

print(f"ESP32-P4 ELF verified: entry=0x{e_entry:08x}, PT_LOAD count={len(load_segments)}")
for idx, (vaddr, paddr, filesz, memsz, flags) in enumerate(load_segments):
    print(
        f"  LOAD[{idx}]: vaddr=0x{vaddr:08x} paddr=0x{paddr:08x} "
        f"filesz=0x{filesz:x} memsz=0x{memsz:x} flags=0x{flags:x}"
    )
PY
