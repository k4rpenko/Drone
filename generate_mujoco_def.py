import pathlib
import struct
import sys


def extract_exports(dll_path: pathlib.Path) -> list[str]:
    data = dll_path.read_bytes()
    pe_offset = struct.unpack_from("<I", data, 0x3C)[0]
    num_sections = struct.unpack_from("<H", data, pe_offset + 6)[0]
    opt_header_size = struct.unpack_from("<H", data, pe_offset + 20)[0]
    magic = struct.unpack_from("<H", data, pe_offset + 24)[0]

    # Export directory RVA is at offset 112 for PE32+ (64-bit), 96 for PE32 (32-bit)
    export_dir_offset = 112 if magic == 0x20B else 96
    export_rva = struct.unpack_from("<I", data, pe_offset + 24 + export_dir_offset)[0]

    sections = [
        struct.unpack_from("<8sIIIIII", data, pe_offset + 24 + opt_header_size + i * 40)
        for i in range(num_sections)
    ]

    def rva_to_offset(rva: int) -> int:
        for _, vsize, vaddr, raw_size, raw_ptr, _, _ in sections:
            if vaddr <= rva < vaddr + max(vsize, raw_size):
                return rva - vaddr + raw_ptr
        raise ValueError(f"RVA {hex(rva)} not found in any section")

    exp_off = rva_to_offset(export_rva)
    _, _, _, _, _, _, num_names, _, names_rva, _ = struct.unpack_from("<IIIIIIIIII", data, exp_off)
    names_off = rva_to_offset(names_rva)

    exports = []
    for i in range(num_names):
        name_rva = struct.unpack_from("<I", data, names_off + i * 4)[0]
        name_off = rva_to_offset(name_rva)
        name = data[name_off:].split(b"\0", 1)[0].decode("ascii")
        exports.append(name)
    return exports


def main() -> None:
    if len(sys.argv) != 3:
        sys.exit("Usage: generate_mujoco_def.py <mujoco.dll> <output.def>")

    dll_path = pathlib.Path(sys.argv[1])
    out_path = pathlib.Path(sys.argv[2])
    exports = extract_exports(dll_path)

    lines = [f"LIBRARY {dll_path.name}", "EXPORTS"]
    lines.extend(f"    {name}" for name in exports)
    out_path.write_text("\n".join(lines) + "\n", encoding="ascii")
    print(f"Generated {out_path} with {len(exports)} exports.")


if __name__ == "__main__":
    main()
