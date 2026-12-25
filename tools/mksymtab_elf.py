#!/usr/bin/env python3
############################################################################
# tools/mksymtab_elf.py
#
# SPDX-License-Identifier: Apache-2.0
#
# Generate a NuttX struct symtab_s table with symbolic (&sym) references
# from a linked ELF binary's .symtab section (two-pass link).
############################################################################

import argparse
import keyword
import re
import sys

from elftools.elf.elffile import ELFFile
from elftools.elf.sections import SymbolTableSection

SHF_ALLOC = 0x2
VALID_IDENT = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*$")

C_KEYWORDS = {
    "auto", "break", "case", "char", "const", "continue", "default", "do",
    "double", "else", "enum", "extern", "float", "for", "goto", "if",
    "inline", "int", "long", "register", "restrict", "return", "short",
    "signed", "sizeof", "static", "struct", "switch", "typedef", "union",
    "unsigned", "void", "volatile", "while", "_Alignas", "_Alignof",
    "_Atomic", "_Bool", "_Complex", "_Generic", "_Imaginary", "_Noreturn",
    "_Static_assert", "_Thread_local",
}

EXCLUDE_EXACT = {
    "g_nuvi_symtab",
    "g_nuvi_nsymbols",
    "_stext",
    "_etext",
    "_sdata",
    "_edata",
    "_sbss",
    "_ebss",
    "_eronly",
    "_sinit",
    "_einit",
    "__exidx_start",
    "__exidx_end",
    "_sctors",
    "_ectors",
    "_sdtors",
    "_edtors",
    "_srodata",
    "_erodata",
    "__start",
    "_start",
    "main",
    "__bss_start__",
    "__bss_end__",
    "__end__",
    "_end",
    "end",
    "_stack",
}


def write_stub(outfile, array_name, count_name):
    with open(outfile, "w", encoding="utf-8") as f:
        f.write("#include <stddef.h>\n")
        f.write("#include <nuttx/compiler.h>\n")
        f.write("#include <nuttx/symtab.h>\n\n")
        f.write(f"const struct symtab_s {array_name}[1] = {{ {{ NULL, NULL }} }};\n")
        f.write(f"int {count_name} = 0;\n")


def extract_symbols(elffile, array_name, count_name):
    excluded = set(EXCLUDE_EXACT) | {array_name, count_name}
    names = set()

    with open(elffile, "rb") as f:
        elf = ELFFile(f)
        symtab = None
        for sec in elf.iter_sections():
            if isinstance(sec, SymbolTableSection) and sec.name == ".symtab":
                symtab = sec
                break
        if symtab is None:
            raise RuntimeError(f"no .symtab section in {elffile}")

        for sym in symtab.iter_symbols():
            if sym["st_info"]["bind"] != "STB_GLOBAL":
                continue
            if sym["st_info"]["type"] not in ("STT_FUNC", "STT_OBJECT", "STT_NOTYPE"):
                continue
            shndx = sym["st_shndx"]
            if not isinstance(shndx, int):
                continue
            sec = elf.get_section(shndx)
            if (sec["sh_flags"] & SHF_ALLOC) == 0:
                continue
            name = sym.name
            if not name or name in excluded or name in C_KEYWORDS:
                continue
            if not VALID_IDENT.match(name):
                continue
            names.add(name)

    return sorted(names)


def write_table(outfile, names, array_name, count_name):
    with open(outfile, "w", encoding="utf-8") as f:
        f.write("struct symtab_s\n{\n")
        f.write("  const char *sym_name;\n")
        f.write("  const void *sym_value;\n")
        f.write("};\n\n")
        for name in names:
            f.write(f"extern char {name};\n")
        f.write(f"\nconst struct symtab_s {array_name}[] =\n{{\n")
        for name in names:
            f.write(f'  {{ "{name}", (const void *)&{name} }},\n')
        f.write("};\n\n")
        f.write(
            f"int {count_name} = "
            f"(int)(sizeof({array_name}) / sizeof({array_name}[0]));\n"
        )


def main():
    p = argparse.ArgumentParser(description="Generate NuttX symtab from ELF .symtab")
    p.add_argument("--stub", action="store_true", help="Write empty stub table")
    p.add_argument("--array", default="g_nuvi_symtab", help="Array symbol name")
    p.add_argument("--count", default="g_nuvi_nsymbols", help="Count symbol name")
    p.add_argument("elffile", help="Input ELF file (ignored with --stub)")
    p.add_argument("outfile", help="Output C file")
    args = p.parse_args()

    if args.stub:
        write_stub(args.outfile, args.array, args.count)
        return

    names = extract_symbols(args.elffile, args.array, args.count)
    write_table(args.outfile, names, args.array, args.count)
    print(f"mksymtab_elf: exported {len(names)} symbols -> {args.outfile}")


if __name__ == "__main__":
    main()
