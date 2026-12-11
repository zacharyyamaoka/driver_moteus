"""PC -> (function, file:line) for the moteus ELF, via pyelftools (DWARF line table + symtab)."""
from __future__ import annotations

import bisect
from functools import lru_cache
from pathlib import Path

from elftools.elf.elffile import ELFFile


class Symbolizer:
    def __init__(self, elf_path: str | Path):
        self._file = open(elf_path, "rb")
        elf = ELFFile(self._file)
        funcs = []
        for sym in elf.get_section_by_name(".symtab").iter_symbols():
            if sym["st_info"]["type"] == "STT_FUNC" and sym["st_value"]:
                start = sym["st_value"] & ~1
                funcs.append((start, start + max(sym["st_size"], 1), sym.name))
        funcs.sort()
        self._func_starts = [f[0] for f in funcs]
        self._funcs = funcs
        self._by_name = {}
        for start, _, name in funcs:
            self._by_name.setdefault(name, start)
        self._elf = elf
        self._lines: list[tuple[int, str, int]] | None = None
        self._line_addrs: list[int] = []

    def _load_lines(self) -> None:
        rows = []
        dwarf = self._elf.get_dwarf_info()
        for cu in dwarf.iter_CUs():
            lp = dwarf.line_program_for_CU(cu)
            if lp is None:
                continue
            files = lp["file_entry"]
            dirs = lp["include_directory"]
            version = lp.header.version
            for entry in lp.get_entries():
                st = entry.state
                if st is None or st.end_sequence:
                    continue
                idx = st.file if version >= 5 else st.file - 1
                if not 0 <= idx < len(files):
                    continue
                fe = files[idx]
                name = fe.name.decode(errors="replace")
                d = fe.dir_index if version >= 5 else fe.dir_index - 1
                if 0 <= d < len(dirs) and not name.startswith("/"):
                    name = dirs[d].decode(errors="replace") + "/" + name
                rows.append((st.address, name, st.line))
        rows.sort()
        self._lines = rows
        self._line_addrs = [r[0] for r in rows]

    def address(self, name: str) -> int | None:
        return self._by_name.get(name)

    @lru_cache(maxsize=None)
    def function(self, pc: int) -> str:
        pc &= ~1
        i = bisect.bisect_right(self._func_starts, pc) - 1
        if i >= 0 and self._funcs[i][0] <= pc < self._funcs[i][1]:
            return self._funcs[i][2]
        return "?"

    @lru_cache(maxsize=None)
    def line(self, pc: int) -> str:
        if self._lines is None:
            self._load_lines()
        pc &= ~1
        i = bisect.bisect_right(self._line_addrs, pc) - 1
        if i < 0:
            return "?"
        _, name, line = self._lines[i]
        return f"{name}:{line}"
