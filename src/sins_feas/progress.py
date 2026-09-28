"""Compact stderr progress display; stdout remains machine-readable."""

from __future__ import annotations

import os
import sys
from typing import TextIO


class Progress:
    """Update one terminal line per stage; write one final line to redirected logs."""

    def __init__(self, enabled: bool = False, stream: TextIO | None = None) -> None:
        self.enabled = enabled
        self.stream = stream or sys.stderr
        self.terminal = self.stream.isatty()
        self.color = self.terminal and "NO_COLOR" not in os.environ and (
            os.environ.get("TERM") != "dumb")
        self.name = ""
        self.total = 0
        self.done = 0
        self.active = False

    def stage(self, name: str, total: int) -> None:
        if not self.enabled:
            return
        if total < 0:
            raise ValueError("progress total must be nonnegative")
        if self.active:
            self._finish()
        self.name, self.total, self.done = name, total, 0
        self.active = True
        if total == 0:
            self._finish()
        elif self.terminal:
            self._write(final=False)

    def advance(self) -> None:
        if not self.enabled or not self.active:
            return
        self.done = min(self.done + 1, self.total)
        if self.done == self.total:
            self._finish()
        elif self.terminal:
            self._write(final=False)

    def _finish(self) -> None:
        self._write(final=True)
        self.active = False

    def _write(self, *, final: bool) -> None:
        width = 24
        filled = width if self.total == 0 else width * self.done // self.total
        fill, empty = "━" * filled, "─" * (width - filled)
        label = f"{self.name:<31}"
        if self.color:
            label = f"\x1b[36m{label}\x1b[0m"
            fill = f"\x1b[32m{fill}\x1b[0m"
            empty = f"\x1b[90m{empty}\x1b[0m"
        symbol = "✓" if self.done == self.total else "›"
        percent = 100 if self.total == 0 else 100 * self.done // self.total
        line = f"  {symbol} {label}  {fill}{empty}  {percent:3d}%  {self.done}/{self.total}"
        if self.terminal:
            self.stream.write("\r\x1b[2K" + line + ("\n" if final else ""))
        elif final:
            self.stream.write(line + "\n")
        self.stream.flush()
