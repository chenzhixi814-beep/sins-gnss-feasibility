"""Progress output stays readable in terminals and redirected logs."""

from __future__ import annotations

from io import StringIO

from sins_feas.progress import Progress


class TerminalBuffer(StringIO):
    def isatty(self) -> bool:
        return True


def test_terminal_progress_reuses_one_line_per_stage(monkeypatch):
    monkeypatch.setenv("NO_COLOR", "1")
    stream = TerminalBuffer()
    progress = Progress(True, stream)
    progress.stage("Observation trials", 3)
    progress.advance()
    progress.advance()
    progress.advance()
    progress.stage("Navigation trials", 1)
    progress.advance()
    output = stream.getvalue()
    assert output.count("\n") == 2
    assert output.count("\r\x1b[2K") == 6
    assert "Observation trials" in output and "Navigation trials" in output
    assert output.count("100%") == 2
    assert "\x1b[36m" not in output


def test_redirected_progress_writes_one_final_line_per_stage():
    stream = StringIO()
    progress = Progress(True, stream)
    progress.stage("Observation trials", 3)
    progress.advance()
    progress.advance()
    progress.advance()
    progress.stage("No trials", 0)
    lines = stream.getvalue().splitlines()
    assert len(lines) == 2
    assert "Observation trials" in lines[0] and "3/3" in lines[0]
    assert "No trials" in lines[1] and "0/0" in lines[1]
    assert all("100%" in line for line in lines)
