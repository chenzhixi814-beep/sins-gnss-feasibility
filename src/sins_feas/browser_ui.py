"""Shared controls for self-contained observation and navigation charts."""

from __future__ import annotations

from html import escape


def sidebar(groups: tuple, first_kind: str, button_class: str,
            data_attribute: str, *, aria_label: str = "") -> str:
    label = f' aria-label="{escape(aria_label)}"' if aria_label else ""
    parts = [f'<aside class="sidebar"{label}><div class="sidebar-title">Select variable</div>']
    for heading, entries in groups:
        parts.append(f'<div class="nav-group"><h3>{escape(heading)}</h3>')
        for text, kind in entries:
            active = kind == first_kind
            parts.append(
                f'<button type="button" class="{button_class}{" active" if active else ""}" '
                f'data-{data_attribute}="{escape(kind)}" '
                f'aria-pressed="{str(active).lower()}">{escape(text)}</button>')
        parts.append("</div>")
    parts.append("</aside>")
    return "".join(parts)


def panel_header(eyebrow: str, label: str, current_id: str, reset_id: str) -> str:
    return ('<div class="panel-head"><div><div class="eyebrow">' + escape(eyebrow) +
            '</div><h2 id="' + current_id + '">' + escape(label) + '</h2></div>' +
            '<button class="reset" id="' + reset_id +
            '" type="button">Reset view</button></div>')


VARIABLE_SCRIPT = """
    function selectVariable(plot, buttons, button, kinds, count, labels, currentId, layout) {
        const kind = button.dataset.kind || button.dataset.error;
        const index = kinds.indexOf(kind);
        const visible = Array.from({length: kinds.length * count},
            (_, trace) => Math.floor(trace / count) === index);
        Plotly.update(plot, {visible}, layout(kind));
        document.getElementById(currentId).textContent = labels[kind];
        buttons.forEach(item => {
            const active = item === button;
            item.classList.toggle("active", active);
            item.setAttribute("aria-pressed", String(active));
        });
        return index;
    }
"""
