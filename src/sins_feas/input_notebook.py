from __future__ import annotations

import json
from pathlib import Path

NOTEBOOK_NAME = "plot_input_data.ipynb"


def _source(text: str) -> list[str]:
    """Convert cell text to the line-oriented form used by notebook JSON."""
    return text.splitlines(keepends=True)


def write_input_plot_notebook(directory: Path) -> Path:
    """Write a self-contained notebook that plots every numeric input-data column."""
    directory = directory.resolve()
    directory.mkdir(parents=True, exist_ok=True)
    input_path = repr(str(directory))
    notebook = {
        "cells": [
            {
                "cell_type": "markdown",
                "metadata": {},
                "source": _source(
                    "# Input data curves\n\n"
                    "This notebook discovers tabular data files in this `input/` directory and "
                    "plots every numeric data column. When `time_s` exists it is used as the "
                    "horizontal axis; otherwise the sample index is used. Run all cells after "
                    "regenerating the inputs.\n"
                ),
            },
            {
                "cell_type": "code",
                "execution_count": None,
                "metadata": {},
                "outputs": [],
                "source": _source(
                    "from pathlib import Path\n"
                    "import numpy as np\n"
                    "import matplotlib.pyplot as plt\n\n"
                    f"INPUT_DIR = Path({input_path})\n"
                    "DATA_SUFFIXES = {'.tsv', '.csv', '.txt', '.dat'}\n"
                    "data_files = sorted(\n"
                    "    path for path in INPUT_DIR.iterdir()\n"
                    "    if path.is_file() and path.suffix.lower() in DATA_SUFFIXES\n"
                    ")\n"
                    "if not data_files:\n"
                    "    raise FileNotFoundError(f'No tabular data files found in {INPUT_DIR}')\n\n"
                    "print(f'Input directory: {INPUT_DIR}')\n"
                    "print('Data files:', ', '.join(path.name for path in data_files))\n"
                ),
            },
            {
                "cell_type": "code",
                "execution_count": None,
                "metadata": {},
                "outputs": [],
                "source": _source(
                    "def load_table(path):\n"
                    "    delimiter = '\\t' if path.suffix.lower() == '.tsv' else (\n"
                    "        ',' if path.suffix.lower() == '.csv' else None\n"
                    "    )\n"
                    "    table = np.genfromtxt(\n"
                    "        path, delimiter=delimiter, names=True, dtype=None, encoding='utf-8'\n"
                    "    )\n"
                    "    if table.dtype.names is None:\n"
                    "        raise ValueError(f'{path.name} does not have a readable header')\n"
                    "    return np.atleast_1d(table)\n\n"
                    "for path in data_files:\n"
                    "    table = load_table(path)\n"
                    "    numeric_columns = [\n"
                    "        name for name in table.dtype.names\n"
                    "        if np.issubdtype(np.asarray(table[name]).dtype, np.number)\n"
                    "    ]\n"
                    "    if not numeric_columns:\n"
                    "        print(f'Skipping {path.name}: no numeric columns')\n"
                    "        continue\n\n"
                    "    x_name = 'time_s' if 'time_s' in numeric_columns else 'sample_index'\n"
                    "    x = np.asarray(table['time_s'], dtype=float) if x_name == 'time_s' else (\n"
                    "        np.arange(len(table))\n"
                    "    )\n"
                    "    plotted_columns = [name for name in numeric_columns if name != 'time_s']\n"
                    "    if not plotted_columns:\n"
                    "        plotted_columns = numeric_columns\n"
                    "    figure, axes = plt.subplots(\n"
                    "        len(plotted_columns), 1, figsize=(12, 2.4 * len(plotted_columns)),\n"
                    "        sharex=True, constrained_layout=True, squeeze=False\n"
                    "    )\n"
                    "    for axis, name in zip(axes[:, 0], plotted_columns):\n"
                    "        axis.plot(x, np.asarray(table[name], dtype=float), linewidth=0.8)\n"
                    "        axis.set_ylabel(name)\n"
                    "        axis.grid(True, alpha=0.25)\n"
                    "    axes[-1, 0].set_xlabel(x_name)\n"
                    "    figure.suptitle(f'{path.name} — {len(table):,} samples')\n"
                    "    plt.show()\n\n"
                    "    shown = ', '.join(plotted_columns)\n"
                    "    print(f'{path.name}: plotted {shown}; {x_name} is the x-axis')\n"
                ),
            },
        ],
        "metadata": {
            "kernelspec": {
                "display_name": "Python 3",
                "language": "python",
                "name": "python3",
            },
            "language_info": {"name": "python", "version": "3.12"},
        },
        "nbformat": 4,
        "nbformat_minor": 5,
    }
    destination = directory / NOTEBOOK_NAME
    destination.write_text(
        json.dumps(notebook, ensure_ascii=False, indent=1) + "\n", encoding="utf-8"
    )
    return destination
