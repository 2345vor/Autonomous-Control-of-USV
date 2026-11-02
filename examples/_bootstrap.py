# -*- coding: utf-8 -*-
"""示例脚本公共引导：定位仓库根目录、加载src包、准备输出目录。"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

DATA_DIR = ROOT / "data" / "sea_trials"
OUT_DIR = ROOT / "outputs"
OUT_DIR.mkdir(exist_ok=True)


def plot_style():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({
        "font.family": "serif",
        "font.serif": ["Times New Roman", "DejaVu Serif"],
        "mathtext.fontset": "stix",
        "font.size": 12,
        "axes.linewidth": 1.0,
        "figure.dpi": 150,
        "savefig.dpi": 300,
        "axes.grid": True,
        "grid.linestyle": "--",
        "grid.alpha": 0.4,
    })
    return plt
