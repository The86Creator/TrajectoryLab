"""Interactive CSV plotter for TrajectoryLab simulation output.

Run:
    python -m analysis.plotter

Select a CSV from the output/ folder, choose X and Y columns, then plot.
"""

from __future__ import annotations

import csv
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

import matplotlib

matplotlib.use("TkAgg")
import numpy as np
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
from matplotlib.figure import Figure


def project_root() -> Path:
    return Path(__file__).resolve().parents[1]


def default_output_dirs() -> list[Path]:
    """Prefer output/, also accept outputs/ if present."""
    root = project_root()
    dirs: list[Path] = []
    for name in ("output", "outputs"):
        d = root / name
        if d.is_dir():
            dirs.append(d)
    if not dirs:
        out = root / "output"
        out.mkdir(parents=True, exist_ok=True)
        dirs.append(out)
    return dirs


def list_csv_files(directories: list[Path]) -> list[Path]:
    files: list[Path] = []
    for d in directories:
        files.extend(sorted(d.glob("*.csv")))
    return files


def load_csv_columns(path: Path) -> tuple[list[str], dict[str, np.ndarray]]:
    """Load CSV into column arrays. Non-numeric cells become NaN."""
    with open(path, newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        if not reader.fieldnames:
            raise ValueError(f"No header row in {path}")
        columns = list(reader.fieldnames)
        rows = list(reader)

    data: dict[str, np.ndarray] = {}
    for col in columns:
        values: list[float] = []
        for row in rows:
            raw = (row.get(col) or "").strip()
            if raw == "":
                values.append(float("nan"))
                continue
            try:
                values.append(float(raw))
            except ValueError:
                values.append(float("nan"))
        data[col] = np.asarray(values, dtype=np.float64)
    return columns, data


class PlotterApp(ttk.Frame):
    def __init__(self, master: tk.Tk) -> None:
        super().__init__(master, padding=10)
        self.master.title("TrajectoryLab Plotter")
        self.master.geometry("1100x720")
        self.pack(fill=tk.BOTH, expand=True)

        self.output_dirs = default_output_dirs()
        self.csv_paths: list[Path] = []
        self.columns: list[str] = []
        self.data: dict[str, np.ndarray] = {}
        self.current_path: Path | None = None

        self._build_controls()
        self._build_plot()
        self.refresh_file_list()

    def _build_controls(self) -> None:
        bar = ttk.Frame(self)
        bar.pack(fill=tk.X, pady=(0, 8))

        ttk.Label(bar, text="CSV:").pack(side=tk.LEFT)
        self.file_var = tk.StringVar()
        self.file_combo = ttk.Combobox(
            bar, textvariable=self.file_var, width=40, state="readonly"
        )
        self.file_combo.pack(side=tk.LEFT, padx=(4, 8))
        self.file_combo.bind("<<ComboboxSelected>>", self._on_file_selected)

        ttk.Button(bar, text="Refresh", command=self.refresh_file_list).pack(
            side=tk.LEFT, padx=2
        )
        ttk.Button(bar, text="Browse…", command=self.browse_csv).pack(
            side=tk.LEFT, padx=2
        )

        axis = ttk.Frame(self)
        axis.pack(fill=tk.X, pady=(0, 8))

        ttk.Label(axis, text="X axis:").pack(side=tk.LEFT)
        self.x_var = tk.StringVar()
        self.x_combo = ttk.Combobox(
            axis, textvariable=self.x_var, width=28, state="readonly"
        )
        self.x_combo.pack(side=tk.LEFT, padx=(4, 16))

        ttk.Label(axis, text="Y axis:").pack(side=tk.LEFT)
        self.y_var = tk.StringVar()
        self.y_combo = ttk.Combobox(
            axis, textvariable=self.y_var, width=28, state="readonly"
        )
        self.y_combo.pack(side=tk.LEFT, padx=(4, 16))

        ttk.Label(axis, text="Y2 (optional):").pack(side=tk.LEFT)
        self.y2_var = tk.StringVar(value="(none)")
        self.y2_combo = ttk.Combobox(
            axis, textvariable=self.y2_var, width=28, state="readonly"
        )
        self.y2_combo.pack(side=tk.LEFT, padx=(4, 16))

        ttk.Button(axis, text="Plot", command=self.plot).pack(side=tk.LEFT, padx=4)
        ttk.Button(axis, text="Clear", command=self.clear_plot).pack(side=tk.LEFT)

        self.status_var = tk.StringVar(value="Select a CSV from the output folder.")
        ttk.Label(self, textvariable=self.status_var).pack(fill=tk.X, pady=(0, 6))

    def _build_plot(self) -> None:
        plot_frame = ttk.Frame(self)
        plot_frame.pack(fill=tk.BOTH, expand=True)

        self.figure = Figure(figsize=(8, 5), dpi=100)
        self.ax = self.figure.add_subplot(111)
        self.ax.set_title("TrajectoryLab")
        self.ax.grid(True, alpha=0.3)

        self.canvas = FigureCanvasTkAgg(self.figure, master=plot_frame)
        self.canvas.draw()
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        toolbar = NavigationToolbar2Tk(self.canvas, plot_frame)
        toolbar.update()

    def refresh_file_list(self) -> None:
        self.output_dirs = default_output_dirs()
        self.csv_paths = list_csv_files(self.output_dirs)
        labels = [p.name for p in self.csv_paths]
        self.file_combo["values"] = labels
        if labels:
            current = self.file_var.get()
            if current not in labels:
                self.file_var.set(labels[0])
            self._load_selected_file()
            dirs = ", ".join(str(d.relative_to(project_root())) for d in self.output_dirs)
            self.status_var.set(f"Found {len(labels)} CSV file(s) in {dirs}/")
        else:
            self.file_var.set("")
            self.status_var.set(
                "No CSV files in output/. Run a simulation first, or Browse…"
            )

    def browse_csv(self) -> None:
        initial = self.output_dirs[0] if self.output_dirs else project_root()
        path = filedialog.askopenfilename(
            title="Select simulation CSV",
            initialdir=str(initial),
            filetypes=[("CSV files", "*.csv"), ("All files", "*.*")],
        )
        if not path:
            return
        chosen = Path(path)
        if chosen not in self.csv_paths:
            self.csv_paths.append(chosen)
            self.file_combo["values"] = [p.name for p in self.csv_paths]
        self.file_var.set(chosen.name)
        self.current_path = chosen
        self._load_csv(chosen)

    def _on_file_selected(self, _event: object = None) -> None:
        self._load_selected_file()

    def _load_selected_file(self) -> None:
        name = self.file_var.get()
        if not name:
            return
        for path in self.csv_paths:
            if path.name == name:
                self.current_path = path
                self._load_csv(path)
                return

    def _load_csv(self, path: Path) -> None:
        try:
            columns, data = load_csv_columns(path)
        except Exception as exc:  # noqa: BLE001 — surface in GUI
            messagebox.showerror("Load error", str(exc))
            return

        self.columns = columns
        self.data = data
        self.x_combo["values"] = columns
        self.y_combo["values"] = columns
        self.y2_combo["values"] = ["(none)", *columns]

        if "time_s" in columns:
            self.x_var.set("time_s")
        elif columns:
            self.x_var.set(columns[0])

        if "altitude_m" in columns:
            self.y_var.set("altitude_m")
        elif len(columns) > 1:
            self.y_var.set(columns[1])
        elif columns:
            self.y_var.set(columns[0])

        self.y2_var.set("(none)")
        n = len(next(iter(data.values()))) if data else 0
        self.status_var.set(f"Loaded {path.name} — {n} rows, {len(columns)} columns")
        self.plot()

    def clear_plot(self) -> None:
        self.ax.clear()
        self.ax.grid(True, alpha=0.3)
        self.ax.set_title("TrajectoryLab")
        self.canvas.draw_idle()

    def plot(self) -> None:
        if not self.data:
            messagebox.showinfo("No data", "Load a CSV file first.")
            return

        x_name = self.x_var.get()
        y_name = self.y_var.get()
        y2_name = self.y2_var.get()
        if x_name not in self.data or y_name not in self.data:
            messagebox.showerror("Plot error", "Select valid X and Y columns.")
            return

        x = self.data[x_name]
        y = self.data[y_name]
        mask = np.isfinite(x) & np.isfinite(y)
        if not np.any(mask):
            messagebox.showwarning(
                "No numeric data",
                f"Columns '{x_name}' / '{y_name}' have no overlapping numeric points "
                "(categorical columns cannot be plotted directly).",
            )
            return

        self.ax.clear()
        self.ax.plot(x[mask], y[mask], lw=1.5, label=y_name, color="#1f77b4")
        self.ax.set_xlabel(x_name)
        self.ax.set_ylabel(y_name, color="#1f77b4")
        self.ax.tick_params(axis="y", labelcolor="#1f77b4")
        self.ax.grid(True, alpha=0.3)

        title = self.current_path.name if self.current_path else "TrajectoryLab"
        self.ax.set_title(title)

        if y2_name and y2_name != "(none)" and y2_name in self.data:
            y2 = self.data[y2_name]
            mask2 = np.isfinite(x) & np.isfinite(y2)
            if np.any(mask2):
                ax2 = self.ax.twinx()
                ax2.plot(x[mask2], y2[mask2], lw=1.5, label=y2_name, color="#d62728")
                ax2.set_ylabel(y2_name, color="#d62728")
                ax2.tick_params(axis="y", labelcolor="#d62728")
                lines1, labels1 = self.ax.get_legend_handles_labels()
                lines2, labels2 = ax2.get_legend_handles_labels()
                self.ax.legend(lines1 + lines2, labels1 + labels2, loc="best")
            else:
                self.ax.legend(loc="best")
        else:
            self.ax.legend(loc="best")

        self.figure.tight_layout()
        self.canvas.draw_idle()
        extra = f", {y2_name}" if y2_name not in ("", "(none)") else ""
        self.status_var.set(f"Plotted {y_name} vs {x_name}{extra}")


def main() -> None:
    root = tk.Tk()
    try:
        style = ttk.Style(root)
        if "vista" in style.theme_names():
            style.theme_use("vista")
        elif "clam" in style.theme_names():
            style.theme_use("clam")
    except tk.TclError:
        pass
    PlotterApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
