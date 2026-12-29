#!/usr/bin/env python3
"""Plot the three controller trials, aligned to the recorded launch packet.

Examples (run from any directory):
    python3 legacy/plot_controller_comparison.py
    python3 legacy/plot_controller_comparison.py --before 1 --after 3
    python3 legacy/plot_controller_comparison.py --files a.csv b.csv c.csv \
        --labels "Fixed" "Current FF" "Current FF + reset" --export --out-dir /tmp/plots

Requires numpy and matplotlib. CSV command markers are written BEFORE their
numeric packet by BLE/GUI/gui.py, so each marker takes the NEXT packet's time.
CBF is deliberately not inferred from rod position; these logs have no CBF flag.
Only currentFFwithoutreset.csv has displayed theta, rod position and yaw rate
multiplied by -1.
No smoothing, angle-zero adjustment, or time interpolation is applied.
Opens interactive windows by default; drag each subplot to pan, scroll to zoom,
and double-click to reset. Files are written only when --export is supplied.
"""
from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
import json
import io
import os
from pathlib import Path
import re
import tempfile

# Keep matplotlib's cache writable, including on machines without ~/.matplotlib.
os.environ.setdefault("MPLCONFIGDIR", str(Path(tempfile.gettempdir()) / "unicycle-matplotlib"))
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_FILES = [ROOT / "data" / f"{name}.csv" for name in (
    "fixedwithoutreset", "currentFFwithoutreset", "currentFFwithreset")]
DEFAULT_LABELS = ["Fixed / no reset", "Current FF / no reset", "Current FF / theta reset"]
COLORS = ["#2864A5", "#D45454", "#14877C", "#8861A9", "#B78227"]
SIGNALS = [(1, "Lean angle", r"$\theta$ (deg)", 180 / np.pi),
           (9, "Rod position", r"$r$ (mm)", 1000),
           (3, "Pendulum angle", r"$\gamma$ (deg)", 180 / np.pi),
           (6, "Forward speed", r"$v$ (m/s)", None),
           (8, "Yaw rate", r"$\dot{\psi}$ (rad/s)", 1.0),
           (6, "Wheel angular rate", r"$\dot{\phi}$ (rad/s)", 1.0)]


@dataclass
class Event:
    name: str
    timestamp: float
    source_line: int


@dataclass
class Trial:
    path: Path
    label: str
    data: np.ndarray
    events: list[Event]
    launch: float
    theta_sign: float = 1.0
    rod_sign: float = 1.0
    yaw_sign: float = 1.0


def read_trial(path: Path, label: str, launch_index: int = 1) -> Trial:
    rows: list[list[float]] = []
    events: list[Event] = []
    pending: list[tuple[str, int]] = []
    with path.open(encoding="utf-8-sig", newline="") as handle:
        for line_no, line in enumerate(handle, 1):
            line = line.replace(r"\r\n", "").strip()
            if not line:
                continue
            match = re.fullmatch(r"---\s*CHIP CMD:\s*(.*?)\s*---", line)
            if match:
                pending.append((match.group(1).strip(), line_no))
                continue
            fields = next(csv.reader([line]))
            if fields[0].strip() == "Timestamp":
                continue
            try:
                values = [float(value) for value in fields[:11]]
            except ValueError as error:
                raise ValueError(f"{path}:{line_no}: unrecognized data row") from error
            if len(values) != 11 or not np.all(np.isfinite(values)):
                raise ValueError(f"{path}:{line_no}: expected 11 finite state values")
            if rows and values[0] <= rows[-1][0]:
                raise ValueError(f"{path}:{line_no}: clock reset/duplicate; split the sessions first")
            for name, source_line in pending:
                events.append(Event(name, values[0], source_line))
            pending.clear()
            rows.append(values)
    if pending:
        raise ValueError(f"{path}: trailing command has no following telemetry timestamp")
    if len(rows) < 2:
        raise ValueError(f"{path}: fewer than two telemetry packets")
    launches = [event for event in events if event.name == "LAUNCH BEGIN"]
    if len(launches) < launch_index:
        raise ValueError(f"{path}: launch #{launch_index} not found ({len(launches)} available)")
    return Trial(path.resolve(), label, np.asarray(rows), events, launches[launch_index - 1].timestamp,
                 *([-1.0] * 3 if path.stem == "currentFFwithoutreset" else [1.0] * 3))


def selected(trial: Trial, before: float, after: float) -> tuple[np.ndarray, np.ndarray]:
    time = trial.data[:, 0] - trial.launch
    keep = (time >= -before) & (time <= after)
    if np.count_nonzero(keep) < 2:
        raise ValueError(f"{trial.path}: requested window contains fewer than two packets")
    return time[keep], trial.data[keep]


def signal_values(data: np.ndarray, column: int, scale: float | None, radius: float,
                  theta_sign: float = 1.0, rod_sign: float = 1.0,
                  yaw_sign: float = 1.0) -> np.ndarray:
    values = data[:, column] * (radius if scale is None else scale)
    if column == 1:
        values = values * theta_sign
    if column == 9:
        values = values * rod_sign
    if column == 8:
        values = values * yaw_sign
    if column == 3:
        # Do not draw a spurious diagonal line through a +/-180 degree wrap.
        values = values.copy()
        values[np.r_[False, np.abs(np.diff(values)) > 180]] = np.nan
    return values


def style_axis(ax, before: float, after: float) -> None:
    ax.set_facecolor("#FAFBFD")
    ax.grid(color="#DDE3EA", linewidth=.65, alpha=.9)
    ax.set_axisbelow(True)
    ax.axhline(0, color="#AEB7C3", linewidth=.7, zorder=1)
    ax.axvline(0, color="#1E293B", linewidth=1.15, linestyle=(0, (4, 3)), zorder=4)
    ax.set_xlim(-before, after)
    ax.spines[["top", "right"]].set_visible(False)
    ax.spines[["bottom", "left"]].set_color("#BCC6D2")
    ax.tick_params(length=3, color="#8592A3")


def write_figures(trials: list[Trial], args) -> None:
    import matplotlib
    if not args.show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D

    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10,
                         "axes.labelsize": 10, "axes.titlesize": 12,
                         "figure.facecolor": "white", "savefig.facecolor": "white",
                         "pdf.fonttype": 42, "svg.fonttype": "none"})
    if args.export:
        args.out_dir.mkdir(parents=True, exist_ok=True)
    n = len(trials)
    theta_note = ("Current FF / no reset: theta, rod and yaw signs inverted."
                  if any(trial.theta_sign == -1 for trial in trials) else "Original theta signs preserved; rod/yaw signs follow trial settings.")
    fig, axes = plt.subplots(len(SIGNALS), n, figsize=(max(9, 4.7*n), 14.4),
                             sharex=False, sharey=False, squeeze=False)
    fig.suptitle("Controller trials | launch-aligned response", x=.055, ha="left",
                 fontsize=19, fontweight="bold", color="#17253B", y=.975)
    fig.text(.055, .942, "Recorded LAUNCH BEGIN (VELOCITY entry) = 0 s  |  Original angle zeros preserved",
             fontsize=10.5, color="#5C6A7E")
    for col, trial in enumerate(trials):
        time, data = selected(trial, args.before, args.after)
        color = COLORS[col % len(COLORS)]
        for row, (index, title, ylabel, scale) in enumerate(SIGNALS):
            ax = axes[row, col]
            style_axis(ax, args.before, args.after)
            ax.plot(time, signal_values(data, index, scale, args.wheel_radius, trial.theta_sign,
                                          trial.rod_sign, trial.yaw_sign),
                    color=color, linewidth=1.65, solid_capstyle="round")
            if col == 0:
                ax.set_ylabel(ylabel)
            if row == 0:
                ax.set_title(trial.label, loc="left", color=color, fontweight="bold", pad=13)
                ax.text(.98, 1.015, f"launch: {trial.launch:.3f} s", transform=ax.transAxes,
                        ha="right", va="bottom", fontsize=8, color="#66758B")
                ax.annotate("Launch", xy=(0, 1), xycoords=("data", "axes fraction"),
                            xytext=(5, -7), textcoords="offset points", va="top", fontsize=8)
            if index == 3:
                ax.set_ylim(-190, 190)
                ax.set_yticks([-180, -90, 0, 90, 180])
            if row == len(SIGNALS) - 1:
                ax.set_xlabel("Time from launch (s)")
    fig.text(.055, .021, "Dashed line: LAUNCH BEGIN / VELOCITY entry. No CBF state is recorded or inferred. " +
             theta_note, color="#66758B", fontsize=9)
    fig.subplots_adjust(left=.065, right=.985, top=.89, bottom=.078, wspace=.13, hspace=.22)

    overlay, overlay_axes = plt.subplots(3, 2, figsize=(12.4, 11.2), sharex=False)
    overlay.suptitle("Controller comparison", x=.075, ha="left", fontsize=19,
                     fontweight="bold", color="#17253B", y=.975)
    for ax, (index, title, ylabel, scale) in zip(overlay_axes.flat, SIGNALS):
        style_axis(ax, args.before, args.after)
        ax.set_title(title, loc="left", fontweight="bold", color="#283C55")
        ax.set_ylabel(ylabel)
        for col, trial in enumerate(trials):
            time, data = selected(trial, args.before, args.after)
            ax.plot(time, signal_values(data, index, scale, args.wheel_radius, trial.theta_sign,
                                          trial.rod_sign, trial.yaw_sign),
                    color=COLORS[col % len(COLORS)], linewidth=1.55, alpha=.9)
        if index == 3:
            ax.set_ylim(-190, 190)
            ax.set_yticks([-180, -90, 0, 90, 180])
    for ax in overlay_axes[-1]:
        ax.set_xlabel("Time from launch (s)")
    handles = [Line2D([], [], color=COLORS[i % len(COLORS)], linewidth=2.5,
                      label=trial.label) for i, trial in enumerate(trials)]
    handles.append(Line2D([], [], color="#1E293B", linestyle="--", label="LAUNCH BEGIN / VELOCITY"))
    overlay.legend(handles=handles, loc="upper center", bbox_to_anchor=(.5, .95),
                   frameon=False, ncol=min(4, len(handles)), fontsize=9.5)
    overlay.text(.075, .025, "Launch-aligned; no additional theta zeroing or smoothing. " +
                 theta_note, color="#66758B", fontsize=9)
    overlay.subplots_adjust(left=.08, right=.975, top=.87, bottom=.08, wspace=.23, hspace=.30)
    for figure in (fig, overlay):
        enable_subplot_navigation(figure)
    if args.export:
        for name, figure in [("overview", fig), ("overlay", overlay)]:
            for extension in ["png", "pdf"]:
                target = args.out_dir / f"{name}.{extension}"
                figure.savefig(target, dpi=args.dpi)
                print(target.resolve())
        write_zoomable_html([("Overlay", overlay), ("Overview", fig)], args.out_dir / "comparison.html", theta_note)
    if args.show:
        plt.show()
    else:
        plt.close("all")


def enable_subplot_navigation(figure) -> None:
    """Independent axes: left-drag pan, cursor-centered wheel zoom, double-click reset."""
    home = {ax: (ax.get_xlim(), ax.get_ylim()) for ax in figure.axes}
    drag = None

    def toolbar_active():
        toolbar = figure.canvas.toolbar
        return toolbar is not None and bool(toolbar.mode)

    def press(event):
        nonlocal drag
        if event.inaxes not in home or event.button != 1 or toolbar_active():
            return
        ax = event.inaxes
        if event.dblclick:
            ax.set_xlim(home[ax][0])
            ax.set_ylim(home[ax][1])
            drag = None
            figure.canvas.draw_idle()
        else:
            drag = (ax, event.x, event.y, ax.get_xlim(), ax.get_ylim())

    def motion(event):
        if drag is None or event.x is None or event.y is None:
            return
        ax, x, y, xlim, ylim = drag
        dx = (event.x - x) / ax.bbox.width * (xlim[1] - xlim[0])
        dy = (event.y - y) / ax.bbox.height * (ylim[1] - ylim[0])
        ax.set_xlim(xlim[0] - dx, xlim[1] - dx)
        ax.set_ylim(ylim[0] - dy, ylim[1] - dy)
        figure.canvas.draw_idle()

    def release(event):
        nonlocal drag
        drag = None

    def scroll(event):
        ax = event.inaxes
        if ax not in home or toolbar_active() or event.xdata is None or event.ydata is None:
            return
        factor = 1.2 ** (-event.step)
        for limits, center, setter in ((ax.get_xlim(), event.xdata, ax.set_xlim),
                                        (ax.get_ylim(), event.ydata, ax.set_ylim)):
            setter(tuple(center + (value - center) * factor for value in limits))
        figure.canvas.draw_idle()

    for name, callback in (("button_press_event", press), ("motion_notify_event", motion),
                           ("button_release_event", release), ("scroll_event", scroll)):
        figure.canvas.mpl_connect(name, callback)


def write_zoomable_html(figures, target: Path, theta_note: str) -> None:
    """Offline SVG viewer: cursor-centered zoom, drag pan, reset and fullscreen."""
    panels = []
    for index, (name, figure) in enumerate(figures):
        buffer = io.StringIO()
        figure.savefig(buffer, format="svg")
        svg = buffer.getvalue()
        svg = svg[svg.index("<svg"):svg.rindex("</svg>") + 6]
        panels.append(f'<div class="plot" id="plot{index}" hidden>{svg}</div>')
    document = r'''<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Controller comparison · interactive</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#edf2f7;color:#17253b;font:14px system-ui,sans-serif}
main{height:100vh;display:flex;flex-direction:column;padding:14px;gap:10px}
header{display:flex;align-items:center;gap:8px;flex-wrap:wrap}strong{font-size:17px;margin-right:12px}
button,a{border:1px solid #cbd5e1;background:white;border-radius:7px;padding:8px 12px;color:#243b53;cursor:pointer;text-decoration:none}
button:hover,a:hover{background:#e6edf7}button.active{background:#2864a5;color:white;border-color:#2864a5}
.hint{color:#5c6a7e;font-size:13px}.stage{flex:1;min-height:100px;position:relative;overflow:hidden;background:white;border:1px solid #d3dce7;border-radius:10px}
.plot{position:absolute;inset:0}.plot[hidden]{display:none}.plot svg{width:100%;height:100%;display:block;touch-action:none;cursor:grab;user-select:none}
.plot svg.dragging{cursor:grabbing}footer{display:flex;justify-content:space-between;gap:8px;color:#64748b;font-size:12px}
</style></head><body><main>
<header><strong>Controller comparison</strong>
<button id="overlay" class="active">叠加对比</button><button id="overview">分组图</button>
<button id="zoomIn" title="Zoom in">＋ 放大</button><button id="zoomOut">－ 缩小</button>
<button id="reset">复位</button><button id="fullscreen">全屏</button>
<a href="overlay.pdf" target="_blank">叠加 PDF</a><a href="overview.pdf" target="_blank">分组 PDF</a>
<span class="hint">滚轮缩放 · 拖动平移 · 双击复位</span></header>
<div class="stage">__PANELS__</div>
<footer><span>__THETA_NOTE__虚线为 LAUNCH BEGIN / VELOCITY。</span><span id="scale">100%</span></footer>
</main><script>
const panels=[...document.querySelectorAll('.plot')]; let current=0;
for(const panel of panels){
 const svg=panel.querySelector('svg'); svg.home=svg.getAttribute('viewBox').split(/\s+/).map(Number);
 const box=()=>svg.getAttribute('viewBox').split(/\s+/).map(Number);
 svg.setBox=(v)=>{svg.setAttribute('viewBox',v.join(' ')); updateScale();};
 svg.zoom=(factor,point)=>{
  const v=box(), min=svg.home[2]/30, max=svg.home[2]*3;
  const width=Math.max(min,Math.min(max,v[2]*factor)), ratio=width/v[2];
  const p=point||{x:v[0]+v[2]/2,y:v[1]+v[3]/2};
  svg.setBox([p.x-(p.x-v[0])*ratio,p.y-(p.y-v[1])*ratio,width,v[3]*ratio]);
 };
 svg.addEventListener('wheel',e=>{
  e.preventDefault(); const p=new DOMPoint(e.clientX,e.clientY).matrixTransform(svg.getScreenCTM().inverse());
  svg.zoom(Math.exp(Math.max(-200,Math.min(200,e.deltaY))*.0025),p);
 },{passive:false});
 let drag=null;
 svg.addEventListener('pointerdown',e=>{
  if(e.button!==0)return;
  const inverse=svg.getScreenCTM().inverse();
  drag={point:new DOMPoint(e.clientX,e.clientY).matrixTransform(inverse),inverse,v:box()};
  svg.setPointerCapture(e.pointerId);svg.classList.add('dragging');
 });
 svg.addEventListener('pointermove',e=>{
  if(!drag)return;
  const p=new DOMPoint(e.clientX,e.clientY).matrixTransform(drag.inverse),v=drag.v;
  svg.setBox([v[0]-(p.x-drag.point.x),v[1]-(p.y-drag.point.y),v[2],v[3]]);
 });
 const finish=()=>{drag=null;svg.classList.remove('dragging');};
 svg.addEventListener('pointerup',finish);svg.addEventListener('pointercancel',finish);
 svg.addEventListener('dblclick',()=>svg.setBox(svg.home));
}
function activeSvg(){return panels[current].querySelector('svg');}
function updateScale(){
 const svg=activeSvg(); if(!svg)return;
 document.getElementById('scale').textContent=Math.round(svg.home[2]/svg.viewBox.baseVal.width*100)+'%';
}
function choose(index){
 current=index;panels.forEach((p,i)=>p.hidden=i!==index);
 ['overlay','overview'].forEach((id,i)=>document.getElementById(id).classList.toggle('active',i===index));updateScale();
}
document.getElementById('overlay').onclick=()=>choose(0);
document.getElementById('overview').onclick=()=>choose(1);
document.getElementById('zoomIn').onclick=()=>activeSvg().zoom(.7);
document.getElementById('zoomOut').onclick=()=>activeSvg().zoom(1/.7);
document.getElementById('reset').onclick=()=>activeSvg().setBox(activeSvg().home);
document.getElementById('fullscreen').onclick=()=>{
 if(document.fullscreenElement)document.exitFullscreen();else document.documentElement.requestFullscreen?.();
};
choose(0);
</script></body></html>'''
    target.write_text(document.replace("__PANELS__", "".join(panels)).replace("__THETA_NOTE__", theta_note), encoding="utf-8")
    print(target.resolve())


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--files", nargs="+", type=Path, default=DEFAULT_FILES)
    parser.add_argument("--labels", nargs="+")
    parser.add_argument("--before", type=float, default=2, help="seconds before launch (default: 2)")
    parser.add_argument("--after", type=float, default=5, help="seconds after launch (default: 5)")
    parser.add_argument("--wheel-radius", type=float, default=.25275, help="radius in m for v=R*phi_dot")
    parser.add_argument("--launch-index", type=int, default=1, help="1-based launch event to align")
    parser.add_argument("--out-dir", type=Path, default=ROOT/"results/controller_comparison")
    parser.add_argument("--dpi", type=int, default=220)
    parser.add_argument("--raw-theta", action="store_true", help="disable the default currentFFwithoutreset theta sign flip")
    parser.add_argument("--export", action="store_true", help="optionally save PNG/PDF/HTML and summary")
    parser.add_argument("--show", dest="show", action="store_true", default=True,
                        help="open interactive windows (default)")
    parser.add_argument("--no-show", dest="show", action="store_false", help="skip interactive windows")
    args = parser.parse_args()
    if not (np.isfinite(args.before) and np.isfinite(args.after) and args.before >= 0 and args.after > 0):
        parser.error("--before must be >=0 and --after >0, both finite")
    if not np.isfinite(args.wheel_radius) or args.wheel_radius <= 0 or args.launch_index < 1 or args.dpi < 1:
        parser.error("wheel radius, launch index and dpi must be positive")
    labels = args.labels or (DEFAULT_LABELS if args.files == DEFAULT_FILES else [p.stem for p in args.files])
    if len(labels) != len(args.files):
        parser.error("--labels must have one entry per file")
    try:
        trials = [read_trial(path, label, args.launch_index) for path, label in zip(args.files, labels)]
        if args.raw_theta:
            for trial in trials:
                trial.theta_sign = 1.0
        write_figures(trials, args)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    if not args.export:
        return
    summary = {"alignment": "LAUNCH BEGIN timestamp from the following numeric packet",
               "cbf": "not recorded; not annotated", "wheel_radius_m": args.wheel_radius,
               "plot_window_s": [-args.before, args.after], "trials": []}
    for trial in trials:
        row = trial.data[np.argmin(abs(trial.data[:, 0] - trial.launch))]
        summary["trials"].append({"file": str(trial.path), "label": trial.label,
            "launch_timestamp_s": trial.launch,
            "median_packet_interval_s": float(np.median(np.diff(trial.data[:, 0]))),
            "theta_at_launch_deg": float(np.rad2deg(row[1])),
            "theta_plot_sign": trial.theta_sign,
            "rod_plot_sign": trial.rod_sign, "yaw_plot_sign": trial.yaw_sign,
            "theta_at_launch_plotted_deg": float(trial.theta_sign*np.rad2deg(row[1])),
            "rod_at_launch_mm": float(1000*row[9]),
            "speed_at_launch_mps": float(args.wheel_radius*row[6]),
            "recorded_events": [vars(event) for event in trial.events]})
    report = args.out_dir / "summary.json"
    report.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(report.resolve())


if __name__ == "__main__":
    main()
