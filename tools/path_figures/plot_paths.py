#!/usr/bin/env python3
"""Generate AUBO-i5 paper figures offline from Gazebo cases or Wheeltec E5 pairs."""
import argparse
import io
import csv
import json
import re
from pathlib import Path

import matplotlib as mpl

mpl.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.legend_handler import HandlerTuple
from matplotlib.lines import Line2D
import numpy as np

from aubo_scene import JOINTS, camera, fk, robot, obstacles, layer, combine

HERE = Path(__file__).resolve().parent
DEFAULT_MESH = HERE.parents[1] / "aubo" / "aubo_description" / "meshes"
if (HERE / "meshes").is_dir():
    DEFAULT_MESH = HERE / "meshes"
METHODS = {"rrt_connect": "RRT-Connect", "nsg": "NSG-RRT-Connect"}
COLORS = {"rrt_connect": "#C65419", "nsg": "#0069B4"}
INK = "#1D3242"
ENDPOINTS = [("o", "#007968"), ("s", "#882A55")]


def read(file):
    return json.loads(file.read_text(encoding="utf-8-sig"))


def load(source, selected):
    paths = {}
    if source.is_dir():
        d = read(source / "pair.json")
        if d["frame"].lstrip("/") not in ("base_link", "world"):
            raise ValueError("Transform obstacles into base_link before plotting.")
        case = str(d["pair_id"])
        order = d["joint_names"]
        endpoints = [d["start_rad"], d["goal_rad"]]
        obs = read(source / "obstacles.json")
        tol = float(d["endpoint_tolerance_rad"])
        status = read(source / "planning_status.json")
        for name in METHODS:
            if selected and selected != name:
                continue
            if status.get(name) is not True:
                raise ValueError(f"{name} is not ready. Select a successful --method.")
            with (source / name / "planned_waypoints.csv").open(
                encoding="utf-8-sig", newline=""
            ) as f:
                rows = list(csv.DictReader(f))
                if any(int(r["waypoint"]) != i for i, r in enumerate(rows)):
                    raise ValueError("Missing or unordered waypoint index")
                paths[name] = [[float(r[j + "_rad"]) for j in JOINTS] for r in rows]
    else:
        d = read(source)
        case = str(d["trajectory_idx"])
        order = d["joint_order"]
        endpoints = [d["start"], d["goal"]]
        obs, tol = d["obstacles"], 1e-5
        for prefix in ("", "comparison_"):
            if prefix + "planner" not in d:
                continue
            name = d[prefix + "planner"]
            if name in ("skeleton", "ours_skeleton"):
                name = "nsg"
            if selected and selected != name:
                continue
            if name not in METHODS or name in paths:
                raise ValueError(f"Unknown or repeated planner {name}")
            if d.get(prefix + "success") is not True:
                raise ValueError(f"{name} unsuccessful. Select a successful --method.")
            paths[name] = d[prefix + "path"]
            if d.get(prefix + "path_length", len(paths[name])) != len(paths[name]):
                raise ValueError("Incorrect waypoint count")
    if not paths or tuple(order) != JOINTS:
        raise ValueError("No matching path or inconsistent joint order")
    target = np.asarray(endpoints, float)
    if target.shape != (2, 6) or not np.isfinite(target).all() or not 0 <= tol < 0.1:
        raise ValueError("Invalid endpoints or tolerance")
    for name, points in paths.items():
        q = np.asarray(points, float)
        if q.ndim != 2 or len(q) < 2 or q.shape[1] != 6 or not np.isfinite(q).all():
            raise ValueError(f"{name}: expected at least two finite 6-axis waypoints")
        if np.max(np.abs(q[[0, -1]] - target)) > tol + 1e-9:
            raise ValueError(f"{name}: path endpoints do not match the scene")
        paths[name] = q
    obs = np.asarray(obs, float)
    if (source.is_dir() and obs.ndim != 1) or (
        not source.is_dir() and obs.size and (obs.ndim != 2 or obs.shape[1] != 7)
    ):
        raise ValueError("Malformed obstacle rows")
    obs = obs.reshape(-1, 7)
    obs = obs[np.any(obs != 0, axis=1)]
    for row in obs:
        if not np.isfinite(row).all() or row[0] not in (0, 1, 2):
            raise ValueError("Invalid obstacle")
        if min(row[4 : 4 + (3, 1, 2)[int(row[0])]]) <= 0:
            raise ValueError("Non-positive obstacle size")
    return re.sub(r"[^\w.-]", "_", case), obs, {m: paths[m] for m in METHODS if m in paths}


def panels(frames, mode):
    if mode == "compare":
        return [(name, 0, METHODS[name]) for name in frames]
    if len(frames) != 1:
        raise ValueError("Select one --method for sequence mode")
    name, poses = next(iter(frames.items()))
    tcp = poses[:, -1, :3, 3]
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(tcp, axis=0), axis=1))]
    mid = int(np.argmin(abs(s - s[-1] * 0.5))) if s[-1] > 0 else len(s) // 2
    if mid in (0, len(s) - 1):
        raise ValueError("An intermediate waypoint is required for the sequence")
    return [(name, i, t) for i, t in zip((0, mid, len(s) - 1), ("Start", "Intermediate", "Goal"))]


def pose_indices(tcp, count):
    """Pick distinct original waypoints in order, at equal TCP arc-length intervals."""
    if not count:
        return [0]
    if len(tcp) < count + 2:
        raise ValueError(f"Need at least {count+2} waypoints for {count} intermediate poses")
    length = np.r_[0, np.linalg.norm(np.diff(tcp, axis=0), axis=1).cumsum()]
    if length[-1] == 0:
        raise ValueError("Cannot sample poses by distance on a stationary TCP path")
    indices = [0]
    for j in range(1, count + 1):
        first = indices[-1] + 1
        stop = len(tcp) - (count + 1 - j)
        target = length[-1] * j / (count + 1)
        indices.append(first + int(np.argmin(abs(length[first:stop] - target))))
    return indices + [len(tcp) - 1]


def overlay(bg, mesh_folder, poses, indices, cam, center, span, n, opacity=0.69):
    # Each pose gets its own depth buffer. Composite the shared base only once.
    rgb = bg[0].copy()
    for idx in [*indices[1:-1], indices[-1], indices[0]]:
        items = robot(mesh_folder, poses[idx])
        if idx != 0:
            next(items)
        arm = layer(items, cam, center, span, n)
        mask = arm[1] != 0
        pixels = combine(bg, arm)[mask].astype(np.float32)
        if idx in (0, indices[-1]):
            shade = np.array([24, 112, 104] if idx == 0 else [136, 56, 88])
            pixels = np.clip(shade + (pixels.mean(axis=1, keepdims=True) - 103) * 0.88, 0, 255)
            alpha = 0.94 if idx == 0 else 0.81
        else:
            pixels = np.clip(pixels - [48, 28, 9], 0, 255)
            alpha = opacity
        rgb[mask] = alpha * pixels + (1 - alpha) * rgb[mask]
        del arm
    return rgb


def draw(args, *, preview=False):
    case, obs, paths = load(args.source, args.method)
    frames = {k: fk(v) for k, v in paths.items()}
    views = panels(frames, args.mode)
    cam = camera(args.azim, args.elev)
    scene = list(obstacles(obs))
    tcp = {k: f[:, -1, :3, 3] for k, f in frames.items()}
    samples = (
        {k: pose_indices(v, args.intermediate) for k, v in tcp.items()} if args.intermediate else {}
    )
    xy = {k: (p @ cam.T)[:, :2] for k, p in tcp.items()}
    # One scale for every panel, including all geometry and all original TCP waypoints.
    bounds = list(xy.values())
    if not args.focus:
        for tris, _ in scene:
            bounds.append(tris.reshape(-1, 3) @ cam[:2].T)
    visible = [(name, j) for name, idx, _ in views for j in samples.get(name, [idx])]
    for name, idx in visible:
        for tris, _ in robot(args.meshes, frames[name][idx]):
            points = tris.reshape(-1, 3) @ cam[:2].T
            bounds.extend([points.min(0, keepdims=True), points.max(0, keepdims=True)])
    p = np.vstack(bounds)
    center = (p.min(0) + p.max(0)) / 2
    span = np.ptp(p, axis=0).max() * (1.32 if args.focus else 1.06)
    count = len(views)
    width = 89 if count == 1 else 170
    side = (width - 4 * (count - 1)) / count
    height = side + 19
    n = round(side / 25.4 * args.dpi)
    bg = layer(scene, cam, center, span, n)
    opacity = getattr(args, "opacity", 0.69)
    contrast = getattr(args, "contrast", 0.70 if args.intermediate else 1.0)
    if not (0 <= opacity <= 1 and 0 <= contrast <= 1):
        raise ValueError("Opacity and contrast must be between 0 and 1")
    if contrast < 1:
        bg[0][:] = 255 - (255 - bg[0]) * contrast
    zh = args.lang == "zh"
    if zh:
        names = {f.name for f in mpl.font_manager.fontManager.ttflist}
        cn = next(
            (f for f in ("Microsoft YaHei", "SimHei", "Noto Sans CJK SC", "SimSun") if f in names),
            None,
        )
        if not cn:
            raise ValueError("No Chinese font found. Install a CJK font or use --lang en.")
    mpl.rcParams.update(
        {
            "font.family": ([cn] if zh else ["Arial", "DejaVu Sans"]),
            "pdf.fonttype": 42,
            "svg.fonttype": "none",
            "font.size": 8,
            "text.color": INK,
            "path.simplify": False,
            "svg.hashsalt": "aubo",
            "image.composite_image": False,
        }
    )
    fig = plt.figure(figsize=(width / 25.4, height / 25.4), facecolor="white")
    for i, (name, idx, title) in enumerate(views):
        x0 = i * (side + 4) / width
        ax = fig.add_axes([x0, 12 / height, side / width, side / height])
        ax.set_axis_off()
        ax.set(xlim=(-0.5, 0.5), ylim=(-0.5, 0.5))
        if args.mode == "sequence":
            if zh:
                title = ["起始姿态", "中间姿态", "目标姿态"][i]
            title = f"{title}  ·  {idx+1}/{len(paths[name])}"
        fig.text(
            x0 + 0.006,
            1 - 4 / height,
            f"({chr(97+i)})  " if count > 1 else "",
            va="center",
            fontweight="bold",
            fontsize=8.5,
        )
        fig.text(
            x0 + side / (2 * width),
            1 - 4 / height,
            title,
            ha="center",
            va="center",
            fontsize=9,
            fontweight="bold",
        )
        if args.intermediate:
            image = overlay(
                bg, args.meshes, frames[name], samples[name], cam, center, span, n, opacity
            )
        else:
            image = combine(bg, layer(robot(args.meshes, frames[name][idx]), cam, center, span, n))
        ax.imshow(image, extent=(-0.5, 0.5, -0.5, 0.5), origin="lower", interpolation="none")
        del image
        route = (xy[name] - center) / span
        lw = 1.85 if count < 3 else 1.4
        ax.plot(*route.T, color="white", lw=lw + 1.35, solid_capstyle="round", zorder=2)
        ax.plot(*route.T, color=COLORS[name], lw=lw, solid_capstyle="round", zorder=3)
        if args.intermediate:
            ax.plot(
                *route[samples[name][1:-1]].T,
                linestyle="none",
                marker="D",
                ms=4.8,
                mec="white",
                mew=0.85,
                mfc=INK,
                zorder=4,
            )
        if args.mode == "sequence" and idx not in (0, len(route) - 1):
            ax.plot(*route[idx], marker="D", ms=5, mec="white", mfc=INK, zorder=4)
        for point, (marker, color) in zip(route[[0, -1]], ENDPOINTS):
            ax.plot(
                *point,
                marker=marker,
                ms=6 if count < 3 else 5,
                mec="white",
                mew=0.9,
                mfc=color,
                zorder=5,
            )
    handles = [
        Line2D([], [], marker=m, color=c, ms=5.5, linestyle="none", label=t)
        for (m, c), t in zip(ENDPOINTS, ("起点", "终点") if zh else ("Start", "Goal"))
    ]
    if args.mode == "sequence" or args.intermediate:
        handles.insert(
            1,
            Line2D(
                [],
                [],
                marker="D",
                color=INK,
                ms=4.2,
                linestyle="none",
                label="中间点" if zh else "Intermediate",
            ),
        )
    if count == 1 or args.mode == "sequence":
        name = next(iter(paths))
        label = "末端规划路径" if zh else "Planned TCP path"
        if count > 1:
            label = METHODS[name] + "  ·  " + label
        handles.insert(0, Line2D([], [], color=COLORS[name], lw=1.8, label=label))
    else:
        handles.insert(0, tuple(Line2D([], [], color=COLORS[k], lw=1.9) for k in paths))
        if not args.intermediate:
            handles.append(
                Line2D(
                    [],
                    [],
                    marker="s",
                    ms=6,
                    linestyle="none",
                    color="#49687D",
                    label="起始姿态" if zh else "Initial pose",
                )
            )
        handles.append(
            Line2D(
                [],
                [],
                marker="s",
                ms=6,
                linestyle="none",
                mfc="#C0CDD6",
                mec="#96A9B7",
                mew=0.5,
                label="障碍物" if zh else "Obstacle",
            )
        )
    if args.intermediate and count == 1:
        handles[0].set_label("规划路径" if zh else "TCP path")
        if not zh:
            handles[2].set_label("Via")
    labels = [
        (
            h.get_label()
            if not isinstance(h, tuple)
            else ("末端规划路径" if zh else "Planned TCP paths")
        )
        for h in handles
    ]
    fig.legend(
        handles=handles,
        labels=labels,
        handler_map={tuple: HandlerTuple(ndivide=None, pad=0.22)},
        loc="center",
        bbox_to_anchor=(0.5 if count > 1 else 0.405, 6 / height),
        ncol=len(handles),
        frameon=False,
        columnspacing=1.3 if count > 1 else 0.65,
        handlelength=1.5 if count > 1 else 1.15,
        handletextpad=0.4,
        fontsize=8 if count > 1 else 7,
    )
    if count > 1:
        # Project base_link directions in physical millimetres, independent of panel size.
        extent = min(1.0, 0.73 / max(abs(cam[1])))
        for axis, (u, v) in zip("xyz", cam[:2].T * extent):
            if np.hypot(u, v) < 0.12:
                continue
            fig.add_artist(
                Line2D(
                    [11 / width, (11 + 4.4 * u) / width],
                    [6 / height, (6 + 4.4 * v) / height],
                    transform=fig.transFigure,
                    color="#587085",
                    lw=0.7,
                )
            )
            fig.text(
                (11 + 6 * u) / width,
                (6 + 6 * v) / height,
                axis,
                va="center",
                ha="center",
                color="#425B71",
                fontsize=6.5,
            )
    metres = next(
        (m for m in (1.0, 0.5, 0.2, 0.1, 0.05, 0.02, 0.01) if m / span * side < 16), 0.005
    )
    x = 1 - 10 / width
    length = metres / span * side / width
    fig.add_artist(
        Line2D(
            [x - length / 2, x + length / 2],
            [4.7 / height] * 2,
            transform=fig.transFigure,
            color=INK,
            lw=1.1,
            marker="|",
            markersize=3.5,
        )
    )
    fig.text(x, 6 / height, f"{metres:g} m", ha="center", va="bottom", fontsize=7)
    if preview:
        with io.BytesIO() as buf:
            fig.savefig(buf, format="png", dpi=args.dpi)
            plt.close(fig)
            return buf.getvalue(), case, {k: len(q) for k, q in paths.items()}, len(obs)
    out = args.output
    out.mkdir(parents=True, exist_ok=True)
    tag = "_".join(paths) if len(paths) == 1 else "compare"
    stem = "case" + case + "_" + tag + ("_sequence" if args.mode == "sequence" else "")
    if args.intermediate:
        stem += f"_mid{args.intermediate}"
    if args.focus:
        stem += "_detail"
    if zh:
        stem += "_zh"
    for ext in args.formats:
        file = out / (stem + "." + ext)
        fig.savefig(file, dpi=args.dpi)
        if not getattr(args, "quiet", False):
            print(file)
    plt.close(fig)
    with (out / (stem + "_tcp.csv")).open("w", newline="", encoding="utf-8") as f:
        rows = csv.writer(f)
        rows.writerow(["planner", "waypoint", "x_m", "y_m", "z_m", *JOINTS])
        for k, q in paths.items():
            rows.writerows([k, i, *xyz, *q[i]] for i, xyz in enumerate(tcp[k]))
    meta = dict(
        case=case,
        source=args.source.name,
        frame="base_link",
        tip="gripper_link",
        kind="planned",
        cropped=args.focus,
        intermediate_opacity=opacity,
        scene_contrast=contrast,
        lang=args.lang,
        joints="rad",
        camera_angles="deg",
        obstacle_rows=len(obs),
        azim=args.azim,
        elev=args.elev,
        panel_span_m=span,
        panel_center_m=center.tolist(),
        dpi=args.dpi,
        panels=views,
        pose_indices_zero_based=(
            samples if args.intermediate else {k: [i for m, i, t in views if m == k] for k in paths}
        ),
        intermediate_count=args.intermediate if args.mode == "compare" else 1,
        waypoint_counts={k: len(v) for k, v in paths.items()},
    )
    (out / (stem + ".json")).write_text(
        json.dumps(meta, indent=2, ensure_ascii=False), encoding="utf-8"
    )

    return stem


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "source",
        nargs="?",
        type=Path,
        default=HERE / "case56046.json",
        help="Gazebo case JSON or Wheeltec E5 pair directory",
    )
    parser.add_argument("--meshes", type=Path, default=DEFAULT_MESH)
    parser.add_argument("--output", type=Path, default=HERE / "figures")
    parser.add_argument("--method", choices=METHODS)
    parser.add_argument("--mode", choices=["compare", "sequence"], default="compare")
    parser.add_argument(
        "--intermediate",
        type=int,
        default=0,
        help="Overlay N intermediate poses and the goal on the start pose, sampled by TCP distance",
    )
    parser.add_argument("--azim", type=float, default=38)
    parser.add_argument("--elev", type=float, default=60)
    parser.add_argument("--lang", choices=["zh", "en"], default="en")
    parser.add_argument("--focus", action="store_true", help="Crop to the robot and TCP paths")
    parser.add_argument("--dpi", type=int, default=600)
    parser.add_argument(
        "--formats", nargs="+", choices=["png", "svg", "pdf", "tiff"], default=["png", "svg", "pdf"]
    )
    args = parser.parse_args()
    if args.intermediate < 0 or (args.intermediate and args.mode == "sequence"):
        parser.error("--intermediate must be non-negative and is for compare mode only")
    if not 72 <= args.dpi <= 1200 or not np.isfinite([args.azim, args.elev]).all():
        parser.error("Use 72–1200 dpi and finite viewing angles")
    try:
        draw(args)
    except (OSError, KeyError, ValueError, TypeError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
