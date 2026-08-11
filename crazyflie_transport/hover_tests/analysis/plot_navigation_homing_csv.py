#!/usr/bin/env python3

"""Generate publication figures from a historical navigation/homing CSV."""

import argparse
import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np


REQUIRED_FIELDS = {
    "ros_time_sec",
    "mocap_x",
    "mocap_y",
    "mocap_z",
    "stage",
    "sp_x",
    "sp_y",
}

NAVIGATION_STAGE = "navigation"
HOMING_STAGE = "homing"

NAV_COLOR = "#0072B2"
HOME_COLOR = "#D55E00"
SETPOINT_COLOR = "#4D4D4D"
START_COLOR = "#009E73"
GOAL_COLOR = "#E69F00"


def _float_or_nan(value):
    try:
        return float(value)
    except (TypeError, ValueError):
        return float("nan")


def _load_csv(csv_path):
    with csv_path.open("r", encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames is None:
            raise ValueError("CSV 没有表头")

        missing = REQUIRED_FIELDS.difference(reader.fieldnames)
        if missing:
            raise ValueError(f"CSV 缺少字段：{sorted(missing)}")

        rows = list(reader)

    if not rows:
        raise ValueError("CSV 中没有数据行")

    data = {
        "ros_time_sec": np.asarray(
            [_float_or_nan(row["ros_time_sec"]) for row in rows],
            dtype=float,
        ),
        "mocap_x": np.asarray(
            [_float_or_nan(row["mocap_x"]) for row in rows],
            dtype=float,
        ),
        "mocap_y": np.asarray(
            [_float_or_nan(row["mocap_y"]) for row in rows],
            dtype=float,
        ),
        "mocap_z": np.asarray(
            [_float_or_nan(row["mocap_z"]) for row in rows],
            dtype=float,
        ),
        "sp_x": np.asarray(
            [_float_or_nan(row["sp_x"]) for row in rows],
            dtype=float,
        ),
        "sp_y": np.asarray(
            [_float_or_nan(row["sp_y"]) for row in rows],
            dtype=float,
        ),
        "stage": np.asarray([row["stage"].strip() for row in rows]),
    }

    finite_mocap = (
        np.isfinite(data["ros_time_sec"])
        & np.isfinite(data["mocap_x"])
        & np.isfinite(data["mocap_y"])
        & np.isfinite(data["mocap_z"])
    )
    if not np.all(finite_mocap):
        invalid_count = int(np.count_nonzero(~finite_mocap))
        print(f"忽略 {invalid_count} 行无效时间或动捕数据")
        for key in data:
            data[key] = data[key][finite_mocap]

    if data["ros_time_sec"].size < 2:
        raise ValueError("有效动捕数据少于 2 行")

    return data


def _stage_mask(data, stage):
    return data["stage"] == stage


def _require_experiment_stages(data):
    nav_mask = _stage_mask(data, NAVIGATION_STAGE)
    home_mask = _stage_mask(data, HOMING_STAGE)
    if not np.any(nav_mask):
        raise ValueError("CSV 中没有 navigation 阶段")
    if not np.any(home_mask):
        raise ValueError("CSV 中没有 homing 阶段")

    nav_sp_mask = nav_mask & np.isfinite(data["sp_x"]) & np.isfinite(
        data["sp_y"]
    )
    home_sp_mask = home_mask & np.isfinite(data["sp_x"]) & np.isfinite(
        data["sp_y"]
    )
    if not np.any(nav_sp_mask):
        raise ValueError("navigation 阶段没有有效 sp_x/sp_y")
    if not np.any(home_sp_mask):
        raise ValueError("homing 阶段没有有效 sp_x/sp_y")

    start_xy = np.asarray(
        [
            data["sp_x"][nav_sp_mask][0],
            data["sp_y"][nav_sp_mask][0],
        ]
    )
    goal_xy = np.asarray(
        [
            data["sp_x"][nav_sp_mask][-1],
            data["sp_y"][nav_sp_mask][-1],
        ]
    )
    home_xy = np.asarray(
        [
            data["sp_x"][home_sp_mask][-1],
            data["sp_y"][home_sp_mask][-1],
        ]
    )
    return nav_mask, home_mask, start_xy, goal_xy, home_xy


def _add_direction_arrows(axis, x_values, y_values, color):
    if x_values.size < 8:
        return

    for fraction in (0.35, 0.70):
        end_index = min(
            x_values.size - 1,
            max(2, int(round(fraction * (x_values.size - 1)))),
        )
        start_index = max(0, end_index - max(2, x_values.size // 30))
        axis.annotate(
            "",
            xy=(x_values[end_index], y_values[end_index]),
            xytext=(x_values[start_index], y_values[start_index]),
            arrowprops={
                "arrowstyle": "-|>",
                "color": color,
                "lw": 1.2,
                "mutation_scale": 10,
            },
            zorder=5,
        )


def _save_figure(figure, output_dir, stem, dpi):
    pdf_path = output_dir / f"{stem}.pdf"
    png_path = output_dir / f"{stem}.png"
    figure.savefig(pdf_path, bbox_inches="tight")
    figure.savefig(png_path, dpi=dpi, bbox_inches="tight")
    plt.close(figure)
    print(f"已生成：{pdf_path}")
    print(f"已生成：{png_path}")


def _plot_xy_trajectory(
    data,
    nav_mask,
    home_mask,
    start_xy,
    goal_xy,
    output_dir,
    dpi,
    show_setpoint,
    show_arrows,
):
    figure, axis = plt.subplots(figsize=(6.5, 5.2))

    nav_x = data["mocap_x"][nav_mask]
    nav_y = data["mocap_y"][nav_mask]
    home_x = data["mocap_x"][home_mask]
    home_y = data["mocap_y"][home_mask]

    axis.plot(
        nav_x,
        nav_y,
        color=NAV_COLOR,
        lw=1.8,
        label="Navigation: measured",
    )
    axis.plot(
        home_x,
        home_y,
        color=HOME_COLOR,
        lw=1.8,
        label="Homing: measured",
    )

    if show_setpoint:
        nav_sp = nav_mask & np.isfinite(data["sp_x"]) & np.isfinite(
            data["sp_y"]
        )
        home_sp = home_mask & np.isfinite(data["sp_x"]) & np.isfinite(
            data["sp_y"]
        )
        axis.plot(
            data["sp_x"][nav_sp],
            data["sp_y"][nav_sp],
            color=SETPOINT_COLOR,
            lw=1.1,
            ls="--",
            label="Expected setpoint",
        )
        axis.plot(
            data["sp_x"][home_sp],
            data["sp_y"][home_sp],
            color=SETPOINT_COLOR,
            lw=1.1,
            ls="--",
        )

    axis.scatter(
        start_xy[0],
        start_xy[1],
        s=95,
        marker="*",
        color=START_COLOR,
        edgecolor="black",
        linewidth=0.5,
        zorder=7,
        label="Start / home",
    )
    axis.scatter(
        goal_xy[0],
        goal_xy[1],
        s=75,
        marker="X",
        color=GOAL_COLOR,
        edgecolor="black",
        linewidth=0.5,
        zorder=7,
        label="Goal",
    )

    if show_arrows:
        _add_direction_arrows(axis, nav_x, nav_y, NAV_COLOR)
        _add_direction_arrows(axis, home_x, home_y, HOME_COLOR)

    axis.set_xlabel(r"$x$ (m)")
    axis.set_ylabel(r"$y$ (m)")
    axis.set_title(
        "Motion capture recorded trajectory during navigation and homing."
    )
    axis.grid(True, alpha=0.28)
    axis.axis("equal")
    axis.legend(loc="best", frameon=True)
    figure.tight_layout()
    _save_figure(figure, output_dir, "figure2_xy_trajectory", dpi)


def _contiguous_stage_spans(time_values, stages, selected_stage):
    indices = np.flatnonzero(stages == selected_stage)
    if indices.size == 0:
        return []

    breaks = np.flatnonzero(np.diff(indices) > 1)
    starts = np.concatenate(([0], breaks + 1))
    ends = np.concatenate((breaks, [indices.size - 1]))
    return [
        (time_values[indices[start]], time_values[indices[end]])
        for start, end in zip(starts, ends)
    ]


def _plot_position_time(data, output_dir, dpi):
    elapsed = data["ros_time_sec"] - data["ros_time_sec"][0]
    figure, axis = plt.subplots(figsize=(7.2, 4.8))

    axis.plot(elapsed, data["mocap_x"], lw=1.4, label=r"$x(t)$")
    axis.plot(elapsed, data["mocap_y"], lw=1.4, label=r"$y(t)$")
    axis.plot(elapsed, data["mocap_z"], lw=1.4, label=r"$z(t)$")

    first_nav = True
    for start, end in _contiguous_stage_spans(
        elapsed,
        data["stage"],
        NAVIGATION_STAGE,
    ):
        axis.axvspan(
            start,
            end,
            color=NAV_COLOR,
            alpha=0.08,
            label="Navigation stage" if first_nav else None,
        )
        first_nav = False

    first_home = True
    for start, end in _contiguous_stage_spans(
        elapsed,
        data["stage"],
        HOMING_STAGE,
    ):
        axis.axvspan(
            start,
            end,
            color=HOME_COLOR,
            alpha=0.08,
            label="Homing stage" if first_home else None,
        )
        first_home = False

    axis.set_xlabel("Elapsed time (s)")
    axis.set_ylabel("Position (m)")
    axis.set_title(
        "Position curves of the UAV during the physical flight experiment."
    )
    axis.grid(True, alpha=0.28)
    axis.legend(loc="best", ncol=2, frameon=True)
    figure.tight_layout()
    _save_figure(figure, output_dir, "figure3_position_time", dpi)


def _plot_position_errors(
    data,
    nav_mask,
    home_mask,
    goal_xy,
    home_xy,
    output_dir,
    dpi,
):
    nav_time = data["ros_time_sec"][nav_mask]
    nav_time = nav_time - nav_time[0]
    home_time = data["ros_time_sec"][home_mask]
    home_time = home_time - home_time[0]

    nav_error = np.hypot(
        data["mocap_x"][nav_mask] - goal_xy[0],
        data["mocap_y"][nav_mask] - goal_xy[1],
    )
    home_error = np.hypot(
        data["mocap_x"][home_mask] - home_xy[0],
        data["mocap_y"][home_mask] - home_xy[1],
    )

    figure, axis = plt.subplots(figsize=(6.8, 4.6))
    axis.plot(
        nav_time,
        nav_error,
        color=NAV_COLOR,
        lw=1.6,
        label=r"Navigation error $e_{\mathrm{goal}}$",
    )
    axis.plot(
        home_time,
        home_error,
        color=HOME_COLOR,
        lw=1.6,
        label=r"Homing error $e_{\mathrm{home}}$",
    )
    axis.set_xlabel("Stage elapsed time (s)")
    axis.set_ylabel("Planar position error (m)")
    axis.set_title(
        "Position error curves during navigation and homing stages."
    )
    axis.set_ylim(bottom=0.0)
    axis.grid(True, alpha=0.28)
    axis.legend(loc="best", frameon=True)
    figure.tight_layout()
    _save_figure(figure, output_dir, "figure4_position_error", dpi)

    return nav_error, home_error


def _plot_home_zoom(
    data,
    home_mask,
    home_xy,
    output_dir,
    dpi,
    zoom_radius,
):
    home_x = data["mocap_x"][home_mask]
    home_y = data["mocap_y"][home_mask]
    home_distance = np.hypot(home_x - home_xy[0], home_y - home_xy[1])
    zoom_mask = home_distance <= zoom_radius

    if np.count_nonzero(zoom_mask) < 2:
        fallback_start = max(0, home_x.size - max(2, home_x.size // 5))
        zoom_mask = np.zeros(home_x.size, dtype=bool)
        zoom_mask[fallback_start:] = True

    figure, axis = plt.subplots(figsize=(5.6, 5.0))
    axis.plot(
        home_x[zoom_mask],
        home_y[zoom_mask],
        color=HOME_COLOR,
        lw=1.8,
        marker=".",
        markersize=2.5,
        label="Homing endpoint trajectory",
    )
    axis.scatter(
        home_xy[0],
        home_xy[1],
        s=105,
        marker="*",
        color=START_COLOR,
        edgecolor="black",
        linewidth=0.5,
        zorder=6,
        label="Start / home",
    )
    axis.scatter(
        home_x[-1],
        home_y[-1],
        s=55,
        marker="o",
        facecolor="none",
        edgecolor=HOME_COLOR,
        linewidth=1.4,
        zorder=6,
        label="Final measured position",
    )
    axis.set_xlim(home_xy[0] - zoom_radius, home_xy[0] + zoom_radius)
    axis.set_ylim(home_xy[1] - zoom_radius, home_xy[1] + zoom_radius)
    axis.set_xlabel(r"$x$ (m)")
    axis.set_ylabel(r"$y$ (m)")
    axis.set_title("Local view of the homing endpoint region.")
    axis.grid(True, alpha=0.28)
    axis.set_aspect("equal", adjustable="box")
    axis.legend(loc="best", frameon=True)
    figure.tight_layout()
    _save_figure(figure, output_dir, "figure5_home_zoom", dpi)


def _parse_args():
    parser = argparse.ArgumentParser(
        description="从单机导航/归航 CSV 后处理生成论文图 2–5。"
    )
    parser.add_argument("csv_file", type=Path, help="飞行程序生成的 CSV")
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=None,
        help="图片输出目录；默认使用 <CSV文件名>_figures",
    )
    parser.add_argument(
        "--dpi",
        type=int,
        default=300,
        help="PNG 分辨率（默认：300）",
    )
    parser.add_argument(
        "--zoom-radius",
        type=float,
        default=0.20,
        help="图 5 起点周围的半宽，单位 m（默认：0.20）",
    )
    parser.add_argument(
        "--no-setpoint",
        action="store_true",
        help="图 2 不绘制期望 setpoint 轨迹",
    )
    parser.add_argument(
        "--no-arrows",
        action="store_true",
        help="图 2 不绘制方向箭头",
    )
    parser.add_argument(
        "--skip-figure5",
        action="store_true",
        help="不生成可选的图 5 局部放大图",
    )
    args = parser.parse_args()

    if args.dpi <= 0:
        parser.error("--dpi 必须大于 0")
    if args.zoom_radius <= 0.0:
        parser.error("--zoom-radius 必须大于 0")

    args.csv_file = args.csv_file.resolve()
    if not args.csv_file.is_file():
        parser.error(f"CSV 文件不存在：{args.csv_file}")

    if args.output_dir is None:
        args.output_dir = (
            args.csv_file.parent / f"{args.csv_file.stem}_figures"
        )
    args.output_dir = args.output_dir.resolve()
    return args


def main():
    args = _parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)

    plt.rcParams.update(
        {
            "font.family": "DejaVu Sans",
            "font.size": 9,
            "axes.labelsize": 10,
            "axes.titlesize": 10,
            "legend.fontsize": 8,
            "lines.solid_capstyle": "round",
            "pdf.fonttype": 42,
            "ps.fonttype": 42,
        }
    )

    data = _load_csv(args.csv_file)
    nav_mask, home_mask, start_xy, goal_xy, home_xy = (
        _require_experiment_stages(data)
    )

    _plot_xy_trajectory(
        data,
        nav_mask,
        home_mask,
        start_xy,
        goal_xy,
        args.output_dir,
        args.dpi,
        show_setpoint=not args.no_setpoint,
        show_arrows=not args.no_arrows,
    )
    _plot_position_time(data, args.output_dir, args.dpi)
    nav_error, home_error = _plot_position_errors(
        data,
        nav_mask,
        home_mask,
        goal_xy,
        home_xy,
        args.output_dir,
        args.dpi,
    )

    if not args.skip_figure5:
        _plot_home_zoom(
            data,
            home_mask,
            home_xy,
            args.output_dir,
            args.dpi,
            args.zoom_radius,
        )

    print("")
    print(f"CSV 样本总数：{data['ros_time_sec'].size}")
    print(f"导航阶段样本数：{np.count_nonzero(nav_mask)}")
    print(f"归航阶段样本数：{np.count_nonzero(home_mask)}")
    print(
        f"起点：({start_xy[0]:.4f}, {start_xy[1]:.4f}) m"
    )
    print(f"目标点：({goal_xy[0]:.4f}, {goal_xy[1]:.4f}) m")
    print(f"导航末端误差：{nav_error[-1]:.4f} m")
    print(f"归航末端误差：{home_error[-1]:.4f} m")
    print(f"图片目录：{args.output_dir}")


if __name__ == "__main__":
    main()
