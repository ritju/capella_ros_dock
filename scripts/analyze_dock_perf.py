#!/usr/bin/env python3
"""Analyze recent docking sessions recorded by capella_ros_dock.

The data is read from the SQLite database written by DockPerfLogger
(default: /map/data/dock_perf.db3).  The script is read-only and does not
modify the database.

After building the package it can be started with:

    ros2 run capella_ros_dock analyze_dock_perf.py -n 3

It can also be run directly:

    python3 scripts/analyze_dock_perf.py -n 3 --db /path/to/dock_perf.db3
"""

from __future__ import annotations

import argparse
import math
import os
import sqlite3
import sys
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence


DEFAULT_DB_PATH = "/map/data/dock_perf.db3"
MAX_SESSIONS = 105
PRUNE_BATCH = 15

STATUS_OK = "OK"
STATUS_WARN = "WARN"
STATUS_FAIL = "FAIL"

ERROR_CODE_TEXT: Dict[int, str] = {
    0: "success",
    1: "already running",
    2: "blocked",
    3: "invalid param",
    5: "cancelled",
    10: "interface failed",
    11: "exceed runtime",
    12: "timeout change pose",
    13: "timeout response",
    20: "camera not ready",
    21: "obstacle",
    22: "marker not visible",
    23: "not in position",
    30: "bluetooth not found",
    31: "bluetooth connect error",
    32: "bluetooth no data",
    33: "invalid protocol",
    40: "unknown",
}


@dataclass
class Thresholds:
    pre_angle_switch_limit: int
    entry_y_tol: float
    entry_yaw_tol: float
    end_x_tol: float
    end_y_tol: float
    end_yaw_tol: float
    end_target_x: float
    end_target_y: float
    end_target_yaw: float


def env_float(name: str, default: float) -> float:
    raw = os.environ.get(name)
    if raw is None or raw.strip() == "":
        return default
    try:
        return float(raw)
    except ValueError:
        print(
            f"警告: 环境变量 {name}={raw!r} 不是数值，忽略并使用默认值 {default}",
            file=sys.stderr,
        )
        return default


def resolve_db_path(explicit: Optional[str]) -> Path:
    if explicit:
        path = Path(explicit).expanduser()
    else:
        env_path = os.environ.get("DOCK_PERF_DB_PATH", "").strip()
        path = Path(env_path).expanduser() if env_path else Path(DEFAULT_DB_PATH)
    if path.is_dir():
        path = path / "dock_perf.db3"
    return path


def open_read_only(path: Path) -> sqlite3.Connection:
    uri = f"{path.resolve().as_uri()}?mode=ro"
    conn = sqlite3.connect(uri, uri=True, timeout=5.0)
    conn.row_factory = sqlite3.Row
    return conn


def shortest_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def grade_error(err: float, tol: float) -> str:
    value = abs(err)
    if value <= tol + 1e-12:
        return STATUS_OK
    if value <= 2.0 * tol + 1e-12:
        return STATUS_WARN
    return STATUS_FAIL


def fmt_num(value: Optional[float], digits: int = 3) -> str:
    if value is None:
        return "-"
    return f"{float(value):.{digits}f}"


def fmt_signed(value: Optional[float], digits: int = 4) -> str:
    if value is None:
        return "-"
    return f"{float(value):+.{digits}f}"


def fmt_time(timestamp: Optional[float]) -> str:
    if timestamp is None:
        return "-"
    try:
        return datetime.fromtimestamp(float(timestamp)).strftime("%Y-%m-%d %H:%M:%S")
    except (OSError, OverflowError, ValueError):
        return "-"


def fmt_duration(seconds: Optional[float]) -> str:
    if seconds is None:
        return "-"
    value = float(seconds)
    if value < 0:
        return "-"
    return f"{value:.1f}s"


def error_text(code: Optional[int]) -> str:
    if code is None:
        return "-"
    return ERROR_CODE_TEXT.get(int(code), "unknown")


def summarize_values(values: Sequence[float]) -> str:
    if not values:
        return "-"
    mean = sum(values) / len(values)
    return f"mean={mean:.4f}, max={max(values):.4f}"


def analyze_session(
    session: sqlite3.Row,
    phases: Sequence[sqlite3.Row],
    thresholds: Thresholds,
) -> Dict[str, Any]:
    names = [str(p["phase_name"]) for p in phases]
    angle_indices = [i for i, name in enumerate(names) if name == "ANGLE_TO_GOAL"]
    first_angle_idx = angle_indices[0] if angle_indices else None
    pre_angle_switches = first_angle_idx

    # Re-entries are counted only for phases before the first ANGLE_TO_GOAL
    # entry.  If the session never reached it, use all recorded phases for
    # diagnostics.
    prefix = phases[:first_angle_idx] if first_angle_idx is not None else phases
    max_enter_counts: Dict[str, int] = {}
    for phase in prefix:
        name = str(phase["phase_name"])
        count = int(phase["enter_count"]) if phase["enter_count"] is not None else 1
        if count > max_enter_counts.get(name, 1):
            max_enter_counts[name] = count
    repeat_entries = sum(max(0, count - 1) for count in max_enter_counts.values())
    repeated_phases = [
        (name, count) for name, count in max_enter_counts.items() if count > 1
    ]
    abnormal_transitions = sum(
        1 for phase in phases if phase["transition_normal"] == 0
    )

    entry = phases[first_angle_idx] if first_angle_idx is not None else None
    entry_metrics: Optional[Dict[str, Any]] = None
    if entry is not None:
        entry_x = entry["start_charger_x"]
        entry_y = entry["start_charger_y"]
        entry_yaw = entry["start_charger_yaw"]
        entry_y_err = abs(float(entry_y)) if entry_y is not None else None
        entry_yaw_err = (
            abs(shortest_angle(float(entry_yaw))) if entry_yaw is not None else None
        )
        entry_metrics = {
            "x": entry_x,
            "y": entry_y,
            "yaw": entry_yaw,
            "map_x": entry["start_map_x"],
            "map_y": entry["start_map_y"],
            "map_yaw": entry["start_map_yaw"],
            "y_err": entry_y_err,
            "yaw_err": entry_yaw_err,
            "y_grade": grade_error(entry_y_err, thresholds.entry_y_tol)
            if entry_y_err is not None
            else None,
            "yaw_grade": grade_error(entry_yaw_err, thresholds.entry_yaw_tol)
            if entry_yaw_err is not None
            else None,
        }

    end_x = session["end_charger_x"]
    end_y = session["end_charger_y"]
    end_yaw = session["end_charger_yaw"]
    end_x_err = (
        float(end_x) - thresholds.end_target_x if end_x is not None else None
    )
    end_y_err = (
        float(end_y) - thresholds.end_target_y if end_y is not None else None
    )
    end_yaw_err = (
        shortest_angle(float(end_yaw) - thresholds.end_target_yaw)
        if end_yaw is not None
        else None
    )
    end_metrics: Optional[Dict[str, Any]] = None
    if end_x is not None and end_y is not None and end_yaw is not None:
        end_metrics = {
            "x": end_x,
            "y": end_y,
            "yaw": end_yaw,
            "map_x": session["end_robot_map_x"],
            "map_y": session["end_robot_map_y"],
            "map_yaw": session["end_robot_map_yaw"],
            "x_err": end_x_err,
            "y_err": end_y_err,
            "yaw_err": end_yaw_err,
            "x_grade": grade_error(end_x_err, thresholds.end_x_tol),
            "y_grade": grade_error(end_y_err, thresholds.end_y_tol),
            "yaw_grade": grade_error(end_yaw_err, thresholds.end_yaw_tol),
        }

    success = session["success"]
    verdict: str
    fail_reasons: List[str] = []
    warn_reasons: List[str] = []
    if success == 1:
        if first_angle_idx is None:
            fail_reasons.append("未进入 ANGLE_TO_GOAL")
        elif pre_angle_switches >= thresholds.pre_angle_switch_limit:
            fail_reasons.append(
                f"进入 ANGLE_TO_GOAL 前切换 {pre_angle_switches} 次"
                f"（要求 <{thresholds.pre_angle_switch_limit}）"
            )
        if (
            entry_metrics is None
            or entry_metrics["y_grade"] is None
            or entry_metrics["yaw_grade"] is None
        ):
            fail_reasons.append("缺少进入 ANGLE_TO_GOAL 时的位姿")
        else:
            if entry_metrics["y_grade"] == STATUS_FAIL:
                fail_reasons.append(
                    f"进入时横向偏差 {fmt_num(entry_metrics['y_err'])}m 超差"
                )
            elif entry_metrics["y_grade"] == STATUS_WARN:
                warn_reasons.append(
                    f"进入时横向偏差 {fmt_num(entry_metrics['y_err'])}m 偏大"
                )
            if entry_metrics["yaw_grade"] == STATUS_FAIL:
                fail_reasons.append(
                    f"进入时航向偏差 {fmt_num(entry_metrics['yaw_err'])}rad 超差"
                )
            elif entry_metrics["yaw_grade"] == STATUS_WARN:
                warn_reasons.append(
                    f"进入时航向偏差 {fmt_num(entry_metrics['yaw_err'])}rad 偏大"
                )
        if end_metrics is None:
            fail_reasons.append("缺少结束位姿")
        else:
            if end_metrics["x_grade"] == STATUS_FAIL:
                fail_reasons.append(
                    f"结束 x 误差 {fmt_signed(end_metrics['x_err'])}m 超差"
                )
            elif end_metrics["x_grade"] == STATUS_WARN:
                warn_reasons.append(
                    f"结束 x 误差 {fmt_signed(end_metrics['x_err'])}m 偏大"
                )
            if end_metrics["y_grade"] == STATUS_FAIL:
                fail_reasons.append(
                    f"结束 y 误差 {fmt_signed(end_metrics['y_err'])}m 超差"
                )
            elif end_metrics["y_grade"] == STATUS_WARN:
                warn_reasons.append(
                    f"结束 y 误差 {fmt_signed(end_metrics['y_err'])}m 偏大"
                )
            if end_metrics["yaw_grade"] == STATUS_FAIL:
                fail_reasons.append(
                    f"结束 yaw 误差 {fmt_signed(end_metrics['yaw_err'])}rad 超差"
                )
            elif end_metrics["yaw_grade"] == STATUS_WARN:
                warn_reasons.append(
                    f"结束 yaw 误差 {fmt_signed(end_metrics['yaw_err'])}rad 偏大"
                )
        if abnormal_transitions > 0:
            warn_reasons.append(f"存在 {abnormal_transitions} 次异常切换")
        if len(angle_indices) > 1:
            warn_reasons.append(f"ANGLE_TO_GOAL 进入了 {len(angle_indices)} 次")
        if fail_reasons:
            verdict = "不达标"
        elif warn_reasons:
            verdict = "需关注"
        else:
            verdict = "良好"
    elif success == 0:
        verdict = "失败"
    else:
        verdict = "未完成"

    return {
        "session_id": session["session_id"],
        "success": success,
        "verdict": verdict,
        "fail_reasons": fail_reasons,
        "warn_reasons": warn_reasons,
        "angle_reached": first_angle_idx is not None,
        "pre_angle_switches": pre_angle_switches,
        "repeat_entries": repeat_entries,
        "repeated_phases": repeated_phases,
        "abnormal_transitions": abnormal_transitions,
        "angle_goal_entries": len(angle_indices),
        "entry": entry_metrics,
        "end": end_metrics,
        "phase_names": names,
        "error_code": session["error_code"],
        "failure_reason": session["failure_reason"],
    }


def phase_sequence_text(phases: Sequence[sqlite3.Row]) -> str:
    parts: List[str] = []
    for phase in phases:
        name = str(phase["phase_name"])
        count = int(phase["enter_count"]) if phase["enter_count"] is not None else 1
        parts.append(f"{name}#{count}" if count > 1 else name)
    return " → ".join(parts) if parts else "(无阶段记录)"


def print_session_report(
    index: int,
    count: int,
    session: sqlite3.Row,
    phases: Sequence[sqlite3.Row],
    result: Dict[str, Any],
    thresholds: Thresholds,
) -> None:
    print("-" * 80)
    print(
        f"[{index}/{count}] session_id={session['session_id']}  (row id={session['id']})"
    )
    start_time = session["start_time"]
    end_time = session["end_time"]
    duration = (
        float(end_time) - float(start_time)
        if start_time is not None and end_time is not None
        else None
    )
    print(
        f"  时间: 开始 {fmt_time(start_time)}  结束 {fmt_time(end_time)}"
        f"  用时 {fmt_duration(duration)}"
    )
    success = session["success"]
    result_text = "成功" if success == 1 else ("失败" if success == 0 else "未完成")
    code = session["error_code"]
    reason = session["failure_reason"] if session["failure_reason"] else "-"
    print(f"  结果: {result_text}  code={code if code is not None else '-'}"
          f" ({error_text(code)})  failure_reason={reason}")

    total_switches = session["phase_switch_count"]
    computed_switches = max(len(phases) - 1, 0)
    if total_switches is None:
        total_switches = computed_switches
    print(
        f"  总阶段切换: {total_switches}"
        f"  本次移动距离: {fmt_num(session['session_distance_m'])} m"
        f"  累计角度: {fmt_num(session['session_angle_rad'])} rad"
    )

    print(
        "  起点: charger=("
        f"{fmt_num(session['start_charger_x'])}, {fmt_num(session['start_charger_y'])}, "
        f"{fmt_num(session['start_charger_yaw'])})  "
        f"start_diff=(dx={fmt_num(session['start_diff_x'])}, "
        f"dy={fmt_num(session['start_diff_y'])}, "
        f"dyaw={fmt_num(session['start_diff_yaw'])})"
    )
    print(f"  阶段序列: {phase_sequence_text(phases)}")

    if result["angle_reached"]:
        pre = result["pre_angle_switches"]
        status = "满足" if pre is not None and pre < thresholds.pre_angle_switch_limit else "不满足"
        print(
            f"  进入 ANGLE_TO_GOAL 前切换: {pre} 次"
            f" (要求 <{thresholds.pre_angle_switch_limit}) [{status}]"
        )
    else:
        print("  进入 ANGLE_TO_GOAL 前切换: 未进入 ANGLE_TO_GOAL")
    if result["repeated_phases"]:
        repeats = ", ".join(
            f"{name}×{enter_count}" for name, enter_count in result["repeated_phases"]
        )
        print(f"  重复进入阶段: {repeats}  (重复进入合计 {result['repeat_entries']} 次)")
    else:
        print("  重复进入阶段: 无")
    print(
        f"  异常切换: {result['abnormal_transitions']} 次; "
        f"ANGLE_TO_GOAL 进入次数: {result['angle_goal_entries']}"
    )

    entry = result["entry"]
    if entry is None:
        print("  进入 ANGLE_TO_GOAL 位姿: 未记录")
    else:
        print(
            "  进入 ANGLE_TO_GOAL 位姿: "
            f"charger=({fmt_num(entry['x'])}, {fmt_num(entry['y'])}, {fmt_num(entry['yaw'])})  "
            f"map=({fmt_num(entry['map_x'])}, {fmt_num(entry['map_y'])}, {fmt_num(entry['map_yaw'])})"
        )
        y_grade = entry["y_grade"] or "-"
        yaw_grade = entry["yaw_grade"] or "-"
        print(
            f"    横向误差 |y|={fmt_num(entry['y_err'])} m"
            f" (容差 {fmt_num(thresholds.entry_y_tol)}) [{y_grade}]"
        )
        print(
            f"    航向误差 |yaw|={fmt_num(entry['yaw_err'])} rad"
            f" (容差 {fmt_num(thresholds.entry_yaw_tol)}) [{yaw_grade}]"
        )

    end = result["end"]
    if end is None:
        print("  结束位姿: 未记录")
    else:
        print(
            "  结束位姿: "
            f"charger=({fmt_num(end['x'])}, {fmt_num(end['y'])}, {fmt_num(end['yaw'])})  "
            f"map=({fmt_num(end['map_x'])}, {fmt_num(end['map_y'])}, {fmt_num(end['map_yaw'])})"
        )
        print(
            f"    x 误差={fmt_signed(end['x_err'])} m"
            f" (目标 {fmt_num(thresholds.end_target_x)}, 容差 {fmt_num(thresholds.end_x_tol)})"
            f" [{end['x_grade']}]"
        )
        print(
            f"    y 误差={fmt_signed(end['y_err'])} m"
            f" (目标 {fmt_num(thresholds.end_target_y)}, 容差 {fmt_num(thresholds.end_y_tol)})"
            f" [{end['y_grade']}]"
        )
        print(
            f"    yaw 误差={fmt_signed(end['yaw_err'])} rad"
            f" (目标 {fmt_num(thresholds.end_target_yaw)}, 容差 {fmt_num(thresholds.end_yaw_tol)})"
            f" [{end['yaw_grade']}]"
        )
        if success != 1:
            print("    (该会话未成功结束，结束位姿仅作参考，不计入成功会话统计)")

    left = session["left_dis_sensor"]
    right = session["right_dis_sensor"]
    if left is None and right is None:
        print("  充电桩距离传感器: -")
    else:
        print(f"  充电桩距离传感器: left={left if left is not None else '-'}, "
              f"right={right if right is not None else '-'}")

    print(f"  结论: {result['verdict']}")
    if result["verdict"] in ("不达标", "需关注"):
        reasons = result["fail_reasons"] + result["warn_reasons"]
        print("  原因: " + "；".join(reasons))


def print_summary(results: Sequence[Dict[str, Any]], analyzed_count: int,
                  requested_count: int, thresholds: Thresholds) -> None:
    print("=" * 80)
    print(f"汇总（分析 {analyzed_count} 条，请求 {requested_count} 条）")
    verdict_counts: Dict[str, int] = {}
    for result in results:
        verdict = result["verdict"]
        verdict_counts[verdict] = verdict_counts.get(verdict, 0) + 1
    success_count = sum(1 for r in results if r["success"] == 1)
    fail_count = sum(1 for r in results if r["success"] == 0)
    incomplete_count = sum(1 for r in results if r["success"] is None)
    print(
        f"结果统计: 成功 {success_count}, 失败 {fail_count}, 未完成 {incomplete_count}; "
        f"质量判定: "
        + ", ".join(f"{name} {count}" for name, count in verdict_counts.items())
    )

    success_results = [r for r in results if r["success"] == 1]
    pre_ok = sum(
        1
        for r in success_results
        if r["angle_reached"]
        and r["pre_angle_switches"] is not None
        and r["pre_angle_switches"] < thresholds.pre_angle_switch_limit
    )
    entry_ok = sum(
        1
        for r in success_results
        if r["entry"] is not None
        and r["entry"]["y_grade"] is not None
        and r["entry"]["yaw_grade"] is not None
        and r["entry"]["y_grade"] != STATUS_FAIL
        and r["entry"]["yaw_grade"] != STATUS_FAIL
    )
    end_ok = sum(
        1
        for r in success_results
        if r["end"] is not None
        and r["end"]["x_grade"] != STATUS_FAIL
        and r["end"]["y_grade"] != STATUS_FAIL
        and r["end"]["yaw_grade"] != STATUS_FAIL
    )
    print(
        f"成功会话检查（共 {len(success_results)} 条）: "
        f"进入 ANGLE_TO_GOAL 前切换 <{thresholds.pre_angle_switch_limit}: {pre_ok}/{len(success_results)}; "
        f"进入位姿无 FAIL: {entry_ok}/{len(success_results)}; "
        f"结束位姿无 FAIL: {end_ok}/{len(success_results)}"
    )

    entry_y = [r["entry"]["y_err"] for r in success_results
               if r["entry"] is not None and r["entry"]["y_err"] is not None]
    entry_yaw = [r["entry"]["yaw_err"] for r in success_results
                 if r["entry"] is not None and r["entry"]["yaw_err"] is not None]
    end_x = [abs(r["end"]["x_err"]) for r in success_results
             if r["end"] is not None and r["end"]["x_err"] is not None]
    end_y = [abs(r["end"]["y_err"]) for r in success_results
             if r["end"] is not None and r["end"]["y_err"] is not None]
    end_yaw = [abs(r["end"]["yaw_err"]) for r in success_results
               if r["end"] is not None and r["end"]["yaw_err"] is not None]
    print("成功会话误差（绝对值）:")
    print(f"  进入 |y|: {summarize_values(entry_y)}; 进入 |yaw|: {summarize_values(entry_yaw)}")
    print(
        f"  结束 |x|: {summarize_values(end_x)}; 结束 |y|: {summarize_values(end_y)}; "
        f"结束 |yaw|: {summarize_values(end_yaw)}"
    )

    non_good = [r for r in results if r["verdict"] != "良好"]
    if non_good:
        print("非良好会话:")
        for result in non_good:
            if result["verdict"] == "失败":
                detail = (
                    f"code={result['error_code'] if result['error_code'] is not None else '-'} "
                    f"({error_text(result['error_code'])})"
                )
                if result["failure_reason"]:
                    detail += f", reason={result['failure_reason']}"
            elif result["verdict"] == "未完成":
                detail = "success 为空（可能进程在会话结束前终止）"
            else:
                detail = "；".join(result["fail_reasons"] + result["warn_reasons"])
            print(f"  - {result['session_id']}: {result['verdict']} ({detail})")
    else:
        print("非良好会话: 无")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="只读分析最近 N 次回充性能记录（dock_perf.db3）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument(
        "-n", "--last", type=int, default=3, metavar="N",
        help="分析最近 N 次会话",
    )
    parser.add_argument(
        "--db", default=None,
        help="dock_perf.db3 文件或其所在目录；默认取 DOCK_PERF_DB_PATH 或 /map/data/dock_perf.db3",
    )
    parser.add_argument(
        "--offset-last-docked-distance", type=float,
        default=env_float("LAST_DOCKED_DISTANCE_OFFSET", 0.30),
        help="目标结束位姿 x 的绝对值；目标 x = -该值",
    )
    parser.add_argument(
        "--goal-y-correction", type=float, default=0.0,
        help="目标结束位姿 y",
    )
    parser.add_argument(
        "--target-end-yaw", type=float, default=0.0,
        help="目标结束位姿 yaw（rad）",
    )
    parser.add_argument(
        "--pre-angle-switch-limit", type=int, default=8,
        help="进入 ANGLE_TO_GOAL 前切换次数达到或超过该值判为不满足",
    )
    parser.add_argument(
        "--entry-y-tol", type=float, default=0.08,
        help="进入 ANGLE_TO_GOAL 时横向容差（m）",
    )
    parser.add_argument(
        "--entry-yaw-tol", type=float, default=0.15,
        help="进入 ANGLE_TO_GOAL 时航向容差（rad）",
    )
    parser.add_argument(
        "--end-x-tol", type=float, default=0.03,
        help="结束位姿 x 容差（m）",
    )
    parser.add_argument(
        "--end-y-tol", type=float, default=0.02,
        help="结束位姿 y 容差（m）",
    )
    parser.add_argument(
        "--end-yaw-tol", type=float, default=0.05,
        help="结束位姿 yaw 容差（rad）",
    )
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.last < 1:
        parser.error("--last 必须 >= 1")

    db_path = resolve_db_path(args.db)
    if not db_path.exists():
        print(
            f"错误: 找不到数据库文件: {db_path}\n"
            "请用 --db 指定数据库文件或目录；默认路径为 /map/data/dock_perf.db3。",
            file=sys.stderr,
        )
        return 2

    wal_path = Path(str(db_path) + "-wal")
    if wal_path.exists() and wal_path.stat().st_size > 0:
        print(
            f"提示: 检测到未合并的 WAL 文件 {wal_path}（{wal_path.stat().st_size} bytes），"
            "本次读取会包含 WAL 中已提交的数据；复制数据库时请同时复制 -wal/-shm。"
        )

    try:
        conn = open_read_only(db_path)
    except sqlite3.Error as exc:
        print(
            f"错误: 无法只读打开数据库 {db_path}: {exc}\n"
            "若数据包含 WAL，请确保同目录存在 -wal/-shm，或复制一份可写副本后再用 --db 指定。",
            file=sys.stderr,
        )
        return 2

    try:
        required = {"dock_perf_sessions", "dock_perf_phases"}
        tables = {
            str(row[0])
            for row in conn.execute(
                "SELECT name FROM sqlite_master WHERE type='table'"
            )
        }
        missing = required - tables
        if missing:
            print(
                f"错误: 数据库 {db_path} 中缺少表: {', '.join(sorted(missing))}\n"
                "如果该数据库是由回充功能生成的，可能是主库尚未合并 WAL；"
                "请同时复制 dock_perf.db3-wal 和 dock_perf.db3-shm，"
                "或在停止写入后执行 PRAGMA wal_checkpoint(TRUNCATE)。",
                file=sys.stderr,
            )
            return 2

        total_sessions = int(
            conn.execute("SELECT COUNT(*) FROM dock_perf_sessions").fetchone()[0]
        )
        sessions = conn.execute(
            "SELECT * FROM dock_perf_sessions "
            "ORDER BY start_time DESC, id DESC LIMIT ?",
            (args.last,),
        ).fetchall()

        thresholds = Thresholds(
            pre_angle_switch_limit=args.pre_angle_switch_limit,
            entry_y_tol=args.entry_y_tol,
            entry_yaw_tol=args.entry_yaw_tol,
            end_x_tol=args.end_x_tol,
            end_y_tol=args.end_y_tol,
            end_yaw_tol=args.end_yaw_tol,
            end_target_x=-args.offset_last_docked_distance,
            end_target_y=args.goal_y_correction,
            end_target_yaw=args.target_end_yaw,
        )

        print("回充性能分析（只读）")
        print(f"数据库: {db_path}")
        print(
            f"数据库会话总数: {total_sessions}（保留策略: 上限 {MAX_SESSIONS}，"
            f"超过时移除最早 {PRUNE_BATCH} 条及其阶段记录）"
        )
        if total_sessions > MAX_SESSIONS:
            print(
                f"注意: 当前会话数 {total_sessions} 超过 {MAX_SESSIONS}；"
                "新版 motion_control 在启动或会话结束时会裁剪，旧库需等待新版运行。"
            )
        print(
            f"结束位姿目标: x={thresholds.end_target_x:.3f}, "
            f"y={thresholds.end_target_y:.3f}, yaw={thresholds.end_target_yaw:.3f}"
        )
        print(
            f"判定阈值: 进入 ANGLE_TO_GOAL 前切换 <{thresholds.pre_angle_switch_limit}; "
            f"进入 y<={thresholds.entry_y_tol:.3f}m, yaw<={thresholds.entry_yaw_tol:.3f}rad; "
            f"结束 x<={thresholds.end_x_tol:.3f}m, y<={thresholds.end_y_tol:.3f}m, "
            f"yaw<={thresholds.end_yaw_tol:.3f}rad"
        )
        if len(sessions) < args.last:
            print(f"数据库只有 {len(sessions)} 条会话，少于请求的 {args.last} 条，按实际条数分析。")
        if not sessions:
            print("没有可分析的回充会话。")
            return 0

        session_ids = [row["session_id"] for row in sessions]
        if len(set(session_ids)) != len(session_ids):
            print(
                "警告: 最近会话中存在重复的 session_id；阶段记录可能无法唯一归属，请检查数据。",
                file=sys.stderr,
            )

        results: List[Dict[str, Any]] = []
        for index, session in enumerate(sessions, start=1):
            phases = conn.execute(
                "SELECT * FROM dock_perf_phases WHERE session_id = ? ORDER BY id ASC",
                (session["session_id"],),
            ).fetchall()
            result = analyze_session(session, phases, thresholds)
            results.append(result)
            print_session_report(
                index, len(sessions), session, phases, result, thresholds
            )

        print_summary(results, len(sessions), args.last, thresholds)
        return 0
    except sqlite3.Error as exc:
        print(f"错误: 读取数据库失败: {exc}", file=sys.stderr)
        return 2
    finally:
        conn.close()


if __name__ == "__main__":
    sys.exit(main())
