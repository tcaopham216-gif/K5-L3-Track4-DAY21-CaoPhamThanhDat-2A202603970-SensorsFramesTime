"""CP5 · Thời gian (slide 41–50, 52).

Mỗi điểm LiDAR được đo lúc t_point = scan_stamp − tau + t_rel. Driver gắn scan_stamp lúc nhận dữ liệu,
nên scan_stamp trễ hơn thời điểm bắt đầu thật của vòng quét một khoảng tau; tau là đại lượng cần tìm.
Camera đo lúc t_meas (giữa lúc phơi sáng).
odom: dict các mảng t, x, y, yaw (100 Hz) là pose của {B} trong {W}.
"""
from __future__ import annotations

import numpy as np

from lib.metrics import line_rms
from lib.poles import scan_centers

from . import camera, frames


class ExtrapolationError(ValueError):
    """Thời điểm truy vấn nằm ngoài khoảng có dữ liệu pose (không ngoại suy, giống tf2)."""


def interp_pose(t_query, odom: dict):
    """Pose (x, y, yaw) của robot tại t_query (vô hướng hoặc mảng), nội suy tuyến tính theo timestamp.

    Phải unwrap yaw (np.unwrap) trước khi nội suy, để góc không bị nhảy 2π khi đi qua ±π.
    Ném ExtrapolationError nếu có t_query ngoài [odom["t"][0], odom["t"][-1]].
    Trả ba mảng cùng hình dạng với t_query.
    Ví dụ (slide 45): x = 1,00 tại 2,20 s; 1,30 tại 2,40 s → x(2,30) = 1,15.
    """
    t = np.asarray(odom["t"], float)
    query = np.asarray(t_query, float)
    if np.any((query < t[0]) | (query > t[-1])):
        raise ExtrapolationError("Thời điểm truy vấn nằm ngoài khoảng odometry")
    return (np.interp(query, t, odom["x"]),
            np.interp(query, t, odom["y"]),
            np.interp(query, t, np.unwrap(odom["yaw"])))


def _lidar_to_world(points_L, t_point, calib, odom):
    points_B = frames.transform(calib["T_B_L"], points_L)
    x, y, yaw = interp_pose(t_point, odom)
    translation = np.stack((x, y, np.zeros_like(x)), axis=-1)
    return np.einsum("nij,nj->ni", lib_rot_z_batch(yaw), points_B) + translation


def project_center_at_camera_time(c_L, t_point, t_cam, calib: dict, odom: dict) -> np.ndarray:
    """Chuỗi slide 49 cho N tâm cọc: {L} lúc t_point → {B} → {W} (pose lúc t_point) → {B} (pose lúc t_cam)
    → {C} → pixel. Trả uv (N, 2).

    c_L (N, 3); t_point, t_cam (N,). Dùng interp_pose, frames.transform, frames.inv_T, camera.project.
    Pose của {B} trong {W} ở thời điểm t là: p_W = rot_z(yaw)·p_B + (x, y, 0); chiều ngược lại
    p_B = rot_z(yaw)ᵀ·(p_W − (x, y, 0)). Có thể dùng lib_rot_z_batch(yaw) để có (N, 3, 3).
    """
    points_W = _lidar_to_world(c_L, t_point, calib, odom)
    x, y, yaw = interp_pose(t_cam, odom)
    translation = np.stack((x, y, np.zeros_like(x)), axis=-1)
    points_B = np.einsum("nji,nj->ni", lib_rot_z_batch(yaw), points_W - translation)
    points_C = frames.transform(frames.inv_T(calib["T_B_C"]), points_B)
    return camera.project(calib["K"], points_C)[0]


def estimate_tau(log, calib: dict, grid_ms=None, segments=("S1", "S2", "S3")) -> tuple[float, dict]:
    """Ước lượng tau (s).

    Với mỗi tau trên grid_ms (mặc định −50…250 ms, bước 2 ms): gọi tau_cost cho từng đoạn, rồi cộng tổng bình
    phương sai số của mọi đoạn, tức sum(rms² · n). Chọn tau cho tổng này nhỏ nhất. Sau đó quét mịn ±3 ms quanh
    giá trị đó, bước 0,25 ms.

    Trả (tau_s, curves) với curves = {"grid_ms": [...], "<đoạn>": [rms...], "total": [rms...]}
    (đường cost trên lưới thô, rms tính bằng px).
    """
    grid = np.arange(-50.0, 251.0, 2.0) if grid_ms is None else np.asarray(grid_ms, float)
    segments = tuple(segments)
    if not grid.size or not segments:
        raise ValueError("Cần ít nhất một độ trễ và một đoạn chuyển động")

    def evaluate_grid(candidates):
        squared_errors = []
        curves = {seg: [] for seg in segments}
        curves["total"] = []
        for milliseconds in candidates:
            error_sum, count = 0.0, 0
            for seg in segments:
                try:
                    rms, n = tau_cost(log, calib, milliseconds / 1000, seg)
                except ExtrapolationError:
                    error_sum = float("inf")
                    rms, n = float("nan"), 0
                curves[seg].append(rms)
                if n:
                    error_sum += rms**2 * n
                    count += n
            squared_errors.append(error_sum if count else float("inf"))
            curves["total"].append(float(np.sqrt(error_sum / count))
                                   if count and np.isfinite(error_sum) else float("nan"))
        return squared_errors, curves

    errors, curves = evaluate_grid(grid)
    if not np.isfinite(errors).any():
        raise ValueError("Không có ứng viên độ trễ với cặp đo hợp lệ")
    coarse = grid[np.argmin(errors)]
    fine_grid = coarse + np.arange(-3.0, 3.125, 0.25)
    fine_errors, _ = evaluate_grid(fine_grid)
    tau = fine_grid[np.argmin(fine_errors)] / 1000
    return float(tau), {"grid_ms": grid.tolist(), **curves}


def world_shift(log, calib: dict, tau: float) -> dict:
    """Đưa tâm cọc sang {W} bằng pose tại t_point = scan_stamp − tau + t_rel, trung bình theo cọc trong mỗi đoạn
    S0, S1, S2; độ dời dọc x của S1 và S2 so với S0 (trung bình trên các cọc có ở cả hai đoạn).

    Cọc đứng yên nên nếu tau đúng thì độ dời ≈ 0. Với tau sai một lượng Δ, độ dời ≈ v·Δ (slide 44).
    Trả {"dx_S1_m", "dx_S2_m", "v_S1", "v_S2" (tốc độ trung bình từ odom = quãng đường đầu–cuối / thời gian), "ratio" = dx_S1/dx_S2,
         "tau_S1_ms" = (tau + dx_S1/v_S1)·1000, "tau_S2_ms" tương tự}.
    """
    centers = scan_centers(log.lidar, calib["pole_radius"])
    scan_times = log.lidar["scan_stamp"][centers["scan_id"]]
    point_times = scan_times - tau + centers["t_rel"]
    ids = centers["pole_id"]

    def segment_positions(segment):
        t0, t1 = log.segment(segment)
        odom_times = log.odom["t"]
        selected = ((scan_times >= t0) & (scan_times <= t1)
                    & (point_times >= odom_times[0]) & (point_times <= odom_times[-1]))
        points = _lidar_to_world(centers["c_L"][selected].reshape(-1, 3),
                                 point_times[selected], calib, log.odom)
        selected_ids = ids[selected]
        return {pole: points[selected_ids == pole, 0].mean() for pole in np.unique(selected_ids)}

    static = segment_positions("S0")
    report = {}
    for seg in ("S1", "S2"):
        moving = segment_positions(seg)
        common = static.keys() & moving.keys()
        dx = float(np.mean([moving[pole] - static[pole] for pole in common])) if common else float("nan")
        t0, t1 = log.segment(seg)
        x, y, _ = interp_pose([t0, t1], log.odom)
        speed = float(np.hypot(x[1] - x[0], y[1] - y[0]) / (t1 - t0))
        report[f"dx_{seg}_m"] = dx
        report[f"v_{seg}"] = speed
        report[f"tau_{seg}_ms"] = (tau + dx / speed) * 1000 if speed else float("nan")
    denominator = report["dx_S2_m"]
    report["ratio"] = report["dx_S1_m"] / denominator if denominator else float("nan")
    return report


def deskew_scan(points_L, t_rel, t0: float, calib: dict, odom: dict) -> np.ndarray:
    """Đưa mọi điểm của một vòng quét về hệ {B} tại thời điểm t0 (đầu vòng quét thật) (slide 46).

    Điểm i đo lúc t0 + t_rel[i]: {L} → {B} (calib["T_B_L"]) → {W} (pose lúc t0 + t_rel[i]) → {B} (pose lúc t0).
    Trả (N, 3).
    """
    points_W = _lidar_to_world(points_L, t0 + np.asarray(t_rel, float), calib, odom)
    x, y, yaw = interp_pose(t0, odom)
    return (points_W - [x, y, 0.0]) @ frames.rot_z(yaw)


# ---------------------------------------------------------------- cho sẵn
def camera_time(cam: dict) -> np.ndarray:
    """Timestamp dùng để ghép số đo camera: thời điểm đo (giữa phơi sáng), không phải lúc nhận (slide 43). (cho sẵn)"""
    return cam["t_meas"]


def lib_rot_z_batch(yaw) -> np.ndarray:
    """(N, 3, 3) ma trận xoay quanh z cho từng góc. (cho sẵn)"""
    yaw = np.atleast_1d(np.asarray(yaw, float))
    c, s = np.cos(yaw), np.sin(yaw)
    R = np.zeros((yaw.size, 3, 3))
    R[:, 0, 0], R[:, 0, 1], R[:, 1, 0], R[:, 1, 1], R[:, 2, 2] = c, -s, s, c, 1.0
    return R


def pair_frames(log, calib: dict, segment: str) -> dict:
    """Ghép mỗi phát hiện camera trong đoạn với tâm cùng cọc ở vòng quét có (scan_stamp + t_rel) gần t_cam nhất.

    Trả dict: c_L (N, 3), t_point_raw = scan_stamp + t_rel (N,), t_cam (N,), uv_cam (N, 2). Cache trong log.cache.
    """
    key = ("pairs", segment, calib["pole_radius"], id(camera_time))
    if key in log.cache:
        return log.cache[key]
    t0, t1 = log.segment(segment)
    cen = scan_centers(log.lidar, calib["pole_radius"])
    t_raw = log.lidar["scan_stamp"][cen["scan_id"]] + cen["t_rel"]
    cam = log.camera
    tc = camera_time(cam)
    m = (tc >= t0) & (tc <= t1)
    rows = {"c_L": [], "t_point_raw": [], "t_cam": [], "uv_cam": []}
    for k in np.flatnonzero(m):
        idx = np.flatnonzero(cen["pole_id"] == cam["pole_id"][k])
        if idx.size == 0:
            continue
        j = idx[np.argmin(np.abs(t_raw[idx] - tc[k]))]
        if abs(t_raw[j] - tc[k]) > 0.1:
            continue
        rows["c_L"].append(cen["c_L"][j])
        rows["t_point_raw"].append(t_raw[j])
        rows["t_cam"].append(tc[k])
        rows["uv_cam"].append([cam["u"][k], cam["v"][k]])
    out = {k: np.asarray(v, float) for k, v in rows.items()}
    log.cache[key] = out
    return out


def tau_cost(log, calib: dict, tau: float, segment: str) -> tuple[float, int]:
    """RMS pixel (px) giữa LiDAR (đưa về mốc ảnh bằng pose nội suy) và camera trên một đoạn, với tau cho trước.
    Trả (rms, số cặp)."""
    p = pair_frames(log, calib, segment)
    if len(p["t_cam"]) == 0:
        return float("nan"), 0
    uv = project_center_at_camera_time(p["c_L"], p["t_point_raw"] - tau, p["t_cam"], calib, log.odom)
    d = np.sum((uv - p["uv_cam"]) ** 2, axis=1)
    d = d[np.isfinite(d)]
    return float(np.sqrt(np.mean(d))), int(d.size)


def deskew_report(log, calib: dict, tau: float, segment: str = "S3") -> dict:
    """Độ thẳng của tường (RMS khoảng cách tới đường thẳng fit, m) trước và sau deskew, trung vị trên các vòng quét."""
    t0, t1 = log.segment(segment)
    L = log.lidar
    before, after = [], []
    for s in np.flatnonzero((L["scan_stamp"] - tau >= t0) & (L["scan_stamp"] - tau + 0.1 <= t1)):
        m = (L["scan_id"] == s) & (L["label"] == 0)
        if m.sum() < 20:
            continue
        P = L["points"][m]
        naive = frames.transform(calib["T_B_L"], P[:, :3])
        fixed = deskew_scan(P[:, :3], P[:, 3], L["scan_stamp"][s] - tau, calib, log.odom)
        before.append(line_rms(naive[:, :2]))
        after.append(line_rms(fixed[:, :2]))
    return {"segment": segment, "n_scans": len(before),
            "wall_rms_before_m": float(np.median(before)) if before else float("nan"),
            "wall_rms_after_m": float(np.median(after)) if after else float("nan")}
