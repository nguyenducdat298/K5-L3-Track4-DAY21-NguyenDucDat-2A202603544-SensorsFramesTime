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
    t_odom = np.asarray(odom["t"], float)
    tq = np.asarray(t_query, float)
    if np.any(tq < t_odom[0]) or np.any(tq > t_odom[-1]):
        raise ExtrapolationError("t_query outside odom time range")
    x = np.asarray(np.interp(tq, t_odom, np.asarray(odom["x"], float)), float)
    y = np.asarray(np.interp(tq, t_odom, np.asarray(odom["y"], float)), float)
    yaw_u = np.unwrap(np.asarray(odom["yaw"], float))
    yaw = np.asarray(np.interp(tq, t_odom, yaw_u), float)
    return x, y, yaw


def project_center_at_camera_time(c_L, t_point, t_cam, calib: dict, odom: dict) -> np.ndarray:
    """Chuỗi slide 49 cho N tâm cọc: {L} lúc t_point → {B} → {W} (pose lúc t_point) → {B} (pose lúc t_cam)
    → {C} → pixel. Trả uv (N, 2).

    c_L (N, 3); t_point, t_cam (N,). Dùng interp_pose, frames.transform, frames.inv_T, camera.project.
    Pose của {B} trong {W} ở thời điểm t là: p_W = rot_z(yaw)·p_B + (x, y, 0); chiều ngược lại
    p_B = rot_z(yaw)ᵀ·(p_W − (x, y, 0)). Có thể dùng lib_rot_z_batch(yaw) để có (N, 3, 3).
    """
    c_B = frames.transform(calib["T_B_L"], c_L)
    x_p, y_p, yaw_p = interp_pose(t_point, odom)
    R_p = lib_rot_z_batch(yaw_p)
    p_W = np.einsum("nij,nj->ni", R_p, c_B) + np.column_stack([x_p, y_p, np.zeros_like(x_p)])

    x_c, y_c, yaw_c = interp_pose(t_cam, odom)
    R_c = lib_rot_z_batch(yaw_c)
    dp = p_W - np.column_stack([x_c, y_c, np.zeros_like(x_c)])
    p_B_cam = np.einsum("nji,nj->ni", R_c, dp)

    p_C = frames.transform(frames.inv_T(calib["T_B_C"]), p_B_cam)
    uv, _ = camera.project(calib["K"], p_C)
    return uv


def estimate_tau(log, calib: dict, grid_ms=None, segments=("S1", "S2", "S3")) -> tuple[float, dict]:
    """Ước lượng tau (s).

    Với mỗi tau trên grid_ms (mặc định −50…250 ms, bước 2 ms): gọi tau_cost cho từng đoạn, rồi cộng tổng bình
    phương sai số của mọi đoạn, tức sum(rms² · n). Chọn tau cho tổng này nhỏ nhất. Sau đó quét mịn ±3 ms quanh
    giá trị đó, bước 0,25 ms.

    Trả (tau_s, curves) với curves = {"grid_ms": [...], "<đoạn>": [rms...], "total": [rms...]}
    (đường cost trên lưới thô, rms tính bằng px).
    """
    if grid_ms is None:
        grid_ms = np.arange(-50.0, 250.0 + 1e-9, 2.0)
    grid_ms = np.asarray(grid_ms, float)

    curves: dict[str, list[float]] = {"grid_ms": grid_ms.tolist()}
    for seg in segments:
        curves[seg] = []
    curves["total"] = []

    best_sse = float("inf")
    best_ms = float(grid_ms[0])

    for ms in grid_ms:
        tau = float(ms) / 1000.0
        sse = 0.0
        total_n = 0
        for seg in segments:
            rms, n = tau_cost(log, calib, tau, seg)
            curves[seg].append(float(rms))
            if n > 0 and np.isfinite(rms):
                sse += (rms ** 2) * n
                total_n += n
        total_rms = float(np.sqrt(sse / total_n)) if total_n > 0 else float("nan")
        curves["total"].append(total_rms)
        if total_n > 0 and sse < best_sse:
            best_sse = sse
            best_ms = float(ms)

    fine_ms = np.arange(best_ms - 3.0, best_ms + 3.0 + 1e-9, 0.25)
    best_fine_sse = float("inf")
    best_fine_ms = best_ms
    for ms in fine_ms:
        tau = float(ms) / 1000.0
        sse = 0.0
        total_n = 0
        for seg in segments:
            rms, n = tau_cost(log, calib, tau, seg)
            if n > 0 and np.isfinite(rms):
                sse += (rms ** 2) * n
                total_n += n
        if total_n > 0 and sse < best_fine_sse:
            best_fine_sse = sse
            best_fine_ms = float(ms)

    return float(best_fine_ms / 1000.0), curves


def world_shift(log, calib: dict, tau: float) -> dict:
    """Đưa tâm cọc sang {W} bằng pose tại t_point = scan_stamp − tau + t_rel, trung bình theo cọc trong mỗi đoạn
    S0, S1, S2; độ dời dọc x của S1 và S2 so với S0 (trung bình trên các cọc có ở cả hai đoạn).

    Cọc đứng yên nên nếu tau đúng thì độ dời ≈ 0. Với tau sai một lượng Δ, độ dời ≈ v·Δ (slide 44).
    Trả {"dx_S1_m", "dx_S2_m", "v_S1", "v_S2" (tốc độ trung bình từ odom = quãng đường đầu–cuối / thời gian), "ratio" = dx_S1/dx_S2,
         "tau_S1_ms" = (tau + dx_S1/v_S1)·1000, "tau_S2_ms" tương tự}.
    """
    cen = scan_centers(log.lidar, calib["pole_radius"])
    c_B = frames.transform(calib["T_B_L"], cen["c_L"])
    t_pt = log.lidar["scan_stamp"][cen["scan_id"]] - float(tau) + cen["t_rel"]

    mean_x: dict[str, dict[int, float]] = {}
    for seg in ("S0", "S1", "S2"):
        t0, t1 = log.segment(seg)
        m = (t_pt >= t0) & (t_pt <= t1)
        x_p, y_p, yaw_p = interp_pose(t_pt[m], log.odom)
        R_p = lib_rot_z_batch(yaw_p)
        p_W = np.einsum("nij,nj->ni", R_p, c_B[m]) + np.column_stack([x_p, y_p, np.zeros_like(x_p)])
        seg_map: dict[int, float] = {}
        pids_m = cen["pole_id"][m]
        for pid in np.unique(pids_m):
            seg_map[int(pid)] = float(np.mean(p_W[pids_m == pid, 0]))
        mean_x[seg] = seg_map

    def mean_dx(seg: str) -> float:
        common = sorted(set(mean_x[seg]) & set(mean_x["S0"]))
        return float(np.mean([mean_x[seg][pid] - mean_x["S0"][pid] for pid in common]))

    def seg_speed(seg: str) -> float:
        t0, t1 = log.segment(seg)
        x0, y0, _ = interp_pose(t0, log.odom)
        x1, y1, _ = interp_pose(t1, log.odom)
        return float(np.hypot(x1 - x0, y1 - y0) / (t1 - t0))

    dx_s1 = mean_dx("S1")
    dx_s2 = mean_dx("S2")
    v_s1 = seg_speed("S1")
    v_s2 = seg_speed("S2")
    return {
        "dx_S1_m": dx_s1,
        "dx_S2_m": dx_s2,
        "v_S1": v_s1,
        "v_S2": v_s2,
        "ratio": float(dx_s1 / dx_s2),
        "tau_S1_ms": float((tau + dx_s1 / v_s1) * 1000.0),
        "tau_S2_ms": float((tau + dx_s2 / v_s2) * 1000.0),
    }


def deskew_scan(points_L, t_rel, t0: float, calib: dict, odom: dict) -> np.ndarray:
    """Đưa mọi điểm của một vòng quét về hệ {B} tại thời điểm t0 (đầu vòng quét thật) (slide 46).

    Điểm i đo lúc t0 + t_rel[i]: {L} → {B} (calib["T_B_L"]) → {W} (pose lúc t0 + t_rel[i]) → {B} (pose lúc t0).
    Trả (N, 3).
    """
    p_B = frames.transform(calib["T_B_L"], points_L)
    t_rel = np.asarray(t_rel, float)
    x_i, y_i, yaw_i = interp_pose(float(t0) + t_rel, odom)
    R_i = lib_rot_z_batch(yaw_i)
    p_W = np.einsum("nij,nj->ni", R_i, p_B) + np.column_stack([x_i, y_i, np.zeros_like(x_i)])

    x_0, y_0, yaw_0 = interp_pose(float(t0), odom)
    R_0 = frames.rot_z(float(yaw_0))
    dp = p_W - np.array([float(x_0), float(y_0), 0.0])
    return dp @ R_0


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
