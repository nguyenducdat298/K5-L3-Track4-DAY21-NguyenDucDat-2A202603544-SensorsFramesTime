"""CP4 · Chẩn đoán lệch khi đứng yên (slide 37–39, 52).

Khi robot đứng yên, độ trễ thời gian không gây lệch, nên mọi lệch giữa LiDAR và camera ở đoạn S0 đều do
sai số lắp đặt. Từ dữ liệu chỉ đo được ᶜT_L, nên lab quy ước coi ᴮT_C là đúng và sửa ᴮT_L (docs/FRAMES.md):
    ᴮT_L_mới = make_T(rot_z(theta) @ R_cũ, t_cũ + (0, d, 0))
"""
from __future__ import annotations

import numpy as np

from lib.poles import scan_centers

from . import camera, frames


def pole_residuals(log, calib: dict, segment: str = "S0") -> dict:
    """Độ lệch pixel giữa tâm cọc từ LiDAR (đã chiếu lên ảnh) và vị trí cọc camera phát hiện, trung bình theo từng cọc.

    Các bước:
      1. Lấy tâm cọc trong {L} (lib.poles.scan_centers) ở các vòng quét có scan_stamp thuộc đoạn;
         lấy trung bình theo từng cọc.
      2. Lấy (u, v) của camera có t_meas thuộc đoạn; lấy trung bình theo từng cọc.
      3. Đưa tâm LiDAR sang {C} bằng frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"]).
      4. Chiếu lên ảnh bằng camera.project.
    Chỉ giữ các cọc có ở cả hai nguồn.

    Trả dict các mảng (theo pole_id tăng dần): pole_id, Z (độ sâu trong {C}, m), du, dv (px, LiDAR − camera),
    c_L (n, 3) tâm trung bình trong {L}, uv_cam (n, 2).
    """
    t0, t1 = log.segment(segment)
    cen = scan_centers(log.lidar, calib["pole_radius"])
    scan_t = log.lidar["scan_stamp"][cen["scan_id"]]
    m_l = (scan_t >= t0) & (scan_t <= t1)

    lidar_by_pole = {}
    for pid in np.unique(cen["pole_id"][m_l]):
        lidar_by_pole[int(pid)] = np.mean(cen["c_L"][m_l & (cen["pole_id"] == pid)], axis=0)

    cam = log.camera
    m_c = (cam["t_meas"] >= t0) & (cam["t_meas"] <= t1)
    cam_by_pole = {}
    for pid in np.unique(cam["pole_id"][m_c]):
        mc_p = m_c & (cam["pole_id"] == pid)
        cam_by_pole[int(pid)] = np.array([np.mean(cam["u"][mc_p]), np.mean(cam["v"][mc_p])], dtype=float)

    common_ids = sorted(set(lidar_by_pole) & set(cam_by_pole))
    pole_id = np.array(common_ids, dtype=int)
    c_L = np.array([lidar_by_pole[pid] for pid in common_ids], dtype=float)
    uv_cam = np.array([cam_by_pole[pid] for pid in common_ids], dtype=float)

    T_C_L = frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"])
    c_C = frames.transform(T_C_L, c_L)
    uv_lidar, _ = camera.project(calib["K"], c_C)
    return {
        "pole_id": pole_id,
        "Z": c_C[:, 2],
        "du": uv_lidar[:, 0] - uv_cam[:, 0],
        "dv": uv_lidar[:, 1] - uv_cam[:, 1],
        "c_L": c_L,
        "uv_cam": uv_cam,
    }


def classify_offset(Z, du, f: float) -> dict:
    """Phép thử slide 38: fit du = a + b/Z (bình phương tối thiểu).

    Lệch xoay θ cho Δu ≈ f·tanθ không đổi theo khoảng cách (số hạng a); lệch tịnh tiến d cho Δu ≈ f·d/Z (số hạng b).
    Trả {"a_px", "b_px_m", "theta_deg" = degrees(atan(a/f)), "d_m" = b/f,
         "kind": "rotation" nếu |d| < 0,01 m, "translation" nếu |a| < 1 px, ngược lại "both"}.
    Cần ít nhất 2 khoảng cách khác nhau; ít hơn thì ném ValueError.
    """
    Z = np.asarray(Z, float)
    du = np.asarray(du, float)
    if Z.size < 2 or np.ptp(Z) < 1e-6:
        raise ValueError("classify_offset requires at least 2 distinct distances")
    A = np.column_stack([np.ones_like(Z), 1.0 / Z])
    a, b = np.linalg.lstsq(A, du, rcond=None)[0]
    a, b = float(a), float(b)
    theta_deg = float(np.degrees(np.arctan(a / float(f))))
    d_m = float(b / float(f))
    if abs(d_m) < 0.01:
        kind = "rotation"
    elif abs(a) < 1.0:
        kind = "translation"
    else:
        kind = "both"
    return {
        "a_px": a,
        "b_px_m": b,
        "theta_deg": theta_deg,
        "d_m": d_m,
        "kind": kind,
    }


def refine_extrinsics(log, calib: dict, init: dict | None = None,
                      span_deg: float = 0.3, span_m: float = 0.03) -> tuple[dict, dict]:
    """Ước lượng (theta, d) bằng quét lưới, cực tiểu RMS pixel trên đoạn S0.

    init: kết quả classify_offset (dùng theta_deg, d_m làm tâm lưới); None thì tự gọi pole_residuals + classify_offset.
    Lưới thô: theta trong [theta_init − span_deg, theta_init + span_deg], d trong [d_init − span_m, d_init + span_m],
    mỗi chiều 31 điểm. Sau đó quét lưới mịn 31×31 quanh điểm tốt nhất, với bước bằng 1/10 bước của lưới thô.
    Trả (calib_mới, info) với calib_mới là bản sao calib có T_B_L đã sửa theo quy ước đầu tệp,
    info = {"theta_deg", "d_m", "rms_before_px", "rms_after_px"}.
    """
    res0 = pole_residuals(log, calib, "S0")
    if init is None:
        init = classify_offset(res0["Z"], res0["du"], float(calib["K"][0, 0]))

    rms_before_px = float(np.sqrt(np.mean(res0["du"] ** 2 + res0["dv"] ** 2)))
    T_B_L_old = np.asarray(calib["T_B_L"], float)
    R_old = T_B_L_old[:3, :3]
    t_old = T_B_L_old[:3, 3]
    T_B_C = calib["T_B_C"]
    K = calib["K"]
    c_L = res0["c_L"]
    uv_cam = res0["uv_cam"]

    def eval_grid(thetas, ds):
        best = (float("inf"), float(thetas[0]), float(ds[0]))
        for th in thetas:
            R_new = frames.rot_z(np.radians(th)) @ R_old
            for d in ds:
                T_B_L_new = frames.make_T(R_new, t_old + np.array([0.0, d, 0.0]))
                T_C_L = frames.lidar_to_camera_T(T_B_L_new, T_B_C)
                uv_hat, _ = camera.project(K, frames.transform(T_C_L, c_L))
                rms = camera.reprojection_rmse(uv_cam, uv_hat)
                if rms < best[0]:
                    best = (rms, float(th), float(d))
        return best

    th0, d0 = float(init["theta_deg"]), float(init["d_m"])
    _, best_th, best_d = eval_grid(
        np.linspace(th0 - span_deg, th0 + span_deg, 31),
        np.linspace(d0 - span_m, d0 + span_m, 31),
    )
    best_rms, best_th, best_d = eval_grid(
        np.linspace(best_th - span_deg / 10.0, best_th + span_deg / 10.0, 31),
        np.linspace(best_d - span_m / 10.0, best_d + span_m / 10.0, 31),
    )

    calib_new = dict(calib)
    calib_new["T_B_L"] = frames.make_T(
        frames.rot_z(np.radians(best_th)) @ R_old,
        t_old + np.array([0.0, best_d, 0.0]),
    )
    info = {
        "theta_deg": best_th,
        "d_m": best_d,
        "rms_before_px": rms_before_px,
        "rms_after_px": float(best_rms),
    }
    return calib_new, info
