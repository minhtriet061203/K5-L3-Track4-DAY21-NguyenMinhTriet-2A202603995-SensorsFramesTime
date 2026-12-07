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
    L = log.lidar
    cen = scan_centers(L, calib["pole_radius"])
    stamps = L["scan_stamp"][cen["scan_id"]]
    m_l = (stamps >= t0) & (stamps <= t1)
    cam = log.camera
    m_c = (cam["t_meas"] >= t0) & (cam["t_meas"] <= t1)

    ids = np.intersect1d(np.unique(cen["pole_id"][m_l]), np.unique(cam["pole_id"][m_c]))
    c_L = np.array([cen["c_L"][m_l & (cen["pole_id"] == k)].mean(axis=0) for k in ids]).reshape(-1, 3)
    uv_cam = np.array([[cam["u"][m_c & (cam["pole_id"] == k)].mean(),
                        cam["v"][m_c & (cam["pole_id"] == k)].mean()] for k in ids]).reshape(-1, 2)

    T_C_L = frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"])
    P_C = frames.transform(T_C_L, c_L)
    uv, _ = camera.project(calib["K"], P_C)
    return {"pole_id": ids.astype(int), "Z": P_C[:, 2],
            "du": uv[:, 0] - uv_cam[:, 0], "dv": uv[:, 1] - uv_cam[:, 1],
            "c_L": c_L, "uv_cam": uv_cam}


def classify_offset(Z, du, f: float) -> dict:
    """Phép thử slide 38: fit du = a + b/Z (bình phương tối thiểu).

    Lệch xoay θ cho Δu ≈ f·tanθ không đổi theo khoảng cách (số hạng a); lệch tịnh tiến d cho Δu ≈ f·d/Z (số hạng b).
    Trả {"a_px", "b_px_m", "theta_deg" = degrees(atan(a/f)), "d_m" = b/f,
         "kind": "rotation" nếu |d| < 0,01 m, "translation" nếu |a| < 1 px, ngược lại "both"}.
    Cần ít nhất 2 khoảng cách khác nhau; ít hơn thì ném ValueError.
    """
    Z = np.asarray(Z, float)
    du = np.asarray(du, float)
    if np.unique(np.round(Z, 9)).size < 2:
        raise ValueError("cần ít nhất 2 khoảng cách khác nhau")
    A = np.column_stack([np.ones_like(Z), 1.0 / Z])
    (a, b), *_ = np.linalg.lstsq(A, du, rcond=None)
    theta_deg = float(np.degrees(np.arctan(a / f)))
    d_m = float(b / f)
    if abs(d_m) < 0.01:
        kind = "rotation"
    elif abs(a) < 1.0:
        kind = "translation"
    else:
        kind = "both"
    return {"a_px": float(a), "b_px_m": float(b), "theta_deg": theta_deg, "d_m": d_m, "kind": kind}


def refine_extrinsics(log, calib: dict, init: dict | None = None,
                      span_deg: float = 0.3, span_m: float = 0.03) -> tuple[dict, dict]:
    """Ước lượng (theta, d) bằng quét lưới, cực tiểu RMS pixel trên đoạn S0.

    init: kết quả classify_offset (dùng theta_deg, d_m làm tâm lưới); None thì tự gọi pole_residuals + classify_offset.
    Lưới thô: theta trong [theta_init − span_deg, theta_init + span_deg], d trong [d_init − span_m, d_init + span_m],
    mỗi chiều 31 điểm. Sau đó quét lưới mịn 31×31 quanh điểm tốt nhất, với bước bằng 1/10 bước của lưới thô.
    Trả (calib_mới, info) với calib_mới là bản sao calib có T_B_L đã sửa theo quy ước đầu tệp,
    info = {"theta_deg", "d_m", "rms_before_px", "rms_after_px"}.
    """
    r = pole_residuals(log, calib, "S0")
    if init is None:
        init = classify_offset(r["Z"], r["du"], calib["K"][0, 0])
    K, T_B_C = calib["K"], calib["T_B_C"]
    T0 = np.asarray(calib["T_B_L"], float)
    R0, t0 = T0[:3, :3], T0[:3, 3]
    c_L, uv_cam = r["c_L"], r["uv_cam"]

    def T_new(theta_deg, d):
        return frames.make_T(frames.rot_z(np.radians(theta_deg)) @ R0, t0 + np.array([0.0, d, 0.0]))

    def rms(T_B_L):
        uv, _ = camera.project(K, frames.transform(frames.lidar_to_camera_T(T_B_L, T_B_C), c_L))
        return camera.reprojection_rmse(uv, uv_cam)

    def search(th_c, d_c, sth, sd):
        best = (np.inf, th_c, d_c)
        for th in th_c + sth * np.arange(-15, 16):
            for d in d_c + sd * np.arange(-15, 16):
                e = rms(T_new(th, d))
                if e < best[0]:
                    best = (e, th, d)
        return best

    step_th, step_d = span_deg / 15.0, span_m / 15.0
    _, th1, d1 = search(float(init["theta_deg"]), float(init["d_m"]), step_th, step_d)
    e2, th2, d2 = search(th1, d1, step_th / 10.0, step_d / 10.0)

    new = dict(calib)
    new["T_B_L"] = T_new(th2, d2)
    info = {"theta_deg": float(th2), "d_m": float(d2),
            "rms_before_px": float(rms(T0)), "rms_after_px": float(e2)}
    return new, info