"""视觉识别模块：A4 透视坐标换算、几何图形矩心提取与红环白芯激光光斑检测。"""

import argparse
import math
import os
import cv2
import numpy as np

A4_WIDTH_MM, A4_HEIGHT_MM = 297.0, 210.0
CALIB_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "calibration.json")


def order_quad_points(pts: np.ndarray) -> np.ndarray:
    pts = np.array(pts, dtype=np.float32).reshape(4, 2)
    s, diff = pts.sum(axis=1), np.diff(pts, axis=1)
    return np.array([pts[np.argmin(s)], pts[np.argmin(diff)], pts[np.argmax(s)], pts[np.argmax(diff)]], dtype=np.float32)


def compute_perspective_matrix(quad_pts: np.ndarray):
    rect = order_quad_points(quad_pts)
    landscape = np.linalg.norm(rect[1] - rect[0]) >= np.linalg.norm(rect[3] - rect[0])
    pw, ph = (A4_WIDTH_MM, A4_HEIGHT_MM) if landscape else (A4_HEIGHT_MM, A4_WIDTH_MM)
    dst = np.array([[0.0, 0.0], [pw, 0.0], [pw, ph], [0.0, ph]], dtype=np.float32)
    return cv2.getPerspectiveTransform(rect, dst), rect, (pw, ph)


def pixel_to_mm(u: float, v: float, H: np.ndarray):
    if H is None:
        return None
    mapped = cv2.perspectiveTransform(np.array([[[float(u), float(v)]]], dtype=np.float32), H)[0, 0]
    return float(mapped[0]), float(mapped[1])


def auto_detect_black_a4(frame: np.ndarray):
    blur = cv2.GaussianBlur(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (5, 5), 0)
    _, thresh = cv2.threshold(blur, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    thresh = cv2.morphologyEx(thresh, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_RECT, (7, 7)))
    contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    min_area = 0.06 * frame.shape[0] * frame.shape[1]
    best_quad, best_area = None, 0.0
    for cnt in contours:
        area = cv2.contourArea(cnt)
        if area < min_area:
            continue
        approx = cv2.approxPolyDP(cnt, 0.02 * cv2.arcLength(cnt, True), True)
        if len(approx) == 4 and cv2.isContourConvex(approx) and area > best_area:
            best_area, best_quad = area, approx.reshape(4, 2).astype(np.float32)
    return best_quad


def _thr(img, val, mode=cv2.THRESH_BINARY):
    return cv2.threshold(img, val, 255, mode)[1]


def detect_laser_nuedc(bgr_img: np.ndarray, hsv_img: np.ndarray, roi_mask: np.ndarray = None,
                       expected_px: tuple = None, search_radius_px: float = 260.0):
    """红环包白芯过曝激光光斑中心提取"""
    b, g, r = cv2.split(bgr_img)
    h_ch = cv2.extractChannel(hsv_img, 0)
    s_ch = cv2.extractChannel(hsv_img, 1)
    red_excess = cv2.subtract(r, cv2.max(g, b))
    ring_dark = cv2.bitwise_and(_thr(r, 155), _thr(red_excess, 38))
    hue_red = cv2.bitwise_or(_thr(h_ch, 15, cv2.THRESH_BINARY_INV), _thr(h_ch, 162))
    ring_yellow = cv2.bitwise_and(_thr(s_ch, 55), _thr(r, 195))
    red_ring = cv2.bitwise_and(hue_red, cv2.bitwise_or(ring_dark, ring_yellow))
    # 强红激光晕（red_excess >= 50）：屏蔽教室浅木桌边缘与普通彩纸，保留所有真实红激光晕
    red_ring_strong = cv2.bitwise_and(red_ring, _thr(red_excess, 50))
    if roi_mask is not None:
        red_ring_strong = cv2.bitwise_and(red_ring_strong, roi_mask)

    img_h, img_w = bgr_img.shape[:2]
    k7 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
    # 8 倍下采样膨胀快速求强红晕 80px 邻域（~1ms），确保激光打在 2-3cm 黄/白/浅绿图形正中时外围黑纸红晕也能关联白芯
    ds = 8
    sw, sh = max(1, (img_w + ds - 1) // ds), max(1, (img_h + ds - 1) // ds)
    small_red = _thr(cv2.resize(red_ring_strong, (sw, sh), interpolation=cv2.INTER_AREA), 0)
    k21 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (21, 21))
    near_strong_red = cv2.resize(cv2.dilate(small_red, k21), (img_w, img_h), interpolation=cv2.INTER_NEAREST)

    # 纯白过曝激光芯：B>=220, G>=215, R>=248 且 G-B<=18（屏蔽教室强光高反黄纸 G-B>=30、粉光白纸及红导线反光）
    blazing_core = cv2.bitwise_and(
        cv2.inRange(bgr_img, (220, 215, 248), (255, 255, 255)),
        _thr(cv2.subtract(g, b), 18, cv2.THRESH_BINARY_INV),
    )
    laser_blob = cv2.bitwise_or(
        cv2.morphologyEx(red_ring_strong, cv2.MORPH_CLOSE, k7),
        cv2.bitwise_and(blazing_core, near_strong_red),
    )
    if roi_mask is not None:
        laser_blob = cv2.bitwise_and(laser_blob, roi_mask)

    cnts, _ = cv2.findContours(laser_blob, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    candidates = []
    for c in cnts:
        area = cv2.contourArea(c)
        x, y, w, h = cv2.boundingRect(c)
        if area > 120000.0 or (area < 2.0 and (w * h < 4 or cv2.countNonZero(blazing_core[y:y + h, x:x + w]) < 4)):
            continue
        if max(w, h) > 4.5 * max(min(w, h), 1):
            continue
        if expected_px is not None:
            u, v = expected_px
            if (u + search_radius_px < x or u - search_radius_px > x + w
                    or v + search_radius_px < y or v - search_radius_px > y + h):
                continue

        x0, y0, x1, y1 = max(0, x - 2), max(0, y - 2), min(img_w, x + w + 2), min(img_h, y + h + 2)
        filled = np.zeros((y1 - y0, x1 - x0), dtype=np.uint8)
        cv2.drawContours(filled, [c - np.array([[[x0, y0]]])], -1, 255, -1)

        sr = r[y0:y1, x0:x1]
        excess = red_excess[y0:y1, x0:x1]
        ex_max = float(excess[filled > 0].max()) if cv2.countNonZero(filled) else 0.0
        hot_local = cv2.bitwise_and(blazing_core[y0:y1, x0:x1], filled)
        has_hot_core = cv2.countNonZero(hot_local) >= 4
        core = cv2.bitwise_and(cv2.inRange(bgr_img[y0:y1, x0:x1], (170, 140, 246), (255, 255, 255)), filled)
        has_core = has_hot_core or (cv2.countNonZero(core) >= 5)

        if not has_core and ex_max < 50.0:
            continue
        # 无直接红晕贴连的独立白芯（打在黄/白/绿图形正中）：必须是紧凑激光芯，屏蔽整块强反光白纸
        if has_hot_core and ex_max < 50.0 and (area > 900.0 or max(w, h) > 45):
            continue

        core_pixels = 0
        if area > 2200 or has_core:
            # 只要存在纯白过曝激光芯就直接用它定心，避免黄/白/绿纸边缘泛亮拉偏或碎裂成多块
            use_mask = hot_local if has_hot_core else core
            min_part_px = 4 if has_hot_core else 5
            count, _, stats, centers = cv2.connectedComponentsWithStats(use_mask)
            parts = [i for i in range(1, count) if stats[i, cv2.CC_STAT_AREA] >= min_part_px]
            parts.sort(key=lambda idx: stats[idx, cv2.CC_STAT_AREA], reverse=True)
            if not parts:
                continue
            if len(parts) > 1 and stats[parts[0], cv2.CC_STAT_AREA] < 5.0 * stats[parts[1], cv2.CC_STAT_AREA]:
                continue
            _, _, cw, ch, pixels = stats[parts[0]]
            if (area > 2200 and (pixels > 0.2 * area or pixels > 4000)) or max(cw, ch) > 2.5 * max(min(cw, ch), 1):
                continue
            core_pixels = int(pixels)
            lx, ly = centers[parts[0]] + (x0, y0)
        else:
            # Weak, unsaturated spots have no white core. Use only their brightest region.
            sg, sb = g[y0:y1, x0:x1], b[y0:y1, x0:x1]
            energy = 1.2 * sr + 0.6 * sg + 1.2 * sb + 0.25 * excess
            low, high, _, _ = cv2.minMaxLoc(energy, mask=filled)
            keep = (filled > 0) & (energy >= low + 0.80 * (high - low))
            moments = cv2.moments(np.where(keep, (energy - low + 1.0) ** 2, 0.0))
            if moments["m00"] <= 1e-6:
                continue
            lx = x0 + moments["m10"] / moments["m00"]
            ly = y0 + moments["m01"] / moments["m00"]
        if expected_px is not None and math.hypot(lx - expected_px[0], ly - expected_px[1]) > search_radius_px:
            continue
        candidates.append({
            "px": (lx, ly),
            "has_hot_core": has_hot_core,
            "has_strong_red": ex_max >= 50.0,
            "score": (has_hot_core, has_core, float(sr.max()) + 1.5 * ex_max),
            "core_pixels": core_pixels,
            "bbox": (x, y, x + w, y + h),
        })

    # 优先纯白过曝芯（压过仅达 core170 的黄纸高光/红导线反光），并合并同一光斑被图形边切开的重复候选
    hot_cands = [c for c in candidates if c["has_hot_core"]]
    core_cands = hot_cands if hot_cands else [c for c in candidates if c["score"][1]]
    if len(core_cands) > 1:
        merged_cores = []
        for cand in sorted(core_cands, key=lambda it: (it["core_pixels"], it["score"]), reverse=True):
            cx, cy = cand["px"]
            bx0, by0, bx1, by1 = cand["bbox"]
            same_spot = False
            for kept in merged_cores:
                kx, ky = kept["px"]
                kx0, ky0, kx1, ky1 = kept["bbox"]
                overlap = not (bx1 + 8 < kx0 or kx1 + 8 < bx0 or by1 + 8 < ky0 or ky1 + 8 < by0)
                if overlap and math.hypot(cx - kx, cy - ky) <= 32.0:
                    same_spot = True
                    break
            if not same_spot:
                merged_cores.append(cand)
        if len(merged_cores) > 1 and hot_cands:
            strong_merged = [c for c in merged_cores if c["has_strong_red"]]
            if strong_merged:
                merged_cores = strong_merged
        if len(merged_cores) > 1:
            return None, laser_blob
        return merged_cores[0]["px"], laser_blob
    if len(core_cands) == 1:
        return core_cands[0]["px"], laser_blob

    return (max(candidates, key=lambda it: it["score"])["px"], laser_blob) if candidates else (None, laser_blob)


def classify_contour(cnt: np.ndarray, min_area: float = 100.0):
    area, peri = cv2.contourArea(cnt), cv2.arcLength(cnt, True)
    if area < min_area or peri <= 1e-3:
        return None
    (_, _), (rw, rh), _ = cv2.minAreaRect(cnt)
    if max(rw, rh) <= 1e-3 or (min(rw, rh) / max(rw, rh)) < 0.52:
        return None
    M = cv2.moments(cnt)
    if M["m00"] <= 1e-5:
        return None
    cx, cy = float(M["m10"] / M["m00"]), float(M["m01"] / M["m00"])

    circularity = (4.0 * math.pi * area) / (peri * peri)
    hull_area = cv2.contourArea(cv2.convexHull(cnt))
    solidity = area / hull_area if hull_area > 1e-3 else 1.0

    defect_count, equiv_radius = 0, math.sqrt(area / math.pi)
    hull_idx = cv2.convexHull(cnt, returnPoints=False)
    if hull_idx is not None and len(hull_idx) >= 4 and len(cnt) >= 5:
        try:
            defects = cv2.convexityDefects(cnt, hull_idx)
            if defects is not None:
                defect_count = sum(1 for _, _, _, d in defects.reshape(-1, 4) if (d / 256.0) > 0.10 * equiv_radius)
        except cv2.error:
            pass

    tri_area, _ = cv2.minEnclosingTriangle(cnt.astype(np.float32))
    (_, _), enc_rad = cv2.minEnclosingCircle(cnt)
    circ_area, rect_area = math.pi * enc_rad * enc_rad, rw * rh
    f_tri = area / tri_area if tri_area > 1e-3 else 0.0
    f_rect = area / rect_area if rect_area > 1e-3 else 0.0
    f_circ = area / circ_area if circ_area > 1e-3 else 0.0

    if solidity < 0.85 and (defect_count >= 3 or max(f_tri, f_rect, f_circ) < 0.80):
        shape_en, shape_cn = "Star", "五角星"
    else:
        shape_en, shape_cn, _ = max(
            (("Triangle", "三角形", f_tri), ("Square", "正方形", f_rect), ("Circle", "圆形", f_circ)),
            key=lambda it: it[2],
        )
    eps = 0.025 if shape_en == "Star" else 0.038
    return {
        "shape": shape_en, "shape_cn": shape_cn, "center_px": (cx, cy), "area": area,
        "vertices": len(cv2.approxPolyDP(cnt, eps * peri, True)),
        "circularity": circularity, "solidity": solidity, "defects": defect_count, "contour": cnt,
    }


def detect_shapes_and_laser(frame: np.ndarray, hsv_range: tuple, H: np.ndarray = None,
                            quad: np.ndarray = None, phys_size: tuple = (297.0, 210.0),
                            expected_laser_px: tuple = None, search_radius_px: float = 260.0):
    ox, oy, work_frame, roi_mask = 0, 0, frame, None
    if quad is not None:
        qx, qy, qw, qh = cv2.boundingRect(quad.astype(np.int32))
        ox, oy = max(0, qx - 4), max(0, qy - 4)
        work_frame = frame[oy:min(frame.shape[0], qy + qh + 4), ox:min(frame.shape[1], qx + qw + 4)]
        local_quad = quad - np.array([ox, oy], dtype=np.float32)
        roi_mask = np.zeros(work_frame.shape[:2], dtype=np.uint8)
        qc = local_quad.mean(axis=0)
        cv2.fillConvexPoly(roi_mask, (qc + 0.984 * (local_quad - qc)).astype(np.int32), 255)

    blurred = cv2.GaussianBlur(work_frame, (3, 3), 0)
    hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
    local_exp = (expected_laser_px[0] - ox, expected_laser_px[1] - oy) if expected_laser_px is not None else None
    l_local, red_ring_mask = detect_laser_nuedc(blurred, hsv, roi_mask, local_exp, search_radius_px)
    laser_pt = None
    if l_local is not None:
        l_px = (l_local[0] + ox, l_local[1] + oy)
        laser_pt = {"px": l_px, "mm": pixel_to_mm(l_px[0], l_px[1], H)}

    lo, hi = hsv_range
    h_lo, h_hi = max(int(lo[0]), 16), min(int(hi[0]), 158)
    k3 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
    k5 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    results, shift_arr = [], np.array([[[ox, oy]]], dtype=np.int32)

    if h_lo <= 18 and h_hi >= 150:
        # 抗教室灯光不均：用降采样中值滤波估计黑卡纸局部光照背景 bg，提取相对局部黑底的蓝/绿非红通道增亮（天然免疫 650nm 红激光散射与顶灯明暗梯度）
        fh, fw = blurred.shape[:2]
        sc = max(1, min(fh, fw) // 160)
        sw, sh = max(16, fw // sc), max(16, fh // sc)
        small = cv2.resize(blurred, (sw, sh), interpolation=cv2.INTER_AREA)
        if roi_mask is not None:
            roi_s = cv2.resize(roi_mask, (sw, sh), interpolation=cv2.INTER_NEAREST)
            valid = small[roi_s > 0]
            if valid.size > 0:
                small[roi_s == 0] = np.median(valid, axis=0).astype(np.uint8)
        kb = max(15, int(round(min(sh, sw) * 0.22)) | 1)
        kb = min(kb, (min(sh, sw) // 2) | 1)
        if kb < 3:
            kb = 3
        bg_s = cv2.medianBlur(small, kb)
        bg_s = cv2.GaussianBlur(bg_s, (7, 7), 0)
        bg = cv2.resize(bg_s, (fw, fh), interpolation=cv2.INTER_LINEAR)

        dB = cv2.subtract(blurred[:, :, 0], bg[:, :, 0])
        dG = cv2.subtract(blurred[:, :, 1], bg[:, :, 1])
        dR = cv2.subtract(blurred[:, :, 2], bg[:, :, 2])
        exc_nr = cv2.max(dB, dG)
        exc_all = cv2.max(exc_nr, dR)

        thr_bg = max(30, min(65, int(round(int(lo[2]) * 0.45))))
        mask_loc = cv2.threshold(exc_nr, thr_bg, 255, cv2.THRESH_BINARY)[1]
        mask_hsv = cv2.inRange(
            hsv,
            np.array((h_lo, int(lo[1]), int(lo[2])), np.uint8),
            np.array((h_hi, int(hi[1]), int(hi[2])), np.uint8),
        )
        mask_hsv = cv2.bitwise_and(mask_hsv, cv2.threshold(exc_all, max(24, thr_bg - 6), 255, cv2.THRESH_BINARY)[1])
        mask = cv2.bitwise_or(mask_loc, mask_hsv)
        if roi_mask is not None:
            mask = cv2.bitwise_and(mask, roi_mask)
        # 扣除激光全光斑；低饱和白芯附近额外膨胀扣除，避免激光过曝白芯冒充白纸片
        k11 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (11, 11))
        low_sat = cv2.threshold(cv2.extractChannel(hsv, 1), 50, 255, cv2.THRESH_BINARY_INV)[1]
        laser_excl = cv2.bitwise_or(red_ring_mask, cv2.bitwise_and(cv2.dilate(red_ring_mask, k11), low_sat))
        mask = cv2.bitwise_and(mask, cv2.bitwise_not(laser_excl))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k3)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k5)

        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        k13 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (13, 13))
        s_ch = cv2.extractChannel(hsv, 1)
        for cnt in cnts:
            area = cv2.contourArea(cnt)
            if not (110.0 <= area <= 25000.0):
                continue
            info = classify_contour(cnt, min_area=110.0)
            if info is None:
                continue
            # 验证纸片与紧邻外环黑纸之间存在清晰阶跃对比度，过滤教室顶灯渐变漫反光
            bx, by, bw, bh = cv2.boundingRect(cnt)
            x0, y0 = max(0, bx - 8), max(0, by - 8)
            x1, y1 = min(fw, bx + bw + 8), min(fh, by + bh + 8)
            loc_in = np.zeros((y1 - y0, x1 - x0), dtype=np.uint8)
            cv2.drawContours(loc_in, [cnt - np.array([[[x0, y0]]])], -1, 255, -1)
            loc_ring = cv2.subtract(cv2.dilate(loc_in, k13), cv2.dilate(loc_in, k3))
            e_patch = exc_all[y0:y1, x0:x1]
            in_vals, out_vals = e_patch[loc_in > 0], e_patch[loc_ring > 0]
            if in_vals.size == 0 or out_vals.size == 0 or (float(in_vals.mean()) - float(out_vals.mean())) < 28.0:
                continue
            mean_s = float(s_ch[y0:y1, x0:x1][loc_in > 0].mean())
            if mean_s < 50.0 and info["shape"] != "Star":
                tri_a, _ = cv2.minEnclosingTriangle(cnt.astype(np.float32))
                (_, _), enc_r = cv2.minEnclosingCircle(cnt)
                (_, _), (rw, rh), _ = cv2.minAreaRect(cnt)
                best_fit = max(
                    area / tri_a if tri_a > 1e-3 else 0.0,
                    area / (rw * rh) if rw * rh > 1e-3 else 0.0,
                    area / (math.pi * enc_r * enc_r) if enc_r > 1e-3 else 0.0,
                )
                if best_fit < 0.72:
                    continue
            cx, cy = info["center_px"][0] + ox, info["center_px"][1] + oy
            info.update(center_px=(cx, cy), contour=info["contour"] + shift_arr, center_mm=pixel_to_mm(cx, cy, H))
            results.append(info)
        return results, laser_pt, mask

    mask_color = cv2.inRange(
        hsv,
        np.array((h_lo, int(lo[1]), int(lo[2])), np.uint8),
        np.array((h_hi, int(hi[1]), int(hi[2])), np.uint8),
    )
    if roi_mask is not None:
        mask_color = cv2.bitwise_and(mask_color, roi_mask)
    mask_color = cv2.bitwise_and(mask_color, cv2.bitwise_not(red_ring_mask))
    mask_color = cv2.morphologyEx(mask_color, cv2.MORPH_OPEN, k3)
    mask_color = cv2.morphologyEx(mask_color, cv2.MORPH_CLOSE, k5)

    cnts_c, _ = cv2.findContours(mask_color, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for cnt in cnts_c:
        info = classify_contour(cnt, min_area=110.0)
        if info is not None:
            cx, cy = info["center_px"][0] + ox, info["center_px"][1] + oy
            info.update(center_px=(cx, cy), contour=info["contour"] + shift_arr, center_mm=pixel_to_mm(cx, cy, H))
            results.append(info)
    return results, laser_pt, mask_color


def draw_annotations(frame: np.ndarray, results: list, laser_pt, quad: np.ndarray = None, locked_target_px=None):
    vis = frame.copy()
    if quad is not None:
        q_int = quad.astype(np.int32)
        cv2.polylines(vis, [q_int], True, (255, 200, 0), 2)
        for idx, (qx, qy) in enumerate(q_int):
            cv2.circle(vis, (int(qx), int(qy)), 6, (255, 100, 0), -1)
            cv2.putText(vis, f"C{idx}", (int(qx) + 8, int(qy) - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 200, 0), 2)

    cmap = {"Circle": (0, 255, 0), "Triangle": (255, 180, 0), "Square": (0, 200, 255), "Star": (255, 0, 255)}
    for item in results:
        cx, cy = item["center_px"]
        c_int, col = (int(round(cx)), int(round(cy))), cmap.get(item["shape"], (0, 255, 0))
        cv2.drawContours(vis, [item["contour"]], -1, col, 2)
        cv2.drawMarker(vis, c_int, (0, 0, 255), cv2.MARKER_CROSS, 16, 2)
        mm = item["center_mm"]
        label = f"{item['shape']} ({mm[0]:.1f},{mm[1]:.1f}mm)" if mm is not None else f"{item['shape']} ({int(cx)},{int(cy)}px)"
        cv2.putText(vis, label, (c_int[0] - 60, max(25, c_int[1] - 38)), cv2.FONT_HERSHEY_SIMPLEX, 0.58, col, 2)

    if locked_target_px is not None:
        cv2.circle(vis, (int(round(locked_target_px[0])), int(round(locked_target_px[1]))), 14, (0, 255, 255), 2)
    if laser_pt is not None:
        l_int = (int(round(laser_pt["px"][0])), int(round(laser_pt["px"][1])))
        cv2.circle(vis, l_int, 9, (0, 0, 255), 2)
        cv2.drawMarker(vis, l_int, (255, 255, 255), cv2.MARKER_TILTED_CROSS, 10, 1)
        cv2.putText(vis, "LASER", (l_int[0] + 12, l_int[1] + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (0, 0, 255), 2)
    return vis


def generate_synthetic_scene() -> np.ndarray:
    img = np.full((1080, 1920, 3), (235, 238, 240), dtype=np.uint8)
    cv2.fillConvexPoly(img, np.array([[360, 130], [1560, 120], [1590, 965], [330, 955]], np.int32), (28, 28, 30))
    ybgr = (25, 225, 248)
    cv2.circle(img, (620, 340), 32, ybgr, -1, cv2.LINE_AA)
    ang, h = math.radians(23), 30.0
    rot = np.array([[math.cos(ang), -math.sin(ang)], [math.sin(ang), math.cos(ang)]])
    sq = np.array([[-h, -h], [h, -h], [h, h], [-h, h]]) @ rot.T + np.array([1240.0, 330.0])
    cv2.fillConvexPoly(img, sq.astype(np.int32), ybgr, cv2.LINE_AA)
    tri = [[650.0 + 38 * math.cos(math.radians(-18 + k * 120)), 720.0 + 38 * math.sin(math.radians(-18 + k * 120))] for k in range(3)]
    cv2.fillConvexPoly(img, np.array(tri, np.int32), ybgr, cv2.LINE_AA)
    star = [[1220.0 + (38.0 if k % 2 == 0 else 15.0) * math.cos(math.radians(-78 + k * 36)),
             710.0 + (38.0 if k % 2 == 0 else 15.0) * math.sin(math.radians(-78 + k * 36))] for k in range(10)]
    cv2.fillPoly(img, [np.array(star, np.int32)], ybgr, cv2.LINE_AA)
    cv2.circle(img, (950, 540), 7, (60, 60, 255), -1, cv2.LINE_AA)
    cv2.circle(img, (950, 540), 3, (235, 245, 255), -1, cv2.LINE_AA)
    return img


def run_demo(headless: bool = False):
    scene = generate_synthetic_scene()
    H, quad, phys = compute_perspective_matrix(auto_detect_black_a4(scene))
    results, laser_pt, _ = detect_shapes_and_laser(scene, ((20, 70, 80), (46, 255, 255)), H, quad, phys)
    print(f"识别图形数: {len(results)}")
    for r in results:
        print(f"  - {r['shape_cn']} ({r['shape']}) px={r['center_px']} mm={r['center_mm']}")
    if laser_pt:
        print(f"  - LASER px={laser_pt['px']} mm={laser_pt['mm']}")
    if not headless:
        cv2.imshow("Demo", cv2.resize(draw_annotations(scene, results, laser_pt, quad), (1280, 720)))
        cv2.waitKey(0)
        cv2.destroyAllWindows()


def open_camera(index: int):
    cap = cv2.VideoCapture(index, cv2.CAP_DSHOW)
    if not cap.isOpened():
        cap = cv2.VideoCapture(index)
    if not cap.isOpened():
        return None
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return cap


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--demo", action="store_true")
    parser.add_argument("--headless", action="store_true")
    run_demo(headless=parser.parse_args().headless)
