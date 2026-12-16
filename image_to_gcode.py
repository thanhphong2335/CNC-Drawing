"""
=============================================================================
IMAGE TO G-CODE CONVERTER - CNC Drawing Robot (STM32 + Stepper + Servo)
=============================================================================
Hỗ trợ 5 chế độ xử lý ảnh (vẽ 1 nét, không bị lặp 2 lượt):
  - logo     : Logo / Hình khối đơn sắc (vẽ viền ngoài & lỗ trong 1 lượt)
  - lineart  : Tranh nét / Cartoon nhiều màu (khử nhiễu + làm mảnh 1px)
  - xdog     : Chân dung phác thảo (XDoG giữ rõ mắt, mũi, môi, nét mềm)
  - hatching : Gạch bóng chân dung (Cross-hatching 45° / -45° / 0° theo sắc độ)
  - photo    : Ảnh nhiều màu (LAB CLAHE + Bilateral + Canny + Skeleton)

Phần cứng:
  - STM32 + 2x Stepper (DVD) + 2x A4988 + CNC Shield + 1x Servo SG90
  - Vùng vẽ mặc định: 38.0 x 38.0 mm

Cách dùng CLI:
  python image_to_gcode.py -i images/image1.png --mode logo
  python image_to_gcode.py -i images/image2.jpg --mode lineart
  python image_to_gcode.py -i portrait.jpg --mode xdog --detail 55 --min-length 16
  python image_to_gcode.py -i portrait.jpg --mode hatching --detail 55 --darkness 1.1
=============================================================================
"""

import sys
import os
import time
import argparse
from math import sqrt

if sys.platform.startswith("win"):
    try:
        if sys.stdout is not None:
            sys.stdout.reconfigure(encoding="utf-8")
        if sys.stderr is not None:
            sys.stderr.reconfigure(encoding="utf-8")
    except Exception:
        pass

import cv2
import numpy as np


# =============================================================================
# CẤU HÌNH MẶC ĐỊNH
# =============================================================================
class Config:
    # --- Kích thước vùng vẽ máy (mm) ---
    BED_WIDTH_MM = 38.0
    BED_HEIGHT_MM = 38.0
    DRAW_MAX_MM = 34.0

    # --- Xử lý ảnh ---
    MODE = "lineart"            # "logo" | "lineart" | "xdog" | "hatching" | "photo"
    IMAGE_RESIZE = 500          # Resize ảnh cho logo/lineart
    PHOTO_RESIZE = 420          # Resize ảnh cho photo/xdog
    HATCH_RESIZE = 360          # Resize ảnh cho hatching
    DETAIL_LEVEL = 55           # Độ chi tiết / mật độ (10..100) cho xdog/hatching
    DARKNESS = 1.1              # Độ đậm vùng tối (0.5..3.0) cho hatching
    BLUR_KERNEL = 3
    CANNY_LOW = 50
    CANNY_HIGH = 150
    THRESHOLD_VALUE = 127
    USE_ADAPTIVE_THRESHOLD = False

    # --- Contour & đơn giản hóa ---
    MIN_CONTOUR_LENGTH = 14     # Bỏ nét quá ngắn (pixel)
    APPROX_EPSILON = 1.2        # Độ đơn giản hóa nét (pixel)
    MERGE_DISTANCE = 1.5        # Chỉ nối khe hở 1px, tránh bắc cầu sang nét bên cạnh

    # --- G-code ---
    FEED_RATE = 200
    TRAVEL_RATE = 500
    Z_UP = 5.0
    Z_DOWN = 0.0
    DECIMAL_PLACES = 2

    # --- Tối ưu đường đi ---
    OPTIMIZE_PATH = True
    DRAW_BORDER = True          # Vẽ khung bao vùng vẽ của máy trước khi vẽ tranh


# =============================================================================
# TIỆN ÍCH ĐỌC / GHI FILE UNICODE (HỖ TRỢ ĐƯỜNG DẪN TIẾNG VIỆT)
# =============================================================================
def imread_unicode(image_path):
    """Đọc ảnh hỗ trợ đường dẫn Unicode và nền trong suốt PNG (RGBA -> nền trắng)."""
    data = np.fromfile(image_path, dtype=np.uint8)
    img = cv2.imdecode(data, cv2.IMREAD_UNCHANGED)
    if img is None:
        raise FileNotFoundError(f"Không thể đọc ảnh: {image_path}")
    if img.ndim == 2:
        img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    elif img.shape[2] == 4:
        alpha = img[:, :, 3:4].astype(np.float32) / 255.0
        bgr = img[:, :, :3].astype(np.float32)
        white = np.full_like(bgr, 255.0)
        img = np.clip(bgr * alpha + white * (1.0 - alpha), 0, 255).astype(np.uint8)
    return img


def imwrite_unicode(image_path, img):
    """Lưu ảnh hỗ trợ đường dẫn Unicode trên Windows."""
    ext = os.path.splitext(image_path)[1] or ".png"
    ok, buf = cv2.imencode(ext, img)
    if not ok:
        raise IOError(f"Không thể mã hóa ảnh để lưu: {image_path}")
    buf.tofile(image_path)


def transform_image(img, rotate_deg=0, flip_h=False):
    """Xoay (0/90/180/270 độ theo chiều kim đồng hồ) và lật ngang ảnh."""
    rot = rotate_deg % 360
    if rot == 90:
        img = cv2.rotate(img, cv2.ROTATE_90_CLOCKWISE)
    elif rot == 180:
        img = cv2.rotate(img, cv2.ROTATE_180)
    elif rot == 270:
        img = cv2.rotate(img, cv2.ROTATE_90_COUNTERCLOCKWISE)
    if flip_h:
        img = cv2.flip(img, 1)
    return img


# =============================================================================
# LÀM MẢNH NÉT 1 PIXEL (VECTORIZED ZHANG-SUEN THINNING)
# =============================================================================
def skeletonize_binary(binary_255, max_iter=60):
    """
    Làm mảnh ảnh nhị phân (0/255) về khung xương rộng đúng 1 pixel
    bằng thuật toán Zhang-Suen dùng NumPy vector hóa.
    """
    img = (binary_255 > 0).astype(np.uint8)
    padded = np.pad(img, 1, mode="constant", constant_values=0)

    for _ in range(max_iter):
        changed = False
        for step in (0, 1):
            p1 = padded[1:-1, 1:-1]
            p2 = padded[0:-2, 1:-1]
            p3 = padded[0:-2, 2:]
            p4 = padded[1:-1, 2:]
            p5 = padded[2:, 2:]
            p6 = padded[2:, 1:-1]
            p7 = padded[2:, 0:-2]
            p8 = padded[1:-1, 0:-2]
            p9 = padded[0:-2, 0:-2]

            B = p2 + p3 + p4 + p5 + p6 + p7 + p8 + p9
            A = (
                ((p2 == 0) & (p3 == 1)).astype(np.uint8)
                + ((p3 == 0) & (p4 == 1)).astype(np.uint8)
                + ((p4 == 0) & (p5 == 1)).astype(np.uint8)
                + ((p5 == 0) & (p6 == 1)).astype(np.uint8)
                + ((p6 == 0) & (p7 == 1)).astype(np.uint8)
                + ((p7 == 0) & (p8 == 1)).astype(np.uint8)
                + ((p8 == 0) & (p9 == 1)).astype(np.uint8)
                + ((p9 == 0) & (p2 == 1)).astype(np.uint8)
            )

            if step == 0:
                cond_prod = ((p2 * p4 * p6) == 0) & ((p4 * p6 * p8) == 0)
            else:
                cond_prod = ((p2 * p4 * p8) == 0) & ((p2 * p6 * p8) == 0)

            to_del = (p1 == 1) & (B >= 2) & (B <= 6) & (A == 1) & cond_prod
            if np.any(to_del):
                p1[to_del] = 0
                changed = True

        if not changed:
            break

    return padded[1:-1, 1:-1]


# =============================================================================
# TRÍCH XUẤT ĐƯỜNG NÉT ĐƠN (SINGLE-PASS SKELETON TRACER)
# =============================================================================
def _polyline_length(pts):
    """Tính tổng chiều dài pixel của 1 đường polyline."""
    total = 0.0
    for i in range(len(pts) - 1):
        dx = pts[i + 1][0] - pts[i][0]
        dy = pts[i + 1][1] - pts[i][1]
        total += sqrt(dx * dx + dy * dy)
    return total


def _merge_nearby_chains(chains, merge_distance):
    """Nối các chuỗi nét mở có 2 đầu nằm gần nhau <= merge_distance."""
    if merge_distance <= 0 or len(chains) <= 1:
        return chains

    def is_closed(c):
        return len(c) >= 3 and c[0] == c[-1]

    def dist_sq(a, b):
        dx = a[0] - b[0]
        dy = a[1] - b[1]
        return dx * dx + dy * dy

    max_d2 = merge_distance * merge_distance
    open_chains = [list(c) for c in chains if not is_closed(c)]
    closed_chains = [list(c) for c in chains if is_closed(c)]

    merged = True
    while merged and len(open_chains) > 1:
        merged = False
        i = 0
        while i < len(open_chains):
            c1 = open_chains[i]
            best_j = -1
            best_d2 = max_d2 + 1e-9
            best_mode = 0  # 0: c1_end->c2_start, 1: c1_end->c2_end, 2: c1_start->c2_start, 3: c1_start->c2_end

            for j in range(i + 1, len(open_chains)):
                c2 = open_chains[j]
                candidates = [
                    (dist_sq(c1[-1], c2[0]), 0),
                    (dist_sq(c1[-1], c2[-1]), 1),
                    (dist_sq(c1[0], c2[0]), 2),
                    (dist_sq(c1[0], c2[-1]), 3),
                ]
                for d2, mode in candidates:
                    if d2 <= max_d2 and d2 < best_d2:
                        best_d2 = d2
                        best_j = j
                        best_mode = mode

            if best_j != -1:
                c2 = open_chains.pop(best_j)
                if best_mode == 0:
                    new_c = c1 + (c2[1:] if c1[-1] == c2[0] else c2)
                elif best_mode == 1:
                    c2_rev = list(reversed(c2))
                    new_c = c1 + (c2_rev[1:] if c1[-1] == c2_rev[0] else c2_rev)
                elif best_mode == 2:
                    c2_rev = list(reversed(c2))
                    new_c = c2_rev + (c1[1:] if c2_rev[-1] == c1[0] else c1)
                else:
                    new_c = c2 + (c1[1:] if c2[-1] == c1[0] else c1)
                open_chains[i] = new_c
                merged = True
                break
            i += 1

    return closed_chains + open_chains


def trace_skeleton_paths(skel_01, min_length=12, approx_epsilon=1.2, merge_distance=3.0):
    """
    Duyệt ảnh khung xương 1-pixel thành danh sách nét vẽ đơn.
    Mỗi cạnh giữa 2 pixel chỉ được đi qua ĐÚNG 1 LẦN (không quay ngược vẽ đúp).
    """
    ys, xs = np.nonzero(skel_01)
    if len(xs) == 0:
        return []

    fg = set(zip(xs.tolist(), ys.tolist()))
    adj = {}

    for x, y in fg:
        nbs = []
        # Ưu tiên kết nối 4 hướng (N, S, E, W)
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nb = (x + dx, y + dy)
            if nb in fg:
                nbs.append(nb)
        # Chỉ thêm kết nối chéo nếu không tạo tam giác dư thừa với cặp 4-hướng
        for dx, dy in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
            nb = (x + dx, y + dy)
            if nb in fg and (x + dx, y) not in fg and (x, y + dy) not in fg:
                nbs.append(nb)
        adj[(x, y)] = nbs

    visited_edges = set()

    def make_edge(a, b):
        return (a, b) if a < b else (b, a)

    def trace_from(start, first_nb):
        chain = [start, first_nb]
        visited_edges.add(make_edge(start, first_nb))
        prev = start
        curr = first_nb

        while True:
            unvisited = [nb for nb in adj[curr] if make_edge(curr, nb) not in visited_edges]
            if not unvisited:
                break

            if len(unvisited) == 1:
                nxt = unvisited[0]
            else:
                # Tại ngã rẽ: ưu tiên đi thẳng theo hướng đang di chuyển
                vx = curr[0] - prev[0]
                vy = curr[1] - prev[1]
                vlen = sqrt(vx * vx + vy * vy) or 1.0
                best_dot = -2.0
                nxt = unvisited[0]
                for cand in unvisited:
                    cx = cand[0] - curr[0]
                    cy = cand[1] - curr[1]
                    clen = sqrt(cx * cx + cy * cy) or 1.0
                    dot = (vx * cx + vy * cy) / (vlen * clen)
                    if dot > best_dot:
                        best_dot = dot
                        nxt = cand

            visited_edges.add(make_edge(curr, nxt))
            chain.append(nxt)
            prev = curr
            curr = nxt
            if curr == start:
                break

        return chain

    raw_chains = []

    # 1. Bắt đầu từ các điểm đầu mút (deg == 1) và ngã rẽ (deg >= 3) trước
    for node in sorted(fg):
        deg = len(adj[node])
        if deg == 1 or deg >= 3:
            for nb in adj[node]:
                if make_edge(node, nb) not in visited_edges:
                    raw_chains.append(trace_from(node, nb))

    # 2. Phần còn lại là các vòng khép kín thuần (deg == 2)
    for node in sorted(fg):
        for nb in adj[node]:
            if make_edge(node, nb) not in visited_edges:
                raw_chains.append(trace_from(node, nb))

    # 3. Nối các nét đứt quãng gần nhau
    merged_chains = _merge_nearby_chains(raw_chains, merge_distance)

    # 4. Lọc nét ngắn và đơn giản hóa bằng approxPolyDP
    result = []
    for chain in merged_chains:
        if len(chain) < 2:
            continue
        if _polyline_length(chain) < min_length:
            continue

        is_closed = len(chain) >= 4 and chain[0] == chain[-1]
        pts_in = chain[:-1] if is_closed else chain
        arr = np.array(pts_in, dtype=np.int32).reshape((-1, 1, 2))
        approx = cv2.approxPolyDP(arr, float(approx_epsilon), closed=is_closed)
        pts = [(int(p[0][0]), int(p[0][1])) for p in approx]

        if is_closed and len(pts) >= 3:
            pts.append(pts[0])

        if len(pts) >= 2:
            result.append(pts)

    return result


# =============================================================================
# BƯỚC 1 & 2: TIỀN XỬ LÝ + TRÍCH XUẤT NÉT THEO 3 CHẾ ĐỘ
# =============================================================================
def _resize_max_dim(img, max_dim):
    h, w = img.shape[:2]
    scale = max_dim / max(h, w)
    if scale < 1.0:
        img = cv2.resize(img, (max(1, int(w * scale)), max(1, int(h * scale))),
                         interpolation=cv2.INTER_AREA)
    return img


def _remove_small_components(binary_255, min_area=12):
    """Loại bỏ các đốm nhiễu nhỏ rời rạc trên ảnh nhị phân."""
    num_labels, labels, stats, _ = cv2.connectedComponentsWithStats(binary_255, connectivity=8)
    cleaned = np.zeros_like(binary_255)
    for lbl in range(1, num_labels):
        if stats[lbl, cv2.CC_STAT_AREA] >= min_area:
            cleaned[labels == lbl] = 255
    return cleaned


def _generate_hatch_layer(mask_255, angle_deg, spacing_px, min_length_px, img_w, img_h):
    """Sinh các đoạn nét gạch song song ở góc angle_deg trên vùng pixel trắng của mask_255."""
    if not np.any(mask_255):
        return []

    cx, cy = img_w / 2.0, img_h / 2.0
    mat = cv2.getRotationMatrix2D((cx, cy), angle_deg, 1.0)
    cos_a = abs(mat[0, 0])
    sin_a = abs(mat[0, 1])
    new_w = int(np.ceil(img_h * sin_a + img_w * cos_a))
    new_h = int(np.ceil(img_h * cos_a + img_w * sin_a))
    mat[0, 2] += new_w / 2.0 - cx
    mat[1, 2] += new_h / 2.0 - cy

    rot_mask = cv2.warpAffine(
        mask_255, mat, (new_w, new_h), flags=cv2.INTER_NEAREST, borderValue=0
    )
    mat_inv = cv2.invertAffineTransform(mat)

    segments = []
    step = max(2, int(spacing_px))
    min_len = max(2, int(min_length_px))

    for ry in range(0, new_h, step):
        row = rot_mask[ry] > 0
        if not np.any(row):
            continue

        # Tìm các đoạn True liên tiếp và gộp khe hở <= 2 px trên cùng hàng
        padded_row = np.concatenate(([False], row, [False]))
        diffs = np.diff(padded_row.astype(np.int8))
        starts = np.nonzero(diffs == 1)[0]
        ends = np.nonzero(diffs == -1)[0] - 1

        merged_runs = []
        for s, e in zip(starts.tolist(), ends.tolist()):
            if merged_runs and s - merged_runs[-1][1] <= 3:
                merged_runs[-1] = (merged_runs[-1][0], e)
            else:
                merged_runs.append((s, e))

        for s, e in merged_runs:
            if (e - s) < min_len:
                continue
            ox1 = int(round(min(max(mat_inv[0, 0] * s + mat_inv[0, 1] * ry + mat_inv[0, 2], 0.0), img_w - 1)))
            oy1 = int(round(min(max(mat_inv[1, 0] * s + mat_inv[1, 1] * ry + mat_inv[1, 2], 0.0), img_h - 1)))
            ox2 = int(round(min(max(mat_inv[0, 0] * e + mat_inv[0, 1] * ry + mat_inv[0, 2], 0.0), img_w - 1)))
            oy2 = int(round(min(max(mat_inv[1, 0] * e + mat_inv[1, 1] * ry + mat_inv[1, 2], 0.0), img_h - 1)))
            if (ox1, oy1) != (ox2, oy2):
                segments.append([(ox1, oy1), (ox2, oy2)])

    return segments


def extract_contours_by_mode(img_bgr, mode="lineart", threshold=127,
                             canny_low=50, canny_high=150,
                             min_length=12, approx_epsilon=1.2,
                             merge_distance=3.0, detail=55, darkness=1.1,
                             max_dim=None, save_debug=False, debug_prefix="image"):
    """
    Trích xuất danh sách nét vẽ (pixel) từ ảnh màu BGR theo chế độ:
      - 'logo'     : Vẽ viền trực tiếp từ binary mask (1 lượt chuẩn tuyệt đối)
      - 'lineart'  : Bilateral + Canny + Zhang-Suen Thinning + Trace 1 lần
      - 'xdog'     : Phác thảo chân dung XDoG giữ nét mềm mắt/mũi/môi + Thinning 1 nét
      - 'hatching' : Gạch bóng chân dung theo độ tối (45° / -45° / 0°)
      - 'photo'    : LAB CLAHE + 2x Bilateral + Color/Luma Canny + Thinning + Trace 1 lần
    Trả về: (contours_px, edges_preview, resized_bgr)
    """
    mode = (mode or "lineart").lower()
    if max_dim is None:
        if mode == "hatching":
            max_dim = Config.HATCH_RESIZE
        elif mode in ("photo", "xdog"):
            max_dim = Config.PHOTO_RESIZE
        else:
            max_dim = Config.IMAGE_RESIZE

    resized = _resize_max_dim(img_bgr, max_dim)

    if mode == "logo":
        gray = cv2.cvtColor(resized, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(gray, (3, 3), 0)
        if threshold <= 0:
            _, binary = cv2.threshold(blurred, 0, 255, cv2.THRESH_BINARY_INV | cv2.THRESH_OTSU)
        else:
            _, binary = cv2.threshold(blurred, int(threshold), 255, cv2.THRESH_BINARY_INV)

        # Tự phát hiện nếu ảnh có nền tối - hình sáng (biên ngoài phần lớn là trắng sau INV)
        border = np.concatenate([binary[0, :], binary[-1, :], binary[:, 0], binary[:, -1]])
        if np.mean(border) > 180:
            binary = cv2.bitwise_not(binary)

        kernel = np.ones((3, 3), np.uint8)
        binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, kernel, iterations=1)
        binary = _remove_small_components(binary, min_area=max(16, int(min_length * 2)))

        contours_raw, _ = cv2.findContours(binary, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
        contours = []
        for cnt in contours_raw:
            length = cv2.arcLength(cnt, closed=True)
            if length < min_length:
                continue
            approx = cv2.approxPolyDP(cnt, float(approx_epsilon), closed=True)
            pts = [(int(p[0][0]), int(p[0][1])) for p in approx]
            if len(pts) >= 3:
                pts.append(pts[0])  # Khép vòng 1 lượt duy nhất
                contours.append(pts)

        edges_preview = cv2.Canny(binary, 50, 150)

    elif mode == "xdog":
        # Phác thảo chân dung kết hợp Color-Dodge Pencil Sketch + biên màu môi/da (kênh A)
        lab = cv2.cvtColor(resized, cv2.COLOR_BGR2LAB)
        l_ch, a_ch, _ = cv2.split(lab)
        clahe = cv2.createCLAHE(clipLimit=1.8, tileGridSize=(8, 8))
        l_eq = clahe.apply(l_ch)
        l_sm = cv2.bilateralFilter(l_eq, 9, 55, 55)

        inv = 255 - l_sm
        blur_inv = cv2.GaussianBlur(inv, (21, 21), 0)
        dodge = cv2.divide(l_sm, 255 - blur_inv, scale=256.0)

        det = max(10, min(100, int(detail)))
        # detail=10 -> 212 (chỉ giữ nét rất đậm), detail=55 -> 233 (cân bằng), detail=100 -> 246 (chi tiết)
        dodge_thresh = int(round(212 + ((det - 10) / 90.0) * 34.0))
        ink_mask = (dodge < dodge_thresh).astype(np.uint8) * 255

        # Bổ sung biên kênh A (giữ nét môi/ngón tay vốn có tương phản độ sáng thấp)
        a_sm = cv2.bilateralFilter(a_ch, 9, 45, 45)
        a_low = max(12, int(round(36 - (det / 100.0) * 22)))
        edges_a = cv2.Canny(a_sm, a_low, a_low * 3)

        # Kết hợp thêm cạnh L dịu khi detail cao
        if det >= 50:
            l_low = max(25, int(round(85 - det * 0.55)))
            edges_l = cv2.Canny(l_sm, l_low, l_low * 2 + 15)
            comb = cv2.bitwise_or(ink_mask, cv2.bitwise_or(edges_a, edges_l))
        else:
            comb = cv2.bitwise_or(ink_mask, edges_a)

        cleaned = _remove_small_components(comb, min_area=max(10, int(min_length * 0.85)))
        skel = skeletonize_binary(cleaned, max_iter=20)
        contours = trace_skeleton_paths(
            skel,
            min_length=min_length,
            approx_epsilon=approx_epsilon,
            merge_distance=merge_distance,
        )
        edges_preview = (skel * 255).astype(np.uint8)

    elif mode == "hatching":
        h_img, w_img = resized.shape[:2]
        gray = cv2.cvtColor(resized, cv2.COLOR_BGR2GRAY)
        clahe = cv2.createCLAHE(clipLimit=1.8, tileGridSize=(8, 8))
        gray_eq = clahe.apply(gray)
        gray_smooth = cv2.bilateralFilter(gray_eq, 9, 55, 55)

        # Đường nét viền khuôn mặt nhẹ bằng Pencil Dodge để mép sáng (tay/má) không bị răng cưa
        inv_h = 255 - gray_smooth
        blur_h = cv2.GaussianBlur(inv_h, (21, 21), 0)
        dodge_h = cv2.divide(gray_smooth, 255 - blur_h, scale=256.0)
        outline_mask = _remove_small_components((dodge_h < 228).astype(np.uint8) * 255, min_area=14)
        skel_o = skeletonize_binary(outline_mask, max_iter=15)
        contours = trace_skeleton_paths(
            skel_o,
            min_length=max(10, int(min_length)),
            approx_epsilon=1.2,
            merge_distance=merge_distance,
        )

        # Điều chỉnh độ đậm vùng tối (darkness > 1.0 làm ảnh tối đi -> gạch nhiều hơn)
        dk = max(0.4, min(3.0, float(darkness)))
        gray_adj = np.clip((gray_smooth.astype(np.float32) / 255.0) ** dk * 255.0, 0, 255).astype(np.uint8)

        det = max(10, min(100, int(detail)))
        # detail=10 -> thưa (14px), detail=55 -> vừa (8px), detail=100 -> dày (4px)
        spacing = max(4, int(round(15.0 - ((det - 10) / 90.0) * 11.0)))

        layers = [
            (45.0, (gray_adj < 160).astype(np.uint8) * 255, spacing),
            (-45.0, (gray_adj < 100).astype(np.uint8) * 255, spacing),
            (0.0, (gray_adj < 50).astype(np.uint8) * 255, max(4, int(round(spacing * 1.25)))),
        ]

        for angle, mask_255, sp in layers:
            contours.extend(_generate_hatch_layer(mask_255, angle, sp, min_length, w_img, h_img))

        edges_preview = np.zeros((h_img, w_img), dtype=np.uint8)
        for cnt in contours:
            for j in range(len(cnt) - 1):
                cv2.line(edges_preview, cnt[j], cnt[j + 1], 255, 1, cv2.LINE_AA)

    elif mode == "photo":
        # Cân bằng sáng cục bộ bằng CLAHE trên kênh L (không gian LAB)
        lab = cv2.cvtColor(resized, cv2.COLOR_BGR2LAB)
        l_ch, a_ch, b_ch = cv2.split(lab)
        clahe = cv2.createCLAHE(clipLimit=2.2, tileGridSize=(8, 8))
        l_eq = clahe.apply(l_ch)
        enhanced = cv2.cvtColor(cv2.merge((l_eq, a_ch, b_ch)), cv2.COLOR_LAB2BGR)

        # Làm mịn vùng da/nền nhưng giữ nguyên cạnh mắt, mũi, miệng, tóc
        smooth = cv2.bilateralFilter(enhanced, 9, 75, 75)
        smooth = cv2.bilateralFilter(smooth, 9, 75, 75)

        lab_s = cv2.cvtColor(smooth, cv2.COLOR_BGR2LAB)
        l_s, a_s, b_s = cv2.split(lab_s)

        low = max(10, int(canny_low))
        high = max(low + 20, int(canny_high))
        edges_l = cv2.Canny(l_s, low, high)
        edges_a = cv2.Canny(a_s, max(30, low), max(80, high))
        edges_b = cv2.Canny(b_s, max(30, low), max(80, high))
        edges = cv2.bitwise_or(edges_l, cv2.bitwise_or(edges_a, edges_b))

        cleaned = _remove_small_components(edges, min_area=max(10, int(min_length * 0.8)))
        skel = skeletonize_binary(cleaned, max_iter=15)
        contours = trace_skeleton_paths(
            skel,
            min_length=min_length,
            approx_epsilon=approx_epsilon,
            merge_distance=merge_distance,
        )
        edges_preview = (skel * 255).astype(np.uint8)

    else:  # "lineart"
        # Khử nhiễu hạt giấy/phấn nhưng giữ nguyên nét viền sắc
        smooth = cv2.bilateralFilter(resized, 9, 75, 75)
        smooth = cv2.GaussianBlur(smooth, (3, 3), 0)
        gray = cv2.cvtColor(smooth, cv2.COLOR_BGR2GRAY)
        low = max(10, int(canny_low))
        high = max(low + 20, int(canny_high))
        edges = cv2.Canny(gray, low, high)

        cleaned = _remove_small_components(edges, min_area=max(8, int(min_length * 0.7)))
        skel = skeletonize_binary(cleaned, max_iter=15)
        contours = trace_skeleton_paths(
            skel,
            min_length=min_length,
            approx_epsilon=approx_epsilon,
            merge_distance=merge_distance,
        )
        edges_preview = (skel * 255).astype(np.uint8)

    if save_debug:
        script_dir = os.path.dirname(os.path.abspath(__file__))
        review_dir = os.path.join(script_dir, "review")
        os.makedirs(review_dir, exist_ok=True)
        imwrite_unicode(os.path.join(review_dir, f"{debug_prefix}_edges.png"), edges_preview)

    return contours, edges_preview, resized


# Hàm tương thích ngược cho CLI cũ
def preprocess_image(image_path, config=Config):
    img = imread_unicode(image_path)
    print(f"[1] Đọc ảnh: {image_path}")
    print(f"    Kích thước gốc: {img.shape[1]}x{img.shape[0]} pixels")
    contours, edges_preview, resized = extract_contours_by_mode(
        img,
        mode=config.MODE,
        threshold=config.THRESHOLD_VALUE,
        canny_low=config.CANNY_LOW,
        canny_high=config.CANNY_HIGH,
        min_length=config.MIN_CONTOUR_LENGTH,
        approx_epsilon=config.APPROX_EPSILON,
        merge_distance=config.MERGE_DISTANCE,
        max_dim=config.PHOTO_RESIZE if config.MODE == "photo" else config.IMAGE_RESIZE,
        save_debug=False,
    )
    return edges_preview, resized, contours


# =============================================================================
# BƯỚC 3: TỐI ƯU ĐƯỜNG ĐI (Nearest Neighbor)
# =============================================================================
def optimize_path(contours, config=Config, quiet=False):
    """Sắp xếp thứ tự vẽ contours theo thuật toán Nearest Neighbor."""
    if not config.OPTIMIZE_PATH or len(contours) <= 1:
        return contours

    if not quiet:
        print(f"\n[3] Tối ưu đường đi...")

    def dist(p1, p2):
        return sqrt((p1[0] - p2[0]) ** 2 + (p1[1] - p2[1]) ** 2)

    remaining = list(range(len(contours)))
    optimized = []
    current_pos = (0, 0)

    while remaining:
        best_idx = -1
        best_dist = float("inf")
        best_reversed = False

        for idx in remaining:
            cnt = contours[idx]
            d_start = dist(current_pos, cnt[0])
            d_end = dist(current_pos, cnt[-1])
            if d_start < best_dist:
                best_dist = d_start
                best_idx = idx
                best_reversed = False
            if d_end < best_dist:
                best_dist = d_end
                best_idx = idx
                best_reversed = True

        cnt = contours[best_idx]
        if best_reversed:
            cnt = list(reversed(cnt))

        optimized.append(cnt)
        current_pos = cnt[-1]
        remaining.remove(best_idx)

    if not quiet:
        def total_travel(contour_list):
            total = 0.0
            pos = (0, 0)
            for c in contour_list:
                total += dist(pos, c[0])
                pos = c[-1]
            return total

        before = total_travel(contours)
        after = total_travel(optimized)
        pct = (1.0 - after / before) * 100.0 if before > 0 else 0.0
        print(f"    Travel distance: {before:.1f}px → {after:.1f}px (giảm {pct:.1f}%)")

    return optimized


# =============================================================================
# BƯỚC 4: MAP TỌA ĐỘ MM & SINH G-CODE
# =============================================================================
def map_contours_to_mm(contours_px, image_shape, bed_w=38.0, bed_h=38.0,
                       draw_max_mm=34.0, offset_x_mm=None, offset_y_mm=None,
                       decimal_places=2):
    """
    Chuyển danh sách nét vẽ từ pixel sang tọa độ mm trên vùng vẽ máy (0..bed_w, 0..bed_h).
    Trả về: (contours_mm, draw_w, draw_h, offset_x, offset_y, scale)
    """
    img_h, img_w = image_shape[:2]
    max_w = min(float(draw_max_mm), float(bed_w))
    max_h = min(float(draw_max_mm), float(bed_h))

    scale = min(max_w / max(1, img_w), max_h / max(1, img_h))
    draw_w = img_w * scale
    draw_h = img_h * scale

    max_off_x = max(0.0, bed_w - draw_w)
    max_off_y = max(0.0, bed_h - draw_h)

    if offset_x_mm is None:
        offset_x = max_off_x / 2.0
    else:
        offset_x = min(max(0.0, float(offset_x_mm)), max_off_x)

    if offset_y_mm is None:
        offset_y = max_off_y / 2.0
    else:
        offset_y = min(max(0.0, float(offset_y_mm)), max_off_y)

    contours_mm = []
    for cnt in contours_px:
        if len(cnt) < 2:
            continue
        pts_mm = []
        for x_px, y_px in cnt:
            x_mm = round(min(max(x_px * scale + offset_x, 0.0), bed_w), decimal_places)
            y_mm = round(min(max((img_h - y_px) * scale + offset_y, 0.0), bed_h), decimal_places)
            if not pts_mm or pts_mm[-1] != (x_mm, y_mm):
                pts_mm.append((x_mm, y_mm))
        if len(pts_mm) >= 2:
            contours_mm.append(pts_mm)

    return contours_mm, draw_w, draw_h, offset_x, offset_y, scale


def get_border_contour_mm(bed_w=38.0, bed_h=38.0, decimal_places=2):
    """Tạo đường khung bao hình vuông toàn bộ khu vực vẽ của máy (mm)."""
    bw = round(float(bed_w), decimal_places)
    bh = round(float(bed_h), decimal_places)
    return [(0.0, 0.0), (bw, 0.0), (bw, bh), (0.0, bh), (0.0, 0.0)]


def generate_gcode_from_mm(contours_mm, bed_w=38.0, bed_h=38.0, config=Config, draw_border=True):
    """Sinh danh sách dòng lệnh G-code từ tọa độ mm (tùy chọn vẽ khung bao máy trước)."""
    lines = [
        "; G-code generated by image_to_gcode.py",
        f"; Date: {time.strftime('%Y-%m-%d %H:%M:%S')}",
        f"; Bed size: {bed_w:.1f}x{bed_h:.1f} mm",
        f"; Draw machine border: {'YES' if draw_border else 'NO'}",
        f"; Contours: {len(contours_mm)}",
        f"; Total points: {sum(len(c) for c in contours_mm)}",
        "",
        "G21        ; Unit: mm",
        "G90        ; Absolute positioning",
        f"G0 Z{config.Z_UP}    ; Pen UP (servo)",
        "G0 X0 Y0   ; Home position",
        "",
    ]

    if draw_border:
        border_pts = get_border_contour_mm(bed_w, bed_h, config.DECIMAL_PLACES)
        lines.append(f"; --- Khung bao vung ve may ({bed_w:.1f}x{bed_h:.1f} mm) ---")
        lines.append(f"G0 Z{config.Z_UP}")
        lines.append(f"G0 X{border_pts[0][0]} Y{border_pts[0][1]}")
        lines.append(f"G1 Z{config.Z_DOWN} F{config.FEED_RATE}")
        for bx, by in border_pts[1:]:
            lines.append(f"G1 X{bx} Y{by}")
        lines.append(f"G0 Z{config.Z_UP}")
        lines.append("")

    for i, cnt in enumerate(contours_mm):
        lines.append(f"; --- Contour {i+1}/{len(contours_mm)} ({len(cnt)} points) ---")
        x0, y0 = cnt[0]
        lines.append(f"G0 Z{config.Z_UP}")
        lines.append(f"G0 X{x0} Y{y0}")
        lines.append(f"G1 Z{config.Z_DOWN} F{config.FEED_RATE}")
        for x, y in cnt[1:]:
            lines.append(f"G1 X{x} Y{y}")
        lines.append("")

    lines.append(f"G0 Z{config.Z_UP}    ; Pen UP")
    lines.append("G0 X0 Y0   ; Home")
    lines.append("M2         ; End program")
    return lines


def generate_gcode(contours, image_shape, config=Config,
                   offset_x_mm=None, offset_y_mm=None, quiet=False, draw_border=None):
    """Chuyển contours pixel → G-code (giữ tương thích API cũ)."""
    if draw_border is None:
        draw_border = getattr(config, "DRAW_BORDER", True)
    if not quiet:
        print(f"\n[4] Sinh G-code...")

    contours_mm, draw_w, draw_h, off_x, off_y, scale = map_contours_to_mm(
        contours,
        image_shape,
        bed_w=config.BED_WIDTH_MM,
        bed_h=config.BED_HEIGHT_MM,
        draw_max_mm=getattr(config, "DRAW_MAX_MM", min(config.BED_WIDTH_MM, config.BED_HEIGHT_MM)),
        offset_x_mm=offset_x_mm,
        offset_y_mm=offset_y_mm,
        decimal_places=config.DECIMAL_PLACES,
    )

    if not quiet:
        print(f"    Scale: {scale:.4f} mm/px (uniform)")
        print(f"    Draw area: {draw_w:.1f}x{draw_h:.1f} mm "
              f"at ({off_x:.1f}, {off_y:.1f}) inside {config.BED_WIDTH_MM}x{config.BED_HEIGHT_MM} mm")

    lines = generate_gcode_from_mm(
        contours_mm, config.BED_WIDTH_MM, config.BED_HEIGHT_MM, config, draw_border=draw_border
    )

    if not quiet:
        g0_count = len(contours_mm) + (1 if draw_border else 0)
        g1_count = sum(max(0, len(c) - 1) for c in contours_mm) + (4 if draw_border else 0)
        print(f"    G0 (travel): {g0_count} lệnh")
        print(f"    G1 (draw):   {g1_count} lệnh")
        print(f"    Tổng:        {len(lines)} dòng")

    return lines


def compute_motion_stats(contours_mm, bed_w, bed_h, draw_w, draw_h, offset_x, offset_y,
                         orig_w, orig_h, draw_border=True):
    """Tính quãng đường vẽ, travel, % diện tích và ước tính thời gian chạy thực tế trên STM32."""
    def seg_len(a, b):
        return sqrt((b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2)

    all_paths = ([get_border_contour_mm(bed_w, bed_h)] if draw_border else []) + list(contours_mm)
    draw_dist = 0.0
    travel_dist = 0.0
    pos = (0.0, 0.0)
    for cnt in all_paths:
        travel_dist += seg_len(pos, cnt[0])
        for j in range(len(cnt) - 1):
            draw_dist += seg_len(cnt[j], cnt[j + 1])
        pos = cnt[-1]
    if all_paths:
        travel_dist += seg_len(pos, (0.0, 0.0))

    total_points = sum(len(c) for c in contours_mm)
    num_contours = len(contours_mm)
    bed_area = max(1e-6, bed_w * bed_h)
    area_pct = (draw_w * draw_h) / bed_area * 100.0

    # Thời gian đo thực tế: ~0.344 s/mm di chuyển + ~0.35 s nâng/hạ bút mỗi nét
    est_time_sec = (draw_dist + travel_dist) * 0.344 + len(all_paths) * 0.35

    return {
        "orig_w": int(orig_w),
        "orig_h": int(orig_h),
        "bed_w": float(bed_w),
        "bed_h": float(bed_h),
        "draw_w": float(draw_w),
        "draw_h": float(draw_h),
        "offset_x": float(offset_x),
        "offset_y": float(offset_y),
        "area_pct": float(area_pct),
        "num_contours": int(num_contours),
        "num_points": int(total_points),
        "num_g1_cmds": int(sum(max(0, len(c) - 1) for c in all_paths)),
        "draw_dist_mm": float(draw_dist),
        "travel_dist_mm": float(travel_dist),
        "est_time_sec": float(est_time_sec),
        "draw_border": bool(draw_border),
    }


def process_image_pipeline(image_path=None, img_bgr=None, mode="lineart",
                           bed_w=38.0, bed_h=38.0, draw_max_mm=34.0,
                           offset_x_mm=None, offset_y_mm=None,
                           threshold=127, canny_low=50, canny_high=150,
                           min_length=12, approx_epsilon=1.2,
                           merge_distance=3.0, detail=55, darkness=1.1,
                           rotate_deg=0, flip_h=False, save_debug=False,
                           draw_border=True):
    """
    Pipeline đầy đủ dùng chung cho cả CLI và ứng dụng GUI:
    Trả về dict gồm ảnh gốc đã xoay/lật, edges_preview, contours_px, contours_mm, gcode_lines, stats.
    """
    if img_bgr is None:
        if not image_path:
            raise ValueError("Cần cung cấp image_path hoặc img_bgr")
        img_bgr = imread_unicode(image_path)

    orig_h_raw, orig_w_raw = img_bgr.shape[:2]
    transformed = transform_image(img_bgr, rotate_deg=rotate_deg, flip_h=flip_h)

    contours_px, edges_preview, resized = extract_contours_by_mode(
        transformed,
        mode=mode,
        threshold=threshold,
        canny_low=canny_low,
        canny_high=canny_high,
        min_length=min_length,
        approx_epsilon=approx_epsilon,
        merge_distance=merge_distance,
        detail=detail,
        darkness=darkness,
        save_debug=save_debug,
        debug_prefix=os.path.splitext(os.path.basename(image_path))[0] if image_path else "preview",
    )

    contours_px = optimize_path(contours_px, quiet=True)
    contours_mm, draw_w, draw_h, off_x, off_y, _ = map_contours_to_mm(
        contours_px,
        resized.shape,
        bed_w=bed_w,
        bed_h=bed_h,
        draw_max_mm=draw_max_mm,
        offset_x_mm=offset_x_mm,
        offset_y_mm=offset_y_mm,
        decimal_places=Config.DECIMAL_PLACES,
    )
    border_mm = get_border_contour_mm(bed_w, bed_h, Config.DECIMAL_PLACES) if draw_border else None
    gcode_lines = generate_gcode_from_mm(
        contours_mm, bed_w=bed_w, bed_h=bed_h, config=Config, draw_border=draw_border
    )
    stats = compute_motion_stats(
        contours_mm, bed_w, bed_h, draw_w, draw_h, off_x, off_y,
        transformed.shape[1], transformed.shape[0], draw_border=draw_border
    )
    stats["orig_raw_w"] = int(orig_w_raw)
    stats["orig_raw_h"] = int(orig_h_raw)

    return {
        "original_bgr": transformed,
        "resized_bgr": resized,
        "edges_preview": edges_preview,
        "contours_px": contours_px,
        "contours_mm": contours_mm,
        "border_mm": border_mm,
        "gcode_lines": gcode_lines,
        "stats": stats,
    }


# =============================================================================
# BƯỚC 5: LƯU FILE + VISUALIZATION + CHECKLIST
# =============================================================================
def save_gcode(lines, output_path):
    """Lưu G-code ra file."""
    parent = os.path.dirname(os.path.abspath(output_path))
    if parent:
        os.makedirs(parent, exist_ok=True)
    with open(output_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))
    file_size = os.path.getsize(output_path)
    print(f"\n[5] Lưu file: {output_path}")
    print(f"    Kích thước: {file_size:,} bytes")


def visualize_gcode(contours, image_shape, output_path, config=Config):
    """Vẽ preview G-code lên ảnh để kiểm tra."""
    canvas = np.ones((image_shape[0], image_shape[1], 3), dtype=np.uint8) * 255
    colors = [
        (0, 0, 255),
        (0, 165, 255),
        (0, 180, 0),
        (255, 0, 0),
        (255, 0, 255),
    ]

    for i, contour in enumerate(contours):
        color = colors[i % len(colors)]
        for j in range(len(contour) - 1):
            cv2.line(canvas, contour[j], contour[j + 1], color, 1, cv2.LINE_AA)
        cv2.circle(canvas, contour[0], 2, (0, 200, 0), -1)

    imwrite_unicode(output_path, canvas)
    print(f"    Preview saved: {output_path}")


def check_gcode(lines, contours, config=Config):
    """Kiểm tra chất lượng G-code output."""
    print("\n" + "=" * 50)
    print("CHECKLIST KIỂM TRA OUTPUT")
    print("=" * 50)

    g1_lines = [l for l in lines if l.startswith("G1") and "X" in l]
    if len(g1_lines) == 0:
        print("❌ File G-code RỖNG (không có lệnh G1 vẽ)")
    else:
        print(f"✅ File có {len(g1_lines)} lệnh G1 (vẽ)")

    total_points = sum(len(c) for c in contours)
    if total_points > 10000:
        print(f"⚠️  Quá nhiều điểm ({total_points}). Tăng --epsilon hoặc --min-length.")
    elif total_points > 5000:
        print(f"⚠️  Nhiều điểm ({total_points}). Có thể hơi lâu trên STM32.")
    else:
        print(f"✅ Số điểm hợp lý: {total_points}")

    out_of_bounds = False
    for line in g1_lines:
        for p in line.split():
            if p.startswith("X"):
                val = float(p[1:])
                if val < 0 or val > config.BED_WIDTH_MM:
                    out_of_bounds = True
            elif p.startswith("Y"):
                val = float(p[1:])
                if val < 0 or val > config.BED_HEIGHT_MM:
                    out_of_bounds = True
    if out_of_bounds:
        print("❌ Có tọa độ NGOÀI vùng vẽ!")
    else:
        print(f"✅ Tọa độ trong phạm vi (0-{config.BED_WIDTH_MM}mm x 0-{config.BED_HEIGHT_MM}mm)")

    print(f"✅ Số nét (contour): {len(contours)}")
    total_chars = sum(len(l) for l in lines)
    print(f"✅ G-code size: ~{total_chars:,} chars")
    print("=" * 50)


# =============================================================================
# MAIN CLI
# =============================================================================
def main():
    parser = argparse.ArgumentParser(
        description="Chuyển ảnh sang G-code 1 nét cho CNC Drawing Robot (STM32)"
    )
    parser.add_argument("--input", "-i", default="images/image1.png",
                        help="Đường dẫn ảnh đầu vào")
    parser.add_argument("--output", "-o", default=None,
                        help="File G-code đầu ra (mặc định: output/<tên ảnh>.gcode)")
    parser.add_argument("--mode", "-m", choices=["logo", "lineart", "xdog", "hatching", "photo"],
                        default=Config.MODE,
                        help="Chế độ xử lý: logo | lineart | xdog | hatching | photo")
    parser.add_argument("--width", "-W", type=float, default=Config.BED_WIDTH_MM,
                        help=f"Chiều rộng vùng vẽ máy mm (default: {Config.BED_WIDTH_MM})")
    parser.add_argument("--height", "-H", type=float, default=Config.BED_HEIGHT_MM,
                        help=f"Chiều cao vùng vẽ máy mm (default: {Config.BED_HEIGHT_MM})")
    parser.add_argument("--draw-size", type=float, default=None,
                        help="Kích thước cạnh vẽ tối đa (mm), mặc định vừa khổ máy")
    parser.add_argument("--offset-x", type=float, default=None,
                        help="Vị trí góc dưới-trái X (mm), mặc định căn giữa")
    parser.add_argument("--offset-y", type=float, default=None,
                        help="Vị trí góc dưới-trái Y (mm), mặc định căn giữa")
    parser.add_argument("--threshold", "-t", type=int, default=Config.THRESHOLD_VALUE,
                        help="Ngưỡng nhị phân cho mode logo (0 = Otsu tự động)")
    parser.add_argument("--detail", type=int, default=Config.DETAIL_LEVEL,
                        help="Độ chi tiết / mật độ nét cho mode xdog/hatching (10..100)")
    parser.add_argument("--darkness", type=float, default=Config.DARKNESS,
                        help="Độ đậm vùng tối cho mode hatching (0.4..3.0)")
    parser.add_argument("--epsilon", "-e", type=float, default=Config.APPROX_EPSILON,
                        help=f"Đơn giản hóa nét (default: {Config.APPROX_EPSILON})")
    parser.add_argument("--min-length", type=int, default=Config.MIN_CONTOUR_LENGTH,
                        help=f"Chiều dài nét tối thiểu px (default: {Config.MIN_CONTOUR_LENGTH})")
    parser.add_argument("--canny-low", type=int, default=Config.CANNY_LOW,
                        help=f"Canny low threshold (default: {Config.CANNY_LOW})")
    parser.add_argument("--canny-high", type=int, default=Config.CANNY_HIGH,
                        help=f"Canny high threshold (default: {Config.CANNY_HIGH})")
    parser.add_argument("--rotate", type=int, choices=[0, 90, 180, 270], default=0,
                        help="Xoay ảnh theo chiều kim đồng hồ (độ)")
    parser.add_argument("--flip-h", action="store_true",
                        help="Lật ngang ảnh")
    parser.add_argument("--no-border", action="store_true",
                        help="Không vẽ khung bao hình vuông vùng máy trước khi vẽ tranh")
    parser.add_argument("--send", "-s", action="store_true",
                        help="Tự động gửi G-code xuống STM32 sau khi tạo xong")
    parser.add_argument("--port", "-p", default=None,
                        help="Cổng Serial COM của STM32 (ví dụ: COM19)")

    args = parser.parse_args()

    Config.MODE = args.mode
    Config.BED_WIDTH_MM = args.width
    Config.BED_HEIGHT_MM = args.height
    Config.DRAW_MAX_MM = args.draw_size if args.draw_size is not None else min(args.width, args.height)
    Config.THRESHOLD_VALUE = args.threshold
    Config.APPROX_EPSILON = args.epsilon
    Config.MIN_CONTOUR_LENGTH = args.min_length
    Config.CANNY_LOW = args.canny_low
    Config.CANNY_HIGH = args.canny_high

    script_dir = os.path.dirname(os.path.abspath(__file__))
    output_dir = os.path.join(script_dir, "output")
    review_dir = os.path.join(script_dir, "review")
    os.makedirs(output_dir, exist_ok=True)
    os.makedirs(review_dir, exist_ok=True)

    input_basename = os.path.splitext(os.path.basename(args.input))[0]
    output_path = args.output if args.output else os.path.join(output_dir, input_basename + ".gcode")

    print("=" * 60)
    print(f"  IMAGE TO G-CODE CONVERTER (Mode: {args.mode.upper()})")
    print("=" * 60)

    res = process_image_pipeline(
        image_path=args.input,
        mode=args.mode,
        bed_w=args.width,
        bed_h=args.height,
        draw_max_mm=Config.DRAW_MAX_MM,
        offset_x_mm=args.offset_x,
        offset_y_mm=args.offset_y,
        threshold=args.threshold,
        canny_low=args.canny_low,
        canny_high=args.canny_high,
        min_length=args.min_length,
        approx_epsilon=args.epsilon,
        detail=args.detail,
        darkness=args.darkness,
        rotate_deg=args.rotate,
        flip_h=args.flip_h,
        save_debug=True,
        draw_border=not args.no_border,
    )

    st = res["stats"]
    print(f"[1] Ảnh: {args.input} ({st['orig_w']}x{st['orig_h']} px)")
    print(f"[2] Vùng vẽ: {st['draw_w']:.1f}x{st['draw_h']:.1f} mm "
          f"trên máy {st['bed_w']:.0f}x{st['bed_h']:.0f} mm ({st['area_pct']:.1f}% diện tích)")
    print(f"[3] Số nét: {st['num_contours']} | Số điểm: {st['num_points']} | "
          f"Ước tính: ~{st['est_time_sec']:.0f}s")

    save_gcode(res["gcode_lines"], output_path)
    preview_path = os.path.join(review_dir, input_basename + "_preview.png")
    visualize_gcode(res["contours_px"], res["resized_bgr"].shape, preview_path)
    check_gcode(res["gcode_lines"], res["contours_px"])

    print(f"\n✅ Hoàn tất! File G-code: {output_path}")

    if args.send:
        print("\n" + "=" * 60)
        print("  ĐANG KHỞI CHẠY BỘ TRUYỀN G-CODE (G-CODE SENDER)...")
        print("=" * 60)
        from gcode_sender import select_port, connect_serial, stream_gcode_file
        port = select_port(args.port)
        ser = connect_serial(port)
        try:
            stream_gcode_file(ser, output_path)
        finally:
            ser.close()
            print("\n[*] Đã đóng kết nối Serial.")


if __name__ == "__main__":
    main()
