#!/usr/bin/env python3
"""
SLAM Map Rectifier — server room v3 (Absolute Robust Edition + Save Fix)
"""

import cv2
import numpy as np
import argparse
import os
import sys
import yaml
from typing import List, Tuple

WALL = 0
FREE = 254
UNKNOWN = 205

RRect = Tuple[Tuple[float, float], Tuple[float, float], float]

def scale_rrect(rr: RRect, delta: float) -> RRect:
    (cx, cy), (w, h), angle = rr
    return ((cx, cy), (max(w + delta, 1.0), max(h + delta, 1.0)), angle)

def rrect_box(rr: RRect) -> np.ndarray:
    return cv2.boxPoints(rr).astype(np.int32)

def rotation_matrix(angle_deg: float) -> np.ndarray:
    th = np.radians(angle_deg)
    return np.array([[np.cos(th), np.sin(th)],
                     [-np.sin(th), np.cos(th)]], dtype=np.float32)

def _find_wall_line(coords: np.ndarray, edge: str) -> float:
    med = np.median(coords)
    sub = coords[coords < med] if edge == 'min' else coords[coords > med]
    if len(sub) < 5:
        return float(sub.min()) if edge == 'min' else float(sub.max())
    lo, hi = int(sub.min()) - 1, int(sub.max()) + 2
    bins = np.arange(lo, hi + 1, 1)
    hist, edges = np.histogram(sub, bins=bins)
    peak = int(np.argmax(hist))
    return float((edges[peak] + edges[peak + 1]) / 2)

def fit_rrect_to_pixels(init_rr: RRect, pixels: np.ndarray) -> RRect:
    if len(pixels) < 10:
        return init_rr
    (cx0, cy0), _, angle = init_rr
    R = rotation_matrix(angle)
    centered = pixels - np.array([cx0, cy0], dtype=np.float32)
    rotated = centered @ R.T

    left = _find_wall_line(rotated[:, 0], 'min')
    right = _find_wall_line(rotated[:, 0], 'max')
    top = _find_wall_line(rotated[:, 1], 'min')
    bot = _find_wall_line(rotated[:, 1], 'max')

    new_cx_rot = (left + right) / 2
    new_cy_rot = (top + bot) / 2
    new_w = right - left
    new_h = bot - top

    new_center = np.array([new_cx_rot, new_cy_rot], dtype=np.float32) @ R + np.array([cx0, cy0], dtype=np.float32)
    return ((float(new_center[0]), float(new_center[1])),
            (float(new_w), float(new_h)),
            float(angle))

def detect_rooms(img: np.ndarray,
                 open_kernel: int = 9,
                 min_area: int = 500) -> List[RRect]:
    free = (img >= 250).astype(np.uint8)  # 254뿐만 아니라 약간의 오차도 허용
    walls = (img <= 10).astype(np.uint8)  # 0뿐만 아니라 약간의 짙은 회색도 벽으로 인정
    room_mask = (free | walls).astype(np.uint8)
    opened = cv2.morphologyEx(room_mask, cv2.MORPH_OPEN, np.ones((open_kernel, open_kernel), np.uint8))

    num, labels, stats, _ = cv2.connectedComponentsWithStats(opened, 8)
    comps = sorted([(i, stats[i, cv2.CC_STAT_AREA]) for i in range(1, num)
                    if stats[i, cv2.CC_STAT_AREA] >= min_area],
                   key=lambda x: -x[1])

    walls_c = cv2.morphologyEx(walls, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8), iterations=1)
    nw, lw, sw, _ = cv2.connectedComponentsWithStats(walls_c, 8)

    rooms = []
    for cc_id, _ in comps:
        comp = (labels == cc_id).astype(np.uint8)
        contours, _ = cv2.findContours(comp, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        if not contours:
            continue
        init_rr = cv2.minAreaRect(max(contours, key=cv2.contourArea))

        wall_in_room = np.zeros_like(walls)
        comp_dil = cv2.dilate(comp, np.ones((5, 5), np.uint8), iterations=2)
        for j in range(1, nw):
            if sw[j, cv2.CC_STAT_AREA] < 100:
                continue
            cc_mask = (lw == j)
            if (cc_mask & comp_dil.astype(bool)).sum() > 50:
                wall_in_room |= cc_mask.astype(np.uint8)

        if wall_in_room.sum() < 50:
            rooms.append(init_rr)
            continue

        wall_pts = np.column_stack(np.where(wall_in_room > 0))[:, ::-1].astype(np.float32)
        fitted = fit_rrect_to_pixels(init_rr, wall_pts)
        rooms.append(fitted)
    return rooms

def detect_racks(img: np.ndarray,
                 rooms: List[RRect],
                 min_area: int = 100,
                 size_ratio: float = 0.6,
                 unify_size: bool = True,
                 align_racks: bool = True,
                 rack_close_kernel: int = 15) -> List[RRect]:
    if not rooms:
        return []
        
    main_room = max(rooms, key=lambda R: R[1][0] * R[1][1])
    (room_cx, room_cy), _, room_angle = main_room

    walls = (img <= 10).astype(np.uint8)
    
    walls_basic = cv2.morphologyEx(walls, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    num_b, labels_b, stats_b, _ = cv2.connectedComponentsWithStats(walls_basic, 8)
    room_L = float(np.mean([max(r[1]) for r in rooms]))
    
    rack_fragments = np.zeros_like(walls)
    for i in range(1, num_b):
        w = stats_b[i, cv2.CC_STAT_WIDTH]
        h = stats_b[i, cv2.CC_STAT_HEIGHT]
        a = stats_b[i, cv2.CC_STAT_AREA]
        
        if max(w, h) >= room_L * size_ratio:
            continue
        if a < 10:
            continue
        rack_fragments[labels_b == i] = 1
        
    kernel = np.ones((rack_close_kernel, rack_close_kernel), np.uint8)
    rack_merged = cv2.morphologyEx(rack_fragments, cv2.MORPH_CLOSE, kernel)
    num, labels, stats, _ = cv2.connectedComponentsWithStats(rack_merged, 8)
    
    R_inv = rotation_matrix(-room_angle)
    racks_local = []
    
    for i in range(1, num):
        a = stats[i, cv2.CC_STAT_AREA]
        if a < min_area:
            continue
        
        pts = np.column_stack(np.where(labels == i))[:, ::-1].astype(np.float32)
        pts_centered = pts - np.array([room_cx, room_cy], dtype=np.float32)
        pts_local = pts_centered @ R_inv.T
        
        min_x, max_x = pts_local[:, 0].min(), pts_local[:, 0].max()
        min_y, max_y = pts_local[:, 1].min(), pts_local[:, 1].max()
        
        racks_local.append({
            'cx': (min_x + max_x) / 2.0,
            'cy': (min_y + max_y) / 2.0,
            'w': max_x - min_x,
            'h': max_y - min_y
        })

    if not racks_local:
        return []

    if unify_size and len(racks_local) >= 2:
        target_w = max(r['w'] for r in racks_local)
        target_h = max(r['h'] for r in racks_local)
        for r in racks_local:
            r['w'] = target_w
            r['h'] = target_h
            
    if align_racks:
        for r in racks_local:
            if abs(r['cx']) < abs(r['cy']):
                r['cx'] = 0.0
            else:
                r['cy'] = 0.0

    R_fwd = rotation_matrix(room_angle)
    final_racks = []
    for r in racks_local:
        loc_center = np.array([r['cx'], r['cy']], dtype=np.float32)
        glob_center = loc_center @ R_fwd.T + np.array([room_cx, room_cy], dtype=np.float32)
        
        final_racks.append( ((float(glob_center[0]), float(glob_center[1])), 
                             (float(r['w']), float(r['h'])), 
                             float(room_angle)) )
                             
    return final_racks

def fill_rrect(img: np.ndarray, rr: RRect, value: int):
    cv2.fillPoly(img, [rrect_box(rr)], value)

def stroke_rrect(img: np.ndarray, rr_outer: RRect, rr_inner: RRect, value: int):
    outer = np.zeros(img.shape[:2], dtype=np.uint8)
    inner = np.zeros(img.shape[:2], dtype=np.uint8)
    cv2.fillPoly(outer, [rrect_box(rr_outer)], 1)
    cv2.fillPoly(inner, [rrect_box(rr_inner)], 1)
    img[((outer & ~inner).astype(bool))] = value

def rectify_map(input_path: str,
                output_path: str,
                wall_thickness: int = 2,
                room_open_kernel: int = 9,
                room_min_area: int = 500,
                rack_min_area: int = 100,
                rack_size_ratio: float = 0.6,
                unify_rack_size: bool = True,
                align_racks: bool = True,
                rack_close_kernel: int = 15) -> np.ndarray:
    img = cv2.imread(input_path, cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise FileNotFoundError(input_path)

    print(f"Input: {input_path}  ({img.shape[1]}x{img.shape[0]})")

    rooms = detect_rooms(img, open_kernel=room_open_kernel, min_area=room_min_area)
    print(f"\nRooms: {len(rooms)}")
    for i, rr in enumerate(rooms):
        print(f"  Room {i}: center=({rr[0][0]:.1f},{rr[0][1]:.1f})  size=({rr[1][0]:.1f}x{rr[1][1]:.1f})  angle={rr[2]:.2f}")

    racks = detect_racks(img, rooms,
                         min_area=rack_min_area,
                         size_ratio=rack_size_ratio,
                         unify_size=unify_rack_size,
                         align_racks=align_racks,
                         rack_close_kernel=rack_close_kernel)
                         
    print(f"Racks: {len(racks)}")
    for i, rr in enumerate(racks):
        print(f"  Rack {i}: center=({rr[0][0]:.1f},{rr[0][1]:.1f})  size=({rr[1][0]:.1f}x{rr[1][1]:.1f})  angle={rr[2]:.2f}")

    result = np.full_like(img, UNKNOWN)
    for room in rooms:
        outer = scale_rrect(room, 2 * wall_thickness)
        fill_rrect(result, room, FREE)
        stroke_rrect(result, outer, room, WALL)
    for rack in racks:
        inner = scale_rrect(rack, -2 * wall_thickness)
        fill_rrect(result, inner, UNKNOWN)
        stroke_rrect(result, rack, inner, WALL)

    # 안전 저장 로직 추가 (Silent Fail 방지)
    success = cv2.imwrite(output_path, result)
    if not success:
        print(f"\n[ERROR] 🚨 OpenCV가 파일 저장을 거부했습니다! 경로 확인 요망: {output_path}")
    else:
        print(f"\nOutput: {output_path}")
    return result

def main():
    p = argparse.ArgumentParser()
    p.add_argument('input')
    p.add_argument('output', nargs='?')
    p.add_argument('--wall-thickness', type=int, default=2)
    p.add_argument('--room-open-kernel', type=int, default=9)
    p.add_argument('--room-min-area', type=int, default=500)
    p.add_argument('--rack-min-area', type=int, default=100)
    p.add_argument('--rack-size-ratio', type=float, default=0.6)
    p.add_argument('--no-unify-racks', action='store_true', help='두 랙 크기 통일 비활성화')
    p.add_argument('--no-align-racks', action='store_true', help='랙 방 중앙 스냅 정렬 비활성화')
    p.add_argument('--rack-close-kernel', type=int, default=15, help='파편 병합 픽셀 (기본 15)')
    args = p.parse_args()

    common = dict(
        wall_thickness=args.wall_thickness,
        room_open_kernel=args.room_open_kernel,
        room_min_area=args.room_min_area,
        rack_min_area=args.rack_min_area,
        rack_size_ratio=args.rack_size_ratio,
        unify_rack_size=not args.no_unify_racks,
        align_racks=not args.no_align_racks,
        rack_close_kernel=args.rack_close_kernel,
    )

    if args.input.endswith('.yaml'):
        # 입력된 yaml 파일의 절대 경로를 강제로 추적
        abs_input = os.path.abspath(args.input)
        
        if args.output:
            abs_output = os.path.abspath(args.output)
            out_prefix = os.path.splitext(abs_output)[0]
        else:
            out_prefix = os.path.splitext(abs_input)[0] + '_rectified'
            
        with open(abs_input) as f:
            meta = yaml.safe_load(f)
            
        pgm_name = meta.get('image', '')
        # 원본 pgm 파일도 절대 경로로 추적
        if os.path.isabs(pgm_name):
            in_pgm = pgm_name
        else:
            in_pgm = os.path.join(os.path.dirname(abs_input), pgm_name)
            
        # 결과물도 무조건 절대 경로로 고정
        out_pgm = out_prefix + '.pgm'
        out_yaml = out_prefix + '.yaml'
        
        rectify_map(in_pgm, out_pgm, **common)
        
        origin = meta.get('origin', [0.0, 0.0, 0.0])
        text = f"image: {os.path.basename(out_pgm)}\n"
        if 'mode' in meta: text += f"mode: {meta['mode']}\n"
        text += f"resolution: {meta.get('resolution', 0.05)}\n"
        text += f"origin: [{origin[0]}, {origin[1]}, {float(origin[2])}]\n"
        text += f"negate: {meta.get('negate', 0)}\n"
        text += f"occupied_thresh: {meta.get('occupied_thresh', 0.65)}\n"
        text += f"free_thresh: {meta.get('free_thresh', 0.25)}\n"
        
        with open(out_yaml, 'w') as f: 
            f.write(text)
        print(f"Saved YAML: {out_yaml}")
    else:
        if args.output is None:
            print("에러: pgm 직접 입력 시 출력 파일명 필요")
            sys.exit(1)
        rectify_map(os.path.abspath(args.input), os.path.abspath(args.output), **common)

if __name__ == '__main__':
    main()