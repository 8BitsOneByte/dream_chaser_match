#!/usr/bin/env python3
"""Detect all organiser-preset maze boards; emit JSON lines without a GUI."""
import argparse
import json
from pathlib import Path
import sys
import time

import cv2
import numpy as np

USB_CAMERA = '/dev/v4l/by-id/usb-lihappe8_Corp._USB_2.0_Camera-video-index0'


# student_maze.PRESETS, checked against the bundled exe disassembly.
# These are BLACK BOARD dimensions, excluding A4 margins and footer text.
PRESETS = (
    ('easy', '简单', 190.0, 277.0, 18.0),
    ('medium', '一般', 190.0, 277.0, 15.0),
    ('hard', '困难', 375.0, 549.0, 15.0),
)
SHORT_SIDE = 600
LONG_SIDE = 876
MARKER_SETTINGS = {
    'blue_hsv': [[90, 60, 45], [135, 255, 255]],
    'red_hsv': [[[0, 60, 45], [22, 255, 255]], [[170, 60, 45], [179, 255, 255]]],
    'channel_dominance_min': 10,
    'border_exclusion_px': 12,
    'closing_kernel_px': 3,
}
CLASSIFIER_SETTINGS = {
    'goal_width_error_max': 0.30,
    'start_width_error_max': 0.35,
    'road_width_uncertainty_px': 1.0,
}


def marker_masks(board):
    """Allow the measured print colour desaturation, while requiring colour contrast.

    Hue alone becomes unreliable at low saturation: channel dominance excludes
    neutral reflections. The black outer margin cannot contain an S/E marker.
    """
    hsv = cv2.cvtColor(board, cv2.COLOR_BGR2HSV)
    blue = cv2.inRange(hsv, *map(tuple, MARKER_SETTINGS['blue_hsv']))
    red = cv2.inRange(hsv, *map(tuple, MARKER_SETTINGS['red_hsv'][0]))
    red |= cv2.inRange(hsv, *map(tuple, MARKER_SETTINGS['red_hsv'][1]))
    b, g, r = cv2.split(board.astype(np.int16))
    delta = MARKER_SETTINGS['channel_dominance_min']
    blue[b - np.maximum(g, r) < delta] = 0
    red[r - np.maximum(g, b) < delta] = 0
    n = MARKER_SETTINGS['border_exclusion_px']
    kernel = np.ones((MARKER_SETTINGS['closing_kernel_px'],) * 2, np.uint8)
    for mask in (blue, red):
        mask[:] = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        mask[:n] = mask[-n:] = 0
        mask[:, :n] = mask[:, -n:] = 0
    return hsv, blue, red


def order_corners(points):
    """Clockwise, starting at the image's upper-left (minimum x+y) corner.

    Unlike sorting independently by x/y or sums/differences, angular sorting
    never duplicates a vertex when a board is rotated close to 45 degrees.
    """
    points = np.asarray(points, np.float32).reshape(4, 2)
    center = points.mean(axis=0)
    angles = np.arctan2(points[:, 1] - center[1], points[:, 0] - center[0])
    points = points[np.argsort(angles)]
    first = int(np.argmin(points.sum(axis=1)))
    return np.roll(points, -first, axis=0)


def board_candidates(image, min_area_ratio=0.015, trace=None):
    """Find complete black quadrilaterals; retain coordinates in original pixels."""
    height, width = image.shape[:2]
    scale = min(1.0, 1600.0 / max(height, width))
    small = cv2.resize(image, None, fx=scale, fy=scale) if scale < 1 else image
    gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
    gray = cv2.GaussianBlur(gray, (5, 5), 0)
    threshold, dark = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV | cv2.THRESH_OTSU)
    contours, _ = cv2.findContours(dark, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
    candidates = []
    if trace is not None:
        trace.update(otsu_threshold=float(threshold), contour_count=len(contours),
                     min_area_ratio=min_area_ratio, rejected=[], reject_counts={})

    def reject(reason, contour, **metrics):
        if trace is not None:
            counts = trace['reject_counts']
            counts[reason] = counts.get(reason, 0) + 1
            # Keep the 30 largest rejected regions, rather than thousands of specks.
            x, y, w, h = cv2.boundingRect(contour)
            record = dict(reason=reason, area_ratio=float(cv2.contourArea(contour) / dark.size),
                          bounding_box=[round(v / scale) for v in (x, y, w, h)], **metrics)
            trace['rejected'].append(record)
            trace['rejected'].sort(key=lambda r: r['area_ratio'], reverse=True)
            del trace['rejected'][30:]

    for contour in contours:
        area = cv2.contourArea(contour)
        if area < small.shape[0] * small.shape[1] * min_area_ratio:
            reject('area_too_small', contour)
            continue
        hull = cv2.convexHull(contour)
        if area < 0.88 * cv2.contourArea(hull):
            reject('not_solid_quad', contour, solidity=float(area / cv2.contourArea(hull)))
            continue
        perimeter = cv2.arcLength(hull, True)
        polygon = cv2.approxPolyDP(hull, 0.018 * perimeter, True)
        if len(polygon) != 4 or not cv2.isContourConvex(polygon):
            reject('not_four_corners', contour, vertex_count=len(polygon))
            continue
        corners = order_corners(polygon.reshape(4, 2) / scale)
        sides = np.linalg.norm(corners - np.roll(corners, -1, axis=0), axis=1)
        if sides.min() < 45 or sides.max() / sides.min() > 4:
            reject('side_lengths', contour, side_lengths=sides.tolist())
            continue
        # Boards cropped by the camera cannot provide four reliable corners.
        # Exact board-only images are supported with --board-image instead.
        if (corners[:, 0].min() < 1 or corners[:, 1].min() < 1
                or corners[:, 0].max() >= width - 2
                or corners[:, 1].max() >= height - 2):
            reject('touches_frame_border', contour)
            continue
        candidates.append(corners)
    return candidates


def rectify(image, corners):
    points = order_corners(corners)
    sides = np.linalg.norm(points - np.roll(points, -1, axis=0), axis=1)
    # Make the shorter board dimension horizontal, independently of rotation.
    if sides[0] + sides[2] > sides[1] + sides[3]:
        points = np.roll(points, -1, axis=0)
    target = np.float32([[0, 0], [SHORT_SIDE - 1, 0],
                         [SHORT_SIDE - 1, LONG_SIDE - 1], [0, LONG_SIDE - 1]])
    transform = cv2.getPerspectiveTransform(points, target)
    return cv2.warpPerspective(image, transform, (SHORT_SIDE, LONG_SIDE))


def marker(mask, trace=None):
    """Largest coloured marker, filling its white S/E lettering."""
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if trace is not None:
        trace.update(colored_pixels=int(np.count_nonzero(mask)),
                     min_area_px=SHORT_SIDE * LONG_SIDE * 0.0003,
                     largest_area_px=0.0)
    if not contours:
        return None
    contour = max(contours, key=cv2.contourArea)
    area = cv2.contourArea(contour)
    if trace is not None:
        trace['largest_area_px'] = float(area)
    if area < SHORT_SIDE * LONG_SIDE * 0.0003:
        return None
    return contour


def corridor_width(mask, trace=None):
    """Mode of horizontal/vertical white-run lengths, excluding board borders.

    Straight sections repeat the corridor width many times. Long runs through
    junctions and curved end caps do not dominate the narrow modal peak.
    """
    widths = []
    if trace is not None:
        trace['width_axes'] = []
    for axis, array in zip(('horizontal', 'vertical'), (mask, mask.T)):
        changes = np.diff(np.pad(array.astype(np.int8), ((0, 0), (1, 1))), axis=1)
        _, starts = np.where(changes == 1)
        _, ends = np.where(changes == -1)
        valid = (starts > 0) & (ends < array.shape[1])
        values = ends[valid] - starts[valid]
        values = values[(values >= 0.02 * SHORT_SIDE) & (values <= 0.12 * SHORT_SIDE)]
        stats = dict(axis=axis, run_count=int(values.size))
        if trace is not None:
            trace['width_axes'].append(stats)
        if values.size < 40:
            if trace is not None:
                trace['reason'] = 'too_few_white_runs'
            return None
        histogram = np.bincount(values, minlength=SHORT_SIDE)
        peak = int(np.argmax(np.convolve(histogram, np.ones(5), mode='same')))
        near = values[np.abs(values - peak) <= 2]
        stats.update(peak_px=peak, peak_support=float(len(near) / len(values)))
        if len(near) < 0.18 * len(values):
            if trace is not None:
                trace['reason'] = 'weak_width_peak'
            return None
        widths.append(float(np.median(near)))
        stats['width_px'] = widths[-1]
    # A square road cross-section should agree along both axes after rectifying.
    # This also rejects wrongly cropped boards and severe perspective distortion.
    if max(widths) / min(widths) > 1.12:
        if trace is not None:
            trace.update(reason='width_axes_disagree', axis_ratio=max(widths) / min(widths))
        return None
    return float(np.mean(widths))


def classify_board(board, trace=None):
    """Return a preset index, or None rather than forcing an uncertain label."""
    hsv, blue, red = marker_masks(board)
    def reject(reason):
        if trace is not None:
            trace.update(reason=reason, accepted=False)
        return None
    if trace is not None:
        trace.update(start_marker={}, goal_marker={})
    start = marker(blue, trace['start_marker'] if trace is not None else None)
    goal = marker(red, trace['goal_marker'] if trace is not None else None)
    if trace is not None:
        trace.update(start_found=start is not None, goal_found=goal is not None,
                     confidence=None)
    if start is None or goal is None:
        return reject('missing_start_or_goal')
    gray = cv2.cvtColor(board, cv2.COLOR_BGR2GRAY)
    threshold, _ = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY | cv2.THRESH_OTSU)
    white = (gray > max(100, threshold)) & (hsv[:, :, 1] < 90)
    coverage = float(white.mean())
    if trace is not None:
        trace.update(white_otsu_threshold=float(threshold),
                     white_value_threshold=float(max(100, threshold)), white_coverage=coverage)
    if not 0.04 < coverage < 0.65:
        return reject('white_coverage')
    # An intact outer black margin distinguishes a board from a white A4 sheet.
    border = np.r_[white[:5].ravel(), white[-5:].ravel(),
                   white[:, :5].ravel(), white[:, -5:].ravel()]
    if trace is not None:
        trace['border_white_fraction'] = float(border.mean())
    if border.mean() > 0.12:
        return reject('white_border')
    measured = corridor_width(white, trace)
    if measured is None:
        return reject(trace.get('reason', 'corridor_width') if trace is not None else 'corridor_width')
    # Generator: goal square side and start circle diameter are 1.5 * road width.
    # Cross-check rejects arbitrary black rectangles and many occluded/cropped maps.
    _, (gw, gh), _ = cv2.minAreaRect(goal)
    goal_width = (gw + gh) / 3.0
    start_width = 2.0 * np.sqrt(cv2.contourArea(start) / np.pi) / 1.5
    if trace is not None:
        trace.update(road_width_px=measured, normalized_road_width=measured / SHORT_SIDE,
                     goal_road_width_px=float(goal_width), start_road_width_px=float(start_width),
                     goal_width_error=float(abs(goal_width / measured - 1)),
                     start_width_error=float(abs(start_width / measured - 1)))
    if (abs(goal_width / measured - 1) > CLASSIFIER_SETTINGS['goal_width_error_max']
            or abs(start_width / measured - 1) > CLASSIFIER_SETTINGS['start_width_error_max']):
        return reject('marker_width_mismatch')
    ratio = measured / SHORT_SIDE
    errors = np.array([abs(ratio / (road / short) - 1)
                       for _, _, short, _, road in PRESETS])
    ranking = np.argsort(errors)
    best, second = map(int, ranking[:2])
    expected_px = PRESETS[best][4] / PRESETS[best][2] * SHORT_SIDE
    # A one-pixel boundary error is ~4% of a hard road but <2% for easy.
    # Keep the class-separation requirement: this is not permission to guess
    # between easy and medium when their observed road widths overlap.
    effective_error = max(0.0, errors[best]
                          - CLASSIFIER_SETTINGS['road_width_uncertainty_px'] / expected_px)
    if trace is not None:
        trace.update(relative_errors={p[0]: float(e) for p, e in zip(PRESETS, errors)},
                     best_match=PRESETS[best][0], best_error=float(errors[best]),
                     effective_best_error=float(effective_error),
                     separation=float(errors[second] - errors[best]),
                     confidence=float(np.clip(1 - effective_error / 0.10, 0, 1)))
    if effective_error > 0.10 or errors[second] - errors[best] < 0.045:
        return reject('preset_error' if effective_error > 0.10 else 'ambiguous_difficulty')
    if trace is not None:
        trace.update(accepted=True, reason='accepted')
    return best


def detect(image, min_area_ratio=0.015, board_image=False, trace=None):
    """All accepted boards, sorted easy/medium/hard then left-to-right.

    corners are ORIGINAL image coordinates, clockwise TL/TR/BR/BL. Unknown
    candidates are omitted. No filenames or reference-map answers are consulted.
    """
    if image is None or image.ndim != 3 or min(image.shape[:2]) < 45:
        raise ValueError('输入必须是有效的 BGR 彩色图像，短边至少 45 像素')
    if trace is not None:
        trace.update(candidate_search={}, boards=[])
    if board_image:
        h, w = image.shape[:2]
        candidates = [np.float32([[0, 0], [w - 1, 0], [w - 1, h - 1], [0, h - 1]])]
    else:
        candidates = board_candidates(image, min_area_ratio,
                                      trace['candidate_search'] if trace is not None else None)
    accepted = []
    for corners in sorted(candidates, key=cv2.contourArea, reverse=True):
        record = None
        if trace is not None:
            record = dict(id=len(trace['boards']), corners=np.rint(corners).astype(int).tolist())
            trace['boards'].append(record)
        level = classify_board(rectify(image, corners), record)
        if level is None:
            continue
        # Suppress nested/duplicate contour detections of the same board.
        area = cv2.contourArea(corners)
        duplicate = False
        for _, previous in accepted:
            overlap, _ = cv2.intersectConvexConvex(corners, previous)
            if overlap > 0.65 * min(area, cv2.contourArea(previous)):
                duplicate = True
                if record is not None:
                    record.update(accepted=False, reason='duplicate')
                break
        if not duplicate:
            accepted.append((level, corners))
    accepted.sort(key=lambda item: (item[0], float(item[1][:, 0].mean()),
                                    float(item[1][:, 1].mean())))
    return [{'difficulty': PRESETS[level][0], 'label': PRESETS[level][1],
             'corners': np.rint(corners).astype(int).tolist()}
            for level, corners in accepted]


def main():
    parser = argparse.ArgumentParser(description='识别全部迷宫难度和四角坐标；只在终端发布 JSON，不开窗口')
    source = parser.add_mutually_exclusive_group()
    source.add_argument('--image', type=Path, help='识别一张图片并退出')
    source.add_argument('--device', default=USB_CAMERA, help='USB 摄像头路径或编号，默认使用已确认的 USB 相机')
    parser.add_argument('--once', action='store_true', help='相机只发布一帧，随后退出')
    parser.add_argument('--interval', type=float, default=1.0, help='相机发布间隔（秒），默认 1')
    parser.add_argument('--width', type=int, default=1280)
    parser.add_argument('--height', type=int, default=960)
    parser.add_argument('--min-area-ratio', type=float, default=0.015, help='单块迷宫至少占整帧的面积比例')
    parser.add_argument('--board-image', action='store_true', help='仅用于 --image：图片恰好是完整黑色迷宫区域，无白边')
    args = parser.parse_args()
    if (not np.isfinite(args.interval) or args.interval <= 0
            or not 0 < args.min_area_ratio < 1 or min(args.width, args.height) < 45):
        parser.error('间隔必须为正数，尺寸至少 45，面积比例必须在 0 与 1 之间')
    if args.board_image and args.image is None:
        parser.error('--board-image 只能和 --image 一起使用')

    def publish(frame):
        result = detect(frame, args.min_area_ratio, args.board_image)
        print(json.dumps(result, ensure_ascii=False), flush=True)

    cap = None
    try:
        if args.image is not None:
            frame = cv2.imread(str(args.image))
            if frame is None:
                raise ValueError(f'图片无法读取：{args.image}')
            publish(frame)
            return 0
        device = int(args.device) if args.device.isdecimal() else args.device
        cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
        if not cap.isOpened():
            raise RuntimeError(f'无法打开 {args.device}；关闭 VLC，并确认当前用户有 video 组权限')
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        print('正在读取相机；每行是一帧的结果，[] 表示没有确定识别的迷宫；Ctrl+C 退出。', file=sys.stderr)
        next_publish = time.monotonic() + 1.0
        while True:
            ok, frame = cap.read()
            if not ok:
                raise RuntimeError('摄像头读取失败，请检查连接或是否被其他程序占用')
            now = time.monotonic()
            if now < next_publish:
                continue  # Continuously drain camera buffers; never publish stale frames.
            publish(frame)
            if args.once:
                return 0
            next_publish = time.monotonic() + args.interval
    except KeyboardInterrupt:
        print('\n已停止。', file=sys.stderr)
        return 0
    except (ValueError, RuntimeError, cv2.error) as exc:
        print(f'错误：{exc}', file=sys.stderr)
        return 1
    finally:
        if cap is not None:
            cap.release()


if __name__ == '__main__':
    raise SystemExit(main())
