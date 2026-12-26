#!/usr/bin/env python3
"""Kiểm tra map và file trạm trong maps/ trước khi cho robot chạy (không cần ROS).

    python3 maps/kiem_tra.py                          # mọi map trong thuc_te/ và sim/
    python3 maps/kiem_tra.py <map.yaml> <tram.yaml>   # một cặp

Cần: pip install pyyaml pillow. Có lỗi thì thoát với mã 1.
"""

import math
import pathlib
import sys

import yaml
from PIL import Image

HERE = pathlib.Path(__file__).resolve().parent
FOLDERS = ('thuc_te', 'sim')
TEMPLATE = 'mau_tram.yaml'


def check_map(path):
    """-> (danh sách lỗi, map đã đọc hoặc None)"""
    try:
        info = yaml.safe_load(path.read_text(encoding='utf-8'))
        image, res, origin = info['image'], float(info['resolution']), info['origin']
        ox, oy, yaw = (float(v) for v in origin)
    except (yaml.YAMLError, KeyError, TypeError, ValueError) as exc:
        return [f'{path.name}: không phải file map của map_saver ({exc!r})'], None
    if pathlib.PurePath(image).name != image:
        return [f'{path.name}: dòng "image:" phải chỉ là tên file, đang là "{image}"'], None
    if not (path.parent / image).is_file():
        return [f'{path.name}: thiếu file ảnh {image}'], None
    try:
        img = Image.open(path.parent / image).convert('L')
    except OSError as exc:
        return [f'{image}: không mở được ảnh ({exc})'], None
    if res <= 0:
        return [f'{path.name}: resolution phải lớn hơn 0'], None
    return [], {'img': img, 'res': res, 'origin': (ox, oy, yaw),
                'negate': bool(info.get('negate', 0)),
                'occupied': float(info.get('occupied_thresh', 0.65))}


def cell(world, x, y):
    """Giá trị ô (0 đen .. 255 trắng) tại (x, y) mét, None khi nằm ngoài map."""
    ox, oy, yaw = world['origin']
    dx, dy = x - ox, y - oy
    u = (math.cos(yaw) * dx + math.sin(yaw) * dy) / world['res']
    v = (-math.sin(yaw) * dx + math.cos(yaw) * dy) / world['res']
    w, h = world['img'].size
    if not (0 <= u < w and 0 <= v < h):
        return None
    return world['img'].getpixel((int(u), h - 1 - int(v)))


def check_stations(path, world):
    """-> (lỗi, cảnh báo)"""
    try:
        items = yaml.safe_load(path.read_text(encoding='utf-8'))['destinations']
        ids = [str(i['id']).strip().upper() for i in items]
    except (yaml.YAMLError, KeyError, TypeError) as exc:
        return [f'{path.name}: không phải file trạm ({exc!r})'], []
    errors, warnings, marked = [], [], []
    for sid in sorted({s for s in ids if ids.count(s) > 1}):
        errors.append(f'{path.name}: trạm {sid} bị ghi hai lần')
    for sid, item in zip(ids, items):
        pose = item.get('pose')
        if not pose:
            warnings.append(f'{path.name}: trạm {sid} chưa có vị trí, robot không tới được')
            continue
        try:
            x, y = float(pose['x']), float(pose['y'])
            float(pose.get('yaw', 0.0))
        except (KeyError, TypeError, ValueError):
            errors.append(f'{path.name}: trạm {sid} có pose sai, cần x, y, yaw là số')
            continue
        marked.append(sid)
        value = cell(world, x, y)
        if value is None:
            errors.append(f'{path.name}: trạm {sid} ({x}, {y}) nằm ngoài map, '
                          'file trạm có đúng của map này không?')
            continue
        occupied = value / 255.0 if world['negate'] else (255 - value) / 255.0
        if occupied > world['occupied']:
            errors.append(f'{path.name}: trạm {sid} ({x}, {y}) nằm trên tường')
    if not marked and not errors:
        errors.append(f'{path.name}: chưa trạm nào có vị trí')
    if 'S' not in marked:
        warnings.append(f'{path.name}: chưa có trạm sạc S, robot không tự về dock được')
    return errors, warnings


def check_pair(map_path, stations_path):
    errors, world = check_map(map_path)
    warnings = []
    if not stations_path.is_file():
        errors.append(f'{map_path.name}: thiếu file trạm {stations_path.name}')
    elif world:
        errors_s, warnings = check_stations(stations_path, world)
        errors += errors_s
    return errors, warnings


def main(argv):
    if len(argv) == 2:
        pairs = [(pathlib.Path(argv[0]).expanduser(), pathlib.Path(argv[1]).expanduser())]
        extra = []
    elif not argv:
        files = [p for folder in FOLDERS for p in sorted((HERE / folder).glob('*.yaml'))
                 if not p.stem.endswith('_3d')]
        pairs = [(p, p.with_name(p.stem + '_tram.yaml')) for p in files
                 if not p.stem.endswith('_tram')]
        extra = [f'{p.name}: không có map {p.stem[:-5]}.yaml đi cùng' for p in files
                 if p.stem.endswith('_tram') and not p.with_name(p.stem[:-5] + '.yaml').is_file()]
        extra += [f'{p.name}: đặt vào maps/thuc_te hoặc maps/sim, không để ngay trong maps/'
                  for p in sorted(HERE.iterdir())
                  if p.suffix in ('.yaml', '.pgm') and p.name != TEMPLATE]
        names = [p.stem for p, _ in pairs]
        extra += [f'{n}: trùng tên giữa thuc_te và sim, đổi tên một map'
                  for n in sorted(set(names)) if names.count(n) > 1]
    else:
        print(__doc__)
        return 2
    failed = bool(extra)
    for text in extra:
        print('LỖI    ', text)
    for map_path, stations_path in pairs:
        errors, warnings = check_pair(map_path, stations_path)
        for text in errors:
            print('LỖI    ', text)
        for text in warnings:
            print('CHÚ Ý  ', text)
        if not errors:
            print(f'ĐẠT     {map_path.parent.name}/{map_path.name} + {stations_path.name}')
        failed |= bool(errors)
    if not pairs and not extra:
        print('maps/ chưa có map nào.')
    return int(failed)


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
