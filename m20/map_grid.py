"""Shared, deterministic decoding and identity for a single occupancy grid."""
import base64
import hashlib
import json
import math
import re

MAX_BYTES = 12_000_000
MAX_PIXELS = 4_000_000
_SCALAR = re.compile(r'[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)(?:[eE][+-]?[0-9]+)?')
_DEFAULTS = dict(resolution=.1, origin=[0., 0., 0.], negate=0,
                 free_thresh=.196, occupied_thresh=.65)


def _number(value, field):
    if isinstance(value, str) and not _SCALAR.fullmatch(value.strip()):
        raise ValueError('地图参数 %s 需要完整数值' % field)
    if isinstance(value, bool) or not isinstance(value, (int, float, str)):
        raise ValueError('地图参数 %s 需要数值' % field)
    try:
        number = float(value)
    except (ValueError, OverflowError):
        raise ValueError('地图参数 %s 数值无效' % field) from None
    if not math.isfinite(number):
        raise ValueError('地图参数 %s 必须为有限数值' % field)
    return number or 0.


def grid_parameters(mapping, *, require_geometry=False):
    """Optional ROS map occupancy fields default only if absent, never if malformed."""
    if not isinstance(mapping, dict):
        raise ValueError('栅格参数需为对象')
    if require_geometry and ('resolution' not in mapping or 'origin' not in mapping):
        raise ValueError('地图配置缺少分辨率或原点')
    origin = mapping.get('origin', _DEFAULTS['origin'])
    if not isinstance(origin, (list, tuple)) or len(origin) != 3:
        raise ValueError('地图原点需要 [x,y,yaw]')
    origin = [_number(v, 'origin') for v in origin]
    if abs(origin[2]) > 1e-6 or max(map(abs, origin[:2])) > 1e5:
        raise ValueError('地图原点无效，仅支持原点 yaw 为 0 的地图')
    opts = {k: _number(mapping.get(k, default), k) for k, default in _DEFAULTS.items() if k != 'origin'}
    if not .001 <= opts['resolution'] <= 1:
        raise ValueError('地图分辨率须在 0.001 到 1 米之间')
    if opts['negate'] not in (0, 1) or not 0 <= opts['free_thresh'] < opts['occupied_thresh'] <= 1:
        raise ValueError('栅格要求 negate 为 0 或 1，且 0 ≤ free_thresh < occupied_thresh ≤ 1')
    return dict(opts, negate=int(opts['negate']), origin=origin)


def parse_grid_yaml(text):
    """Read the flat DRMap YAML subset, consuming each recognized value fully."""
    values = {}
    for line in text.splitlines():
        line = re.split(r'(?:^|\s)#', line, maxsplit=1)[0].strip()
        if not line or line in ('---', '...'):
            continue
        key, sep, value = line.partition(':')
        key = key.strip()
        if key not in _DEFAULTS:
            if any(line.startswith(k+' ') for k in _DEFAULTS):
                raise ValueError('地图配置格式无效')
            continue
        if not sep or key in values:
            raise ValueError('地图配置字段缺失或重复：'+key)
        value = value.strip()
        if key == 'origin':
            if not value.startswith('[') or not value.endswith(']'):
                raise ValueError('地图原点需要 [x,y,yaw]')
            value = value[1:-1].split(',')
        values[key] = value
    return grid_parameters(values, require_geometry=True)


def pgm_pixels(raw, *, max_pixels=MAX_PIXELS, max_bytes=MAX_BYTES):
    """Read P5/P2 without stripping whitespace-valued pixels from binary maps."""
    if len(raw) > max_bytes:
        raise ValueError('地图文件不能超过 %d MB' % (max_bytes//1_000_000))
    tokens = re.finditer(rb'#[^\r\n]*|[^\s#]+', raw)
    header = []
    for token in tokens:
        if token[0].startswith(b'#'):
            continue
        header.append(token[0])
        if len(header) == 4:
            end = token.end()
            break
    if (len(header) != 4 or header[0] not in (b'P5', b'P2')
            or any(len(v) > 10 or not v.isdigit() for v in header[1:])):
        raise ValueError('无效的 PGM P5/P2 栅格地图')
    w, h, peak = map(int, header[1:])
    if not w or not h or w*h > max_pixels or not 1 <= peak <= 255:
        raise ValueError('地图尺寸或灰度范围不支持（最多 %d 万像素，8 位灰度）' % (max_pixels//10000))
    if header[0] == b'P5':
        if raw[end:end+1] not in [b' ', b'\t', b'\r', b'\n']:
            raise ValueError('PGM 缺少数据分隔符')
        pixels = raw[end+(2 if raw[end:end+2] == b'\r\n' else 1):]
    else:
        values = bytearray()
        for token in tokens:
            if token[0].startswith(b'#'):
                continue
            if not token[0].isdigit() or len(token[0]) > 10 or int(token[0]) > peak:
                raise ValueError('PGM 灰度值无效')
            values.append(int(token[0]))
            if len(values) > w*h:
                raise ValueError('PGM 像素数量不匹配')
        pixels = bytes(values)
    if len(pixels) != w*h:
        raise ValueError('PGM 像素数量与宽高不匹配')
    if peak != 255:
        if max(pixels) > peak:
            raise ValueError('PGM 灰度值无效')
        pixels = bytes(round(v/peak*255) for v in pixels)
    return w, h, pixels


def occupancy(pixels, width, height, negate):
    """Compute the occupied fraction with one division, including exact thresholds."""
    import numpy as np
    levels = np.frombuffer(pixels, np.uint8).reshape(height, width)
    return (levels if negate else 255-levels)/255.


def grid_id(value):
    if type(value) is not int or not 0 <= value <= 999:
        raise ValueError('栅格编号无效')
    return value


def grid_files(folder, number):
    grid_id(number)
    stem = 'occ_grid' + ('_'+str(number) if number else '')
    if number == 0 and not (folder/(stem+'.pgm')).is_file():
        stem = 'occ_grid_0'
    return folder/(stem+'.pgm'), folder/(stem+'.yaml')


def read_grid_source(folder, number=0, *, fusion=False):
    pgm, yaml = grid_files(folder, number)
    limit = 48_000_000 if fusion else MAX_BYTES
    try:
        if not pgm.is_file() or not yaml.is_file():
            raise ValueError('地图缺少 %d 号栅格的 PGM 或 YAML 文件' % number)
        if any(folder.resolve() not in path.resolve().parents for path in (pgm, yaml)):
            raise ValueError('栅格文件引用了地图目录以外的内容')
        if pgm.stat().st_size > limit or yaml.stat().st_size > 1_000_000:
            raise ValueError('栅格文件过大，PGM 上限为 %d MB' % (limit//1_000_000))
        config = yaml.read_bytes()
        options = parse_grid_yaml(config.decode('utf-8-sig'))
        raw = pgm.read_bytes()
        pixels = pgm_pixels(raw, max_pixels=16_000_000 if fusion else MAX_PIXELS, max_bytes=limit)
    except (OSError, UnicodeError) as error:
        raise ValueError('无法读取栅格文件，请检查 PGM 和 YAML 配置') from error
    return raw, config, options, pixels, pgm.stem


def grid_fingerprint(meta, raw, *, dimensions=None):
    """Bind coordinates and occupancy content, never display names or addresses."""
    if dimensions is None:
        dimensions = pgm_pixels(raw)[:2]
    w, h = dimensions
    if meta.get('width', w) != w or meta.get('height', h) != h:
        raise ValueError('栅格尺寸与地图缓存不一致，请重新同步')
    evidence = dict(grid_parameters(meta, require_geometry=True),
                    name=meta.get('robot_map_name', ''), grid_id=grid_id(meta.get('grid_id', 0)),
                    width=w, height=h, pgm_sha256=hashlib.sha256(raw).hexdigest(),
                    mapping_sha256=meta.get('mapping_sha256'))
    return hashlib.sha256(json.dumps(evidence, sort_keys=True, separators=(',', ':')).encode()).hexdigest()


def read_navigation_grid(folder, number):
    raw, config, options, (w, h, _), _ = read_grid_source(folder, number)
    row = dict(options, robot_map_name=folder.name, grid_id=number, width=w, height=h,
               yaml_sha256=hashlib.sha256(config).hexdigest())
    mapping = folder/'occ_grid_id_map.toml'
    if mapping.is_file():
        if folder.resolve() not in mapping.resolve().parents:
            raise ValueError('栅格映射引用了地图目录以外的内容')
        if mapping.stat().st_size > 1_000_000:
            raise ValueError('栅格编号映射文件过大')
        row['mapping_sha256'] = hashlib.sha256(mapping.read_bytes()).hexdigest()
    row['fingerprint'] = grid_fingerprint(row, raw, dimensions=(w, h))
    return row, raw


def decode_navigation_grid(row, name, number):
    if (not isinstance(row, dict) or not row.get('robot_map_name')
            or name not in (None, 'active', row['robot_map_name'])
            or grid_id(number) != grid_id(row.get('grid_id'))
            or type(row.get('active')) is not bool):
        raise ValueError('返回地图或栅格与同步请求不一致，请重新同步')
    try:
        raw = base64.b64decode(row['pgm'], validate=True)
    except (ValueError, TypeError, KeyError):
        raise ValueError('PGM 文件编码无效') from None
    params = grid_parameters(row, require_geometry=True)
    fingerprint = grid_fingerprint(row, raw)
    if 'fingerprint' in row and row['fingerprint'] != fingerprint:
        raise ValueError('地图内容与返回指纹不一致，请同步地图后重新选点')
    return dict(row, **params, fingerprint=fingerprint)


def axis_cell(value, origin, res, count):
    # Cancellation when subtracting a negative origin can round an interior
    # coordinate up to count. Points outside stay outside for footprint tests.
    cell = math.floor((value-origin)/res)
    if cell >= count-1:
        if value >= origin+count*res:
            return max(count, cell)
        return count-1
    return cell


def grid_cell(map_, x, y):
    """The upper edge is exclusive, including when subtraction rounds up."""
    x0, y0, _ = map_['origin']
    w, h, res = map_['width'], map_['height'], map_['resolution']
    if not (x0 <= x < x0+w*res and y0 <= y < y0+h*res):
        raise ValueError('航点必须位于当前地图范围内')
    return axis_cell(x, x0, res, w), axis_cell(y, y0, res, h)
