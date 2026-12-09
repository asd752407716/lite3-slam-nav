#!/usr/bin/env python3
"""从 rtabmap 数据库生成 2D 占据栅格（PGM + YAML + 彩色预览）。

改进点：用「垂直贯穿度」区分墙和家具。
  - 把 0.2~1.8m 分成 4 个高度层
  - 只有 >= MIN_LAYERS 层都有命中的格子才判定为墙
  - 桌子/柜子只占 1~2 层，会被过滤；墙贯穿所有层，保留

输出目录：~/lite3_ws/maps/
"""
import sqlite3
import zlib

import numpy as np

DB = '/home/sugar/.ros/rtabmap_3d.db'
OUT = '/home/sugar/lite3_ws/maps/lite3_grid'

RES = 0.05                 # 栅格分辨率（米）
LAYERS = [(0.20, 0.50),    # 高度分层（米）
          (0.60, 0.90),
          (1.00, 1.30),
          (1.40, 1.80)]
MIN_LAYERS = 3             # 至少几层有命中才判定为墙
MIN_HITS = 2               # 单层内至少命中几次（过滤噪声）
RAY_SAMPLE = 250           # 每帧射线抽样数
RAY_STEPS = 24             # 每条射线采样点数

# 手动限定空间范围（米）：(xmin, ymin, xmax, ymax)
# None = 自动根据点云包围盒计算（会包含离群点，地图偏大）
# 例：BOUNDS = (-6, -6, 6, 6) 只保留 ±6 米范围
BOUNDS = None

print('读取数据库...')
conn = sqlite3.connect(DB)
cur = conn.cursor()
cur.execute(
    'SELECT n.pose, d.scan FROM Node n JOIN Data d ON n.id = d.id '
    'WHERE d.scan IS NOT NULL AND length(d.scan) > 100'
)
rows = cur.fetchall()
conn.close()
print(f'节点数: {len(rows)}')

# 先扫描一遍确定包围盒和所有点（保留各层的 XY 与 z）
occ_xy = []      # (N,3) -> x, y, z
free_all = []

for pose_blob, scan_blob in rows:
    if not pose_blob or not scan_blob:
        continue
    try:
        raw = zlib.decompress(scan_blob)
    except Exception:
        continue
    if len(raw) == 0 or len(raw) % 16 != 0:
        continue
    arr = np.frombuffer(raw, dtype='<f4').reshape(-1, 4)
    pts = arr[:, :3].astype(np.float32)
    pts = pts[np.any(pts != 0, axis=1)]
    if len(pts) == 0:
        continue

    T = np.frombuffer(pose_blob, dtype='<f4').reshape(3, 4)
    R, t = T[:, :3], T[:, 3]
    g = pts @ R.T + t

    z_lo = LAYERS[0][0]
    z_hi = LAYERS[-1][1]
    m = (g[:, 2] >= z_lo) & (g[:, 2] <= z_hi)
    gz = g[m]
    if len(gz) == 0:
        continue
    occ_xy.append(gz)

    # 射线追踪（用全部有效点，抽样以控制速度）
    origin = t[:2]
    if RAY_SAMPLE and len(gz) > RAY_SAMPLE:
        idx = np.random.choice(len(gz), RAY_SAMPLE, replace=False)
        sel = gz[idx, :2]
    else:
        sel = gz[:, :2]
    ts = np.linspace(0.15, 0.85, RAY_STEPS)
    seg = origin[None, :] + ts[:, None, None] * (sel[None, :, :] - origin[None, :])
    free_all.append(seg.reshape(-1, 2))

if not occ_xy:
    print('没有可用点云')
    raise SystemExit(1)

occ = np.vstack(occ_xy)         # (N,3)
free = np.vstack(free_all) if free_all else np.zeros((0, 2))
print(f'占用候选点: {len(occ)}   射线采样点: {len(free)}')

if BOUNDS is not None:
    bx0, by0, bx1, by1 = BOUNDS
    mo = ((occ[:, 0] >= bx0) & (occ[:, 0] <= bx1) &
          (occ[:, 1] >= by0) & (occ[:, 1] <= by1))
    occ = occ[mo]
    if len(free):
        mf = ((free[:, 0] >= bx0) & (free[:, 0] <= bx1) &
              (free[:, 1] >= by0) & (free[:, 1] <= by1))
        free = free[mf]
    xmin, ymin, xmax, ymax = bx0, by0, bx1, by1
    print(f'已按 BOUNDS 裁剪，剩余占用点: {len(occ)}')
else:
    # 自动用 1%~99% 分位数裁掉离群点（漂移帧）
    px0, px1 = np.percentile(occ[:, 0], [1, 99])
    py0, py1 = np.percentile(occ[:, 1], [1, 99])
    mo = ((occ[:, 0] >= px0) & (occ[:, 0] <= px1) &
          (occ[:, 1] >= py0) & (occ[:, 1] <= py1))
    occ = occ[mo]
    if len(free):
        mf = ((free[:, 0] >= px0) & (free[:, 0] <= px1) &
              (free[:, 1] >= py0) & (free[:, 1] <= py1))
        free = free[mf]
    print(f'自动裁剪离群点，剩余: {len(occ)}')
    xmin = occ[:, 0].min() - 0.5
    ymin = occ[:, 1].min() - 0.5
    xmax = occ[:, 0].max() + 0.5
    ymax = occ[:, 1].max() + 0.5
W = max(2, int((xmax - xmin) / RES) + 1)
H = max(2, int((ymax - ymin) / RES) + 1)
print(f'栅格尺寸: {W} x {H}  ({W*RES:.1f} x {H*RES:.1f} 米)')

def to_cells(xy):
    ix = ((xy[:, 0] - xmin) / RES).astype(np.int32).clip(0, W - 1)
    iy = ((xy[:, 1] - ymin) / RES).astype(np.int32).clip(0, H - 1)
    return iy, ix

# 分层统计
layer_grids = []
for (z0, z1) in LAYERS:
    m = (occ[:, 2] >= z0) & (occ[:, 2] < z1)
    grid = np.zeros((H, W), dtype=np.int32)
    if m.any():
        iy, ix = to_cells(occ[m][:, :2])
        np.add.at(grid, (iy, ix), 1)
    layer_grids.append((grid >= MIN_HITS))
    print(f'  层 {z0:.1f}-{z1:.1f}m: {m.sum()} 点, {(grid>=MIN_HITS).sum()} 格')

# 墙 = 至少 MIN_LAYERS 层命中
layer_count = np.sum([g.astype(np.int8) for g in layer_grids], axis=0)
wall_mask = layer_count >= MIN_LAYERS

# 空闲
free_grid = np.zeros((H, W), dtype=np.int32)
if len(free):
    fy, fx = to_cells(free)
    np.add.at(free_grid, (fy, fx), 1)

# PGM：205=未知 254=空闲 0=占用
pgm = np.full((H, W), 205, dtype=np.uint8)
pgm[(free_grid > 0) & ~wall_mask] = 254
pgm[wall_mask] = 0
pgm_out = np.flipud(pgm)

with open(f'{OUT}.pgm', 'wb') as f:
    f.write(f'P5\n{W} {H}\n255\n'.encode('ascii'))
    f.write(pgm_out.tobytes())

with open(f'{OUT}.yaml', 'w') as f:
    f.write(
        f'image: {OUT.split("/")[-1]}.pgm\n'
        f'resolution: {RES}\n'
        f'origin: [{xmin:.3f}, {ymin:.3f}, 0.0]\n'
        'negate: 0\n'
        'occupied_thresh: 0.65\n'
        'free_thresh: 0.196\n'
    )

rgb = np.zeros((H, W, 3), dtype=np.uint8)
rgb[:] = (128, 128, 128)
rgb[(free_grid > 0) & ~wall_mask] = (70, 130, 220)
rgb[wall_mask] = (220, 60, 60)
try:
    from PIL import Image
    Image.fromarray(np.flipud(rgb)).resize(
        (W * 3, H * 3), Image.NEAREST
    ).save(f'{OUT}_preview.png')
    print(f'预览图: {OUT}_preview.png')
except ImportError:
    pass

print(f'墙格: {wall_mask.sum()}  空闲格: {((free_grid>0)&~wall_mask).sum()}  总格: {W*H}')
print(f'SAVED {OUT}.pgm / {OUT}.yaml')
