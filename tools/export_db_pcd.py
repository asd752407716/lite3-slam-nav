#!/usr/bin/env python3
"""从 rtabmap SQLite 数据库导出完整 3D 点云为 PCD。

数据库结构：
  Node.pose  : 12 个 float32 = 3x4 变换矩阵（行主序）
  Data.scan  : zlib 压缩，解压后每点 16 字节 (x, y, z, intensity) 四个 float32
"""
import sqlite3
import sys
import zlib

import numpy as np

DB = '/home/sugar/.ros/rtabmap_3d.db'
OUT = '/home/sugar/lite3_ws/maps/db_full_map.pcd'
VOXEL = 0.05  # 体素降采样边长（米）

db = sqlite3.connect(DB)
c = db.cursor()
c.execute(
    'SELECT n.pose, d.scan FROM Node n JOIN Data d ON n.id = d.id '
    'WHERE d.scan IS NOT NULL AND length(d.scan) > 100'
)
rows = c.fetchall()

all_pts = []
total = 0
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
    mask = np.any(pts != 0, axis=1)   # 去掉 (0,0,0) 填充点
    pts = pts[mask]
    if len(pts) == 0:
        continue
    T = np.frombuffer(pose_blob, dtype='<f4').reshape(3, 4)
    R = T[:, :3]
    t = T[:, 3]
    all_pts.append(pts @ R.T + t)     # 局部点云 → 全局坐标
    total += len(pts)

db.close()

if not all_pts:
    print('NO POINTS')
    sys.exit(1)

cloud = np.vstack(all_pts)
print(f'节点数: {len(rows)}  原始点数: {total}')

keys = np.floor(cloud / VOXEL).astype(np.int64)
_, idx = np.unique(keys, axis=0, return_index=True)
cloud = cloud[idx].astype('<f4')
print(f'体素 {VOXEL}m 降采样后: {len(cloud)} 点')

with open(OUT, 'wb') as f:
    header = (
        '# .PCD v0.7 - Point Cloud Data file format\n'
        'VERSION 0.7\n'
        'FIELDS x y z\n'
        'SIZE 4 4 4\n'
        'TYPE F F F\n'
        'COUNT 1 1 1\n'
        f'WIDTH {len(cloud)}\n'
        'HEIGHT 1\n'
        'VIEWPOINT 0 0 0 1 0 0 0\n'
        f'POINTS {len(cloud)}\n'
        'DATA binary\n'
    )
    f.write(header.encode('ascii'))
    f.write(cloud.tobytes())

print(f'SAVED {OUT}')
