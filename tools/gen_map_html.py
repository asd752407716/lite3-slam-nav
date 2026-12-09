#!/usr/bin/env python3
import json

pts = []
with open('/home/sugar/lite3_map.pcd') as f:
    data = False
    for line in f:
        if line.startswith('DATA'):
            data = True
            continue
        if data:
            parts = line.split()
            if len(parts) >= 3:
                pts.append([round(float(parts[0]), 3),
                            round(float(parts[1]), 3),
                            round(float(parts[2]), 3)])

html = f'''<!DOCTYPE html>
<html><head><meta charset="utf-8"><title>Lite3 3D Map</title>
<style>
html,body{{margin:0;height:100%;overflow:hidden;background:#0e1116;}}
#info{{position:absolute;top:10px;left:12px;color:#c8d0da;font:13px/1.6 monospace;z-index:10;}}
</style>
<script type="importmap">
{{"imports":{{
  "three":"https://cdn.jsdelivr.net/npm/three@0.160.0/build/three.module.js",
  "three/addons/":"https://cdn.jsdelivr.net/npm/three@0.160.0/examples/jsm/"
}}}}
</script>
</head><body>
<div id="info">点数: {len(pts)} &nbsp;|&nbsp; 左键旋转 · 右键平移 · 滚轮缩放</div>
<script type="module">
import * as THREE from 'three';
import {{ OrbitControls }} from 'three/addons/controls/OrbitControls.js';

const pts = {json.dumps(pts)};
const scene = new THREE.Scene();
scene.background = new THREE.Color(0x0e1116);

const camera = new THREE.PerspectiveCamera(60, innerWidth/innerHeight, 0.1, 5000);
const renderer = new THREE.WebGLRenderer({{antialias:true}});
renderer.setSize(innerWidth, innerHeight);
renderer.setPixelRatio(devicePixelRatio);
document.body.appendChild(renderer.domElement);

const geom = new THREE.BufferGeometry();
const pos = new Float32Array(pts.length*3);
const col = new Float32Array(pts.length*3);
let minZ=Infinity, maxZ=-Infinity;
for (const p of pts) {{ if(p[2]<minZ)minZ=p[2]; if(p[2]>maxZ)maxZ=p[2]; }}
for (let i=0;i<pts.length;i++) {{
  const p = pts[i];
  pos[i*3]=p[0]; pos[i*3+1]=p[1]; pos[i*3+2]=p[2];
  const t = (p[2]-minZ)/Math.max(0.001, maxZ-minZ);
  col[i*3]=1-t; col[i*3+1]=0.35+0.55*(1-Math.abs(t-0.5)*2); col[i*3+2]=t;
}}
geom.setAttribute('position', new THREE.BufferAttribute(pos,3));
geom.setAttribute('color', new THREE.BufferAttribute(col,3));
geom.computeBoundingSphere();

const mat = new THREE.PointsMaterial({{size:0.06, vertexColors:true, sizeAttenuation:true}});
scene.add(new THREE.Points(geom, mat));

const c = geom.boundingSphere.center;
const r = geom.boundingSphere.radius;
camera.position.set(c.x+r*1.2, c.y+r*0.8, c.z+r*1.2);
const controls = new OrbitControls(camera, renderer.domElement);
controls.target.copy(c);
controls.update();

addEventListener('resize', ()=>{{
  camera.aspect = innerWidth/innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(innerWidth, innerHeight);
}});
(function loop(){{ requestAnimationFrame(loop); controls.update(); renderer.render(scene,camera); }})();
</script></body></html>'''

with open('/home/sugar/lite3_map_view.html', 'w') as f:
    f.write(html)
print(f'written {len(pts)} points -> /home/sugar/lite3_map_view.html')
