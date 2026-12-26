/* scene3d.js —— 极简软件 3D：4x4 变换 + 透视投影 + 画家算法填色。
 * 为什么不用 Three.js：演示要能双击 index.html 直接打开评审，不能依赖 CDN 或本地服务器。
 * 场景规模很小（约 900 个四边形），Canvas2D 完全够用，且不引入任何构建步骤。 */
(function (root) {
  'use strict';

  // ---------------------------------------------------------------- 矩阵
  const M4 = {
    id: () => [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1],
    mul(a, b) {
      const o = new Array(16);
      for (let i = 0; i < 4; i++) {
        for (let j = 0; j < 4; j++) {
          o[i * 4 + j] = a[i * 4] * b[j] + a[i * 4 + 1] * b[4 + j] +
            a[i * 4 + 2] * b[8 + j] + a[i * 4 + 3] * b[12 + j];
        }
      }
      return o;
    },
    T(x, y, z) { const m = M4.id(); m[3] = x; m[7] = y; m[11] = z; return m; },
    Rx(t) { const c = Math.cos(t), s = Math.sin(t); return [1, 0, 0, 0, 0, c, -s, 0, 0, s, c, 0, 0, 0, 0, 1]; },
    Ry(t) { const c = Math.cos(t), s = Math.sin(t); return [c, 0, s, 0, 0, 1, 0, 0, -s, 0, c, 0, 0, 0, 0, 1]; },
    Rz(t) { const c = Math.cos(t), s = Math.sin(t); return [c, -s, 0, 0, s, c, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]; },
    S(x, y, z) { const m = M4.id(); m[0] = x; m[5] = y; m[10] = z; return m; },
    apply(m, p) {
      return [
        m[0] * p[0] + m[1] * p[1] + m[2] * p[2] + m[3],
        m[4] * p[0] + m[5] * p[1] + m[6] * p[2] + m[7],
        m[8] * p[0] + m[9] * p[1] + m[10] * p[2] + m[11],
      ];
    },
    dir(m, p) {
      return [
        m[0] * p[0] + m[1] * p[1] + m[2] * p[2],
        m[4] * p[0] + m[5] * p[1] + m[6] * p[2],
        m[8] * p[0] + m[9] * p[1] + m[10] * p[2],
      ];
    },
  };

  const V = {
    sub: (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]],
    cross: (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]],
    norm(a) { const l = Math.hypot(a[0], a[1], a[2]) || 1; return [a[0] / l, a[1] / l, a[2] / l]; },
    dot: (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2],
    add: (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]],
    scale: (a, s) => [a[0] * s, a[1] * s, a[2] * s],
  };

  // ---------------------------------------------------------------- 相机
  function camera(eye, target, fovDeg) {
    const f = V.norm(V.sub(target, eye));
    const r = V.norm(V.cross(f, [0, 0, 1]));
    const u = V.cross(r, f);
    return { eye, r, u, f, focal: 1 / Math.tan((fovDeg * Math.PI / 180) / 2) };
  }

  function project(cam, p) {
    const d = V.sub(p, cam.eye);
    const cx = V.dot(d, cam.r);
    const cy = V.dot(d, cam.u);
    const cz = V.dot(d, cam.f);
    if (cz < 0.02) return null;
    return [cx / cz, cy / cz, cz];
  }

  // ---------------------------------------------------------------- 网格
  function ellipsoid(rx, ry, rz, seg = 12, rings = 8) {
    const verts = [];
    for (let i = 0; i <= rings; i++) {
      const v = i / rings, phi = v * Math.PI;
      for (let j = 0; j <= seg; j++) {
        const u = j / seg, th = u * Math.PI * 2;
        verts.push([rx * Math.sin(phi) * Math.cos(th), ry * Math.sin(phi) * Math.sin(th), -rz * Math.cos(phi)]);
      }
    }
    const faces = [];
    for (let i = 0; i < rings; i++) {
      for (let j = 0; j < seg; j++) {
        const a = i * (seg + 1) + j, b = a + 1, c = a + seg + 2, d = a + seg + 1;
        faces.push([a, b, c, d]);
      }
    }
    return { verts, faces };
  }

  function box(w, d, h) {
    const x = w / 2, y = d / 2;
    const verts = [[-x, -y, 0], [x, -y, 0], [x, y, 0], [-x, y, 0],
      [-x, -y, h], [x, -y, h], [x, y, h], [-x, y, h]];
    const faces = [[0, 1, 2, 3], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]];
    return { verts, faces };
  }

  function cylinder(rTop, rBot, h, seg = 24) {
    const verts = [], faces = [];
    for (let j = 0; j < seg; j++) {
      const th = j / seg * Math.PI * 2;
      verts.push([rBot * Math.cos(th), rBot * Math.sin(th), 0]);
    }
    for (let j = 0; j < seg; j++) {
      const th = j / seg * Math.PI * 2;
      verts.push([rTop * Math.cos(th), rTop * Math.sin(th), h]);
    }
    for (let j = 0; j < seg; j++) {
      const a = j, b = (j + 1) % seg, c = seg + b, d = seg + j;
      faces.push([a, b, c, d]);
    }
    faces.push([...Array.from({ length: seg }, (_, j) => seg + j)]);
    faces.push([...Array.from({ length: seg }, (_, j) => seg - 1 - j)]);
    return { verts, faces };
  }

  // ---------------------------------------------------------------- 场景收集
  function createScene() { return { faces: [], lines: [] }; }

  function addMesh(scene, mesh, mat, color, opts = {}) {
    const wv = mesh.verts.map((p) => M4.apply(mat, p));
    for (const f of mesh.faces) {
      const pts = f.map((i) => wv[i]);
      // 世界法线（用前三点），用于背面剔除与光照
      const n = V.norm(V.cross(V.sub(pts[1], pts[0]), V.sub(pts[2], pts[0])));
      scene.faces.push({ pts, n, color, alpha: opts.alpha ?? 1, stroke: opts.stroke ?? null });
    }
    return wv;
  }

  function addLine(scene, a, b, color, width = 1) {
    scene.lines.push({ a, b, color, width });
  }

  // ---------------------------------------------------------------- 光照 + 绘制
  const LIGHT1 = V.norm([-0.45, -0.75, 0.62]);
  const LIGHT2 = V.norm([0.6, -0.2, 0.35]);

  function shade(color, n, cam) {
    const viewDir = V.scale(cam.f, -1);
    const d = Math.max(0, V.dot(n, LIGHT1)) * 0.72 + Math.max(0, V.dot(n, LIGHT2)) * 0.22;
    const ambient = 0.26;
    // 轻微的边缘光，让圆柱不糊成一片
    const rim = Math.pow(1 - Math.abs(V.dot(n, viewDir)), 3) * 0.18;
    const k = Math.min(1.25, ambient + d + rim);
    return `rgb(${Math.min(255, color[0] * k) | 0},${Math.min(255, color[1] * k) | 0},${Math.min(255, color[2] * k) | 0})`;
  }

  function render(ctx, scene, cam, w, h) {
    const cx = w / 2, cy = h * 0.54;
    const scale = Math.min(w, h) * 0.5 * cam.focal;

    ctx.clearRect(0, 0, w, h);

    // 地面网格
    ctx.save();
    ctx.lineWidth = 1;
    for (const ln of scene.lines) {
      const a = project(cam, ln.a), b = project(cam, ln.b);
      if (!a || !b) continue;
      ctx.strokeStyle = ln.color;
      ctx.beginPath();
      ctx.moveTo(cx + a[0] * scale, cy - a[1] * scale);
      ctx.lineTo(cx + b[0] * scale, cy - b[1] * scale);
      ctx.stroke();
    }
    ctx.restore();

    // 面：按相机深度从远到近
    const drawable = [];
    for (const fc of scene.faces) {
      const proj = [];
      let ok = true, zsum = 0;
      for (const p of fc.pts) {
        const q = project(cam, p);
        if (!q) { ok = false; break; }
        proj.push(q);
        zsum += q[2];
      }
      if (!ok) continue;
      // 背面剔除：法线朝外才画（线条保持正面可见）
      const center = fc.pts.reduce((a, p) => V.add(a, p), [0, 0, 0]).map((v) => v / fc.pts.length);
      if (V.dot(fc.n, V.sub(cam.eye, center)) <= 0) continue;
      drawable.push({ proj, z: zsum / proj.length, color: fc.color, n: fc.n, alpha: fc.alpha, stroke: fc.stroke });
    }
    drawable.sort((a, b) => b.z - a.z);

    for (const fc of drawable) {
      ctx.beginPath();
      const p0 = fc.proj[0];
      ctx.moveTo(cx + p0[0] * scale, cy - p0[1] * scale);
      for (let i = 1; i < fc.proj.length; i++) {
        const p = fc.proj[i];
        ctx.lineTo(cx + p[0] * scale, cy - p[1] * scale);
      }
      ctx.closePath();
      ctx.globalAlpha = fc.alpha;
      ctx.fillStyle = shade(fc.color, fc.n, cam);
      ctx.fill();
      ctx.globalAlpha = 1;
    }
  }

  root.FD3D = { M4, V, camera, project, ellipsoid, box, cylinder, createScene, addMesh, addLine, render };
})(typeof self !== 'undefined' ? self : this);
