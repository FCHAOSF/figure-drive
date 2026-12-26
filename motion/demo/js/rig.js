/* rig.js —— 05 两轴机架 + 手办的几何与装配。
 *
 * 坐标约定（与 config/axes.json 一致）：
 *   x 右、y 前（远离镜头）、z 上；手办默认面朝 -y（即面向评审者）。
 *   yaw 绕 +z（俯视逆时针为正），pitch 绕 +x（正值 = 前倾，倒向评审者）。
 *
 * 手办本体只有『一种静止姿势』——05 不驱动手办关节，姿势由人手摆好。
 * 演示里不同预设换的是静止姿势，用来证明同一套两轴动作可以跨姿势复用。
 */
(function (root) {
  'use strict';
  const { M4, ellipsoid, box, cylinder, addMesh, addLine } = root.FD3D;

  const COL = {
    base: [206, 214, 223],
    baseDark: [120, 130, 143],
    fork: [176, 186, 198],
    plate: [150, 160, 172],
    motor: [70, 78, 90],
    accent: [232, 142, 74],
    wood: [204, 158, 99],
    woodDark: [176, 132, 78],
    face: [226, 190, 146],
  };

  const PLATE_Z = 0.082;   // 托板台面高度（俯仰轴就在这个平面上）

  /** 手办：参数化人偶，尺寸只由 H（身高）决定。 */
  function buildFigure(scene, matBaseRaw, H, pose, opt = {}) {
    // 造形比例按 0.92 写，整体乘 1.075 使头顶正好到 H，脚底正好在 0
    const matBase = M4.mul(matBaseRaw, M4.S(1.075, 1.075, 1.075));
    const R = (v) => v * H;
    const bend = (pose.spine_bend || 0) * Math.PI / 180 + (opt.leanX || 0);
    const twist = (pose.spine_twist || 0) * Math.PI / 180;
    const headPitch = (pose.head_pitch || 0) * Math.PI / 180;
    const headRoll = (pose.head_roll || 0) * Math.PI / 180;

    const pelvis = M4.mul(matBase, M4.T(0, 0, R(0.50)));
    // 骨盘
    addMesh(scene, ellipsoid(R(0.058), R(0.040), R(0.045)), pelvis, COL.woodDark);

    const spine = M4.mul(pelvis, M4.mul(M4.Rz(twist), M4.Rx(bend)));
    // 躯干
    addMesh(scene, ellipsoid(R(0.072), R(0.044), R(0.105)), M4.mul(spine, M4.T(0, 0, R(0.155))), COL.woodDark);
    // 肩带
    addMesh(scene, ellipsoid(R(0.082), R(0.040), R(0.035)), M4.mul(spine, M4.T(0, 0, R(0.245))), COL.wood);

    const head = M4.mul(spine, M4.mul(M4.T(0, 0, R(0.325)), M4.mul(M4.Rz(headRoll), M4.Rx(headPitch))));
    addMesh(scene, ellipsoid(R(0.020), R(0.020), R(0.026)), M4.mul(spine, M4.T(0, 0, R(0.295))), COL.wood); // 颈
    addMesh(scene, ellipsoid(R(0.060), R(0.056), R(0.072)), M4.mul(head, M4.T(0, 0, R(0.055))), COL.face);
    // 面部朝向标记（让评审一眼看出『正面』）
    addMesh(scene, box(R(0.052), R(0.012), R(0.016)), M4.mul(head, M4.T(0, -R(0.048), R(0.062))), [90, 78, 70]);

    // ---- 手臂 ----
    const armDef = [
      { key: 'l', sx: 1, sh: pose.l_shoulder, el: pose.l_elbow },
      { key: 'r', sx: -1, sh: pose.r_shoulder, el: pose.r_elbow },
    ];
    for (const a of armDef) {
      const sh = a.sh || [0, 0];
      const jm = M4.mul(spine, M4.mul(M4.T(a.sx * R(0.082), 0, R(0.238)),
        M4.mul(M4.Ry((sh[1] || 0) * Math.PI / 180), M4.Rx((sh[0] || 0) * Math.PI / 180))));
      addMesh(scene, ellipsoid(R(0.0175), R(0.0175), R(0.078)), M4.mul(jm, M4.T(0, 0, R(-0.075))), COL.wood);
      const elbow = M4.mul(jm, M4.mul(M4.T(0, 0, R(-0.155)), M4.Rx(-(a.el || 0) * Math.PI / 180)));
      addMesh(scene, ellipsoid(R(0.015), R(0.015), R(0.073)), M4.mul(elbow, M4.T(0, 0, R(-0.072))), COL.wood);
      addMesh(scene, ellipsoid(R(0.017), R(0.019), R(0.021)), M4.mul(elbow, M4.T(0, 0, R(-0.150))), COL.face);
    }

    // ---- 腿 ----
    const legDef = [
      { sx: 1, hip: pose.l_hip, kn: pose.l_knee },
      { sx: -1, hip: pose.r_hip, kn: pose.r_knee },
    ];
    for (const l of legDef) {
      const THIGH = 0.255, SHIN = 0.245;   // 髋 0.50 - 大腿 - 小腿 = 0，脚正好落在托板台面
      const hip = M4.mul(matBase, M4.mul(M4.T(l.sx * R(0.044), 0, R(0.50)),
        M4.Rx(-(l.hip || 0) * Math.PI / 180)));
      addMesh(scene, ellipsoid(R(0.028), R(0.030), R(THIGH / 2)),
        M4.mul(hip, M4.T(0, 0, R(-THIGH / 2))), COL.wood);
      const knee = M4.mul(hip, M4.mul(M4.T(0, 0, R(-THIGH)), M4.Rx((l.kn || 0) * Math.PI / 180)));
      addMesh(scene, ellipsoid(R(0.023), R(0.025), R(SHIN / 2)),
        M4.mul(knee, M4.T(0, 0, R(-SHIN / 2))), COL.wood);
      // 脚：从脚踝向前伸出
      addMesh(scene, box(R(0.034), R(0.070), R(0.016)),
        M4.mul(knee, M4.T(-R(0.017), -R(0.046), R(-SHIN))), COL.woodDark);
    }
  }

  /** 机架：底座（不转）+ 偏航塔（转）+ 俯仰托板（再转）。 */
  function buildRig(scene, cfg) {
    const { yawDeg, pitchDeg, H, pose, profile, showEnvelope } = cfg;

    // 地面网格
    const gridColor = 'rgba(255,255,255,0.055)';
    for (let i = -6; i <= 6; i++) {
      const s = i * 0.05;
      addLine(scene, [-0.30, s, 0], [0.30, s, 0], gridColor);
      addLine(scene, [s, -0.30, 0], [s, 0.30, 0], gridColor);
    }

    // 影子：底座 + 手办在桌面上的暗影
    const shadowPts = [];
    for (let i = 0; i < 28; i++) {
      const th = i / 28 * Math.PI * 2;
      shadowPts.push([0.105 * Math.cos(th), 0.09 * Math.sin(th), 0.0005]);
    }
    scene.faces.push({ pts: shadowPts, n: [0, 0, 1], color: [0, 0, 0], alpha: 0.30, stroke: null });

    // 底板
    addMesh(scene, cylinder(0.056, 0.061, 0.010, 32), M4.T(0, 0, 0), COL.baseDark);
    // 底座主体（不随 yaw 转，作为视觉参考系）
    addMesh(scene, cylinder(0.040, 0.055, 0.016, 32), M4.T(0, 0, 0.010), COL.base);
    // 三个支脚
    for (let i = 0; i < 3; i++) {
      const th = i / 3 * Math.PI * 2 + 0.4;
      addMesh(scene, cylinder(0.006, 0.008, 0.010, 10),
        M4.T(0.064 * Math.cos(th), 0.064 * Math.sin(th), 0), COL.motor);
    }

    const yawM = M4.Rz(yawDeg * Math.PI / 180);
    const yawG = (x, y, z) => M4.mul(yawM, M4.T(x, y, z));

    // 转台
    addMesh(scene, cylinder(0.038, 0.040, 0.012, 32), yawG(0, 0, 0.026), COL.base);
    // 偏航刻度：让水平角度可读
    addMesh(scene, box(0.010, 0.014, 0.003), yawG(0, -0.034, 0.038), COL.accent);

    // 俯仰支承：中柱 + 两侧轴承座
    addMesh(scene, cylinder(0.022, 0.030, 0.028, 20), yawG(0, 0, 0.038), COL.fork);
    for (const sx of [-1, 1]) {
      addMesh(scene, cylinder(0.012, 0.012, 0.012, 14),
        M4.mul(yawM, M4.mul(M4.T(sx * 0.042, 0, PLATE_Z - 0.006), M4.Ry(Math.PI / 2))), COL.motor);
    }

    // ---- 俯仰组：托板 + 手办 ----
    const pitchM = M4.mul(yawM, M4.mul(M4.T(0, 0, PLATE_Z), M4.Rx(pitchDeg * Math.PI / 180)));

    // 托板：台面正好在 PLATE_Z，手办双脚落在台面上
    addMesh(scene, box(0.092, 0.064, 0.010), M4.mul(pitchM, M4.T(0, 0, -0.010)), COL.plate);
    // 托板前缘挡边（1/10 手办靠它防滑）
    addMesh(scene, box(0.092, 0.005, 0.007), M4.mul(pitchM, M4.T(0, -0.030, 0)), COL.accent);

    buildFigure(scene, M4.mul(pitchM, M4.T(0, 0, 0.0015)), H, pose, { leanX: cfg.leanX || 0 });

    // 俯仰包络扇面：直观显示 ±limit
    if (showEnvelope) {
      const lim = profile.limits.pitch_deg;
      for (const s of [-1, 1]) {
        const th = s * lim * Math.PI / 180;
        const tip = M4.apply(M4.mul(yawM, M4.mul(M4.Rx(th), M4.T(0, 0, 0.10))), [0, 0, PLATE_Z]);
        addLine(scene, M4.apply(yawM, [0, 0, PLATE_Z]), tip, 'rgba(232,142,74,0.55)');
      }
    }
  }

  root.FDRig = { buildRig, PLATE_Z, COL };
})(typeof self !== 'undefined' ? self : this);
