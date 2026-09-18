/* ============================================================================
 * scene3d.js — 机巢 3D 演示飞行流程（three.js r149 · 本地内置，非 ES Module）
 *
 * 坐标约定（1 单位 = 1 m）
 *   X = 俯视图横向      Z = 俯视图纵向      Y = 高度
 *   机巢 4m×4m，中心 (0,0,0)：x∈[-2,2]，z∈[-2,2]
 *   门丝杠 M3（左门）  z = -1.45，沿 X   ┐ 两根平行，垂直于
 *   门丝杠 M2（右门）  z = +1.45，沿 X   ┘ 归中丝杠
 *   归中丝杠 M1        x =  0   ，沿 Z
 *   左舱盖 闭合时 x∈[-2, 0]，右舱盖 闭合时 x∈[0, 2]；开门 = 各自向外平移
 *   每扇舱盖由两根门丝杠上各 1 个螺母刚性连接（共 2 个螺母）
 *   推板 1 在 z<0 侧，推板 2 在 z>0 侧，向中心合拢夹紧无人机
 *
 * 联动规则（与固件语义严格一致，见 docs/归中自适应方案落地说明.md）
 *   门：pulse 0 = 门开到位（全开），pulse = end_pulse = 夹紧
 *       → 开度 openRatio = 1 - mm / rngmm（rngmm = 标定行程 mm）
 *   归中：pulse 0 = 左限位 = 推板张开位，推出（合拢）方向 mm 增大
 *        → 合拢比 pushRatio = mm / (rngmm || 1300)
 *   无人机不在本板遥测内 → 按状态机阶段模拟（可切换为独立演示自播放）
 * ==========================================================================*/
window.S3 = (function () {
'use strict';

/* ---------------- 固件状态码（与 index.html / SystemState_t 对齐） ---------------- */
const ST = { IDLE:0, HOMING:1, DOOR_OPENING:2, DOOR_OPEN_WAIT:3, HOME_CENTERING:4,
             HOME_ACK_WAIT:5, HOME_FAILED_WAIT:6, DOOR_CLOSING:7, FAULT:8, DEBUG:9 };
const ST_NAME = ['IDLE 待机','HOMING 回零','DOOR_OPENING 开门中','DOOR_OPEN_WAIT 门开等待',
                 'HOME_CENTERING 归中','HOME_ACK_WAIT 等待确认','HOME_FAILED_WAIT 归中失败',
                 'DOOR_CLOSING 关门中','FAULT 故障','DEBUG 调试'];
const FLOW_NAME = ['无', '降落', '起飞'];

/* ---------------- 几何常量 ---------------- */
const C = {
  SCREW_Z: 1.45,        /* 两根门丝杠距中心的 Z 偏置 */
  SCREW_Y: 0.13,        /* 丝杠中心离地高度 */
  DECK_Y: 0.30,         /* 透明玻璃底板「下表面」高度：把三根丝杠/螺母整个盖在板下 */
  DECK_T: 0.022,        /* 玻璃板厚度 */
  DECK_HALF: 2.00,      /* 玻璃板半边长（4m×4m，正好盖住工作区） */
  SLOT_PLATE: 0.11,     /* 归中推板驱动立柱的 Z 向行程槽半宽 */
  SLOT_LINK: 0.13,      /* 舱盖螺母立柱的 X 向行程槽半宽 */
  CANOPY_Y: 1.30,       /* 舱盖板高度（关闭时）：抬高，给玻璃板上的无人机留净空 */
  CANOPY_TRAVEL: 1.90,  /* 舱盖开门外移量 */
  PLATE_OPEN_Z: 1.95,   /* 推板完全张开时的 Z */
  PLATE_CLAMP_Z: 0.90,  /* 推板贴住无人机（桨叶/机臂外缘）时的 Z */
  PLATE_H: 0.56,        /* 推板高度 */
  UAV_GEAR: 0.425,      /* 无人机起落架底 → 机身中心 的距离（模型实测，勿改） */
  UAV_PAD_Y: 0,         /* 无人机落位后机身中心高度（下面按玻璃板面推导，勿手填） */
  UAV_HOVER_Y: 3.40,    /* 无人机悬停/升空高度（保证默认机位能拍进画面） */
  UAV_AWAY_X: 7.00,     /* 无人机飞离后的横向位置 */
  M1_NOMINAL_MM: 1300   /* 归中名义行程（未标定时的量程兜底） */
};
/* 推导量：玻璃板面（无人机就落在这个面上）→ 无人机机身中心高度 */
C.DECK_TOP = C.DECK_Y + C.DECK_T;
C.UAV_PAD_Y = C.DECK_TOP + C.UAV_GEAR;

/* ---------------- 工具 ---------------- */
const $id = (i) => document.getElementById(i);
const clamp = (v, a, b) => Math.min(Math.max(v, a), b);
const lerp = (a, b, t) => a + (b - a) * t;
const smooth = (t) => { t = clamp(t, 0, 1); return t * t * (3 - 2 * t); };
const M = (color, opt) => new THREE.MeshStandardMaterial(Object.assign(
  { color: color, metalness: 0.25, roughness: 0.55 }, opt || {}));

/* ---------------- 运行时状态 ---------------- */
let host = null, renderer = null, scene = null, camera = null, clock = null;
let groups = {}, parts = {}, labels = [], ready = false, failed = false;
let lastW = 0, lastH = 0;
/* 初始视觉：舱盖关闭 · 推板在张开位 · 无人机停在舱内充电位（未连串口时的安放假姿态） */
const vis = { door: 0, push: 0, uavX: 0, uavY: C.UAV_PAD_Y };
const tgt = { door: 0, push: 0, uavX: 0, uavY: C.UAV_PAD_Y, spin: 0 };
const cam = { az: 0.78, el: 0.56, dist: 9.4, view: 'iso' };
let demoOn = false, demoSpeed = 1, demoIdx = 0, demoT = 0, demoStage = '';

/* ==========================================================================
 * 1. 初始化：渲染器 / 相机 / 光照 / 地面
 * ========================================================================*/
function init() {
  host = $id('scene3d');
  if (!host) return;
  if (typeof THREE === 'undefined') { fail('未找到 vendor/three.min.js —— 3D 演示不可用（页面其余功能不受影响）'); return; }
  try {
    renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
  } catch (e) { fail('WebGL 初始化失败：' + (e && e.message ? e.message : e)); return; }

  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;

  scene = new THREE.Scene();
  scene.background = new THREE.Color(0xf2f5f9);
  camera = new THREE.PerspectiveCamera(42, 1, 0.1, 300);
  clock = new THREE.Clock();

  scene.add(new THREE.HemisphereLight(0xffffff, 0xc9d3e0, 0.62));
  const sun = new THREE.DirectionalLight(0xffffff, 0.82);
  sun.position.set(6.5, 11, 5.5);
  sun.castShadow = true;
  sun.shadow.mapSize.set(1024, 1024);
  sun.shadow.camera.left = -9; sun.shadow.camera.right = 9;
  sun.shadow.camera.top = 9; sun.shadow.camera.bottom = -9;
  sun.shadow.camera.near = 1; sun.shadow.camera.far = 32;
  scene.add(sun);
  scene.add(new THREE.AmbientLight(0xffffff, 0.18));

  buildGround();
  buildDeck();          /* 透明玻璃底板（托住无人机 + 盖住丝杠） */
  buildScrews();
  buildCanopies();
  buildPlates();
  buildUav();
  buildLabels();

  host.appendChild(renderer.domElement);
  bindOrbit();
  window.addEventListener('resize', resize);
  if (window.ResizeObserver) new ResizeObserver(resize).observe(host);
  ready = true;          /* 先置位，resize() 才能生效 */
  resize();
  /* 支持 ?demo=1 打开页面直接进入自播放演示（也便于无头验证/分享链接） */
  try {
    const q = new URLSearchParams(window.location.search);
    if (q.get('demo') === '1' || q.get('demo') === 'true') setDemo(true);
  } catch (e) {}
  loop();
}

function fail(msg) {
  failed = true;
  host.innerHTML = '<div class="scene-fail">' + msg + '</div>';
}

function resize() {
  if (!ready || !host) return;
  const w = host.clientWidth || 600, h = host.clientHeight || 400;
  if (w === lastW && h === lastH) return;
  lastW = w; lastH = h;
  renderer.setSize(w, h, true);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
}

/* ---------------- 地面 / 底座 / 导轨 ---------------- */
function buildGround() {
  const g = new THREE.Group();

  const slab = new THREE.Mesh(new THREE.BoxGeometry(4.5, 0.26, 4.5), M(0xdde4ee, { roughness: 0.85, metalness: 0.05 }));
  slab.position.y = -0.13; slab.receiveShadow = true; g.add(slab);

  /* 台面（4m×4m 工作区） */
  const top = new THREE.Mesh(new THREE.BoxGeometry(4, 0.04, 4), M(0xeef2f8, { roughness: 0.9, metalness: 0.02 }));
  top.position.y = 0.02; top.receiveShadow = true; g.add(top);

  /* 四周矮沿 */
  [[0, 2.06, 4.5, 0.12], [0, -2.06, 4.5, 0.12]].forEach(p => {
    const r = new THREE.Mesh(new THREE.BoxGeometry(p[2], 0.14, p[3]), M(0xb9c4d4, { roughness: 0.7 }));
    r.position.set(p[0], 0.07, p[1]); r.castShadow = true; g.add(r);
  });
  [[2.06, 0], [-2.06, 0]].forEach(p => {
    const r = new THREE.Mesh(new THREE.BoxGeometry(0.12, 0.14, 4.5), M(0xb9c4d4, { roughness: 0.7 }));
    r.position.set(p[0], 0.07, p[1]); r.castShadow = true; g.add(r);
  });

  /* 中心落位圈 + 十字标记（无人机充电位） */
  const ring = new THREE.Mesh(new THREE.RingGeometry(1.02, 1.1, 48), new THREE.MeshBasicMaterial({ color: 0x9fb0c6, side: THREE.DoubleSide }));
  ring.rotation.x = -Math.PI / 2; ring.position.y = 0.045; g.add(ring);
  const cross1 = new THREE.Mesh(new THREE.BoxGeometry(0.9, 0.01, 0.06), new THREE.MeshBasicMaterial({ color: 0x9fb0c6 }));
  const cross2 = new THREE.Mesh(new THREE.BoxGeometry(0.06, 0.01, 0.9), new THREE.MeshBasicMaterial({ color: 0x9fb0c6 }));
  cross1.position.y = cross2.position.y = 0.045; g.add(cross1); g.add(cross2);

  /* 舱盖承重导轨：沿 X 铺在两根门丝杠外侧，两侧各伸 2.2m 供舱盖滑出。
     高度跟随舱盖（CANOPY_Y − 0.15，正好托住舱盖侧梁下沿）；
     立柱刻意落在玻璃底板「之外」（|x| = 2.15 > 2.0），既不穿板也不挡板下机构 */
  const railMat = M(0xa8b5c6, { roughness: 0.5, metalness: 0.4 });
  const railY = C.CANOPY_Y - 0.15;
  [C.SCREW_Z, -C.SCREW_Z].forEach(z => {
    const rz = z + (z > 0 ? 0.37 : -0.37);
    const rail = new THREE.Mesh(new THREE.BoxGeometry(8.4, 0.08, 0.14), railMat);
    rail.position.set(0, railY, rz);
    rail.castShadow = true; g.add(rail);
    [1, -1].forEach(s => {
      const post = new THREE.Mesh(new THREE.BoxGeometry(0.12, railY, 0.12), railMat);
      post.position.set(s * 2.15, railY / 2, rz);
      post.castShadow = true; g.add(post);
    });
  });

  scene.add(g);
  groups.ground = g;
}

/* ==========================================================================
 * 1b. 透明玻璃底板：托住无人机 + 把三根丝杠整个盖在板下
 *     板面开 6 条行程槽（归中推板立柱 2 条 + 舱盖螺母立柱 4 条），
 *     板下丝杠/螺母全部透过玻璃可见；板面即无人机落位面。
 * ========================================================================*/
function buildDeck() {
  const g = new THREE.Group();
  const H = C.DECK_HALF, T = C.DECK_T, Y = C.DECK_Y;

  /* 1) 玻璃板本体：4m×4m 平面轮廓 + 行程槽挖洞 */
  const shape = new THREE.Shape();
  shape.moveTo(-H, -H); shape.lineTo(H, -H); shape.lineTo(H, H); shape.lineTo(-H, H); shape.closePath();
  const slot = (x0, z0, x1, z1) => {
    const p = new THREE.Path();
    p.moveTo(x0, z0); p.lineTo(x1, z0); p.lineTo(x1, z1); p.lineTo(x0, z1); p.closePath();
    shape.holes.push(p);
  };
  /* 归中推板：推板本体在玻璃「面上」滑动，只有细立柱穿板 → 两条 Z 向窄槽 */
  slot(-C.SLOT_PLATE, 0.74, C.SLOT_PLATE, H);
  slot(-C.SLOT_PLATE, -H, C.SLOT_PLATE, -0.74);
  /* 舱盖：丝杠螺母 → 立柱 → 舱盖，立柱穿板 → z = ±1.45 各开两段 X 向槽 */
  [C.SCREW_Z, -C.SCREW_Z].forEach(z => {
    slot(-H, z - C.SLOT_LINK, -0.82, z + C.SLOT_LINK);
    slot(0.82, z - C.SLOT_LINK, H, z + C.SLOT_LINK);
  });

  const geo = new THREE.ExtrudeGeometry(shape, { depth: T, bevelEnabled: false });
  geo.rotateX(-Math.PI / 2);      /* 平面轮廓 → XZ 平面，厚度沿 +Y 向上挤出 */
  const glassMat = new THREE.MeshPhysicalMaterial({
    color: 0xa9cfe0, transparent: true, opacity: 0.26,
    roughness: 0.06, metalness: 0.0, clearcoat: 1.0, clearcoatRoughness: 0.05,
    reflectivity: 0.55
  });
  const glass = new THREE.Mesh(geo, glassMat);
  glass.position.y = Y;           /* 板厚向上长，板面 = Y + T */
  g.add(glass);

  /* 2) 四周金属包边（成品玻璃板的安装框，兼作边界提示） */
  const edgeMat = M(0x94a3b8, { roughness: 0.42, metalness: 0.55 });
  const frameY = Y + T / 2;
  [[0, H + 0.045, 2 * H + 0.18, 0.09], [0, -(H + 0.045), 2 * H + 0.18, 0.09]].forEach(p => {
    const e = new THREE.Mesh(new THREE.BoxGeometry(p[2], 0.055, p[3]), edgeMat);
    e.position.set(p[0], frameY, p[1]); e.castShadow = true; g.add(e);
  });
  [[H + 0.045, 0], [-(H + 0.045), 0]].forEach(p => {
    const e = new THREE.Mesh(new THREE.BoxGeometry(0.09, 0.055, 2 * H + 0.18), edgeMat);
    e.position.set(p[0], frameY, p[1]); e.castShadow = true; g.add(e);
  });

  /* 3) 四角支撑柱：把玻璃板架在底座上（落在四角，不挡板下丝杠） */
  [[1, 1], [1, -1], [-1, 1], [-1, -1]].forEach(s => {
    const post = new THREE.Mesh(new THREE.BoxGeometry(0.11, Y, 0.11), edgeMat);
    post.position.set(s[0] * (H - 0.07), Y / 2, s[1] * (H - 0.07));
    post.castShadow = true; g.add(post);
  });

  scene.add(g);
  groups.deck = { node: g, mat: glassMat };
}

/* ==========================================================================
 * 2. 三根双向丝杠（左旋 2m + 右旋 2m，螺纹环倾斜方向相反）
 * ========================================================================*/
function makeScrew(len, axis) {
  const wrap = new THREE.Group();
  const sections = [];
  const half = len / 2;
  for (let s = 0; s < 2; s++) {
    const mesh = new THREE.Mesh(new THREE.CylinderGeometry(0.045, 0.045, half, 14),
      M(s === 0 ? 0xc3ccd8 : 0x9fabb9, { roughness: 0.35, metalness: 0.6 }));
    mesh.position.y = (s === 0 ? -half / 2 : half / 2);
    mesh.castShadow = true;
    const tilt = (s === 0 ? 1 : -1) * 0.34;
    const rings = Math.round(half / 0.16);
    for (let i = 0; i < rings; i++) {
      const t = new THREE.Mesh(new THREE.TorusGeometry(0.058, 0.011, 5, 12),
        M(s === 0 ? 0xd6dde6 : 0xaab5c2, { roughness: 0.4, metalness: 0.5 }));
      /* 环套在丝杠上：绕 X 转 90° 把环面立起来，再减去 tilt 形成螺距倾角；
         两段 tilt 反号 → 直观表达「左旋 2m + 右旋 2m」 */
      t.rotation.x = Math.PI / 2 - tilt;
      t.position.y = -half / 2 + (i + 0.5) * (half / rings);
      mesh.add(t);
    }
    wrap.add(mesh); sections.push(mesh);
  }
  /* 中点分界标记 */
  const mark = new THREE.Mesh(new THREE.CylinderGeometry(0.062, 0.062, 0.05, 14), M(0x64748b, { metalness: 0.7, roughness: 0.3 }));
  wrap.add(mark);
  if (axis === 'x') wrap.rotation.z = Math.PI / 2;
  else wrap.rotation.x = Math.PI / 2;
  /* 丝杠两端支撑座（局部坐标，父组已带 SCREW_Y 抬升） */
  const brk = new THREE.Group();
  [-1, 1].forEach(s => {
    const b = new THREE.Mesh(new THREE.BoxGeometry(0.24, 0.42, 0.24), M(0x94a3b8, { roughness: 0.5, metalness: 0.45 }));
    if (axis === 'x') b.position.set(s * (len / 2 - 0.12), -0.06, 0);
    else b.position.set(0, -0.06, s * (len / 2 - 0.12));
    b.castShadow = true; brk.add(b);
  });
  return { wrap: wrap, sections: sections, brackets: brk };
}

function buildScrews() {
  const screws = {};
  /* 门丝杠 M3（z = -1.45）/ M2（z = +1.45），沿 X */
  [[3, -C.SCREW_Z], [2, C.SCREW_Z]].forEach(p => {
    const s = makeScrew(4, 'x');
    const g = new THREE.Group();
    g.add(s.wrap); g.add(s.brackets);
    g.position.set(0, C.SCREW_Y, p[1]);
    scene.add(g);
    screws['M' + p[0]] = { node: g, spin: s.sections, axis: 'x', motor: p[0] };
  });
  /* 归中丝杠 M1（x = 0），沿 Z */
  const m1 = makeScrew(4, 'z');
  const g1 = new THREE.Group();
  g1.add(m1.wrap); g1.add(m1.brackets);
  g1.position.set(0, C.SCREW_Y, 0);
  scene.add(g1);
  screws.M1 = { node: g1, spin: m1.sections, axis: 'z', motor: 1 };
  groups.screws = screws;

  /* 电机 + 运行指示灯 */
  const motors = {};
  [[3, -2.28, -C.SCREW_Z, 0], [2, -2.28, C.SCREW_Z, 0], [1, 0, -2.28, 1]].forEach(p => {
    const g = new THREE.Group();
    const body = new THREE.Mesh(new THREE.BoxGeometry(0.42, 0.38, 0.38), M(0x4b5563, { roughness: 0.6, metalness: 0.35 }));
    body.castShadow = true; g.add(body);
    const cap = new THREE.Mesh(new THREE.BoxGeometry(0.44, 0.1, 0.4), M(0x374151, { metalness: 0.5, roughness: 0.4 }));
    cap.position.y = 0.2; g.add(cap);
    const ledMat = new THREE.MeshBasicMaterial({ color: 0x64748b });
    const led = new THREE.Mesh(new THREE.SphereGeometry(0.055, 12, 12), ledMat);
    led.position.set(0, 0.27, p[1] === 0 ? 0 : 0); g.add(led);
    g.position.set(p[1], 0.32, p[2]);
    if (p[3]) g.rotation.y = Math.PI / 2;
    scene.add(g);
    motors['M' + p[0]] = { node: g, led: led, ledMat: ledMat };
  });
  groups.motors = motors;
}

/* ==========================================================================
 * 3. 左右舱盖：每扇由两根门丝杠上各 1 个螺母刚性连接；向中心合拢 = 关门
 * ========================================================================*/
function buildCanopies() {
  const built = [];
  [-1, 1].forEach(sign => {
    const mat = new THREE.MeshStandardMaterial({ color: 0x93a7c4, transparent: true, opacity: 0.42, metalness: 0.35, roughness: 0.4 });
    const g = new THREE.Group();
    const panel = new THREE.Mesh(new THREE.BoxGeometry(2.0, 0.1, 4.0), mat);
    panel.position.y = C.CANOPY_Y; panel.castShadow = true; g.add(panel);

    [-0.62, 0, 0.62].forEach(dx => {
      const rib = new THREE.Mesh(new THREE.BoxGeometry(0.09, 0.07, 3.92), M(0x6b7f9c, { metalness: 0.4, roughness: 0.4 }));
      rib.position.set(dx, C.CANOPY_Y + 0.08, 0); rib.castShadow = true; g.add(rib);
    });
    [-1.95, 1.95].forEach(dz => {
      const beam = new THREE.Mesh(new THREE.BoxGeometry(2.0, 0.18, 0.1), M(0x7c8ea8, { metalness: 0.45, roughness: 0.4 }));
      beam.position.set(0, C.CANOPY_Y, dz); beam.castShadow = true; g.add(beam);
    });

    /* 刚性连接可视化：门丝杠螺母 → 立柱 → 舱盖（局部 x=0 即舱盖中心，落在 ±1m 处） */
    [C.SCREW_Z, -C.SCREW_Z].forEach(z => {
      const nut = new THREE.Mesh(new THREE.BoxGeometry(0.28, 0.2, 0.28), M(0xf59e0b, { metalness: 0.6, roughness: 0.35 }));
      nut.position.set(0, C.SCREW_Y, z); nut.castShadow = true; g.add(nut);
      const h = C.CANOPY_Y - C.SCREW_Y;
      const link = new THREE.Mesh(new THREE.BoxGeometry(0.15, h, 0.15), M(0x64748b, { metalness: 0.6, roughness: 0.3 }));
      link.position.set(0, C.SCREW_Y + h / 2, z); link.castShadow = true; g.add(link);
    });

    g.position.x = sign;
    scene.add(g);
    built.push({ node: g, sign: sign, mat: mat });
  });
  groups.canopies = built;
}

/* ==========================================================================
 * 4. 归中双推板：pulse 0 = 推板张开位 → 合拢时 Z 向中心收
 * ========================================================================*/
function buildPlates() {
  const list = [];
  [-1, 1].forEach(sign => {
    const g = new THREE.Group();
    /* 推板本体在玻璃板「面上」滑动（底面正好压在板面），只有下方细立柱穿板走槽 */
    const pBot = C.DECK_TOP, pMid = pBot + C.PLATE_H / 2;
    const plate = new THREE.Mesh(new THREE.BoxGeometry(1.1, C.PLATE_H, 0.1), M(0x3b82f6, { metalness: 0.35, roughness: 0.45 }));
    plate.position.y = pMid; plate.castShadow = true; g.add(plate);
    const pad = new THREE.Mesh(new THREE.BoxGeometry(1.04, C.PLATE_H - 0.08, 0.05), M(0x1f2937, { roughness: 0.95, metalness: 0.05 }));
    pad.position.set(0, pMid, -sign * 0.075); g.add(pad);   /* 硅胶垫朝内（贴合无人机） */
    const nut = new THREE.Mesh(new THREE.BoxGeometry(0.28, 0.2, 0.28), M(0xf59e0b, { metalness: 0.6, roughness: 0.35 }));
    nut.position.set(0, C.SCREW_Y, 0); nut.castShadow = true; g.add(nut);
    /* 立柱：丝杠螺母 → 穿过玻璃行程槽 → 推板底面 */
    const lTop = C.DECK_TOP + 0.03;
    const link = new THREE.Mesh(new THREE.BoxGeometry(0.15, lTop - C.SCREW_Y, 0.15), M(0x64748b, { metalness: 0.6, roughness: 0.3 }));
    link.position.set(0, (C.SCREW_Y + lTop) / 2, 0); link.castShadow = true; g.add(link);
    g.position.z = sign * C.PLATE_OPEN_Z;
    scene.add(g);
    list.push({ node: g, sign: sign });
  });
  groups.plates = list;
}

/* ==========================================================================
 * 5. 无人机（X 型四旋翼，桨叶随飞行状态旋转）
 * ========================================================================*/
function buildUav() {
  const g = new THREE.Group();
  const dark = M(0x374151, { roughness: 0.5, metalness: 0.4 });
  const body = new THREE.Mesh(new THREE.BoxGeometry(0.64, 0.2, 0.64), dark);
  body.castShadow = true; g.add(body);
  const shell = new THREE.Mesh(new THREE.BoxGeometry(0.52, 0.16, 0.52), M(0x4b5563, { roughness: 0.45, metalness: 0.35 }));
  shell.position.y = 0.17; shell.castShadow = true; g.add(shell);
  const glass = new THREE.Mesh(new THREE.BoxGeometry(0.3, 0.1, 0.3),
    new THREE.MeshStandardMaterial({ color: 0x0ea5e9, transparent: true, opacity: 0.55, roughness: 0.2, metalness: 0.2 }));
  glass.position.set(0.07, 0.28, 0); g.add(glass);

  const props = [];
  [[1, 1], [1, -1], [-1, 1], [-1, -1]].forEach(p => {
    const arm = new THREE.Mesh(new THREE.BoxGeometry(0.86, 0.08, 0.08), dark);
    arm.position.set(p[0] * 0.42, 0, p[1] * 0.42);
    arm.rotation.y = Math.atan2(p[1], p[0]);
    arm.castShadow = true; g.add(arm);

    const mo = new THREE.Mesh(new THREE.CylinderGeometry(0.062, 0.062, 0.15, 14), M(0x6b7280, { metalness: 0.6, roughness: 0.35 }));
    mo.position.set(p[0] * 0.56, 0.07, p[1] * 0.56); g.add(mo);

    const pg = new THREE.Group();
    pg.position.set(p[0] * 0.56, 0.16, p[1] * 0.56);
    const disc = new THREE.Mesh(new THREE.CylinderGeometry(0.30, 0.30, 0.01, 20),
      new THREE.MeshStandardMaterial({ color: 0x94a3b8, transparent: true, opacity: 0.3, roughness: 0.4 }));
    pg.add(disc);
    for (let i = 0; i < 2; i++) {
      const bl = new THREE.Mesh(new THREE.BoxGeometry(0.58, 0.02, 0.08), M(0x1f2937, { roughness: 0.55, metalness: 0.3 }));
      bl.rotation.y = i * Math.PI / 2; bl.castShadow = true; pg.add(bl);
    }
    g.add(pg); props.push(pg);

    const leg = new THREE.Mesh(new THREE.BoxGeometry(0.06, 0.3, 0.06), M(0x4b5563, { metalness: 0.5, roughness: 0.4 }));
    leg.position.set(p[0] * 0.36, -0.25, p[1] * 0.36); leg.castShadow = true; g.add(leg);
  });
  [-1, 1].forEach(s => {
    const skid = new THREE.Mesh(new THREE.BoxGeometry(0.06, 0.05, 0.88), M(0x4b5563, { metalness: 0.5, roughness: 0.4 }));
    skid.position.set(s * 0.36, -0.4, 0); skid.castShadow = true; g.add(skid);
  });
  const gimbal = new THREE.Mesh(new THREE.BoxGeometry(0.22, 0.2, 0.22), M(0x1f2937, { roughness: 0.6, metalness: 0.3 }));
  gimbal.position.y = -0.19; g.add(gimbal);
  const lens = new THREE.Mesh(new THREE.CylinderGeometry(0.07, 0.07, 0.08, 14), M(0x0f172a, { roughness: 0.3, metalness: 0.5 }));
  lens.position.y = -0.31; g.add(lens);

  g.position.set(C.UAV_AWAY_X, C.UAV_HOVER_Y, 0);
  scene.add(g);
  groups.uav = g;
  groups.uavProps = props;
}

/* ==========================================================================
 * 6. 部件标注（HTML 浮层，每帧投影跟随）
 * ========================================================================*/
function buildLabels() {
  const defs = [
    { txt: 'motor1 归中', pos: new THREE.Vector3(0.62, 0.72, -2.28) },
    { txt: 'motor2 右门', pos: new THREE.Vector3(-2.28, 0.72, C.SCREW_Z) },
    { txt: 'motor3 左门', pos: new THREE.Vector3(-2.28, 0.72, -C.SCREW_Z) },
    { txt: 'left canopy 左舱盖', pos: new THREE.Vector3(-1, C.CANOPY_Y + 0.2, 0), dyn: 'canopyL' },
    { txt: 'right canopy 右舱盖', pos: new THREE.Vector3(1, C.CANOPY_Y + 0.2, 0), dyn: 'canopyR' },
    { txt: 'glass deck 玻璃底板', pos: new THREE.Vector3(-1.35, C.DECK_TOP + 0.05, 2.02) },
    { txt: 'centering push plate1', pos: new THREE.Vector3(0, C.DECK_TOP + 0.78, -1), dyn: 'plate1' },
    { txt: 'centering push plate2', pos: new THREE.Vector3(0, C.DECK_TOP + 0.78, 1), dyn: 'plate2' },
    { txt: 'UAV 无人机', pos: new THREE.Vector3(0, 0.6, 0), dyn: 'uav' }
  ];
  labels = defs.map(d => {
    const e = document.createElement('div');
    e.className = 's3-label';
    e.textContent = d.txt;
    host.appendChild(e);
    return { el: e, base: d.pos, dyn: d.dyn };
  });
}

const _pv = new THREE.Vector3();
function drawLabels() {
  if (!labels.length) return;
  const w = lastW || 1, h = lastH || 1;
  for (let i = 0; i < labels.length; i++) {
    const L = labels[i];
    _pv.copy(L.base);
    if (L.dyn === 'canopyL') _pv.x = groups.canopies[0].node.position.x;
    else if (L.dyn === 'canopyR') _pv.x = groups.canopies[1].node.position.x;
    else if (L.dyn === 'plate1') _pv.z = groups.plates[0].node.position.z;
    else if (L.dyn === 'plate2') _pv.z = groups.plates[1].node.position.z;
    else if (L.dyn === 'uav') _pv.set(groups.uav.position.x, groups.uav.position.y + 0.6, groups.uav.position.z);
    _pv.project(camera);
    if (_pv.z > 1) { L.el.style.opacity = '0'; continue; }
    L.el.style.opacity = '1';
    L.el.style.transform = 'translate(-50%,-50%) translate(' +
      ((_pv.x * 0.5 + 0.5) * w).toFixed(1) + 'px,' + ((-_pv.y * 0.5 + 0.5) * h).toFixed(1) + 'px)';
  }
}

/* ==========================================================================
 * 7. 轨道相机（拖拽旋转 / 滚轮缩放 / 预设视角）
 * ========================================================================*/
function bindOrbit() {
  const dom = renderer.domElement;
  let dragging = false, lx = 0, ly = 0;
  dom.style.cursor = 'grab';
  dom.addEventListener('pointerdown', e => {
    dragging = true; lx = e.clientX; ly = e.clientY;
    dom.style.cursor = 'grabbing';
    if (dom.setPointerCapture) dom.setPointerCapture(e.pointerId);
  });
  dom.addEventListener('pointermove', e => {
    if (!dragging) return;
    cam.az -= (e.clientX - lx) * 0.008;
    cam.el = clamp(cam.el + (e.clientY - ly) * 0.006, 0.1, 1.45);
    lx = e.clientX; ly = e.clientY;
  });
  const stop = () => { dragging = false; dom.style.cursor = 'grab'; };
  dom.addEventListener('pointerup', stop);
  dom.addEventListener('pointercancel', stop);
  dom.addEventListener('wheel', e => {
    e.preventDefault();
    cam.dist = clamp(cam.dist * (1 + (e.deltaY > 0 ? 0.1 : -0.1)), 5, 36);
  }, { passive: false });
}
function applyCam() {
  const r = cam.dist, xz = Math.cos(cam.el) * r;
  camera.position.set(Math.sin(cam.az) * xz, Math.sin(cam.el) * r + 0.5, Math.cos(cam.az) * xz);
  camera.lookAt(0, C.CANOPY_Y * 0.72, 0);
}
function setView(name) {
  cam.view = name;
  if (name === 'top') { cam.az = 0.0; cam.el = 1.44; cam.dist = 10.6; }
  else if (name === 'side') { cam.az = 0.0; cam.el = 0.2; cam.dist = 11.6; }
  else if (name === 'front') { cam.az = 1.57; cam.el = 0.22; cam.dist = 11.6; }
  else if (name === 'panel') { cam.az = 0.78; cam.el = 0.2; cam.dist = 8.2; }
  else { cam.az = 0.78; cam.el = 0.56; cam.dist = 9.4; }
  return cam.view;
}

/* ==========================================================================
 * 8. 视觉状态平滑（帧率无关一阶滤波，10Hz 遥测也能连续走）
 * ========================================================================*/
const RATE = { door: 1.30, push: 1.05, uav: 0.90 };
let doorSrc = '初始', pushSrc = '初始', uavSrc = '舱内落位';
let glassOpacity = 0.52;

function applyVis(dt) {
  const kf = (r) => 1 - Math.exp(-r * dt);
  vis.door += (tgt.door - vis.door) * kf(RATE.door);
  vis.push += (tgt.push - vis.push) * kf(RATE.push);
  vis.uavX += (tgt.uavX - vis.uavX) * kf(RATE.uav);
  vis.uavY += (tgt.uavY - vis.uavY) * kf(RATE.uav);
}

function applyObjects(dt, dDoor, dPush, t) {
  /* 舱盖：开门 = 各自向外平移；关门时两扇正好在 x=0 中心线对接 */
  if (groups.canopies) {
    groups.canopies[0].node.position.x = -1 - vis.door * C.CANOPY_TRAVEL;
    groups.canopies[1].node.position.x = 1 + vis.door * C.CANOPY_TRAVEL;
    groups.canopies[0].mat.opacity = glassOpacity;
    groups.canopies[1].mat.opacity = glassOpacity;
  }
  /* 玻璃底板跟同一个「透视」开关：关掉 → 板面几乎不透明，丝杠被完全盖住 */
  if (groups.deck) groups.deck.mat.opacity = glassOpacity > 0.6 ? 0.80 : 0.26;
  /* 推板：张开位 → 向中心合拢夹紧 */
  if (groups.plates) {
    const z = lerp(C.PLATE_OPEN_Z, C.PLATE_CLAMP_Z, clamp(vis.push, 0, 1));
    groups.plates[0].node.position.z = -z;
    groups.plates[1].node.position.z = z;
  }
  /* 丝杠转动：优先用真机转速（gpio_out.Mx_RUN + Mx 速度）；否则由可见位移反推 */
  if (groups.screws) {
    Object.keys(groups.screws).forEach(k => {
      const live = liveSpin[k];
      let w;
      if (live && Math.abs(live) > 0.001) w = live;
      else w = (k === 'M1') ? dPush * 26 : -dDoor * 26;
      groups.screws[k].spin.forEach(sec => { sec.rotation.y += w * dt; });
    });
  }
  /* 无人机：升降 + 桨叶随飞行状态旋转 */
  if (groups.uav) {
    groups.uav.position.x = vis.uavX;
    groups.uav.position.y = vis.uavY;
    const air = vis.uavY > C.UAV_PAD_Y + 0.06;
    propSpin = Math.min(Math.max(propSpin + (air ? 90 : -140) * dt, 0), 32);
    groups.uavProps.forEach(p => { p.rotation.y += propSpin * dt; });
    groups.uav.rotation.z = air ? Math.sin(t * 1.5) * 0.02 : 0;
  }
}

/* ==========================================================================
 * 9. 真机遥测 → 视觉目标（严格按固件语义换算）
 * ========================================================================*/
let liveSpin = { M1: 0, M2: 0, M3: 0 };

function fromTelemetry(o) {
  const state = o.state, flow = o.flow;
  if (state === ST.FAULT && o.estop) { /* 故障/急停：机构保持原位，不自行想象 */ }

  /* ---- 门开度 ---- */
  const d2 = o.axes && o.axes[1], d3 = o.axes && o.axes[2];
  if (d2 && d3 && d2.rngmm > 0 && d3.rngmm > 0) {
    const r2 = clamp(1 - d2.mm / d2.rngmm, 0, 1);
    const r3 = clamp(1 - d3.mm / d3.rngmm, 0, 1);
    tgt.door = (r2 + r3) / 2; doorSrc = '位置遥测';
  } else {
    const dd = o.doors || [];
    const open = dd.some(x => x && x.open), cl = dd.some(x => x && x.clamped);
    if (open) { tgt.door = 1; doorSrc = '开到位开关'; }
    else if (cl) { tgt.door = 0; doorSrc = '关到位开关'; }
    else if (state === ST.DOOR_OPENING) { tgt.door = 1; doorSrc = '状态推算'; }
    else if (state === ST.DOOR_CLOSING) { tgt.door = 0; doorSrc = '状态推算'; }
    else doorSrc = '保持（无位置/开关）';
  }

  /* ---- 推板合拢比 ---- */
  const m1 = o.axes && o.axes[0];
  if (m1 && m1.rngmm > 0) {
    tgt.push = clamp(m1.mm / m1.rngmm, 0, 1); pushSrc = '位置遥测';
  } else if (m1 && m1.mm > 0) {
    tgt.push = clamp(m1.mm / C.M1_NOMINAL_MM, 0, 1); pushSrc = '位置/名义行程';
  } else if (state === ST.HOME_CENTERING) {
    tgt.push = 1; pushSrc = '状态推算';
  } else {
    tgt.push = 0; pushSrc = '张开位';
  }

  /* ---- 丝杠转速（视觉转动用） ---- */
  ['M1', 'M2', 'M3'].forEach((k, i) => {
    const a = o.axes && o.axes[i];
    const run = o.gpio_out && o.gpio_out[k + '_RUN'];
    const dir = o.gpio_out && o.gpio_out[k + '_DIR'];
    if (run && a) liveSpin[k] = (dir ? 1 : -1) * clamp(a.mms / 18, 0.15, 1) * 8;
    else liveSpin[k] = 0;
  });

  /* ---- 无人机（本板无飞控数据，按流程阶段模拟） ---- */
  if (state === ST.FAULT) return;
  const PAD = C.UAV_PAD_Y, HOV = C.UAV_HOVER_Y, AWAY = C.UAV_AWAY_X;
  let p = null;
  if (flow === 1) {                                  /* 降落 LANDING */
    if (state === ST.DOOR_OPENING) p = { x: 0, y: HOV };       /* 已进近到舱口上方 */
    else p = { x: 0, y: PAD };                                 /* 下降落位 → 归中 → 关门 → 舱内 */
    uavSrc = (state === ST.DOOR_OPENING) ? '舱口上方悬停' : '舱内落位';
  } else if (flow === 2) {                           /* 起飞 TAKEOFF */
    if (state === ST.DOOR_OPENING) { p = { x: 0, y: PAD }; uavSrc = '舱内待起飞'; }
    else if (state === ST.DOOR_OPEN_WAIT) { p = { x: 0, y: HOV }; uavSrc = '垂直升空'; }
    else if (state === ST.DOOR_CLOSING || state === ST.IDLE) { p = { x: AWAY, y: HOV }; uavSrc = '已飞离机巢'; }
    else { p = { x: 0, y: PAD }; uavSrc = '舱内待起飞'; }
  } else {                                           /* 无流程 / 待机 */
    p = { x: 0, y: PAD }; uavSrc = '舱内落位';
  }
  if (p) { tgt.uavX = p.x; tgt.uavY = p.y; }
}

/* ==========================================================================
 * 10. 无设备演示时间轴（独立开关，1x/2x/4x）
 * ========================================================================*/
const UAV_POS = {
  pad:   { x: 0,            y: C.UAV_PAD_Y },
  hover: { x: 0,            y: C.UAV_HOVER_Y },
  away:  { x: C.UAV_AWAY_X, y: C.UAV_HOVER_Y }
};
const DEMO = [
  { dur: 1.6, label: '待机 · 舱盖关闭 · 无人机在库外', sheet: '待机',   door: 0, push: 0, uav: 'away'  },
  { dur: 2.8, label: '降落 · 开门（两扇舱盖向外滑开）', sheet: '开门',   door: 1, push: 0, uav: 'away'  },
  { dur: 3.0, label: '降落 · 无人机进场并对准充电位',    sheet: '进场',   door: 1, push: 0, uav: 'hover' },
  { dur: 3.4, label: '降落 · 垂直下降到托板',           sheet: '下降',   door: 1, push: 0, uav: 'pad'   },
  { dur: 2.6, label: '归中 · 双推板向中心合拢夹紧',      sheet: '归中',   door: 1, push: 1, uav: 'pad'   },
  { dur: 1.8, label: '归中完成 · 停机释放，推板退回',    sheet: '释放',   door: 1, push: 0, uav: 'pad'   },
  { dur: 2.8, label: '降落 · 关门（两扇向中心合拢对接）', sheet: '关门',   door: 0, push: 0, uav: 'pad'   },
  { dur: 2.0, label: '降落流程完成 · 舱内待命',         sheet: '待命',   door: 0, push: 0, uav: 'pad'   },
  { dur: 2.8, label: '起飞 · 开门',                    sheet: '开门',   door: 1, push: 0, uav: 'pad'   },
  { dur: 3.2, label: '起飞 · 无人机垂直升空',           sheet: '升空',   door: 1, push: 0, uav: 'hover' },
  { dur: 3.0, label: '起飞 · 无人机飞离机巢',           sheet: '飞离',   door: 1, push: 0, uav: 'away'  },
  { dur: 2.8, label: '起飞 · 关门',                    sheet: '关门',   door: 0, push: 0, uav: 'away'  },
  { dur: 1.6, label: '起飞流程完成 · 回到待机',         sheet: '待机',   door: 0, push: 0, uav: 'away'  }
];
let demoSheet = '待机', demoStepCnt = 0;

function demoStep(dt) {
  demoT += dt * demoSpeed;
  while (demoIdx < DEMO.length && demoT > DEMO[demoIdx].dur) { demoT -= DEMO[demoIdx].dur; demoIdx++; demoStepCnt++; }
  if (demoIdx >= DEMO.length) { demoIdx = 0; demoT = 0; }
  const cur = DEMO[demoIdx], prev = DEMO[demoIdx - 1] || DEMO[DEMO.length - 1];
  const t = smooth(cur.dur > 0 ? demoT / cur.dur : 1);
  tgt.door = lerp(prev.door, cur.door, t);
  tgt.push = lerp(prev.push, cur.push, t);
  const a = UAV_POS[prev.uav], b = UAV_POS[cur.uav];
  tgt.uavX = lerp(a.x, b.x, t);
  tgt.uavY = lerp(a.y, b.y, t);
  demoStage = cur.label; demoSheet = cur.sheet;
  uavSrc = cur.uav === 'pad' ? '舱内落位' : (cur.uav === 'hover' ? '空中悬停' : '已飞离机巢');
  doorSrc = '演示脚本'; pushSrc = '演示脚本';
  liveSpin.M1 = liveSpin.M2 = liveSpin.M3 = 0;
}

/* ==========================================================================
 * 11. HUD + 按钮 + 主循环
 * ========================================================================*/
let lastState = -1, lastFlow = 0, hudAcc = 0, propSpin = 0, tAcc = 0;
const prevVis = { door: 0, push: 0 };
let lastRx = 0, sawTelemetry = false;

function updateHud() {
  const conn = sawTelemetry && (performance.now() - lastRx < 3000);
  const set = (id, txt) => { const e = $id(id); if (e) e.textContent = txt; };
  set('s3Flow', demoOn ? ('演示 · ' + demoSheet) : (FLOW_NAME[lastFlow] || '无'));
  set('s3State', demoOn ? '自播放' : (ST_NAME[lastState] || '未连接'));
  set('s3Door', (vis.door * 100).toFixed(0) + '% · ' + doorSrc);
  set('s3Push', (vis.push * 100).toFixed(0) + '% · ' + pushSrc);
  set('s3Uav', demoOn ? uavSrc : (conn ? uavSrc : '初始待机姿态'));
  const hint = $id('sceneHint');
  if (hint) {
    if (demoOn) hint.textContent = '演示模式 · 自播放 ' + demoSpeed + 'x · ' + (demoStage || '');
    else if (conn) hint.textContent = '遥测驱动 · 10Hz 实时联动';
    else if (sawTelemetry) hint.textContent = '串口已静默 >3s · 保持最后状态';
    else hint.textContent = '未连接串口 · 显示初始待机姿态';
  }
}

function loop() {
  if (!ready) return;
  requestAnimationFrame(loop);
  const dt = Math.min(clock.getDelta(), 0.05);
  tAcc += dt;

  if (demoOn) demoStep(dt);
  applyVis(dt);

  const dDoor = (vis.door - prevVis.door) / Math.max(dt, 1e-3);
  const dPush = (vis.push - prevVis.push) / Math.max(dt, 1e-3);
  prevVis.door = vis.door; prevVis.push = vis.push;

  applyObjects(dt, dDoor, dPush, tAcc);
  applyCam();
  renderer.render(scene, camera);
  drawLabels();

  hudAcc += dt;
  if (hudAcc > 0.12) { hudAcc = 0; updateHud(); }
}

/* ---------------- 按钮动作 ---------------- */
function setDemo(on) {
  demoOn = !!on;
  const b = $id('btn3dDemo');
  if (b) {
    b.classList.toggle('on', demoOn);
    b.textContent = demoOn ? '停止演示' : '3D 演示';
  }
  if (demoOn) { demoIdx = 0; demoT = 0; }
  updateHud();
}
function cycleSpeed() {
  demoSpeed = demoSpeed === 1 ? 2 : (demoSpeed === 2 ? 4 : 1);
  const b = $id('btn3dSpeed');
  if (b) b.textContent = demoSpeed + 'x';
  if (!demoOn) setDemo(true);
  updateHud();
}
function cycleView() {
  const order = ['iso', 'front', 'panel', 'top', 'side'];
  const i = (order.indexOf(cam.view) + 1) % order.length;
  const v = setView(order[i]);
  const b = $id('btn3dView');
  if (b) b.textContent = '视角: ' + ({ iso: '斜俯', front: '正视', panel: '平视', top: '俯视', side: '侧视' })[v];
}
function cycleGlass() {
  glassOpacity = glassOpacity > 0.6 ? 0.42 : 0.95;
  const b = $id('btn3dGlass');
  if (b) b.textContent = glassOpacity > 0.6 ? '透视: 关' : '透视: 开';
}

/* ==========================================================================
 * 12. 对外接口
 * ========================================================================*/
const api = {
  update: function (o) {
    if (!ready || demoOn || !o) return;
    lastRx = performance.now();
    lastState = o.state; lastFlow = o.flow || 0;
    try {
      const first = !sawTelemetry;      /* 首帧直接对齐真机状态，不做假动画 */
      sawTelemetry = true;
      fromTelemetry(o);
      if (first) {
        vis.door = tgt.door; vis.push = tgt.push; vis.uavX = tgt.uavX; vis.uavY = tgt.uavY;
        prevVis.door = vis.door; prevVis.push = vis.push;
      }
    } catch (e) { /* 单帧异常不影响页面 */ }
  },
  isDemo: function () { return demoOn; },
  setDemo: setDemo,
  cycleSpeed: cycleSpeed,
  cycleView: cycleView,
  cycleGlass: cycleGlass,
  setView: function (n) { setView(n); },
  ready: function () { return ready; }
};

if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', init);
else init();

return api;
})();
