/*
  DeskDozer procedural 3D model

  A physically based, procedural model of the DeskDozer robot, plus the desk mat and push objects
  used by the planner scenes. Everything is built from code at true scale, so the robot can sit on
  the mat and follow poses straight from the app planner.

  Sources for the geometry
    firmware/src/constants.h      WHEEL_DIAMETER_CM 6.5 and WHEEL_CENTER_SPACING_CM 20.0
    app/src/constants.ts          ROBOT_LENGTH 20 (along the heading) and ROBOT_WIDTH 24
    app/src/planning/robotGeometry.ts  robotFootprint is a 20 x 24 rectangle centered on the pose
    photos of the final build     open build from the top, front and front right, and the closed
                                  printed shell from the top. White base plate, flat blade with
                                  angled wings and an ultrasonic module in its face, black maze
                                  tread wheels on blue hubs, 4 x AA pack, 9 V battery under the LCD,
                                  Curiosity Nano and Pro Micro ESP32-C3 on a breadboard.
    IMG_2536.png                  JGA25 gear motors with Hall encoders, TB6612 driver, ST7735R LCD
    firmware/src/display          the LCD shows a Powerpuff sprite per robot state
  Layout, sizes and colors follow those photos. Geometry is measured from the photos, not from CAD,
  so expect a few millimeters of error. Parts no photo shows (motors, encoders, the rear support,
  the inside of the shell) are drawn plainly. The shell variant moves the LCD under its window at
  the front right and turns the picture 180 degrees, as in the photo. The ultrasonic module, the
  round cap and the grille on the shell are modeled because they are on the robot. The firmware
  does not read any of them.

  Units and axes
    1 unit = 1 cm.
    Robot origin: on the ground, directly below the midpoint of the wheel axle. The firmware odometry
    tracks this point and the app footprint is centered on it.
    Robot local axes: +X is forward (heading 0), +Y is up, +Z is the robot's right side.
    The front face of the blade is at x = +10, matching the 20 cm footprint. The wing tips reach x = 11.4.
    The wheel covers of the shell end at z = +12 and z = -12, so the closed robot is 24 cm wide,
    the planner width. The real body sits about 1.4 cm ahead of the centered planner rectangle.

  Planner frame to mat frame
    The app works in cm on the straightened photo: origin at the top left corner of the mat, x to the
    right along the 120 cm length, y down along the 100 cm width, heading measured from +x toward +y.
    The red tape corner is at (length, width), the other three corners are blue.
    createDeskMat maps a planner point (x, y) to mat local (x minus half the length, 0, y minus half
    the width) and a heading h to rotation.y = -h. Seen from above with screen up = -Z, this matches
    the app drawing.

  API
    createDeskDozer(options) returns {
      group                 THREE.Group, add it to the scene. Move or rotate it like any Object3D.
      parts                 named Object3Ds: chassis, blade, sensor, wheelL, wheelR, motorL, motorR,
                            encoders (with encoderL and encoderR inside), encoderL, encoderR, caster,
                            breadboard, avr, esp32, driver, perfboard, supply, lcd, batteries, wires,
                            shell (only when the shell is built)
      subparts              named children that also work with getCallouts and setHighlight:
                            shellLid, wheelCoverL, wheelCoverR, lettering, lcdWindow, cap, grille
      dims                  the dimensions used, in cm
      setShell(t)           t from 0 (open build) to 1 (closed robot). Drive it from a tween, the easing
                            is applied inside. The shell drops in from above. Once it covers them, the
                            electronics are hidden and the LCD picture moves to the window in the shell.
      getShell()            the last t passed in
      setExplode(t)         t from 0 to 1. Parts move apart along staggered, eased vectors. Drive t
                            from scroll or a tween, the easing is applied inside. When the shell is
                            closed it lifts away and fades first, then the internals separate.
                            Wires fade out over the first 60 percent.
      getExplode()          the last t passed in
      getCallouts(names?)   [{ name, label, detail, anchor: THREE.Vector3 in world space, visible }]
                            Call it every frame you draw labels, anchors follow the explode and pose.
                            visible is false for parts hidden inside the closed shell. The default list
                            depends on the state: internals for the open build, outside parts when closed.
      setWheelSpin(l, r)    wheel angles in radians, positive rolls the robot forward (distance = angle * 3.25)
      setLcdTexture(tex, glow?)  any THREE.Texture, shown on the LCD as an emissive screen, in the open
                            build and in the shell window. The glow around the screen takes glow (a color)
                            or the image's average color.
      loadLcdImage(url)     convenience, loads an image as a crisp pixel texture, returns a Promise
      setHighlight(name)    a part name, a subpart name, a group name (wheels, motors, encoders,
                            wheelCovers) or null. Adds a soft fresnel rim in the highlight color.
                            Glow planes and LED quads are skipped, so the rim only outlines solid parts.
      setHighlightColor(c)  recolor the rim, any THREE.Color input such as '#FF4F9A' or 0x6be38a
      setHighlightIntensity(v)  rim strength, 0 hides it and 1 is the default
      setPose(pose, mat?)   pose { xCm, yCm, headingRad } from the planner. With a mat from
                            createDeskMat, add group to mat.group first, then the robot lands on the
                            mat. Without a mat, xCm goes to x and yCm to z with no centering.
      dispose()
    }
    options: {
      shell: true (default) builds the printed shell and starts closed. A number from 0 to 1 builds it
             and starts at that state. false leaves the shell out, so the robot is the open build.
      lcdImage: url of an LCD image (for example assets/lcd/waiting.png). Without it a plain screen is drawn.
      lcdIntensity: brightness of the screen, default 1.15. Under ACES tone mapping the screen is
                    corrected so the sprite keeps its own colors instead of washing out.
      lcdGlow: opacity of the soft additive glow around the screen, default 0.6, 0 turns it off
      highlightColor: default '#4FC3FF'
      contactShadow: soft baked shadow under the robot, default true
      castShadow / receiveShadow: default true
      wires: build the jumper wires, default true
      detail: 'high' (default) or 'low' for fewer segments and fewer wires on small screens
    }

    createDeskMat({ widthCm = 120, depthCm = 100, markerCm = 5, gridCm = 10, color }) returns {
      group, widthCm, depthCm, planToLocal(xCm, yCm, target?), placePose(object3D, pose), material
    }  The mat top surface is at y = 0 in mat local space. placePose expects object3D to be a child
    of mat.group. DIMS is exported too.

    createPushBlock({ w = 6, d = 6, h = 6, color = '#F2EFE8', radius }) returns { group, mesh, material }
      w along the planner x, d along the planner y, h up. Base on y = 0, centered on the origin.

    createPushPrism({ points, h = 6, color }) returns { group, mesh, material }
      points are planner frame polygon points in cm, relative to the object centroid.

  Budget: about 96k triangles at detail 'high' with wires and the shell, about 55k at 'low', and
  about 40k at 'low' without wires. With the shell closed only the outside parts draw: about 34k at
  'high' and 24k at 'low'. Materials are shared across instances, geometry is merged per
  material inside each part and cached, so every robot on the page reuses the same buffers.
*/

import * as THREE from 'three';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';

// Dimensions in cm.
export const DIMS = Object.freeze({
  wheelDiameter: 6.5, // firmware/src/constants.h
  wheelRadius: 3.25,
  wheelSpacing: 20.0, // firmware/src/constants.h, center to center
  wheelWidth: 2.7,
  footprintLength: 20, // app/src/constants.ts ROBOT_LENGTH
  footprintWidth: 24, // app/src/constants.ts ROBOT_WIDTH
  deckFront: 8.0,
  deckRear: -8.5,
  deckHalfWidth: 8.0,
  deckBottom: 4.65,
  deckTop: 5.05,
  bladeFace: 10.0,
  bladeTip: 11.4,
  bladeHeight: 4.5,
  shellFront: 9.25,
  shellRear: -8.55,
  shellHalfWidth: 8.9,
  shellTop: 9.6,
  coverReach: 12.0,
});

const R = DIMS.wheelRadius;
const DECK_TOP = DIMS.deckTop;
const DECK_BOTTOM = DIMS.deckBottom;
const BB_TOP = DECK_TOP + 0.85; // breadboard top surface
const PITCH = 0.254; // 0.1 inch header pitch
const PCB_Y = 6.75; // underside of the boards that sit on the breadboard

// ---------------------------------------------------------------------------------------------
// Small helpers

const _q = new THREE.Quaternion();
const _e = new THREE.Euler();
const _v = new THREE.Vector3();
const _s = new THREE.Vector3();

function compose(p = [0, 0, 0], r = [0, 0, 0], s = 1) {
  _e.set(r[0], r[1], r[2]);
  _q.setFromEuler(_e);
  if (typeof s === 'number') _s.set(s, s, s);
  else _s.set(s[0], s[1], s[2]);
  return new THREE.Matrix4().compose(_v.set(p[0], p[1], p[2]), _q, _s);
}

// Collects geometry per material and merges it into one mesh per material.
class Builder {
  constructor() {
    this.lists = new Map();
  }
  add(geometry, material, p, r, s) {
    const m = p instanceof THREE.Matrix4 ? p : compose(p, r, s);
    this.addMatrix(geometry, material, m);
    return this;
  }
  addMatrix(geometry, material, matrix) {
    const g = geometry.index ? geometry.toNonIndexed() : geometry.clone();
    for (const key of Object.keys(g.attributes)) {
      if (key !== 'position' && key !== 'normal' && key !== 'uv') g.deleteAttribute(key);
    }
    if (!g.attributes.uv) {
      g.setAttribute('uv', new THREE.Float32BufferAttribute(new Float32Array(g.attributes.position.count * 2), 2));
    }
    if (!g.attributes.normal) g.computeVertexNormals();
    g.clearGroups();
    g.applyMatrix4(matrix);
    if (!this.lists.has(material)) this.lists.set(material, []);
    this.lists.get(material).push(g);
  }
  build(group = new THREE.Group()) {
    for (const [material, list] of this.lists) {
      const merged = mergeGeometries(list, false);
      list.forEach((g) => g.dispose());
      merged.computeBoundingSphere();
      merged.computeBoundingBox();
      group.add(new THREE.Mesh(merged, material));
    }
    this.lists.clear();
    return group;
  }
}

function rbox(w, h, d, r = 0.05, seg = 2) {
  return new RoundedBoxGeometry(w, h, d, seg, Math.min(r, w / 2, h / 2, d / 2) * 0.999);
}
const box = (w, h, d) => new THREE.BoxGeometry(w, h, d);
const cyl = (rt, rb, h, seg = 24, open = false) => new THREE.CylinderGeometry(rt, rb, h, seg, 1, open);

// Rotations that turn a +Y axis part toward +X, -X or +Z.
const TO_X = [0, 0, -Math.PI / 2];
const TO_Z = [Math.PI / 2, 0, 0];

function makeCanvas(w, h) {
  const c = document.createElement('canvas');
  c.width = w;
  c.height = h;
  return c;
}

function canvasTexture(w, h, draw, { srgb = true, repeat = null, anisotropy = 8 } = {}) {
  const c = makeCanvas(w, h);
  draw(c.getContext('2d'), w, h);
  const t = new THREE.CanvasTexture(c);
  if (srgb) t.colorSpace = THREE.SRGBColorSpace;
  t.wrapS = t.wrapT = THREE.RepeatWrapping;
  if (repeat) t.repeat.set(repeat[0], repeat[1]);
  t.anisotropy = anisotropy;
  return t;
}

// Small deterministic random generator so every build looks the same.
function rng(seed = 7) {
  let s = seed >>> 0;
  return () => {
    s = (s * 1664525 + 1013904223) >>> 0;
    return s / 4294967296;
  };
}

const easeInOutCubic = (t) => (t < 0.5 ? 4 * t * t * t : 1 - Math.pow(-2 * t + 2, 3) / 2);
const clamp01 = (t) => Math.min(1, Math.max(0, t));
const smooth = (a, b, t) => {
  const x = clamp01((t - a) / (b - a));
  return x * x * (3 - 2 * x);
};

// Rounded rectangle in the XZ plane with exact arcs. Returns points and outward normals, counter
// clockwise seen from above. Insetting by d gives matching vertices for the same seg.
function roundedRect(x0, x1, z0, z1, r, seg = 6) {
  const pts = [];
  const nrm = [];
  const corners = [[x1 - r, z1 - r, 0], [x0 + r, z1 - r, Math.PI / 2], [x0 + r, z0 + r, Math.PI], [x1 - r, z0 + r, Math.PI * 1.5]];
  for (const [cx, cz, a0] of corners) {
    for (let k = 0; k <= seg; k++) {
      const a = a0 + (k / seg) * (Math.PI / 2);
      const c = Math.cos(a);
      const s = Math.sin(a);
      pts.push([cx + c * r, cz + s * r]);
      nrm.push([c, s]);
    }
  }
  return { pts, nrm };
}

// Shape helpers. Shapes are drawn in (x, -z), so after rotateX(-PI / 2) and extrusion they stand on +Y.
const toV2 = ([x, z]) => new THREE.Vector2(x, -z);
function rectShape(x0, x1, z0, z1, r, seg = 6) {
  return new THREE.Shape(roundedRect(x0, x1, z0, z1, r, seg).pts.map(toV2));
}
function rectPath(x0, x1, z0, z1, r, seg = 6) {
  return new THREE.Path(roundedRect(x0, x1, z0, z1, r, seg).pts.map(toV2));
}
// Extrudes a shape upward from y0 to y1 with a small bevel. The bevel grows the outline by `bevel`.
function extrudeUp(shape, y0, y1, bevel = 0.03, curveSegments = 6) {
  const g = new THREE.ExtrudeGeometry(shape, {
    depth: Math.max(0.001, y1 - y0 - bevel * 2),
    bevelEnabled: bevel > 0,
    bevelThickness: bevel,
    bevelSize: bevel,
    bevelSegments: 1,
    curveSegments,
  });
  g.rotateX(-Math.PI / 2);
  g.translate(0, y0 + bevel, 0);
  return g;
}

function filletPolygon(points, radii, seg = 4) {
  const out = [];
  const n = points.length;
  for (let i = 0; i < n; i++) {
    const p = points[i];
    const a = points[(i - 1 + n) % n];
    const b = points[(i + 1) % n];
    const r = radii[i];
    if (!r) {
      out.push(p);
      continue;
    }
    const da = [a[0] - p[0], a[1] - p[1]];
    const db = [b[0] - p[0], b[1] - p[1]];
    const la = Math.hypot(da[0], da[1]);
    const lb = Math.hypot(db[0], db[1]);
    const p1 = [p[0] + (da[0] / la) * r, p[1] + (da[1] / la) * r];
    const p2 = [p[0] + (db[0] / lb) * r, p[1] + (db[1] / lb) * r];
    for (let k = 0; k <= seg; k++) {
      const t = k / seg;
      const u = 1 - t;
      out.push([u * u * p1[0] + 2 * u * t * p[0] + t * t * p2[0], u * u * p1[1] + 2 * u * t * p[1] + t * t * p2[1]]);
    }
  }
  return out;
}

// Lathe around Y, then turned so the lathe axis becomes +Z. Profile points are [radius, z].
function latheZ(points, seg, phiStart = 0, phiLength = Math.PI * 2) {
  const g = new THREE.LatheGeometry(points.map(([r, z]) => new THREE.Vector2(r, z)), seg, phiStart, phiLength);
  g.rotateX(Math.PI / 2);
  return g;
}
// Lathe around +X, for parts on the blade face. Profile points are [radius, x].
function latheX(points, seg) {
  const g = new THREE.LatheGeometry(points.map(([r, x]) => new THREE.Vector2(r, x)), seg);
  g.rotateZ(-Math.PI / 2);
  return g;
}

// ---------------------------------------------------------------------------------------------
// Textures

function printLinesTexture(angleDeg, period = 4, strength = 70, seed = 11) {
  // Fine 3D print lines used as a bump map. Mid gray base with darker valleys.
  return canvasTexture(256, 256, (g, w, h) => {
    g.fillStyle = 'rgb(128,128,128)';
    g.fillRect(0, 0, w, h);
    const rand = rng(seed);
    g.save();
    g.translate(w / 2, h / 2);
    g.rotate((angleDeg * Math.PI) / 180);
    for (let y = -w; y < w; y += period) {
      const v = 128 - strength * (0.75 + rand() * 0.25);
      g.fillStyle = `rgb(${v},${v},${v})`;
      g.fillRect(-w, y, w * 2, period * 0.45);
    }
    g.restore();
  }, { srgb: false });
}

// Maze tread for the tires. One tile is 1/18 of the circumference across the whole tire profile.
// Each cell holds one hook shaped groove with rounded turns, and neighbors are turned half a turn, so
// the raised blocks between the grooves interlock as C and S shapes, about four across the tread.
function treadTextures() {
  const TW = 256;
  const TH = 816;
  const cx = 128;
  const ny = 4;
  const cy = 150;
  const y0 = Math.round((TH - ny * cy) / 2);
  // Hook path in cell units, from the open end round three sides and into a short inward tail.
  const hook = [[0.14, 0.92], [0.14, 0.14], [0.86, 0.14], [0.86, 0.62], [0.46, 0.62]];
  const paths = [];
  for (let j = 0; j < ny; j++) {
    for (let i = 0; i < TW / cx; i++) {
      const flip = (i + j) % 2 === 1;
      paths.push(hook.map(([u, v]) => {
        const uu = flip ? 1 - u : u;
        const vv = flip ? 1 - v : v;
        return [i * cx + uu * cx, y0 + j * cy + vv * cy];
      }));
    }
  }
  const draw = (g, width, style) => {
    g.strokeStyle = style;
    g.lineWidth = width;
    g.lineCap = 'round';
    g.lineJoin = 'round';
    for (const pts of paths) {
      for (const dx of [-TW, 0, TW]) {
        g.beginPath();
        pts.forEach(([x, y], k) => (k ? g.lineTo(x + dx, y) : g.moveTo(x + dx, y)));
        g.stroke();
      }
    }
  };
  const map = canvasTexture(TW, TH, (g) => {
    g.fillStyle = '#1e2124';
    g.fillRect(0, 0, TW, TH);
    // Sidewalls a touch darker and smoother
    g.fillStyle = '#17191b';
    g.fillRect(0, 0, TW, y0 - 10);
    g.fillRect(0, TH - y0 + 10, TW, y0);
    draw(g, 36, '#383c40');
    draw(g, 24, '#08090a');
  });
  const bump = canvasTexture(TW, TH, (g) => {
    g.fillStyle = '#ffffff';
    g.fillRect(0, 0, TW, TH);
    g.fillStyle = '#c4c4c4';
    g.fillRect(0, 0, TW, y0 - 10);
    g.fillRect(0, TH - y0 + 10, TW, y0);
    g.filter = 'blur(2px)';
    draw(g, 26, '#000000');
    g.filter = 'none';
  }, { srgb: false });
  map.repeat.set(18, 1);
  bump.repeat.set(18, 1);
  return { map, bump };
}

// Breadboard top, drawn 16.5 cm along the canvas x by 5.5 cm along its y.
// On the robot the canvas x runs from the right end (+Z) to the left end, the canvas y from rear to front.
function breadboardTextures() {
  const S = 64; // px per cm
  const W = Math.round(16.5 * S);
  const H = Math.round(5.5 * S);
  const cols = 63;
  const terminalRows = [1.353, 1.607, 1.861, 2.115, 2.369, 3.131, 3.385, 3.639, 3.893, 4.147];
  const railRows = [0.45, 0.7, 4.8, 5.05];
  const colX = (i) => (0.38 + i * PITCH) * S;
  const holes = [];
  for (let i = 0; i < cols; i++) for (const r of terminalRows) holes.push([colX(i), r * S]);
  for (let i = 0; i < cols; i++) {
    if (i % 6 === 5) continue; // rail holes come in groups of five
    for (const r of railRows) holes.push([colX(i), r * S]);
  }
  const hs = 0.11 * S;
  const map = canvasTexture(W, H, (g) => {
    const grad = g.createLinearGradient(0, 0, 0, H);
    grad.addColorStop(0, '#ebe7db');
    grad.addColorStop(1, '#e2ddd0');
    g.fillStyle = grad;
    g.fillRect(0, 0, W, H);
    g.fillStyle = 'rgba(0,0,0,0.10)';
    g.fillRect(0, 2.66 * S, W, 0.18 * S);
    g.fillStyle = '#d6363c';
    g.fillRect(0.3 * S, 0.25 * S, W - 0.6 * S, 0.035 * S);
    g.fillRect(0.3 * S, 4.6 * S, W - 0.6 * S, 0.035 * S);
    g.fillStyle = '#2f63c2';
    g.fillRect(0.3 * S, 0.9 * S, W - 0.6 * S, 0.035 * S);
    g.fillRect(0.3 * S, 5.25 * S, W - 0.6 * S, 0.035 * S);
    for (const [x, y] of holes) {
      g.fillStyle = '#dcd7ca';
      g.fillRect(x - hs * 0.75, y - hs * 0.75, hs * 1.5, hs * 1.5);
      g.fillStyle = '#2e2e30';
      g.fillRect(x - hs / 2, y - hs / 2, hs, hs);
    }
    g.fillStyle = 'rgba(60,60,64,0.7)';
    g.font = `${Math.round(0.11 * S)}px monospace`;
    g.textAlign = 'center';
    for (let i = 0; i < cols; i += 5) {
      g.fillText(String(i + 1), colX(i), 1.16 * S);
      g.fillText(String(i + 1), colX(i), 4.43 * S);
    }
    g.fillStyle = '#d6363c';
    g.font = `bold ${Math.round(0.22 * S)}px monospace`;
    g.fillText('+', 0.18 * S, 0.62 * S);
    g.fillText('+', 0.18 * S, 4.98 * S);
  });
  const bump = canvasTexture(W, H, (g) => {
    g.fillStyle = '#ffffff';
    g.fillRect(0, 0, W, H);
    g.fillStyle = '#9a9a9a';
    g.fillRect(0, 2.66 * S, W, 0.18 * S);
    for (const [x, y] of holes) {
      g.fillStyle = '#000000';
      g.fillRect(x - hs / 2, y - hs / 2, hs, hs);
    }
  }, { srgb: false });
  map.wrapS = map.wrapT = bump.wrapS = bump.wrapT = THREE.ClampToEdgeWrapping;
  return { map, bump };
}

// Generic PCB top texture, w by d cm. pads: [[x, y, r]], labels: [[text, x, y, size, color, rotate]]
function pcbTexture(wcm, dcm, { base, pads = [], labels = [], S = 96, extra = null, pad = '#d2ae55' }) {
  return canvasTexture(Math.round(wcm * S), Math.round(dcm * S), (g, w, h) => {
    g.fillStyle = base;
    g.fillRect(0, 0, w, h);
    const rand = rng(5);
    g.globalAlpha = 0.06;
    for (let i = 0; i < 40; i++) {
      g.fillStyle = rand() > 0.5 ? '#000' : '#fff';
      g.fillRect(rand() * w, rand() * h, rand() * w * 0.4, 1 + rand() * 3);
    }
    g.globalAlpha = 1;
    if (extra) extra(g, S, w, h);
    for (const [x, z, r] of pads) {
      g.fillStyle = pad;
      g.beginPath();
      g.arc(x * S, z * S, r * S, 0, Math.PI * 2);
      g.fill();
      g.fillStyle = '#1a1a1a';
      g.beginPath();
      g.arc(x * S, z * S, r * S * 0.45, 0, Math.PI * 2);
      g.fill();
    }
    for (const [text, x, z, size, color = '#f4f4f0', rot = 0] of labels) {
      g.save();
      g.translate(x * S, z * S);
      g.rotate(rot);
      g.fillStyle = color;
      g.font = `600 ${Math.round(size * S)}px "Helvetica Neue", Arial, sans-serif`;
      g.textAlign = 'center';
      g.textBaseline = 'middle';
      g.fillText(text, 0, 0);
      g.restore();
    }
  });
}

function nanoTexture() {
  const pads = [];
  for (let i = 0; i < 24; i++) {
    const x = 0.6 + i * PITCH;
    pads.push([x, 0.15, 0.07], [x, 1.95, 0.07]);
  }
  return pcbTexture(7.5, 2.1, {
    base: '#b23a2c',
    pads,
    labels: [
      ['AVR128DB48', 2.6, 0.62, 0.2],
      ['CURIOSITY NANO', 2.6, 1.5, 0.13],
      ['DEBUGGER', 6.4, 1.55, 0.1],
    ],
    extra: (g, S) => {
      g.strokeStyle = 'rgba(255,255,255,0.75)';
      g.lineWidth = 2;
      g.strokeRect(5.65 * S, 0.45 * S, 1.5 * S, 0.95 * S);
      g.strokeStyle = 'rgba(0,0,0,0.18)';
      g.lineWidth = 1.5;
      for (let i = 0; i < 16; i++) {
        g.beginPath();
        g.moveTo((3.4 + i * 0.12) * S, 0.35 * S);
        g.lineTo((3.8 + i * 0.1) * S, 1.75 * S);
        g.stroke();
      }
    },
  });
}

// SparkFun Pro Micro ESP32-C3: red 0.7 x 1.3 inch board, 12 pins per side, USB-C at one end,
// ESP32-C3 MINI-1 module with its antenna at the other end.
function proMicroTexture() {
  const pads = [];
  for (let i = 0; i < 12; i++) pads.push([0.25 + i * PITCH, 0.13, 0.065], [0.25 + i * PITCH, 1.67, 0.065]);
  return pcbTexture(3.3, 1.8, {
    base: '#c3302d',
    pads,
    labels: [
      ['ESP32-C3', 1.0, 0.62, 0.15],
      ['Pro Micro', 1.0, 1.12, 0.12],
    ],
    extra: (g, S) => {
      g.strokeStyle = 'rgba(255,255,255,0.7)';
      g.lineWidth = 1.5;
      g.strokeRect(1.95 * S, 0.33 * S, 1.25 * S, 1.12 * S);
    },
  });
}

function driverTexture() {
  const pads = [];
  for (let i = 0; i < 8; i++) pads.push([0.3 + i * PITCH, 0.15, 0.065], [0.3 + i * PITCH, 1.85, 0.065]);
  return pcbTexture(2.6, 2.0, { base: '#1b2233', pads, S: 128 });
}

function lcdPcbTexture() {
  const pads = [];
  for (let i = 0; i < 10; i++) pads.push([5.35, 0.56 + i * PITCH, 0.07]);
  return pcbTexture(5.6, 3.4, {
    base: '#1e2d4f',
    pads,
    labels: [
      ['adafruit', 0.22, 2.5, 0.17, '#e8e8e8', -Math.PI / 2],
      ['1.8" TFT 160x128', 0.22, 1.1, 0.14, '#e8e8e8', -Math.PI / 2],
    ],
  });
}

function supplyTexture() {
  const pads = [];
  for (let x = 2.55; x < 4.5; x += PITCH) for (let z = 0.4; z < 3.2; z += PITCH) pads.push([x, z, 0.06]);
  return pcbTexture(4.65, 3.5, {
    base: '#22803a',
    pads,
    labels: [
      ['Vin 6.5V-9V', 1.3, 3.3, 0.18, '#f0f0f0'],
      ['GND', 1.75, 0.85, 0.12, '#f0f0f0'],
      ['3.3V', 1.75, 2.3, 0.12, '#f0f0f0'],
    ],
  });
}

function perfboardTexture() {
  const pads = [];
  for (let x = 0.2; x < 3.9; x += PITCH) for (let z = 0.2; z < 5.5; z += PITCH) pads.push([x, z, 0.06]);
  return pcbTexture(4.0, 5.6, { base: '#2c5a3c', pads, S: 80 });
}

// AA cell wrap: black body with a copper band at the positive end (canvas top is the + end).
function aaCellTexture() {
  return canvasTexture(256, 512, (g, w, h) => {
    const grad = g.createLinearGradient(0, 0, w, 0);
    grad.addColorStop(0, '#0d0d0d');
    grad.addColorStop(0.5, '#1c1c1c');
    grad.addColorStop(1, '#0d0d0d');
    g.fillStyle = grad;
    g.fillRect(0, 0, w, h);
    const cu = g.createLinearGradient(0, 0, w, 0);
    cu.addColorStop(0, '#7a4420');
    cu.addColorStop(0.5, '#c27a3c');
    cu.addColorStop(1, '#7a4420');
    g.fillStyle = cu;
    g.fillRect(0, 0, w, h * 0.3);
    g.fillStyle = '#d9a95a';
    g.fillRect(0, h * 0.3, w, h * 0.012);
    g.save();
    g.translate(w * 0.5, h * 0.66);
    g.rotate(-Math.PI / 2);
    g.font = 'bold 46px "Helvetica Neue", Arial, sans-serif';
    g.textAlign = 'center';
    g.textBaseline = 'middle';
    g.fillStyle = 'rgba(240,240,236,0.85)';
    g.fillText('AA 1.5V', 0, 0);
    g.restore();
  });
}

// Text decal for the 9 V battery face, white letters on a clear background.
function nineVoltDecal() {
  return canvasTexture(128, 512, (g, w, h) => {
    g.clearRect(0, 0, w, h);
    g.save();
    g.translate(w * 0.5, h * 0.5);
    g.rotate(-Math.PI / 2);
    g.font = 'bold 76px "Helvetica Neue", Arial, sans-serif';
    g.textAlign = 'center';
    g.textBaseline = 'middle';
    g.fillStyle = 'rgba(238,238,232,0.95)';
    g.fillText('DURACELL', 0, 0);
    g.restore();
  });
}

// Fine woven mesh for the ultrasonic cans.
function meshTexture() {
  return canvasTexture(64, 64, (g, w, h) => {
    g.fillStyle = '#17181a';
    g.fillRect(0, 0, w, h);
    g.strokeStyle = 'rgba(150,154,160,0.55)';
    g.lineWidth = 1;
    for (let i = 0; i <= w; i += 4) {
      g.beginPath();
      g.moveTo(i + 0.5, 0);
      g.lineTo(i + 0.5, h);
      g.stroke();
      g.beginPath();
      g.moveTo(0, i + 0.5);
      g.lineTo(w, i + 0.5);
      g.stroke();
    }
  }, { repeat: [4, 4] });
}

function defaultLcdTexture() {
  // A quiet stand in screen. Pass lcdImage to show the real firmware sprites.
  const t = canvasTexture(128, 160, (g, w, h) => {
    const grad = g.createLinearGradient(0, 0, 0, h);
    grad.addColorStop(0, '#8fd3f7');
    grad.addColorStop(1, '#6fb9e6');
    g.fillStyle = grad;
    g.fillRect(0, 0, w, h);
    g.fillStyle = '#10141c';
    g.font = 'bold 15px monospace';
    g.textAlign = 'center';
    g.fillText('WAITING', w / 2, 30);
    g.fillStyle = 'rgba(255,255,255,0.65)';
    g.beginPath();
    g.arc(w / 2, 92, 26, 0, Math.PI * 2);
    g.fill();
    g.fillStyle = '#58b04a';
    g.fillRect(0, 128, w, 32);
  });
  t.magFilter = THREE.NearestFilter;
  t.wrapS = t.wrapT = THREE.ClampToEdgeWrapping;
  return t;
}

function radialShadowTexture() {
  return canvasTexture(256, 256, (g, w, h) => {
    const grad = g.createRadialGradient(w / 2, h / 2, 0, w / 2, h / 2, w / 2);
    grad.addColorStop(0, 'rgba(0,0,0,0.62)');
    grad.addColorStop(0.45, 'rgba(0,0,0,0.38)');
    grad.addColorStop(0.75, 'rgba(0,0,0,0.12)');
    grad.addColorStop(1, 'rgba(0,0,0,0)');
    g.fillStyle = grad;
    g.fillRect(0, 0, w, h);
  }, { srgb: false });
}

function screenHaloTexture() {
  // A soft glow around a screen shaped hole, made with shadowBlur so it works in every browser.
  const t = canvasTexture(256, 320, (g, w, h) => {
    // The plane is three times the screen width and 2.5 times its height, screen in the middle.
    const ix = 86;
    const iy = 97;
    g.shadowColor = 'rgba(255,255,255,1)';
    g.shadowBlur = 64;
    g.shadowOffsetX = 2000;
    g.fillStyle = '#fff';
    g.fillRect(ix - 2000, iy, w - ix * 2, h - iy * 2);
    g.shadowColor = 'transparent';
    g.globalCompositeOperation = 'destination-out';
    g.fillRect(ix + 3, iy + 3, w - ix * 2 - 6, h - iy * 2 - 6);
  }, { srgb: false });
  t.wrapS = t.wrapT = THREE.ClampToEdgeWrapping;
  return t;
}

// Average color of an image, used to tint the screen glow. Returns null when the image is not readable.
function averageColor(image) {
  try {
    const c = makeCanvas(8, 10);
    const g = c.getContext('2d', { willReadFrequently: true });
    g.drawImage(image, 0, 0, 8, 10);
    const d = g.getImageData(0, 0, 8, 10).data;
    let r = 0;
    let gr = 0;
    let b = 0;
    for (let i = 0; i < d.length; i += 4) {
      r += d[i];
      gr += d[i + 1];
      b += d[i + 2];
    }
    const n = d.length / 4;
    return new THREE.Color().setRGB(r / n / 255, gr / n / 255, b / n / 255, THREE.SRGBColorSpace);
  } catch {
    return null;
  }
}

// ---------------------------------------------------------------------------------------------
// Shared materials, created once per page. Names starting with p are prototypes: each robot gets
// its own copy, because those fade (shell, wires) or change texture (screen).

const WIRE_COLORS = {
  red: 0xd7262b, orange: 0xf07b22, yellow: 0xe9c53a, green: 0x3c9a56, teal: 0x1fa6a0, blue: 0x2d64d8,
  purple: 0x7b4bc4, white: 0xededed, black: 0x1a1a1c, grey: 0x8a8c90, brown: 0x7a4a2a,
};

let SHARED = null;
function shared() {
  if (SHARED) return SHARED;
  const phys = (o) => new THREE.MeshPhysicalMaterial(o);
  const std = (o) => new THREE.MeshStandardMaterial(o);
  const lines45 = printLinesTexture(45, 4, 60);
  lines45.repeat.set(0.4, 0.4);
  const lines0 = printLinesTexture(0, 4, 55, 13);
  lines0.repeat.set(0.4, 0.4);
  const lines90 = printLinesTexture(90, 4, 55, 17);
  lines90.repeat.set(10, 1);
  const tread = treadTextures();
  const bb = breadboardTextures();
  const pla = (color, bumpMap, extra = {}) => phys({ color, roughness: 0.62, metalness: 0, bumpMap, bumpScale: 0.3, sheen: 0.25, sheenRoughness: 0.6, sheenColor: new THREE.Color(0xffffff), ...extra });
  const M = {
    plate: pla(0xedece8, lines45),
    bladePla: pla(0xebeae5, lines0, { roughness: 0.55 }),
    blackPla: phys({ color: 0x151619, roughness: 0.55, metalness: 0, clearcoat: 0.15, clearcoatRoughness: 0.6 }),
    rubber: std({ color: 0xffffff, map: tread.map, bumpMap: tread.bump, bumpScale: 2.4, roughness: 0.86, metalness: 0 }),
    rimBlue: phys({ color: 0x1b80c8, roughness: 0.32, metalness: 0.05, clearcoat: 0.5, clearcoatRoughness: 0.25 }),
    rimDeep: phys({ color: 0x14507e, roughness: 0.45, metalness: 0, clearcoat: 0.3, clearcoatRoughness: 0.4 }),
    rimLip: phys({ color: 0xcfe3ec, roughness: 0.3, metalness: 0.2, clearcoat: 0.4, clearcoatRoughness: 0.3 }),
    alu: std({ color: 0xc0c4ca, roughness: 0.42, metalness: 1 }),
    steel: std({ color: 0xd2d5da, roughness: 0.34, metalness: 1 }),
    zinc: std({ color: 0xa9adb2, roughness: 0.4, metalness: 1 }),
    darkSteel: std({ color: 0x7c8088, roughness: 0.35, metalness: 1 }),
    brass: std({ color: 0xc9a05a, roughness: 0.38, metalness: 1 }),
    copper: std({ color: 0xb3692f, roughness: 0.36, metalness: 1 }),
    gold: std({ color: 0xe6bd68, roughness: 0.4, metalness: 1 }),
    chip: phys({ color: 0x18181b, roughness: 0.42, metalness: 0, clearcoat: 0.3, clearcoatRoughness: 0.4 }),
    header: std({ color: 0x0d0d0f, roughness: 0.5, metalness: 0 }),
    hole: std({ color: 0x050506, roughness: 1, metalness: 0 }),
    breadboard: std({ color: 0xffffff, map: bb.map, bumpMap: bb.bump, bumpScale: 1.2, roughness: 0.72, metalness: 0 }),
    breadboardBody: std({ color: 0xe7e3d6, roughness: 0.7, metalness: 0 }),
    encoderPcb: phys({ color: 0x1d6b3c, roughness: 0.42, metalness: 0, clearcoat: 0.35, clearcoatRoughness: 0.45 }),
    whitePlastic: std({ color: 0xe8e6e0, roughness: 0.45, metalness: 0 }),
    capBlue: phys({ color: 0x3f8fd8, roughness: 0.35, metalness: 0, clearcoat: 0.6, clearcoatRoughness: 0.3 }),
    smd: std({ color: 0xb59a73, roughness: 0.5, metalness: 0 }),
    nylon: std({ color: 0xece8dc, roughness: 0.55, metalness: 0 }),
    holder: phys({ color: 0x1a1b1d, roughness: 0.6, metalness: 0, clearcoat: 0.1 }),
    aaCell: phys({ map: aaCellTexture(), roughness: 0.32, metalness: 0.35, clearcoat: 0.5, clearcoatRoughness: 0.3 }),
    nineVolt: phys({ color: 0x17171a, roughness: 0.4, metalness: 0.1, clearcoat: 0.4, clearcoatRoughness: 0.35 }),
    nineVoltBand: std({ color: 0xb4692f, roughness: 0.32, metalness: 0.9 }),
    nineVoltText: std({ map: nineVoltDecal(), transparent: true, alphaTest: 0.3, roughness: 0.5, depthWrite: false }),
    tapeBlue: phys({ color: 0x2443a8, roughness: 0.25, metalness: 0, clearcoat: 0.8, clearcoatRoughness: 0.2 }),
    tapeYellow: std({ color: 0xe6d25a, roughness: 0.8, metalness: 0 }),
    tapeSpacer: phys({ color: 0xd2c860, roughness: 0.42, metalness: 0, clearcoat: 0.5, clearcoatRoughness: 0.4 }),
    lcdFrame: std({ color: 0xd8dade, roughness: 0.38, metalness: 0.85 }),
    lcdBezel: phys({ color: 0x070708, roughness: 0.2, metalness: 0, clearcoat: 1, clearcoatRoughness: 0.16 }),
    led: std({ color: 0xffe9a8, emissive: 0xffd23a, emissiveIntensity: 2.2, roughness: 0.3 }),
    ledRed: std({ color: 0xffb0a8, emissive: 0xff2a2a, emissiveIntensity: 2.4, roughness: 0.3 }),
    ledGreen: std({ color: 0xbff7cf, emissive: 0x47ff8c, emissiveIntensity: 2.0, roughness: 0.3 }),
    pcbEdgeRed: std({ color: 0xa8302a, roughness: 0.45 }),
    pcbEdgeBlack: std({ color: 0x141416, roughness: 0.45 }),
    pcbEdgeNavy: std({ color: 0x1e2d4f, roughness: 0.45 }),
    pcbEdgeGreen: std({ color: 0x1d6b33, roughness: 0.45 }),
    sonarPcb: phys({ color: 0x1f3460, roughness: 0.42, metalness: 0, clearcoat: 0.35 }),
    canMesh: std({ color: 0xffffff, map: meshTexture(), roughness: 0.55, metalness: 0.5 }),
  };
  const board = (map) => phys({ map, roughness: 0.42, metalness: 0.05, clearcoat: 0.35, clearcoatRoughness: 0.5 });
  M.nanoTop = board(nanoTexture());
  M.espTop = board(proMicroTexture());
  M.driverTop = board(driverTexture());
  M.lcdPcbTop = board(lcdPcbTexture());
  M.supplyTop = board(supplyTexture());
  M.perfTop = board(perfboardTexture());
  M.shadow = new THREE.MeshBasicMaterial({ map: radialShadowTexture(), transparent: true, depthWrite: false, toneMapped: false });

  // Prototypes, copied per robot.
  M.pScreen = std({ color: 0x000000, emissive: 0xffffff, roughness: 0.16, metalness: 0 });
  M.pHalo = new THREE.MeshBasicMaterial({ color: 0x8fd3f7, transparent: true, blending: THREE.AdditiveBlending, depthWrite: false, toneMapped: false });
  M.pWindowHalo = M.pHalo.clone();
  const shellPla = (color, bumpMap) => pla(color, bumpMap, { roughness: 0.65, side: THREE.DoubleSide });
  M.pShellTop = shellPla(0xecece9, lines45);
  M.pShellWall = shellPla(0xecece9, lines0);
  M.pCover = shellPla(0xeeeeeb, lines90);
  M.pShellDark = std({ color: 0x08080a, roughness: 0.9, metalness: 0 });
  M.pShellGroove = std({ color: 0x8c8c89, roughness: 0.9, metalness: 0 });
  M.pShellPanel = phys({ color: 0x050506, roughness: 0.2, metalness: 0, clearcoat: 1, clearcoatRoughness: 0.12 });
  M.pShellShade = new THREE.MeshBasicMaterial({ color: 0x000000, transparent: true, depthWrite: false, toneMapped: false, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2 });
  M.pWires = {};
  for (const [k, c] of Object.entries(WIRE_COLORS)) {
    M.pWires[k] = phys({ color: c, roughness: 0.38, metalness: 0, clearcoat: 0.7, clearcoatRoughness: 0.25 });
  }
  M.pHousing = phys({ color: 0x111113, roughness: 0.45, clearcoat: 0.3 });
  M.pSleeve = phys({ color: 0x8a5ad8, roughness: 0.3, metalness: 0, clearcoat: 0.8, transparent: true, opacity: 0.72 });
  M.pBarrel = phys({ color: 0x141416, roughness: 0.5, clearcoat: 0.2 });

  for (const m of [M.shadow, M.led, M.ledRed, M.ledGreen, M.pScreen, M.pHalo, M.pWindowHalo, M.nineVoltText, M.pShellShade]) m.userData.noShadow = true;
  SHARED = M;
  return M;
}

// ---------------------------------------------------------------------------------------------
// Part cache. Each part is built once per detail level as a template, then cloned per robot.
// Clones share geometry. dispose() releases a template when its last robot is gone.

const PART_CACHE = new Map();
function cachedPart(key, build) {
  let e = PART_CACHE.get(key);
  if (!e) {
    e = { group: build(), users: 0 };
    PART_CACHE.set(key, e);
  }
  e.users++;
  return e.group.clone(true);
}
function releasePart(key) {
  const e = PART_CACHE.get(key);
  if (!e) return;
  e.users--;
  if (e.users > 0) return;
  e.group.traverse((o) => {
    if (o.isMesh) o.geometry.dispose();
  });
  PART_CACHE.delete(key);
}

// ---------------------------------------------------------------------------------------------
// Geometry pieces

function panHeadScrew(b, mat, socketMat, x, y, z, rot = [0, 0, 0], size = 1) {
  const head = new THREE.LatheGeometry([
    new THREE.Vector2(0, 0), new THREE.Vector2(0.27, 0), new THREE.Vector2(0.28, 0.05),
    new THREE.Vector2(0.25, 0.11), new THREE.Vector2(0.16, 0.15), new THREE.Vector2(0, 0.16),
  ].map((v) => v.multiplyScalar(size)), 16);
  const m = compose([x, y, z], rot);
  b.addMatrix(head, mat, m);
  // Cross recess
  b.addMatrix(box(0.26 * size, 0.04, 0.05 * size), socketMat, m.clone().multiply(compose([0, 0.155 * size, 0])));
  b.addMatrix(box(0.05 * size, 0.04, 0.26 * size), socketMat, m.clone().multiply(compose([0, 0.155 * size, 0])));
}

function hexBolt(b, mat, x, y, z, rot, d) {
  const m = compose([x, y, z], rot);
  b.addMatrix(cyl(d * 0.62, d * 0.62, 0.05, 20), mat, m.clone().multiply(compose([0, 0.025, 0])));
  b.addMatrix(cyl(d / 2, d / 2, 0.2, 6), mat, m.clone().multiply(compose([0, 0.15, 0])));
}

function qfp(b, M, x, y, z, size, pins, h = 0.1, rotY = 0) {
  const base = compose([x, y, z], [0, rotY, 0]);
  const at = (px, py, pz, r = [0, 0, 0]) => base.clone().multiply(compose([px, py, pz], r));
  b.addMatrix(rbox(size, h, size, 0.015, 1), M.chip, at(0, h / 2, 0));
  const lead = box(0.03, 0.025, 0.09);
  const n = pins / 4;
  const span = size * 0.78;
  for (let i = 0; i < n; i++) {
    const t = -span / 2 + (i / (n - 1)) * span;
    b.addMatrix(lead, M.gold, at(t, 0.02, -size / 2 - 0.04));
    b.addMatrix(lead, M.gold, at(t, 0.02, size / 2 + 0.04));
    b.addMatrix(lead, M.gold, at(-size / 2 - 0.04, 0.02, t, [0, Math.PI / 2, 0]));
    b.addMatrix(lead, M.gold, at(size / 2 + 0.04, 0.02, t, [0, Math.PI / 2, 0]));
  }
}

// Board on the breadboard, long axis along Z. Returns a helper that maps board coordinates to robot
// space: a runs along the board from its +Z end, c runs across from its rear edge, h is height above
// the top of the PCB. The texture canvas uses the same a (canvas x) and c (canvas y).
function zBoard(b, M, { cx, cz, L, W, yb = PCB_Y, top, edge }) {
  const yt = yb + 0.16;
  b.add(box(W, 0.16, L), edge, [cx, yb + 0.08, cz]);
  const plane = new THREE.PlaneGeometry(L, W);
  plane.rotateX(-Math.PI / 2);
  plane.rotateY(Math.PI / 2);
  b.add(plane, top, [cx, yt + 0.002, cz]);
  return (a, h, c) => [cx - W / 2 + c, yt + h, cz + L / 2 - a];
}

// Header strip under a z board: pins from the breadboard top up through the PCB.
function zHeader(b, M, at, a0, c, count) {
  const pin = box(0.064, 1, 0.064);
  for (let i = 0; i < count; i++) {
    const p = at(a0 + i * PITCH, 0, c);
    const y0 = BB_TOP;
    const y1 = p[1] + 0.14;
    b.add(pin, M.gold, [p[0], (y0 + y1) / 2, p[2]], [0, 0, 0], [1, y1 - y0, 1]);
  }
  const s = at(a0, 0, c);
  const e = at(a0 + (count - 1) * PITCH, 0, c);
  b.add(rbox(0.25, 0.25, count * PITCH, 0.02, 1), M.header, [s[0], PCB_Y - 0.125, (s[2] + e[2]) / 2]);
}

// ---------------------------------------------------------------------------------------------
// Parts

function buildChassis(M, detail) {
  const b = new Builder();
  const seg = detail === 'low' ? 4 : 8;
  const shape = rectShape(DIMS.deckRear + 0.05, DIMS.deckFront - 0.05, -DIMS.deckHalfWidth + 0.05, DIMS.deckHalfWidth - 0.05, 0.65, seg);
  const holes = [];
  const round = (x, z, r) => {
    const p = new THREE.Path();
    p.absarc(x, -z, r + 0.05, 0, Math.PI * 2, true);
    shape.holes.push(p);
    holes.push({ x, z });
  };
  const square = (x, z, s) => {
    const h = s / 2 + 0.05;
    shape.holes.push(new THREE.Path([toV2([x - h, z - h]), toV2([x + h, z - h]), toV2([x + h, z + h]), toV2([x - h, z + h])]));
    holes.push({ x, z });
  };
  for (const sz of [-1, 1]) {
    const z = sz * 7.0;
    round(-7.6, z, 0.225);
    square(-6.7, z, 0.55);
    square(-5.6, z, 0.55);
    round(7.3, z, 0.225);
    square(6.4, z, 0.55);
  }
  b.add(extrudeUp(shape, DECK_BOTTOM, DECK_TOP, 0.05, seg * 2), M.plate);
  // Motor brackets under the plate, with their screws on top.
  for (const s of [-1, 1]) {
    b.add(rbox(2.8, 0.16, 2.5, 0.05, 1), M.alu, [0, DECK_BOTTOM - 0.08, s * 7.25]);
    const plate = new THREE.Shape();
    plate.moveTo(-1.4, DECK_BOTTOM - 0.1);
    plate.lineTo(1.4, DECK_BOTTOM - 0.1);
    plate.lineTo(1.4, R - 0.3);
    plate.absarc(0, R, 1.4, -0.2, Math.PI + 0.2, true);
    plate.lineTo(-1.4, DECK_BOTTOM - 0.1);
    const hole = new THREE.Path();
    hole.absarc(0, R, 0.5, 0, Math.PI * 2, false);
    plate.holes.push(hole);
    const pg = new THREE.ExtrudeGeometry(plate, { depth: 0.16, bevelEnabled: true, bevelThickness: 0.02, bevelSize: 0.02, bevelSegments: 1, curveSegments: 12 });
    pg.translate(0, 0, -0.08);
    b.add(pg, M.alu, [0, 0, s * 8.45]);
    for (const x of [-1.0, 1.0]) panHeadScrew(b, M.steel, M.header, x, DECK_TOP, s * 7.3, [0, 0, 0], 0.7);
  }
  const group = b.build();
  group.userData.holes = holes;
  return group;
}

const BLADE_Y0 = 0.55;
const BLADE_TIP_Z = 10.2;
const CAN_Y = 2.35;

function bladeOutline() {
  // Top view of the blade: flat center, wings angled forward, filleted bends. The extrude bevel adds
  // 0.05 all round, so the outline is drawn 0.05 inside the final faces.
  const F = DIMS.bladeFace - 0.05;
  const T = 0.3;
  const front = filletPolygon([[DIMS.bladeTip - 0.05, -BLADE_TIP_Z], [F, -7.45], [F, 7.45], [DIMS.bladeTip - 0.05, BLADE_TIP_Z]], [0, 0.45, 0.45, 0], 6);
  const back = front.map((p, i) => {
    const a = front[Math.max(0, i - 1)];
    const b = front[Math.min(front.length - 1, i + 1)];
    let tx = b[0] - a[0];
    let tz = b[1] - a[1];
    const l = Math.hypot(tx, tz) || 1;
    tx /= l;
    tz /= l;
    let nx = tz;
    let nz = -tx;
    if (nx < 0) {
      nx = -nx;
      nz = -nz;
    }
    return [p[0] - nx * T, p[1] - nz * T];
  });
  return [...front, ...back.reverse()];
}

function buildBlade(M) {
  const b = new Builder();
  const F = DIMS.bladeFace;
  const y0 = BLADE_Y0;
  const y1 = y0 + DIMS.bladeHeight;
  b.add(extrudeUp(new THREE.Shape(bladeOutline().map(toV2)), y0, y1, 0.05), M.bladePla);
  // Sensor pad around the cans, very slightly raised
  b.add(rbox(0.2, 1.7, 3.7, 0.04, 1), M.bladePla, [F - 0.02, CAN_Y - 0.1, 0]);
  // Chamfered bezel rings for the two cans
  const bezel = latheX([[0.6, 0], [0.78, 0], [0.78, 0.07], [0.72, 0.13], [0.6, 0.13]], 28);
  for (const z of [-0.925, 0.925]) b.add(bezel, M.bladePla, [F + 0.05, CAN_Y, z]);
  // Screws on the face. The top left one, seen from the front, is a hex bolt.
  for (const [z, y, size] of [[2.45, 3.75, 0.62], [2.45, 1.4, 0.62], [-2.45, 1.4, 0.62], [3.75, 1.35, 0.8], [-3.75, 1.35, 0.8]]) {
    panHeadScrew(b, M.zinc, M.darkSteel, F, y, z, TO_X, size);
  }
  hexBolt(b, M.zinc, F, 3.75, -2.45, TO_X, 0.5);
  // Two open holes near the top corners of the face
  const hole = new THREE.CircleGeometry(0.125, 14);
  hole.rotateY(Math.PI / 2);
  for (const z of [3.75, -3.75]) b.add(hole, M.hole, [F + 0.004, 3.85, z]);
  // Flat top flange from the blade back to the plate front edge, level with the plate, so the plate
  // and the breadboard run straight into the blade as in the photos.
  const flangeX0 = DIMS.deckFront - 0.02;
  const flangeX1 = F - 0.38;
  b.add(rbox(flangeX1 - flangeX0, DECK_TOP - DECK_BOTTOM - 0.01, 14.6, 0.06, 2), M.bladePla, [(flangeX0 + flangeX1) / 2, (DECK_TOP + DECK_BOTTOM - 0.01) / 2, 0]);
  // Hidden L brackets from the back of the blade to the underside of the flange and the plate
  for (const s of [-1, 1]) {
    b.add(rbox(0.3, 3.7, 1.0, 0.05, 1), M.bladePla, [F - 0.55, 2.85, s * 3.6]);
    b.add(rbox(3.4, 0.3, 1.0, 0.05, 1), M.bladePla, [7.9, DECK_BOTTOM - 0.15, s * 3.6]);
  }
  return b.build();
}

// Two can ultrasonic style module behind the blade face. It is on the robot, the firmware does not read it.
function buildSensor(M) {
  const b = new Builder();
  const F = DIMS.bladeFace;
  for (const z of [-0.925, 0.925]) {
    b.add(cyl(0.6, 0.6, 1.2, 28), M.alu, [F - 0.48, CAN_Y, z], TO_X);
    b.add(latheX([[0.6, 0], [0.6, 0.02], [0.5, 0.06], [0.5, 0.07]], 28), M.alu, [F + 0.12, CAN_Y, z]);
    const face = new THREE.CircleGeometry(0.5, 28);
    face.rotateY(Math.PI / 2);
    b.add(face, M.canMesh, [F + 0.16, CAN_Y, z]);
  }
  b.add(rbox(0.16, 1.7, 3.8, 0.03, 1), M.sonarPcb, [F - 1.16, CAN_Y, 0]);
  b.add(rbox(0.3, 0.3, 4 * PITCH, 0.02, 1), M.header, [F - 1.16, CAN_Y + 1.0, 0]);
  for (let k = 0; k < 4; k++) b.add(box(0.064, 0.6, 0.064), M.gold, [F - 1.16, CAN_Y + 1.25, (k - 1.5) * PITCH]);
  b.add(rbox(0.2, 0.36, 0.9, 0.08, 2), M.steel, [F - 1.32, CAN_Y, 0]);
  return b.build();
}

function wheelGeometry(builder, M, detail) {
  const rs = detail === 'low' ? 1 : 2;
  // Built in wheel local space for the right wheel: axle along Z, outer face toward +Z.
  const seg = detail === 'low' ? 40 : 72;
  const prof = [[2.62, -1.35], [2.95, -1.35], [3.1, -1.28], [3.2, -1.12], [3.25, -0.85], [3.25, 0.85], [3.2, 1.12], [3.1, 1.28], [2.95, 1.35], [2.62, 1.35]];
  const tire = new THREE.LatheGeometry(prof.map(([r, y]) => new THREE.Vector2(r, y)), seg);
  // Lathe v counts profile points, remap it to arc length so the tread is not stretched.
  const L = [0];
  for (let j = 1; j < prof.length; j++) L.push(L[j - 1] + Math.hypot(prof[j][0] - prof[j - 1][0], prof[j][1] - prof[j - 1][1]));
  const uv = tire.attributes.uv;
  const n = prof.length - 1;
  for (let k = 0; k < uv.count; k++) uv.setY(k, L[Math.round(uv.getY(k) * n)] / L[n]);
  tire.rotateX(Math.PI / 2);
  builder.add(tire, M.rubber);
  // Blue rim: flange, pale lip ring, a short dish down to the spokes, then a deep, darker well behind them.
  builder.add(latheZ([[2.68, 1.25], [2.68, 1.34], [2.34, 1.36]], seg), M.rimBlue);
  builder.add(latheZ([[2.34, 1.36], [2.33, 1.41], [2.18, 1.41], [2.17, 1.33]], seg), M.rimLip);
  builder.add(latheZ([[2.17, 1.33], [2.12, 1.12], [2.1, 0.7]], seg), M.rimBlue);
  builder.add(latheZ([[2.1, 0.7], [2.1, -0.4], [2.12, -1.1]], seg), M.rimDeep);
  // Inboard disc, dark in the well and blue on the inner face
  builder.add(latheZ([[2.12, -0.95], [0.5, -0.95]], seg), M.rimDeep);
  builder.add(latheZ([[0.5, -1.1], [2.62, -1.1]], seg), M.rimBlue);
  // Five pairs of wide curved spokes from the hub to the dish. Each blade sweeps about 25 degrees and
  // widens toward the rim. Their faces sit close under the lip, so they read from a low angle.
  const blades = [];
  const steps = detail === 'low' ? 6 : 12;
  for (let i = 0; i < 5; i++) {
    const a0 = (i / 5) * Math.PI * 2 + 0.3;
    for (const d of [-1, 1]) {
      const left = [];
      const right = [];
      for (let k = 0; k <= steps; k++) {
        const t = k / steps;
        const r = 0.56 + t * 1.6;
        const a = a0 + d * (0.07 + 0.25 * t) + 0.42 * t * t;
        const w = (0.2 + 0.3 * t) / 2;
        // Tangent of the centerline in the plane, for the blade edges
        const dr = 1.6;
        const da = d * 0.25 + 0.84 * t;
        const tx = Math.cos(a) * dr - Math.sin(a) * r * da;
        const ty = Math.sin(a) * dr + Math.cos(a) * r * da;
        const l = Math.hypot(tx, ty);
        const nx = -ty / l;
        const ny = tx / l;
        const cx = Math.cos(a) * r;
        const cy = Math.sin(a) * r;
        left.push(new THREE.Vector2(cx + nx * w, cy + ny * w));
        right.push(new THREE.Vector2(cx - nx * w, cy - ny * w));
      }
      const shape = new THREE.Shape([...left, ...right.reverse()]);
      const g = new THREE.ExtrudeGeometry(shape, { depth: 0.42, bevelEnabled: true, bevelThickness: 0.04, bevelSize: 0.035, bevelSegments: rs, curveSegments: 4 });
      // Tilt the faces: the outer ends rise toward the lip.
      const pos = g.attributes.position;
      for (let k = 0; k < pos.count; k++) {
        const r = Math.hypot(pos.getX(k), pos.getY(k));
        pos.setZ(k, pos.getZ(k) + 0.55 + Math.min(1, Math.max(0, (r - 0.56) / 1.6)) * 0.12);
      }
      g.deleteAttribute('normal');
      blades.push(g.toNonIndexed());
      g.dispose();
    }
  }
  const spokes = mergeGeometries(blades, false);
  blades.forEach((g) => g.dispose());
  spokes.computeVertexNormals();
  builder.add(spokes, M.rimBlue);
  builder.add(cyl(0.62, 0.66, 2.1, 28), M.rimBlue, [0, 0, 0.0], TO_Z);
  builder.add(latheZ([[0.62, 1.05], [0.6, 1.1], [0.45, 1.16], [0, 1.17]], 28), M.rimBlue);
  builder.add(cyl(0.16, 0.16, 0.05, 6), M.darkSteel, [0, 0, 1.17], TO_Z);
}

function buildWheel(M, side, detail) {
  const b = new Builder();
  wheelGeometry(b, M, detail);
  const group = new THREE.Group();
  const spin = new THREE.Group();
  spin.name = 'spin';
  const inner = b.build();
  // The left wheel is the right one turned half a turn about Y, so its outer face points to -Z.
  if (side < 0) inner.rotation.y = Math.PI;
  spin.add(inner);
  group.add(spin);
  group.position.set(0, R, (side * DIMS.wheelSpacing) / 2);
  return group;
}

function buildMotor(M, side) {
  const s = side;
  const b = new Builder();
  b.add(cyl(0.2, 0.2, 2.1, 16), M.steel, [0, R, s * 9.35], TO_Z);
  // Silver hex coupler between the gearbox and the wheel
  b.add(cyl(0.275, 0.275, 0.62, 6), M.steel, [0, R, s * 8.5], TO_Z);
  b.add(cyl(1.25, 1.25, 2.0, 40), M.alu, [0, R, s * 7.2], TO_Z);
  for (const z of [6.6, 7.2, 7.8]) b.add(cyl(1.265, 1.265, 0.05, 40), M.darkSteel, [0, R, s * z], TO_Z);
  b.add(cyl(1.27, 1.27, 0.14, 40), M.darkSteel, [0, R, s * 6.17], TO_Z);
  b.add(cyl(1.2, 1.2, 3.0, 40), M.steel, [0, R, s * 4.63], TO_Z);
  const slot = rbox(0.5, 0.06, 0.32, 0.03, 1);
  for (let i = 0; i < 4; i++) {
    const a = (i / 4) * Math.PI * 2 + Math.PI / 4;
    b.add(slot, M.header, [0, R + Math.sin(a) * 1.19, s * 3.6]);
  }
  b.add(cyl(1.15, 1.18, 0.24, 40), M.blackPla, [0, R, s * 3.0], TO_Z);
  return b.build();
}

function buildEncoder(M, side) {
  const s = side;
  const b = new Builder();
  b.add(cyl(1.38, 1.38, 0.16, 40), M.encoderPcb, [0, R, s * 2.81], TO_Z);
  b.add(rbox(1.7, 1.2, 0.16, 0.12, 1), M.encoderPcb, [0, R - 1.25, s * 2.81]);
  b.add(cyl(0.72, 0.72, 0.3, 32), M.chip, [0, R, s * 2.58], TO_Z);
  b.add(cyl(0.18, 0.18, 0.34, 12), M.steel, [0, R, s * 2.56], TO_Z);
  for (const a of [0.6, 2.2]) b.add(box(0.22, 0.22, 0.08), M.chip, [Math.cos(a) * 1.0, R + Math.sin(a) * 1.0, s * 2.7]);
  b.add(rbox(1.62, 0.62, 0.55, 0.04, 1), M.whitePlastic, [0, R - 1.45, s * 2.46]);
  for (let i = 0; i < 6; i++) b.add(box(0.16, 0.2, 0.05), M.header, [-0.625 + i * 0.25, R - 1.45, s * 2.18]);
  for (const x of [-0.7, 0.7]) b.add(new THREE.SphereGeometry(0.12, 10, 8), M.steel, [x, R + 0.75, s * 2.72]);
  return b.build();
}

// No support shows in any photo. A small dark ball skid keeps the model standing. It sits just behind
// the axle, so the wheel covers hide it from the side and it stays out of sight under the shell.
function buildCaster(M) {
  const b = new Builder();
  const x = -2.3;
  b.add(cyl(0.3, 0.34, DECK_BOTTOM - 0.7, 16), M.blackPla, [x, (DECK_BOTTOM + 0.7) / 2, 0]);
  b.add(cyl(0.48, 0.48, 0.3, 20), M.blackPla, [x, 0.95, 0]);
  b.add(new THREE.SphereGeometry(0.4, 16, 10), M.blackPla, [x, 0.4, 0]);
  return b.build();
}

// Breadboard hole lookup, see breadboardTextures for the layout.
const BB = { cx: 5.35, cz: 0, len: 16.5, wid: 5.5, rear: 2.6, right: 8.25 };
const BB_ROWS = { a: 1.353, b: 1.607, c: 1.861, d: 2.115, e: 2.369, f: 3.131, g: 3.385, h: 3.639, i: 3.893, j: 4.147, L0: 0.45, L1: 0.7, R0: 4.8, R1: 5.05 };
function bbHole(col, row) {
  return new THREE.Vector3(BB.rear + BB_ROWS[row], BB_TOP, BB.right - (0.38 + col * PITCH));
}

function buildBreadboard(M) {
  const b = new Builder();
  b.add(rbox(BB.wid, 0.84, BB.len, 0.12, 2), M.breadboardBody, [BB.cx, DECK_TOP + 0.42, BB.cz]);
  const top = new THREE.PlaneGeometry(BB.len - 0.1, BB.wid - 0.1);
  top.rotateX(-Math.PI / 2);
  top.rotateY(Math.PI / 2);
  b.add(top, M.breadboard, [BB.cx, BB_TOP + 0.002, BB.cz]);
  // Small unnamed breakout next to the driver, black with a white part
  b.add(box(1.3, 0.12, 0.7), M.pcbEdgeBlack, [4.8, PCB_Y + 0.06, 3.0]);
  b.add(rbox(0.35, 0.14, 0.35, 0.02, 1), M.whitePlastic, [4.9, PCB_Y + 0.19, 3.0]);
  for (let k = 0; k < 4; k++) b.add(box(0.064, PCB_Y - BB_TOP + 0.2, 0.064), M.gold, [4.3 + k * PITCH, (PCB_Y + BB_TOP + 0.2) / 2, 2.75]);
  // Blue ceramic capacitors on the board
  const r = rng(51);
  for (const [col, row] of [[2, 'b'], [40, 'i'], [52, 'c'], [12, 'h']]) {
    const p = bbHole(col, row);
    const h = 0.5 + r() * 0.3;
    b.add(new THREE.SphereGeometry(0.17, 12, 8), M.capBlue, [p.x, BB_TOP + h, p.z], [0, 0, 0], [1, 1.15, 0.6]);
    for (const d of [-0.127, 0.127]) b.add(box(0.03, h, 0.03), M.steel, [p.x + d, BB_TOP + h / 2, p.z]);
  }
  return b.build();
}

// AVR128DB48 Curiosity Nano, long axis across the robot, USB toward the robot's left side.
const NANO = { cx: 4.85, cz: -4.1, L: 7.5, W: 2.1 };
function nanoPin(k, row) {
  return new THREE.Vector3(NANO.cx - NANO.W / 2 + (row ? 1.95 : 0.15), PCB_Y + 0.16, NANO.cz + NANO.L / 2 - (0.6 + k * PITCH));
}
function buildNano(M) {
  const b = new Builder();
  const at = zBoard(b, M, { ...NANO, top: M.nanoTop, edge: M.pcbEdgeRed });
  zHeader(b, M, at, 0.6, 0.15, 24);
  zHeader(b, M, at, 0.6, 1.95, 24);
  qfp(b, M, ...at(2.55, 0, 1.0), 0.7, 48, 0.1, Math.PI / 4);
  qfp(b, M, ...at(6.2, 0, 1.0), 0.5, 32, 0.08);
  // Micro USB at the left end
  b.add(rbox(0.78, 0.28, 0.6, 0.08, 2), M.steel, at(7.4, 0.14, 1.05));
  b.add(rbox(0.36, 0.14, 0.36, 0.03, 1), M.steel, at(4.9, 0.07, 0.5));
  b.add(rbox(0.32, 0.08, 0.15, 0.03, 1), M.steel, at(4.2, 0.04, 1.6));
  b.add(rbox(0.12, 0.06, 0.16, 0.01, 1), M.led, at(0.85, 0.03, 0.65));
  b.add(rbox(0.12, 0.06, 0.16, 0.01, 1), M.ledGreen, at(6.8, 0.03, 1.7));
  const r = rng(21);
  for (let i = 0; i < 14; i++) b.add(box(0.1, 0.05, 0.05), M.smd, at(1.4 + r() * 5.2, 0.025, 0.45 + r() * 1.2), [0, r() > 0.5 ? Math.PI / 2 : 0, 0]);
  return b.build();
}

// SparkFun Pro Micro ESP32-C3, USB-C toward the robot's right side.
const ESP = { cx: 4.9, cz: 5.9, L: 3.3, W: 1.8 };
function espPin(k, row) {
  return new THREE.Vector3(ESP.cx - ESP.W / 2 + (row ? 1.67 : 0.13), PCB_Y + 0.16, ESP.cz + ESP.L / 2 - (0.25 + k * PITCH));
}
function buildProMicroC3(M) {
  const b = new Builder();
  const at = zBoard(b, M, { ...ESP, top: M.espTop, edge: M.pcbEdgeRed });
  zHeader(b, M, at, 0.25, 0.13, 12);
  zHeader(b, M, at, 0.25, 1.67, 12);
  // ESP32-C3 MINI-1 module: dark substrate, steel shield can, antenna strip on the inner end.
  b.add(rbox(1.3, 0.08, 1.15, 0.02, 1), M.chip, at(2.55, 0.04, 0.9), [0, Math.PI / 2, 0]);
  b.add(rbox(1.0, 0.2, 0.95, 0.03, 1), M.steel, at(2.35, 0.14, 0.9), [0, Math.PI / 2, 0]);
  b.add(rbox(1.1, 0.06, 0.3, 0.02, 1), M.pcbEdgeBlack, at(3.08, 0.11, 0.9), [0, Math.PI / 2, 0]);
  // USB-C receptacle overhanging the right end
  b.add(rbox(0.9, 0.32, 0.75, 0.12, 2), M.steel, at(0.22, 0.16, 0.9));
  b.add(rbox(0.3, 0.12, 0.3, 0.03, 1), M.steel, at(1.15, 0.06, 0.4));
  b.add(rbox(0.2, 0.08, 0.2, 0.02, 1), M.whitePlastic, at(1.2, 0.04, 1.4));
  b.add(rbox(0.16, 0.06, 0.12, 0.01, 1), M.ledRed, at(0.2, 0.03, 1.55));
  return b.build();
}

// Motor driver. The wiring plan names a TB6612 breakout. In the photos a small dark board sits here,
// so the model keeps the TB6612 footprint without claiming more.
const DRV = { cx: 4.75, cz: 1.35, L: 2.6, W: 2.0 };
function buildDriver(M) {
  const b = new Builder();
  const at = zBoard(b, M, { ...DRV, top: M.driverTop, edge: M.pcbEdgeBlack });
  zHeader(b, M, at, 0.3, 0.15, 8);
  zHeader(b, M, at, 0.3, 1.85, 8);
  b.add(rbox(0.5, 0.12, 0.78, 0.02, 1), M.chip, at(1.3, 0.06, 1.0));
  for (let i = 0; i < 12; i++) {
    b.add(box(0.1, 0.03, 0.03), M.gold, at(0.98 + i * 0.06, 0.015, 0.7));
    b.add(box(0.1, 0.03, 0.03), M.gold, at(0.98 + i * 0.06, 0.015, 1.3));
  }
  for (const a of [0.5, 2.1]) b.add(box(0.16, 0.08, 0.08), M.smd, at(a, 0.04, 1.0));
  b.add(rbox(0.12, 0.06, 0.12, 0.01, 1), M.ledGreen, at(2.2, 0.03, 0.5));
  return b.build();
}

// Green perfboard on the left middle of the plate, on short standoffs.
const PERF = { x0: -1.6, x1: 2.4, z0: -7.8, z1: -2.2, top: 5.8 };
function buildPerfboard(M) {
  const b = new Builder();
  const cx = (PERF.x0 + PERF.x1) / 2;
  const cz = (PERF.z0 + PERF.z1) / 2;
  const w = PERF.x1 - PERF.x0;
  const d = PERF.z1 - PERF.z0;
  b.add(box(w, 0.16, d), M.pcbEdgeGreen, [cx, PERF.top - 0.08, cz]);
  const top = new THREE.PlaneGeometry(w, d);
  top.rotateX(-Math.PI / 2);
  b.add(top, M.perfTop, [cx, PERF.top + 0.002, cz]);
  for (const dx of [-1, 1]) {
    for (const dz of [-1, 1]) b.add(cyl(0.2, 0.2, PERF.top - DECK_TOP - 0.16, 10), M.nylon, [cx + dx * (w / 2 - 0.3), (PERF.top + DECK_TOP - 0.16) / 2, cz + dz * (d / 2 - 0.3)]);
  }
  // Header strips and a few parts
  b.add(rbox(0.25, 0.85, 8 * PITCH, 0.02, 1), M.header, [0.2, PERF.top + 0.425, -5.6]);
  b.add(rbox(0.25, 0.85, 8 * PITCH, 0.02, 1), M.header, [1.6, PERF.top + 0.425, -5.6]);
  b.add(rbox(0.25, 0.25, 10 * PITCH, 0.02, 1), M.header, [-1.0, PERF.top + 0.125, -4.4]);
  for (let k = 0; k < 10; k++) b.add(box(0.064, 0.6, 0.064), M.gold, [-1.0, PERF.top + 0.3, -4.4 - 1.15 + k * PITCH]);
  b.add(rbox(0.75, 0.3, 0.95, 0.03, 1), M.chip, [-0.6, PERF.top + 0.15, -6.7]);
  b.add(rbox(0.5, 0.3, 0.5, 0.03, 1), M.chip, [0.9, PERF.top + 0.15, -3.0]);
  b.add(cyl(0.15, 0.15, 0.3, 12), M.ledGreen, [-0.5, PERF.top + 0.15, -2.45]);
  return b.build();
}

// MB102 style supply board on the right middle, with the barrel jack at its rear end.
const SUP = { x0: -2.7, x1: 1.95, z0: 4.0, z1: 7.5, top: 6.2 };
function buildSupply(M) {
  const b = new Builder();
  const cx = (SUP.x0 + SUP.x1) / 2;
  const cz = (SUP.z0 + SUP.z1) / 2;
  const w = SUP.x1 - SUP.x0;
  const d = SUP.z1 - SUP.z0;
  b.add(box(w, 0.16, d), M.pcbEdgeGreen, [cx, SUP.top - 0.08, cz]);
  const top = new THREE.PlaneGeometry(w, d);
  top.rotateX(-Math.PI / 2);
  b.add(top, M.supplyTop, [cx, SUP.top + 0.002, cz]);
  for (const dx of [-1, 1]) {
    for (const dz of [-1, 1]) b.add(cyl(0.18, 0.18, SUP.top - DECK_TOP - 0.16, 10), M.header, [cx + dx * (w / 2 - 0.3), (SUP.top + DECK_TOP - 0.16) / 2, cz + dz * (d / 2 - 0.3)]);
  }
  // Barrel jack, opening toward the rear
  b.add(rbox(1.4, 1.1, 0.9, 0.08, 2), M.header, [-2.25, SUP.top + 0.55, 6.3]);
  const mouth = new THREE.CircleGeometry(0.3, 16);
  mouth.rotateY(-Math.PI / 2);
  b.add(mouth, M.hole, [-2.955, SUP.top + 0.55, 6.3]);
  b.add(cyl(0.07, 0.07, 0.4, 8), M.steel, [-2.9, SUP.top + 0.55, 6.3], TO_X);
  // Power LED, push switch, jumper headers, regulator
  b.add(rbox(0.16, 0.08, 0.12, 0.01, 1), M.ledGreen, [-2.0, SUP.top + 0.04, 4.95]);
  b.add(rbox(0.7, 0.35, 0.7, 0.05, 1), M.whitePlastic, [-1.9, SUP.top + 0.175, 5.7]);
  b.add(cyl(0.18, 0.18, 0.12, 16), M.header, [-1.9, SUP.top + 0.41, 5.7]);
  for (const z of [4.6, 6.5]) b.add(rbox(0.75, 0.6, 0.27, 0.02, 1), M.whitePlastic, [-0.2, SUP.top + 0.3, z]);
  b.add(rbox(0.65, 0.35, 0.5, 0.02, 1), M.chip, [0.85, SUP.top + 0.175, 5.0]);
  return b.build();
}

// One 4 x AA pack at the rear left, one 9 V battery standing at the rear right with a taped block on top.
// The battery stands with its wide DURACELL face forward, as in the three quarter photo. The taped block
// on top is wider than the battery and fills most of the LCD footprint.
const AA = { cx: -5.0, cz: -4.45, L: 5.8, W: 5.9, pitch: 1.4 };
const NINE = { cx: -6.3, cz: 2.9, w: 1.75, d: 2.65, y1: 9.9, y2: 11.48 };
const TAPE = { cx: -5.95, cz: 2.95, w: 3.9, d: 3.0, y0: 8.45 };
function buildAaPack(M) {
  const b = new Builder();
  const { cx, cz, L, W } = AA;
  const yb = DECK_TOP;
  b.add(rbox(L, 0.16, W, 0.05, 1), M.holder, [cx, yb + 0.08, cz]);
  for (const s of [-1, 1]) {
    b.add(rbox(L, 0.9, 0.16, 0.05, 1), M.holder, [cx, yb + 0.45, cz + s * (W / 2 - 0.08)]);
    b.add(rbox(0.26, 1.5, W, 0.06, 1), M.holder, [cx + s * (L / 2 - 0.13), yb + 0.75, cz]);
  }
  for (let k = 1; k < 4; k++) b.add(box(L - 0.6, 0.35, 0.08), M.holder, [cx, yb + 0.33, cz - W / 2 + 0.15 + k * AA.pitch]);
  const cellLen = 4.92;
  const inner = L / 2 - 0.26;
  const springCurve = new (class extends THREE.Curve {
    getPoint(t, target = new THREE.Vector3()) {
      const a = t * Math.PI * 2 * 3.5;
      return target.set(t * 0.24, Math.cos(a) * 0.36, Math.sin(a) * 0.36);
    }
  })();
  const spring = new THREE.TubeGeometry(springCurve, 48, 0.035, 5, false);
  const wrap = cyl(0.72, 0.72, cellLen - 0.06, 32, true);
  const endCap = cyl(0.7, 0.7, 0.03, 32);
  const nub = cyl(0.26, 0.27, 0.12, 20);
  for (let k = 0; k < 4; k++) {
    const z = cz - W / 2 + 0.15 + AA.pitch / 2 + k * AA.pitch;
    const y = yb + 0.16 + 0.73;
    const pos = k % 2 === 0 ? 1 : -1;
    const shift = inner - 0.12 - cellLen / 2;
    const m = compose([cx + pos * shift, y, z], [0, 0, (-Math.PI / 2) * pos]);
    b.addMatrix(wrap, M.aaCell, m);
    b.addMatrix(endCap, M.steel, m.clone().multiply(compose([0, cellLen / 2 - 0.03, 0])));
    b.addMatrix(endCap, M.steel, m.clone().multiply(compose([0, -cellLen / 2 + 0.03, 0])));
    b.addMatrix(nub, M.steel, m.clone().multiply(compose([0, cellLen / 2 + 0.03, 0])));
    b.add(spring, M.copper, [cx - pos * inner, y, z], [0, pos > 0 ? 0 : Math.PI, 0]);
    b.add(box(0.04, 0.8, 0.8), M.copper, [cx + pos * (inner - 0.02), y, z]);
  }
  // Blue tape strip across the cells and a square of yellow masking tape
  const yTop = yb + 0.16 + 1.46;
  b.add(rbox(0.9, 0.05, W - 0.1, 0.02, 1), M.tapeBlue, [-4.8, yTop + 0.02, cz]);
  b.add(rbox(0.8, 0.9, 0.05, 0.02, 1), M.tapeBlue, [-4.8, yTop - 0.42, cz - W / 2 + 0.02]);
  b.add(rbox(1.25, 0.05, 1.2, 0.02, 1), M.tapeYellow, [-4.2, yTop + 0.06, cz + 0.6], [0, 0.25, 0]);
  return b.build();
}

function buildNineVolt(M) {
  const b = new Builder();
  const { cx, cz, w, d, y1 } = NINE;
  const h = y1 - DECK_TOP;
  b.add(rbox(w, h, d, 0.15, 2), M.nineVolt, [cx, DECK_TOP + h / 2, cz]);
  b.add(rbox(w + 0.02, h * 0.34, d + 0.02, 0.15, 2), M.nineVoltBand, [cx, y1 - h * 0.17 - 0.12, cz]);
  const decal = new THREE.PlaneGeometry(d * 0.7, h * 0.55);
  decal.rotateY(Math.PI / 2);
  b.add(decal, M.nineVoltText, [cx + w / 2 + 0.012, DECK_TOP + h * 0.4, cz]);
  return b.build();
}

// Yellow taped block on the 9 V battery. The tape also wraps the top of the battery, with a narrower
// collar where it pulls in around the battery.
function buildTapeBlock(M) {
  const b = new Builder();
  const { y2 } = NINE;
  const { cx, cz, w, d, y0 } = TAPE;
  b.add(rbox(w, y2 - y0, d, 0.18, 2), M.tapeSpacer, [cx, (y0 + y2) / 2, cz]);
  b.add(rbox(NINE.w + 0.12, 0.7, NINE.d + 0.12, 0.1, 2), M.tapeSpacer, [NINE.cx, y0 - 0.3, NINE.cz]);
  // Seams where the tape strips overlap
  for (const y of [y0 + 0.9, y0 + 1.9]) b.add(rbox(w + 0.02, 0.03, d + 0.02, 0.015, 1), M.tapeYellow, [cx, y, cz]);
  return b.build();
}

function buildBatteries(M) {
  const group = new THREE.Group();
  const aa = buildAaPack(M);
  aa.name = 'aaPack';
  aa.userData.explode = [-0.5, 0, -2.2];
  const nine = buildNineVolt(M);
  nine.name = 'nineVolt';
  nine.userData.explode = [-0.5, 1.5, 2.0];
  const tape = buildTapeBlock(M);
  tape.name = 'tapeBlock';
  tape.userData.explode = [-0.5, 1.5, 2.0];
  group.add(aa, nine, tape);
  return group;
}

// LCD of the open build: Adafruit 1.8 inch 160 x 128 breakout lying flat on the taped block.
const LCD = { cx: -5.7, cz: 2.95, L: 5.6, W: 3.4, yb: NINE.y2 };
LCD.top = LCD.yb + 0.16;
const LCD_SCREEN = { x: -5.8, z: 2.7, y: LCD.top + 0.36, w: 2.8, h: 3.5 };
const LCD_HEADER_X = LCD.cx + LCD.L / 2 - 0.25;
function buildLcd(M) {
  const b = new Builder();
  b.add(rbox(LCD.L, 0.16, LCD.W, 0.05, 1), M.pcbEdgeNavy, [LCD.cx, LCD.yb + 0.08, LCD.cz]);
  const top = new THREE.PlaneGeometry(LCD.L, LCD.W);
  top.rotateX(-Math.PI / 2);
  b.add(top, M.lcdPcbTop, [LCD.cx, LCD.top + 0.002, LCD.cz]);
  // TFT module: pale metal frame, black glass, flex tail toward the header
  b.add(rbox(4.35, 0.3, 3.2, 0.05, 2), M.lcdFrame, [LCD_SCREEN.x + 0.22, LCD.top + 0.15, LCD_SCREEN.z]);
  b.add(rbox(4.15, 0.06, 3.0, 0.02, 1), M.lcdBezel, [LCD_SCREEN.x + 0.25, LCD.top + 0.32, LCD_SCREEN.z]);
  b.add(rbox(0.4, 0.03, 1.6, 0.01, 1), M.brass, [LCD_SCREEN.x + 2.35, LCD.top + 0.02, LCD.cz]);
  // Right angle header along the front edge, pins pointing forward
  b.add(rbox(0.25, 0.25, 10 * PITCH, 0.02, 1), M.header, [LCD_HEADER_X, LCD.top + 0.125, LCD.cz]);
  for (let k = 0; k < 10; k++) b.add(box(0.6, 0.064, 0.064), M.gold, [LCD_HEADER_X + 0.3, LCD.top + 0.125, LCD.cz - 1.143 + k * PITCH]);
  for (const [x, z] of [[-2.55, 1.45], [-2.55, -1.45], [2.55, 1.45], [2.55, -1.45]]) {
    const head = new THREE.LatheGeometry([new THREE.Vector2(0, 0), new THREE.Vector2(0.15, 0), new THREE.Vector2(0.13, 0.07), new THREE.Vector2(0, 0.08)], 12);
    b.add(head, M.steel, [LCD.cx + x, LCD.top, LCD.cz + z]);
  }
  const group = b.build();
  // The screen is its own mesh so its texture can change. The sprite top points to the rear.
  const screen = new THREE.PlaneGeometry(LCD_SCREEN.w, LCD_SCREEN.h);
  screen.rotateX(-Math.PI / 2);
  screen.rotateY(Math.PI / 2);
  const screenMesh = new THREE.Mesh(screen, M.pScreen);
  screenMesh.position.set(LCD_SCREEN.x, LCD_SCREEN.y, LCD_SCREEN.z);
  screenMesh.name = 'lcdScreen';
  group.add(screenMesh);
  const halo = new THREE.PlaneGeometry(LCD_SCREEN.w * 3.0, LCD_SCREEN.h * 2.5);
  halo.rotateX(-Math.PI / 2);
  halo.rotateY(Math.PI / 2);
  const haloMesh = new THREE.Mesh(halo, M.pHalo);
  haloMesh.position.set(LCD_SCREEN.x, LCD_SCREEN.y + 0.015, LCD_SCREEN.z);
  haloMesh.renderOrder = 5;
  haloMesh.name = 'lcdHalo';
  group.add(haloMesh);
  return group;
}

// ---------------------------------------------------------------------------------------------
// Jumper wires

// Two groups: leads that stay near the plate (low) and the loops over the boards (high). The closed
// shell hides the high group as soon as the lid would cut through it, the low group a little later.
function buildWires(M, detail) {
  const low = detail === 'low';
  const lo = new Builder();
  const hi = new Builder();
  let b = lo;
  const segs = low ? 22 : 44;
  const radial = low ? 5 : 6;
  const radius = 0.06;
  const up = new THREE.Vector3(0, 1, 0);
  const PLUG = 1.4;
  const plugGeo = rbox(0.25, PLUG, 0.25, 0.03, 1);
  const r = rng(77);
  const plug = (p, axis) => {
    const q = new THREE.Quaternion().setFromUnitVectors(up, axis);
    const m = new THREE.Matrix4().compose(p.clone().addScaledVector(axis, PLUG / 2), q, new THREE.Vector3(1, 1, 1));
    b.addMatrix(plugGeo, M.pHousing, m);
  };
  // end: { p, axis, plug, lead }
  const curveFor = (start, end, via) => {
    const pts = [];
    const sOff = start.plug ? PLUG - 0.08 : 0;
    const eOff = end.plug ? PLUG - 0.08 : 0;
    pts.push(start.p.clone().addScaledVector(start.axis, sOff));
    pts.push(start.p.clone().addScaledVector(start.axis, sOff + (start.lead ?? 0.5)));
    for (const v of via) pts.push(v.clone ? v.clone() : new THREE.Vector3(...v));
    pts.push(end.p.clone().addScaledVector(end.axis, eOff + (end.lead ?? 0.5)));
    pts.push(end.p.clone().addScaledVector(end.axis, eOff));
    return new THREE.CatmullRomCurve3(pts, false, 'centripetal', 0.5);
  };
  let calloutPoint = null;
  const wire = (color, start, end, via = [], rad = radius, mat = M.pWires[color]) => {
    const curve = curveFor(start, end, via);
    b.add(new THREE.TubeGeometry(curve, segs, rad, radial, false), mat);
    if (start.plug) plug(start.p, start.axis);
    if (end.plug) plug(end.p, end.axis);
    return curve;
  };
  const arc = (a, bp, h, dx = 0, dz = 0) => {
    const m = a.clone().lerp(bp, 0.5);
    m.y = Math.min(12.9, Math.max(a.y, bp.y) + h);
    m.x += dx;
    m.z += dz;
    return m;
  };
  const onBB = (col, row, plugged = true) => ({ p: bbHole(col, row), axis: up, plug: plugged });
  const onPin = (p) => ({ p: p.clone(), axis: up, plug: true });

  b = hi;
  // Rainbow ribbon from the LCD header, across the whole robot in one tall arch that comes down over the
  // front of the breadboard, as in the front and top photos.
  const RIBBON = ['brown', 'red', 'orange', 'yellow', 'green', 'blue', 'purple', 'grey', 'white', 'black'];
  const plusX = new THREE.Vector3(1, 0, 0);
  b.add(rbox(0.42, 0.24, 10 * PITCH + 0.04, 0.03, 1), M.pHousing, [LCD_HEADER_X + 0.62 + 0.21, LCD.top + 0.125, LCD.cz]);
  RIBBON.forEach((c, k) => {
    const off = (k - 4.5) * 0.13;
    const s = { p: new THREE.Vector3(LCD_HEADER_X + 1.04, LCD.top + 0.125, LCD.cz + (k - 4.5) * PITCH), axis: plusX, plug: false, lead: 0.5 };
    const e = onBB(27 + k, k % 2 ? 'i' : 'j');
    const via = [
      new THREE.Vector3(0.2, 12.6 + off * 0.05, 2.3 + off),
      new THREE.Vector3(5.0, 13.0 + off * 0.05, 0.5 + off * 0.95),
      new THREE.Vector3(7.7, 10.6, -0.1 + off * 0.9),
    ];
    const curve = wire(c, s, e, via);
    if (k === 5) calloutPoint = curve.getPoint(0.45);
  });

  b = lo;
  // Barrel cable from the 9 V battery top into the supply board jack.
  {
    const plugStart = new THREE.Vector3(-3.0, SUP.top + 0.55, 6.3);
    const minusX = new THREE.Vector3(-1, 0, 0);
    b.add(cyl(0.4, 0.4, 1.8, 18), M.pBarrel, [plugStart.x - 0.9, plugStart.y, plugStart.z], TO_X);
    b.add(cyl(0.22, 0.3, 0.5, 12), M.pBarrel, [plugStart.x - 2.05, plugStart.y, plugStart.z], TO_X);
    const s = { p: plugStart.clone().add(new THREE.Vector3(-2.3, 0, 0)), axis: minusX, plug: false, lead: 0.6 };
    const e = { p: new THREE.Vector3(NINE.cx, NINE.y1 - 0.6, TAPE.cz + TAPE.d / 2 + 0.05), axis: new THREE.Vector3(0, 0, 1), plug: false, lead: 0.6 };
    wire('black', s, e, [new THREE.Vector3(-6.4, 7.4, 6.6)], 0.175, M.pBarrel);
  }

  // AA pack leads to the perfboard
  {
    const s1 = { p: new THREE.Vector3(AA.cx - AA.L / 2 + 0.1, DECK_TOP + 1.2, AA.cz - 2.2), axis: new THREE.Vector3(-1, 0, 0), plug: false, lead: 0.5 };
    wire('red', s1, onPin(new THREE.Vector3(-1.2, PERF.top, -7.3)), [new THREE.Vector3(-8.15, 7.3, -7.4), new THREE.Vector3(-4.0, 8.4, -7.7)]);
    const s2 = { p: new THREE.Vector3(AA.cx - AA.L / 2 + 0.1, DECK_TOP + 1.2, AA.cz + 2.2), axis: new THREE.Vector3(-1, 0, 0), plug: false, lead: 0.5 };
    wire('black', s2, onPin(new THREE.Vector3(-1.2, PERF.top, -6.9)), [new THREE.Vector3(-8.15, 7.7, -1.6), new THREE.Vector3(-3.2, 8.8, -3.0)]);
  }

  // Encoder and motor leads, up past the plate edge at both sides, into the perfboard and the breadboard.
  const encWire = (side, color, idx, end, apex) => {
    const x = -0.375 + idx * 0.25;
    const start = { p: new THREE.Vector3(x, R - 1.45, side * 2.18), axis: new THREE.Vector3(0, 0, -side), plug: false, lead: 0.3 };
    const ex = -1.8 - idx * 0.15;
    const via = [
      new THREE.Vector3(x * 0.6, 1.2, side * 4.5),
      new THREE.Vector3(ex, 2.4, side * 8.25),
      new THREE.Vector3(ex, DECK_TOP + 0.7, side * 8.3),
      arc(new THREE.Vector3(ex, DECK_TOP + 0.7, side * 8.2), end.p, apex),
    ];
    wire(color, start, end, via);
  };
  encWire(-1, 'red', 0, onPin(new THREE.Vector3(0.6, PERF.top, -7.2)), 1.2);
  encWire(-1, 'white', 1, onPin(new THREE.Vector3(0.9, PERF.top, -7.2)), 1.3);
  encWire(-1, 'yellow', 2, onBB(56, 'a'), 2.0);
  encWire(-1, 'green', 3, onBB(57, 'b'), 2.2);
  encWire(1, 'red', 0, onBB(15, 'L1'), 1.6);
  encWire(1, 'white', 1, onBB(16, 'L0'), 1.7);
  encWire(1, 'yellow', 2, onBB(10, 'a'), 2.1);
  encWire(1, 'green', 3, onBB(11, 'b'), 2.3);

  b = hi;
  // Dupont block behind the boards with a bundle of leads
  b.add(rbox(0.52, 0.85, 8 * PITCH, 0.03, 1), M.pHousing, [-5.1, 6.9, -0.4], [0, 0, 0.2]);
  ['purple', 'grey', 'blue', 'green', 'yellow', 'orange'].forEach((c, k) => {
    const z = -0.4 - 0.8 + k * 0.32;
    const s = { p: new THREE.Vector3(-5.0, 7.3, z), axis: up, plug: false, lead: 0.4 };
    wire(c, s, onBB(28 + k * 2, k % 2 ? 'd' : 'c'), [new THREE.Vector3(-1.5, 9.6 + k * 0.25, z * 0.6 + 0.4)]);
  });

  // UART between the ESP32 and the AVR, and the rest of the bundle: random but repeatable.
  const anchors = [];
  for (let k = 0; k < 24; k += 1) anchors.push(() => onPin(nanoPin(k, r() > 0.5 ? 1 : 0)));
  for (let k = 0; k < 12; k += 1) anchors.push(() => onPin(espPin(k, r() > 0.5 ? 1 : 0)));
  const randomBB = () => {
    const rows = ['a', 'b', 'c', 'd', 'e', 'f', 'g', 'h', 'i', 'j', 'L0', 'L1', 'R0', 'R1'];
    return onBB(Math.floor(r() * 62), rows[Math.floor(r() * rows.length)], r() > 0.65);
  };
  const randomPerf = () => onPin(new THREE.Vector3(PERF.x0 + 0.4 + r() * 3.2, PERF.top, PERF.z0 + 0.4 + r() * 4.8));
  const randomSupply = () => onPin(new THREE.Vector3(SUP.x0 + 2.0 + r() * 2.4, SUP.top, SUP.z0 + 0.4 + r() * 2.7));
  const pick = () => {
    const x = r();
    if (x < 0.42) return randomBB();
    if (x < 0.7) return anchors[Math.floor(r() * anchors.length)]();
    if (x < 0.86) return randomPerf();
    return randomSupply();
  };
  // Mostly warm leads with white, grey, purple and teal, as in the photos, and few pure greens.
  const palette = ['red', 'orange', 'orange', 'yellow', 'green', 'teal', 'blue', 'purple', 'white', 'white', 'black', 'grey', 'brown', 'orange', 'red', 'purple', 'teal', 'grey', 'brown', 'white'];
  const count = low ? 18 : 44;
  let made = 0;
  let guard = 0;
  while (made < count && guard++ < count * 6) {
    const s = pick();
    const e = randomBB();
    const dist = s.p.distanceTo(e.p);
    if (dist < 1.2) continue;
    // A few long leads loop well above the rest, up to about 13 cm off the floor.
    const tall = r() < 0.2 ? 2.4 : 0;
    const loop = 0.8 + tall + Math.pow(r(), 1.3) * (dist > 6 ? 4.6 : 3.2);
    const via = [arc(s.p, e.p, loop, (r() - 0.5) * 3.2, (r() - 0.5) * 3.6)];
    // Half of them swing sideways on the way down, like loose jumpers do
    if (r() < 0.5) via.push(arc(s.p, e.p, loop * 0.55, (r() - 0.5) * 2.4, (r() - 0.5) * 4.0).lerp(e.p, 0.45));
    const curve = wire(palette[Math.floor(r() * palette.length)], s, e, via);
    // Some leads carry a short purple sleeve
    if (!low && made % 7 === 3) {
      const pts = [];
      for (let k = 0; k <= 8; k++) pts.push(curve.getPoint(0.12 + k * 0.02));
      b.add(new THREE.TubeGeometry(new THREE.CatmullRomCurve3(pts), 12, radius * 2.0, radial, false), M.pSleeve);
    }
    made++;
  }
  const group = new THREE.Group();
  const lowGroup = lo.build();
  lowGroup.name = 'wiresLow';
  const highGroup = hi.build();
  highGroup.name = 'wiresHigh';
  group.add(lowGroup, highGroup);
  group.userData.callout = calloutPoint ? calloutPoint.toArray() : [3, 10, 0];
  return group;
}

// ---------------------------------------------------------------------------------------------
// Printed shell

const SHELL = { x0: DIMS.shellRear, x1: DIMS.shellFront, hz: DIMS.shellHalfWidth, top: DIMS.shellTop, bottom: 3.0, wall: 0.25, r: 0.6, fillet: 0.3, lid: 0.25 };
const WINDOW = { cx: 5.1, cz: 6.35, lx: 5.1, lz: 4.07, r: 0.45, h: 0.25 };
const OPENING = { cx: 5.06, cz: 6.23, lx: 3.6, lz: 2.94, r: 0.12 };
const SHELL_SCREEN = { x: 5.11, z: 6.17, y: SHELL.top + WINDOW.h - 0.145, w: 2.8, h: 3.5 };

// Sweeps a cross section around a closed rounded rectangle. strips are smooth runs of
// [d, y, nd, ny] where d is the outward offset and (nd, ny) the section normal.
function ringSweep(path, strips) {
  const n = path.pts.length;
  const pos = [];
  const nor = [];
  const uv = [];
  const idx = [];
  const len = [0];
  for (let i = 1; i <= n; i++) {
    const a = path.pts[i - 1];
    const b = path.pts[i % n];
    len.push(len[i - 1] + Math.hypot(b[0] - a[0], b[1] - a[1]));
  }
  for (const strip of strips) {
    const m = strip.length;
    const base = pos.length / 3;
    for (let i = 0; i <= n; i++) {
      const p = path.pts[i % n];
      const q = path.nrm[i % n];
      for (const [d, y, nd, ny] of strip) {
        pos.push(p[0] + q[0] * d, y, p[1] + q[1] * d);
        const l = Math.hypot(nd, ny) || 1;
        nor.push((q[0] * nd) / l, ny / l, (q[1] * nd) / l);
        uv.push(len[i], y + d);
      }
    }
    for (let i = 0; i < n; i++) {
      for (let j = 0; j < m - 1; j++) {
        const a = base + i * m + j;
        const c = a + m;
        idx.push(a, a + 1, c, a + 1, c + 1, c);
      }
    }
  }
  // Wind every triangle so its face agrees with the vertex normals.
  const A = new THREE.Vector3();
  const B = new THREE.Vector3();
  const C = new THREE.Vector3();
  for (let t = 0; t < idx.length; t += 3) {
    const [a, b2, c] = [idx[t], idx[t + 1], idx[t + 2]];
    A.fromArray(pos, a * 3);
    B.fromArray(pos, b2 * 3).sub(A);
    C.fromArray(pos, c * 3).sub(A);
    const f = B.cross(C);
    if (f.x * nor[a * 3] + f.y * nor[a * 3 + 1] + f.z * nor[a * 3 + 2] < 0) {
      idx[t + 1] = c;
      idx[t + 2] = b2;
    }
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  g.setAttribute('normal', new THREE.Float32BufferAttribute(nor, 3));
  g.setAttribute('uv', new THREE.Float32BufferAttribute(uv, 2));
  g.setIndex(idx);
  return g;
}

// Squared bold letters with rounded corners, close to the lettering printed on the lid.
// Each glyph is an outline plus optional holes, in a box 0.88 wide by 1.12 tall.
function glyph(ch) {
  const w = 0.88;
  const h = 1.12;
  const t = 0.24;
  const f = (pts, radii, holes = []) => ({ outer: filletPolygon(pts, radii, 4), holes: holes.map(([p, rr]) => filletPolygon(p, rr, 4)) });
  const rect = (x0, y0, x1, y1) => [[x0, y0], [x1, y0], [x1, y1], [x0, y1]];
  const m = (h - t) / 2;
  switch (ch) {
    case 'D':
      return f(rect(0, 0, w, h), [0.04, 0.3, 0.3, 0.04], [[rect(t, t, w - t, h - t), [0.02, 0.1, 0.1, 0.02]]]);
    case 'O':
      return f(rect(0, 0, w, h), [0.28, 0.28, 0.28, 0.28], [[rect(t, t, w - t, h - t), [0.06, 0.06, 0.06, 0.06]]]);
    case 'E':
      return f([[0, 0], [w, 0], [w, t], [t, t], [t, m], [w * 0.82, m], [w * 0.82, m + t], [t, m + t], [t, h - t], [w, h - t], [w, h], [0, h]],
        [0.05, 0.04, 0.03, 0, 0, 0.03, 0.03, 0, 0, 0.03, 0.04, 0.05]);
    case 'S':
      return f([[0, 0], [w, 0], [w, m + t], [t, m + t], [t, h - t], [w, h - t], [w, h], [0, h], [0, m], [w - t, m], [w - t, t], [0, t]],
        [0.05, 0.22, 0.2, 0.03, 0, 0.03, 0.05, 0.22, 0.2, 0.03, 0, 0.03]);
    case 'K':
      return f([[0, 0], [t, 0], [t, h / 2 - 0.17], [w - 0.32, 0], [w, 0], [t + 0.22, h / 2], [w, h], [w - 0.32, h], [t, h / 2 + 0.17], [t, h], [0, h]],
        [0.04, 0.03, 0, 0.02, 0.03, 0, 0.03, 0.02, 0, 0.03, 0.04]);
    case 'Z':
      return f([[0, 0], [w, 0], [w, t], [0.34, t], [w, h - t], [w, h], [0, h], [0, h - t], [w - 0.34, h - t], [0, t]],
        [0.05, 0.05, 0.03, 0, 0.02, 0.05, 0.05, 0.03, 0, 0.02]);
    case 'R': {
      const yb = 0.46;
      return f([[0, 0], [t, 0], [t, yb], [0.38, yb], [w - 0.29, 0], [w, 0], [0.66, yb], [w, yb + 0.02], [w, h], [0, h]],
        [0.04, 0.03, 0, 0, 0.02, 0.03, 0, 0.12, 0.26, 0.04], [[rect(t, yb + t, w - t, h - t), [0.02, 0.06, 0.08, 0.02]]]);
    }
    default:
      return f(rect(0, 0, w, h), [0, 0, 0, 0]);
  }
}

// Soft contact shading on the lid top around the raised letters, the window and the cap, so they
// read under any light. Drawn once into an alpha texture that covers the lid.
function lidShadeTexture(size) {
  const lx = SHELL.x1 - SHELL.x0;
  const lz = SHELL.hz * 2;
  const S = size / lx;
  const px = ([x, z]) => [(x - SHELL.x0) * S, (z + SHELL.hz) * S];
  const t = canvasTexture(size, Math.round(lz * S), (g) => {
    const shapes = [];
    for (const { outer, holes } of letterOutlines()) shapes.push({ outer, holes });
    const fillAll = (list, withHoles) => {
      g.beginPath();
      for (const { outer, holes } of list) {
        for (const loop of [outer, ...(withHoles ? holes : [])]) {
          loop.forEach((p, i) => {
            const [a, b] = px(p);
            if (i) g.lineTo(a, b);
            else g.moveTo(a, b);
          });
          g.closePath();
        }
      }
      g.fill('evenodd');
    };
    const rr = (cx, cz, lxx, lzz, r) => roundedRect(cx - lxx / 2, cx + lxx / 2, cz - lzz / 2, cz + lzz / 2, r, 6).pts;
    const frame = [{ outer: rr(WINDOW.cx, WINDOW.cz, WINDOW.lx, WINDOW.lz, WINDOW.r), holes: [] }];
    const circle = (r) => {
      const pts = [];
      for (let k = 0; k < 48; k++) pts.push([Math.cos((k / 48) * Math.PI * 2) * r, Math.sin((k / 48) * Math.PI * 2) * r]);
      return [{ outer: pts, holes: [] }];
    };
    // Soft and light, so the white letters read as raised white on white and not as ink outlines.
    g.fillStyle = 'rgba(0,0,0,1)';
    g.filter = `blur(${Math.max(1, 0.09 * S)}px)`;
    g.globalAlpha = 0.3;
    fillAll(shapes, false);
    g.filter = `blur(${Math.max(1, 0.12 * S)}px)`;
    g.globalAlpha = 0.4;
    fillAll(frame, false);
    g.globalAlpha = 0.22;
    fillAll(circle(CAP.r + 0.03), false);
    g.filter = 'none';
    g.globalAlpha = 1;
    // Clear the tops of the raised parts so only their surroundings darken.
    g.globalCompositeOperation = 'destination-out';
    fillAll(shapes, false);
    fillAll([{ outer: rr(WINDOW.cx, WINDOW.cz, WINDOW.lx - 0.02, WINDOW.lz - 0.02, WINDOW.r), holes: [] }], false);
    fillAll(circle(CAP.r - 0.01), false);
    g.globalCompositeOperation = 'source-over';
  }, { anisotropy: 4 });
  t.wrapS = t.wrapT = THREE.ClampToEdgeWrapping;
  return t;
}

const LETTERING = { text: 'DESKDOZER', adv: 1.04, h: 1.12, xc: -5.55, raise: 0.16 };
// Round cap over the robot origin: outer collar radius, button radius and the groove between them.
const CAP = { r: 1.34, button: 0.8, groove: 0.05 };
// Letter outlines in robot (x, z), with holes.
function letterOutlines() {
  const { text, adv, h, xc } = LETTERING;
  const z0 = (adv * (text.length - 1) + 0.88) / 2;
  return [...text].map((ch, k) => {
    const g = glyph(ch);
    const map = ([u, v]) => [xc + h / 2 - v, z0 - (k * adv + u)];
    return { outer: g.outer.map(map), holes: g.holes.map((hole) => hole.map(map)) };
  });
}

// DESKDOZER, raised 0.16 on the lid. Reads for someone standing in front of the robot: the reading
// order runs from +Z to -Z and the letter tops point to the rear.
function letteringGeometry() {
  const geos = [];
  for (const { outer, holes } of letterOutlines()) {
    const shape = new THREE.Shape(outer.map(toV2));
    for (const hole of holes) shape.holes.push(new THREE.Path(hole.map(toV2)));
    geos.push(extrudeUp(shape, SHELL.top - 0.01, SHELL.top + LETTERING.raise - 0.04, 0.04, 4));
  }
  const merged = mergeGeometries(geos.map((g) => g.toNonIndexed()), false);
  geos.forEach((g) => g.dispose());
  // The letter walls are only 0.16 tall. Tilting their normals up keeps them light like the lid under
  // a dim sky, so the letters read as white relief with soft edges rather than dark outlines.
  const n = merged.attributes.normal;
  for (let k = 0; k < n.count; k++) {
    const ny = n.getY(k);
    if (ny > 0.9) continue;
    const v = _v.set(n.getX(k) * 0.55, Math.max(ny, 0) + 0.85, n.getZ(k) * 0.55).normalize();
    n.setXYZ(k, v.x, v.y, v.z);
  }
  return merged;
}

// Surface of revolution around +Z clipped by the flat cut at y = -cut. Each profile point is
// [r, h, nr, nh, cut]: radius, height along the axis, the profile normal and the cut distance for that
// ring. Every ring is the outline of a disc of radius r clipped by its chord: an arc of seg steps and
// one straight chord step. Rings with r below the cut are full circles whose chord shrinks to a point.
// Arc and chord get their own vertices, so the flat bottom keeps a crisp edge against the round side.
// Faces across the axis (nr = 0) keep their normal on the chord as well. Elsewhere the chord belongs
// to the flat bottom: it faces down on an outer surface and up on an inner one.
function clippedLatheZ(profile, seg) {
  const pos = [];
  const nor = [];
  const uv = [];
  const idx = [];
  const ring = ([r, h, nr, nh, cut], v) => {
    const t0 = r > cut ? Math.acos(cut / r) : 0;
    const arc = [];
    for (let i = 0; i <= seg; i++) {
      const t = t0 + (i / seg) * (Math.PI * 2 - t0 * 2);
      const s = Math.sin(t);
      const c = Math.cos(t);
      arc.push([r * s, -r * c, h, nr * s, -nr * c, nh, t / (Math.PI * 2), v]);
    }
    const flat = Math.abs(nr) < 1e-6;
    const cn = flat ? [0, 0, nh] : [0, nr > 0 ? -1 : 1, 0];
    const a = arc[seg];
    const b = arc[0];
    const chord = [[a[0], a[1], h, ...cn, 1, v], [b[0], b[1], h, ...cn, 0, v]];
    return { arc, chord };
  };
  const emit = (rows) => {
    const base = pos.length / 3;
    const m = rows[0].length;
    for (const row of rows) for (const p of row) {
      pos.push(p[0], p[1], p[2]);
      nor.push(p[3], p[4], p[5]);
      uv.push(p[6], p[7]);
    }
    for (let j = 0; j < rows.length - 1; j++) {
      for (let i = 0; i < m - 1; i++) {
        const a = base + j * m + i;
        const c = a + m;
        idx.push(a, a + 1, c, a + 1, c + 1, c);
      }
    }
  };
  const rings = profile.map((p, j) => ring(p, j / (profile.length - 1)));
  emit(rings.map((q) => q.arc));
  emit(rings.map((q) => q.chord));
  // Wind every triangle so its face agrees with the vertex normals. Degenerate ones stay as they are.
  const A = new THREE.Vector3();
  const B = new THREE.Vector3();
  const C = new THREE.Vector3();
  for (let t = 0; t < idx.length; t += 3) {
    const [a, b2, c] = [idx[t], idx[t + 1], idx[t + 2]];
    A.fromArray(pos, a * 3);
    B.fromArray(pos, b2 * 3).sub(A);
    C.fromArray(pos, c * 3).sub(A);
    const f = B.cross(C);
    const n = [a, b2, c].reduce((s, k) => s + f.x * nor[k * 3] + f.y * nor[k * 3 + 1] + f.z * nor[k * 3 + 2], 0);
    if (n < 0) {
      idx[t + 1] = c;
      idx[t + 2] = b2;
    }
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  g.setAttribute('normal', new THREE.Float32BufferAttribute(nor, 3));
  g.setAttribute('uv', new THREE.Float32BufferAttribute(uv, 2));
  g.setIndex(idx);
  return g;
}

function coverGeometry(b, M, side, seg) {
  // Closed cylinder over each wheel, axis along Z on the axle line, with a round over on the outer end.
  // It is cut flat at y = 0.8 so it clears the floor. The cut is a chord on every ring, so the end
  // faces, the round over and the flat bottom close up with no gap. The tire passes through the bottom.
  const ro = 3.85;
  const ri = 3.6;
  const rr = 0.6;
  const wall = 0.25;
  const L = DIMS.coverReach - SHELL.hz;
  const cut = R - 0.8;
  const cutIn = cut - wall;
  const runs = [
    // Rim against the shell wall
    [[ri, 0, 0, -1, cutIn], [ro, 0, 0, -1, cut]],
    // Outer side and the round over
    [[ro, 0, 1, 0, cut], ...Array.from({ length: 7 }, (_, k) => {
      const a = (k / 6) * (Math.PI / 2);
      return [ro - rr + Math.cos(a) * rr, L - rr + Math.sin(a) * rr, Math.cos(a), Math.sin(a), cut];
    })],
    // Outer end face
    [[ro - rr, L, 0, 1, cut], [0, L, 0, 1, cut]],
    // Inside: end face, chamfer, inner side
    [[0, L - wall, 0, -1, cutIn], [ri - 0.5, L - wall, 0, -1, cutIn]],
    [[ri - 0.5, L - wall, -0.7071, -0.7071, cutIn], [ri, L - wall - 0.5, -0.7071, -0.7071, cutIn]],
    [[ri, L - wall - 0.5, -1, 0, cutIn], [ri, 0, -1, 0, cutIn]],
  ];
  // Built for the right side with the axis along +Z. The left cover is the same piece turned half a
  // turn about Y, which keeps the winding and puts its axis along -Z.
  const place = compose([0, R, side * SHELL.hz], [0, side > 0 ? 0 : Math.PI, 0]);
  for (const run of runs) b.addMatrix(clippedLatheZ(run, seg), M.cover, place);
}

function buildShell(M, detail) {
  const seg = detail === 'low' ? 4 : 8;
  const group = new THREE.Group();
  const sub = {};
  const part = (name, fn) => {
    const b = new Builder();
    fn(b);
    const g = b.build();
    g.name = name;
    sub[name] = g;
    return g;
  };
  // Lid: walls with a filleted top edge, the flat top, the inner faces.
  const lid = part('shellLid', (b) => {
    const path = roundedRect(SHELL.x0, SHELL.x1, -SHELL.hz, SHELL.hz, SHELL.r, seg);
    const T = SHELL.top;
    const F = SHELL.fillet;
    const inset = 0.5;
    const outer = [[-inset, T, 0, 1], [-F, T, 0, 1]];
    for (let k = 1; k <= seg; k++) {
      const a = Math.PI / 2 - (k / seg) * (Math.PI / 2);
      outer.push([-F + Math.cos(a) * F, T - F + Math.sin(a) * F, Math.cos(a), Math.sin(a)]);
    }
    outer.push([0, SHELL.bottom, 1, 0]);
    const W = SHELL.wall;
    const strips = [
      outer,
      [[0, SHELL.bottom, 0, -1], [-W, SHELL.bottom, 0, -1]],
      [[-W, SHELL.bottom, -1, 0], [-W, T - SHELL.lid, -1, 0]],
      [[-W, T - SHELL.lid, 0, -1], [-inset, T - SHELL.lid, 0, -1]],
    ];
    const sweep = ringSweep(path, strips);
    const wallParts = sweep.toNonIndexed();
    b.add(wallParts, M.wall);
    const capPts = roundedRect(SHELL.x0 + inset, SHELL.x1 - inset, -SHELL.hz + inset, SHELL.hz - inset, SHELL.r - inset, seg).pts;
    const cap = new THREE.ShapeGeometry(new THREE.Shape(capPts.map(toV2)));
    cap.rotateX(-Math.PI / 2);
    b.add(cap, M.top, [0, T, 0]);
    b.add(cap, M.top, [0, T - SHELL.lid, 0]);
  });
  const shade = new THREE.PlaneGeometry(SHELL.x1 - SHELL.x0, SHELL.hz * 2);
  shade.rotateX(-Math.PI / 2);
  const shadeMesh = new THREE.Mesh(shade, M.shade);
  shadeMesh.position.set((SHELL.x0 + SHELL.x1) / 2, SHELL.top + 0.004, 0);
  shadeMesh.renderOrder = 1;
  shadeMesh.name = 'lidShade';
  lid.add(shadeMesh);
  const letters = part('lettering', (b) => {
    b.add(letteringGeometry(), M.top);
  });
  // Raised window over the LCD, two steps, with the screen opening.
  const win = part('lcdWindow', (b) => {
    const { cx, cz, lx, lz, r } = WINDOW;
    const hole = () => rectPath(OPENING.cx - OPENING.lx / 2, OPENING.cx + OPENING.lx / 2, OPENING.cz - OPENING.lz / 2, OPENING.cz + OPENING.lz / 2, OPENING.r, 3);
    const s1 = rectShape(cx - lx / 2 + 0.04, cx + lx / 2 - 0.04, cz - lz / 2 + 0.04, cz + lz / 2 - 0.04, r - 0.04, seg);
    s1.holes.push(hole());
    b.add(extrudeUp(s1, SHELL.top - 0.01, SHELL.top + 0.14, 0.04, seg), M.top);
    const s2 = rectShape(cx - lx / 2 + 0.34, cx + lx / 2 - 0.34, cz - lz / 2 + 0.34, cz + lz / 2 - 0.34, Math.max(0.1, r - 0.3), seg);
    s2.holes.push(hole());
    b.add(extrudeUp(s2, SHELL.top + 0.1, SHELL.top + WINDOW.h, 0.03, seg), M.top);
    // Black panel around the active area
    const panel = new THREE.ShapeGeometry(rectShape(OPENING.cx - OPENING.lx / 2, OPENING.cx + OPENING.lx / 2, OPENING.cz - OPENING.lz / 2, OPENING.cz + OPENING.lz / 2, OPENING.r, 3));
    panel.rotateX(-Math.PI / 2);
    b.add(panel, M.panel, [0, SHELL_SCREEN.y - 0.004, 0]);
  });
  // The screen behind the window, turned 180 degrees from the lettering: its top points forward.
  const screen = new THREE.PlaneGeometry(SHELL_SCREEN.w, SHELL_SCREEN.h);
  screen.rotateX(-Math.PI / 2);
  screen.rotateY(-Math.PI / 2);
  const screenMesh = new THREE.Mesh(screen, M.pScreen);
  screenMesh.position.set(SHELL_SCREEN.x, SHELL_SCREEN.y, SHELL_SCREEN.z);
  screenMesh.name = 'windowScreen';
  win.add(screenMesh);
  const halo = new THREE.PlaneGeometry(SHELL_SCREEN.w * 3.0, SHELL_SCREEN.h * 2.5);
  halo.rotateX(-Math.PI / 2);
  halo.rotateY(-Math.PI / 2);
  const haloMesh = new THREE.Mesh(halo, M.pWindowHalo);
  haloMesh.position.set(SHELL_SCREEN.x, SHELL.top + WINDOW.h + 0.02, SHELL_SCREEN.z);
  haloMesh.renderOrder = 5;
  haloMesh.name = 'windowHalo';
  win.add(haloMesh);
  // Small hole grille, 3 4 5 4 3 holes
  const grille = part('grille', (b) => {
    const hole = new THREE.CircleGeometry(0.065, 10);
    hole.rotateX(-Math.PI / 2);
    [3, 4, 5, 4, 3].forEach((count, row) => {
      const x = 1.68 + row * 0.29;
      for (let k = 0; k < count; k++) b.add(hole, M.dark, [x, SHELL.top + 0.003, 3.6 + (k - (count - 1) / 2) * 0.34]);
    });
  });
  // Round cap in the middle, right over the robot origin: flat collar, a dark groove, a domed button.
  const cap = part('cap', (b) => {
    const s = seg * 5;
    const lathe = (pts) => new THREE.LatheGeometry(pts.map(([r, y]) => new THREE.Vector2(r, y)), s);
    const T = SHELL.top;
    const { r, button, groove } = CAP;
    const gi = button + groove;
    b.add(lathe([[r, T - 0.01], [r, T + 0.07], [r - 0.04, T + 0.11], [gi + 0.04, T + 0.11], [gi, T + 0.07], [gi, T + 0.01]]), M.top);
    b.add(lathe([[gi, T + 0.01], [button, T + 0.01]]), M.groove);
    b.add(lathe([[button, T + 0.01], [button, T + 0.08], [button - 0.03, T + 0.14], [0.62, T + 0.21], [0.35, T + 0.255], [0, T + 0.27]]), M.top);
  });
  const coverL = part('wheelCoverL', (b) => coverGeometry(b, M, -1, seg * 6));
  const coverR = part('wheelCoverR', (b) => coverGeometry(b, M, 1, seg * 6));
  lid.add(letters, win, grille, cap);
  group.add(lid, coverL, coverR);
  return group;
}

// ---------------------------------------------------------------------------------------------
// Highlight rim

function makeRimMaterial(color) {
  return new THREE.ShaderMaterial({
    uniforms: { color: { value: new THREE.Color(color) }, intensity: { value: 1 } },
    vertexShader: `
      varying vec3 vN;
      varying vec3 vV;
      void main() {
        vec4 mv = modelViewMatrix * vec4(position, 1.0);
        vN = normalize(normalMatrix * normal);
        vV = normalize(-mv.xyz);
        gl_Position = projectionMatrix * mv;
      }`,
    fragmentShader: `
      uniform vec3 color;
      uniform float intensity;
      varying vec3 vN;
      varying vec3 vV;
      void main() {
        float f = pow(1.0 - abs(dot(normalize(vN), normalize(vV))), 2.4);
        gl_FragColor = vec4(color * (0.22 + f * 1.9) * intensity, 1.0);
      }`,
    transparent: true,
    blending: THREE.AdditiveBlending,
    depthWrite: false,
    depthFunc: THREE.LessEqualDepth,
    polygonOffset: true,
    polygonOffsetFactor: -1,
    polygonOffsetUnits: -1,
  });
}

// ---------------------------------------------------------------------------------------------
// Assembly

const LABELS = {
  blade: ['Push blade', 'Flat face with angled wings, carries the object'],
  sensor: ['Ultrasonic module', 'Mounted in the blade, not read by the current firmware'],
  sonar: ['Ultrasonic module', 'Mounted in the blade, not read by the current firmware'],
  chassis: ['Base plate', 'White plate with rounded corners'],
  wheelL: ['Drive wheel', '6.5 cm wheels, 20 cm apart'],
  wheelR: ['Drive wheel', '6.5 cm wheels, 20 cm apart'],
  motorL: ['JGA25 gear motor', 'Left drive motor'],
  motorR: ['JGA25 gear motor', 'Right drive motor'],
  encoders: ['Hall encoders', 'About 1220 counts per wheel turn'],
  encoderL: ['Hall encoder', 'About 1220 counts per wheel turn'],
  encoderR: ['Hall encoder', 'About 1220 counts per wheel turn'],
  caster: ['Rear support', 'Not visible in the photos, drawn as a small ball skid'],
  breadboard: ['Breadboard', 'Solderless wiring across the front'],
  avr: ['AVR128DB48 Curiosity Nano', 'Runs the 100 Hz odometry and control loop'],
  esp32: ['ESP32 Wi-Fi bridge', 'Takes routes over HTTP, forwards them over UART'],
  driver: ['TB6612 motor driver', 'Dual H-bridge for both gear motors'],
  perfboard: ['Perfboard', 'Hand wired board on the left side'],
  supply: ['Supply board', 'MB102 style, 5 V and 3.3 V from the 9 V battery'],
  lcd: ['ST7735 1.8 in LCD', 'Shows the robot state as a Powerpuff sprite'],
  batteries: ['Batteries', '4 AA pack for the motors, 9 V battery for logic'],
  wires: ['Jumper wiring', 'Encoders, driver, display and UART'],
  shell: ['Printed shell', 'Closed white cover with DESKDOZER on top'],
  shellLid: ['Printed shell', 'Closed white cover with DESKDOZER on top'],
  lettering: ['DESKDOZER lettering', 'Raised letters printed into the lid'],
  lcdWindow: ['LCD window', 'Raised frame over the screen, picture turned 180 degrees'],
  cap: ['Round cap', 'On the shell top. The firmware reads no button'],
  grille: ['Grille', 'Small hole pattern on the shell top'],
  wheelCoverL: ['Wheel cover', 'Printed cover over the left wheel'],
  wheelCoverR: ['Wheel cover', 'Printed cover over the right wheel'],
  wheelCovers: ['Wheel covers', 'Printed covers over both wheels'],
};

const DEFAULT_CALLOUTS = ['blade', 'lcd', 'avr', 'esp32', 'driver', 'batteries', 'breadboard', 'wheelR', 'motorL', 'encoders', 'chassis', 'sensor'];
const DEFAULT_CALLOUTS_CLOSED = ['shell', 'lcd', 'cap', 'grille', 'blade', 'sensor', 'wheelCoverR'];

const GROUP_ALIASES = {
  wheels: ['wheelL', 'wheelR'],
  motors: ['motorL', 'motorR'],
  encoders: ['encoderL', 'encoderR'],
  wheelCovers: ['wheelCoverL', 'wheelCoverR'],
  sonar: ['sensor'],
};

const EXPLODE = {
  wires: { v: [0, 6, 0], d: 0.0 },
  avr: { v: [4, 11, 0], d: 0.03 },
  esp32: { v: [4, 11, 0], d: 0.05 },
  lcd: { v: [-4.5, 10.5, 1.2], d: 0.06 },
  breadboard: { v: [4, 6.5, 0], d: 0.08 },
  driver: { v: [4, 9, 0], d: 0.09 },
  perfboard: { v: [0.5, 6.5, -3], d: 0.09 },
  supply: { v: [0.5, 6.5, 3], d: 0.1 },
  batteries: { v: [-3.5, 6, 0], d: 0.1 },
  blade: { v: [7.5, 3, 0], d: 0.12 },
  sensor: { v: [11, 3, 0], d: 0.13 },
  chassis: { v: [0, 3.5, 0], d: 0.14 },
  encoders: { v: [0, 0, 0], d: 0.16 },
  motorL: { v: [0, 0, -3.0], d: 0.18 },
  motorR: { v: [0, 0, 3.0], d: 0.18 },
  wheelL: { v: [0, 0, -6.5], d: 0.2 },
  wheelR: { v: [0, 0, 6.5], d: 0.2 },
  caster: { v: [-3, 0, 0], d: 0.2 },
};
const MAX_DELAY = 0.2;
// Shell motion: how high it starts or leaves, the part of the explode it uses to lift away, and how much
// of the explode the internals wait for while the shell is closed.
const SHELL_RISE = 14;
const SHELL_LIFT_END = 0.3;
const SHELL_LEAD = 0.25;
// Parts inside the shell. Low ones hide once the shell walls pass below the plate top, tall ones as soon
// as the lid would cut through them.
const LOW_PARTS = ['breadboard', 'avr', 'esp32', 'driver', 'perfboard', 'supply'];
const TALL_HIDE_OFFSET = 3.0;
const LOW_HIDE_OFFSET = 2.0;

const shellBuiltOpt = (o) => o.shell !== false;

// The screen should show the sprite colors the firmware draws, as the photos do. ACES tone mapping
// pushes bright emissive colors toward pale cyan and white, so with ACES the shader feeds the screen
// the inverse of the ACES curve for its color. The sprite then comes out close to its own colors at
// any exposure. lcdIntensity sets the level, capped below 0.9 so the white pixels stay under the bloom
// threshold. With other tone mappings the plain emissive path is used.
const LCD_INVERSE_ACES = `
uniform float uLcdLevel;
uniform float uLcdExposure;
uniform float uLcdAces;
vec3 lcdInverseAces( vec3 t ) {
  const mat3 outInv = mat3( vec3( 0.643038, 0.059269, 0.005962 ), vec3( 0.311187, 0.931436, 0.063929 ), vec3( 0.045775, 0.009295, 0.930118 ) );
  const mat3 inInv = mat3( vec3( 1.764741, -0.147028, -0.036337 ), vec3( -0.675778, 1.160252, -0.162436 ), vec3( -0.088963, -0.013224, 1.198773 ) );
  vec3 v = clamp( outInv * t, 0.0, 0.98 );
  vec3 a = 1.0 - 0.983729 * v;
  vec3 b = 0.0245786 - 0.4329510 * v;
  vec3 c = -( 0.000090537 + 0.238081 * v );
  vec3 x = ( -b + sqrt( max( b * b - 4.0 * a * c, 0.0 ) ) ) / ( 2.0 * a );
  return max( inInv * x, 0.0 ) * 0.6;
}
`;
function lcdColorKeeper(material) {
  const u = { uLcdLevel: { value: 0.83 }, uLcdExposure: { value: 1 }, uLcdAces: { value: 1 } };
  material.onBeforeCompile = (shader) => {
    Object.assign(shader.uniforms, u);
    shader.fragmentShader = shader.fragmentShader
      .replace('#include <common>', `#include <common>\n${LCD_INVERSE_ACES}`)
      .replace('#include <emissivemap_fragment>', `#include <emissivemap_fragment>
#ifdef USE_EMISSIVEMAP
  if ( uLcdAces > 0.5 ) totalEmissiveRadiance = lcdInverseAces( emissiveColor.rgb * uLcdLevel ) / uLcdExposure;
#endif`);
  };
  material.customProgramCacheKey = () => 'deskdozer-lcd-inverse-aces';
  return (renderer) => {
    u.uLcdAces.value = renderer.toneMapping === THREE.ACESFilmicToneMapping ? 1 : 0;
    u.uLcdExposure.value = Math.max(0.05, renderer.toneMappingExposure);
    u.uLcdLevel.value = Math.min(0.86, 0.72 * material.emissiveIntensity);
  };
}
// One lid shading texture per detail level, shared by every robot on the page.
const LID_SHADE = {};
function lidShade(detail) {
  if (!LID_SHADE[detail]) LID_SHADE[detail] = lidShadeTexture(detail === 'low' ? 1024 : 2048);
  return LID_SHADE[detail];
}

export function createDeskDozer(options = {}) {
  const opts = {
    shell: true,
    lcdImage: null,
    lcdIntensity: 1.15,
    lcdGlow: 0.6,
    highlightColor: '#4FC3FF',
    contactShadow: true,
    castShadow: true,
    receiveShadow: true,
    wires: true,
    detail: 'high',
    ...options,
  };
  const detail = opts.detail === 'low' ? 'low' : 'high';
  const M = shared();
  const root = new THREE.Group();
  root.name = 'DeskDozer';

  // Per robot materials: the screen, its glows, the shell (it fades) and the wires (they fade).
  const lcdMaterial = M.pScreen.clone();
  lcdMaterial.emissiveIntensity = opts.lcdIntensity;
  lcdMaterial.emissiveMap = defaultLcdTexture();
  lcdMaterial.userData.noShadow = true;
  const syncLcd = lcdColorKeeper(lcdMaterial);
  const haloMaterial = M.pHalo.clone();
  haloMaterial.map = screenHaloTexture();
  haloMaterial.opacity = opts.lcdGlow;
  haloMaterial.userData.noShadow = true;
  const windowHaloMaterial = M.pWindowHalo.clone();
  windowHaloMaterial.map = haloMaterial.map;
  windowHaloMaterial.opacity = opts.lcdGlow * 0.4;
  windowHaloMaterial.userData.noShadow = true;
  const ownTextures = [lcdMaterial.emissiveMap, haloMaterial.map];
  const remap = new Map([[M.pScreen, lcdMaterial], [M.pHalo, haloMaterial], [M.pWindowHalo, windowHaloMaterial]]);
  const shellMaterials = [];
  for (const k of ['pShellTop', 'pShellWall', 'pCover', 'pShellDark', 'pShellGroove', 'pShellPanel', 'pShellShade']) {
    const m = M[k].clone();
    remap.set(M[k], m);
    shellMaterials.push(m);
  }
  const shadeMaterial = remap.get(M.pShellShade);
  if (shellBuiltOpt(opts)) shadeMaterial.map = lidShade(detail);
  const wireMaterials = [];
  for (const m of [...Object.values(M.pWires), M.pHousing, M.pSleeve, M.pBarrel]) {
    const c = m.clone();
    remap.set(m, c);
    wireMaterials.push(c);
  }
  const sleeveMaterial = remap.get(M.pSleeve);
  const SM = { top: M.pShellTop, wall: M.pShellWall, cover: M.pCover, dark: M.pShellDark, groove: M.pShellGroove, panel: M.pShellPanel, shade: M.pShellShade, pScreen: M.pScreen, pWindowHalo: M.pWindowHalo };

  const keys = [];
  const take = (key, build) => {
    keys.push(key);
    const g = cachedPart(key, build);
    g.traverse((o) => {
      if (o.isMesh && remap.has(o.material)) o.material = remap.get(o.material);
      if (o.isMesh && o.material === lcdMaterial) o.onBeforeRender = syncLcd;
    });
    return g;
  };
  const parts = {
    chassis: take(`chassis:${detail}`, () => buildChassis(M, detail)),
    blade: take('blade', () => buildBlade(M)),
    sensor: take('sensor', () => buildSensor(M)),
    wheelL: take(`wheelL:${detail}`, () => buildWheel(M, -1, detail)),
    wheelR: take(`wheelR:${detail}`, () => buildWheel(M, 1, detail)),
    motorL: take('motorL', () => buildMotor(M, -1)),
    motorR: take('motorR', () => buildMotor(M, 1)),
    encoderL: take('encoderL', () => buildEncoder(M, -1)),
    encoderR: take('encoderR', () => buildEncoder(M, 1)),
    caster: take('caster', () => buildCaster(M)),
    breadboard: take('breadboard', () => buildBreadboard(M)),
    avr: take('avr', () => buildNano(M)),
    esp32: take('esp32', () => buildProMicroC3(M)),
    driver: take('driver', () => buildDriver(M)),
    perfboard: take('perfboard', () => buildPerfboard(M)),
    supply: take('supply', () => buildSupply(M)),
    lcd: take('lcd', () => buildLcd(M)),
    batteries: take('batteries', () => buildBatteries(M)),
  };
  for (const side of ['wheelL', 'wheelR']) parts[side].userData.spin = parts[side].getObjectByName('spin');
  const encoders = new THREE.Group();
  encoders.add(parts.encoderL, parts.encoderR);
  parts.encoderL.userData.explode = [0, 0, 1.5];
  parts.encoderR.userData.explode = [0, 0, -1.5];
  parts.encoders = encoders;
  if (opts.wires) parts.wires = take(`wires:${detail}`, () => buildWires(M, detail));
  const shellBuilt = shellBuiltOpt(opts);
  if (shellBuilt) parts.shell = take(`shell:${detail}`, () => buildShell(SM, detail));

  const subparts = {};
  if (shellBuilt) {
    for (const name of ['shellLid', 'wheelCoverL', 'wheelCoverR', 'lettering', 'lcdWindow', 'cap', 'grille']) subparts[name] = parts.shell.getObjectByName(name);
  }
  const aaPack = parts.batteries.getObjectByName('aaPack');
  const nineVolt = parts.batteries.getObjectByName('nineVolt');
  const tapeBlock = parts.batteries.getObjectByName('tapeBlock');
  const lcdHalo = parts.lcd.getObjectByName('lcdHalo');
  const wiresLow = parts.wires?.getObjectByName('wiresLow') ?? null;
  const wiresHigh = parts.wires?.getObjectByName('wiresHigh') ?? null;
  const windowScreen = parts.shell?.getObjectByName('windowScreen') ?? null;
  const windowHalo = parts.shell?.getObjectByName('windowHalo') ?? null;
  if (opts.lcdGlow <= 0) {
    lcdHalo?.removeFromParent();
    windowHalo?.removeFromParent();
  }

  for (const [name, obj] of Object.entries(parts)) {
    obj.name = name;
    if (name === 'encoderL' || name === 'encoderR') continue;
    obj.userData.base = obj.position.clone();
    root.add(obj);
  }
  root.traverse((o) => {
    if (!o.isMesh) return;
    o.castShadow = opts.castShadow && !o.material.userData.noShadow;
    o.receiveShadow = opts.receiveShadow;
  });

  let contactShadow = null;
  if (opts.contactShadow) {
    contactShadow = new THREE.Mesh(new THREE.PlaneGeometry(34, 32), M.shadow);
    contactShadow.rotation.x = -Math.PI / 2;
    contactShadow.position.set(1.0, 0.02, 0);
    contactShadow.renderOrder = -1;
    contactShadow.name = 'contactShadow';
    root.add(contactShadow);
  }

  // Shell meshes that fade, everything but the screen and its glow.
  const shellMeshes = [];
  parts.shell?.traverse((o) => {
    if (o.isMesh && o !== windowScreen && o !== windowHalo) shellMeshes.push(o);
  });

  // Anchors in each part's local space
  const anchors = {
    blade: new THREE.Vector3(DIMS.bladeFace, 4.4, 4.5),
    sensor: new THREE.Vector3(DIMS.bladeFace + 0.16, CAN_Y, 0),
    chassis: new THREE.Vector3(-7.6, DECK_TOP, -0.8),
    wheelL: new THREE.Vector3(0, 0, -1.4),
    wheelR: new THREE.Vector3(0, 0, 1.4),
    motorL: new THREE.Vector3(0, R + 1.2, -4.6),
    motorR: new THREE.Vector3(0, R + 1.2, 4.6),
    encoderL: new THREE.Vector3(0, R + 1.38, -2.81),
    encoderR: new THREE.Vector3(0, R + 1.38, 2.81),
    caster: new THREE.Vector3(-2.3, 1.0, 0),
    breadboard: new THREE.Vector3(7.6, BB_TOP, -0.6),
    avr: new THREE.Vector3(NANO.cx, PCB_Y + 0.45, NANO.cz + 1.2),
    esp32: new THREE.Vector3(ESP.cx, PCB_Y + 0.5, ESP.cz),
    driver: new THREE.Vector3(DRV.cx, PCB_Y + 0.3, DRV.cz),
    perfboard: new THREE.Vector3(0.4, PERF.top + 0.1, -5.0),
    supply: new THREE.Vector3(-0.4, SUP.top + 0.1, 5.8),
    lcd: new THREE.Vector3(LCD_SCREEN.x, LCD_SCREEN.y, LCD_SCREEN.z),
    batteries: new THREE.Vector3(AA.cx, DECK_TOP + 1.7, AA.cz),
    wires: parts.wires ? new THREE.Vector3().fromArray(parts.wires.userData.callout) : new THREE.Vector3(3, 10, 0),
    shell: new THREE.Vector3(-3.2, SHELL.top + 0.05, -5.5),
    shellLid: new THREE.Vector3(-3.2, SHELL.top + 0.05, -5.5),
    lettering: new THREE.Vector3(-5.55, SHELL.top + 0.08, 0),
    lcdWindow: new THREE.Vector3(WINDOW.cx, SHELL.top + WINDOW.h, WINDOW.cz),
    cap: new THREE.Vector3(0, SHELL.top + 0.17, 0),
    grille: new THREE.Vector3(2.26, SHELL.top, 3.6),
    wheelCoverL: new THREE.Vector3(0, R + 3.85, -10.6),
    wheelCoverR: new THREE.Vector3(0, R + 3.85, 10.6),
  };
  const windowAnchor = new THREE.Vector3(SHELL_SCREEN.x, SHELL_SCREEN.y, SHELL_SCREEN.z);

  let explodeT = 0;
  let shellT = shellBuilt ? (typeof opts.shell === 'number' ? clamp01(opts.shell) : 1) : 0;
  let shellOpacity = -1;
  let closedState = false;

  function setShellOpacity(op) {
    if (Math.abs(op - shellOpacity) < 1e-4) return;
    shellOpacity = op;
    const transparent = op < 0.999;
    for (const o of shellMeshes) {
      const m = o.material;
      if (!m) continue;
      if (o.name === 'lidShade') {
        m.opacity = op;
        continue;
      }
      if (m.transparent !== transparent) {
        m.transparent = transparent;
        m.needsUpdate = true;
      }
      m.opacity = op;
      m.depthWrite = !transparent;
    }
  }

  function apply() {
    const eS = easeInOutCubic(shellT);
    const eE = easeInOutCubic(clamp01(explodeT / SHELL_LIFT_END));
    const f = shellBuilt ? eS * (1 - eE) : 0;
    const off = SHELL_RISE * (1 - f);
    const lead = shellBuilt ? SHELL_LEAD * eS : 0;
    for (const [name, cfg] of Object.entries(EXPLODE)) {
      const obj = parts[name];
      if (!obj) continue;
      const local = clamp01((explodeT - lead - cfg.d) / (1 - MAX_DELAY - lead));
      const e = easeInOutCubic(local);
      obj.position.copy(obj.userData.base).add(_v.set(cfg.v[0] * e, cfg.v[1] * e, cfg.v[2] * e));
      for (const child of obj.children) {
        const v = child.userData.explode;
        if (!v) continue;
        child.position.set(v[0] * e, v[1] * e, v[2] * e);
      }
    }
    // Shell position, fade and what it hides
    const tallHidden = shellBuilt && off < TALL_HIDE_OFFSET;
    const lowHidden = shellBuilt && off < LOW_HIDE_OFFSET;
    closedState = tallHidden;
    if (parts.shell) {
      parts.shell.position.y = off;
      parts.shell.visible = f > 0.002;
      setShellOpacity(smooth(0, 0.35, f));
      if (windowScreen) windowScreen.visible = tallHidden;
      if (windowHalo) windowHalo.visible = tallHidden;
    }
    parts.lcd.visible = !tallHidden;
    tapeBlock.visible = !tallHidden;
    nineVolt.visible = !lowHidden;
    aaPack.visible = !lowHidden;
    for (const name of LOW_PARTS) parts[name].visible = !lowHidden;
    // Wires fade over most of the separation, so they thin out while the boards lift instead of vanishing,
    // and the exploded stack still reads cleanly at the end.
    const fade = 1 - easeInOutCubic(clamp01((explodeT - lead - 0.02) / 0.62));
    if (parts.wires) {
      parts.wires.visible = fade > 0.01;
      wiresHigh.visible = !tallHidden;
      wiresLow.visible = !lowHidden;
    }
    for (const m of wireMaterials) {
      const base = m === sleeveMaterial ? 0.72 : 1;
      const transparent = fade < 0.999 || base < 1;
      if (m.transparent !== transparent) {
        m.transparent = transparent;
        m.needsUpdate = true;
      }
      m.opacity = fade * base;
      m.depthWrite = fade >= 0.999 && base === 1;
    }
  }

  function setExplode(t) {
    explodeT = clamp01(t);
    apply();
  }

  function setShell(t) {
    if (!shellBuilt) return;
    shellT = clamp01(t);
    apply();
  }

  const objFor = (name) => parts[name] ?? subparts[name] ?? null;
  function isShown(obj) {
    for (let o = obj; o && o !== root; o = o.parent) if (!o.visible) return false;
    return true;
  }

  function getCallouts(names) {
    const list = names ?? (closedState ? DEFAULT_CALLOUTS_CLOSED : DEFAULT_CALLOUTS);
    root.updateWorldMatrix(true, true);
    return list
      .map((name) => {
        let key = name === 'encoders' ? 'encoderL' : name === 'wheelCovers' ? 'wheelCoverR' : name;
        if (key === 'sonar') key = 'sensor';
        let obj = objFor(key);
        let anchor = anchors[key];
        // With the shell closed the LCD picture shows in the window.
        if (key === 'lcd' && closedState && windowScreen) {
          obj = windowScreen.parent;
          anchor = windowAnchor;
        }
        if (!obj || !anchor) return null;
        const [label, detailText] = LABELS[name] ?? [name, ''];
        return { name, label, detail: detailText, anchor: anchor.clone().applyMatrix4(obj.matrixWorld), visible: isShown(obj) };
      })
      .filter(Boolean);
  }

  function setWheelSpin(left, right) {
    parts.wheelL.userData.spin.rotation.z = -left;
    parts.wheelR.userData.spin.rotation.z = -right;
  }

  function setLcdTexture(texture, glowColor) {
    lcdMaterial.emissiveMap = texture;
    lcdMaterial.needsUpdate = true;
    const tint = glowColor ? new THREE.Color(glowColor) : texture?.image ? averageColor(texture.image) : null;
    if (tint) {
      haloMaterial.color.copy(tint);
      windowHaloMaterial.color.copy(tint);
    }
  }

  const loader = new THREE.TextureLoader();
  function loadLcdImage(url) {
    return loader.loadAsync(url).then((tex) => {
      tex.colorSpace = THREE.SRGBColorSpace;
      tex.magFilter = THREE.NearestFilter;
      tex.minFilter = THREE.LinearMipmapLinearFilter;
      tex.anisotropy = 4;
      ownTextures.push(tex);
      setLcdTexture(tex);
      return tex;
    });
  }
  if (opts.lcdImage) loadLcdImage(opts.lcdImage).catch((err) => console.warn('[robot] LCD image failed to load', err));

  const rimMaterial = makeRimMaterial(opts.highlightColor);
  const overlays = new Map();
  function overlaysFor(name) {
    if (overlays.has(name)) return overlays.get(name);
    const list = [];
    objFor(name)?.traverse((o) => {
      if (!o.isMesh || o.userData.isOverlay) return;
      // Glow planes and baked shadows are flat helper quads. A rim on them reads as a solid colored square.
      const m = o.material;
      if (o.name === 'contactShadow' || m?.blending === THREE.AdditiveBlending || m?.userData?.noShadow) return;
      const ov = new THREE.Mesh(o.geometry, rimMaterial);
      ov.userData.isOverlay = true;
      ov.renderOrder = 10;
      ov.visible = false;
      ov.castShadow = false;
      ov.receiveShadow = false;
      ov.raycast = () => {};
      list.push(ov);
      o.add(ov);
    });
    overlays.set(name, list);
    return list;
  }
  let highlighted = [];
  function setHighlight(name) {
    for (const ov of highlighted) ov.visible = false;
    highlighted = [];
    if (!name) return;
    const names = [...(GROUP_ALIASES[name] ?? [name])];
    // The LCD shows in the window while the shell is closed, so its frame lights up too.
    if (name === 'lcd' && subparts.lcdWindow) names.push('lcdWindow');
    for (const n of names) {
      for (const ov of overlaysFor(n)) {
        ov.visible = true;
        highlighted.push(ov);
      }
    }
  }

  // Rim color (any THREE.Color input) and strength (0 hides it, 1 is the default look).
  function setHighlightColor(color) {
    rimMaterial.uniforms.color.value.set(color);
  }
  function setHighlightIntensity(v) {
    rimMaterial.uniforms.intensity.value = v;
  }

  function setPose(pose, mat) {
    if (mat) mat.placePose(root, pose);
    else {
      root.position.set(pose.xCm, 0, pose.yCm);
      root.rotation.set(0, -pose.headingRad, 0);
    }
  }

  let disposed = false;
  function dispose() {
    if (disposed) return;
    disposed = true;
    for (const list of overlays.values()) for (const ov of list) ov.removeFromParent();
    keys.forEach(releasePart);
    contactShadow?.geometry.dispose();
    for (const m of [...wireMaterials, ...shellMaterials]) m.dispose();
    lcdMaterial.dispose();
    haloMaterial.dispose();
    windowHaloMaterial.dispose();
    rimMaterial.dispose();
    ownTextures.forEach((t) => t.dispose());
    root.removeFromParent();
  }

  apply();
  return {
    group: root,
    parts,
    subparts,
    dims: DIMS,
    setShell,
    getShell: () => shellT,
    setExplode,
    getExplode: () => explodeT,
    getCallouts,
    setWheelSpin,
    setLcdTexture,
    loadLcdImage,
    setHighlight,
    setHighlightColor,
    setHighlightIntensity,
    setPose,
    dispose,
  };
}

// ---------------------------------------------------------------------------------------------
// Desk mat and push objects

export function createDeskMat({ widthCm = 120, depthCm = 100, markerCm = 5, gridCm = 10, color = '#101217' } = {}) {
  const W = widthCm;
  const D = depthCm;
  const px = 2048;
  const py = Math.round((px * D) / W);
  const map = canvasTexture(px, py, (g, w, h) => {
    g.fillStyle = color;
    g.fillRect(0, 0, w, h);
    const r = rng(9);
    for (let i = 0; i < 9000; i++) {
      g.fillStyle = `rgba(255,255,255,${r() * 0.025})`;
      g.fillRect(r() * w, r() * h, 1.5, 1.5);
    }
    const sx = w / W;
    const sy = h / D;
    g.lineWidth = 1.2;
    for (let x = gridCm; x < W; x += gridCm) {
      g.strokeStyle = x % 50 === 0 ? 'rgba(255,255,255,0.10)' : 'rgba(255,255,255,0.055)';
      g.beginPath();
      g.moveTo(x * sx, 0);
      g.lineTo(x * sx, h);
      g.stroke();
    }
    for (let y = gridCm; y < D; y += gridCm) {
      g.strokeStyle = y % 50 === 0 ? 'rgba(255,255,255,0.10)' : 'rgba(255,255,255,0.055)';
      g.beginPath();
      g.moveTo(0, y * sy);
      g.lineTo(w, y * sy);
      g.stroke();
    }
    g.strokeStyle = 'rgba(255,255,255,0.14)';
    g.lineWidth = 3;
    g.strokeRect(1.5, 1.5, w - 3, h - 3);
  });
  map.wrapS = map.wrapT = THREE.ClampToEdgeWrapping;
  map.anisotropy = 8;
  const group = new THREE.Group();
  group.name = 'DeskMat';
  const matMaterial = new THREE.MeshPhysicalMaterial({ map, roughness: 0.9, metalness: 0, sheen: 0.12, sheenColor: new THREE.Color(0x5a6070), sheenRoughness: 0.8 });
  const slab = new THREE.Mesh(rbox(W, 0.4, D, 0.2, 2), matMaterial);
  slab.position.y = -0.2;
  slab.receiveShadow = true;
  group.add(slab);
  const blue = new THREE.MeshStandardMaterial({ color: 0x1b64c8, roughness: 0.66 });
  const red = new THREE.MeshStandardMaterial({ color: 0xc8232b, roughness: 0.66 });
  const tape = rbox(markerCm, 0.04, markerCm, 0.02, 1);
  for (const [cx, cz] of [[0, 0], [1, 0], [1, 1], [0, 1]]) {
    const isRed = cx === 1 && cz === 1;
    const m = new THREE.Mesh(tape, isRed ? red : blue);
    m.position.set((cx ? 1 : -1) * (W / 2 - markerCm / 2), 0.02, (cz ? 1 : -1) * (D / 2 - markerCm / 2));
    m.receiveShadow = true;
    group.add(m);
  }
  function planToLocal(xCm, yCm, target = new THREE.Vector3()) {
    return target.set(xCm - W / 2, 0, yCm - D / 2);
  }
  function placePose(object3D, pose) {
    planToLocal(pose.xCm, pose.yCm, object3D.position);
    object3D.rotation.set(0, -pose.headingRad, 0);
  }
  return { group, widthCm: W, depthCm: D, planToLocal, placePose, material: matMaterial };
}

function blockMaterial(color) {
  return new THREE.MeshPhysicalMaterial({ color, roughness: 0.42, metalness: 0, clearcoat: 0.5, clearcoatRoughness: 0.3, sheen: 0.2, sheenColor: new THREE.Color(0xffffff) });
}

export function createPushBlock({ w = 6, d = 6, h = 6, color = '#F2EFE8', radius } = {}) {
  const r = radius ?? Math.min(0.6, w / 6, d / 6, h / 6);
  const material = blockMaterial(color);
  const mesh = new THREE.Mesh(rbox(w, h, d, r, 3), material);
  mesh.position.y = h / 2;
  mesh.castShadow = true;
  mesh.receiveShadow = true;
  const group = new THREE.Group();
  group.add(mesh);
  return { group, mesh, material };
}

export function createPushPrism({ points, h = 6, color = '#F2EFE8' } = {}) {
  const bevel = Math.min(0.35, h / 8);
  const shape = new THREE.Shape(points.map((p) => new THREE.Vector2(p.x, -p.y)));
  const geo = new THREE.ExtrudeGeometry(shape, { depth: h - bevel * 2, bevelEnabled: true, bevelThickness: bevel, bevelSize: bevel * 0.6, bevelSegments: 3, curveSegments: 8 });
  geo.rotateX(-Math.PI / 2);
  geo.translate(0, bevel, 0);
  geo.computeVertexNormals();
  const material = blockMaterial(color);
  const mesh = new THREE.Mesh(geo, material);
  mesh.castShadow = true;
  mesh.receiveShadow = true;
  const group = new THREE.Group();
  group.add(mesh);
  return { group, mesh, material };
}
