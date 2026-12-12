import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

// A drone flies the corridors of the ECS 3rd floor (my real lidar scan, voxelized to 8 cm) and the cloud
// appears only where its lidar can see: in range, in the field of view, and not behind a wall.
// The gimbal patterns, speeds and holds match acis_sensors.c in the DJI Manifold 3 data-collection app.

const DEG = Math.PI / 180;
const SRC = 'models/ecs-floor-4cm.bin?v=3';
const FLY_HEIGHT = 1.0;                 // metres above the floor
const MAX_SPEED = 2.2;                  // m/s on straights
const MIN_SPEED = 0.7;                  // m/s through tight turns and doorways
const RANGE = 12;                       // lidar range, metres
const RETURN_RATE = 0.35;               // share of visible points that return a hit each frame
const LAPS_BEFORE_RESET = 2;
const DRONE_SCALE = 1.6;                // drawn a bit larger than life, still fits through doorways
const CELL = 0.2;                       // wall map cell, metres
const BUCKET = 1;                       // point lookup bucket, metres
const RAYS = 720;

// Flight path (x, z in metres), planned through open space only (at least 0.3 m from any wall, tighter only
// in doorways), following the route I drew: from the lab out to the corridor loop and back into the lab.
const ROUTE = [[1.44,-12.49],[1.52,-12.93],[1.35,-13.35],[1.0,-13.66],[0.56,-13.78],[0.09,-13.86],[-0.39,-13.9],[-0.88,-13.94],[-1.37,-13.96],[-1.86,-13.98],[-2.35,-14.01],[-2.82,-14.08],[-3.27,-14.19],[-3.71,-14.35],[-4.12,-14.55],[-4.54,-14.76],[-4.96,-14.94],[-5.4,-15.08],[-5.86,-15.18],[-6.31,-15.3],[-6.56,-15.69],[-6.72,-16.09],[-6.72,-16.53],[-6.58,-16.95],[-6.3,-17.3],[-5.93,-17.57],[-5.5,-17.73],[-5.04,-17.82],[-4.56,-17.86],[-4.06,-17.87],[-3.57,-17.88],[-3.07,-17.88],[-2.58,-17.86],[-2.11,-17.83],[-1.67,-17.81],[-1.24,-17.81],[-0.79,-17.85],[-0.32,-17.91],[0.14,-17.98],[0.6,-18.09],[1.05,-18.21],[1.5,-18.33],[1.96,-18.42],[2.44,-18.46],[2.94,-18.48],[3.44,-18.48],[3.94,-18.48],[4.44,-18.48],[4.94,-18.48],[5.44,-18.48],[5.94,-18.48],[6.44,-18.47],[6.93,-18.45],[7.38,-18.37],[7.77,-18.17],[8.05,-17.85],[8.2,-17.43],[8.26,-16.98],[8.28,-16.51],[8.27,-16.03],[8.27,-15.54],[8.27,-15.04],[8.27,-14.54],[8.27,-14.04],[8.27,-13.54],[8.27,-13.04],[8.27,-12.54],[8.27,-12.04],[8.27,-11.55],[8.26,-11.07],[8.23,-10.61],[8.19,-10.14],[8.17,-9.66],[8.14,-9.17],[8.11,-8.69],[8.08,-8.2],[8.07,-7.7],[8.07,-7.21],[8.07,-6.71],[8.07,-6.21],[8.07,-5.71],[8.07,-5.21],[8.07,-4.71],[8.07,-4.21],[8.07,-3.71],[8.07,-3.21],[8.07,-2.71],[8.07,-2.21],[8.07,-1.71],[8.07,-1.21],[8.07,-0.71],[8.07,-0.21],[8.07,0.29],[8.07,0.79],[8.07,1.29],[8.07,1.79],[8.07,2.29],[8.07,2.79],[8.07,3.29],[8.07,3.79],[8.07,4.29],[8.07,4.79],[8.07,5.29],[8.07,5.79],[8.07,6.29],[8.07,6.79],[8.06,7.29],[8.05,7.79],[8.02,8.27],[7.99,8.76],[7.97,9.26],[7.97,9.75],[7.97,10.25],[7.97,10.75],[7.97,11.25],[7.97,11.75],[7.97,12.25],[7.97,12.74],[7.97,13.22],[7.97,13.69],[7.97,14.18],[7.97,14.67],[7.97,15.17],[7.97,15.67],[7.97,16.17],[7.97,16.67],[7.99,17.16],[8.01,17.65],[8.04,18.14],[8.04,18.62],[7.98,19.09],[7.85,19.54],[7.64,19.93],[7.34,20.24],[6.94,20.42],[6.48,20.5],[5.99,20.52],[5.49,20.52],[4.99,20.52],[4.49,20.52],[3.99,20.52],[3.49,20.52],[2.99,20.52],[2.5,20.51],[2.01,20.5],[1.57,20.39],[1.13,20.5],[0.65,20.51],[0.15,20.52],[-0.34,20.52],[-0.84,20.52],[-1.34,20.53],[-1.82,20.56],[-2.26,20.59],[-2.69,20.59],[-3.13,20.56],[-3.6,20.54],[-4.1,20.52],[-4.59,20.52],[-5.09,20.52],[-5.58,20.48],[-6.03,20.38],[-6.4,20.17],[-6.66,19.82],[-6.81,19.4],[-6.88,18.93],[-6.92,18.44],[-6.94,17.95],[-6.96,17.46],[-6.99,16.97],[-7.02,16.49],[-7.02,15.99],[-7.0,15.5],[-6.96,15.02],[-6.9,14.55],[-6.85,14.07],[-6.84,13.57],[-6.83,13.07],[-6.83,12.57],[-6.84,12.08],[-6.85,11.58],[-6.88,11.09],[-6.91,10.6],[-6.93,10.11],[-6.93,9.61],[-6.93,9.11],[-6.93,8.62],[-6.93,8.12],[-6.92,7.62],[-6.89,7.13],[-6.86,6.65],[-6.84,6.15],[-6.83,5.66],[-6.83,5.16],[-6.83,4.66],[-6.83,4.16],[-6.83,3.66],[-6.83,3.16],[-6.83,2.66],[-6.83,2.16],[-6.83,1.66],[-6.83,1.16],[-6.83,0.66],[-6.82,0.16],[-6.79,-0.33],[-6.76,-0.81],[-6.74,-1.31],[-6.73,-1.8],[-6.73,-2.3],[-6.73,-2.8],[-6.73,-3.3],[-6.73,-3.8],[-6.74,-4.29],[-6.74,-4.78],[-6.74,-5.25],[-6.74,-5.73],[-6.73,-6.22],[-6.72,-6.71],[-6.65,-7.18],[-6.6,-7.65],[-6.27,-8.02],[-5.8,-8.08],[-5.37,-8.24],[-5.16,-8.66],[-4.74,-8.87],[-4.26,-8.91],[-3.82,-9.06],[-3.36,-9.16],[-2.89,-9.22],[-2.4,-9.26],[-1.91,-9.27],[-1.41,-9.28],[-0.91,-9.28],[-0.42,-9.29],[0.06,-9.34],[0.48,-9.47],[0.8,-9.74],[1.0,-10.12],[1.09,-10.56],[1.11,-11.03],[1.06,-11.49],[1.06,-11.93],[1.31,-12.32]];

// Gimbal patterns, relative to the drone's heading. [yaw, pitch, holdMs], speed in deg/s.
const PATTERNS = {
    'Sweep': { speed: 22.5, steps: [[45, 0, 0], [-45, 0, 0]] },
    'Step & Stare': {
        speed: 30,
        steps: [[-60, 0, 1000], [-30, 0, 1000], [0, 0, 1000], [30, 0, 1000], [60, 0, 1000],
            [30, 0, 1000], [0, 0, 1000], [-30, 0, 1000]],
    },
    'Raster': {
        speed: 22.5,
        steps: [[-45, 0, 0], [45, 0, 0], [45, -15, 0], [-45, -15, 0], [-45, -30, 0], [45, -30, 0],
            [45, -15, 0], [-45, -15, 0]],
    },
    'Tilt Scan': { speed: 20, steps: [[0, -60, 0], [0, 0, 0]] },
};
const MODES = ['360°', ...Object.keys(PATTERNS)];
const SPIN_VFOV = [-55, 55];            // spinning lidar: all the way round, wide vertical band
const SPIN_RATE = 0.5;                  // turns per second
const SPIN_WIDTH = 30;                  // degrees of the sweep that return hits at any moment
const GIMBAL_FOV_H = 18;                // half-angles of the gimbal lidar's field of view
const GIMBAL_FOV_V = 26;
const BASE_PITCH = -8;

// File: uint32 count, then int16 x, y, z in millimetres per point, then uint8 intensity per point
// Is this browser drawing WebGL on the CPU (no graphics chip)? Then the full cloud is far too heavy.
function isSoftwareGL(gl) {
    try {
        const ext = gl.getExtension('WEBGL_debug_renderer_info');
        const name = String(gl.getParameter(ext ? ext.UNMASKED_RENDERER_WEBGL : gl.RENDERER));
        return /swiftshader|basic render|llvmpipe|softpipe|software|\bwarp\b/i.test(name);
    } catch (e) {
        return false;
    }
}

function parseCloud(buf) {
    const count = new DataView(buf).getUint32(0, true);
    const mm = new Int16Array(buf, 4, count * 3);
    const position = new Float32Array(count * 3);
    for (let k = 0; k < count * 3; k++) position[k] = mm[k] / 1000;
    const intensity = new Uint8Array(buf, 4 + count * 6, count);
    return { count, position, intensity };
}

// 2D wall map and 1 m buckets, both built from the points themselves.
function buildIndex({ count, position }) {
    let minX = Infinity, maxX = -Infinity, minZ = Infinity, maxZ = -Infinity;
    for (let i = 0; i < count; i++) {
        const x = position[i * 3], z = position[i * 3 + 2];
        if (x < minX) minX = x; if (x > maxX) maxX = x;
        if (z < minZ) minZ = z; if (z > maxZ) maxZ = z;
    }
    // A cell is a wall when points fill most of the 1.1-2.0 m band (counted in 8 cm layers). Starting at
    // 1.1 m skips furniture and the dotted trail of the operator's legs along the walked path.
    const W = Math.ceil((maxX - minX) / CELL) + 1, H = Math.ceil((maxZ - minZ) / CELL) + 1;
    const layers = new Uint32Array(W * H);
    for (let i = 0; i < count; i++) {
        const y = position[i * 3 + 1];
        if (y <= 1.1 || y >= 2.0) continue;
        const c = Math.floor((position[i * 3] - minX) / CELL), r = Math.floor((position[i * 3 + 2] - minZ) / CELL);
        layers[r * W + c] |= 1 << Math.floor((y - 1.1) / 0.08);
    }
    const wall = new Uint8Array(W * H);
    for (let k = 0; k < W * H; k++) {
        let v = layers[k], n = 0;
        while (v) { v &= v - 1; n++; }
        wall[k] = n >= 5 ? 1 : 0;
    }
    // Points sorted into buckets so only those near the drone are checked
    const BW = Math.ceil((maxX - minX) / BUCKET) + 1, BH = Math.ceil((maxZ - minZ) / BUCKET) + 1;
    const bucketOf = new Uint32Array(count), start = new Uint32Array(BW * BH + 1);
    for (let i = 0; i < count; i++) {
        const b = Math.floor((position[i * 3 + 2] - minZ) / BUCKET) * BW + Math.floor((position[i * 3] - minX) / BUCKET);
        bucketOf[i] = b;
        start[b + 1]++;
    }
    for (let b = 0; b < BW * BH; b++) start[b + 1] += start[b];
    const fill = start.slice(0, BW * BH), order = new Uint32Array(count);
    for (let i = 0; i < count; i++) order[fill[bucketOf[i]]++] = i;
    return { minX, minZ, W, H, wall, BW, BH, start, order };
}

function buildPath() {
    const curve = new THREE.CatmullRomCurve3(ROUTE.map(([x, z]) => new THREE.Vector3(x, FLY_HEIGHT, z)), true, 'centripetal');
    const N = 2400;
    const pts = curve.getSpacedPoints(N);
    const length = curve.getLength();
    const ds = length / N;
    const heading = new Float32Array(N), speed = new Float32Array(N);
    for (let i = 0; i < N; i++) {
        const a = pts[i], b = pts[(i + 1) % N];
        heading[i] = Math.atan2(b.x - a.x, -(b.z - a.z));   // 0 = -z, positive turns right
    }
    // Slow down where the heading changes quickly (corners, doorways, the turn-around in the lab)
    for (let i = 0; i < N; i++) {
        let turn = 0;
        for (let k = -12; k <= 12; k++) {
            let d = heading[(i + k + 1 + N) % N] - heading[(i + k + N) % N];
            d = Math.atan2(Math.sin(d), Math.cos(d));
            turn += Math.abs(d);
        }
        const rate = turn / (25 * ds);                       // rad per metre
        speed[i] = Math.max(MIN_SPEED, MAX_SPEED / (1 + rate * 1.4));
    }
    return { pts, heading, speed, N, length };
}

function makeDrone() {
    const g = new THREE.Group();
    const dark = new THREE.MeshBasicMaterial({ color: 0xe9eef5 });
    const body = new THREE.Mesh(new THREE.BoxGeometry(0.16, 0.06, 0.22), dark);
    g.add(body);
    const rotors = [];
    const discMat = new THREE.MeshBasicMaterial({ color: 0x9fd8ff, transparent: true, opacity: 0.35, side: THREE.DoubleSide, depthWrite: false });
    const bladeMat = new THREE.MeshBasicMaterial({ color: 0xffffff });
    [[1, 1], [1, -1], [-1, 1], [-1, -1]].forEach(([sx, sz], k) => {
        const arm = new THREE.Mesh(new THREE.BoxGeometry(0.02, 0.02, 0.2), dark);
        arm.position.set(sx * 0.07, 0, sz * 0.07);
        arm.rotation.y = Math.atan2(sx, sz);
        g.add(arm);
        const hub = new THREE.Group();
        hub.position.set(sx * 0.14, 0.04, sz * 0.14);
        const disc = new THREE.Mesh(new THREE.CircleGeometry(0.09, 24), discMat);
        disc.rotation.x = -Math.PI / 2;
        hub.add(disc);
        const blade = new THREE.Mesh(new THREE.BoxGeometry(0.18, 0.005, 0.02), bladeMat);
        hub.add(blade);
        hub.userData.dir = k % 3 === 0 ? 1 : -1;
        g.add(hub);
        rotors.push(hub);
    });
    const led = new THREE.Mesh(new THREE.SphereGeometry(0.025, 8, 6), new THREE.MeshBasicMaterial({ color: 0x4ade80 }));
    led.position.set(0, 0, -0.12);
    g.add(led);
    g.scale.setScalar(DRONE_SCALE);
    g.rotation.order = 'YXZ';
    return { group: g, rotors };
}

function initScan(root, buf) {
    const stage = root.querySelector('.model-stage');
    const tabBox = root.querySelector('.model-tabs:not(.view-tabs)');
    const viewBox = root.querySelector('.view-tabs');
    const reduceMotion = window.matchMedia('(prefers-reduced-motion: reduce)').matches;

    const cloud = parseCloud(buf);
    const index = buildIndex(cloud);
    const path = buildPath();
    const { count, position, intensity } = cloud;
    {   // lay the points out bucket by bucket, so those near the drone sit together in memory and each frame
        // only that stretch of the highlight buffer goes to the GPU (not all 2.6 MB of it)
        const o = index.order, p2 = new Float32Array(count * 3), i2 = new Uint8Array(count);
        for (let j = 0; j < count; j++) {
            const i = o[j];
            p2[j * 3] = position[i * 3]; p2[j * 3 + 1] = position[i * 3 + 1]; p2[j * 3 + 2] = position[i * 3 + 2];
            i2[j] = intensity[i]; o[j] = j;
        }
        position.set(p2); intensity.set(i2);
    }

    // no MSAA: on 2.6 M round points it multiplies the pixel work and barely shows
    const renderer = new THREE.WebGLRenderer({ antialias: false, alpha: true });
    const MAX_DPR = Math.min(window.devicePixelRatio, 1.5);
    // Light mode, for browsers drawing 3D without a graphics chip (software WebGL): a quarter of the points,
    // drawn bigger, lower resolution and 20 fps. Chosen from the driver name, or later if it still can't keep up.
    let light = isSoftwareGL(renderer.getContext());
    let dpr = light ? Math.min(MAX_DPR, 0.75) : MAX_DPR;
    renderer.setPixelRatio(dpr);
    stage.prepend(renderer.domElement);

    const scene = new THREE.Scene();
    const camera = new THREE.PerspectiveCamera(38, 4 / 3, 0.1, 500);
    camera.position.set(35, 39, 35);
    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.dampingFactor = 0.1;                     // same glide at 30 fps as the default 0.05 at 60
    controls.minDistance = 4;
    controls.maxDistance = 140;
    controls.target.set(0, 0, 0);
    controls.update();

    // Two views. Follow: the camera rides behind the drone; drag to look around it, and after a few idle
    // seconds it eases back behind. Overview: the whole floor, turning slowly when left alone.
    const IDLE_MS = 5000;
    // Whole-floor framing: frame what has been scanned so far (all of it under reduced motion), at the closest
    // distance (from ~38 deg above) where that box stays on screen from every side of the slow turn, so the
    // view doesn't breathe in and out as it rotates. It widens as the map grows.
    const box = new THREE.Box3();
    for (let i = 0; i < count; i++) box.expandByPoint(new THREE.Vector3(position[i * 3], position[i * 3 + 1], position[i * 3 + 2]));
    const seen = new THREE.Box3();
    const OVERVIEW_DIR = new THREE.Vector3(35, 39, 35).normalize();
    const OVERVIEW_PHI = Math.acos(OVERVIEW_DIR.y);
    const MIN_FRAME = 12;                             // never frame less than this many metres across
    const corners = Array.from({ length: 8 }, () => new THREE.Vector3());
    const probe = new THREE.PerspectiveCamera(), pv = new THREE.Vector3(), dir = new THREE.Vector3();
    const frameBox = new THREE.Box3(), frameCenter = new THREE.Vector3(), half = new THREE.Vector3();
    let frameDist = 60, frameAt = -Infinity;
    function fits(theta, d) {
        dir.setFromSphericalCoords(d, OVERVIEW_PHI, theta);
        probe.position.copy(frameCenter).add(dir); probe.lookAt(frameCenter); probe.updateMatrixWorld();
        return corners.every((c) => { pv.copy(c).project(probe); return Math.abs(pv.x) <= 0.92 && Math.abs(pv.y) <= 0.88 && pv.z < 1; });
    }
    function updateFrame(now) {
        if (now - frameAt < 400) return;
        frameAt = now;
        frameBox.copy(reduceMotion || seen.isEmpty() ? box : seen);
        if (!reduceMotion) frameBox.expandByPoint(drone.position);
        frameBox.min.y = box.min.y; frameBox.max.y = box.max.y;
        frameBox.getCenter(frameCenter); frameBox.getSize(half).multiplyScalar(0.5);
        half.x = Math.max(half.x, MIN_FRAME / 2); half.z = Math.max(half.z, MIN_FRAME / 2);
        for (let i = 0; i < 8; i++) corners[i].set(frameCenter.x + (i & 1 ? half.x : -half.x), frameCenter.y + (i & 2 ? half.y : -half.y), frameCenter.z + (i & 4 ? half.z : -half.z));
        probe.fov = camera.fov; probe.aspect = camera.aspect; probe.near = camera.near; probe.far = camera.far; probe.updateProjectionMatrix();
        frameDist = 0;
        for (let t = 0; t < 24; t++) {
            const theta = t / 24 * Math.PI * 2;
            let lo = 3, hi = controls.maxDistance;
            for (let k = 0; k < 18; k++) { const m = (lo + hi) / 2; if (fits(theta, m)) hi = m; else lo = m; }
            frameDist = Math.max(frameDist, hi);
        }
    }
    const FOLLOW_BACK = 9, FOLLOW_UP = 10;
    let view = null, interacting = false, lastInteract = -Infinity, idleTimer = null;
    controls.autoRotateSpeed = 0.5;
    controls.addEventListener('start', () => {
        interacting = true;
        controls.autoRotate = false;
        clearTimeout(idleTimer);
    });
    controls.addEventListener('end', () => {
        interacting = false;
        lastInteract = performance.now();
        clearTimeout(idleTimer);
        if (!reduceMotion && view === 'Overview') idleTimer = setTimeout(() => { controls.autoRotate = true; }, IDLE_MS);
    });

    // Colour by height (blue floor -> red ceiling), a little brighter where the return was strong
    const color = new Uint8Array(count * 3);                // 8-bit colour: a third of the GPU traffic of floats
    const c = new THREE.Color();
    for (let i = 0; i < count; i++) {
        const t = THREE.MathUtils.clamp((position[i * 3 + 1] + 0.2) / 2.4, 0, 1);
        c.setHSL(0.62 - t * 0.62, 0.7, 0.42 + 0.18 * Math.min(intensity[i] / 120, 1));
        color[i * 3] = Math.round(c.r * 255); color[i * 3 + 1] = Math.round(c.g * 255); color[i * 3 + 2] = Math.round(c.b * 255);
    }
    // state: 0 unseen, 128 seen, up to 255 just hit (glows, then settles back to 128)
    const state = new Uint8Array(count).fill(reduceMotion ? 128 : 0);
    const geo = new THREE.BufferGeometry();
    // the GPU gets positions as 16-bit millimetres (the file's own format), scaled to metres in the shader;
    // the float copy stays in JS for the scan
    const mm = new Int16Array(count * 3);
    for (let k = 0; k < count * 3; k++) mm[k] = Math.round(position[k] * 1000);
    geo.setAttribute('position', new THREE.BufferAttribute(mm, 3));
    geo.setAttribute('color', new THREE.BufferAttribute(color, 3, true));
    const stateAttr = new THREE.BufferAttribute(state, 1, true);
    geo.setAttribute('state', stateAttr);
    const mat = new THREE.ShaderMaterial({
        transparent: true,
        depthWrite: false,
        vertexShader: `
            attribute float state; attribute vec3 color;
            varying vec3 vColor; varying float vAlpha;
            uniform float scale; uniform float fade; uniform float sizeMul;
            void main() {
                if (state < 0.01) {                           // not scanned yet (invisible anyway): skip it before the rasteriser
                    gl_Position = vec4(2.0, 2.0, 2.0, 1.0); gl_PointSize = 0.0; vColor = vec3(0.0); vAlpha = 0.0; return;
                }
                vec4 mv = modelViewMatrix * vec4(position * 0.001, 1.0);
                gl_Position = projectionMatrix * mv;
                float glow = clamp((state - 0.5) * 2.0, 0.0, 1.0);
                gl_PointSize = min(max(0.035 * sizeMul * scale / -mv.z, 1.0) * (1.0 + glow * 0.5), 7.0 * sizeMul);   // ~3.5 cm points (the cloud is on a 3 cm grid), never under 1 px
                vColor = mix(color, vec3(1.0), glow * 0.7);
                vAlpha = state > 0.01 ? max(fade, glow) : 0.0;
            }`,
        fragmentShader: `
            varying vec3 vColor; varying float vAlpha;
            void main() {
                vec2 p = gl_PointCoord - 0.5;
                if (dot(p, p) > 0.25 || vAlpha < 0.01) discard;
                gl_FragColor = vec4(vColor, vAlpha);
            }`,
        uniforms: { scale: { value: 220 }, fade: { value: 1 }, sizeMul: { value: 1 } },
    });
    const LIGHT_STEP = 4;                                    // light mode draws every 4th point (evenly spread: points are bucket-ordered)
    function useLight() {
        const idx = new Uint32Array(Math.ceil(count / LIGHT_STEP));
        for (let k = 0; k < idx.length; k++) idx[k] = k * LIGHT_STEP;
        geo.setIndex(new THREE.BufferAttribute(idx, 1));
        mat.uniforms.sizeMul.value = 1.7;
    }
    if (light) useLight();
    const cloudPoints = new THREE.Points(geo, mat);
    cloudPoints.frustumCulled = false;                        // its bounds would be in mm; it is always in view anyway
    scene.add(cloudPoints);

    const { group: drone, rotors } = makeDrone();
    scene.add(drone);
    const lastDronePos = new THREE.Vector3();

    // Trail of the last stretch flown
    const TRAIL = 160;
    const trailPos = new Float32Array(TRAIL * 3);
    const trailGeo = new THREE.BufferGeometry();
    trailGeo.setAttribute('position', new THREE.BufferAttribute(trailPos, 3));
    trailGeo.setDrawRange(0, 0);
    const trail = new THREE.Line(trailGeo, new THREE.LineBasicMaterial({ color: 0xffcc33, transparent: true, opacity: 0.55 }));
    scene.add(trail);
    let trailCount = 0, trailTimer = 0;

    // Scan visuals: a spinning fan for the 360° lidar, a beam for the gimbal patterns
    const fan = new THREE.Mesh(
        new THREE.CircleGeometry(RANGE, 24, (90 - SPIN_WIDTH / 2) * DEG, SPIN_WIDTH * DEG),
        new THREE.MeshBasicMaterial({ color: 0x7fd4ff, transparent: true, opacity: 0.1, side: THREE.DoubleSide, depthWrite: false }),
    );
    fan.rotation.x = -Math.PI / 2;
    const fanHolder = new THREE.Group();
    fanHolder.add(fan);
    scene.add(fanHolder);

    const L = 7, bw = Math.tan(GIMBAL_FOV_H * DEG) * L, bh = Math.tan(GIMBAL_FOV_V * DEG) * L;
    const beamGeo = new THREE.BufferGeometry();
    beamGeo.setAttribute('position', new THREE.Float32BufferAttribute([0, 0, 0, -bw, -bh, -L, bw, -bh, -L, bw, bh, -L, -bw, bh, -L], 3));
    beamGeo.setIndex([0, 1, 2, 0, 2, 3, 0, 3, 4, 0, 4, 1]);
    const beam = new THREE.Mesh(beamGeo, new THREE.MeshBasicMaterial({
        color: 0x7fd4ff, transparent: true, opacity: 0.13, side: THREE.DoubleSide, depthWrite: false,
    }));
    beam.rotation.order = 'YXZ';
    scene.add(beam);

    // Flight state
    let s = 0, laps = 0, yaw = path.heading[0], spin = 0;
    let fading = 0;
    const hits = [];                                  // indices currently glowing
    const range = new Float32Array(RAYS);

    let mode, pattern, stepIndex, gimbalYaw, gimbalPitch, holdLeft;
    function setMode(name) {
        mode = name;
        pattern = PATTERNS[name] || null;
        if (pattern) {
            const start = pattern.steps[pattern.steps.length - 1];
            stepIndex = 0;
            holdLeft = 0;
            gimbalYaw = start[0];
            gimbalPitch = start[1];
        }
        laps = 0;
        fading = 0;
        mat.uniforms.fade.value = 1;
        if (!reduceMotion) {
            state.fill(0);
            hits.length = 0;
        }
        stateAttr.clearUpdateRanges();
        stateAttr.needsUpdate = true;
        fanHolder.visible = !reduceMotion && !pattern;
        beam.visible = !reduceMotion && !!pattern;
        tabBox.querySelectorAll('button').forEach((b) => b.classList.toggle('active', b.dataset.mode === name));
    }
    MODES.forEach((name) => {
        const b = document.createElement('button');
        b.type = 'button';
        b.textContent = name;
        b.dataset.mode = name;
        b.addEventListener('click', () => setMode(name));
        tabBox.append(b);
    });
    tabBox.setAttribute('aria-label', 'Scan mode');
    setMode(MODES[0]);

    function moveGimbal(dt) {
        if (holdLeft > 0) {
            holdLeft -= dt * 1000;
            return;
        }
        const [ty, tp, hold] = pattern.steps[stepIndex];
        const dy = ty - gimbalYaw, dp = tp - gimbalPitch;
        const dist = Math.hypot(dy, dp), step = pattern.speed * dt;
        if (dist <= step) {
            gimbalYaw = ty;
            gimbalPitch = tp;
            holdLeft = hold;
            stepIndex = (stepIndex + 1) % pattern.steps.length;
        } else {
            gimbalYaw += dy / dist * step;
            gimbalPitch += dp / dist * step;
        }
    }

    function placeDrone(dt) {
        const i = Math.floor(s / path.length * path.N) % path.N;
        const v = path.speed[i];
        s += v * dt;
        if (s >= path.length) {
            s -= path.length;
            if (++laps >= LAPS_BEFORE_RESET) fading = 1.2;   // fade the cloud out, then scan again
        }
        const f = s / path.length * path.N;
        const i0 = Math.floor(f) % path.N, i1 = (i0 + 1) % path.N, k = f - Math.floor(f);
        drone.position.lerpVectors(path.pts[i0], path.pts[i1], k);
        drone.position.y = FLY_HEIGHT + Math.sin(performance.now() / 600) * 0.03;
        let d = path.heading[i0] - yaw;
        d = Math.atan2(Math.sin(d), Math.cos(d));
        yaw += d * Math.min(1, dt * 4);
        drone.rotation.set(0, -yaw, 0);
        drone.rotation.z = THREE.MathUtils.clamp(-d * 0.3, -0.3, 0.3);   // bank into turns
        drone.rotation.x = -0.08 * v / MAX_SPEED;                          // nose down when fast
        rotors.forEach((r) => { r.rotation.y += r.userData.dir * dt * 60; });

        trailTimer += dt;
        if (trailTimer > 0.15) {
            trailTimer = 0;
            trailPos.copyWithin(3, 0, (TRAIL - 1) * 3);
            trailPos[0] = drone.position.x; trailPos[1] = FLY_HEIGHT; trailPos[2] = drone.position.z;
            trailCount = Math.min(trailCount + 1, TRAIL);
            trailGeo.setDrawRange(0, trailCount);
            trailGeo.attributes.position.needsUpdate = true;
        }
    }

    // How far the drone can see in each direction before a wall
    function castRays(px, pz) {
        const { minX, minZ, W, H, wall } = index;
        for (let a = 0; a < RAYS; a++) {
            const ang = a / RAYS * Math.PI * 2;
            const dx = Math.sin(ang), dz = -Math.cos(ang);
            let r = 0.35;                                   // start just outside the drone
            for (; r < RANGE; r += 0.1) {
                const c = Math.floor((px + dx * r - minX) / CELL), w = Math.floor((pz + dz * r - minZ) / CELL);
                if (c < 0 || w < 0 || c >= W || w >= H) break;
                if (wall[w * W + c]) break;
            }
            range[a] = r;
        }
    }

    let frameNo = 0;
    function scan(dt) {
        const px = drone.position.x, pz = drone.position.z, py = FLY_HEIGHT;
        castRays(px, pz);

        let aim = 0, pitchC = 0, halfH = Math.PI, loT, hiT;
        if (pattern) {
            aim = yaw + gimbalYaw * DEG;
            pitchC = (gimbalPitch + BASE_PITCH) * DEG;
            halfH = GIMBAL_FOV_H * DEG;
            loT = Math.tan(pitchC - GIMBAL_FOV_V * DEG);
            hiT = Math.tan(Math.min(pitchC + GIMBAL_FOV_V * DEG, 80 * DEG));
            beam.position.set(px, py, pz);
            beam.rotation.set(pitchC, -aim, 0);
        } else {
            loT = Math.tan(SPIN_VFOV[0] * DEG);
            hiT = Math.tan(SPIN_VFOV[1] * DEG);
            spin = (spin + dt * Math.PI * 2 * SPIN_RATE) % (Math.PI * 2);
            aim = spin;
            halfH = SPIN_WIDTH / 2 * DEG;
            fanHolder.position.set(px, py, pz);
            fanHolder.rotation.y = -spin;
        }

        const { minX, minZ, BW, BH, start, order } = index;
        const b0x = Math.max(0, Math.floor((px - RANGE - minX) / BUCKET)), b1x = Math.min(BW - 1, Math.floor((px + RANGE - minX) / BUCKET));
        const b0z = Math.max(0, Math.floor((pz - RANGE - minZ) / BUCKET)), b1z = Math.min(BH - 1, Math.floor((pz + RANGE - minZ) / BUCKET));
        // full: a fifth of the nearby points each frame; light: half of the drawn ones (only those can be seen)
        const step = light ? LIGHT_STEP : 1, passes = light ? 2 : 5, stride = step * passes;
        const offset = (frameNo++ % passes) * step;
        let lo = Infinity, hi = -1;                       // the range of points whose state changes this frame
        const rate = Math.min(1, RETURN_RATE * stride);
        for (let bz = b0z; bz <= b1z; bz++) {
            for (let bx = b0x; bx <= b1x; bx++) {
                // skip whole buckets that are out of range or outside the beam
                const cdx = minX + (bx + 0.5) * BUCKET - px, cdz = minZ + (bz + 0.5) * BUCKET - pz;
                const bd = Math.hypot(cdx, cdz);
                if (bd > RANGE + BUCKET) continue;
                if (bd > BUCKET) {
                    let rel = Math.atan2(cdx, -cdz) - aim;
                    rel = Math.atan2(Math.sin(rel), Math.cos(rel));
                    if (Math.abs(rel) > halfH + Math.asin(Math.min(1, 0.75 * BUCKET / bd))) continue;
                }
                const b = bz * BW + bx;
                for (let j = Math.ceil(start[b] / step) * step + offset; j < start[b + 1]; j += stride) {
                    const i = order[j];
                    if (state[i] > 200) continue;
                    const dx = position[i * 3] - px, dz = position[i * 3 + 2] - pz;
                    const r2 = dx * dx + dz * dz;
                    if (r2 > RANGE * RANGE) continue;
                    const r = Math.sqrt(r2), dy = position[i * 3 + 1] - py;
                    if (dy < loT * r || dy > hiT * r) continue;
                    let az = Math.atan2(dx, -dz);
                    {
                        // only where the beam points right now, so hits appear in step with it
                        let rel = az - aim;
                        rel = Math.atan2(Math.sin(rel), Math.cos(rel));
                        if (Math.abs(rel) > halfH) continue;
                    }
                    if (az < 0) az += Math.PI * 2;
                    if (r > range[Math.floor(az / (Math.PI * 2) * RAYS) % RAYS] + 0.3) continue;   // behind a wall
                    if (Math.random() > rate) continue;
                    if (state[i] < 129) hits.push(i);
                    if (i < lo) lo = i; if (i > hi) hi = i;
                    if (state[i] === 0) seen.expandByPoint(pv.set(position[i * 3], position[i * 3 + 1], position[i * 3 + 2]));
                    state[i] = 255;
                }
            }
        }
        // Fresh hits glow, then settle
        let w = 0;
        for (let k = 0; k < hits.length; k++) {
            const i = hits[k];
            if (i < lo) lo = i; if (i > hi) hi = i;
            const v = state[i] - Math.max(1, Math.round(dt * 300));
            if (v > 128) {
                state[i] = v;
                hits[w++] = i;
            } else {
                state[i] = 128;
            }
        }
        hits.length = w;
        if (hi >= lo) {                               // upload only the stretch that changed
            stateAttr.clearUpdateRanges();
            stateAttr.addUpdateRange(lo, hi - lo + 1);
            stateAttr.needsUpdate = true;
        }
    }

    function resize() {
        const width = stage.clientWidth, height = stage.clientHeight;
        if (!width || !height) return;
        renderer.setSize(width, height, false);
        camera.aspect = width / height;
        camera.updateProjectionMatrix();
        mat.uniforms.scale.value = height * renderer.getPixelRatio() / (2 * Math.tan(camera.fov * DEG / 2));
    }
    new ResizeObserver(resize).observe(stage);
    resize();

    // Only animate while the card is on screen
    let visible = true;
    new IntersectionObserver((entries) => { visible = entries.some((e) => e.isIntersecting); }).observe(stage);

    const behind = new THREE.Vector3();
    function followSpot(out) {
        behind.set(-Math.sin(yaw), 0, Math.cos(yaw));
        return out.copy(drone.position).addScaledVector(behind, FOLLOW_BACK).setY(FLY_HEIGHT + FOLLOW_UP);
    }
    const desired = new THREE.Vector3(), moved = new THREE.Vector3();
    function followCamera(dt, now) {
        moved.subVectors(drone.position, lastDronePos);
        camera.position.add(moved);                   // carry the camera along with the drone
        controls.target.copy(drone.position);
        if (!interacting && now - lastInteract > IDLE_MS) {
            camera.position.lerp(followSpot(desired), 1 - Math.exp(-dt * 1.5));
        }
    }

    // Whole floor, left alone: ease back to the framing that fits the floor (keeping the slow turn)
    const offset = new THREE.Vector3(), sph = new THREE.Spherical();
    function overviewCamera(dt, now) {
        if (interacting || now - lastInteract <= IDLE_MS) return;
        updateFrame(now);
        const k = 1 - Math.exp(-dt * 1.2);
        offset.subVectors(camera.position, controls.target);
        controls.target.lerp(frameCenter, k);
        sph.setFromVector3(offset);
        sph.radius += (frameDist - sph.radius) * k;
        sph.phi += (OVERVIEW_PHI - sph.phi) * k;
        camera.position.copy(controls.target).add(offset.setFromSpherical(sph));
    }

    function setView(name) {
        view = name;
        clearTimeout(idleTimer);
        if (name === 'Follow') {
            controls.autoRotate = false;
            controls.target.copy(drone.position);
            followSpot(camera.position);
        } else {
            controls.autoRotate = !reduceMotion;
            frameAt = -Infinity; updateFrame(performance.now());
            controls.target.copy(frameCenter);
            camera.position.copy(frameCenter).addScaledVector(OVERVIEW_DIR, frameDist);
        }
        lastInteract = -Infinity;
        controls.update();
        viewBox.querySelectorAll('button').forEach((b) => b.classList.toggle('active', b.dataset.view === name));
    }

    placeDrone(0);
    lastDronePos.copy(drone.position);
    ['Follow', 'Overview'].forEach((name) => {
        const b = document.createElement('button');
        b.type = 'button';
        b.textContent = name === 'Follow' ? 'Follow drone' : 'Whole floor';
        b.dataset.view = name;
        b.addEventListener('click', () => setView(name));
        viewBox.append(b);
    });
    setView(reduceMotion ? 'Overview' : 'Follow');
    // On a slow GPU, step the resolution down until it keeps up (checked over 2 s windows, only while on screen)
    let winStart = -1, winFrames = 0, windows = 0;
    function adaptResolution(now) {
        if (winStart < 0) { winStart = now; winFrames = 0; return; }
        winFrames++;
        if (now - winStart < 2000) return;
        const fps = winFrames * 1000 / (now - winStart);
        winStart = now; winFrames = 0;
        if (windows++ === 0) return;                              // the first window still has start-up work in it
        if (fps < 24 && dpr > 0.75) {                             // drawing is capped at 30 fps, so below 24 it is struggling
            dpr = Math.max(0.75, dpr - 0.25);
            renderer.setPixelRatio(dpr);
            resize();
        } else if (fps < 15 && !light) {                          // already at the lowest resolution: switch to light mode
            light = true; frameMs = 48;
            useLight();
        }
    }
    // Drawn at most 30 times a second: half the GPU and main-thread work of 60, and the motion is slow anyway
    // (everything steps by the real time between draws, so speeds don't change)
    let frameMs = light ? 48 : 30;                            // 30 fps, 20 in light mode
    let last = performance.now();
    renderer.setAnimationLoop((now) => {
        if (!visible) { winStart = -1; last = now; return; }
        if (now - last < frameMs) return;
        const dt = Math.max(0, Math.min((now - last) / 1000, 0.05));   // rAF time can trail performance.now()
        last = now;
        adaptResolution(now);
        if (!reduceMotion) {
            if (fading > 0) {
                fading -= dt;
                mat.uniforms.fade.value = Math.max(fading / 1.2, 0);
                if (fading <= 0) {
                    laps = 0;
                    state.fill(0);
                    hits.length = 0;
                    seen.makeEmpty();
                    stateAttr.clearUpdateRanges();
                    stateAttr.needsUpdate = true;
                    mat.uniforms.fade.value = 1;
                }
            }
            lastDronePos.copy(drone.position);
            placeDrone(dt);
            if (pattern) moveGimbal(dt);
            scan(dt);
            if (view === 'Follow') followCamera(dt, performance.now());
            else overviewCamera(dt, performance.now());
        }
        controls.update();
        renderer.render(scene, camera);
    });
}

document.querySelectorAll('.scan-demo').forEach((root) => {
    const status = root.querySelector('.model-status');
    const io = new IntersectionObserver((entries) => {
        if (!entries.some((e) => e.isIntersecting)) return;
        io.disconnect();
        status.textContent = 'Loading scan…';
        status.hidden = false;
        fetch(SRC)
            .then((res) => {
                if (!res.ok) throw new Error(res.status);
                return res.arrayBuffer();
            })
            .then((buf) => {
                initScan(root, buf);
                status.hidden = true;
            })
            .catch(() => {
                status.textContent = 'The scan could not be loaded.';
            });
    }, { rootMargin: '200px' });
    io.observe(root);
});
