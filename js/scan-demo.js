import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

// A drone flies the corridors of the ECS 3rd floor (my real lidar scan, voxelized to 8 cm) and the cloud
// appears only where its lidar can see: in range, in the field of view, and not behind a wall.
// The gimbal patterns, speeds and holds match acis_sensors.c in the DJI Manifold 3 data-collection app.

const DEG = Math.PI / 180;
const SRC = 'models/ecs-floor-4cm.bin';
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
const ROUTE = [[-1.73,-12.62],[-1.64,-12.78],[-1.45,-13.1],[-1.16,-13.42],[-0.8,-13.67],[-0.38,-13.83],[0.07,-13.95],[0.54,-14.03],[1.02,-14.08],[1.5,-14.13],[1.96,-14.22],[2.39,-14.38],[2.79,-14.6],[3.1,-14.95],[3.2,-15.39],[3.24,-15.88],[3.04,-16.3],[2.54,-16.3],[2.11,-16.26],[1.72,-16.53],[1.34,-16.81],[1.25,-17.27],[1.46,-17.69],[1.81,-18.03],[2.17,-18.36],[2.63,-18.45],[3.11,-18.5],[3.58,-18.57],[4.06,-18.63],[4.49,-18.8],[4.95,-18.88],[5.42,-18.94],[5.86,-18.9],[6.35,-18.88],[6.75,-18.66],[6.85,-18.21],[6.95,-17.75],[7.08,-17.31],[7.25,-16.88],[7.41,-16.44],[7.51,-15.98],[7.54,-15.5],[7.55,-15.0],[7.55,-14.5],[7.55,-14.0],[7.55,-13.5],[7.54,-13.01],[7.52,-12.52],[7.31,-12.11],[6.93,-11.87],[6.58,-11.51],[6.23,-11.16],[5.91,-10.8],[5.65,-10.41],[5.5,-9.98],[5.43,-9.55],[5.47,-9.12],[5.58,-8.7],[5.75,-8.27],[5.98,-7.88],[6.29,-7.54],[6.64,-7.21],[7.1,-7.1],[7.54,-6.98],[7.83,-6.61],[7.85,-6.12],[7.92,-5.64],[7.95,-5.16],[7.97,-4.67],[8.0,-4.18],[8.02,-3.69],[8.03,-3.2],[8.02,-2.71],[7.99,-2.23],[7.97,-1.74],[7.97,-1.25],[8.0,-0.76],[8.03,-0.27],[8.04,0.22],[8.05,0.72],[8.03,1.21],[8.01,1.7],[7.97,2.18],[7.93,2.67],[7.89,3.15],[7.86,3.64],[7.84,4.13],[7.81,4.62],[7.78,5.1],[7.77,5.59],[7.76,6.09],[7.88,6.54],[7.97,6.95],[7.77,7.35],[7.78,7.83],[7.88,8.26],[7.77,8.7],[7.75,9.18],[7.71,9.66],[7.71,10.13],[7.75,10.6],[7.85,11.06],[7.9,11.53],[8.11,11.93],[7.97,12.35],[8.03,12.81],[8.0,13.27],[8.14,13.69],[8.32,14.1],[8.06,14.48],[7.73,14.84],[7.68,15.31],[7.76,15.77],[7.92,16.2],[7.99,16.67],[8.04,17.15],[8.04,17.64],[8.0,18.12],[7.96,18.6],[7.73,19.01],[7.44,19.38],[7.04,19.61],[6.66,19.89],[6.26,20.13],[5.82,20.29],[5.36,20.37],[4.87,20.4],[4.37,20.41],[3.88,20.42],[3.39,20.45],[2.91,20.47],[2.42,20.49],[1.93,20.47],[1.49,20.36],[1.04,20.44],[0.6,20.57],[0.11,20.58],[-0.38,20.6],[-0.88,20.6],[-1.38,20.61],[-1.86,20.63],[-2.31,20.66],[-2.74,20.68],[-3.18,20.65],[-3.64,20.62],[-4.13,20.6],[-4.63,20.6],[-5.13,20.6],[-5.62,20.57],[-6.08,20.49],[-6.49,20.3],[-6.8,19.99],[-6.99,19.6],[-7.03,19.17],[-6.97,18.72],[-6.88,18.27],[-6.75,17.84],[-6.67,17.36],[-6.21,17.29],[-5.87,16.97],[-5.86,16.48],[-5.84,15.99],[-5.83,15.56],[-6.17,15.21],[-6.62,15.09],[-7.0,14.83],[-7.35,14.48],[-7.44,14.02],[-7.44,13.52],[-7.45,13.02],[-7.45,12.52],[-7.45,12.02],[-7.45,11.52],[-7.45,11.02],[-7.45,10.52],[-7.45,10.02],[-7.45,9.52],[-7.45,9.02],[-7.45,8.52],[-7.44,8.02],[-7.42,7.53],[-7.38,7.05],[-7.34,6.57],[-7.29,6.09],[-7.25,5.6],[-7.21,5.12],[-7.18,4.63],[-7.16,4.14],[-7.15,3.64],[-7.15,3.14],[-7.15,2.65],[-7.15,2.15],[-7.13,1.67],[-7.1,1.21],[-7.05,0.76],[-6.98,0.29],[-6.92,-0.18],[-6.85,-0.65],[-6.77,-1.12],[-6.69,-1.58],[-6.62,-2.05],[-6.58,-2.54],[-6.56,-3.03],[-6.55,-3.53],[-6.55,-4.02],[-6.54,-4.52],[-6.52,-5.01],[-6.48,-5.5],[-6.42,-5.97],[-6.34,-6.44],[-6.24,-6.9],[-6.18,-7.37],[-6.13,-7.85],[-6.05,-8.32],[-5.95,-8.78],[-5.64,-9.15],[-5.57,-9.62],[-5.57,-10.11],[-5.64,-10.57],[-5.7,-11.03],[-5.66,-11.5],[-5.71,-11.97],[-5.67,-12.47],[-6.0,-12.83],[-6.38,-13.07],[-6.79,-12.94],[-7.13,-13.2],[-7.38,-13.58],[-7.53,-14.01],[-7.45,-14.46],[-7.06,-14.69],[-6.6,-14.79],[-6.18,-14.91],[-5.85,-15.13],[-5.61,-15.47],[-5.42,-15.87],[-5.27,-16.3],[-5.14,-16.75],[-5.07,-17.21],[-4.71,-17.48],[-4.31,-17.72],[-3.88,-17.88],[-3.39,-17.88],[-2.91,-17.84],[-2.43,-17.78],[-1.96,-17.73],[-1.47,-17.71],[-0.97,-17.7],[-0.47,-17.7],[0.02,-17.72],[0.5,-17.76],[0.97,-17.84],[1.44,-17.92],[1.86,-18.11],[2.25,-18.37],[2.71,-18.48],[3.19,-18.51],[3.66,-18.58],[4.14,-18.64],[4.56,-18.84],[5.03,-18.89],[5.49,-18.95],[5.95,-18.9],[6.44,-18.88],[6.81,-18.6],[6.9,-18.14],[6.97,-17.67],[7.12,-17.23],[7.29,-16.8],[7.43,-16.37],[7.52,-15.95],[7.55,-15.64],[7.55,-15.57],[7.53,-15.79],[7.48,-16.19],[7.35,-16.62],[7.18,-17.05],[6.99,-17.47],[6.94,-17.95],[6.84,-18.4],[6.61,-18.8],[6.16,-18.89],[5.69,-18.93],[5.24,-18.9],[4.76,-18.86],[4.33,-18.7],[3.87,-18.61],[3.4,-18.52],[2.92,-18.48],[2.46,-18.39],[2.02,-18.25],[1.66,-17.9],[1.32,-17.55],[1.25,-17.07],[1.51,-16.74],[1.89,-16.46],[2.25,-16.3],[2.74,-16.29],[3.18,-16.15],[3.24,-15.69],[3.18,-15.21],[2.98,-14.82],[2.63,-14.51],[2.16,-14.45],[1.7,-14.38],[1.23,-14.3],[0.78,-14.18],[0.33,-14.05],[-0.11,-13.92],[-0.55,-13.78],[-0.96,-13.58],[-1.29,-13.3],[-1.54,-12.97],[-1.69,-12.69]];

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

    const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    stage.prepend(renderer.domElement);

    const scene = new THREE.Scene();
    const camera = new THREE.PerspectiveCamera(38, 4 / 3, 0.1, 500);
    camera.position.set(35, 39, 35);
    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.minDistance = 4;
    controls.maxDistance = 140;
    controls.target.set(0, 0, 0);
    controls.update();

    // Two views. Follow: the camera rides behind the drone; drag to look around it, and after a few idle
    // seconds it eases back behind. Overview: the whole floor, turning slowly when left alone.
    const IDLE_MS = 5000;
    const OVERVIEW_POS = new THREE.Vector3(35, 39, 35);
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
    const color = new Float32Array(count * 3);
    const c = new THREE.Color();
    for (let i = 0; i < count; i++) {
        const t = THREE.MathUtils.clamp((position[i * 3 + 1] + 0.2) / 2.4, 0, 1);
        c.setHSL(0.62 - t * 0.62, 0.7, 0.42 + 0.18 * Math.min(intensity[i] / 120, 1));
        color[i * 3] = c.r; color[i * 3 + 1] = c.g; color[i * 3 + 2] = c.b;
    }
    // state: 0 unseen, 128 seen, up to 255 just hit (glows, then settles back to 128)
    const state = new Uint8Array(count).fill(reduceMotion ? 128 : 0);
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(position, 3));
    geo.setAttribute('color', new THREE.BufferAttribute(color, 3));
    const stateAttr = new THREE.BufferAttribute(state, 1, true);
    geo.setAttribute('state', stateAttr);
    const mat = new THREE.ShaderMaterial({
        transparent: true,
        depthWrite: false,
        vertexShader: `
            attribute float state; attribute vec3 color;
            varying vec3 vColor; varying float vAlpha;
            uniform float scale; uniform float fade;
            void main() {
                vec4 mv = modelViewMatrix * vec4(position, 1.0);
                gl_Position = projectionMatrix * mv;
                float glow = clamp((state - 0.5) * 2.0, 0.0, 1.0);
                gl_PointSize = min(max(0.06 * scale / -mv.z, 1.6) * (1.0 + glow * 0.5), 9.0);   // ~6 cm points, never under 1.6 px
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
        uniforms: { scale: { value: 220 }, fade: { value: 1 } },
    });
    scene.add(new THREE.Points(geo, mat));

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
        const stride = 2, offset = frameNo++ % stride;      // check half the nearby points each frame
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
                for (let j = start[b] + offset; j < start[b + 1]; j += stride) {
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
                    state[i] = 255;
                }
            }
        }
        // Fresh hits glow, then settle
        let w = 0;
        for (let k = 0; k < hits.length; k++) {
            const i = hits[k];
            const v = state[i] - Math.max(1, Math.round(dt * 300));
            if (v > 128) {
                state[i] = v;
                hits[w++] = i;
            } else {
                state[i] = 128;
            }
        }
        hits.length = w;
        stateAttr.needsUpdate = true;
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

    function setView(name) {
        view = name;
        clearTimeout(idleTimer);
        if (name === 'Follow') {
            controls.autoRotate = false;
            controls.target.copy(drone.position);
            followSpot(camera.position);
        } else {
            controls.autoRotate = !reduceMotion;
            controls.target.set(0, 0, 0);
            camera.position.copy(OVERVIEW_POS);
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
    let last = performance.now();
    renderer.setAnimationLoop((now) => {
        const dt = Math.max(0, Math.min((now - last) / 1000, 0.05));   // rAF time can trail performance.now()
        last = now;
        if (!visible) return;
        if (!reduceMotion) {
            if (fading > 0) {
                fading -= dt;
                mat.uniforms.fade.value = Math.max(fading / 1.2, 0);
                if (fading <= 0) {
                    laps = 0;
                    state.fill(0);
                    hits.length = 0;
                    stateAttr.needsUpdate = true;
                    mat.uniforms.fade.value = 1;
                }
            }
            lastDronePos.copy(drone.position);
            placeDrone(dt);
            if (pattern) moveGimbal(dt);
            scan(dt);
            if (view === 'Follow') followCamera(dt, performance.now());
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
