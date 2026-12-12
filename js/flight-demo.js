// Manifold 3 pilot controls, shown in a small warehouse: an automatic tour that presses each control of the
// DJI Pilot 2 widget panel (same icons, same messages as the app) and shows what the aircraft does.
// The flight patterns are built exactly as acis_flight.c builds them, the gimbal patterns are the step lists
// in acis_sensors.c. Nothing here is interactive except the camera (drag to look around).

import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';

const ICON = 'images/pilot-widgets/';
const DEG = Math.PI / 180;
const HOVER = 1.6;                          // m, hover height
const HOME = new THREE.Vector3(-6.5, HOVER, 5);
const DRONE_SCALE = 1.3;                    // the aircraft is drawn larger than life so it reads in the room
const IDLE_MS = 4000;

/* ---------------------------------------------------------------------------------------------------------
 * Flight patterns, ported from acis_flight.c
 * ------------------------------------------------------------------------------------------------------- */
const MAX_SPEED_M_S = 3, MAX_VERTICAL_M_S = 1, YAW_RATE_DEG_S = 20, AREA_MAX_STEPS = 512, CORRIDOR_STOP_M = 3;
const step = (f = 0, r = 0, u = 0, yaw = 0, holdMs = 0, untilFrontM = 0) => ({ f, r, u, yaw, holdMs, untilFrontM });

function moveSeconds(speedMs, st) {
    const speed = Math.min(speedMs, MAX_SPEED_M_S);
    const dist = Math.hypot(st.f, st.r, st.u);
    return Math.max(dist / speed, Math.abs(st.u) / MAX_VERTICAL_M_S, Math.abs(st.yaw) / YAW_RATE_DEG_S);
}
function goTo(rt, f, s) {
    if (Math.abs(f - rt.f) < 0.01 && Math.abs(s - rt.s) < 0.01) return;
    if (rt.steps.length === AREA_MAX_STEPS) { rt.full = true; return; }
    rt.steps.push(step(f - rt.f, rt.side * (s - rt.s)));
    rt.f = f; rt.s = s;
}
function lanes(rt, a, alongForward) {
    const laneM = alongForward ? a.length : a.width;
    const spanM = alongForward ? a.width : a.length;
    const n = Math.ceil(spanM / a.spacing - 0.01) + 1;
    const gapM = spanM / (n - 1);
    let alongFar = (alongForward ? rt.f : rt.s) > laneM / 2;
    const acrossFar = (alongForward ? rt.s : rt.f) > spanM / 2;
    for (let i = 0; i < n; i++) {
        const across = acrossFar ? spanM - i * gapM : i * gapM;
        const from = alongFar ? laneM : 0, to = alongFar ? 0 : laneM;
        if (alongForward) { goTo(rt, from, across); goTo(rt, to, across); }
        else { goTo(rt, across, from); goTo(rt, across, to); }
        alongFar = !alongFar;
    }
}
const FLIGHT = [
    { name: 'Square', icon: 'flight_square', speed: 0.5, build: (rt, a) => { goTo(rt, a.length, 0); goTo(rt, a.length, a.width); goTo(rt, 0, a.width); goTo(rt, 0, 0); } },
    { name: 'Spin Scan', icon: 'flight_spin', speed: 0.5, steps: [0, 1, 2, 3].map(() => step(0, 0, 0, 90, 1000)) },
    { name: 'Lawnmower', icon: 'flight_lawnmower', speed: 0.5, build: (rt, a) => { lanes(rt, a, true); goTo(rt, 0, 0); } },
    { name: 'Ladder', icon: 'flight_ladder', speed: 0.5, steps: [step(0, 0, 2), step(0, 0, 2), step(0, 0, -4)] },
    { name: 'Crosshatch', icon: 'flight_crosshatch', speed: 0.5, build: (rt, a) => { lanes(rt, a, true); lanes(rt, a, false); goTo(rt, 0, 0); } },
    { name: 'Corridor', icon: 'flight_corridor', speed: 0.2, corridor: true,
        build: (rt, a) => { rt.steps.push(step(a.length, 0, 0, 0, 0, CORRIDOR_STOP_M)); rt.info = `: up to ${a.length} m, to ${CORRIDOR_STOP_M} m before the end`; } },
];
const AREA = { length: 8, width: 6, spacing: 2, left: false };

/* Gimbal patterns, from acis_sensors.c: (yaw, pitch in degrees, hold ms), and the speed in deg/s */
const GIMBAL = [
    { name: 'Sweep', icon: 'pat_sweep', speed: 2 * 45 / 4, steps: [[45, 0, 0], [-45, 0, 0]] },
    { name: 'Step & Stare', icon: 'pat_step', speed: 30, steps: [[-60, 0, 1000], [-30, 0, 1000], [0, 0, 1000], [30, 0, 1000], [60, 0, 1000], [30, 0, 1000], [0, 0, 1000], [-30, 0, 1000]] },
    { name: 'Raster', icon: 'pat_raster', speed: 22.5, steps: [[-45, 0, 0], [45, 0, 0], [45, -15, 0], [-45, -15, 0], [-45, -30, 0], [45, -30, 0], [45, -15, 0], [-45, -15, 0]] },
    { name: 'Tilt Scan', icon: 'pat_tilt', speed: 20, steps: [[0, -60, 0], [0, 0, 0]] },
];
const ASSIST = [
    { name: 'Off', icon: 'assist_off' }, { name: 'Watch only', icon: 'assist_watch' }, { name: 'On', icon: 'assist_on' },
];

/* The widget panel, in the order of widget_config.json */
const WIDGETS = [
    { key: 'capture', name: 'Capture All', type: 'button' },
    { key: 'record', name: 'Start/Stop Recording', type: 'switch' },
    { key: 'rate', name: 'Picture Rate', type: 'scale' },
    { key: 'l3', name: 'Payload Lidar Record', type: 'switch' },
    { key: 'gimbal', name: 'Gimbal Pattern', type: 'list', items: GIMBAL },
    { key: 'flight', name: 'Flight Pattern', type: 'list', items: FLIGHT },
    { key: 'fly', name: 'Fly Pattern', type: 'switch' },
    { key: 'assist', name: 'Obstacle Assist', type: 'list', items: ASSIST },
];

/* Tour chapters, shown as a caption under the view */
const CHAPTERS = [
    ['Capture All', 'One press: a picture from all 12 stereo cameras and 40 frames (about 4 s) from the built-in lidar.'],
    ['Start/Stop Recording', 'Records the stereo cameras and every built-in lidar frame until switched off; the frames become one point cloud.'],
    ['Picture Rate', 'Slider 0-100 sets the time between pictures: 5 = 0.5 s, 100 = 10 s, 0 = no pictures.'],
    ['Payload Lidar Record', 'Starts the Zenmuse L3 recording and sweeps its gimbal ±45° around the nose.'],
    ['Gimbal Pattern', 'Changes how the L3 gimbal moves while it records: Sweep, Step & Stare, Raster, Tilt Scan.'],
    ['Flight Pattern · Fly Pattern', 'Pick a pattern, flip Fly Pattern: it flies it once from the hover, then hands control back.'],
    ['Obstacle Assist', 'Watches the lidar while the pilot flies. Watch only says what it would do; On brakes for the pilot.'],
];

/* ---------------------------------------------------------------------------------------------------------
 * Scene
 * ------------------------------------------------------------------------------------------------------- */
function floorTexture() {
    const PX = 40, W = 26, D = 20;
    const cv = document.createElement('canvas'); cv.width = W * PX; cv.height = D * PX;
    const g = cv.getContext('2d');
    g.fillStyle = '#7c8086'; g.fillRect(0, 0, cv.width, cv.height);
    for (let i = 0; i < 9000; i++) {         // concrete speckle
        const v = 110 + Math.random() * 40 | 0;
        g.fillStyle = `rgba(${v},${v + 2},${v + 6},0.18)`;
        g.fillRect(Math.random() * cv.width, Math.random() * cv.height, 2, 2);
    }
    const X = (x) => (x + 13) * PX, Z = (z) => (z + 10) * PX;
    g.strokeStyle = 'rgba(40,42,46,0.45)'; g.lineWidth = 2;
    for (let x = -12; x <= 12; x += 4) { g.beginPath(); g.moveTo(X(x), 0); g.lineTo(X(x), cv.height); g.stroke(); }
    for (let z = -8; z <= 8; z += 4) { g.beginPath(); g.moveTo(0, Z(z)); g.lineTo(cv.width, Z(z)); g.stroke(); }
    g.fillStyle = '#e3b23c';                 // yellow floor lines along the racks
    for (const [x0, z0, x1, z1] of [[-11.5, -7.85, 11.5, -7.75], [3.35, -6.4, 3.45, 5.6], [10.15, -6.4, 10.25, 5.6], [-11.5, 7.2, 3.6, 7.3]]) {
        g.fillRect(X(x0), Z(z0), X(x1) - X(x0), Z(z1) - Z(z0));
    }
    // take-off pad
    g.strokeStyle = '#e3b23c'; g.lineWidth = 5;
    g.beginPath(); g.arc(X(HOME.x), Z(HOME.z), 1.1 * PX, 0, Math.PI * 2); g.stroke();
    g.lineWidth = 7; g.beginPath();
    g.moveTo(X(HOME.x - 0.4), Z(HOME.z - 0.5)); g.lineTo(X(HOME.x - 0.4), Z(HOME.z + 0.5));
    g.moveTo(X(HOME.x + 0.4), Z(HOME.z - 0.5)); g.lineTo(X(HOME.x + 0.4), Z(HOME.z + 0.5));
    g.moveTo(X(HOME.x - 0.4), Z(HOME.z)); g.lineTo(X(HOME.x + 0.4), Z(HOME.z)); g.stroke();
    const t = new THREE.CanvasTexture(cv); t.colorSpace = THREE.SRGBColorSpace; t.anisotropy = 4;
    return t;
}

function buildWarehouse(scene) {
    const colliders = [];
    // every static box is merged into one mesh per material (a few draw calls instead of a thousand);
    // the boxes themselves stay out of the scene and are only used for the lidar rays
    const buckets = new Map();
    const add = (mesh, collide = true) => {
        mesh.updateMatrixWorld();
        if (!buckets.has(mesh.material)) buckets.set(mesh.material, []);
        buckets.get(mesh.material).push(mesh.geometry.clone().applyMatrix4(mesh.matrixWorld));
        if (collide) colliders.push(mesh);
        return mesh;
    };
    const box = (w, h, d, mat, x, y, z) => { const m = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), mat); m.position.set(x, y, z); return m; };

    const floor = new THREE.Mesh(new THREE.PlaneGeometry(26, 20), new THREE.MeshStandardMaterial({ map: floorTexture(), roughness: 0.95 }));
    floor.rotation.x = -Math.PI / 2; floor.receiveShadow = true; floor.updateMatrixWorld(); scene.add(floor); colliders.push(floor);

    // two walls, cut away on the camera side
    const wallMat = new THREE.MeshStandardMaterial({ color: 0xa9afb7, roughness: 0.9 });
    const ribMat = new THREE.MeshStandardMaterial({ color: 0x8e959e, roughness: 0.8 });
    add(box(26, 7, 0.2, wallMat, 0, 3.5, -10.1));
    add(box(0.2, 7, 20, wallMat, -13.1, 3.5, 0));
    for (let x = -12; x <= 12; x += 2) add(box(0.12, 7, 0.12, ribMat, x, 3.5, -9.95), false);
    for (let z = -9; z <= 9; z += 2) add(box(0.12, 7, 0.12, ribMat, -12.95, 3.5, z), false);
    const door = new THREE.MeshStandardMaterial({ color: 0x6d747d, roughness: 0.7 });   // roller door
    add(box(3.6, 4.2, 0.1, door, -10.2, 2.1, -9.97), false);
    for (let y = 0.3; y < 4.2; y += 0.3) add(box(3.6, 0.03, 0.04, ribMat, -10.2, y, -9.9), false);
    const steel = new THREE.MeshStandardMaterial({ color: 0x3c4148, roughness: 0.6, metalness: 0.4 });
    for (const x of [-6, 0, 6]) add(box(0.3, 7, 0.3, steel, x, 3.5, -9.8));             // columns

    // pallet racks: blue uprights, orange beams, boxes on pallets
    const upMat = new THREE.MeshStandardMaterial({ color: 0x2f5fa8, roughness: 0.5, metalness: 0.3 });
    const beamMat = new THREE.MeshStandardMaterial({ color: 0xe07b24, roughness: 0.5, metalness: 0.2 });
    const palletMat = new THREE.MeshStandardMaterial({ color: 0xa47b52, roughness: 0.9 });
    const boxMats = [0xb48a5a, 0xc29a68, 0xa67c4f, 0xd0b089, 0x9a7650].map((c) => new THREE.MeshStandardMaterial({ color: c, roughness: 0.95 }));
    const wrapMat = new THREE.MeshStandardMaterial({ color: 0xdfe6ee, roughness: 0.35, transparent: true, opacity: 0.85 });
    let seed = 7;
    const rnd = () => ((seed = (seed * 16807) % 2147483647) / 2147483647);
    const levels = [0.12, 1.55, 2.98];
    function load(cx, cy, cz, alongX) {           // a pallet with a stack of boxes on it
        const pw = 1.1, pd = 0.85;
        add(box(alongX ? pw : pd, 0.14, alongX ? pd : pw, palletMat, cx, cy + 0.07, cz));
        if (rnd() < 0.12) return;
        const h = 0.4 + rnd() * 0.75;
        if (rnd() < 0.3) { add(box((alongX ? pw : pd) - 0.06, h, (alongX ? pd : pw) - 0.06, wrapMat, cx, cy + 0.14 + h / 2, cz)); return; }
        const nb = 1 + (rnd() * 3 | 0);
        for (let i = 0; i < nb; i++) {
            const w = 0.45 + rnd() * 0.4, d = 0.45 + rnd() * 0.35, bh = Math.min(h, 0.3 + rnd() * 0.5);
            const ox = (rnd() - 0.5) * 0.4, oz = (rnd() - 0.5) * 0.3;
            add(box(alongX ? w : d, bh, alongX ? d : w, boxMats[rnd() * boxMats.length | 0],
                cx + (alongX ? ox : oz), cy + 0.14 + bh / 2, cz + (alongX ? oz : ox)));
        }
    }
    function rack(x0, z0, bays, alongX) {           // a row of bays, 2.7 m wide, 1.0 m deep, 4.4 m tall
        const BAY = 2.7, DEPTH = 1.0, H = 4.4;
        for (let b = 0; b <= bays; b++) {
            const a = b * BAY;
            for (const s of [-DEPTH / 2, DEPTH / 2]) {
                const x = alongX ? x0 + a : x0 + s, z = alongX ? z0 + s : z0 + a;
                add(box(0.09, H, 0.09, upMat, x, H / 2, z));
            }
            for (let y = 0.6; y < H; y += 1.1) {      // frame bracing
                const x = alongX ? x0 + a : x0, z = alongX ? z0 : z0 + a;
                add(box(alongX ? 0.04 : DEPTH, 0.04, alongX ? DEPTH : 0.04, upMat, x, y, z), false);
            }
        }
        for (let b = 0; b < bays; b++) {
            const a = b * BAY + BAY / 2;
            for (const y of levels.slice(1).concat([4.35])) {
                for (const s of [-DEPTH / 2, DEPTH / 2]) {
                    const x = alongX ? x0 + a : x0 + s, z = alongX ? z0 + s : z0 + a;
                    add(box(alongX ? BAY : 0.07, 0.11, alongX ? 0.07 : BAY, beamMat, x, y, z));
                }
            }
            for (const y of levels) {
                for (const o of [-0.62, 0.62]) {
                    const x = alongX ? x0 + a + o : x0, z = alongX ? z0 : z0 + a + o;
                    load(x, y + (y > 0.2 ? 0.06 : -0.12), z, alongX);
                }
            }
        }
    }
    rack(-11.2, -8.6, 8, true);                    // back row, face at z = -8.1
    rack(4.0, -6.4, 4, false);                     // the aisle: x 4.5 .. 9.1
    rack(9.6, -6.4, 4, false);
    for (const [x, z] of [[-11.4, -3], [-11.4, -1.6], [-11.4, 1.5], [-11.4, 2.9], [-1.5, 7.9], [0, 7.9], [1.6, 8.2]]) load(x, 0, z, false);
    // a few things along the left wall: a work bench and a charging station
    add(box(2.2, 0.9, 0.8, new THREE.MeshStandardMaterial({ color: 0x5d646d, roughness: 0.6 }), -12.4, 0.45, 6.2));
    add(box(0.6, 1.6, 0.6, new THREE.MeshStandardMaterial({ color: 0xd9dde2, roughness: 0.5 }), -12.5, 0.8, -6.5));
    for (const [mat, geos] of buckets) {
        const m = new THREE.Mesh(mergeGeometries(geos), mat);
        m.castShadow = m.receiveShadow = true; scene.add(m);
        geos.forEach((g) => g.dispose());
    }
    return colliders;
}

/* An M400-like aircraft, built facing -Z: dark body, four folding arms, big two-blade props,
 * two landing legs, a top battery, a front sensor nose and the L3 gimbal under the front. */
function buildDrone() {
    const g = new THREE.Group();
    const dark = new THREE.MeshStandardMaterial({ color: 0x2c2f34, roughness: 0.55, metalness: 0.2 });
    const shell = new THREE.MeshStandardMaterial({ color: 0x4a4f57, roughness: 0.45, metalness: 0.15 });
    const light = new THREE.MeshStandardMaterial({ color: 0xbfc4ca, roughness: 0.4, metalness: 0.3 });
    const glass = new THREE.MeshStandardMaterial({ color: 0x0b0d10, roughness: 0.1, metalness: 0.6 });
    const mesh = (geo, mat, x = 0, y = 0, z = 0) => { const m = new THREE.Mesh(geo, mat); m.position.set(x, y, z); m.castShadow = true; g.add(m); return m; };

    mesh(new RoundedBoxGeometry(0.36, 0.14, 0.56, 3, 0.05), dark, 0, 0, 0);               // body
    mesh(new RoundedBoxGeometry(0.30, 0.06, 0.44, 3, 0.03), shell, 0, 0.09, 0.02);         // top shell
    mesh(new RoundedBoxGeometry(0.2, 0.11, 0.26, 3, 0.03), light, 0, 0.16, 0.1);           // battery
    mesh(new THREE.BoxGeometry(0.12, 0.02, 0.04), dark, 0, 0.225, 0.1);                    // battery handle
    mesh(new THREE.CylinderGeometry(0.045, 0.05, 0.03, 20), light, 0, 0.14, -0.16);        // RTK puck
    mesh(new RoundedBoxGeometry(0.3, 0.1, 0.08, 3, 0.03), glass, 0, 0.0, -0.29);           // sensor nose
    for (const x of [-0.08, 0.08]) {                                                         // front vision pair
        const c = mesh(new THREE.CylinderGeometry(0.018, 0.018, 0.01, 16), light, x, 0.01, -0.335);
        c.rotation.x = Math.PI / 2;
    }
    const ledFront = new THREE.MeshBasicMaterial({ color: 0xff3b30 }), ledRear = new THREE.MeshBasicMaterial({ color: 0x34c759 });
    const props = [];
    for (const [sx, sz] of [[1, -1], [-1, -1], [1, 1], [-1, 1]]) {
        const ang = Math.atan2(sz, sx), L = 0.62;
        const arm = mesh(new THREE.CylinderGeometry(0.026, 0.03, L, 12), dark, 0, 0, 0);
        arm.rotation.z = Math.PI / 2;                                                          // along X...
        const holder = new THREE.Group(); holder.rotation.y = -ang; holder.add(arm); g.add(holder);
        arm.position.set(0.16 + L / 2, 0.02, 0);
        arm.rotation.y = 0; arm.rotation.z = Math.PI / 2 + 4 * DEG;                            // slight upward rake
        const fold = new THREE.Mesh(new THREE.CylinderGeometry(0.04, 0.04, 0.07, 16), shell); fold.position.set(0.2, 0.02, 0); holder.add(fold);
        const mx = 0.16 + L + 0.01;
        const motor = new THREE.Mesh(new THREE.CylinderGeometry(0.055, 0.06, 0.08, 20), shell); motor.position.set(mx, 0.07, 0); holder.add(motor);
        const cap = new THREE.Mesh(new THREE.CylinderGeometry(0.03, 0.04, 0.03, 16), light); cap.position.set(mx, 0.125, 0); holder.add(cap);
        const led = new THREE.Mesh(new THREE.SphereGeometry(0.018, 10, 8), sz < 0 ? ledFront : ledRear); led.position.set(mx, 0.02, 0); holder.add(led);
        const prop = new THREE.Group(); prop.position.set(mx, 0.14, 0); holder.add(prop);
        for (const s of [0, Math.PI]) {
            const blade = new THREE.Mesh(new THREE.BoxGeometry(0.34, 0.008, 0.055), dark);
            blade.position.x = 0.17; blade.rotation.x = 6 * DEG;
            const b = new THREE.Group(); b.rotation.y = s; b.add(blade); prop.add(b);
        }
        const disc = new THREE.Mesh(new THREE.CircleGeometry(0.36, 32), new THREE.MeshBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0.07, depthWrite: false, side: THREE.DoubleSide }));
        disc.rotation.x = -Math.PI / 2; disc.position.set(mx, 0.14, 0); holder.add(disc);
        prop.userData.dir = (sx * sz > 0) ? 1 : -1;
        props.push(prop);
        arm.castShadow = motor.castShadow = true;
    }
    for (const sx of [-1, 1]) {                                                                // landing legs + skids
        for (const sz of [-1, 1]) {
            const leg = mesh(new THREE.CylinderGeometry(0.014, 0.014, 0.42, 8), dark, sx * 0.2, -0.22, sz * 0.13);
            leg.rotation.z = sx * 18 * DEG;
        }
        const skid = mesh(new THREE.CylinderGeometry(0.016, 0.016, 0.62, 10), dark, sx * 0.265, -0.42, 0);
        skid.rotation.x = Math.PI / 2;
    }
    // L3 gimbal under the front: mount -> yaw -> pitch -> payload
    mesh(new THREE.CylinderGeometry(0.05, 0.05, 0.05, 16), shell, 0, -0.095, -0.17);
    const yaw = new THREE.Group(); yaw.position.set(0, -0.13, -0.17); g.add(yaw);
    const yoke = new THREE.Mesh(new THREE.BoxGeometry(0.2, 0.025, 0.05), shell); yoke.position.y = -0.01; yaw.add(yoke);
    for (const x of [-0.095, 0.095]) { const s = new THREE.Mesh(new THREE.BoxGeometry(0.02, 0.12, 0.05), shell); s.position.set(x, -0.07, 0); yaw.add(s); }
    const pitch = new THREE.Group(); pitch.position.y = -0.11; yaw.add(pitch);
    const pay = new THREE.Mesh(new RoundedBoxGeometry(0.16, 0.13, 0.14, 3, 0.025), dark); pay.castShadow = true; pitch.add(pay);
    const lens = new THREE.Mesh(new THREE.CylinderGeometry(0.04, 0.045, 0.03, 24), glass); lens.rotation.x = Math.PI / 2; lens.position.set(-0.02, 0, -0.075); pitch.add(lens);
    const lens2 = new THREE.Mesh(new THREE.CylinderGeometry(0.018, 0.018, 0.02, 16), glass); lens2.rotation.x = Math.PI / 2; lens2.position.set(0.05, 0.03, -0.075); pitch.add(lens2);
    const aim = new THREE.Object3D(); aim.position.set(-0.02, 0, -0.1); pitch.add(aim);

    // the six stereo pairs (12 cameras): flash cones for a picture
    const flashMat = new THREE.MeshBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0, depthWrite: false, blending: THREE.AdditiveBlending });
    const cone = new THREE.ConeGeometry(0.55, 1.1, 4, 1, true); cone.translate(0, -0.55, 0); cone.rotateY(Math.PI / 4);
    const flashes = new THREE.Group(); g.add(flashes);
    for (const [dir, pos] of [[[0, 0, -1], [0, 0, -0.33]], [[0, 0, 1], [0, 0, 0.3]], [[-1, 0, 0], [-0.19, 0, 0]], [[1, 0, 0], [0.19, 0, 0]], [[0, 1, 0], [0, 0.2, -0.1]], [[0, -1, 0], [0, -0.08, 0.12]]]) {
        const m = new THREE.Mesh(cone, flashMat);
        m.position.set(...pos);
        m.quaternion.setFromUnitVectors(new THREE.Vector3(0, -1, 0), new THREE.Vector3(...dir));
        flashes.add(m);
    }
    g.scale.setScalar(DRONE_SCALE);
    return { group: g, props, yaw, pitch, aim, flashMat };
}

/* ---------------------------------------------------------------------------------------------------------
 * The demo
 * ------------------------------------------------------------------------------------------------------- */
function init(root) {
    const stage = root.querySelector('.model-stage');
    const reduceMotion = window.matchMedia('(prefers-reduced-motion: reduce)').matches;

    const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    stage.prepend(renderer.domElement);

    const scene = new THREE.Scene();
    scene.add(new THREE.HemisphereLight(0xe6edf7, 0x4d463f, 1.6));
    const sun = new THREE.DirectionalLight(0xffffff, 1.8);
    sun.position.set(7, 16, 9); sun.castShadow = true;
    sun.shadow.mapSize.set(2048, 2048);
    Object.assign(sun.shadow.camera, { left: -15, right: 15, top: 13, bottom: -13, near: 1, far: 45 });
    sun.shadow.bias = -0.0005;
    scene.add(sun);
    const colliders = buildWarehouse(scene);

    const drone = buildDrone();
    scene.add(drone.group);
    const state = { pos: HOME.clone(), yaw: 0, tiltF: 0, tiltR: 0, gYaw: 0, gPitch: 0 };
    const lastPos = state.pos.clone();

    // planned path on the floor and the flown trail
    const pathMat = new THREE.LineDashedMaterial({ color: 0x3aa0ff, dashSize: 0.35, gapSize: 0.2, transparent: true, opacity: 0.9 });
    let pathLine = null;
    const TRAIL = 1500;
    const trailPos = new Float32Array(TRAIL * 3);
    const trailGeo = new THREE.BufferGeometry(); trailGeo.setAttribute('position', new THREE.BufferAttribute(trailPos, 3));
    const trail = new THREE.Line(trailGeo, new THREE.LineBasicMaterial({ color: 0xffd27f, transparent: true, opacity: 0.85 }));
    trail.frustumCulled = false; scene.add(trail);
    let trailN = 0, trailOn = false;

    // lidar returns
    const MAXP = 40000;
    const pPos = new Float32Array(MAXP * 3), pCol = new Float32Array(MAXP * 3);
    const pGeo = new THREE.BufferGeometry();
    pGeo.setAttribute('position', new THREE.BufferAttribute(pPos, 3));
    pGeo.setAttribute('color', new THREE.BufferAttribute(pCol, 3));
    const pMat = new THREE.PointsMaterial({ size: 0.07, vertexColors: true, transparent: true, opacity: 1, depthWrite: false });
    const points = new THREE.Points(pGeo, pMat); points.frustumCulled = false; scene.add(points);
    let pN = 0, pHead = 0;
    const hsl = new THREE.Color();
    function addHit(p) {
        const i = pHead; pHead = (pHead + 1) % MAXP; pN = Math.min(pN + 1, MAXP);
        pPos[i * 3] = p.x; pPos[i * 3 + 1] = p.y; pPos[i * 3 + 2] = p.z;
        const t = THREE.MathUtils.clamp(p.y / 4.5, 0, 1);
        hsl.setHSL(0.62 * (1 - t), 0.85, 0.55);
        pCol[i * 3] = hsl.r; pCol[i * 3 + 1] = hsl.g; pCol[i * 3 + 2] = hsl.b;
    }
    function clearHits() { pN = 0; pHead = 0; pGeo.setDrawRange(0, 0); }

    // L3 beam: a translucent pyramid from the lens; built-in lidar: a fan from the nose
    const beamGeo = new THREE.ConeGeometry(Math.tan(35 * DEG) * 6, 6, 4, 1, true);
    beamGeo.translate(0, -3, 0); beamGeo.rotateX(Math.PI / 2); beamGeo.rotateZ(Math.PI / 4); beamGeo.scale(1, 0.85, 1);
    const beam = new THREE.Mesh(beamGeo, new THREE.MeshBasicMaterial({ color: 0x7fd4ff, transparent: true, opacity: 0.13, depthWrite: false, side: THREE.DoubleSide }));
    beam.visible = false; scene.add(beam);
    const fanGeo = new THREE.CircleGeometry(5, 24, (90 - 40) * DEG, 80 * DEG); fanGeo.rotateX(-Math.PI / 2);
    const fanMat = new THREE.MeshBasicMaterial({ color: 0x7fd4ff, transparent: true, opacity: 0.12, depthWrite: false, side: THREE.DoubleSide });
    const fan = new THREE.Mesh(fanGeo, fanMat); fan.visible = false; scene.add(fan);

    const ray = new THREE.Raycaster(); ray.far = 25;
    const v1 = new THREE.Vector3(), v2 = new THREE.Vector3(), q = new THREE.Quaternion(), e = new THREE.Euler();
    function castFrom(origin, dir) {
        ray.set(origin, dir);
        const h = ray.intersectObjects(colliders, false)[0];
        return h || null;
    }
    const fwdOf = (yaw, out = new THREE.Vector3()) => out.set(Math.sin(yaw), 0, -Math.cos(yaw));
    const rightOf = (yaw, out = new THREE.Vector3()) => out.set(Math.cos(yaw), 0, Math.sin(yaw));
    function frontDistance() {
        const o = v1.copy(state.pos), d = fwdOf(state.yaw, v2);
        const h = castFrom(o, d); return h ? h.distance : Infinity;
    }

    // camera
    const camera = new THREE.PerspectiveCamera(38, 4 / 3, 0.1, 200);
    const OFFSET = new THREE.Vector3(10.5, 9.5, 12.5);
    const CENTER = new THREE.Vector3(-1.5, 1, -1);
    const look = new THREE.Vector3().lerpVectors(CENTER, state.pos, 0.55);
    camera.position.copy(look).add(OFFSET);
    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true; controls.enablePan = false; controls.minDistance = 6; controls.maxDistance = 40;
    controls.maxPolarAngle = 85 * DEG;
    controls.target.copy(look);
    let interacting = false, lastInteract = -Infinity;
    controls.addEventListener('start', () => { interacting = true; });
    controls.addEventListener('end', () => { interacting = false; lastInteract = performance.now(); });

    function resize() {
        const w = stage.clientWidth, h = stage.clientHeight;
        if (!w || !h) return;
        renderer.setSize(w, h, false); camera.aspect = w / h; camera.updateProjectionMatrix();
    }
    new ResizeObserver(resize).observe(stage); resize();

    /* ------------------------------------------------- overlay: Pilot 2 panel, floating window, caption */
    const ui = document.createElement('div'); ui.className = 'fd-ui'; stage.append(ui);
    const panel = document.createElement('div'); panel.className = 'fd-panel'; ui.append(panel);
    const pop = document.createElement('div'); pop.className = 'fd-pop'; ui.append(pop);
    const float = document.createElement('div'); float.className = 'fd-float'; ui.append(float);
    const settings = document.createElement('div'); settings.className = 'fd-settings'; ui.append(settings);
    const badge = document.createElement('div'); badge.className = 'fd-badge'; ui.append(badge);
    const caption = root.querySelector('.fd-caption');

    const W = {};
    const val = { record: false, rate: 10, l3: false, gimbal: 0, flight: 0, fly: false, assist: 0 };
    for (const w of WIDGETS) {
        const el = document.createElement('div'); el.className = 'fd-w'; el.title = w.name;
        const img = document.createElement('img'); img.alt = w.name; img.draggable = false; el.append(img);
        if (w.type === 'scale') { const s = document.createElement('span'); s.className = 'fd-val'; el.append(s); }
        panel.append(el); W[w.key] = { ...w, el, img };
    }
    function iconFor(key) {
        switch (key) {
            case 'capture': return 'button1';
            case 'record': return val.record ? 'record_select' : 'record_unselect';
            case 'rate': return 'scale';
            case 'l3': return val.l3 ? 'lidar_select' : 'lidar_unselect';
            case 'gimbal': return GIMBAL[val.gimbal].icon + (val.l3 ? '_select' : '_unselect');
            case 'flight': return FLIGHT[val.flight].icon + (val.fly ? '_select' : '_unselect');
            case 'fly': return val.fly ? 'switch_select' : 'switch_unselect';
            case 'assist': return ASSIST[val.assist].icon + (val.assist ? '_select' : '_unselect');
        }
        return 'scale';
    }
    function refresh() {
        for (const k in W) {
            const src = ICON + iconFor(k) + '.png';
            if (!W[k].img.src.endsWith(src)) W[k].img.src = src;
        }
        W.rate.el.querySelector('.fd-val').textContent = val.rate;
    }
    // preload every icon so swaps don't flicker
    for (const n of ['button1', 'record_select', 'record_unselect', 'scale', 'lidar_select', 'lidar_unselect', 'switch_select', 'switch_unselect',
        ...GIMBAL.flatMap((p) => [p.icon + '_select', p.icon + '_unselect']), ...FLIGHT.flatMap((p) => [p.icon + '_select', p.icon + '_unselect']),
        ...ASSIST.flatMap((p) => [p.icon + '_select', p.icon + '_unselect'])]) new Image().src = ICON + n + '.png';
    refresh();

    const msgs = [];
    function show(text) {                                       // DjiWidgetFloatingWindow_ShowMessage
        msgs.push(text); if (msgs.length > 3) msgs.shift();
        float.replaceChildren(...msgs.map((m, i) => { const p = document.createElement('p'); p.textContent = m; if (i < msgs.length - 1) p.className = 'old'; return p; }));
        float.classList.add('on');
    }
    function chapter(i, user = false) {
        const [title, text] = CHAPTERS[i];
        caption.replaceChildren();
        const dots = document.createElement('div'); dots.className = 'fd-dots';
        CHAPTERS.forEach((_, k) => { const d = document.createElement('span'); if (k === i) d.className = 'on'; else if (k < i && !user) d.className = 'done'; dots.append(d); });
        const t = document.createElement('p'); t.className = 'fd-title'; t.textContent = title;
        const p = document.createElement('p'); p.className = 'fd-text'; p.textContent = text;
        const h = document.createElement('p'); h.className = 'fd-hint';
        h.textContent = user ? `Your turn · the tour carries on after ${RESUME_S} s without a click` : 'Click any control on the panel to try it yourself';
        caption.append(dots, t, p, h);
    }
    function speedBadge(x) { badge.textContent = x > 1 ? `${x}× speed` : ''; badge.classList.toggle('on', x > 1); }
    function showSettings(on, length = AREA.length) {
        settings.classList.toggle('on', on);
        if (!on) return;
        settings.replaceChildren();
        const h = document.createElement('p'); h.className = 'fd-set-h'; h.textContent = 'Settings › PSDK'; settings.append(h);
        for (const [k, v] of [['Area Length', `${length} m`], ['Area Width', `${AREA.width} m`], ['Lane Spacing', `${AREA.spacing} m`], ['Area Side', AREA.left ? 'Left' : 'Right']]) {
            const r = document.createElement('p'); const a = document.createElement('span'); a.textContent = k; const b = document.createElement('b'); b.textContent = v;
            r.append(a, b); settings.append(r);
        }
    }
    function popAt(key) {                                        // pop-out next to a widget, like Pilot 2's, kept inside the view
        const u = ui.getBoundingClientRect(), r = W[key].el.getBoundingClientRect(), p = panel.getBoundingClientRect();
        const h = pop.offsetHeight, y = r.top + r.height / 2 - u.top;
        pop.style.top = `${Math.min(Math.max(y, h / 2 + 4), u.height - h / 2 - 4)}px`;
        pop.style.right = `${u.right - p.left + 8}px`;
    }
    function hidePop() { pop.classList.remove('on'); }

    /* ------------------------------------------------- time, so the tour pauses when off screen */
    let simT = 0;
    const waiters = [], tasks = [];
    const wait = (s) => new Promise((res) => waiters.push({ t: simT + s, res }));
    const run = (update) => new Promise((res) => tasks.push({ update, res }));   // update(dt) -> true when done

    async function tap(key) {
        const el = W[key].el;
        el.classList.add('active', 'tap');
        await wait(0.35); el.classList.remove('tap');
    }
    async function release(key, after = 0.6) { await wait(after); W[key].el.classList.remove('active'); }
    async function setSwitch(key, on) { await tap(key); val[key] = on; refresh(); await release(key); }
    async function pickList(key, index) {                       // open the list, move to the item, close
        await tap(key);
        const items = W[key].items;
        pop.className = 'fd-pop on list';
        pop.replaceChildren(...items.map((it, i) => {
            const row = document.createElement('div'); row.className = 'fd-item' + (i === val[key] ? ' sel' : '');
            const im = document.createElement('img'); im.src = ICON + it.icon + (i === val[key] ? '_select' : '_unselect') + '.png'; im.alt = '';
            const s = document.createElement('span'); s.textContent = it.name; row.append(im, s); return row;
        }));
        popAt(key);
        await wait(0.8);
        [...pop.children].forEach((row, i) => {
            row.classList.toggle('sel', i === index);
            row.querySelector('img').src = ICON + items[i].icon + (i === index ? '_select' : '_unselect') + '.png';
        });
        val[key] = index; refresh();
        await wait(0.9); hidePop(); await release(key, 0.2);
    }
    async function slide(key, to) {
        await tap(key);
        pop.className = 'fd-pop on scale';
        pop.innerHTML = '<div class="fd-track"><div class="fd-fill"></div><div class="fd-knob"></div></div><span class="fd-num"></span>';
        const fill = pop.querySelector('.fd-fill'), knob = pop.querySelector('.fd-knob'), num = pop.querySelector('.fd-num');
        popAt(key);
        const from = val[key];
        const paint = (v) => { fill.style.width = `${v}%`; knob.style.left = `${v}%`; num.textContent = `${Math.round(v)} · ${v ? (Math.round(v) * 0.1).toFixed(1) + ' s' : 'off'}`; };
        paint(from);
        await wait(0.4);
        let t = 0;
        await run((dt) => { t = Math.min(1, t + dt / 1.0); const v = from + (to - from) * (t * t * (3 - 2 * t)); paint(v); val[key] = Math.round(v); refresh(); return t >= 1; });
        await wait(0.8); hidePop(); await release(key, 0.2);
    }

    /* ------------------------------------------------- what the aircraft and sensors do */
    const fx = { flash: 0, pictureEvery: 0, pictureNext: 0, frontLidar: 0, frontRays: 0, l3: false, gimbalSteps: null, gimbalSpeed: 0, gimbalIdx: 0, gimbalHold: 0, gimbalScale: 1, sense: 0 };
    function picture() { fx.flash = 1; }
    const wrapYaw = () => { state.yaw = Math.atan2(Math.sin(state.yaw), Math.cos(state.yaw)); };
    function moveTo(target, speed, yawTo = state.yaw, m = null) {  // pilot flying: smooth start and stop
        wrapYaw();
        const p0 = state.pos.clone(), y0 = state.yaw, d = p0.distanceTo(target);
        const T = Math.max(d / speed, Math.abs(yawTo - y0) / (60 * DEG), 0.6);
        let t = 0;
        return run((dt) => {
            if (m && m.cancelled) return true;
            t = Math.min(1, t + dt / T); const s = t * t * (3 - 2 * t);
            state.pos.lerpVectors(p0, target, s); state.yaw = y0 + (yawTo - y0) * s;
            return t >= 1;
        });
    }
    function flySteps(pattern, steps, timeScale, m = null) {     // the pattern, step by step, at its speed
        return new Promise(async (resolve) => {
            for (const st of steps) {
                if (m && m.cancelled) break;
                const T = moveSeconds(pattern.speed, st);
                const p0 = state.pos.clone(), y0 = state.yaw;
                const d = fwdOf(y0).multiplyScalar(st.f).add(rightOf(y0).multiplyScalar(st.r)).add(new THREE.Vector3(0, st.u, 0));
                let frac = 1;
                if (st.untilFrontM > 0) {                            // Corridor: end the move this far from what is ahead
                    const ahead = frontDistance();
                    if (ahead - st.untilFrontM < st.f) frac = Math.max(0, (ahead - st.untilFrontM) / st.f);
                }
                let t = 0;
                await run((dt) => {
                    if (m && m.cancelled) return true;                // switch off: stop at once, hover
                    t = Math.min(frac, t + dt * timeScale / T);
                    state.pos.copy(p0).addScaledVector(d, t); state.yaw = y0 + st.yaw * DEG * t;
                    return t >= frac;
                });
                if (m && m.cancelled) break;
                if (frac < 1) show(`Obstacle ahead ${frontDistance().toFixed(1)} m - end of the move`);
                if (st.holdMs) await wait(st.holdMs / 1000 / timeScale);
            }
            wrapYaw();
            resolve();
        });
    }
    function drawPath(steps) {                                   // the planned route, dashed on the floor
        if (pathLine) { scene.remove(pathLine); pathLine.geometry.dispose(); pathLine = null; }
        if (!steps) return;
        const pts = [state.pos.clone()]; let p = state.pos.clone(), y = state.yaw;
        for (const st of steps) {
            p = p.clone().add(fwdOf(y).multiplyScalar(st.f)).add(rightOf(y).multiplyScalar(st.r)).add(new THREE.Vector3(0, st.u, 0));
            y += st.yaw * DEG; pts.push(p);
        }
        if (steps.every((s) => !s.f && !s.r)) return;     // spin or climb on the spot: nothing to draw on the floor
        const geo = new THREE.BufferGeometry().setFromPoints(pts.map((v) => new THREE.Vector3(v.x, 0.03, v.z)));
        pathLine = new THREE.Line(geo, pathMat); pathLine.computeLineDistances(); scene.add(pathLine);
    }
    function startTrail() { trailN = 0; trailOn = true; }
    function stopTrail() { trailOn = false; }
    function clearTrail() { trailN = 0; trailOn = false; trailGeo.setDrawRange(0, 0); }

    const CORRIDOR_START = new THREE.Vector3(6.8, HOVER, 6.5), ASSIST_START = new THREE.Vector3(-2.5, HOVER, 2);
    const AREA_PATTERN = (pt) => pt.build && !pt.corridor;
    function plan(pt) {                                           // the steps and the "Flying ..." line, as acis_flight.c makes them
        let steps = pt.steps, info = '';
        if (pt.build) {
            const rt = { steps: [], f: 0, s: 0, side: AREA.left ? -1 : 1, full: false, info: `: ${AREA.length} x ${AREA.width} m on the ${AREA.left ? 'left' : 'right'}` };
            pt.build(rt, pt.corridor ? { ...AREA, length: 20 } : AREA);
            steps = rt.steps; info = rt.info;
        }
        const total = steps.reduce((s, st) => s + moveSeconds(pt.speed, st) + st.holdMs / 1000, 0);
        const sec = Math.round(total);
        const msg = `Flying ${pt.name}${info}, about ${sec / 60 | 0}:${String(sec % 60).padStart(2, '0')} min${AREA_PATTERN(pt) ? ' (area: Settings > PSDK)' : ''}`;
        return { steps, msg, ts: Math.max(1, Math.round(total / 11)) };
    }
    function settingsFor(pt) {
        if (pt.corridor) showSettings(true, 20); else showSettings(AREA_PATTERN(pt));
    }
    function approachWatch(m = null) {                            // the pilot flies at the rack; the assist only says what it would do
        let warned = false;
        return run((dt) => {
            if (m && m.cancelled) return true;
            const d = frontDistance();
            if (!warned && d < 4.2) { warned = true; fx.sense = 2; show('Watch only - would act: take control'); }
            const v = d > 3 ? 1.4 : Math.max(0, (d - 1.6) / 1.4) * 1.4;     // the pilot brakes late
            state.pos.addScaledVector(fwdOf(state.yaw, v1), v * dt);
            return d < 1.65;
        });
    }
    function approachOn(m = null) {                               // the same approach; the assist takes control and brakes
        let braking = false, v = 1.4;
        return run((dt) => {
            if (m && m.cancelled) return true;
            const d = frontDistance();
            if (!braking && d < 4.2) { braking = true; fx.sense = 2; W.assist.el.classList.add('active'); }
            if (braking) v = Math.max(0, v - 2.2 * dt);
            state.pos.addScaledVector(fwdOf(state.yaw, v1), v * dt);
            return braking && v === 0;
        });
    }

    /* ------------------------------------------------- the tour */
    function reset() {
        state.gYaw = state.gPitch = 0;
        Object.assign(val, { record: false, rate: 10, l3: false, gimbal: 0, flight: 0, fly: false, assist: 0 });
        Object.assign(fx, { pictureEvery: 0, frontLidar: 0, l3: false, gimbalSteps: null, sense: 0 });
        msgs.length = 0; float.replaceChildren(); float.classList.remove('on');
        clearHits(); clearTrail(); drawPath(null); showSettings(false); speedBadge(1); hidePop(); refresh();
        for (const k in W) W[k].el.classList.remove('active', 'tap');
    }

    async function tour() {
        for (;;) {
            reset();
            chapter(0);
            if (state.pos.distanceTo(HOME) > 0.05 || Math.abs(state.yaw) > 0.01) await moveTo(HOME, 2, 0);
            // 1 Capture All
            await wait(1.2);
            await tap('capture');
            show('capture requested');
            picture(); fx.frontLidar = 3.8;
            await release('capture');
            await wait(4.5);

            // 2 Start/Stop Recording, 3 Picture Rate
            chapter(1);
            await setSwitch('record', true);
            fx.pictureEvery = val.rate * 0.1; fx.pictureNext = 0; fx.frontLidar = Infinity;
            await moveTo(new THREE.Vector3(-6.5, HOVER, 1.5), 0.8);
            await wait(1);
            chapter(2);
            await slide('rate', 4); fx.pictureEvery = val.rate * 0.1;
            await moveTo(new THREE.Vector3(-4, HOVER, 1.5), 0.8, 70 * DEG);
            await slide('rate', 25); fx.pictureEvery = val.rate * 0.1;
            await moveTo(new THREE.Vector3(-4, HOVER, 3.5), 0.8, 0);
            await wait(1);
            await setSwitch('record', false);
            fx.pictureEvery = 0; fx.frontLidar = 0;
            await moveTo(HOME, 1.2);
            clearHits();

            // 4 Payload Lidar Record, 5 Gimbal Pattern
            chapter(3);
            await setSwitch('l3', true);
            show('L3 recording + sweep');
            fx.l3 = true; startGimbal(0, 1);
            await moveTo(new THREE.Vector3(-4.5, HOVER + 0.6, 0), 0.6, -30 * DEG);
            await wait(5);
            chapter(4);
            for (const [i, ts, secs] of [[1, 2, 9], [2, 2.5, 10], [3, 1.5, 8]]) {
                await pickList('gimbal', i);
                show(`Gimbal pattern: ${GIMBAL[i].name}`);
                startGimbal(i, ts); speedBadge(ts);
                await wait(secs);
            }
            speedBadge(1);
            await setSwitch('l3', false);
            fx.l3 = false; fx.gimbalSteps = null;
            await moveTo(HOME, 1.2, 0);
            await wait(1.5);
            clearHits();

            // 6 Flight Pattern + Fly Pattern
            chapter(5);
            for (let i = 0; i < FLIGHT.length; i++) {
                const pt = FLIGHT[i];
                settingsFor(pt);
                if (pt.corridor) await moveTo(CORRIDOR_START, 2.5, 0);   // the pilot puts it at the end of the aisle
                await pickList('flight', i);
                const { steps, msg, ts } = plan(pt);
                await setSwitch('fly', true);
                show(msg);
                drawPath(pt.corridor ? null : steps); startTrail(); speedBadge(ts);
                await flySteps(pt, steps, ts);
                speedBadge(1); stopTrail();
                show(`Pattern ${pt.name}: done, hovering`);
                val.fly = false; refresh();                           // the switch flips back off
                await wait(1.6);
                drawPath(null); clearTrail();
                if (pt.corridor) await moveTo(HOME, 2.5, 0);
            }
            showSettings(false);

            // 7 Obstacle Assist
            chapter(6);
            await moveTo(ASSIST_START, 2, 0);
            await pickList('assist', 1);
            show('Obstacle assist: Watch only');
            fx.sense = 1;
            await approachWatch();
            await wait(1.2); fx.sense = 1;
            await moveTo(ASSIST_START, 1.5, 0);
            await pickList('assist', 2);
            show('Obstacle assist: On');
            await approachOn();
            await wait(1.8);
            show('You took control - the assist waits until the obstacle is 2 m further away');
            W.assist.el.classList.remove('active'); fx.sense = 1;
            await moveTo(state.pos.clone().add(new THREE.Vector3(0, 0, 2.5)), 0.8);
            await wait(2);
            fx.sense = 0;
            await moveTo(HOME, 2, 0);
            await wait(2.5);
        }
    }

    /* ------------------------------------------------- the visitor's turn: every widget works when clicked */
    const CH = { capture: 0, record: 1, rate: 2, l3: 3, gimbal: 4, flight: 5, fly: 5, assist: 6 };
    const RESUME_S = 30;
    let tourOn = false, simOn = !reduceMotion, lastUser = -Infinity, motion = null, popKey = null;
    function newMotion() {                                       // a new flight cancels the one before
        if (motion) motion.cancelled = true;
        motion = { cancelled: false };
        drawPath(null); clearTrail(); speedBadge(1);
        return motion;
    }
    function takeOver() {
        lastUser = simT; simOn = true;                          // with reduced motion, clicks still work
        if (!tourOn) return;
        tourOn = false;
        waiters.length = 0; tasks.length = 0;                    // the tour stops where it is
        reset();
        clearHits();
    }
    function userCaption(key) {
        chapter(CH[key], true);
    }
    function applyRecording() {
        fx.pictureEvery = val.record ? val.rate * 0.1 : 0; fx.pictureNext = 0;
        fx.frontLidar = val.record ? Infinity : 0;
    }
    function closePop() { hidePop(); if (popKey) W[popKey].el.classList.remove('active'); popKey = null; }
    function press(key) {
        takeOver();
        userCaption(key);
        const el = W[key].el;
        el.classList.add('tap'); setTimeout(() => el.classList.remove('tap'), 150);
        if (popKey && popKey !== key) closePop();
        switch (key) {
            case 'capture':
                show('capture requested'); picture(); fx.frontLidar = Math.max(fx.frontLidar, 3.8);
                el.classList.add('active'); setTimeout(() => el.classList.remove('active'), 600);
                break;
            case 'record': val.record = !val.record; applyRecording(); break;
            case 'l3':
                val.l3 = !val.l3; fx.l3 = val.l3;
                if (val.l3) { show('L3 recording + sweep'); startGimbal(val.gimbal, 1); } else fx.gimbalSteps = null;
                break;
            case 'fly': val.fly ? stopPattern() : flyPattern(); break;
            case 'rate': popKey === key ? closePop() : openSlider(); break;
            default: popKey === key ? closePop() : openList(key);
        }
        refresh();
    }
    function openList(key) {
        const items = W[key].items;
        popKey = key; W[key].el.classList.add('active');
        pop.className = 'fd-pop on list';
        pop.replaceChildren(...items.map((it, i) => {
            const row = document.createElement('button'); row.type = 'button'; row.className = 'fd-item' + (i === val[key] ? ' sel' : '');
            const im = document.createElement('img'); im.src = ICON + it.icon + (i === val[key] ? '_select' : '_unselect') + '.png'; im.alt = '';
            const s = document.createElement('span'); s.textContent = it.name; row.append(im, s);
            row.addEventListener('click', () => { closePop(); choose(key, i); });
            return row;
        }));
        popAt(key);
    }
    function choose(key, i) {
        takeOver(); userCaption(key);
        val[key] = i; refresh();
        if (key === 'gimbal') {
            show(`Gimbal pattern: ${GIMBAL[i].name}`);
            if (val.l3) startGimbal(i, 1);
        } else if (key === 'flight') {
            settingsFor(FLIGHT[i]);
        } else if (key === 'assist') {
            show(`Obstacle assist: ${ASSIST[i].name}`);
            if (i) assistDemo(i); else { if (motion && motion.assist) motion.cancelled = true; fx.sense = 0; W.assist.el.classList.remove('active'); }
        }
    }
    function openSlider() {
        popKey = 'rate'; W.rate.el.classList.add('active');
        pop.className = 'fd-pop on scale';
        pop.innerHTML = '<div class="fd-track"><div class="fd-fill"></div><div class="fd-knob"></div></div><span class="fd-num"></span>';
        const track = pop.querySelector('.fd-track'), fill = pop.querySelector('.fd-fill'), knob = pop.querySelector('.fd-knob'), num = pop.querySelector('.fd-num');
        const paint = (v) => { fill.style.width = `${v}%`; knob.style.left = `${v}%`; num.textContent = `${v} · ${v ? (v * 0.1).toFixed(1) + ' s' : 'off'}`; };
        const set = (ev) => {
            const r = track.getBoundingClientRect();
            const v = Math.round(THREE.MathUtils.clamp((ev.clientX - r.left) / r.width, 0, 1) * 100);
            if (v !== val.rate) { val.rate = v; refresh(); if (val.record) fx.pictureEvery = v * 0.1; }
            paint(v); lastUser = simT;
        };
        track.addEventListener('pointerdown', (ev) => { track.setPointerCapture(ev.pointerId); set(ev); });
        track.addEventListener('pointermove', (ev) => { if (track.hasPointerCapture(ev.pointerId)) set(ev); });
        paint(val.rate);
        popAt('rate');
    }
    async function flyPattern() {
        const i = val.flight, pt = FLIGHT[i];
        val.fly = true; refresh();
        const m = newMotion(); fx.sense = val.assist ? 1 : 0;
        settingsFor(pt);
        // a shortcut for the demo: the aircraft first goes to where this pattern fits in the warehouse
        await moveTo(pt.corridor ? CORRIDOR_START : HOME, 2.5, 0, m);
        if (!m.cancelled) {
            const { steps, msg, ts } = plan(pt);
            show(msg);
            drawPath(pt.corridor ? null : steps); startTrail(); speedBadge(ts);
            await flySteps(pt, steps, ts, m);
            stopTrail(); speedBadge(1);
        }
        if (m.stoppedBySwitch || !m.cancelled) show(`Pattern ${pt.name}: ${m.cancelled ? 'stopped' : 'done, hovering'}`);
        if (motion === m) { val.fly = false; refresh(); }                  // the switch flips back off
        await wait(1.6);
        if (motion === m) { drawPath(null); clearTrail(); motion = null; }
    }
    function stopPattern() {
        if (motion) { motion.cancelled = true; motion.stoppedBySwitch = true; }
        val.fly = false;
    }
    async function assistDemo(i) {
        if (val.fly) { val.fly = false; if (motion) { motion.cancelled = true; motion.stoppedBySwitch = true; } }
        const m = newMotion(); m.assist = true;
        fx.sense = 1;
        await moveTo(ASSIST_START, 2, 0, m);
        if (m.cancelled) return;
        if (i === 1) {
            await approachWatch(m);
            if (m.cancelled) return;
            await wait(1.2);
        } else {
            await approachOn(m);
            if (m.cancelled) return;
            await wait(1.8);
            if (m.cancelled) return;
            show('You took control - the assist waits until the obstacle is 2 m further away');
            W.assist.el.classList.remove('active');
        }
        if (motion === m) fx.sense = 1;
        await moveTo(state.pos.clone().add(new THREE.Vector3(0, 0, 2.5)), 0.8, state.yaw, m);
        if (motion === m) motion = null;
    }
    for (const k in W) {
        const el = W[k].el;
        el.tabIndex = 0; el.setAttribute('role', 'button'); el.setAttribute('aria-label', W[k].name);
        el.addEventListener('click', () => press(k));
        el.addEventListener('keydown', (ev) => { if (ev.key === 'Enter' || ev.key === ' ') { ev.preventDefault(); press(k); } });
    }
    document.addEventListener('pointerdown', (ev) => {           // a tap anywhere else closes a list or the slider
        if (popKey && !pop.contains(ev.target) && !panel.contains(ev.target)) closePop();
    });
    function startTour() { tourOn = true; motion = null; closePop(); tour(); }

    function startGimbal(i, timeScale) {
        fx.gimbalSteps = GIMBAL[i].steps; fx.gimbalSpeed = GIMBAL[i].speed; fx.gimbalIdx = 0; fx.gimbalHold = 0; fx.gimbalScale = timeScale;
    }
    function gimbalUpdate(dt) {
        let ty = 0, tp = 0, speed = 60;
        if (fx.gimbalSteps) {
            const [y, p, hold] = fx.gimbalSteps[fx.gimbalIdx];
            ty = y; tp = p; speed = fx.gimbalSpeed * fx.gimbalScale;
            const at = Math.abs(state.gYaw - y) < 0.01 && Math.abs(state.gPitch - p) < 0.01;
            if (at) {
                fx.gimbalHold += dt * fx.gimbalScale * 1000;
                if (fx.gimbalHold >= hold) { fx.gimbalIdx = (fx.gimbalIdx + 1) % fx.gimbalSteps.length; fx.gimbalHold = 0; }
            }
        }
        // both axes arrive together, the larger move at the pattern's speed
        const dy = ty - state.gYaw, dp = tp - state.gPitch, big = Math.max(Math.abs(dy), Math.abs(dp));
        if (big > 0) { const k = Math.min(1, speed * dt / big); state.gYaw += dy * k; state.gPitch += dp * k; }
    }

    /* ------------------------------------------------- frame loop */
    let visible = true;
    new IntersectionObserver((en) => { visible = en.some((x) => x.isIntersecting); }).observe(stage);
    const desired = new THREE.Vector3(), up = new THREE.Vector3(0, 1, 0);
    let last = performance.now();
    renderer.setAnimationLoop((now) => {
        const dt = Math.max(0, Math.min((now - last) / 1000, 0.05)); last = now;
        if (!visible) return;
        if (simOn) {
            simT += dt;
            if (!tourOn && !reduceMotion && simT - lastUser > RESUME_S && !tasks.length && !popKey) startTour();
            for (let i = waiters.length - 1; i >= 0; i--) if (waiters[i].t <= simT) { const w = waiters.splice(i, 1)[0]; w.res(); }
            for (let i = tasks.length - 1; i >= 0; i--) if (tasks[i].update(dt)) { const t = tasks.splice(i, 1)[0]; t.res(); }
            gimbalUpdate(dt);

            // pictures at the picture rate, lidar frames
            if (fx.pictureEvery > 0) { fx.pictureNext -= dt; if (fx.pictureNext <= 0) { picture(); fx.pictureNext = fx.pictureEvery; } }
            fx.flash = Math.max(0, fx.flash - dt * 3);
            if (fx.frontLidar > 0) {
                fx.frontLidar -= dt;
                const o = v1.copy(state.pos).addScaledVector(fwdOf(state.yaw, v2), 0.45 * DRONE_SCALE);
                for (let k = 0; k < 18; k++) {
                    const a = state.yaw + (Math.random() - 0.5) * 80 * DEG, el = (Math.random() - 0.5) * 50 * DEG;
                    const d = new THREE.Vector3(Math.sin(a) * Math.cos(el), Math.sin(el), -Math.cos(a) * Math.cos(el));
                    const h = castFrom(o, d); if (h && h.distance < 18) addHit(h.point);
                }
            }
            if (fx.l3) {
                drone.aim.getWorldPosition(v1);
                drone.aim.getWorldQuaternion(q);
                for (let k = 0; k < 40; k++) {
                    e.set((Math.random() - 0.5) * 60 * DEG, (Math.random() - 0.5) * 70 * DEG, 0, 'YXZ');
                    const d = new THREE.Vector3(0, 0, -1).applyEuler(e).applyQuaternion(q);
                    const h = castFrom(v1, d); if (h && h.distance < 22) addHit(h.point);
                }
            }
            if (pN) { pGeo.attributes.position.needsUpdate = true; pGeo.attributes.color.needsUpdate = true; pGeo.setDrawRange(0, pN); }
        }

        // aircraft pose: tilt into the motion, like a multirotor does
        const vel = v2.subVectors(state.pos, lastPos).divideScalar(Math.max(dt, 1e-3)); lastPos.copy(state.pos);
        const vf = vel.dot(fwdOf(state.yaw, v1)), vr = vel.dot(rightOf(state.yaw, v1));
        const k = 1 - Math.exp(-dt * 4);
        state.tiltF += (THREE.MathUtils.clamp(-vf * 0.07, -0.3, 0.3) - state.tiltF) * k;
        state.tiltR += (THREE.MathUtils.clamp(-vr * 0.07, -0.3, 0.3) - state.tiltR) * k;
        const bob = reduceMotion ? 0 : Math.sin(now / 700) * 0.025;
        drone.group.position.set(state.pos.x, state.pos.y + bob, state.pos.z);
        drone.group.rotation.set(state.tiltF, -state.yaw, state.tiltR, 'YXZ');
        drone.yaw.rotation.y = -state.gYaw * DEG;
        drone.pitch.rotation.x = state.gPitch * DEG;
        if (!reduceMotion) for (const p of drone.props) p.rotation.y += p.userData.dir * dt * 55;
        drone.flashMat.opacity = fx.flash * 0.45;

        // the beams
        beam.visible = fx.l3;
        if (fx.l3) { drone.aim.getWorldPosition(beam.position); drone.aim.getWorldQuaternion(beam.quaternion); }
        fan.visible = fx.frontLidar > 0 || fx.sense > 0;
        if (fan.visible) {
            fan.position.copy(state.pos).addScaledVector(fwdOf(state.yaw, v1), 0.45 * DRONE_SCALE);
            fan.rotation.set(0, -state.yaw, 0);
            fanMat.color.set(fx.sense === 2 ? 0xffa040 : 0x7fd4ff);
            fanMat.opacity = fx.sense === 2 ? 0.22 : 0.12;
        }

        // trail
        if (trailOn && trailN < TRAIL) {
            const i = trailN - 1;
            if (trailN === 0 || Math.hypot(trailPos[i * 3] - state.pos.x, trailPos[i * 3 + 1] - state.pos.y, trailPos[i * 3 + 2] - state.pos.z) > 0.08) {
                trailPos.set([state.pos.x, state.pos.y, state.pos.z], trailN * 3); trailN++;
                trailGeo.attributes.position.needsUpdate = true; trailGeo.setDrawRange(0, trailN);
            }
        }

        // camera: follows the aircraft loosely; drag to look around, it eases back after a few seconds
        desired.lerpVectors(CENTER, state.pos, 0.55);
        if (!interacting) {
            controls.target.lerp(desired, 1 - Math.exp(-dt * 2));
            if (now - lastInteract > IDLE_MS) camera.position.lerp(desired.add(OFFSET), 1 - Math.exp(-dt * 1.2));
        }
        controls.update();
        renderer.render(scene, camera);
    });

    if (reduceMotion) {
        chapter(5);
        caption.querySelector('.fd-text').textContent = 'The Pilot 2 panel of the Manifold 3 app: capture, recording, picture rate, L3 lidar, gimbal and flight patterns, obstacle assist.';
        caption.querySelector('.fd-dots').remove();
    } else {
        startTour();
    }
}

document.querySelectorAll('.flight-demo').forEach((root) => {
    const status = root.querySelector('.model-status');
    try {
        const probe = document.createElement('canvas');
        if (!(probe.getContext('webgl2') || probe.getContext('webgl'))) throw new Error('no webgl');
        init(root);
    } catch (err) {
        console.error(err);
        if (status) status.hidden = false;
    }
});
