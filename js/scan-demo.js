import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

// Simulated Zenmuse L3 scan of a made-up scene. The gimbal patterns, speeds and holds match
// acis_sensors.c in the DJI Manifold 3 data-collection app.

const DEG = Math.PI / 180;
const DRONE = new THREE.Vector3(0, 25, 0);      // metres; -z is straight ahead of the aircraft
const FOV_H = 10;                               // half-angles of the simulated lidar field of view
const FOV_V = 24;
const BASE_PITCH = -22;                         // mount tilt, so a level gimbal still sees the ground ahead
const RETURN_RATE = 0.12;                       // share of in-view points that return a hit each frame
const LOOPS_BEFORE_RESET = 3;                   // rescan from empty after this many pattern cycles

// [yaw, pitch, holdMs], speed in deg/s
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

function buildScene() {
    let seed = 42;
    const rand = () => (seed = (seed * 16807) % 2147483647) / 2147483647;
    const pts = [];
    const add = (x, y, z) => pts.push(x, y, z);

    for (let i = 0; i < 26000; i++) {           // gently rolling ground
        const x = (rand() - 0.5) * 140;
        const z = -10 - rand() * 90;
        add(x, Math.sin(x * 0.05) * 0.8 + Math.cos(z * 0.07) * 0.6, z);
    }
    const building = (cx, cz, w, d, h) => {
        const n = Math.round(w * h * 6);
        for (let i = 0; i < n; i++) add(cx + (rand() - 0.5) * w, rand() * h, cz + d / 2);
        for (let i = 0; i < n * 0.5; i++) {
            const side = rand() < 0.5 ? -1 : 1;
            add(cx + side * w / 2, rand() * h, cz + (rand() - 0.5) * d);
        }
        for (let i = 0; i < w * d * 2; i++) add(cx + (rand() - 0.5) * w, h, cz + (rand() - 0.5) * d);
    };
    building(-22, -55, 24, 14, 14);
    building(14, -70, 18, 18, 22);
    building(38, -45, 12, 10, 8);
    const tree = (cx, cz, h) => {
        for (let i = 0; i < 120; i++) add(cx + (rand() - 0.5) * 0.6, rand() * h * 0.5, cz + (rand() - 0.5) * 0.6);
        for (let i = 0; i < 700; i++) {
            const u = rand() * 2 - 1;
            const t = rand() * Math.PI * 2;
            const r = h * 0.32 * Math.cbrt(rand());
            const s = Math.sqrt(1 - u * u);
            add(cx + r * s * Math.cos(t), h * 0.68 + r * u, cz + r * s * Math.sin(t));
        }
    };
    for (let i = 0; i < 16; i++) tree((rand() - 0.5) * 120, -15 - rand() * 80, 6 + rand() * 6);

    const count = pts.length / 3;
    const position = new Float32Array(pts);
    const color = new Float32Array(count * 3);
    const yaw = new Float32Array(count);
    const pitch = new Float32Array(count);
    const c = new THREE.Color();
    for (let i = 0; i < count; i++) {
        const x = position[i * 3], y = position[i * 3 + 1], z = position[i * 3 + 2];
        c.setHSL(0.62 - Math.min(y / 24, 1) * 0.62, 0.85, 0.55);   // blue ground -> red rooftops
        color.set([c.r, c.g, c.b], i * 3);
        const dx = x - DRONE.x, dy = y - DRONE.y, dz = z - DRONE.z;
        yaw[i] = Math.atan2(dx, -dz) / DEG;                         // 0 ahead, + to the right
        pitch[i] = Math.atan2(dy, Math.hypot(dx, dz)) / DEG;        // negative = below the drone
    }
    return { count, position, color, yaw, pitch };
}

function initScan(root) {
    const stage = root.querySelector('.model-stage');
    const tabBox = root.querySelector('.model-tabs');
    const reduceMotion = window.matchMedia('(prefers-reduced-motion: reduce)').matches;

    const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    stage.prepend(renderer.domElement);

    const scene = new THREE.Scene();
    const camera = new THREE.PerspectiveCamera(40, 4 / 3, 0.5, 2000);
    camera.position.set(88, 93, 68);   // zoomed out a little from the scene centre
    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.target.set(0, 4, -48);
    controls.update();

    // Slow turn around the scene; pauses while the visitor drags or zooms and resumes after a few seconds
    const IDLE_MS = 5000;
    let idleTimer = null;
    controls.autoRotate = !reduceMotion;
    controls.autoRotateSpeed = 0.6;
    controls.addEventListener('start', () => {
        controls.autoRotate = false;
        clearTimeout(idleTimer);
    });
    controls.addEventListener('end', () => {
        clearTimeout(idleTimer);
        if (!reduceMotion) idleTimer = setTimeout(() => { controls.autoRotate = true; }, IDLE_MS);
    });

    const data = buildScene();
    const seen = new Float32Array(data.count).fill(reduceMotion ? 1 : 0);
    const lit = new Float32Array(data.count);
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(data.position, 3));
    geo.setAttribute('color', new THREE.BufferAttribute(data.color, 3));
    geo.setAttribute('seen', new THREE.BufferAttribute(seen, 1));
    geo.setAttribute('lit', new THREE.BufferAttribute(lit, 1));
    const mat = new THREE.ShaderMaterial({
        transparent: true,
        depthWrite: false,
        vertexShader: `
            attribute float seen; attribute float lit; attribute vec3 color;
            varying vec3 vColor; varying float vAlpha;
            uniform float scale;
            void main() {
                vec4 mv = modelViewMatrix * vec4(position, 1.0);
                gl_Position = projectionMatrix * mv;
                gl_PointSize = (1.6 + lit * 2.0) * scale / -mv.z;
                vColor = mix(color, vec3(1.0), lit * 0.6);
                vAlpha = max(seen, lit);
            }`,
        fragmentShader: `
            varying vec3 vColor; varying float vAlpha;
            void main() {
                vec2 p = gl_PointCoord - 0.5;
                if (dot(p, p) > 0.25 || vAlpha < 0.01) discard;
                gl_FragColor = vec4(vColor, vAlpha);
            }`,
        uniforms: { scale: { value: 220 } },
    });
    scene.add(new THREE.Points(geo, mat));

    const drone = new THREE.Mesh(new THREE.OctahedronGeometry(1.4), new THREE.MeshBasicMaterial({ color: 0xffffff }));
    drone.position.copy(DRONE);
    scene.add(drone);

    // Field-of-view pyramid from the drone
    const L = 95, w = Math.tan(FOV_H * DEG) * L, h = Math.tan(FOV_V * DEG) * L;
    const beamGeo = new THREE.BufferGeometry();
    beamGeo.setAttribute('position', new THREE.Float32BufferAttribute([0, 0, 0, -w, -h, -L, w, -h, -L, w, h, -L, -w, h, -L], 3));
    beamGeo.setIndex([0, 1, 2, 0, 2, 3, 0, 3, 4, 0, 4, 1]);
    const beam = new THREE.Mesh(beamGeo, new THREE.MeshBasicMaterial({
        color: 0x7fd4ff, transparent: true, opacity: 0.12, side: THREE.DoubleSide, depthWrite: false,
    }));
    beam.position.copy(DRONE);
    beam.rotation.order = 'YXZ';
    beam.visible = !reduceMotion;
    scene.add(beam);

    let pattern, stepIndex, gimbalYaw, gimbalPitch, holdLeft, loops;
    function setPattern(name) {
        pattern = PATTERNS[name];
        const start = pattern.steps[pattern.steps.length - 1];
        stepIndex = 0;
        holdLeft = 0;
        loops = 0;
        gimbalYaw = start[0];
        gimbalPitch = start[1];
        if (!reduceMotion) seen.fill(0);
        geo.attributes.seen.needsUpdate = true;
        tabBox.querySelectorAll('button').forEach((b) => b.classList.toggle('active', b.dataset.pattern === name));
    }
    Object.keys(PATTERNS).forEach((name) => {
        const b = document.createElement('button');
        b.type = 'button';
        b.textContent = name;
        b.dataset.pattern = name;
        b.addEventListener('click', () => setPattern(name));
        tabBox.append(b);
    });
    setPattern('Sweep');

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
            if (stepIndex === 0 && ++loops >= LOOPS_BEFORE_RESET) {
                loops = 0;
                seen.fill(0);
            }
        } else {
            gimbalYaw += dy / dist * step;
            gimbalPitch += dp / dist * step;
        }
    }

    function scan() {
        const yaw = gimbalYaw, pitch = gimbalPitch + BASE_PITCH;
        beam.rotation.set(pitch * DEG, -yaw * DEG, 0);
        for (let i = 0; i < data.count; i++) {
            const hit = Math.abs(data.yaw[i] - yaw) < FOV_H && Math.abs(data.pitch[i] - pitch) < FOV_V
                && Math.random() < RETURN_RATE;
            if (hit) {
                lit[i] = 1;
                seen[i] = 1;
            } else if (lit[i] > 0) {
                lit[i] = lit[i] < 0.02 ? 0 : lit[i] * 0.88;
            }
        }
        geo.attributes.seen.needsUpdate = true;
        geo.attributes.lit.needsUpdate = true;
    }

    function resize() {
        const width = stage.clientWidth, height = stage.clientHeight;
        if (!width || !height) return;
        renderer.setSize(width, height, false);
        camera.aspect = width / height;
        camera.updateProjectionMatrix();
        mat.uniforms.scale.value = 220 * (height / 400);
    }
    new ResizeObserver(resize).observe(stage);
    resize();

    // Only animate while the card is on screen
    let visible = true;
    new IntersectionObserver((entries) => { visible = entries.some((e) => e.isIntersecting); }).observe(stage);

    let last = performance.now();
    renderer.setAnimationLoop((now) => {
        const dt = Math.min((now - last) / 1000, 0.05);
        last = now;
        if (!visible) return;
        if (!reduceMotion) {
            moveGimbal(dt);
            scan();
        }
        controls.update();
        renderer.render(scene, camera);
    });
}

document.querySelectorAll('.scan-demo').forEach((root) => {
    const io = new IntersectionObserver((entries) => {
        if (entries.some((e) => e.isIntersecting)) {
            io.disconnect();
            try {
                initScan(root);
            } catch (err) {
                root.querySelector('.model-status').hidden = false;
            }
        }
    }, { rootMargin: '200px' });
    io.observe(root);
});
