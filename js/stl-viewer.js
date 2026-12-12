import * as THREE from 'three';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

// Each part's transform puts it in a shared Y-up frame so the dome sits on the box.
const PARTS = {
    box: {
        src: 'models/box.stl',
        color: 0x141414,
        // Exported Z-up: stand it upright.
        place: (mesh) => { mesh.rotation.x = -Math.PI / 2; },
    },
    dome: {
        src: 'models/dome.stl',
        color: 0x141414,
        // Exported Y-up with a 5 mm lip below y=0: lift it onto the box rim (box is 17 mm tall).
        place: (mesh) => { mesh.position.y = 17; },
    },
    // Extra parts: exported Z-up as laid out for printing. Shown one at a time, loaded on demand.
    'wifi-top': { src: 'models/wifi-enclosure-top.stl', color: 0x141414, place: placeFlat, extra: true },
    'wifi-bottom': { src: 'models/wifi-enclosure-bottom.stl', color: 0x141414, place: placeFlat, extra: true },
    'clamp-main': { src: 'models/antenna-clamp-main.stl', color: 0x141414, place: placeFlat, extra: true },
    'clamp-cap': { src: 'models/antenna-clamp-cap.stl', color: 0x141414, place: placeFlat, extra: true },
};

function placeFlat(mesh) {
    mesh.geometry.center();
    mesh.rotation.x = -Math.PI / 2;
}

const MAIN = Object.keys(PARTS).filter((name) => !PARTS[name].extra);

function initViewer(root) {
    const stage = root.querySelector('.model-stage');
    const status = root.querySelector('.model-status');
    const tabs = [...root.querySelectorAll('.model-tabs button')];

    const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 1.5));
    stage.appendChild(renderer.domElement);

    const scene = new THREE.Scene();
    const camera = new THREE.PerspectiveCamera(35, 1, 1, 5000);

    scene.add(new THREE.HemisphereLight(0xffffff, 0x8a8f98, 2.2));
    const key = new THREE.DirectionalLight(0xffffff, 2.6);
    key.position.set(1, 1.6, 1.2);
    scene.add(key);
    const rim = new THREE.DirectionalLight(0xffffff, 1.4);
    rim.position.set(-1.2, 0.6, -1);
    scene.add(rim);

    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.dampingFactor = 0.08;
    const canSpin = !window.matchMedia('(prefers-reduced-motion: reduce)').matches;
    controls.autoRotate = canSpin;
    controls.autoRotateSpeed = 1.2;

    // After the visitor stops interacting, glide back to the home view and resume spinning.
    const IDLE_MS = 5000;
    const RETURN_MS = 1400;
    const home = { position: new THREE.Vector3(), target: new THREE.Vector3() };
    let idleTimer = null;
    let returning = null;

    function startReturn() {
        const offset = camera.position.clone().sub(controls.target);
        returning = {
            t0: performance.now(),
            fromTarget: controls.target.clone(),
            fromDir: offset.clone().normalize(),
            fromDist: offset.length(),
            toDir: home.position.clone().sub(home.target).normalize(),
            toDist: home.position.distanceTo(home.target),
        };
    }

    function stepReturn(now) {
        const r = returning;
        const k = Math.min((now - r.t0) / RETURN_MS, 1);
        const e = k < 0.5 ? 4 * k * k * k : 1 - Math.pow(-2 * k + 2, 3) / 2;
        controls.target.lerpVectors(r.fromTarget, home.target, e);
        const dir = r.fromDir.clone().lerp(r.toDir, e);
        if (dir.lengthSq() < 1e-6) dir.copy(r.toDir);
        dir.normalize();
        const dist = THREE.MathUtils.lerp(r.fromDist, r.toDist, e);
        camera.position.copy(controls.target).addScaledVector(dir, dist);
        if (k === 1) {
            returning = null;
            controls.autoRotate = canSpin;
        }
    }

    controls.addEventListener('start', () => {
        controls.autoRotate = false;
        returning = null;
        clearTimeout(idleTimer);
    });
    controls.addEventListener('end', () => {
        clearTimeout(idleTimer);
        idleTimer = setTimeout(startReturn, IDLE_MS);
    });

    const meshes = {};
    let current = 'both';

    function resize() {
        const w = stage.clientWidth;
        const h = stage.clientHeight;
        if (!w || !h) return;
        renderer.setSize(w, h, false);
        camera.aspect = w / h;
        camera.updateProjectionMatrix();
    }

    function frame(objects) {
        if (!objects.length) return;
        const box = new THREE.Box3();
        objects.forEach((o) => box.expandByObject(o));
        const center = box.getCenter(new THREE.Vector3());
        const radius = box.getBoundingSphere(new THREE.Sphere()).radius;
        const fov = THREE.MathUtils.degToRad(camera.fov);
        const fitFov = camera.aspect < 1 ? 2 * Math.atan(Math.tan(fov / 2) * camera.aspect) : fov;
        const dist = (radius / Math.sin(fitFov / 2)) * 0.8;
        const dir = new THREE.Vector3(1, 0.75, 1.1).normalize();
        controls.target.copy(center);
        camera.position.copy(center).addScaledVector(dir, dist);
        home.position.copy(camera.position);
        home.target.copy(center);
        returning = null;
        camera.near = dist / 100;
        camera.far = dist * 10;
        camera.updateProjectionMatrix();
        controls.update();
    }

    function show(id) {
        current = id;
        tabs.forEach((t) => t.classList.toggle('active', t.dataset.part === id));
        const visible = [];
        Object.entries(meshes).forEach(([name, mesh]) => {
            mesh.visible = id === name || (id === 'both' && MAIN.includes(name));
            if (mesh.visible) visible.push(mesh);
        });
        frame(visible);
    }

    const loader = new STLLoader();
    const pending = {};

    function load(name) {
        const part = PARTS[name];
        if (!pending[name]) pending[name] = loader.loadAsync(part.src).then((geometry) => {
            geometry.computeVertexNormals();
            const mesh = new THREE.Mesh(
                geometry,
                new THREE.MeshStandardMaterial({ color: part.color, roughness: 0.45, metalness: 0.1 })
            );
            part.place(mesh);
            scene.add(mesh);
            mesh.visible = false;
            meshes[name] = mesh;
        }).catch(() => {
            // Leave the other parts usable; drop the tab for the one that failed.
            tabs.filter((t) => t.dataset.part === name).forEach((t) => t.remove());
        });
        return pending[name];
    }

    tabs.forEach((t) => t.addEventListener('click', () => {
        const id = t.dataset.part;
        if (id === 'both' || meshes[id]) {
            show(id);
            return;
        }
        tabs.forEach((b) => b.classList.toggle('active', b === t));
        current = id;
        load(id).then(() => {
            if (current === id && meshes[id]) show(id);
        });
    }));

    Promise.all(MAIN.map(load)).then(() => {
        const loaded = MAIN.filter((name) => meshes[name]);
        if (!loaded.length) {
            status.textContent = '3D model could not be loaded.';
            return;
        }
        if (loaded.length < MAIN.length) {
            tabs.filter((t) => t.dataset.part === 'both').forEach((t) => t.remove());
        }
        status.hidden = true;
        resize();
        show(loaded.length > 1 ? current : loaded[0]);
    });

    new ResizeObserver(() => { resize(); }).observe(stage);

    let onScreen = true;                                         // no drawing while scrolled away
    new IntersectionObserver((entries) => { onScreen = entries.some((e) => e.isIntersecting); }).observe(stage);
    renderer.setAnimationLoop((now) => {
        if (!onScreen) return;
        if (returning) stepReturn(now);
        controls.update();
        renderer.render(scene, camera);
    });
}

document.querySelectorAll('.model-viewer:not(.scan-demo):not(.flight-demo)').forEach((root) => {
    const io = new IntersectionObserver((entries) => {
        if (entries.some((e) => e.isIntersecting)) {
            io.disconnect();
            try {
                initViewer(root);
            } catch (err) {
                root.querySelector('.model-status').textContent = '3D viewer is not supported in this browser.';
            }
        }
    }, { rootMargin: '200px' });
    io.observe(root);
});
