import * as THREE from 'three';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

// Each part's transform puts it in a shared Y-up frame so the dome sits on the box.
const PARTS = {
    box: {
        src: 'models/box.stl',
        color: 0x3a4250,
        // Exported Z-up: stand it upright.
        place: (mesh) => { mesh.rotation.x = -Math.PI / 2; },
    },
    dome: {
        src: 'models/dome.stl',
        color: 0xd9dde3,
        // Exported Y-up with a 5 mm lip below y=0: lift it onto the box rim (box is 17 mm tall).
        place: (mesh) => { mesh.position.y = 17; },
    },
};

function initViewer(root) {
    const stage = root.querySelector('.model-stage');
    const status = root.querySelector('.model-status');
    const tabs = [...root.querySelectorAll('.model-tabs button')];

    const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    stage.appendChild(renderer.domElement);

    const scene = new THREE.Scene();
    const camera = new THREE.PerspectiveCamera(35, 1, 1, 5000);

    scene.add(new THREE.HemisphereLight(0xffffff, 0x8a8f98, 1.6));
    const key = new THREE.DirectionalLight(0xffffff, 1.8);
    key.position.set(1, 1.6, 1.2);
    scene.add(key);
    const rim = new THREE.DirectionalLight(0xffffff, 0.6);
    rim.position.set(-1.2, 0.6, -1);
    scene.add(rim);

    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.dampingFactor = 0.08;
    controls.autoRotate = !window.matchMedia('(prefers-reduced-motion: reduce)').matches;
    controls.autoRotateSpeed = 1.2;
    controls.addEventListener('start', () => { controls.autoRotate = false; });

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
            mesh.visible = id === 'both' || id === name;
            if (mesh.visible) visible.push(mesh);
        });
        frame(visible);
    }

    tabs.forEach((t) => t.addEventListener('click', () => show(t.dataset.part)));

    const loader = new STLLoader();
    const loads = Object.entries(PARTS).map(([name, part]) =>
        loader.loadAsync(part.src).then((geometry) => {
            geometry.computeVertexNormals();
            const mesh = new THREE.Mesh(
                geometry,
                new THREE.MeshStandardMaterial({ color: part.color, roughness: 0.6, metalness: 0.05 })
            );
            part.place(mesh);
            scene.add(mesh);
            meshes[name] = mesh;
        }).catch(() => {
            // Leave the other part usable; drop the tab for the one that failed.
            tabs.filter((t) => t.dataset.part === name).forEach((t) => t.remove());
        })
    );

    Promise.all(loads).then(() => {
        const loaded = Object.keys(meshes);
        if (!loaded.length) {
            status.textContent = '3D model could not be loaded.';
            return;
        }
        if (loaded.length < Object.keys(PARTS).length) {
            tabs.filter((t) => t.dataset.part === 'both').forEach((t) => t.remove());
        }
        status.hidden = true;
        resize();
        show(loaded.length > 1 ? current : loaded[0]);
    });

    new ResizeObserver(() => { resize(); }).observe(stage);

    renderer.setAnimationLoop(() => {
        controls.update();
        renderer.render(scene, camera);
    });
}

document.querySelectorAll('.model-viewer').forEach((root) => {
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
