// Animated data-flow diagram for the DJI Manifold 3 card: sensors -> Manifold 3 -> output files.
// Hovering (or tapping) a sensor or output highlights the path its data takes.

const SVG_NS = 'http://www.w3.org/2000/svg';

const INPUTS = [
    { id: 'cams', label: '12 stereo cameras', sub: 'perception vision', y: 40 },
    { id: 'pos', label: 'GPS · RTK · VO', sub: 'position, 1–5 Hz', y: 100 },
    { id: 'lidar', label: 'Built-in lidar', sub: '40-frame captures', y: 160 },
    { id: 'l3', label: 'Zenmuse L3', sub: 'gimbal scan patterns', y: 220 },
    { id: 'flight', label: 'Flight data', sub: 'battery · ESC · RC', y: 280 },
    { id: 'pilot', label: 'DJI Pilot', sub: 'custom widgets', y: 340 },
];
const OUTPUTS = [
    { id: 'csv', label: 'CSV logs', sub: 'per session', y: 95, from: ['pos', 'flight', 'pilot'] },
    { id: 'png', label: 'PNG frames', sub: 'raw → png', y: 180, from: ['cams'] },
    { id: 'ply', label: 'PLY clouds', sub: 'pose + ICP · 2 cm', y: 265, from: ['lidar', 'l3'] },
];
const HUB = { x: 240, y: 190 };

function el(tag, attrs, parent) {
    const node = document.createElementNS(SVG_NS, tag);
    Object.entries(attrs).forEach(([k, v]) => node.setAttribute(k, v));
    parent.append(node);
    return node;
}

function box(parent, x, y, w, h, label, sub, cls) {
    const g = el('g', { class: `pl-node ${cls}` }, parent);
    el('rect', { x: x - w / 2, y: y - h / 2, width: w, height: h, rx: 8 }, g);
    el('text', { x, y: sub ? y - 6 : y }, g).textContent = label;
    if (sub) el('text', { x, y: y + 9, class: 'pl-sub' }, g).textContent = sub;
    return g;
}

function buildPipeline(root) {
    const reduceMotion = window.matchMedia('(prefers-reduced-motion: reduce)').matches;
    const svg = el('svg', { viewBox: '0 0 480 380', role: 'img', 'aria-label': 'Data flow from the aircraft sensors through the Manifold 3 to CSV, PNG and PLY files' }, root);
    const links = [];

    function link(x1, y1, x2, y2, kind, ends) {
        const mx = (x1 + x2) / 2;
        const d = `M${x1},${y1} C${mx},${y1} ${mx},${y2} ${x2},${y2}`;
        const path = el('path', { d, class: 'pl-link' }, svg);
        if (!reduceMotion) {
            const g = el('g', { class: `pl-pulses ${kind}` }, svg);
            for (let k = 0; k < 2; k++) {
                // a soft halo circle instead of a CSS drop-shadow: filters on moving dots are redrawn every frame
                const dot = el('g', {}, g);
                el('circle', { r: 6, class: 'pl-halo' }, dot);
                el('circle', { r: 2.6 }, dot);
                el('animateMotion', {
                    dur: `${(1.6 + Math.random() * 0.8).toFixed(2)}s`,
                    begin: `${(k * 0.9 + Math.random() * 0.5).toFixed(2)}s`,
                    repeatCount: 'indefinite',
                    path: d,
                }, dot);
            }
        }
        links.push({ path, ends });
    }

    INPUTS.forEach((n) => link(130, n.y, HUB.x - 50, HUB.y + (n.y - 190) * 0.25, 'in', [n.id]));
    OUTPUTS.forEach((n) => link(HUB.x + 50, HUB.y + (n.y - 180) * 0.3, 372, n.y, 'out', [n.id, ...n.from]));

    const nodes = {};
    INPUTS.forEach((n) => { nodes[n.id] = box(svg, 70, n.y, 120, 40, n.label, n.sub, ''); });
    nodes.hub = box(svg, HUB.x, HUB.y, 100, 74, 'Manifold 3', 'acis_sensors (C)', 'pl-hub');
    el('text', { x: HUB.x, y: HUB.y + 22, class: 'pl-sub pl-hub-note' }, nodes.hub).textContent = 'systemd · auto-start';
    OUTPUTS.forEach((n) => { nodes[n.id] = box(svg, 422, n.y, 104, 40, n.label, n.sub, ''); });

    function clear() {
        svg.classList.remove('pl-dim');
        svg.querySelectorAll('.pl-on').forEach((e) => e.classList.remove('pl-on'));
    }

    function highlight(id) {
        clear();
        svg.classList.add('pl-dim');
        nodes.hub.classList.add('pl-on');
        const output = OUTPUTS.find((o) => o.id === id);
        // sensors feeding the chosen output, or outputs fed by the chosen sensor
        const inputs = output ? output.from : [id];
        const outputs = output ? [id] : OUTPUTS.filter((o) => o.from.includes(id)).map((o) => o.id);
        [...inputs, ...outputs].forEach((n) => nodes[n].classList.add('pl-on'));
        links.forEach((l) => {
            const isInput = l.ends.length === 1;
            if (isInput ? inputs.includes(l.ends[0]) : outputs.includes(l.ends[0])) l.path.classList.add('pl-on');
        });
    }

    // the dots only move while the diagram is on screen
    if (!reduceMotion && svg.pauseAnimations) {
        new IntersectionObserver((entries) => {
            if (entries.some((e) => e.isIntersecting)) svg.unpauseAnimations(); else svg.pauseAnimations();
        }).observe(svg);
    }

    Object.entries(nodes).forEach(([id, g]) => {
        if (id === 'hub') return;
        g.addEventListener('mouseenter', () => highlight(id));
        g.addEventListener('mouseleave', clear);
        g.addEventListener('click', () => highlight(id));
    });
}

document.querySelectorAll('.pipeline').forEach(buildPipeline);
