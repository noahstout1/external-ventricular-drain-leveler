// Interactive STL viewer for the printed clamp parts (three.js, loaded lazily).
const canvas = document.getElementById("cad");
const fallback = document.getElementById("cad-fallback");
const tabs = [...document.querySelectorAll(".cad-tabs button")];
const REPO = "https://github.com/noahstout1/external-ventricular-drain-leveler/blob/main/";

function selectTab(btn) {
  tabs.forEach((b) => b.setAttribute("aria-selected", String(b === btn)));
  document.getElementById("cad-name").textContent = btn.dataset.name;
  document.getElementById("cad-dl").href = REPO + btn.dataset.file;
}

let viewer = null;
tabs.forEach((b) => b.addEventListener("click", () => {
  selectTab(b);
  if (viewer) viewer.load(b.dataset.stl);
}));

async function start() {
  try {
    const THREE = await import("three");
    const { STLLoader } = await import("three/addons/loaders/STLLoader.js");
    const { OrbitControls } = await import("three/addons/controls/OrbitControls.js");

    const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    const scene = new THREE.Scene();
    const camera = new THREE.PerspectiveCamera(35, 1, 1, 5000);
    scene.add(new THREE.HemisphereLight(0xffffff, 0x8a93a5, 1.6));
    const key = new THREE.DirectionalLight(0xffffff, 1.9);
    key.position.set(1, 1.6, 1.2);
    scene.add(key);
    const rim = new THREE.DirectionalLight(0xbfe9d6, 0.8);
    rim.position.set(-1.2, 0.4, -1);
    scene.add(rim);

    const controls = new OrbitControls(camera, canvas);
    controls.enableDamping = true;
    controls.autoRotate = !matchMedia("(prefers-reduced-motion: reduce)").matches;
    controls.autoRotateSpeed = 1.4;
    controls.enablePan = false;
    canvas.addEventListener("pointerdown", () => { controls.autoRotate = false; });

    const material = new THREE.MeshStandardMaterial({ color: 0x5b7fa6, roughness: 0.55, metalness: 0.08 });
    const loader = new STLLoader();
    const cache = new Map();
    let mesh = null;

    function resize() {
      const w = canvas.clientWidth, h = canvas.clientHeight;
      if (canvas.width !== Math.round(w * renderer.getPixelRatio())) {
        renderer.setSize(w, h, false);
        camera.aspect = w / h;
        camera.updateProjectionMatrix();
      }
    }

    async function load(url) {
      let geo = cache.get(url);
      if (!geo) {
        geo = await loader.loadAsync(url);
        geo.rotateX(-Math.PI / 2);          // STL is Z-up, three.js is Y-up
        geo.center();
        geo.computeVertexNormals();
        cache.set(url, geo);
      }
      if (mesh) scene.remove(mesh);
      mesh = new THREE.Mesh(geo, material);
      scene.add(mesh);
      geo.computeBoundingSphere();
      const r = geo.boundingSphere.radius;
      const dist = r / Math.sin((camera.fov * Math.PI) / 360) * 1.05;
      camera.position.set(dist * 0.62, dist * 0.48, dist * 0.62);
      camera.near = dist / 50; camera.far = dist * 10;
      camera.updateProjectionMatrix();
      controls.target.set(0, 0, 0);
      controls.update();
    }

    function loop() {
      resize();
      controls.update();
      renderer.render(scene, camera);
      requestAnimationFrame(loop);
    }

    viewer = { load };
    const active = tabs.find((b) => b.getAttribute("aria-selected") === "true") || tabs[0];
    await load(active.dataset.stl);
    loop();
  } catch (e) {
    console.warn("3D viewer unavailable:", e);
    fallback.hidden = false;
  }
}

if (canvas) {
  const io = new IntersectionObserver((entries) => {
    if (entries.some((e) => e.isIntersecting)) { io.disconnect(); start(); }
  }, { rootMargin: "300px" });
  io.observe(canvas);
}
