// Offscreen Filament Web renderer. Only the generated GLB and local runtime are served.
const fs = require("node:fs");
const path = require("node:path");
const { chromium } = require("playwright-core");

async function initialize({ width, height }) {
  const canvas = document.querySelector("canvas");
  canvas.width = width;
  canvas.height = height;
  if (!canvas.getContext("webgl2", { preserveDrawingBuffer: true })) {
    throw new Error("Filament requires WebGL 2");
  }
  await new Promise(resolve => Filament.init([], resolve));
  const engine = Filament.Engine.create(canvas);
  const scene = engine.createScene();
  const camera = engine.createCamera(Filament.EntityManager.get().create());
  const renderer = engine.createRenderer();
  const swap = engine.createSwapChain();
  const view = engine.createView();
  view.setScene(scene);
  view.setCamera(camera);
  view.setViewport([0, 0, width, height]);
  view.setAmbientOcclusionOptions({ enabled: true });
  view.setMultiSampleAntiAliasingOptions({ enabled: true, sampleCount: 4 });
  renderer.setClearOptions({ clear: true, clearColor: [0.13, 0.16, 0.21, 1] });

  const key = Filament.EntityManager.get().create();
  Filament.LightManager.Builder(Filament.LightManager$Type.DIRECTIONAL)
    .direction([-0.45, -0.85, -0.32]).color([1, 0.94, 0.86])
    .intensity(95000).castShadows(true).build(engine, key);
  scene.addEntity(key);
  const ambient = new Float32Array(27);
  ambient.set([0.7, 0.8, 1.0]);
  scene.setIndirectLight(Filament.IndirectLight.Builder()
    .irradianceSh(3, ambient).intensity(18000).build(engine));

  const bytes = new Uint8Array(await (await fetch("/scene.glb")).arrayBuffer());
  const loader = engine.createAssetLoader();
  const asset = loader.createAsset(bytes);
  if (!asset) throw new Error("Filament rejected the GLB");
  console.debug("Loading GLB resources");
  await new Promise(resolve => asset.loadResources(resolve, null, location.href));
  scene.addEntities(asset.getEntities());

  // Blender's glTF exporter maps (x, y, z) to (x, z, -y).
  const yup = ([x, y, z]) => [x, z, -y];
  window.renderView = async c => {
    camera.lookAt(yup(c.eye), yup(c.target), yup(c.up));
    const half = (c.top - c.bottom) * width / (2 * height);
    const projection = Filament.Camera$Projection;
    camera.setProjection(c.ortho ? projection.ORTHO : projection.PERSPECTIVE,
                         -half, half, c.bottom, c.top, c.near, c.far);
    for (let frame = 0; frame < 3;) {
      // Background tabs can stop receiving animation callbacks.
      await new Promise(resolve => setTimeout(resolve, 16));
      if (renderer.beginFrame(swap)) {
        renderer.renderView(view);
        renderer.endFrame();
        frame++;
      }
      engine.execute();
    }
    return canvas.toDataURL("image/png").split(",")[1];
  };
}

async function run(config) {
  const { views, width, height } = JSON.parse(fs.readFileSync(config));
  const dir = path.dirname(config);
  const executablePath = process.env.CHROME_BIN;
  const browser = await chromium.launch({
    executablePath, channel: executablePath ? undefined : "chrome", headless: true,
  });
  let timer;
  try {
    const page = await browser.newPage();
    const failed = new Promise((_, reject) => page.on("pageerror", reject));
    const evaluate = async (fn, args, stage) => {
      const timeout = new Promise((_, reject) => {
        timer = setTimeout(() => reject(new Error("Filament timeout during " + stage)), 60000);
      });
      return Promise.race([page.evaluate(fn, args), failed, timeout])
        .finally(() => clearTimeout(timer));
    };
    page.on("console", msg => {
      if (msg.type() === "error" || process.env.FILAMENT_DEBUG) console.error(msg.text());
    });
    await page.route("**/*", route => {
      const url = new URL(route.request().url());
      if (url.origin !== "https://render.invalid") return route.abort();
      switch (url.pathname) {
        case "/": return route.fulfill({ contentType: "text/html",
          body: '<canvas></canvas><script src="/filament.js"></script>' });
        case "/filament.js": return route.fulfill({ path: require.resolve("filament") });
        case "/filament.wasm": return route.fulfill({ path: require.resolve("filament/filament.wasm"),
          contentType: "application/wasm" });
        case "/scene.glb": return route.fulfill({ path: path.join(dir, "scene.glb") });
        default: return route.abort();
      }
    });
    await page.goto("https://render.invalid/");
    if (process.env.FILAMENT_DEBUG) console.error("Initializing Filament");
    await evaluate(initialize, { width, height }, "initialization");
    for (const [name, camera] of Object.entries(views)) {
      if (process.env.FILAMENT_DEBUG) console.error("Rendering", name);
      const png = await evaluate(c => window.renderView(c), camera, name);
      if (!png) throw new Error("Empty canvas for " + name);
      fs.writeFileSync(path.join(dir, name + ".png"), Buffer.from(png, "base64"));
    }
  } finally {
    await browser.close();
  }
}

async function main() {
  try {
    await run(process.argv[2]);
  } catch (error) {
    if (!error.message.includes("Filament timeout")) throw error;
    console.warn(error.message + ". Retrying in a fresh browser.");
    await run(process.argv[2]);
  }
}

main().catch(error => {
  console.error(error);
  process.exitCode = 1;
});
