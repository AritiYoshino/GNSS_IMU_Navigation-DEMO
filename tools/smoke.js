// 前端冒烟测试：在 Node 里模拟浏览器全局，加载 vendor 与业务脚本，
// 校验所有 Vue 模板能编译、应用能创建。运行：node tools/smoke.js
const fs = require("fs");
const vm = require("vm");
const path = require("path");
const root = path.resolve(__dirname, "..", "webapp", "frontend");

const ctx = vm.createContext({
  console,
  setTimeout, clearTimeout, setInterval, clearInterval,
  performance: require("perf_hooks").performance,
  window: {
    scrollX: 0,
    scrollY: 0,
    location: {
      host: "localhost", hostname: "localhost", pathname: "/", search: "",
      hash: "", protocol: "http:", href: "http://localhost/",
      assign() {}, replace() {},
    },
    history: {
      length: 1, state: null, pushState() {}, replaceState() {},
      go() {}, back() {}, forward() {},
    },
    addEventListener() {}, removeEventListener() {}, scrollTo() {},
  },
  history: { state: null, length: 1, replaceState() {}, go() {}, pushState() {} },
  location: {
    host: "localhost", hostname: "localhost", pathname: "/", search: "",
    hash: "", protocol: "http:", href: "http://localhost/",
    assign() {}, replace() {},
  },
  document: {
    querySelector() { return null; },
    getElementById() { return null; },
    documentElement: { style: {} },
    addEventListener() {},
    createElement() { return { style: {}, appendChild() {}, setAttribute() {} }; },
  },
  requestAnimationFrame() {}, cancelAnimationFrame() {},
  echarts: {
    graphic: { LinearGradient: function () {} },
    init() { return { setOption() {}, resize() {}, dispose() {} }; },
    getInstanceByDom() { return null; },
  },
  maplibregl: {
    Map: function () { this.on = function () {}; },
    LngLatBounds: function () { this.extend = function () {}; },
  },
});
ctx.window.window = ctx.window;
ctx.globalThis = ctx;
ctx.self = ctx;

function load(rel) {
  const code = fs.readFileSync(path.join(root, rel), "utf8");
  vm.runInContext(code, ctx, { filename: rel });
}

load("vendor/vue.global.prod.js");
load("vendor/vue-router.global.prod.js");
load("vendor/vue-demi.iife.js");
load("vendor/pinia.iife.prod.js");
load("js/api.js");
load("js/stores.js");
load("js/components/MetricCards.js");
load("js/components/TimeSlider.js");
load("js/components/RunPanel.js");
load("js/components/MapPage.js");
load("js/components/ChartsPage.js");
load("js/components/AppShell.js");
load("js/router.js");

let fail = 0;
for (const name of Object.keys(ctx.window.UI || {})) {
  const tpl = ctx.window.UI[name].template;
  if (!tpl) continue;
  const res = ctx.Vue.compile(tpl);
  if (res.errors && res.errors.length) {
    console.log("TEMPLATE ERR", name, JSON.stringify(res.errors));
    fail++;
  } else {
    console.log("TEMPLATE OK", name);
  }
}

try {
  const app = ctx.Vue.createApp(ctx.window.UI.AppShell);
  app.use(ctx.Pinia.createPinia());
  app.use(ctx.window.router);
  console.log("APP CREATE OK");
} catch (e) {
  console.log("APP CREATE FAIL", e.message);
  fail++;
}

console.log(fail ? "SMOKE FAILED" : "SMOKE PASSED");
process.exitCode = fail ? 1 : 0;
