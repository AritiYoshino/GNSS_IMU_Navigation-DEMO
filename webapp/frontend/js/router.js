(function () {
  const routes = [
    { path: "/", component: window.UI.MapPage, meta: { title: "轨迹回放" } },
    { path: "/charts", component: window.UI.ChartsPage, meta: { title: "误差与对比" } },
  ];

  window.router = VueRouter.createRouter({
    history: VueRouter.createWebHashHistory(),
    routes,
  });
})();
