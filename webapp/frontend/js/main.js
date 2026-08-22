(function () {
  const app = Vue.createApp(window.UI.AppShell);
  app.use(Pinia.createPinia());
  app.use(window.router);

  app.component("MetricCards", window.UI.MetricCards);
  app.component("TimeSlider", window.UI.TimeSlider);
  app.component("RunPanel", window.UI.RunPanel);
  app.component("MapPage", window.UI.MapPage);
  app.component("ChartsPage", window.UI.ChartsPage);

  app.mount("#app");
})();
