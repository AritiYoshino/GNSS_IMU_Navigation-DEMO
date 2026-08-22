(function () {
  const { ref, computed, onMounted, onBeforeUnmount } = Vue;

  window.UI = window.UI || {};
  window.UI.AppShell = {
    name: "AppShell",
    template: `
      <div class="shell">
        <aside class="sidebar">
          <div class="brand">
            <div class="logo">N</div>
            <div>
              <div class="title">NAV · SIM</div>
              <div class="sub">GNSS / INS PLATFORM</div>
            </div>
          </div>
          <router-link class="nav-link" to="/">◈ 轨迹回放</router-link>
          <router-link class="nav-link" to="/charts">◈ 误差与对比</router-link>
          <div class="foot">
            i2NAV · Awesome GINS<br/>+ KF-GINS · Leador-A15<br/><br/>
            C++ 解算核心 · 松组合 EKF<br/>200 Hz 机械编排 · 1 Hz GNSS
          </div>
        </aside>

        <header class="topbar">
          <div class="page-title">{{ pageTitle }}</div>
          <div class="actions">
            <select
              class="dataset-select"
              :value="store.selectedDataset"
              title="选择数据集"
              @change="store.selectDataset($event.target.value)"
            >
              <option v-for="d in store.datasets" :key="d.id" :value="d.id">{{ d.label }}</option>
            </select>
            <span class="clock">{{ clock }}</span>
            <button class="btn" @click="runOpen = true">⚙ 运行实验</button>
          </div>
        </header>

        <main class="page">
          <router-view v-slot="{ Component }">
            <transition name="fade" mode="out-in">
              <component :is="Component" />
            </transition>
          </router-view>
        </main>

        <transition name="fade">
          <RunPanel v-if="runOpen" @close="runOpen = false" />
        </transition>
      </div>`,
    setup() {
      const store = window.useNavStore();
      const runOpen = ref(false);
      const clock = ref("--:--:--");
      let timer = 0;

      const pageTitle = computed(
        () => window.router.currentRoute.value.meta.title || "轨迹回放"
      );

      onMounted(() => {
        store.loadAll();
        timer = setInterval(() => {
          const d = new Date();
          const p = (n) => String(n).padStart(2, "0");
          clock.value = p(d.getHours()) + ":" + p(d.getMinutes()) + ":" + p(d.getSeconds());
        }, 1000);
      });
      onBeforeUnmount(() => clearInterval(timer));

      return { store, runOpen, clock, pageTitle };
    },
  };
})();
