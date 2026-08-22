(function () {
  const { ref, watch, onBeforeUnmount } = Vue;

  function fmt(value, unit) {
    if (value == null || !isFinite(value)) return "—";
    if (unit === "m" && Math.abs(value) >= 1000) {
      return (value / 1000).toFixed(2) + " km";
    }
    return value.toFixed(Math.abs(value) < 1 ? 3 : 2);
  }

  window.UI = window.UI || {};
  window.UI.MetricCards = {
    name: "MetricCards",
    props: { metrics: { type: Object, default: null } },
    template: `
      <div class="metric-grid">
        <div class="metric-card">
          <div class="label">水平位置 RMS</div>
          <div><span class="value">{{ dispHor }}</span><span class="unit">{{ horUnit }}</span></div>
        </div>
        <div class="metric-card">
          <div class="label">3D 位置 RMS</div>
          <div><span class="value">{{ disp3d }}</span><span class="unit">{{ d3Unit }}</span></div>
        </div>
        <div class="metric-card">
          <div class="label">水平速度 RMS</div>
          <div><span class="value">{{ dispVel }}</span><span class="unit">m/s</span></div>
        </div>
        <div class="metric-card">
          <div class="label">航向误差 RMS</div>
          <div><span class="value">{{ dispYaw }}</span><span class="unit">°</span></div>
        </div>
      </div>`,
    setup(props) {
      const disp = ref({ hor: 0, d3: 0, vel: 0, yaw: 0 });
      let raf = 0;

      const animate = (target) => {
        cancelAnimationFrame(raf);
        const from = { ...disp.value };
        const start = performance.now();
        const dur = 700;
        const tick = (now) => {
          const k = Math.min(1, (now - start) / dur);
          const ease = 1 - Math.pow(1 - k, 3);
          for (const key of Object.keys(target)) {
            disp.value[key] = from[key] + (target[key] - from[key]) * ease;
          }
          if (k < 1) raf = requestAnimationFrame(tick);
        };
        raf = requestAnimationFrame(tick);
      };

      watch(
        () => props.metrics,
        (m) => {
          if (!m) {
            // 摘要中没有该实验（例如只跑了单个实验）时，显示占位符而不是 0
            disp.value = { hor: null, d3: null, vel: null, yaw: null };
            return;
          }
          const vel = m
            ? Math.hypot(m.vel_n_rms_ms || 0, m.vel_e_rms_ms || 0)
            : 0;
          animate({
            hor: m ? m.pos_hor_rms_m : 0,
            d3: m ? m.pos_3d_rms_m : 0,
            vel,
            yaw: m ? m.yaw_rms_deg : 0,
          });
        },
        { immediate: true }
      );

      onBeforeUnmount(() => cancelAnimationFrame(raf));

      return {
        disp,
        dispHor: Vue.computed(() =>
          disp.value.hor == null ? "—" : fmt(disp.value.hor, "m")
        ),
        disp3d: Vue.computed(() =>
          disp.value.d3 == null ? "—" : fmt(disp.value.d3, "m")
        ),
        dispVel: Vue.computed(() =>
          disp.value.vel == null ? "—" : fmt(disp.value.vel, "m/s")
        ),
        dispYaw: Vue.computed(() =>
          disp.value.yaw == null ? "—" : fmt(disp.value.yaw, "deg")
        ),
        horUnit: Vue.computed(() =>
          disp.value.hor != null && Math.abs(disp.value.hor) >= 1000 ? "km" : "m"
        ),
        d3Unit: Vue.computed(() =>
          disp.value.d3 != null && Math.abs(disp.value.d3) >= 1000 ? "km" : "m"
        ),
      };
    },
  };
})();
