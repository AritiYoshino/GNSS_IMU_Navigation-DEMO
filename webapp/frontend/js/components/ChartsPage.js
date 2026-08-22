(function () {
  const { ref, watch, onMounted, onBeforeUnmount } = Vue;

  const C = {
    cyan: "#22d3ee",
    violet: "#8b5cf6",
    amber: "#fbbf24",
    rose: "#fb7185",
    green: "#34d399",
    blue: "#60a5fa",
  };

  const AXIS = {
    axisLine: { lineStyle: { color: "rgba(148,163,184,0.35)" } },
    axisLabel: { color: "#94a3b8", fontSize: 10.5 },
    splitLine: { lineStyle: { color: "rgba(148,163,184,0.10)" } },
  };

  function areaStyle(color) {
    return {
      color: new echarts.graphic.LinearGradient(0, 0, 0, 1, [
        { offset: 0, color: color + "55" },
        { offset: 1, color: color + "00" },
      ]),
    };
  }

  function lineSeries(name, data, color) {
    return {
      name, type: "line", data, smooth: true, showSymbol: false,
      lineStyle: { width: 2.5, color }, itemStyle: { color },
      areaStyle: areaStyle(color),
    };
  }

  window.UI = window.UI || {};
  window.UI.ChartsPage = {
    name: "ChartsPage",
    template: `
      <div class="charts-page">
        <div class="panel" style="margin-bottom:12px;display:flex;align-items:center;gap:12px;padding:12px 16px">
          <span style="font-size:13px;color:#c7d2fe">实验选择</span>
          <select v-model="store.selectedImu" style="background:rgba(7,11,22,.9);color:var(--text);border:1px solid var(--line);border-radius:8px;padding:7px 10px">
            <option v-for="i in store.imus" :key="i" :value="i">{{ i }}</option>
          </select>
          <select v-model="store.selectedMode" style="background:rgba(7,11,22,.9);color:var(--text);border:1px solid var(--line);border-radius:8px;padding:7px 10px">
            <option value="ekf">松组合</option>
            <option value="ins">纯惯导</option>
          </select>
          <span style="flex:1"></span>
          <span style="font-size:11.5px;color:var(--text-dim)">数据：误差 CSV（1 Hz） · 拖动缩放查看细节</span>
        </div>

        <div class="chart-grid">
          <div class="chart-box panel">
            <div class="panel-head">位置误差（N / E / D）</div>
            <div ref="posEl" class="chart"></div>
          </div>
          <div class="chart-box panel">
            <div class="panel-head">速度误差（北 / 东 / 地）</div>
            <div ref="velEl" class="chart"></div>
          </div>
          <div class="chart-box panel">
            <div class="panel-head">姿态误差（横滚 / 俯仰 / 航向）</div>
            <div ref="attEl" class="chart"></div>
          </div>
          <div class="chart-box wide panel">
            <div class="panel-head">算法仿真可视化 · 速度与高程剖面（当前实验）</div>
            <div ref="profileEl" class="chart"></div>
          </div>
          <div class="chart-box wide panel">
            <div class="panel-head">IMU 横向对比 · 组合水平 RMS（米） vs 纯惯导漂移（千米）</div>
            <div ref="cmpEl" class="chart"></div>
          </div>
        </div>
      </div>`,
    setup() {
      const store = window.useNavStore();
      const posEl = ref(null), velEl = ref(null), attEl = ref(null);
      const profileEl = ref(null), cmpEl = ref(null);
      const charts = {};
      let onResize = null;

      function initChart(el, name) {
        if (!el.value) return null;
        charts[name] = echarts.getInstanceByDom(el.value) || echarts.init(el.value);
        return charts[name];
      }

      function makeLineOption(series, unit, zoom = true) {
        const opt = {
          backgroundColor: "transparent",
          animationDuration: 500,
          grid: { left: 46, right: 16, top: 34, bottom: zoom ? 46 : 26 },
          legend: {
            top: 4, textStyle: { color: "#94a3b8", fontSize: 10.5 },
            itemWidth: 14, itemHeight: 3,
          },
          tooltip: { trigger: "axis", backgroundColor: "rgba(10,15,30,0.92)", borderColor: "rgba(148,163,184,0.25)", textStyle: { color: "#e2e8f0", fontSize: 11.5 } },
          xAxis: { type: "category", ...AXIS, axisLabel: { color: "#94a3b8", fontSize: 10.5, formatter: (v) => String(Math.floor(v / 60)).padStart(2, "0") + ":" + String(Math.floor(v % 60)).padStart(2, "0") } },
          yAxis: { type: "value", ...AXIS, name: unit, nameTextStyle: { color: "#94a3b8", fontSize: 10.5 } },
          series,
        };
        if (zoom) {
          opt.dataZoom = [
            { type: "inside", xAxisIndex: 0 },
            { type: "slider", xAxisIndex: 0, height: 16, bottom: 6, borderColor: "rgba(148,163,184,0.2)", backgroundColor: "rgba(148,163,184,0.05)", fillerColor: "rgba(99,102,241,0.18)", handleStyle: { color: "#818cf8" }, textStyle: { color: "#64748b", fontSize: 9.5 } },
          ];
        }
        return opt;
      }

      async function refresh() {
        const key = store.key;
        const err = await store.loadErrors(key);
        if (!err || !err.t || !err.t.length) return;
        const t0 = err.t[0];
        const t = err.t.map((x) => x - t0);

        initChart(posEl, "pos")?.setOption(
          makeLineOption([
            lineSeries("dN", err.dN, C.cyan),
            lineSeries("dE", err.dE, C.violet),
            lineSeries("dD", err.dD, C.amber),
          ].map((s) => ({ ...s, data: s.data.map((v, i) => [t[i], v]) })), "m")
        );
        initChart(velEl, "vel")?.setOption(
          makeLineOption([
            lineSeries("dVn", err.dVn, C.cyan),
            lineSeries("dVe", err.dVe, C.violet),
            lineSeries("dVd", err.dVd, C.amber),
          ].map((s) => ({ ...s, data: s.data.map((v, i) => [t[i], v]) })), "m/s")
        );
        initChart(attEl, "att")?.setOption(
          makeLineOption([
            lineSeries("Roll", err.dRoll, C.rose),
            lineSeries("Pitch", err.dPitch, C.green),
            lineSeries("Yaw", err.dYaw, C.blue),
          ].map((s) => ({ ...s, data: s.data.map((v, i) => [t[i], v]) })), "deg")
        );

        const traj = await store.loadTrajectory(key);
        if (traj && traj.t) {
          const tt = traj.t.map((x) => x - t0);
          const opt = {
            backgroundColor: "transparent",
            grid: { left: 46, right: 46, top: 34, bottom: 46 },
            legend: { top: 4, textStyle: { color: "#94a3b8", fontSize: 10.5 } },
            tooltip: { trigger: "axis", backgroundColor: "rgba(10,15,30,0.92)", borderColor: "rgba(148,163,184,0.25)", textStyle: { color: "#e2e8f0", fontSize: 11.5 } },
            xAxis: { type: "category", ...AXIS, axisLabel: { color: "#94a3b8", fontSize: 10.5, formatter: (v) => String(Math.floor(v / 60)).padStart(2, "0") + ":" + String(Math.floor(v % 60)).padStart(2, "0") } },
            yAxis: [
              { type: "value", ...AXIS, name: "速度 m/s", nameTextStyle: { color: "#94a3b8", fontSize: 10.5 } },
              { type: "value", ...AXIS, name: "高程 m", nameTextStyle: { color: "#94a3b8", fontSize: 10.5 } },
            ],
            dataZoom: [
              { type: "inside", xAxisIndex: 0 },
              { type: "slider", xAxisIndex: 0, height: 16, bottom: 6, borderColor: "rgba(148,163,184,0.2)", backgroundColor: "rgba(148,163,184,0.05)", fillerColor: "rgba(99,102,241,0.18)", handleStyle: { color: "#818cf8" }, textStyle: { color: "#64748b", fontSize: 9.5 } },
            ],
            series: [
              { name: "vE", type: "line", smooth: true, showSymbol: false, lineStyle: { width: 2.5, color: C.violet }, itemStyle: { color: C.violet }, areaStyle: areaStyle(C.violet), data: traj.ve.map((v, i) => [tt[i], v]) },
              { name: "vN", type: "line", smooth: true, showSymbol: false, lineStyle: { width: 2.5, color: C.cyan }, itemStyle: { color: C.cyan }, areaStyle: areaStyle(C.cyan), data: traj.vn.map((v, i) => [tt[i], v]) },
              { name: "高程", type: "line", yAxisIndex: 1, smooth: true, showSymbol: false, lineStyle: { width: 2, color: C.amber }, itemStyle: { color: C.amber }, data: traj.h.map((v, i) => [tt[i], v]) },
            ],
          };
          initChart(profileEl, "profile")?.setOption(opt);
        }

        const rows = store.summary;
        const imus = store.imus;
        const val = (i, mode) => {
          const r = rows.find((x) => x.imu === i && x.mode === mode);
          return r && isFinite(r.pos_hor_rms_m) ? r.pos_hor_rms_m : null;
        };
        const ekf = imus.map((i) => val(i, "ekf"));
        const ins = imus.map((i) => {
          const v = val(i, "ins");
          return v == null ? null : v / 1000;
        });
        const cmp = {
          backgroundColor: "transparent",
          grid: { left: 54, right: 54, top: 34, bottom: 26 },
          legend: { top: 4, textStyle: { color: "#94a3b8", fontSize: 10.5 } },
          tooltip: { trigger: "axis", backgroundColor: "rgba(10,15,30,0.92)", borderColor: "rgba(148,163,184,0.25)", textStyle: { color: "#e2e8f0", fontSize: 11.5 } },
          xAxis: { type: "category", data: imus, ...AXIS },
          yAxis: [
            { type: "value", name: "组合 RMS (m)", ...AXIS, nameTextStyle: { color: "#94a3b8", fontSize: 10.5 } },
            { type: "value", name: "纯惯导漂移 (km)", ...AXIS, nameTextStyle: { color: "#94a3b8", fontSize: 10.5 } },
          ],
          series: [
            {
              name: "松组合水平RMS", type: "bar", data: ekf, yAxisIndex: 0,
              itemStyle: { borderRadius: [5, 5, 0, 0], color: new echarts.graphic.LinearGradient(0, 0, 0, 1, [{ offset: 0, color: C.cyan }, { offset: 1, color: "#0e7490" }]) },
              label: { show: true, position: "top", color: "#a5f3fc", fontSize: 10.5, formatter: (p) => (p.value == null ? "" : p.value.toFixed(3)) },
            },
            {
              name: "纯惯导漂移", type: "bar", data: ins, yAxisIndex: 1,
              itemStyle: { borderRadius: [5, 5, 0, 0], color: new echarts.graphic.LinearGradient(0, 0, 0, 1, [{ offset: 0, color: C.rose }, { offset: 1, color: "#9f1239" }]) },
              label: { show: true, position: "top", color: "#fda4af", fontSize: 10.5, formatter: (p) => (p.value == null ? "" : p.value.toFixed(0)) },
            },
          ],
        };
        initChart(cmpEl, "cmp")?.setOption(cmp);
      }

      watch(() => store.key, refresh);
      // A completed run keeps the same IMU/mode key, so key alone does not
      // change.  dataVersion is incremented after fresh result CSVs arrive.
      watch(() => store.dataVersion, refresh);

      onMounted(() => {
        if (store.summary.length) refresh();
        else {
          const stop = watch(store.summary, () => { stop(); refresh(); });
        }
        onResize = () => Object.values(charts).forEach((c) => c && c.resize());
        window.addEventListener("resize", onResize);
      });

      onBeforeUnmount(() => {
        if (onResize) window.removeEventListener("resize", onResize);
        Object.values(charts).forEach((c) => c && c.dispose());
      });

      return { store, posEl, velEl, attEl, profileEl, cmpEl };
    },
  };
})();
