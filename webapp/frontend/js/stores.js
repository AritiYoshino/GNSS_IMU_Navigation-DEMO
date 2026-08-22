(function () {
  const { defineStore } = Pinia;

  window.useNavStore = defineStore("nav", {
    state: () => ({
      summary: [],
      datasets: [],          // [{id, label}]
      selectedDataset: "kf_data",
      imus: [],              // 当前数据集的 IMU 列表
      imuInfo: {},
      selectedImu: "",
      selectedMode: "ekf",
      time: 0,               // 相对时间（秒）
      duration: 3414,
      playing: false,
      speed: 1,
      trajectories: {},      // key -> {t,lat,lon,...}
      errors: {},            // key -> {t,dN,...}
      gnss: null,
      truthData: null,       // 真值轨迹（含高程）：{t,lat,lon,h,vn,ve,...}
      truth: null,           // geojson feature
      loading: false,
      runBusy: false,
      runLog: "",
      loadError: "",
      dataVersion: 0,        // loadAll 完成后自增，供组件响应数据集切换
    }),
    getters: {
      key: (s) => `${s.selectedImu}_${s.selectedMode}`,
      timeIndex: (s) => Math.max(0, Math.min(Math.floor(s.time), s.duration)),
      selectedMetrics: (s) =>
        s.summary.find((r) => r.imu === s.selectedImu && r.mode === s.selectedMode) || null,
      metricsFor: (s) => (imu, mode) =>
        s.summary.find((r) => r.imu === imu && r.mode === mode) || null,
    },
    actions: {
      async loadAll() {
        this.loading = true;
        this.loadError = "";
        try {
          const [ds, summary, gnss, truth, geojson, experiments] = await Promise.all([
            Api.datasets(),
            Api.summary(this.selectedDataset),
            Api.gnss(this.selectedDataset),
            Api.truth(this.selectedDataset),
            Api.trajectories(this.selectedDataset),
            Api.experiments(this.selectedDataset),
          ]);
          this.datasets = ds.datasets || [];
          this.summary = summary;
          this.imus = experiments.imus || [];
          this.imuInfo = experiments.imu_info || {};
          if (!this.selectedImu || !this.imus.includes(this.selectedImu)) {
            this.selectedImu = this.imus[0] || "";
          }
          this.gnss = gnss;
          this.truthData = truth;
          if (gnss.t && gnss.t.length > 1) {
            this.duration = Math.round(gnss.t[gnss.t.length - 1] - gnss.t[0]);
          }
          this.truth =
            (geojson.features || []).find(
              (f) => f.properties && f.properties.name === "truth"
            ) || null;
          this.dataVersion++;
        } catch (err) {
          this.loadError = String(err);
        } finally {
          this.loading = false;
        }
      },
      async selectDataset(id) {
        if (id === this.selectedDataset) return;
        this.selectedDataset = id;
        this.selectedImu = "";
        this.time = 0;
        this.trajectories = {};
        this.errors = {};
        this.truth = null;
        this.truthData = null;
        await this.loadAll();
      },
      async loadTrajectory(key, force) {
        if (!force && this.trajectories[key]) return this.trajectories[key];
        const [imu, mode] = key.split("_");
        const data = await Api.trajectory(this.selectedDataset, imu, mode);
        this.trajectories[key] = data;
        return data;
      },
      async loadErrors(key, force) {
        if (!force && this.errors[key]) return this.errors[key];
        const [imu, mode] = key.split("_");
        const data = await Api.errors(this.selectedDataset, imu, mode);
        this.errors[key] = data;
        return data;
      },
      async runExperiment(imu, mode, gnssIntervalS) {
        this.runBusy = true;
        this.runLog = `正在运行 navsim [${this.selectedDataset} / ${imu} / ${mode}] …\n`;
        try {
          const res = await Api.run(this.selectedDataset, imu, mode, gnssIntervalS);
          if (res.ok) {
            this.runLog += "解算完成 ✔\n\n" + res.stdout;
            this.trajectories = {};
            this.errors = {};
            // Clear cached CSV data before components receive dataVersion.
            // Otherwise a map/chart can rebuild from an earlier run.
            await this.loadAll();
            await Promise.all([
              this.loadTrajectory(this.key, true),
              this.loadErrors(this.key, true),
            ]);
            this.dataVersion++;
          } else {
            this.runLog += "解算失败 ✘\n" + (res.error || "") + "\n" + (res.stderr || "");
          }
        } catch (err) {
          this.runLog += "请求失败：" + String(err);
        } finally {
          this.runBusy = false;
        }
      },
    },
  });
})();
