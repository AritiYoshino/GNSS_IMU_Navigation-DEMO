(function () {
  async function get(path) {
    const res = await fetch(path);
    if (!res.ok) throw new Error(`${path} -> HTTP ${res.status}`);
    return res.json();
  }

  const enc = encodeURIComponent;

  window.Api = {
    get,
    datasets: () => get("/api/datasets"),
    summary: (ds) => get(`/api/summary?dataset=${enc(ds)}`),
    experiments: (ds) => get(`/api/experiments?dataset=${enc(ds)}`),
    trajectories: (ds) => get(`/api/trajectories?dataset=${enc(ds)}`),
    trajectory: (ds, imu, mode) =>
      get(`/api/trajectory?dataset=${enc(ds)}&imu=${enc(imu)}&mode=${enc(mode)}`),
    errors: (ds, imu, mode) =>
      get(`/api/errors?dataset=${enc(ds)}&imu=${enc(imu)}&mode=${enc(mode)}`),
    gnss: (ds) => get(`/api/gnss?dataset=${enc(ds)}`),
    truth: (ds) => get(`/api/truth?dataset=${enc(ds)}`),
    status: (ds) => get(`/api/status?dataset=${enc(ds)}`),
    async run(ds, imu, mode, gnssIntervalS) {
      const res = await fetch("/api/run", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ dataset: ds, imu, mode, gnss_interval_s: gnssIntervalS }),
      });
      return res.json();
    },
  };
})();
