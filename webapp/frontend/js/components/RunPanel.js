(function () {
  const { ref } = Vue;

  window.UI = window.UI || {};
  window.UI.RunPanel = {
    name: "RunPanel",
    emits: ["close"],
    template: `
      <div class="modal-mask" @click.self="$emit('close')">
        <div class="modal panel">
          <div class="panel-head">运行解算实验</div>
          <div class="row">
            <label style="font-size:12.5px;color:var(--text-dim)">IMU</label>
            <select v-model="imu">
              <option value="all">全部（当前数据集）</option>
              <option v-for="i in store.imus" :key="i" :value="i">{{ i }}</option>
            </select>
          </div>
          <div class="row">
            <label style="font-size:12.5px;color:var(--text-dim)">模式</label>
            <select v-model="mode">
              <option value="both">纯惯导 + 组合</option>
              <option value="ins">纯惯导</option>
              <option value="ekf">松组合</option>
            </select>
          </div>
          <div class="row">
            <label style="font-size:12.5px;color:var(--text-dim)">GNSS 融合间隔</label>
            <input v-model.number="gnssIntervalS" type="number" min="0.1" max="3600" step="1" style="width:92px" />
            <span style="font-size:11.5px;color:var(--text-dim)">秒；仅控制 EKF 修正，不修改原始数据</span>
          </div>
          <div class="row" style="justify-content:space-between">
            <span style="font-size:11.5px;color:var(--text-dim)">解算在后台执行，完成后自动刷新</span>
            <button class="btn" :disabled="store.runBusy" @click="run">
              <span v-if="store.runBusy" class="spinner"></span>{{ store.runBusy ? "解算中…" : "开始解算" }}
            </button>
          </div>
          <pre class="log">{{ store.runLog || "尚未运行" }}</pre>
        </div>
      </div>`,
    setup() {
      const store = window.useNavStore();
      const imu = ref("all");
      const mode = ref("both");
      const gnssIntervalS = ref(1);
      const run = () => store.runExperiment(imu.value, mode.value, gnssIntervalS.value);
      return { store, imu, mode, gnssIntervalS, run };
    },
  };
})();
