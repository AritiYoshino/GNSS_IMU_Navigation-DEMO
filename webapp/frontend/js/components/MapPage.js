(function () {
  const { ref, computed, watch, onMounted, onBeforeUnmount } = Vue;

  // 各 IMU 轨迹配色（与图表页、GeoJSON 输出保持一致）
  const COLORS = {
    ICM20602: "#f43f5e",
    ADIS16460: "#34d399",
    ADIS16465: "#60a5fa",
    i300: "#fbbf24",
    "Leador-A15": "#22d3ee",
  };
  const TRUTH_COLOR = "#ffe066";
  const OVERVIEW_COLOR = "#cbd5e1";
  const GNSS_COLOR = "#7dd3fc";

  function colorFor(name) {
    return COLORS[name] || "#34d399";
  }

  window.UI = window.UI || {};
  window.UI.MapPage = {
    name: "MapPage",
    template: `
      <div class="map-page">
        <div ref="mapEl" class="map-canvas"></div>

        <div class="map-overlay top-left panel">
          <div class="panel-head">实验选择 · {{ store.selectedImu }} / {{ modeLabel }}</div>
          <div class="selector">
            <select v-model="store.selectedImu">
              <option v-for="i in store.imus" :key="i" :value="i">{{ i }}</option>
            </select>
            <select v-model="store.selectedMode">
              <option value="ekf">松组合</option>
              <option value="ins">纯惯导</option>
            </select>
          </div>
          <MetricCards :metrics="store.selectedMetrics" />
        </div>

        <div class="map-overlay top-right panel">
          <div class="panel-head">图层 · 三维视角</div>
          <div class="legend">
            <label class="legend-row" style="cursor:pointer">
              <input type="checkbox" v-model="showTruth" />
              <span class="swatch" style="background:#ffe066"></span>真值轨迹
            </label>
            <label class="legend-row" style="cursor:pointer">
              <input type="checkbox" v-model="showOverview" />
              <span class="swatch" style="background:#cbd5e1"></span>其余组合轨迹
            </label>
            <div class="legend-row active">
              <span class="swatch" :style="{background: COLORS[store.selectedImu], color: COLORS[store.selectedImu]}"></span>当前轨迹
            </div>
            <label class="legend-row" style="cursor:pointer">
              <input type="checkbox" v-model="showGnss" />
              <span class="swatch" style="background:#7dd3fc"></span>GNSS 定位点
            </label>
            <label class="legend-row" style="cursor:pointer">
              <input type="checkbox" v-model="showLabels" />
              <span class="swatch" style="background:#e2e8f0"></span>地名标注
            </label>
            <label class="legend-row" style="cursor:pointer">
              <input type="checkbox" v-model="follow" />
              <span class="swatch" style="background:#818cf8"></span>跟随当前位置
            </label>
          </div>
          <div class="map-tip">左键平移 · 滚轮缩放 · Ctrl+左键旋转视角<br/>高程按椭球面绘制（未加载地形）</div>
        </div>

        <div class="map-overlay bottom panel">
          <TimeSlider
            v-model="store.time"
            :duration="store.duration"
            :playing="store.playing"
            :speed="store.speed"
            @toggle-play="store.playing = !store.playing"
            @update:speed="store.speed = $event"
          />
        </div>

        <div v-if="store.loadError" class="map-overlay panel"
             style="left:50%;top:18px;transform:translateX(-50%);padding:10px 16px;color:var(--rose);font-size:12.5px">
          后端未连接：{{ store.loadError }}（请运行 webapp/backend/server.py）
        </div>
      </div>`,
    setup() {
      const store = window.useNavStore();
      const mapEl = ref(null);
      const showTruth = ref(true);
      const showOverview = ref(true);
      const showGnss = ref(true);
      const showLabels = ref(true);
      const follow = ref(false);

      let viewer = null;
      let labelLayer = null;
      let gnssCollection = null;
      let gnssItems = [];
      let gnssIndex = -1;
      let truthEntity = null;
      let truthMarkerEntity = null;
      let trackEntity = null;
      let traveledEntity = null;
      let headingEntity = null;
      let markerEntity = null;
      let overviewEntities = [];
      let trackFullPos = [];
      let lastTraj = null;
      let lastTruth = null;
      let playTimer = 0;
      let updateQueued = false;

      const modeLabel = computed(() =>
        store.selectedMode === "ekf" ? "松组合" : "纯惯导"
      );
      const hasData = computed(
        () => (store.trajectories[store.key] || {}).lat?.length > 0
      );

      // 把 {lat,lon,h} 数组（度/米）转换为 Cesium 世界坐标序列。
      function toPositions(data) {
        const out = [];
        for (let i = 0; i < data.lat.length; i++) {
          out.push(
            Cesium.Cartesian3.fromDegrees(data.lon[i], data.lat[i], data.h[i] || 0)
          );
        }
        return out;
      }

      // 二分查找时刻 t 对应的样本，并在相邻两点间做线性插值（回放更平滑）。
      function sampleTrajectory(data, time) {
        const n = data.t.length;
        if (!n) return null;
        if (time <= data.t[0]) {
          return { t: time, lat: data.lat[0], lon: data.lon[0], h: data.h[0] };
        }
        if (time >= data.t[n - 1]) {
          return { t: time, lat: data.lat[n - 1], lon: data.lon[n - 1], h: data.h[n - 1] };
        }
        let lo = 0, hi = n - 1;
        while (lo + 1 < hi) {
          const mid = (lo + hi) >> 1;
          if (data.t[mid] <= time) lo = mid;
          else hi = mid;
        }
        const k = (time - data.t[lo]) / (data.t[hi] - data.t[lo]);
        return {
          t: time,
          lat: data.lat[lo] + (data.lat[hi] - data.lat[lo]) * k,
          lon: data.lon[lo] + (data.lon[hi] - data.lon[lo]) * k,
          h: data.h[lo] + (data.h[hi] - data.h[lo]) * k,
        };
      }

      function targetTime() {
        return lastTraj && lastTraj.t.length ? lastTraj.t[0] + store.time : 0;
      }

      // 把相机飞到轨迹的包围球上方，俯视约 40°。
      function fitToPositions(positions) {
        if (!positions.length) return;
        const bs = Cesium.BoundingSphere.fromPoints(positions);
        viewer.camera.flyToBoundingSphere(bs, {
          duration: 1.8,
          offset: new Cesium.HeadingPitchRange(
            0,
            Cesium.Math.toRadians(-40),
            Math.max(bs.radius * 1.6, 120)
          ),
        });
      }

      // 时间轴驱动的逐帧刷新：已行驶段、当前位置、航向、真值点、GNSS 点、跟随相机。
      function updateTrack() {
        updateQueued = false;
        if (!viewer || viewer.isDestroyed()) return;
        if (!lastTraj || !lastTraj.t.length) {
          if (markerEntity) markerEntity.show = false;
          if (headingEntity) headingEntity.show = false;
          if (traveledEntity) {
            traveledEntity.show = false;
            traveledEntity.polyline.positions = [];
          }
          return;
        }

        const t = targetTime();
        const cur = sampleTrajectory(lastTraj, t);
        const curPos = Cesium.Cartesian3.fromDegrees(cur.lon, cur.lat, cur.h);

        // 已行驶段：从起点到当前时刻
        const seg = [];
        for (let i = 0; i < lastTraj.t.length && lastTraj.t[i] <= t + 1e-9; i++) {
          seg.push(trackFullPos[i]);
        }
        if (seg.length === 1) seg.push(trackFullPos[0]); // 单点也能渲染
        traveledEntity.show = true;
        traveledEntity.polyline.positions = seg;

        // 当前位置点 + 时间/速度标签
        markerEntity.position = curPos;
        markerEntity.show = true;
        const idx = Math.min(
          Math.max(0, Math.floor(store.time)),
          lastTraj.t.length - 1
        );
        const speed = Math.hypot(lastTraj.vn[idx] || 0, lastTraj.ve[idx] || 0);
        const mm = String(Math.floor(store.time / 60)).padStart(2, "0");
        const ss = String(Math.floor(store.time % 60)).padStart(2, "0");
        markerEntity.label.text =
          mm + ":" + ss +
          "  " + speed.toFixed(1) + " m/s" +
          "  H " + cur.h.toFixed(1) + " m";

        // 航向短线：指向几秒后的轨迹方向
        const ahead = sampleTrajectory(lastTraj, t + 5);
        const aheadPos = Cesium.Cartesian3.fromDegrees(ahead.lon, ahead.lat, ahead.h);
        const dir = Cesium.Cartesian3.subtract(
          aheadPos, curPos, new Cesium.Cartesian3()
        );
        if (Cesium.Cartesian3.magnitude(dir) > 1e-6) {
          Cesium.Cartesian3.normalize(dir, dir);
          const end = Cesium.Cartesian3.add(
            curPos,
            Cesium.Cartesian3.multiplyByScalar(dir, 45, new Cesium.Cartesian3()),
            new Cesium.Cartesian3()
          );
          headingEntity.polyline.positions = [curPos, end];
          headingEntity.show = true;
        } else {
          headingEntity.show = false;
        }

        // 真值参考点
        if (lastTruth && lastTruth.t.length) {
          const tr = sampleTrajectory(lastTruth, t);
          truthMarkerEntity.position = Cesium.Cartesian3.fromDegrees(
            tr.lon, tr.lat, tr.h
          );
          truthMarkerEntity.show = showTruth.value;
        } else {
          truthMarkerEntity.show = false;
        }

        // GNSS 点随回放时间逐点点亮 / 熄灭
        while (
          gnssIndex + 1 < gnssItems.length &&
          gnssItems[gnssIndex + 1].time <= t + 1e-9
        ) {
          gnssItems[++gnssIndex].primitive.show = true;
        }
        while (gnssIndex >= 0 && gnssItems[gnssIndex].time > t + 1e-9) {
          gnssItems[gnssIndex].primitive.show = false;
          gnssIndex--;
        }

        if (follow.value) {
          viewer.camera.lookAt(
            curPos,
            new Cesium.HeadingPitchRange(0, Cesium.Math.toRadians(-35), 300)
          );
        }
      }

      function queueTrackUpdate() {
        if (updateQueued) return;
        updateQueued = true;
        requestAnimationFrame(updateTrack);
      }

      // 重建 GNSS 点集合（切换数据集时调用）。
      function buildGnss() {
        if (gnssCollection) gnssCollection.removeAll();
        gnssItems = [];
        gnssIndex = -1;
        const g = store.gnss;
        if (!g || !g.lat || !g.lat.length) return;
        for (let i = 0; i < g.lat.length; i++) {
          const primitive = gnssCollection.add({
            position: Cesium.Cartesian3.fromDegrees(g.lon[i], g.lat[i], g.h[i]),
            color: Cesium.Color.fromCssColorString(GNSS_COLOR),
            pixelSize: 5,
            outlineColor: Cesium.Color.fromCssColorString("#0369a1"),
            outlineWidth: 1,
            show: false,
            disableDepthTestDistance: Number.POSITIVE_INFINITY,
          });
          gnssItems.push({ time: g.t[i], primitive });
        }
        gnssCollection.show = showGnss.value;
      }

      // 重建当前轨迹 + 其余 IMU 的概览轨迹。
      async function rebuildTracks() {
        if (!store.selectedImu) return;
        await store.loadTrajectory(store.key);
        const others = store.imus.filter((i) => i !== store.selectedImu);
        await Promise.all(others.map((i) => store.loadTrajectory(i + "_ekf")));

        lastTraj = store.trajectories[store.key] || null;
        if (lastTraj && lastTraj.lat && lastTraj.lat.length) {
          trackFullPos = toPositions(lastTraj);
          trackEntity.polyline.positions = trackFullPos;
          trackEntity.polyline.material = new Cesium.ColorMaterialProperty(
            Cesium.Color.fromCssColorString(colorFor(store.selectedImu))
          );
          trackEntity.show = true;
          traveledEntity.polyline.material = new Cesium.ColorMaterialProperty(
            Cesium.Color.fromCssColorString(colorFor(store.selectedImu))
          );
          markerEntity.point.color = Cesium.Color.fromCssColorString(
            colorFor(store.selectedImu)
          );
        } else {
          trackEntity.show = false;
          trackFullPos = [];
        }

        for (const e of overviewEntities) viewer.entities.remove(e);
        overviewEntities = [];
        for (const i of others) {
          const d = store.trajectories[i + "_ekf"];
          if (!d || !d.lat || !d.lat.length) continue;
          overviewEntities.push(
            viewer.entities.add({
              name: i + " 概览",
              polyline: {
                positions: toPositions(d),
                width: 2,
                material: new Cesium.ColorMaterialProperty(
                  Cesium.Color.fromCssColorString(OVERVIEW_COLOR).withAlpha(0.45)
                ),
              },
              show: showOverview.value,
            })
          );
        }
        updateTrack();
      }

      // 全量刷新：首次加载 + 切换数据集后。
      async function rebuildAll() {
        if (!viewer) return;
        lastTruth = store.truthData;
        if (lastTruth && lastTruth.lat && lastTruth.lat.length) {
          truthEntity.polyline.positions = toPositions(lastTruth);
          truthEntity.show = showTruth.value;
        } else {
          truthEntity.show = false;
        }
        buildGnss();
        await rebuildTracks();

        const fitPositions = [];
        if (lastTruth && lastTruth.lat && lastTruth.lat.length) {
          fitPositions.push(...toPositions(lastTruth));
        } else {
          fitPositions.push(...trackFullPos);
        }
        if (fitPositions.length) fitToPositions(fitPositions);
      }

      watch(() => store.time, queueTrackUpdate);
      watch(() => store.dataVersion, rebuildAll);
      watch(
        () => [store.selectedImu, store.selectedMode],
        async () => {
          if (!store.selectedImu || !viewer) return;
          await rebuildTracks();
        }
      );
      watch(() => store.playing, (playing) => {
        clearInterval(playTimer);
        if (playing) {
          playTimer = setInterval(() => {
            store.time = Math.min(store.time + store.speed * 0.1, store.duration);
            if (store.time >= store.duration) store.playing = false;
          }, 100);
        }
      });
      watch(showTruth, (v) => {
        if (truthEntity) truthEntity.show = v;
        if (truthMarkerEntity && !v) truthMarkerEntity.show = false;
      });
      watch(showOverview, (v) => overviewEntities.forEach((e) => (e.show = v)));
      watch(showGnss, (v) => {
        if (gnssCollection) gnssCollection.show = v;
      });
      watch(showLabels, (v) => {
        if (labelLayer) labelLayer.show = v;
      });
      watch(follow, (v) => {
        if (v) updateTrack();
      });

      // 用户在画布上操作相机时，自动退出“跟随”模式。
      function onCanvasPointerDown() {
        if (follow.value) follow.value = false;
      }

      onMounted(async () => {
        viewer = new Cesium.Viewer(mapEl.value, {
          animation: false,
          baseLayerPicker: false,
          fullscreenButton: false,
          geocoder: false,
          homeButton: false,
          infoBox: false,
          navigationHelpButton: false,
          sceneModePicker: false,
          selectionIndicator: false,
          timeline: false,
          baseLayer: false,           // 不请求 Ion 默认底图
          requestRenderMode: true,    // 按需渲染，降低空闲负载
          maximumRenderTimeChange: Infinity,
        });
        Cesium.Ion.defaultAccessToken = "";
        viewer.scene.globe.baseColor = Cesium.Color.fromCssColorString("#0b1220");
        viewer.scene.globe.enableLighting = false;

        // 底图：Esri 卫星影像 + 地名标注（与旧 2D 底图一致，无需 token）
        viewer.imageryLayers.addImageryProvider(
          new Cesium.UrlTemplateImageryProvider({
            url: "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}",
            maximumLevel: 19,
            credit: "Imagery © Esri, Maxar, Earthstar Geographics",
          })
        );
        labelLayer = viewer.imageryLayers.addImageryProvider(
          new Cesium.UrlTemplateImageryProvider({
            url: "https://server.arcgisonline.com/ArcGIS/rest/services/Reference/World_Boundaries_and_Places/MapServer/tile/{z}/{y}/{x}",
            maximumLevel: 19,
            credit: "Reference © Esri",
          })
        );

        // 初始视角：武汉附近，等数据加载后再自动飞到轨迹包围盒。
        viewer.camera.setView({
          destination: Cesium.Cartesian3.fromDegrees(114.47, 30.4587, 20000),
        });

        truthEntity = viewer.entities.add({
          name: "真值轨迹",
          polyline: {
            positions: [],
            width: 3.5,
            material: new Cesium.PolylineDashMaterialProperty({
              color: Cesium.Color.fromCssColorString(TRUTH_COLOR),
              dashLength: 16,
            }),
          },
          show: false,
        });
        truthMarkerEntity = viewer.entities.add({
          name: "真值当前位置",
          position: Cesium.Cartesian3.fromDegrees(0, 0, 0),
          point: {
            pixelSize: 8,
            color: Cesium.Color.fromCssColorString(TRUTH_COLOR),
            outlineColor: Cesium.Color.fromCssColorString("#000000"),
            outlineWidth: 1,
            disableDepthTestDistance: Number.POSITIVE_INFINITY,
          },
          show: false,
        });
        trackEntity = viewer.entities.add({
          name: "当前轨迹",
          polyline: {
            positions: [],
            width: 4,
            material: new Cesium.ColorMaterialProperty(
              Cesium.Color.fromCssColorString(colorFor(store.selectedImu)).withAlpha(0.38)
            ),
          },
          show: false,
        });
        traveledEntity = viewer.entities.add({
          name: "已行驶轨迹",
          polyline: {
            positions: [],
            width: 7,
            material: new Cesium.ColorMaterialProperty(
              Cesium.Color.fromCssColorString(colorFor(store.selectedImu))
            ),
          },
          show: true,
        });
        headingEntity = viewer.entities.add({
          name: "航向",
          polyline: {
            positions: [],
            width: 3,
            material: new Cesium.ColorMaterialProperty(
              Cesium.Color.fromCssColorString("#ffffff").withAlpha(0.85)
            ),
          },
          show: false,
        });
        markerEntity = viewer.entities.add({
          name: "当前位置",
          position: Cesium.Cartesian3.fromDegrees(0, 0, 0),
          point: {
            pixelSize: 10,
            color: Cesium.Color.fromCssColorString(colorFor(store.selectedImu)),
            outlineColor: Cesium.Color.WHITE,
            outlineWidth: 2,
            disableDepthTestDistance: Number.POSITIVE_INFINITY,
          },
          label: {
            text: "",
            font: "12px 'Segoe UI', 'Microsoft YaHei', sans-serif",
            fillColor: Cesium.Color.WHITE,
            showBackground: true,
            backgroundColor: Cesium.Color.fromCssColorString("#070b16").withAlpha(0.82),
            backgroundPadding: new Cesium.Cartesian2(7, 4),
            pixelOffset: new Cesium.Cartesian2(0, -30),
            disableDepthTestDistance: Number.POSITIVE_INFINITY,
          },
          show: false,
        });
        gnssCollection = viewer.scene.primitives.add(
          new Cesium.PointPrimitiveCollection()
        );

        mapEl.value.addEventListener("pointerdown", onCanvasPointerDown);

        // 若数据已就绪（例如从图表页切回来），立即渲染；否则等 loadAll 完成触发。
        if (store.dataVersion) await rebuildAll();
      });

      onBeforeUnmount(() => {
        clearInterval(playTimer);
        if (mapEl.value) {
          mapEl.value.removeEventListener("pointerdown", onCanvasPointerDown);
        }
        if (viewer && !viewer.isDestroyed()) viewer.destroy();
        viewer = null;
      });

      return {
        store, mapEl, COLORS, modeLabel, hasData,
        showTruth, showOverview, showGnss, showLabels, follow,
      };
    },
  };
})();
