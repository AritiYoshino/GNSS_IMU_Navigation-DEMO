(function () {
  const { computed } = Vue;

  function hms(sec) {
    sec = Math.max(0, Math.round(sec));
    const m = Math.floor(sec / 60);
    const s = sec % 60;
    return String(m).padStart(2, "0") + ":" + String(s).padStart(2, "0");
  }

  window.UI = window.UI || {};
  window.UI.TimeSlider = {
    name: "TimeSlider",
    props: {
      modelValue: Number,
      duration: Number,
      playing: Boolean,
      speed: Number,
    },
    emits: ["update:modelValue", "toggle-play", "update:speed"],
    template: `
      <div class="time-control">
        <div class="time-row">
          <button class="play-btn" @click="$emit('toggle-play')" :title="playing ? '暂停' : '播放'">
            {{ playing ? "❚❚" : "▶" }}
          </button>
          <div class="time-readout">{{ readout }}</div>
          <div class="time-track">
            <input class="time-range" type="range" min="0" :max="duration" step="1"
                   :value="modelValue"
                   @input="$emit('update:modelValue', Number($event.target.value))" />
          </div>
          <select :value="speed" @change="$emit('update:speed', Number($event.target.value))">
            <option :value="0.5">0.5×</option>
            <option :value="1">1×</option>
            <option :value="2">2×</option>
            <option :value="4">4×</option>
          </select>
        </div>
        <div class="time-tip">
          <span>00:00</span>
          <span>总时长 {{ hms(duration) }}</span>
          <span>{{ hms(duration) }}</span>
        </div>
      </div>`,
    setup(props) {
      return {
        hms,
        readout: computed(() => hms(props.modelValue)),
      };
    },
  };
})();
