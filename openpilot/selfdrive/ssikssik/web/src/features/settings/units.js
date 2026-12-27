// Conversion is confined to the editor. Profiles, history and API values stay raw.
export const DISPLAY_UNITS = Object.freeze({
  raw: "", speedKph: "km/h", speedSelected: "km/h", distanceCm: "cm", distanceM: "m",
  timeSec: "s", timeMs: "ms", timeMin: "min", clockTime: "", percent: "%", degree: "°", acceleration: "m/s²",
});

export function isMetricValue(value) {
  return value == null || ![false, 0, "0", "false", "False"].includes(value);
}

export function settingUnits(item = {}, metric = true, language = "en") {
  const type = item.display_unit || item.displayUnit || "raw";
  if (type === "clockTime") {
    // Store minutes since midnight. The stepper uses raw minutes and the editor uses HH:mm.
    const number = (value) => {
      const minute = Number(value);
      if (!Number.isInteger(minute) || minute < 0 || minute >= 1440) return String(value);
      return [Math.floor(minute / 60), minute % 60].map((v) => String(v).padStart(2, "0")).join(":");
    };
    const toRaw = (value) => {
      if (typeof value === "number") return value;
      const match = /^([01]?\d|2[0-3]):([0-5]\d)$/.exec(String(value).trim());
      return match ? Number(match[1]) * 60 + Number(match[2]) : NaN;
    };
    return Object.freeze({ unit: "", scale: 1, step: 1, toDisplay: Number, toRaw, number, format: number, inputType: "time" });
  }
  let unit = DISPLAY_UNITS[type] || "";
  // Fixed-point settings store integers. A raw increment of 1 is one last-place digit.
  const decimals = item.display_decimals || 0;
  const quantum = 1 / (10 ** decimals);
  let scale = quantum;
  if (item.display_decimals != null && type === "timeSec") unit = ({ ko: "초", zh: "秒" })[language] || unit;
  let precision = 4;
  if (!metric) {
    if (type === "speedKph") { unit = "mph"; scale = 1 / 1.609344; precision = 2; }
    if (type === "speedSelected") unit = "mph"; // Already interpreted in the selected speed unit by cruise.py.
    if (type === "distanceCm") { unit = "ft"; scale = 1 / 30.48; }
    if (type === "distanceM") {
      const miles = Math.max(Math.abs(Number(item.min)), Math.abs(Number(item.max))) * quantum >= 1609.344;
      unit = miles ? "mi" : "ft";
      scale = quantum / (miles ? 1609.344 : 0.3048);
      precision = miles ? 5 : 3;
    }
  }
  const sentinel = (value) => (item.unit_sentinels || []).includes(Number(value));
  const toDisplay = (value) => sentinel(value) ? Number(value) : Number(value) * scale;
  const toRaw = (value) => sentinel(value) ? Number(value) : Number(value) / scale;
  const fixed = decimals > 0 && scale === quantum;
  const number = (value) => {
    if (sentinel(value) || scale === 1) return String(value);
    if (fixed) return toDisplay(value).toFixed(decimals);
    return String(Number(toDisplay(value).toFixed(precision)));
  };
  return Object.freeze({
    unit, scale, toDisplay, toRaw, number,
    step: fixed ? quantum : unit === "mi" ? 0.01 : 1,
    stepNumber: (value) => fixed ? number(value) : String(value),
    format: (value) => sentinel(value) ? String(value) : `${number(value)}${unit}`,
  });
}
