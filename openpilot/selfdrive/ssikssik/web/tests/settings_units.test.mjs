import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";
import { settingUnits, isMetricValue } from "../src/features/settings/units.js";

const page = readFileSync(new URL("../js/pages/setting.js", import.meta.url), "utf8");
const catalog = JSON.parse(readFileSync(new URL("../../../ssikssik_settings.json", import.meta.url), "utf8"));
const item = (name) => catalog.params.find((p) => p.name === name);
function fn(name, indent = "") {
  const start = page.search(new RegExp(`^${indent}(?:async )?function ${name}\\(`, "m"));
  assert.ok(start >= 0, name);
  return page.slice(start, page.indexOf(`\n${indent}}`, start) + indent.length + 2);
}

test("binary settings show localized switch states or named choices everywhere", () => {
  const context = vm.createContext({
    findSettingItemByName: name => ({ item: item(name) }),
    getUIText: (key, fallback) => ({ setting_toggle_on: "ON_LABEL", setting_toggle_off: "OFF_LABEL" })[key] ?? fallback,
    SETTING_CONTROL_KINDS: ["toggle", "segmented", "select", "slider"],
  });
  for (const name of ["getSettingControlConfig", "normalizeSettingCompareValue", "getDeclaredSettingOptionLabel",
    "formatSettingDisplayValue", "formatSettingRowValue", "formatSettingRangeMeta", "getSettingOptionLabel", "formatSettingPopularValue"]) {
    vm.runInContext(fn(name), context);
  }
  const modes = new Set(["CancelButtonMode", "CanfdBlinkerKickMode", "DriverMonitoringMode", "CanfdHDA2",
    "ClusterHudPanelLayout", "CarrotUiRenderer", "ClusterHudBrightnessSource"]);
  for (const p of catalog.params.filter(p => p.min === 0 && p.max === 1)) {
    const kind = context.getSettingControlConfig(p).kind;
    assert.equal(kind, modes.has(p.name) ? "select" : "toggle", p.name);
    for (const lang of ["ko", "en", "zh"]) {
      context.LANG = lang;
      const labels = kind === "toggle" ? ["OFF_LABEL", "ON_LABEL"] : p.options[lang];
      for (const value of [0, 1]) {
        assert.ok(labels[value] && !/^[01]$/.test(labels[value]), p.name);
        assert.equal(context.formatSettingRowValue(p, value), labels[value], p.name);
        assert.equal(context.formatSettingDisplayValue({ name: p.name }, String(value)), labels[value], p.name);
        assert.equal(context.formatSettingPopularValue(p, Boolean(value)), labels[value], p.name);
      }
      assert.ok(context.formatSettingRangeMeta(p).includes(labels[p.default]), p.name);
    }
  }
});

test("fixed-unit settings convert, existing selected-unit cruise steps do not convert twice", () => {
  assert.equal(settingUnits(item("AutoNaviSpeedBumpSpeed"), false).format(35), "21.75mph");
  assert.equal(item("AutoGasTokSpeed"), undefined);
  for (const name of ["CruiseSpeedUnitBasic", "CruiseSpeedUnit"]) {
    assert.equal(settingUnits(item(name), false).format(30), "30mph", name);
    assert.equal(settingUnits(item(name), true).format(30), "30km/h", name);
  }
  assert.equal(settingUnits(item("StopDistanceSsikssik"), false).format(600), "19.685ft");
  assert.equal(settingUnits(item("AutoTurnControlRightLaneChange"), false).format(1609), "0.99979mi");
  assert.equal(settingUnits(item("AutoNaviRearCameraHoldDistance"), false).unit, "ft");
  assert.equal(settingUnits(item("AutoRoadSpeedLimitOffset"), false).format(-1), "-1");
});

test("camelCase catalog units display seconds without changing raw values or overriding display_unit", () => {
  const p = { displayUnit: "timeSec", min: 5, max: 15, unit: 1, default: 8 };
  for (const metric of [true, false]) {
    const units = settingUnits(p, metric, "ko");
    assert.equal(units.format(p.default), "8s");
    assert.equal(units.step, 1);
    for (let raw = p.min; raw <= p.max; raw++) {
      assert.equal(units.toRaw(units.number(raw)), raw);
    }
    assert.equal(settingUnits({ displayUnit: "timeSec", display_unit: "timeMs" }, metric).format(8), "8ms");
  }
});

test("all convertible integer values round-trip without changing saved settings", () => {
  for (const p of catalog.params.filter((p) => ["speedKph", "distanceCm", "distanceM", "speedSelected", "clockTime"].includes(p.display_unit))) {
    for (const metric of [true, false]) {
      const units = settingUnits(p, metric);
      for (let raw = p.min; raw <= p.max; raw++) {
        assert.equal(Math.round(units.toRaw(units.number(raw))), raw, `${p.name}:${raw}:${metric}`);
      }
    }
  }
  assert.equal(isMetricValue("0"), false);
  assert.equal(isMetricValue("1"), true);
});

test("real number dialog converts edited mph back to km/h, but no-op and cancel never write", async () => {
  const p = item("AutoNaviSpeedBumpSpeed");
  for (const [input, expected] of [["25", 40], ["21.75", null], [null, null], ["", null], ["bogus", null], ["1000", 100]]) {
    const writes = [];
    const context = vm.createContext({
      p, val: { dataset: { rawValue: "35" } }, title: "Bump", name: p.name, rangeMeta: "mph",
      getSettingUnits: () => settingUnits(p, false), getUIText: (_, fallback) => fallback,
      appPrompt: async (_, options) => { assert.equal(options.defaultValue, "21.75"); return input; },
      showAppToast() {}, commitSettingValue: async (value) => writes.push(value),
    });
    vm.runInContext(fn("normalizeSettingNumericValue"), context);
    context.normalizeSettingValue = (value) => context.normalizeSettingNumericValue(value, p);
    vm.runInContext(fn("promptSettingValue", "    "), context);
    await context.promptSettingValue();
    assert.deepEqual(writes, expected == null ? [] : [expected]);
  }
});

test("HUD schedule editor shows local time and saves minutes since midnight", async () => {
  const p = item("ClusterHudDayStart");
  const units = settingUnits(p);
  assert.equal(units.format(p.default), "07:30");
  assert.equal(units.format(item("ClusterHudNightStart").default), "16:50");
  for (const [input, expected] of [["00:00", 0], ["23:59", 1439], ["07:30", null], ["24:00", null], ["08:60", null], ["", null], [null, null]]) {
    const writes = [];
    const context = vm.createContext({
      p, val: { dataset: { rawValue: "450" } }, title: p.etitle, name: p.name, rangeMeta: "",
      getSettingUnits: () => units, getUIText: (_, fallback) => fallback,
      appPrompt: async (_, options) => {
        assert.equal(options.inputType, "time");
        assert.equal(options.defaultValue, "07:30");
        return input;
      },
      showAppToast() {}, commitSettingValue: async (value) => writes.push(value),
    });
    vm.runInContext(fn("normalizeSettingNumericValue"), context);
    context.normalizeSettingValue = (value) => context.normalizeSettingNumericValue(value, p);
    vm.runInContext(fn("promptSettingValue", "    "), context);
    await context.promptSettingValue();
    assert.deepEqual(writes, expected == null ? [] : [expected]);
  }
});

test("history, defaults and profile rows format raw values through the same converter", () => {
  const context = vm.createContext({ LANG: "en", getDeclaredSettingOptionLabel: () => null,
    getSettingUnits: (p) => settingUnits(item(p.name), false) });
  vm.runInContext(fn("formatSettingDisplayValue"), context);
  assert.equal(context.formatSettingDisplayValue({ name: "AutoNaviSpeedBumpSpeed" }, 35), "21.75mph");
  assert.equal(context.formatSettingDisplayValue({ name: "CruiseSpeedUnitBasic" }, 65), "65mph");
});

test("steering uses seconds and ratios in the editor and integers in storage", () => {
  const entries = [
    ["SteerActuatorDelay", "조향 반응 지연", 30, "0.30초", 0.01],
    ["LatSmoothSec", "조향 부드러움", 13, "0.13초", 0.01],
    ["CustomSR", "사용자 조향비", 150, "15.0", 0.1],
    ["SteerRatioRate", "실시간 조향비 배율", 100, "100%", 1],
    ["SteerRatioHighSpeedRate", "고속 조향비 배율", 100, "100%", 1],
  ];
  for (const [name, title, raw, label, step] of entries) {
    const p = item(name);
    assert.equal(p.title, title);
    for (const metric of [true, false]) {
      const units = settingUnits(p, metric, "ko");
      assert.equal(units.format(raw), label);
      assert.equal(units.step, step);
      for (let v = p.min; v <= p.max; v++) {
        assert.equal(Math.round(units.toRaw(units.number(v))), v);
        assert.equal(Math.round(units.toRaw(units.toDisplay(v) + step)), v + 1);
      }
    }
  }
  assert.equal(settingUnits(item("SteerActuatorDelay")).format(30), "0.30s");
});

test("zero overrides survive live updates and numerical entry shows the actual bounds", () => {
  const context = vm.createContext({
    LANG: "ko", getDeclaredSettingOptionLabel: () => null,
    findSettingItemByName: (name) => ({ item: item(name) }),
    getSettingUnits: (p) => settingUnits(item(p.name), true, "ko"),
  });
  vm.runInContext(fn("formatSettingDisplayValue") + "\n" + fn("formatSettingRangeMin"), context);
  for (const [name, label, minimum] of [["SteerActuatorDelay", "자동 학습", "0.00초"], ["CustomSR", "자동", "0.0"]]) {
    assert.equal(context.formatSettingDisplayValue({ name }, "0"), label);
    assert.equal(context.formatSettingDisplayValue(item(name), 0), label);
    assert.equal(context.formatSettingRangeMin(item(name)), minimum);
  }
});

test("titles omit default numbers without losing CAN IDs or changing deferred button settings", () => {
  for (const p of catalog.params) {
    if (/^CruiseButtonTest[123]$/.test(p.name)) continue;
    for (const title of [p.title, p.etitle, p.ctitle]) {
      if (title) assert.doesNotMatch(title, /[(（]-?\d+(?:\.\d+)?\s*(?:%|초|秒|厘米|cm|s|km\/h)?[)）]/i, p.name);
    }
  }
  assert.match(item("CanfdHazardTest").title, /0x1ea/);
  assert.match(item("CruiseButtonTest1").title, /\(8\)/);
});

test("stopping distance keeps foot steps, deceleration stays signed and HDP keeps numeric choices", () => {
  const distance = item("StopDistanceSsikssik");
  const metric = settingUnits(distance, true);
  const feet = settingUnits(distance, false);
  assert.equal(metric.format(600), "6.00m");
  assert.equal(metric.stepNumber(5), "0.05");
  assert.equal(metric.toRaw("6.25"), 625);
  assert.equal(feet.format(600), "19.685ft");
  assert.equal(feet.stepNumber(5), "5");
  assert.equal(feet.step, 1);
  for (const isMetric of [true, false]) {
    const accel = settingUnits(item("StoppingAccel"), isMetric);
    assert.equal(accel.format(-50), "-0.50m/s²");
    assert.equal(accel.stepNumber(10), "0.10");
    for (let v = -100; v <= -50; v++) {
      assert.equal(Math.round(accel.toRaw(accel.number(v))), v);
    }
  }
  const hdp = item("HDPuse");
  assert.equal(hdp.title, "CCNC 계기판 HDP 표시");
  assert.deepEqual([hdp.min, hdp.max, hdp.default, hdp.options], [0, 2, 0, undefined]);
});

test("keep right shows seconds or off, retaining raw seconds and the navigation time settings", () => {
  const p = item("KeepRightLaneTime");
  const units = settingUnits(p, true, "ko");
  const context = vm.createContext({ LANG: "ko", getDeclaredSettingOptionLabel: () => null, getSettingUnits: () => units });
  vm.runInContext(fn("formatSettingDisplayValue") + "\n" + fn("formatSettingRangeMin"), context);
  assert.equal(context.formatSettingDisplayValue(p, 0), "꺼짐");
  assert.equal(context.formatSettingDisplayValue(p, p.default), "30초");
  assert.equal(context.formatSettingRangeMin(p), "0초");
  assert.equal(units.toRaw(35), 35);
  for (const name of ["VehicleNaviCurveCtrlEnd", "VehicleSpeedCameraDistanceTime"]) {
    const nav = item(name);
    assert.equal(settingUnits(nav, true, "ko").format(nav.default), String(nav.default));
  }
});

test("curve preview is editable in tenths of a second while stop and start keep their raw scales", () => {
  const preview = settingUnits(item("AutoCurveSpeedResponse"), true, "ko");
  assert.equal(preview.format(10), "1.0초");
  assert.equal(preview.stepNumber(1), "0.1");
  assert.equal(Math.round(preview.toRaw("1.3")), 13);
  for (const [name, expected] of [["TrafficStopDistanceAdjust", "-150cm"], ["VEgoStopping", "50"], ["AChangeCostStarting", "10"]]) {
    const p = item(name);
    assert.equal(settingUnits(p, true, "ko").format(p.default), expected);
    assert.equal(settingUnits(p).step, 1);
  }
});

test("yaw, lane change, navigation deceleration and actuator delay use physical units in the editor", () => {
  const entries = [
    ["CameraYawTrimDeg", "카메라 좌우 각도 보정", "0.00°", "-0.12", -12, "-0.12°"],
    ["LaneChangeDelay", "차로 변경 지연 시간", "0.0초", "1.0", 10, "1.0초"],
    ["AutoNaviSpeedDecelRate", "과속카메라·방지턱 감속도", "1.20m/s²", "1.35", 135, "1.35m/s²"],
    ["LongActuatorDelay", "가감속 반응 지연", "0.20초", "0.25", 25, "0.25초"],
  ];
  for (const [name, title, label, input, stored, expected] of entries) {
    const p = item(name);
    assert.equal(p.title, title);
    for (const metric of [true, false]) {
      const units = settingUnits(p, metric, "ko");
      assert.equal(units.format(p.default), label);
      assert.equal(units.format(stored), expected);
      assert.equal(Math.round(units.toRaw(input)), stored);
      for (let raw = p.min; raw <= p.max; raw++) {
        assert.equal(Math.round(units.toRaw(units.number(raw))), raw, name);
        assert.equal(Math.round(units.toRaw(units.toDisplay(raw) + units.step)), raw + 1, name);
      }
    }
  }
});
