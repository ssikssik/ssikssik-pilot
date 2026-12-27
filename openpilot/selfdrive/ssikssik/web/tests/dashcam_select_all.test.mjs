import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import test from "node:test";
import vm from "node:vm";

const source = await readFile(new URL("../src/features/logs/dashcam.js", import.meta.url), "utf8");

function functionSource(name) {
  const start = source.search(new RegExp(`^(async )?function ${name}\\(`, "m"));
  assert.ok(start >= 0, name);
  return source.slice(start, source.indexOf("\n}\n", start) + 3);
}

const FUNCTIONS = [
  "dashcamSegmentIndex", "dashcamSegmentsForRoute", "dashcamSegmentCountForRoute", "dashcamSegmentNextOffset",
  "dashcamSelectedForRoute", "mergeDashcamSegments", "mergeDashcamRoutePage", "toggleDashcamRouteSelectAll",
  "dashcamRouteNeedsFullList", "refreshDashcamRoutePage",
].map(functionSource).join("\n");

const names = (from, to) => Array.from({ length: to - from + 1 }, (_, i) => `drive--${from + i}`);

function page({ loaded, count, fetched, sort = "asc" }) {
  const toasts = [];
  const entry = { route: "drive", segmentFolders: loaded, segmentCount: count, segmentsHasMore: loaded.length < count };
  const context = vm.createContext({
    dashcamState: { routes: [entry], selected: new Set() },
    dashcamSortDirection: () => sort,
    dashcamRoutesSignature: () => "",
    renderDashcamRoute: () => true,
    renderDashcamRoutes: () => {},
    updateDashcamRouteSelectionUi: () => true,
    getUIText: (_key, fallback) => fallback,
    showAppToast: (message) => toasts.push(message),
    fetchAllDashcamSegmentNames: async () => {
      if (fetched instanceof Error) throw fetched;
      return fetched;
    },
  });
  vm.runInContext(FUNCTIONS, context);
  return { context, entry, toasts, selected: () => [...context.dashcamSelectedForRoute(entry)] };
}

test("select all drops segments the device already deleted", async () => {
  const { context, entry, selected, toasts } = page({ loaded: names(0, 11), count: 12, fetched: names(1, 11) });
  await context.toggleDashcamRouteSelectAll("drive", false);
  assert.deepEqual(selected(), names(1, 11));
  assert.equal(entry.segmentCount, 11);
  assert.equal(entry.segmentsHasMore, false);
  assert.equal(toasts.length, 0);
});

test("select all covers segments that were not loaded", async () => {
  const { context, selected } = page({ loaded: names(0, 9), count: 500, fetched: names(0, 499) });
  await context.toggleDashcamRouteSelectAll("drive", false);
  assert.equal(selected().length, 500);
});

for (const fetched of [new Error("offline"), []]) {
  test(`select all does not pretend to be complete: ${fetched}`, async () => {
    const { context, entry, selected, toasts } = page({ loaded: names(0, 9), count: 500, fetched });
    await context.toggleDashcamRouteSelectAll("drive", false);
    assert.deepEqual(selected(), []);
    assert.equal(entry.segmentFolders.length, 10);
    assert.equal(toasts.length, 1);
  });
}

test("a refreshed page forgets deleted segments but keeps the ones loaded after it", () => {
  const refresh = (sort, existing, incoming, count) => {
    const { context } = page({ loaded: [], count: 0, fetched: [], sort });
    return [...context.mergeDashcamRoutePage(
      { route: "drive", segmentFolders: incoming, segmentCount: count }, { route: "drive", segmentFolders: existing },
    ).segmentFolders];
  };
  assert.deepEqual(refresh("asc", names(0, 30), names(1, 10), 30), names(1, 30));
  assert.deepEqual(refresh("desc", names(0, 30).reverse(), names(21, 29).reverse(), 30), names(0, 29).reverse());
  assert.deepEqual(refresh("asc", names(0, 30), [], 31), names(0, 30));
});

function refresher({ sort = "asc", server, count }) {
  const { context } = page({ loaded: [], count: 0, fetched: sort === "desc" ? [...server].reverse() : server, sort });
  return async (existing, incoming, requested = sort) => {
    const fresh = { route: "drive", segmentFolders: incoming, segmentCount: server.length, segmentsHasMore: incoming.length < server.length };
    const loaded = { route: "drive", segmentFolders: existing, segmentCount: count };
    const names = context.dashcamRouteNeedsFullList(fresh, loaded, requested) ? await context.fetchAllDashcamSegmentNames("drive") : undefined;
    const entry = context.refreshDashcamRoutePage(fresh, loaded, requested, names);
    return { ...entry, segmentFolders: [...entry.segmentFolders] };
  };
}

test("a deletion re-reads the drive so that no segment falls between two pages", async () => {
  const refresh = refresher({ server: names(1, 30) });
  const entry = await refresh(names(0, 19), names(1, 10));
  assert.deepEqual(entry.segmentFolders, names(1, 30));
  assert.equal(entry.segmentsHasMore, false);
});

test("newest first notices a deletion outside its first page", async () => {
  const refresh = refresher({ server: names(1, 9), sort: "desc" });
  const entry = await refresh(names(0, 9).reverse(), names(5, 9).reverse());
  assert.deepEqual(entry.segmentFolders, names(1, 9).reverse());
  assert.equal(entry.segmentCount, 9);
});

test("a page is merged in the order it was requested in", async () => {
  const refresh = refresher({ server: names(0, 30), sort: "desc" });
  assert.equal((await refresh(names(0, 30), names(0, 9), "asc")).segmentFolders.length, 31);
});

test("a deletion between two name pages restarts the list", async () => {
  let server = names(0, 2000);
  const context = vm.createContext({
    dashcamState: { routes: [] },
    DASHCAM_SEGMENT_NAME_LIMIT_MAX: 2000,
    dashcamSortDirection: () => "asc",
    getUIText: (_key, fallback) => fallback,
    getJson: async (url) => {
      const offset = Number(new URL(url, "http://x").searchParams.get("offset"));
      const segments = server.slice(offset, offset + 2000);
      const json = { segments, total: server.length, hasMore: offset + 2000 < server.length, nextOffset: offset + 2000 };
      if (server.length === 2001) server = names(1, 2000);
      return json;
    },
  });
  vm.runInContext(["fetchDashcamSegmentNamesOnce", "fetchAllDashcamSegmentNames"].map(functionSource).join("\n"), context);
  assert.deepEqual([...await context.fetchAllDashcamSegmentNames("drive")], names(1, 2000));
});

test("a deletion outside the refreshed page is noticed by the shorter drive", async () => {
  const server = names(0, 30).filter((name) => name !== "drive--15");
  const refresh = refresher({ server, count: 31 });
  const entry = await refresh(names(0, 19), names(0, 9));
  assert.deepEqual(entry.segmentFolders, server);
});

test("re-reading one drive keeps a selection finished meanwhile on another", async () => {
  const sources = [FUNCTIONS, functionSource("loadDashcamRoutes")].join("\n");
  const entry = (route, list, count) => ({
    route, segmentFolders: list, segmentCount: count, segmentsHasMore: list.length < count,
  });
  const of = (route, from, to) => names(from, to).map((name) => name.replace("drive", route));
  let finish;
  const context = vm.createContext({
    dashcamState: {
      routes: [entry("a", of("a", 0, 19), 20), entry("b", of("b", 0, 9), 31)],
      selected: new Set(), expanded: new Set(), loadSeq: 0, signature: "",
    },
    DASHCAM_SEGMENT_PAGE_SIZE: 10,
    dashcamTimelines: { refresh() {} },
    dashcamSortDirection: () => "asc",
    dashcamRoutePageSize: () => 10,
    dashcamRoutesSignature: (routes) => JSON.stringify(routes),
    isLogsPageActive: () => true,
    setDashcamLoadingMoreUi: () => {},
    renderDashcamRoute: () => true,
    renderDashcamRoutes: () => {},
    updateDashcamRouteSelectionUi: () => true,
    markDashcamScrollBusy: () => {},
    requestAnimationFrame: () => {},
    getUIText: (_key, fallback) => fallback,
    showAppToast: (message) => assert.fail(message),
    getJson: async () => ({ routes: [entry("a", of("a", 1, 10), 19), entry("b", of("b", 0, 9), 31)], total: 2, nextOffset: null }),
    fetchAllDashcamSegmentNames: (route) => (
      route === "a" ? new Promise((resolve) => { finish = () => resolve(of("a", 1, 19)); }) : Promise.resolve(of("b", 0, 30))
    ),
  });
  vm.runInContext(sources, context);
  const loading = context.loadDashcamRoutes({ silent: true });
  await new Promise((resolve) => setImmediate(resolve));
  await context.toggleDashcamRouteSelectAll("b", false);
  finish();
  await loading;
  assert.equal([...context.dashcamState.selected].length, 31);
  assert.deepEqual([...context.dashcamState.routes[0].segmentFolders], of("a", 1, 19));
});

test("a page requested before a selection cannot remove the newest selected segment", async () => {
  const entry = (route, from, to, count = to + 1) => ({
    route, segmentFolders: names(from, to).map((name) => name.replace("drive", route)).reverse(),
    segmentCount: count, segmentsHasMore: from > 0,
  });
  let finish;
  const context = vm.createContext({
    dashcamState: { routes: [entry("other", 0, 19), entry("drive", 21, 30)], selected: new Set(), expanded: new Set(), loadSeq: 0, signature: "" },
    DASHCAM_SEGMENT_PAGE_SIZE: 10,
    dashcamTimelines: { refresh() {} },
    dashcamSortDirection: () => "desc",
    dashcamRoutePageSize: () => 10,
    dashcamRoutesSignature: (routes) => JSON.stringify(routes),
    isLogsPageActive: () => true,
    setDashcamLoadingMoreUi: () => {},
    renderDashcamRoute: () => true,
    renderDashcamRoutes: () => {},
    updateDashcamRouteSelectionUi: () => true,
    requestAnimationFrame: () => {},
    getUIText: (_key, fallback) => fallback,
    showAppToast: (message) => assert.fail(message),
    getJson: async () => ({ routes: [entry("other", 10, 19, 19), entry("drive", 21, 30)], total: 2, nextOffset: null }),
    // The drive is still being recorded: segment 31 appeared after the page was read, while another drive is read again.
    fetchAllDashcamSegmentNames: (route) => (
      route === "other" ? new Promise((resolve) => { finish = () => resolve(entry("other", 1, 19).segmentFolders); })
        : Promise.resolve(names(0, 31).reverse())
    ),
  });
  vm.runInContext([FUNCTIONS, functionSource("loadDashcamRoutes")].join("\n"), context);
  const loading = context.loadDashcamRoutes({ silent: true });
  await new Promise((resolve) => setImmediate(resolve));
  await context.toggleDashcamRouteSelectAll("drive", false);
  finish();
  await loading;
  assert.equal([...context.dashcamState.selected].length, 32);
  assert.equal(context.dashcamState.routes[1].segmentFolders.length, 32);
});

test("a page loaded while its drive is read again does not discard the full list", async () => {
  const server = names(0, 30).filter((name) => name !== "drive--15");
  const entry = (list, count) => ({ route: "drive", segmentFolders: list, segmentCount: count, segmentsHasMore: list.length < count });
  let finish;
  const context = vm.createContext({
    dashcamState: { routes: [entry(names(0, 19), 31)], selected: new Set(), expanded: new Set(), loadSeq: 0, signature: "" },
    DASHCAM_SEGMENT_PAGE_SIZE: 10,
    dashcamTimelines: { refresh() {} },
    dashcamSortDirection: () => "asc",
    dashcamRoutePageSize: () => 10,
    dashcamRoutesSignature: (routes) => JSON.stringify(routes),
    isLogsPageActive: () => true,
    setDashcamLoadingMoreUi: () => {},
    renderDashcamRoutes: () => {},
    requestAnimationFrame: () => {},
    getJson: async () => ({ routes: [entry(names(0, 9), 30)], total: 1, nextOffset: null }),
    fetchAllDashcamSegmentNames: () => new Promise((resolve) => { finish = () => resolve(server); }),
  });
  vm.runInContext([FUNCTIONS, functionSource("loadDashcamRoutes")].join("\n"), context);
  const loading = context.loadDashcamRoutes({ silent: true });
  await new Promise((resolve) => setImmediate(resolve));
  // Offset 20 of the shorter drive: segment 20 slipped into the page before it.
  context.dashcamState.routes[0].segmentFolders = [...names(0, 19), ...names(21, 30)];
  finish();
  await loading;
  assert.deepEqual([...context.dashcamState.routes[0].segmentFolders], server);
});
