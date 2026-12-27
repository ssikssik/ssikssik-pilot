"use strict";

import { dashcamDownloadBounds, dashcamDownloadLabel, openDashcamDownload } from "./dashcam_download.js";
import { dashcamReadStateStore } from "./dashcam_player_session.js";
import { createLogsSegmentStatusTag } from "./player/components.js";
import { loadScreenrecordVideos } from "./screenrecord.js";
import { openRouteSummary } from "./route_summary/index.js";
import {
  formatLogBytes,
  getLogsScroller,
  hydrateLogsLazyImages,
  isLogsPageActive,
  logsActiveTab,
  logsEmptyStateHtml,
  logsLoadingSkeletonHtml,
  logsScrollTops,
  restoreLogsScrollTop,
  syncLogsMenu,
  unobserveLogsLazyImages,
} from "./runtime.js";
import {
  createDashcamUploadProgressModel,
  dashcamUploadProgressState,
} from "./upload_progress.js";
import { dashcamUploadStats } from "./upload_summary.js";
import { bindUploadReasonForm, uploadProblemAt, uploadReasonFormHtml } from "./upload_reason.js";
import { openClipShareSheet, scenePlace } from "./share_clip.js";
import { epochAt, formatElapsed, momentAt, timeIn } from "./drive_timeline.js";
import { clockLabel, dayLabel, driveCountsHtml, driveLineHtml, lengthLabel, pendingText } from "./drive_view.js";
import { MARK_REACH_PX, openDrivePlayer } from "./drive_player.js";
import { createTimelineFeed } from "./timeline_feed.js";

// Logs page — Dashcam tab.
// A card per drive with what came up on it (user request 2026-12-24: whole drives, not segments), its one-minute segments
// only when asked for, FFmpeg thumb/preview lazy load, segment selection, web upload (with cancel/resume), menus, player.

const DASHCAM_UPLOAD_JOB_STORAGE_KEY = "carrot_dashcam_upload_job_id";
const DASHCAM_SORT_STORAGE_KEY = "carrot_dashcam_segment_sort";
const DASHCAM_SEGMENT_NAME_LIMIT_MAX = 2000;
const DASHCAM_ROUTE_PAGE_MIN = 10;
const DASHCAM_ROUTE_PAGE_MAX = 40;
const DASHCAM_ROUTE_PAGE_VIEWPORTS = 3;
const DASHCAM_SEGMENT_PAGE_SIZE = 10;
const DASHCAM_SEGMENT_SECONDS = 60;
const DASHCAM_REPLAY_TIME_TOLERANCE_SECONDS = 120;
const DASHCAM_LOAD_AHEAD_VIEWPORTS = 1.5;
const DASHCAM_ROUTE_WINDOW_OVERSCAN_VIEWPORTS = 1.25;
const DASHCAM_UPLOAD_POLL_INTERVAL_MS = 160;
const DASHCAM_UPLOAD_PROGRESS_MIN_VISIBLE_MS = 800;
const DASHCAM_UPLOAD_PROGRESS_FINISH_HOLD_MS = 240;
const DASHCAM_UPLOAD_RESULT_VISIBLE_LIMIT = 5;
const DASHCAM_SCENE_SHARE_SECONDS = 60;
const DASHCAM_VIDEO_LENGTH_WAIT_MS = 15000;
let dashcamUploadActiveJobId = null;
let dashcamUploadResumePromise = null;
let dashcamReadStateLoadPromise = null;
let dashcamReadStateWritePromise = Promise.resolve();
let dashcamReadStateInteracted = false;
let dashcamPlayerSeq = 0;

const dashcamTimelines = createTimelineFeed({
  load: (route, signal) => requestJson(`/api/dashcam/timeline/${encodeURIComponent(route)}`, { cache: "no-store", signal }),
});
const dashcamCardWatches = new Map();     // route -> what stops its card from being kept up to date

const dashcamState = {
  initialized: false,
  loading: false,
  routes: [],
  expanded: new Set(),
  selected: new Set(),
  refreshTimer: null,
  loadingMore: false,
  loadingSegments: new Set(),
  segmentScrollTops: Object.create(null),
  scrollBusy: false,
  scrollTimer: null,
  renderFrame: 0,
  loadSeq: 0,
  replayLoadSeq: 0,
  layoutBound: false,
  layoutTimer: null,
  landscape: null,
  layoutKey: "",
  total: 0,
  nextOffset: 0,
  hasMore: false,
  routeHeight: 300,
  routeHeights: Object.create(null),
  windowStart: 0,
  windowEnd: 0,
  signature: "",
  sort: "asc",
};

function readDashcamSortPreference() {
  try {
    const stored = localStorage.getItem(DASHCAM_SORT_STORAGE_KEY);
    return stored === "desc" ? "desc" : "asc";
  } catch {
    return "asc";
  }
}
dashcamState.sort = readDashcamSortPreference();

function dashcamSortDirection() {
  return dashcamState.sort === "desc" ? "desc" : "asc";
}

function dashcamSegmentIndex(segment) {
  const parts = String(segment || "").split("--");
  const n = Number.parseInt(parts[parts.length - 1] || "0", 10);
  return Number.isFinite(n) ? n : 0;
}

function dashcamRouteTitle(route) {
  return String(route || "").replace(/^0+(?=\d{3})/, "");
}

function dashcamApiPath(kind, segment) {
  return `/api/dashcam/${kind}/${encodeURIComponent(segment)}`;
}

function setDashcamStatus(message, tone = "") {
  const status = document.getElementById("dashcamStatus");
  if (!status) return;
  status.textContent = message || "";
  status.hidden = !message;
  status.classList.toggle("is-error", tone === "error");
}

function setDashcamMeta(message) {
  const meta = document.getElementById("dashcamMeta");
  if (meta) meta.textContent = message;
}

function dashcamRoutesSignature(routes) {
  return (routes || []).map((entry) => [
    entry.route || "",
    entry.segmentCount || 0,
    entry.routeStartEpoch || 0,
    entry.routeEndEpoch || 0,
    entry.segmentsNextOffset ?? "",
    entry.segmentsHasMore ? "1" : "0",
    ...(entry.segmentFolders || []),
  ].join("|")).join("\n") + "|" + (typeof LANG !== "undefined" ? LANG : "");
}

function dashcamDefaultRouteHeight() {
  return isCompactLandscapeMode() ? 200 : 340;
}

function dashcamLayoutKey() {
  const wide = window.matchMedia?.("(min-width: 900px)")?.matches ? "wide" : "narrow";
  const compact = isCompactLandscapeMode() ? "landscape" : "portrait";
  return `${compact}:${wide}:${window.innerWidth}x${window.innerHeight}`;
}

function dashcamRouteHeightFor(route) {
  const key = String(route || "");
  const cached = Number(dashcamState.routeHeights?.[key]);
  if (Number.isFinite(cached) && cached > 0) return cached;
  const fallback = Number(dashcamState.routeHeight) || dashcamDefaultRouteHeight();
  if (key && dashcamState.expanded.has(key)) {
    return Math.max(560, fallback);
  }
  return Math.max(120, fallback);
}

function dashcamRoutePageSize(scroller = document.getElementById("dashcamRoutes")) {
  const rowHeight = Math.max(120, dashcamRouteHeightFor(""));
  const viewportHeight = Math.max(rowHeight, scroller?.clientHeight || window.innerHeight || rowHeight);
  const visibleRows = Math.max(1, Math.ceil(viewportHeight / rowHeight));
  return Math.max(
    DASHCAM_ROUTE_PAGE_MIN,
    Math.min(DASHCAM_ROUTE_PAGE_MAX, visibleRows * DASHCAM_ROUTE_PAGE_VIEWPORTS)
  );
}

function dashcamRouteGap(host) {
  const styles = window.getComputedStyle?.(host);
  return Number.parseFloat(styles?.rowGap || styles?.gap || "0") || 0;
}

function dashcamWindowFor(host, routes) {
  const list = Array.isArray(routes) ? routes : [];
  const count = list.length;
  const viewportHeight = Math.max(1, host?.clientHeight || dashcamDefaultRouteHeight() * 2);
  const scrollTop = Math.max(0, host?.scrollTop || 0);
  const rowHeight = Math.max(120, dashcamRouteHeightFor(""));
  const overscanPx = Math.max(rowHeight * 2, viewportHeight * DASHCAM_ROUTE_WINDOW_OVERSCAN_VIEWPORTS);
  const minTop = Math.max(0, scrollTop - overscanPx);
  const maxBottom = scrollTop + viewportHeight + overscanPx;
  const gap = dashcamRouteGap(host);

  let start = 0;
  let end = 0;
  let topHeight = 0;
  let cursor = 0;

  while (start < count) {
    const height = dashcamRouteHeightFor(list[start]?.route) + (start > 0 ? gap : 0);
    if (cursor + height >= minTop) break;
    cursor += height;
    topHeight = cursor;
    start += 1;
  }

  end = start;
  let endHeight = topHeight;
  while (end < count && endHeight < maxBottom) {
    endHeight += dashcamRouteHeightFor(list[end]?.route) + (end > 0 ? gap : 0);
    end += 1;
  }
  const minEnd = Math.min(count, Math.max(end + Math.ceil(overscanPx / rowHeight), start + 1));
  while (end < minEnd) {
    endHeight += dashcamRouteHeightFor(list[end]?.route) + (end > 0 ? gap : 0);
    end += 1;
  }

  let totalHeight = topHeight;
  for (let i = start; i < count; i += 1) {
    totalHeight += dashcamRouteHeightFor(list[i]?.route) + (i > 0 ? gap : 0);
  }

  const bottomHeight = Math.max(0, totalHeight - endHeight);
  return { start, end, topHeight, bottomHeight };
}

function dashcamShouldLoadMore(scroller) {
  if (!scroller || !dashcamState.hasMore || dashcamState.loading || dashcamState.loadingMore) return false;
  const remaining = scroller.scrollHeight - scroller.scrollTop - scroller.clientHeight;
  return remaining <= Math.max(360, scroller.clientHeight * DASHCAM_LOAD_AHEAD_VIEWPORTS);
}

function cancelDashcamRouteRender() {
  if (dashcamState.renderFrame) {
    window.cancelAnimationFrame(dashcamState.renderFrame);
    dashcamState.renderFrame = 0;
  }
}

function setDashcamLoadingMoreUi(active) {
  const host = document.getElementById("dashcamRoutes");
  if (!host) return;
  host.classList.toggle("is-loading-more", Boolean(active));
}

function dashcamSpacerNode(height, position) {
  if (height <= 0) return null;
  const node = document.createElement("div");
  node.className = "dashcam-virtual-spacer";
  node.dataset.spacer = position;
  node.style.height = `${Math.round(height)}px`;
  return node;
}

function dashcamSegmentListRoute(list) {
  return list?.closest?.("[data-route-card]")?.dataset.routeCard || "";
}

function rememberDashcamSegmentScroll(list) {
  const route = dashcamSegmentListRoute(list);
  if (!route || !dashcamState.segmentScrollTops) return;
  dashcamState.segmentScrollTops[route] = Math.max(0, list.scrollTop || 0);
}

function rememberVisibleDashcamSegmentScrolls(host = document.getElementById("dashcamRoutes")) {
  if (!host) return;
  host.querySelectorAll(".dashcam-segment-list").forEach((list) => rememberDashcamSegmentScroll(list));
}

function restoreDashcamSegmentScroll(list) {
  const route = dashcamSegmentListRoute(list);
  if (!route || !dashcamState.segmentScrollTops) return;
  const nextTop = Number(dashcamState.segmentScrollTops[route]);
  if (!Number.isFinite(nextTop) || nextTop <= 0) return;
  list.scrollTop = nextTop;
}

function restoreVisibleDashcamSegmentScrolls(host = document.getElementById("dashcamRoutes")) {
  if (!host) return;
  host.querySelectorAll(".dashcam-segment-list").forEach((list) => restoreDashcamSegmentScroll(list));
  requestAnimationFrame(() => {
    if (!host.isConnected) return;
    host.querySelectorAll(".dashcam-segment-list").forEach((list) => restoreDashcamSegmentScroll(list));
  });
}

function dashcamRouteRenderKey(entry) {
  const route = String(entry?.route || "");
  const selected = dashcamSelectedForRoute(entry || { segmentFolders: [] }).join(",");
  const segments = dashcamSegmentsForRoute(entry).join(",");
  return [
    dashcamState.expanded.has(route) ? "expanded" : "collapsed",
    typeof LANG !== "undefined" ? LANG : "",
    entry?.title || "",
    dashcamRouteWhen(entry),
    entry?.routeStartEpoch || "",
    entry?.routeEndEpoch || "",
    dashcamSegmentCountForRoute(entry),
    entry?.segmentsNextOffset ?? "",
    entry?.segmentsHasMore ? "more" : "done",
    dashcamState.loadingSegments?.has(route) ? "loading" : "idle",
    segments,
    selected,
  ].join("|");
}

function dashcamRouteNode(entry, index, existingCards, options = {}) {
  const route = String(entry?.route || "");
  const nextRenderKey = dashcamRouteRenderKey(entry);
  const existing = route ? existingCards.get(route) : null;
  if (existing && existing.dataset.renderKey === nextRenderKey) {
    existing.style.setProperty("--i", String(index));
    existing.dataset.routeIndex = String(index);
    existing.classList.remove("ui-stagger-item");
    existing.querySelectorAll(".ui-stagger-item").forEach((node) => node.classList.remove("ui-stagger-item"));
    return existing;
  }
  const template = document.createElement("template");
  template.innerHTML = dashcamRouteCardHtml(entry, index, {
    animate: options.animate,
    animateIndex: index,
  });
  return template.content.firstElementChild;
}

function patchDashcamWindow(host, routes, view, options = {}) {
  rememberVisibleDashcamSegmentScrolls(host);
  const existingCards = new Map(
    Array.from(host.querySelectorAll("[data-route-card]"))
      .map((node) => [node.dataset.routeCard || "", node])
      .filter(([route]) => Boolean(route))
  );
  const frag = document.createDocumentFragment();
  const topSpacer = dashcamSpacerNode(view.topHeight, "top");
  const bottomSpacer = dashcamSpacerNode(view.bottomHeight, "bottom");
  if (topSpacer) frag.appendChild(topSpacer);
  routes.slice(view.start, view.end).forEach((entry, offset) => {
    const card = dashcamRouteNode(entry, view.start + offset, existingCards, options);
    if (card) frag.appendChild(card);
  });
  if (bottomSpacer) frag.appendChild(bottomSpacer);
  unobserveLogsLazyImages(host);
  unobserveDashcamSegmentLoaders(host);
  host.replaceChildren(frag);
  restoreVisibleDashcamSegmentScrolls(host);
}

function unobserveDashcamSegmentLoaders(host) {
  if (!dashcamSegmentLoaderObserver || !host) return;
  host.querySelectorAll?.("[data-segment-loader]").forEach((loader) => {
    dashcamSegmentLoaderObserver.unobserve(loader);
    delete loader.dataset.observed;
  });
}

function measureDashcamRouteHeights(host) {
  if (!host) return false;
  const gap = dashcamRouteGap(host);
  const cards = Array.from(host.querySelectorAll("[data-route-card]"));
  let changed = false;
  let total = 0;
  let measured = 0;

  cards.forEach((card) => {
    const route = card.dataset.routeCard || "";
    const index = Number.parseInt(card.dataset.routeIndex || "0", 10) || 0;
    const height = Math.max(120, card.getBoundingClientRect().height + (index > 0 ? gap : 0));
    if (!route || !Number.isFinite(height)) return;
    if (!dashcamState.expanded.has(route)) {
      total += height;
      measured += 1;
    }
    if (Math.abs((Number(dashcamState.routeHeights[route]) || 0) - height) > 1) {
      dashcamState.routeHeights[route] = height;
      changed = true;
    }
  });

  if (measured) {
    const average = total / measured;
    if (Number.isFinite(average) && Math.abs(average - dashcamState.routeHeight) > 1) {
      dashcamState.routeHeight = average;
      changed = true;
    }
  }

  return changed;
}

function scheduleDashcamWindowRender() {
  if (dashcamState.renderFrame) return;
  dashcamState.renderFrame = requestAnimationFrame(() => {
    dashcamState.renderFrame = 0;
    renderDashcamRoutes({ preserve: true, animate: false });
  });
}

function dashcamWindowNeedsRender(host) {
  if (!host || !(dashcamState.routes || []).length) return false;
  const cards = Array.from(host.querySelectorAll("[data-route-card]"));
  if (!cards.length) return true;
  const hostRect = host.getBoundingClientRect();
  const firstRect = cards[0].getBoundingClientRect();
  const lastRect = cards[cards.length - 1].getBoundingClientRect();
  const buffer = dashcamRouteHeightFor("") * 2;
  return firstRect.top > hostRect.top - buffer || lastRect.bottom < hostRect.bottom + buffer;
}

function maybeLoadMoreDashcamRoutes(scroller = document.getElementById("dashcamRoutes")) {
  if (!dashcamShouldLoadMore(scroller)) return;
  loadDashcamRoutes({ silent: true, append: true }).catch(() => {});
}

function dashcamSegmentsForRoute(entry) {
  return Array.isArray(entry?.segmentFolders) ? entry.segmentFolders : [];
}

function dashcamSegmentCountForRoute(entry) {
  const total = Number(entry?.segmentCount);
  const loaded = dashcamSegmentsForRoute(entry).length;
  return Number.isFinite(total) && total >= loaded ? total : loaded;
}

function dashcamRouteHasMoreSegments(entry) {
  return Boolean(entry?.segmentsHasMore) || dashcamSegmentsForRoute(entry).length < dashcamSegmentCountForRoute(entry);
}

function dashcamSegmentNextOffset(entry) {
  const next = Number(entry?.segmentsNextOffset);
  if (Number.isFinite(next) && next >= 0) return next;
  return dashcamSegmentsForRoute(entry).length;
}

function mergeDashcamSegments(existing, incoming, sort = dashcamSortDirection()) {
  const merged = [];
  const seen = new Set();
  [...(existing || []), ...(incoming || [])].forEach((segment) => {
    if (!segment || seen.has(segment)) return;
    seen.add(segment);
    merged.push(segment);
  });
  const sign = sort === "desc" ? -1 : 1;
  return merged.sort((a, b) => sign * (dashcamSegmentIndex(a) - dashcamSegmentIndex(b)));
}

function mergeDashcamRoutePage(entry, existing, sort = dashcamSortDirection()) {
  if (!entry || !existing) return entry;
  const route = String(entry.route || "");
  if (!route || route !== existing.route) return entry;
  const incomingSegments = dashcamSegmentsForRoute(entry);
  // The page covers one end of the drive up to its last segment. Anything missing inside it was deleted.
  const sign = sort === "desc" ? -1 : 1;
  const incomingNames = new Set(incomingSegments);
  const pageEnd = Math.max(...incomingSegments.map((segment) => sign * dashcamSegmentIndex(segment)));
  const existingSegments = dashcamSegmentsForRoute(existing)
    .filter((segment) => incomingNames.has(segment) || sign * dashcamSegmentIndex(segment) > pageEnd);
  if (existingSegments.length <= incomingSegments.length) return entry;

  const mergedSegments = mergeDashcamSegments(incomingSegments, existingSegments, sort);
  const total = Math.max(dashcamSegmentCountForRoute(entry), mergedSegments.length);
  return {
    ...entry,
    segmentFolders: mergedSegments,
    segmentTimes: { ...(existing.segmentTimes || {}), ...(entry.segmentTimes || {}) },
    segmentCount: total,
    segmentsNextOffset: mergedSegments.length < total
      ? Math.max(dashcamSegmentNextOffset(entry), dashcamSegmentNextOffset(existing), mergedSegments.length)
      : null,
    segmentsHasMore: mergedSegments.length < total,
  };
}

// The device deletes segments by itself. Once one of the loaded ones is gone the page offsets no longer fit,
// and a page cannot tell which one outside it was deleted: the whole drive has to be read again.
function dashcamRouteNeedsFullList(entry, existing, sort) {
  const loaded = dashcamSegmentsForRoute(existing);
  const merged = mergeDashcamRoutePage(entry, existing, sort);
  if (merged === entry && loaded.length <= dashcamSegmentsForRoute(entry).length) return false;
  if (dashcamSegmentCountForRoute(entry) < dashcamSegmentCountForRoute(existing)) return true;
  const kept = new Set(dashcamSegmentsForRoute(merged));
  return kept.size > dashcamSegmentCountForRoute(entry) || loaded.some((segment) => !kept.has(segment));
}

function refreshDashcamRoutePage(entry, existing, sort, names) {
  if (!names) return mergeDashcamRoutePage(entry, existing, sort);
  if (!names.length) return entry;
  return {
    ...entry,
    segmentFolders: mergeDashcamSegments(names, [], sort),
    segmentTimes: { ...(existing.segmentTimes || {}), ...(entry.segmentTimes || {}) },
    segmentCount: names.length,
    segmentsNextOffset: null,
    segmentsHasMore: false,
  };
}

function dashcamDateParts(epochSeconds) {
  const epoch = Number(epochSeconds || 0);
  if (!Number.isFinite(epoch) || epoch <= 0) return null;
  const date = new Date(epoch * 1000);
  if (!Number.isFinite(date.getTime())) return null;
  const pad = (value) => String(value).padStart(2, "0");
  return {
    date: `${date.getFullYear()}.${pad(date.getMonth() + 1)}.${pad(date.getDate())}`,
    time: `${pad(date.getHours())}:${pad(date.getMinutes())}:${pad(date.getSeconds())}`,
  };
}

function formatDashcamTimeRange(startEpoch, endEpoch, options = {}) {
  const start = dashcamDateParts(startEpoch);
  const end = dashcamDateParts(endEpoch);
  if (!start || !end) return "";
  if (start.date === end.date) {
    return options.multiline
      ? `${start.date}\n${start.time} – ${end.time}`
      : `${start.date} ${start.time} – ${end.time}`;
  }
  return options.multiline
    ? `${start.date} ${start.time}\n– ${end.date} ${end.time}`
    : `${start.date} ${start.time} – ${end.date} ${end.time}`;
}

// "Today 08:12 – 08:56": what tells one drive from another. Its name only when the comma's clock was not set yet.
function dashcamRouteWhen(entry) {
  const start = Number(entry?.routeStartEpoch || 0);
  const end = Number(entry?.routeEndEpoch || 0);
  if (!(start > 0 && end > 0)) return entry?.title || dashcamRouteTitle(entry?.route);
  return `${dayLabel(start)} ${clockLabel(start, { seconds: false })} – ${clockLabel(end, { seconds: false })}`;
}

function dashcamRouteEntry(route) {
  return (dashcamState.routes || []).find((item) => item.route === route) || null;
}

function dashcamDriveCountsHtml(drive) {
  if (!drive) return "";
  const pending = pendingText(drive);
  return driveCountsHtml(drive) + (pending ? `<span class="drive-count">${escapeHtml(pending)}</span>` : "");
}

function dashcamSegmentTime(entry, segment) {
  const value = entry?.segmentTimes?.[segment];
  if (value && typeof value === "object") return value;
  // The list comes a page at a time; the drive's timeline has every segment.
  const item = dashcamTimelines.get(entry?.route)?.segments.find((candidate) => candidate.segment === segment);
  return item?.epoch > 0 ? { startEpoch: item.epoch, endEpoch: item.endEpoch || item.epoch + item.duration } : null;
}

function formatDashcamClock(epochSeconds) {
  const parts = dashcamDateParts(epochSeconds);
  return parts ? parts.time.slice(0, 5) : "";
}

function formatDashcamSegmentTimeLabel(entry, segment) {
  const time = dashcamSegmentTime(entry, segment);
  return formatDashcamClock(time?.startEpoch) || `SEG ${dashcamSegmentIndex(segment)}`;
}

function formatDashcamSegmentFullTime(entry, segment) {
  const time = dashcamSegmentTime(entry, segment);
  return time ? formatDashcamTimeRange(time.startEpoch, time.endEpoch) : "";
}

function compactDashcamSegmentName(segment) {
  const value = String(segment || "").trim();
  if (value.length <= 22) return value;
  const parts = value.split("--");
  if (parts.length >= 3) {
    const device = parts[0].slice(0, 8);
    const route = parts[parts.length - 2].slice(-10);
    const index = parts[parts.length - 1];
    return `${device}…${route}--${index}`;
  }
  return `${value.slice(0, 10)}…${value.slice(-9)}`;
}

function normalizedDashcamReplayTime(entry, segment) {
  const raw = dashcamSegmentTime(entry, segment);
  const rawStart = Number(raw?.startEpoch || 0);
  const rawEnd = Number(raw?.endEpoch || 0);
  const candidates = Object.entries(entry?.segmentTimes || {})
    .map(([name, time]) => ({
      index: dashcamSegmentIndex(name),
      startEpoch: Number(time?.startEpoch || 0),
      endEpoch: Number(time?.endEpoch || 0),
    }))
    .filter((time) => time.startEpoch > 0 && time.endEpoch >= time.startEpoch)
    .sort((left, right) => left.index - right.index);
  const anchor = candidates[0];
  if (!anchor) return null;
  const targetIndex = dashcamSegmentIndex(segment);
  const expectedStart = anchor.startEpoch + (targetIndex - anchor.index) * DASHCAM_SEGMENT_SECONDS;
  const rawDuration = rawEnd - rawStart;
  const duration = rawDuration > 0 && rawDuration <= DASHCAM_REPLAY_TIME_TOLERANCE_SECONDS
    ? rawDuration
    : DASHCAM_SEGMENT_SECONDS;
  const useRawStart = rawStart > 0
    && Math.abs(rawStart - expectedStart) <= DASHCAM_REPLAY_TIME_TOLERANCE_SECONDS;
  const startEpoch = useRawStart ? rawStart : expectedStart;
  return { startEpoch, endEpoch: startEpoch + duration };
}

function formatDashcamReplayTitle(entry, segment) {
  const segmentName = compactDashcamSegmentName(segment);
  const time = normalizedDashcamReplayTime(entry, segment);
  const start = dashcamDateParts(time?.startEpoch);
  const end = dashcamDateParts(time?.endEpoch);
  if (start && end) {
    const timeLabel = `${start.time}–${end.time}`;
    return segmentName ? `${segmentName} · ${timeLabel}` : timeLabel;
  }
  return segmentName || `#${dashcamSegmentIndex(segment)}`;
}

let dashcamSegmentLoaderObserver = null;
function ensureDashcamSegmentLoaderObserver(scroller) {
  if (!scroller || !("IntersectionObserver" in window)) return null;
  if (dashcamSegmentLoaderObserver && dashcamSegmentLoaderObserver._root === scroller) {
    return dashcamSegmentLoaderObserver;
  }
  if (dashcamSegmentLoaderObserver) dashcamSegmentLoaderObserver.disconnect();
  dashcamSegmentLoaderObserver = new IntersectionObserver((entries) => {
    if (!isLogsPageActive()) return;
    entries.forEach((entry) => {
      if (!entry.isIntersecting) return;
      const route = entry.target.dataset?.route || "";
      if (!route || dashcamState.loadingSegments?.has(route)) return;
      loadDashcamSegments(route).catch(() => {});
    });
  }, { root: scroller, rootMargin: "240px 0px", threshold: 0.01 });
  dashcamSegmentLoaderObserver._root = scroller;
  return dashcamSegmentLoaderObserver;
}

function maybeLoadVisibleDashcamSegments(scroller = document.getElementById("dashcamRoutes")) {
  if (!scroller || !isLogsPageActive()) return;
  const observer = ensureDashcamSegmentLoaderObserver(scroller);
  if (observer) {
    scroller.querySelectorAll("[data-segment-loader]").forEach((loader) => {
      if (loader.dataset.observed === "1") return;
      loader.dataset.observed = "1";
      observer.observe(loader);
    });
    return;
  }
  // Fallback for environments without IntersectionObserver
  const hostRect = scroller.getBoundingClientRect();
  scroller.querySelectorAll("[data-segment-loader]").forEach((loader) => {
    const route = loader.dataset.route || "";
    if (!route || dashcamState.loadingSegments?.has(route)) return;
    const rect = loader.getBoundingClientRect();
    if (rect.top <= hostRect.bottom + 160 && rect.bottom >= hostRect.top - 40) {
      loadDashcamSegments(route).catch(() => {});
    }
  });
}

let segmentListPersistFrame = 0;
const segmentListPersistQueue = new Set();
function scheduleSegmentListScrollPersist(list) {
  if (!list) return;
  segmentListPersistQueue.add(list);
  if (segmentListPersistFrame) return;
  segmentListPersistFrame = requestAnimationFrame(() => {
    segmentListPersistFrame = 0;
    segmentListPersistQueue.forEach((node) => {
      if (node.isConnected) rememberDashcamSegmentScroll(node);
    });
    segmentListPersistQueue.clear();
  });
}

function dashcamSelectedForRoute(entry) {
  return dashcamSegmentsForRoute(entry).filter((segment) => dashcamState.selected.has(segment));
}

function dashcamSegmentReadStatusTag(segment) {
  return createLogsSegmentStatusTag(
    dashcamReadStateStore.statusFor(segment),
    {
      reading: getUIText("segment_reading", "Reading"),
      recent: getUIText("segment_recently_read", "Recently viewed"),
    },
  );
}

function dashcamSegmentReadStatusHtml(segment) {
  return dashcamSegmentReadStatusTag(segment)?.outerHTML || "";
}

function syncDashcamSegmentReadStatusUi() {
  const host = document.getElementById("dashcamRoutes");
  if (!host) return;
  host.querySelectorAll(".dashcam-segment-tile[data-segment]").forEach((tile) => {
    const statusHost = tile.querySelector(".dashcam-segment-read-status");
    if (!statusHost) return;
    const tag = dashcamSegmentReadStatusTag(tile.dataset.segment);
    statusHost.replaceChildren(...(tag ? [tag] : []));
    statusHost.hidden = !tag;
  });
}

function persistDashcamRecentSegment(segment) {
  const recentSegment = String(segment || "").trim();
  if (!recentSegment) return Promise.resolve(null);
  const write = dashcamReadStateWritePromise
    .catch(() => null)
    .then(() => postJson("/api/dashcam/read-state", { recentSegment }));
  dashcamReadStateWritePromise = write;
  return write;
}

function selectDashcamReadSegment(segment) {
  dashcamReadStateInteracted = true;
  const before = dashcamReadStateStore.snapshot();
  const result = dashcamReadStateStore.select(segment);
  const recentSegment = result.state.previousSegment;
  if (
    result.changed
    && recentSegment
    && recentSegment !== before.previousSegment
  ) {
    persistDashcamRecentSegment(recentSegment).catch(() => {});
  }
  return result;
}

function finishDashcamReadSegment() {
  const result = dashcamReadStateStore.finish();
  if (result.changed && result.state.previousSegment) {
    persistDashcamRecentSegment(result.state.previousSegment).catch(() => {});
  }
  return result;
}

function loadDashcamReadState() {
  if (dashcamReadStateLoadPromise) return dashcamReadStateLoadPromise;
  dashcamReadStateLoadPromise = getJson("/api/dashcam/read-state")
    .then((response) => {
      if (!dashcamReadStateInteracted) {
        dashcamReadStateStore.restoreRecent(response?.recentSegment);
      }
      return dashcamReadStateStore.snapshot();
    })
    .catch(() => dashcamReadStateStore.snapshot());
  return dashcamReadStateLoadPromise;
}

function dashcamSegmentTileHtml(route, segment, segmentIndex, options = {}) {
  const entry = options.entry || (dashcamState.routes || []).find((item) => item.route === route);
  const animate = options.animate === true;
  const routeAttr = escapeHtml(route);
  const segAttr = escapeHtml(segment);
  const timeLabel = escapeHtml(formatDashcamSegmentTimeLabel(entry, segment));
  const readStatus = dashcamSegmentReadStatusHtml(segment);
  const checked = dashcamState.selected.has(segment) ? " checked" : "";
  return `<div class="dashcam-segment-tile${animate ? " dashcam-segment-tile--append" : ""}" style="--i:${segmentIndex}" data-action="play" data-route="${routeAttr}" data-segment="${segAttr}">
    <div class="dashcam-segment-thumb">
      <img class="logs-lazy-img" loading="lazy" decoding="async" fetchpriority="low" data-src="${dashcamApiPath("thumbnail", segment)}" alt="">
      <label class="dashcam-segment-check" title="${escapeHtml(getUIText("select_all", "Select"))}" onclick="event.stopPropagation()">
        <input type="checkbox" data-action="select-segment" data-segment="${segAttr}"${checked}>
      </label>
    </div>
    <div class="dashcam-segment-body">
      <div class="dashcam-segment-topline">
        <div class="dashcam-segment-badge">${timeLabel}</div>
        <span class="dashcam-segment-read-status"${readStatus ? "" : " hidden"}>${readStatus}</span>
      </div>
      <div class="dashcam-segment-name">${segAttr}</div>
    </div>
    <button class="dashcam-menu-btn" type="button" data-action="segment-menu" data-route="${routeAttr}" data-segment="${segAttr}" aria-label="${escapeHtml(getUIText("segment_menu", "Segment menu"))}" title="${escapeHtml(getUIText("segment_menu", "Segment menu"))}">
      <svg viewBox="0 0 24 24"><path fill="currentColor" d="M12 8a2 2 0 1 0 0-4 2 2 0 0 0 0 4m0 2a2 2 0 1 0 0 4 2 2 0 0 0 0-4m0 6a2 2 0 1 0 0 4 2 2 0 0 0 0-4"/></svg>
    </button>
  </div>`;
}

function dashcamRouteCardHtml(entry, index = 0, options = {}) {
  const animate = options.animate !== false;
  const animateIndex = Number.isFinite(options.animateIndex) ? options.animateIndex : index;
  const route = String(entry.route || "");
  const renderKey = escapeHtml(dashcamRouteRenderKey(entry));
  const segments = dashcamSegmentsForRoute(entry);
  const segmentCount = dashcamSegmentCountForRoute(entry);
  const expanded = dashcamState.expanded.has(route);
  const representative = segments[0] || "";
  const routeAttr = escapeHtml(route);
  const drive = dashcamTimelines.get(route);
  const menuLabel = escapeHtml(getUIText("drive_menu", "Drive menu"));
  const preview = representative
    ? `<div class="dashcam-route-media">
        <div class="dashcam-route-preview" data-action="play" data-route="${routeAttr}">
          <img class="logs-lazy-img" loading="lazy" decoding="async" fetchpriority="low" data-src="${dashcamApiPath("preview", representative)}" data-fallback="${dashcamApiPath("thumbnail", representative)}" onerror="this.onerror=null;if(this.dataset.fallback)this.src=this.dataset.fallback;" alt="">
          <div class="dashcam-route-preview__shade"></div>
          <button class="dashcam-play-mark" type="button" data-action="play" data-route="${routeAttr}" aria-label="${escapeHtml(getUIText("play", "Play"))}">
            <svg viewBox="0 0 24 24" aria-hidden="true"><path fill="currentColor" d="M8 5v14l11-7z"/></svg>
          </button>
        </div>
      </div>`
    : "";

  return `<article class="dashcam-route-card drive-card${animate ? " ui-stagger-item" : ""}"${animate ? ` style="--i:${animateIndex}"` : ""} data-route-card="${routeAttr}" data-route-index="${index}" data-render-key="${renderKey}">
    ${preview}
    <div class="dashcam-route-main">
      <div class="drive-card__head">
        <div class="drive-card__when" data-action="play" data-route="${routeAttr}">
          <div class="dashcam-route-title">${escapeHtml(dashcamRouteWhen(entry))}</div>
          <div class="dashcam-route-subtitle">${escapeHtml(`${lengthLabel(segmentCount * DASHCAM_SEGMENT_SECONDS)} · ${dashcamRouteTitle(route)}`)}</div>
        </div>
        <button class="dashcam-menu-btn" type="button" data-action="route-menu" data-route="${routeAttr}" aria-label="${menuLabel}" title="${menuLabel}">
          <svg viewBox="0 0 24 24"><path fill="currentColor" d="M12 8a2 2 0 1 0 0-4 2 2 0 0 0 0 4m0 2a2 2 0 1 0 0 4 2 2 0 0 0 0-4m0 6a2 2 0 1 0 0 4 2 2 0 0 0 0-4"/></svg>
        </button>
      </div>
      <div class="drive-line" data-action="play-at" data-route="${routeAttr}" data-drive-line aria-hidden="true">${drive ? driveLineHtml(drive) : '<span class="drive-line__track"></span>'}</div>
      <div class="drive-card__counts" data-drive-counts>${dashcamDriveCountsHtml(drive)}</div>
      ${expanded ? dashcamSegmentsHtml(entry) : ""}
    </div>
  </article>`;
}

// The drive minute by minute, for picking files by hand.
function dashcamSegmentsHtml(entry) {
  const route = String(entry.route || "");
  const routeAttr = escapeHtml(route);
  const selected = dashcamSelectedForRoute(entry);
  const segmentCount = dashcamSegmentCountForRoute(entry);
  const allSelected = segmentCount > 0 && selected.length === segmentCount;
  const tiles = dashcamSegmentsForRoute(entry)
    .map((segment, segmentIndex) => dashcamSegmentTileHtml(route, segment, segmentIndex, { entry })).join("");
  const loader = dashcamRouteHasMoreSegments(entry)
    ? `<div class="dashcam-segment-loader${dashcamState.loadingSegments?.has(route) ? " is-loading" : ""}" data-segment-loader="1" data-route="${routeAttr}" aria-hidden="true"></div>`
    : "";
  return `<div class="dashcam-segments">
        <div class="dashcam-selection-row">
          <span class="dashcam-selection-count">${escapeHtml(getUIText("selected_count", "{count} selected", { count: selected.length }))}</span>
          <button class="smallBtn" type="button" data-action="select-route" data-route="${routeAttr}" data-selected="${allSelected ? "1" : "0"}">${escapeHtml(allSelected ? getUIText("deselect_all", "Deselect all") : getUIText("select_all", "Select all"))}</button>
          <button class="smallBtn" type="button" data-action="select-range" data-route="${routeAttr}">${escapeHtml(getUIText("select_range", "Select range"))}</button>
          <button class="smallBtn btn--filled" type="button" data-action="upload-selected" data-route="${routeAttr}" ${selected.length ? "" : "disabled"}>${escapeHtml(getUIText("upload_selected", "Upload selected"))}</button>
          <button class="smallBtn dashcam-segments__fold" type="button" data-action="toggle-route" data-route="${routeAttr}">${escapeHtml(getUIText("collapse", "Collapse"))}</button>
        </div>
        <div class="dashcam-segment-list">${tiles}${loader}</div>
      </div>`;
}

function dashcamRouteCard(route) {
  return Array.from(document.querySelectorAll("#dashcamRoutes [data-route-card]"))
    .find((node) => node.dataset.routeCard === route) || null;
}

// The cards on screen follow their drives' timelines; the others stop asking the comma.
function syncDashcamCardWatches() {
  const shown = new Set(isLogsPageActive()
    ? Array.from(document.querySelectorAll("#dashcamRoutes [data-route-card]"), (node) => node.dataset.routeCard) : []);
  dashcamCardWatches.forEach((stop, route) => {
    if (shown.has(route)) return;
    dashcamCardWatches.delete(route);
    stop();
  });
  shown.forEach((route) => {
    if (dashcamCardWatches.has(route)) return;
    dashcamCardWatches.set(route, dashcamTimelines.watch(route, (drive) => {
      const card = dashcamRouteCard(route);
      if (!card) return;
      card.querySelector("[data-drive-line]").innerHTML = driveLineHtml(drive);
      card.querySelector("[data-drive-counts]").innerHTML = dashcamDriveCountsHtml(drive);
    }));
  });
}

function renderDashcamRoutes(options = {}) {
  const host = document.getElementById("dashcamRoutes");
  if (!host) return;
  const animate = options.animate !== false;
  const preserve = options.preserve === true;
  const routes = dashcamState.routes || [];
  cancelDashcamRouteRender();
  if (!isLogsPageActive()) return;
  if (dashcamState.loading && !routes.length) {
    setDashcamStatus(getUIText("loading", "Loading..."));
    host.innerHTML = logsLoadingSkeletonHtml("dashcam");
    host.dataset.signature = "";
    host.dataset.renderCount = "0";
    return;
  }
  if (!routes.length) {
    host.innerHTML = logsEmptyStateHtml("dashcam");
    host.dataset.signature = "";
    host.dataset.renderCount = "0";
    setDashcamStatus("");
    return;
  }
  setDashcamStatus("");
  const view = dashcamWindowFor(host, routes);
  const nextSignature = `${dashcamState.signature || dashcamRoutesSignature(routes)}|${dashcamLayoutKey()}|${view.start}:${view.end}|${Math.round(view.topHeight)}:${Math.round(view.bottomHeight)}`;
  if (preserve && host.dataset.signature === nextSignature) {
    hydrateLogsLazyImages(host);
    syncDashcamCardWatches();
    return;
  }
  patchDashcamWindow(host, routes, view, {
    animate,
  });
  host.dataset.signature = nextSignature;
  host.dataset.renderCount = String(view.end - view.start);
  host.dataset.windowStart = String(view.start);
  host.dataset.windowEnd = String(view.end);
  dashcamState.windowStart = view.start;
  dashcamState.windowEnd = view.end;
  hydrateLogsLazyImages(host);
  syncDashcamCardWatches();
  requestAnimationFrame(() => {
    if (!isLogsPageActive()) return;
    if (measureDashcamRouteHeights(host) && !dashcamState.scrollBusy) scheduleDashcamWindowRender();
    maybeLoadVisibleDashcamSegments(host);
  });
}

function renderDashcamRoute(route) {
  const host = document.getElementById("dashcamRoutes");
  if (!host) return false;
  const routes = dashcamState.routes || [];
  const index = routes.findIndex((entry) => entry.route === route);
  if (index < 0) return false;

  const current = Array.from(host.querySelectorAll("[data-route-card]"))
    .find((node) => node.dataset.routeCard === route);
  if (!current) return false;

  const tpl = document.createElement("template");
  tpl.innerHTML = dashcamRouteCardHtml(routes[index], index, { animate: false });
  const nextMain = tpl.content.querySelector(".dashcam-route-main");
  const currentMain = current.querySelector(".dashcam-route-main");
  if (!nextMain || !currentMain) return false;

  currentMain.replaceWith(nextMain);
  current.dataset.renderKey = dashcamRouteRenderKey(routes[index]);
  hydrateLogsLazyImages(nextMain);
  requestAnimationFrame(() => {
    if (!isLogsPageActive()) return;
    if (measureDashcamRouteHeights(host)) scheduleDashcamWindowRender();
    maybeLoadVisibleDashcamSegments(host);
  });
  return true;
}

function updateDashcamRouteSelectionUi(route) {
  const host = document.getElementById("dashcamRoutes");
  if (!host) return false;
  const entry = (dashcamState.routes || []).find((item) => item.route === route);
  if (!entry) return false;

  const card = Array.from(host.querySelectorAll("[data-route-card]"))
    .find((node) => node.dataset.routeCard === route);
  if (!card) return false;

  const selected = dashcamSelectedForRoute(entry);
  const segmentCount = dashcamSegmentCountForRoute(entry);
  const allSelected = segmentCount > 0 && selected.length === segmentCount;

  const countEl = card.querySelector(".dashcam-selection-count");
  if (countEl) countEl.textContent = getUIText("selected_count", "{count} selected", { count: selected.length });

  const selectBtn = card.querySelector('[data-action="select-route"]');
  if (selectBtn) {
    selectBtn.dataset.selected = allSelected ? "1" : "0";
    selectBtn.textContent = allSelected
      ? getUIText("deselect_all", "Deselect all")
      : getUIText("select_all", "Select all");
  }

  const uploadBtn = card.querySelector('[data-action="upload-selected"]');
  if (uploadBtn) uploadBtn.disabled = selected.length === 0;

  card.querySelectorAll('input[data-action="select-segment"]').forEach((input) => {
    const segment = input.dataset.segment || "";
    input.checked = dashcamState.selected.has(segment);
  });
  card.dataset.renderKey = dashcamRouteRenderKey(entry);

  return true;
}

function updateDashcamSegmentLoaderUi(route, loading = false) {
  const host = document.getElementById("dashcamRoutes");
  const entry = (dashcamState.routes || []).find((item) => item.route === route);
  if (!host || !entry) return false;
  const card = Array.from(host.querySelectorAll("[data-route-card]"))
    .find((node) => node.dataset.routeCard === route);
  if (!card) return false;
  const loader = card.querySelector("[data-segment-loader]");
  if (!loader) return false;
  if (!dashcamRouteHasMoreSegments(entry)) {
    loader.remove();
    return true;
  }
  loader.classList.toggle("is-loading", Boolean(loading));
  return true;
}

function appendDashcamSegmentsToRoute(route, newSegments, startIndex = 0) {
  if (!newSegments.length) return false;
  const host = document.getElementById("dashcamRoutes");
  const entry = (dashcamState.routes || []).find((item) => item.route === route);
  if (!host || !entry) return false;
  const card = Array.from(host.querySelectorAll("[data-route-card]"))
    .find((node) => node.dataset.routeCard === route);
  const list = card?.querySelector(".dashcam-segment-list");
  if (!card || !list) return false;

  const scrollTop = list.scrollTop;
  const wasScrollable = list.scrollHeight > list.clientHeight + 1;
  const wasNearBottom = wasScrollable && (list.scrollHeight - list.scrollTop - list.clientHeight <= 48);
  const isScrolling = Boolean(dashcamState.scrollBusy);
  rememberDashcamSegmentScroll(list);
  const template = document.createElement("template");
  // Don't animate tile entry while the user is actively scrolling — the
  // simultaneous animation + scrollTop adjustment is what causes "shake".
  const animate = !isScrolling;
  template.innerHTML = newSegments
    .map((segment, offset) => dashcamSegmentTileHtml(route, segment, startIndex + offset, { animate, entry }))
    .join("");
  const loader = list.querySelector("[data-segment-loader]");
  list.insertBefore(template.content, loader || null);
  hydrateLogsLazyImages(list);
  updateDashcamRouteSelectionUi(route);
  updateDashcamSegmentLoaderUi(route, false);
  // Pin to bottom only when the user wasn't actively scrolling — otherwise
  // setting scrollTop fights inertia and produces a visible jump/shake.
  if (wasNearBottom && !isScrolling) {
    const nextTop = Math.max(0, list.scrollHeight - list.clientHeight);
    list.scrollTop = nextTop;
    rememberDashcamSegmentScroll(list);
  } else {
    // Preserve current position; browser will keep inertia smooth.
    list.scrollTop = scrollTop;
    rememberDashcamSegmentScroll(list);
  }
  card.dataset.renderKey = dashcamRouteRenderKey(entry);
  return true;
}

async function loadDashcamSegments(route) {
  if (!route || dashcamState.loadingSegments?.has(route)) return;
  const entry = (dashcamState.routes || []).find((item) => item.route === route);
  if (!entry || !dashcamRouteHasMoreSegments(entry)) return;
  const previousCount = dashcamSegmentsForRoute(entry).length;
  dashcamState.loadingSegments.add(route);
  markDashcamScrollBusy({ renderOnIdle: false });
  updateDashcamSegmentLoaderUi(route, true);

  try {
    const offset = dashcamSegmentNextOffset(entry);
    const json = await getJson(`/api/dashcam/segments/${encodeURIComponent(route)}?offset=${offset}&limit=${DASHCAM_SEGMENT_PAGE_SIZE}&sort=${dashcamSortDirection()}`);
    const current = (dashcamState.routes || []).find((item) => item.route === route);
    if (!current) return;
    const incoming = Array.isArray(json.segments) ? json.segments : [];
    const existing = new Set(dashcamSegmentsForRoute(current));
    const appended = incoming.filter((segment) => segment && !existing.has(segment));
    current.segmentFolders = mergeDashcamSegments(dashcamSegmentsForRoute(current), incoming);
    current.segmentTimes = { ...(current.segmentTimes || {}), ...(json.segmentTimes || {}) };
    current.segmentCount = Number.isFinite(Number(json.total)) ? Number(json.total) : dashcamSegmentCountForRoute(current);
    current.segmentsNextOffset = json.nextOffset == null ? current.segmentFolders.length : Number(json.nextOffset) || current.segmentFolders.length;
    current.segmentsHasMore = Boolean(json.hasMore);
    dashcamState.signature = dashcamRoutesSignature(dashcamState.routes);
    if (appended.length && appendDashcamSegmentsToRoute(route, appended, previousCount)) return;
  } catch (e) {
    if (isLogsPageActive()) {
      showAppToast(e.message || getUIText("dashcam_load_failed", "Failed to load dashcam list"), { tone: "error" });
    }
  } finally {
    dashcamState.loadingSegments.delete(route);
    updateDashcamSegmentLoaderUi(route, false);
    requestAnimationFrame(() => maybeLoadVisibleDashcamSegments());
  }
}

async function loadDashcamRoutes({ silent = false, append = false } = {}) {
  if (append && (!dashcamState.hasMore || dashcamState.loading || dashcamState.loadingMore)) return;
  const seq = ++dashcamState.loadSeq;
  if (append) {
    dashcamState.loadingMore = true;
    setDashcamLoadingMoreUi(true);
  } else if (!silent) {
    dashcamState.loading = true;
    dashcamState.loadingMore = false;
    setDashcamLoadingMoreUi(false);
    renderDashcamRoutes();
  }
  try {
    const offset = append ? (dashcamState.nextOffset || dashcamState.routes.length || 0) : 0;
    const currentCount = dashcamState.routes.length || 0;
    const routePageSize = dashcamRoutePageSize();
    const limit = append ? routePageSize : Math.max(routePageSize, currentCount || 0);
    const sort = dashcamSortDirection();
    const requested = new Map((dashcamState.routes || []).map((entry) => [entry.route, new Set(dashcamSegmentsForRoute(entry))]));
    const json = await getJson(`/api/dashcam/routes?offset=${offset}&limit=${limit}&segment_limit=${DASHCAM_SEGMENT_PAGE_SIZE}&sort=${sort}`);
    const incoming = Array.isArray(json.routes) ? json.routes : [];
    const fullLists = new Map();
    if (!append) {
      const loaded = new Map((dashcamState.routes || []).map((entry) => [entry.route, entry]));
      await Promise.all(incoming.map(async (entry) => {
        const existing = loaded.get(entry.route);
        if (existing && dashcamRouteNeedsFullList(entry, existing, sort)) {
          fullLists.set(entry.route, await fetchAllDashcamSegmentNames(entry.route));
        }
      }));
    }
    if (seq !== dashcamState.loadSeq) {
      if (append) {
        dashcamState.loadingMore = false;
        setDashcamLoadingMoreUi(false);
      }
      return;
    }
    if (!isLogsPageActive()) {
      dashcamState.loading = false;
      dashcamState.loadingMore = false;
      setDashcamLoadingMoreUi(false);
      return;
    }
    if (sort !== dashcamSortDirection()) {
      // The order changed while this was on its way: its pages and offsets no longer apply.
      dashcamState.loading = false;
      dashcamState.loadingMore = false;
      setDashcamLoadingMoreUi(false);
      if (!silent || append) return loadDashcamRoutes({ silent, append });
      return;
    }
    const existingRoutes = new Map((dashcamState.routes || []).map((entry) => [entry.route, entry]));
    const routes = append ? dashcamState.routes.concat(incoming) : incoming.map((entry) => {
      const existing = existingRoutes.get(entry.route);
      if (!existing) return entry;
      const names = fullLists.get(entry.route);
      const known = requested.get(entry.route);
      const current = dashcamSegmentsForRoute(existing);
      const changed = !known || current.length !== known.size || current.some((segment) => !known.has(segment));
      // Selected or paged in while this was on its way: newer than this page. The next refresh compares it again.
      if (changed && !names) return existing;
      const merged = refreshDashcamRoutePage(entry, existing, sort, names);
      if (!changed || !names?.length) return merged;
      const segmentFolders = mergeDashcamSegments(names, current.filter((segment) => !known?.has(segment)), sort);
      return { ...merged, segmentFolders, segmentCount: segmentFolders.length };
    });
    const nextSignature = dashcamRoutesSignature(routes);
    if (silent && nextSignature === dashcamState.signature) {
      dashcamState.loading = false;
      dashcamState.loadingMore = false;
      dashcamState.total = Number.isFinite(Number(json.total)) ? Number(json.total) : routes.length;
      dashcamState.nextOffset = json.nextOffset == null ? routes.length : Number(json.nextOffset) || routes.length;
      dashcamState.hasMore = Boolean(json.hasMore);
      setDashcamLoadingMoreUi(false);
      return;
    }
    const validRoutes = new Set(routes.map((entry) => entry.route));
    const validSegments = new Set(routes.flatMap((entry) => dashcamSegmentsForRoute(entry)));
    dashcamState.expanded = new Set(Array.from(dashcamState.expanded).filter((route) => validRoutes.has(route)));
    dashcamState.selected = new Set(Array.from(dashcamState.selected).filter((segment) => validSegments.has(segment)));
    dashcamState.routeHeights = Object.fromEntries(
      Object.entries(dashcamState.routeHeights || {}).filter(([route]) => validRoutes.has(route))
    );
    dashcamState.segmentScrollTops = Object.fromEntries(
      Object.entries(dashcamState.segmentScrollTops || {}).filter(([route]) => validRoutes.has(route))
    );
    routes.forEach((entry) => {
      const known = existingRoutes.get(entry.route);
      if (known && dashcamSegmentCountForRoute(known) !== dashcamSegmentCountForRoute(entry)) dashcamTimelines.refresh(entry.route);
    });
    dashcamState.routes = routes;
    dashcamState.signature = nextSignature;
    dashcamState.total = Number.isFinite(Number(json.total)) ? Number(json.total) : routes.length;
    dashcamState.nextOffset = json.nextOffset == null ? routes.length : Number(json.nextOffset) || routes.length;
    dashcamState.hasMore = Boolean(json.hasMore);
    dashcamState.loading = false;
    dashcamState.loadingMore = false;
    setDashcamLoadingMoreUi(false);
    renderDashcamRoutes({ animate: append });
    if (!silent && logsScrollTops.dashcam === 0) restoreLogsScrollTop("dashcam", { reset: true });
    requestAnimationFrame(() => {
      maybeLoadMoreDashcamRoutes();
      maybeLoadVisibleDashcamSegments();
    });
  } catch (e) {
    if (seq !== dashcamState.loadSeq) {
      if (append) {
        dashcamState.loadingMore = false;
        setDashcamLoadingMoreUi(false);
      }
      return;
    }
    dashcamState.loading = false;
    dashcamState.loadingMore = false;
    setDashcamLoadingMoreUi(false);
    if (!silent && isLogsPageActive()) {
      setDashcamStatus(`${getUIText("dashcam_load_failed", "Failed to load dashcam list")}: ${e.message || e}`, "error");
      showAppToast(e.message || getUIText("dashcam_load_failed", "Failed to load dashcam list"), { tone: "error" });
    }
  }
}

function startDashcamAutoRefresh() {
  if (dashcamState.refreshTimer) return;
  dashcamState.refreshTimer = window.setInterval(() => {
    if (CURRENT_PAGE !== "logs" || dashcamState.scrollBusy) return;
    if (logsActiveTab === "screen") loadScreenrecordVideos({ silent: true }).catch(() => {});
    else if (!dashcamState.loading && !dashcamState.loadingMore && !dashcamState.loadingSegments?.size) {
      loadDashcamRoutes({ silent: true }).catch(() => {});
    }
  }, 10000);
}

function markDashcamScrollBusy(options = {}) {
  const renderOnIdle = options.renderOnIdle !== false;
  dashcamState.scrollBusy = true;
  if (dashcamState.scrollTimer) window.clearTimeout(dashcamState.scrollTimer);
  dashcamState.scrollTimer = window.setTimeout(() => {
    dashcamState.scrollBusy = false;
    if (renderOnIdle && isLogsPageActive() && logsActiveTab === "dashcam") {
      const host = getLogsScroller("dashcam");
      if (dashcamWindowNeedsRender(host)) scheduleDashcamWindowRender();
    }
  }, 380);
}

/**
 * Plays a drive as one: from its start, from `segment`, or from the moment under a tap on its line (`share`, how far
 * along it was, and `reach`, how near a mark counts as on it).
 */
async function openDashcamPlayer(route, segment = "", { share = null, reach = 0 } = {}) {
  const entry = dashcamRouteEntry(route);
  if (!entry) return;
  const seq = ++dashcamPlayerSeq;
  const drive = dashcamTimelines.get(route);
  let names = dashcamSegmentsForRoute(entry);
  if (!drive && dashcamRouteHasMoreSegments(entry)) {
    names = await fetchAllDashcamSegmentNames(route).catch(() => names);
    if (seq !== dashcamPlayerSeq || !isLogsPageActive()) return;
  }
  const times = (dashcamRouteEntry(route) || entry).segmentTimes || {};
  openDrivePlayer({
    route,
    segments: mergeDashcamSegments(names, [], "asc"),
    startEpochs: Object.fromEntries(Object.entries(times).map(([name, time]) => [name, Number(time?.startEpoch || 0)])),
    startSegment: segment,
    startTime: share === null ? 0 : drive ? momentAt(drive, share, reach) : share * names.length * 60,
    feed: dashcamTimelines,
    videoUrl: (name) => dashcamApiPath("video", name),
    thumbnailUrl: (name) => dashcamApiPath("thumbnail", name),
    onSegment: selectDashcamReadSegment,
    onClose: finishDashcamReadSegment,
    onSend: sendDashcamScene,
    onShare: shareDashcamScene,
    onMenu: (scene, player) => showDashcamRouteMenu(route, { scene, closePlayer: player.close }),
  });
}

function dashcamSceneRange(scene, start = scene.start, end = scene.end) {
  const [from, to] = [start, end].map((at) => epochAt(scene.drive, at));
  return from > 0 ? `${dayLabel(from)} ${clockLabel(from)} – ${clockLabel(to)}`
    : `${formatElapsed(start, scene.drive.duration)} – ${formatElapsed(end, scene.drive.duration)}`;
}

// The logs of the (at most two) minutes that hold the 30 s on both sides of the moment on screen, with that moment.
function sendDashcamScene(scene) {
  const { item } = scene;
  const time = item.endEpoch > 0 && scene.length > 0 ? { endEpoch: item.endEpoch } : item.epoch > 0 ? { startEpoch: item.epoch } : null;
  return uploadDashcamSegments(scene.segments, {
    sceneLabel: dashcamSceneRange(scene),
    sceneSegment: item.segment,
    problemAt: uploadProblemAt(item.segment, scene.playedAt, scene.length || item.duration, time),
  });
}

// How long the browser plays a segment for. Asking also has the comma make the MP4 a share is cut from.
function dashcamVideoLength(segment) {
  return new Promise((resolve) => {
    const video = document.createElement("video");
    const done = (length) => {
      clearTimeout(timer);
      video.removeAttribute("src");
      video.load();
      resolve(length);
    };
    const timer = setTimeout(() => done(0), DASHCAM_VIDEO_LENGTH_WAIT_MS);
    video.preload = "metadata";
    video.muted = true;
    video.addEventListener("loadedmetadata", () => done(Number.isFinite(video.duration) ? video.duration : 0), { once: true });
    video.addEventListener("error", () => { if (video.getAttribute("src")) done(0); }, { once: true });
    video.src = dashcamApiPath("video", segment);
  });
}

async function shareDashcamScene(scene, { isOpen }) {
  const { drive, segments } = scene;
  const lengths = await Promise.all(segments.map((name) => (name === scene.item.segment && scene.length > 0
    ? scene.length : dashcamVideoLength(name))));
  if (!isOpen()) return undefined;     // the player was closed meanwhile
  const place = scenePlace(segments, lengths, scene.item.segment, scene.playedAt);
  if (!place) throw new Error(getUIText("drive_no_video", "This minute has no video."));
  const onDrive = (at) => (place.nextSegment && at > place.duration
    ? timeIn(drive, place.nextSegment, at - place.duration) : timeIn(drive, place.segment, at)).time;
  return openClipShareSheet({
    segment: place.segment,
    nextSegment: place.nextSegment,
    nextDuration: place.nextDuration,
    currentTime: place.currentTime,
    duration: place.duration,
    length: DASHCAM_SCENE_SHARE_SECONDS,
    titleFor: (start, end) => dashcamSceneRange(scene, onDrive(start), onDrive(end)),
    host: document.body,
  });
}

dashcamReadStateStore.subscribe(syncDashcamSegmentReadStatusUi);

async function openDashcamDriveReplay(route, segment) {
  const requestId = ++dashcamState.replayLoadSeq;
  const replay = window.SsikssikVisionReplay;
  if (!replay?.start) {
    showAppToast(getUIText("replay_unavailable", "Drive replay is not available in this browser."), { tone: "error" });
    return;
  }
  const entry = (dashcamState.routes || []).find((item) => item.route === route);
  const segments = mergeDashcamSegments(dashcamSegmentsForRoute(entry), [], "asc");
  const titleForSegment = (target) => formatDashcamReplayTitle(entry, target);
  const startPromise = replay.start({
    route,
    segment,
    segments,
    title: titleForSegment(segment),
    titleForSegment,
  });
  fetchAllDashcamSegmentNames(route).then((allSegments) => {
    if (requestId !== dashcamState.replayLoadSeq || !replay.isActive?.()) return;
    replay.updateSegments?.(mergeDashcamSegments(allSegments, [], "asc"), route);
  }).catch(() => {});
  await startPromise;
}

function dashcamUploadSummaryLabel(stats) {
  const fileCount = Number(stats?.files || 0);
  const bytes = Number(stats?.bytes || 0);
  const fileLabel = fileCount > 0
    ? getUIText("upload_file_count", "{count} files", { count: fileCount })
    : getUIText("upload_files_unknown", "files unknown");
  const sizeLabel = bytes > 0 ? formatLogBytes(bytes) : getUIText("upload_size_unknown", "size unknown");
  return `${fileLabel} · ${sizeLabel}`;
}

function dashcamUploadConfirmHtml(stats) {
  const segmentCountLabel = getUIText("upload_segment_count", "{count} segments", {
    count: Number(stats?.segments || 0),
  });
  const qcameraLabel = getUIText("upload_kind_count", "{name} {count}", {
    name: "qcamera",
    count: Number(stats?.qcamera || 0),
  });
  const rlogLabel = getUIText("upload_kind_count", "{name} {count}", {
    name: "rlog",
    count: Number(stats?.rlog || 0),
  });
  const otherCount = Number(stats?.files || 0) - Number(stats?.qcamera || 0) - Number(stats?.rlog || 0);
  const kindsLabel = `${qcameraLabel} · ${rlogLabel}` + (otherCount > 0
    ? ` · ${getUIText("upload_other_count", "Other {count}", { count: otherCount })}` : "");
  const totalCountLabel = getUIText("upload_total_count", "{count} files total", {
    count: Number(stats?.files || 0),
  });
  const bytes = Number(stats?.bytes || 0);
  const sizeLabel = bytes > 0 ? formatLogBytes(bytes) : getUIText("upload_size_unknown", "size unknown");
  return `<section class="app-dialog__uploadBrief" aria-label="${escapeHtml(getUIText("upload_summary_label", "Upload summary"))}">
    <div class="app-dialog__uploadBriefCopy">
      <strong class="app-dialog__uploadBriefTitle">${escapeHtml(segmentCountLabel)}</strong>
      <span class="app-dialog__uploadBriefKinds">${escapeHtml(kindsLabel)}</span>
    </div>
    <div class="app-dialog__uploadBriefAmount">
      <strong>${escapeHtml(sizeLabel)}</strong>
      <span>${escapeHtml(totalCountLabel)}</span>
    </div>
  </section>`;
}

function shareOptionHtml() {
  return `<label class="app-dialog__reasonAt"><input id="dashcamShare" type="checkbox" checked>
      <span>${escapeHtml(getUIText("upload_share_week", "Create 7-day links. Anyone with a link can download that segment’s rlog (including location) and qcamera only."))}</span>
    </label>`;
}

function dashcamUploadResultHtml(result) {
  const results = Array.isArray(result?.results) ? result.results : [];
  const stats = dashcamUploadStats(results);
  const failedResults = results.filter((item) => item?.ok !== true);
  const hasLink = (item) => item?.ok === true && /^https:\/\/logs\.ssikssik\.synology\.me\/s\/[A-Za-z0-9_-]{43}$/.test(item.shareUrl);
  const missingLink = result?.share && results.some((item) => item?.ok && !hasLink(item));
  const visibleResults = result?.share || results.length <= DASHCAM_UPLOAD_RESULT_VISIBLE_LIMIT
    ? results
    : failedResults.slice(0, DASHCAM_UPLOAD_RESULT_VISIBLE_LIMIT);
  const hiddenFailureCount = Math.max(0, failedResults.length - visibleResults.length);
  const segmentRows = visibleResults
    .map((item) => {
      const ok = item?.ok === true;
      const status = ok
        ? getUIText("upload_status_complete", "Complete")
        : getUIText("upload_status_failed", "Failed");
      return `<div class="app-dialog__metaResult">
        <code class="app-dialog__metaCode">${escapeHtml(String(item?.segment || ""))}</code>
        ${hasLink(item)
          ? `<a class="app-dialog__metaState" data-tone="success" href="${escapeHtml(item.shareUrl)}" target="_blank" rel="noreferrer noopener">OK · Open ↗</a>`
          : `<span class="app-dialog__metaState" data-tone="${ok ? "success" : "error"}">${escapeHtml(status)}</span>`}
      </div>`;
    })
    .join("");
  const overflowRow = hiddenFailureCount > 0
    ? `<div class="app-dialog__metaOverflow">${escapeHtml(getUIText("upload_more_failed", "{count} more failed", {
      count: hiddenFailureCount,
    }))}</div>`
    : "";
  const resultList = segmentRows || overflowRow
    ? `<div class="app-dialog__metaResultList">${segmentRows}${overflowRow}</div>`
    : "";
  const qcameraLabel = getUIText("upload_kind_count", "{name} {count}", {
    name: "qcamera",
    count: Number(stats.qcamera || 0),
  });
  const rlogLabel = getUIText("upload_kind_count", "{name} {count}", {
    name: "rlog",
    count: Number(stats.rlog || 0),
  });
  return `<div class="app-dialog__metaList">
    <div class="app-dialog__metaLine">${escapeHtml(getUIText("upload_complete_count", "Upload complete {uploaded}/{total}", {
      uploaded: Number(result?.uploaded || 0),
      total: Number(result?.total || 0),
    }))}</div>
    ${result?.note ? `<div class="app-dialog__metaLine">${escapeHtml(result.note)}</div>` : ""}
    ${result?.shareExpiresAt ? `<div class="app-dialog__metaLine">${escapeHtml(getUIText("upload_expires", "Expires {date}", { date: result.shareExpiresAt }))}</div>` : ""}
    ${missingLink ? `<div class="app-dialog__metaLine">${escapeHtml(getUIText("upload_share_missing", "Some links are unavailable. Check the NAS receiver version."))}</div>` : ""}
    ${resultList}
    <div class="app-dialog__metaSummary">
      <span>${escapeHtml(qcameraLabel)}</span>
      <span>${escapeHtml(rlogLabel)}</span>
      <strong>${escapeHtml(dashcamUploadSummaryLabel(stats))}</strong>
    </div>
  </div>`;
}

async function showDashcamUploadResult(result) {
  const text = String(result?.shareText || result?.message || "").trim();
  await openAppDialog({
    mode: "choice",
    title: getUIText("log_upload_result", "Upload Result"),
    html: true,
    messageHtml: dashcamUploadResultHtml(result),
    cancelLabel: getUIText("close", "Close"),
    copyText: text,
    copyLabel: getUIText("copy", "Copy"),
  });
}

function makeDashcamUploadCanceledError() {
  const error = new Error(getUIText("upload_canceled", "Upload canceled"));
  error.name = "DashcamUploadCanceled";
  return error;
}

function isDashcamUploadCanceledError(error) {
  return error?.name === "DashcamUploadCanceled" || /cancell?ed/i.test(String(error?.message || ""));
}

async function cancelDashcamUploadJob(jobId) {
  if (!jobId) return null;
  return postJson("/api/dashcam/upload/cancel", { id: jobId });
}

const DASHCAM_UPLOAD_PHASE_TEXT = Object.freeze({
  queued: ["upload_phase_queued", "Waiting to upload"],
  preparing: ["upload_phase_preparing", "Preparing files"],
  uploading: ["upload_phase_uploading", "Uploading files"],
  notifying: ["upload_phase_notifying", "Sending completion notice"],
  canceling: ["upload_phase_canceling", "Canceling upload"],
  complete: ["upload_phase_complete", "Upload complete"],
  canceled: ["upload_phase_canceled", "Upload canceled"],
  failed: ["upload_phase_failed", "Upload failed"],
});

function dashcamUploadPhaseLabel(phase, status = "") {
  let normalized = String(phase || "").trim().toLowerCase();
  if (!DASHCAM_UPLOAD_PHASE_TEXT[normalized]) {
    normalized = status === "failed"
      ? "failed"
      : status === "canceled"
        ? "canceled"
        : status === "done"
          ? "complete"
          : "uploading";
  }
  const [key, fallback] = DASHCAM_UPLOAD_PHASE_TEXT[normalized];
  return getUIText(key, fallback);
}

function dashcamUploadProgressView(snapshot = {}, totalFallback = 0, stats = null, stateOverride = null) {
  const current = Math.max(0, Number(snapshot.step_current || 0));
  const total = Math.max(0, Number(snapshot.step_total || totalFallback || 0));
  const phase = String(snapshot.phase || "preparing").trim().toLowerCase();
  const progressState = stateOverride || dashcamUploadProgressState(snapshot);
  const showSegmentCount = total > 0 && (phase === "queued" || phase === "preparing" || phase === "uploading");
  const segmentLabel = showSegmentCount
    ? getUIText("upload_segment_progress", "Segments {current}/{total}", { current, total })
    : "";
  const message = [
    dashcamUploadPhaseLabel(phase, snapshot.status),
    segmentLabel,
  ].filter(Boolean).join(" · ");
  const bytesCurrent = Math.max(0, Number(snapshot.bytes_current || 0));
  const bytesTotal = Math.max(0, Number(snapshot.bytes_total || stats?.bytes || 0));
  const bytesPerSecond = Math.max(0, Number(snapshot.bytes_per_second || 0));
  const isPreparing = phase === "queued" || phase === "preparing";
  let summary = stats ? dashcamUploadSummaryLabel(stats) : getUIText("loading", "Loading...");
  if (!isPreparing && bytesTotal > 0) {
    summary = `${formatLogBytes(Math.min(bytesCurrent, bytesTotal))} / ${formatLogBytes(bytesTotal)}`;
    if (bytesPerSecond > 0) summary += ` · ${formatLogBytes(bytesPerSecond)}/s`;
  }
  return {
    message,
    progressState,
    summary,
  };
}

function openDashcamUploadProgress(total, stats = null, options = {}) {
  const openedAt = Date.now();
  const model = createDashcamUploadProgressModel();
  const initialSnapshot = {
    phase: "queued",
    step_current: 0,
    step_total: total,
    progress: 0,
  };
  const initialState = model.update(initialSnapshot);
  const initial = dashcamUploadProgressView(
    initialSnapshot,
    total,
    stats,
    initialState.progressState,
  );
  const dialog = openAppProgressDialog({
    title: getUIText("log_uploading", "Uploading logs"),
    message: initial.message,
    progressState: initial.progressState,
    progressLabel: getUIText("upload_progress_label", "Upload progress"),
    summary: initial.summary,
    cancelLabel: options.cancelLabel || getUIText("cancel", "Cancel"),
    cancelingLabel: getUIText("upload_canceling", "Canceling..."),
    onCancel: options.onCancel,
  });
  return Object.freeze({
    completion: dialog.completion,
    setCancelHandler: dialog.setCancelHandler,
    setCanceling: dialog.setCanceling,
    setMessage: dialog.setMessage,
    setProgressState: dialog.setProgressState,
    update(snapshot, totalFallback = total) {
      const modelState = model.update(snapshot);
      if (!modelState.accepted) return;
      const view = dashcamUploadProgressView(
        snapshot,
        totalFallback,
        stats,
        modelState.progressState,
      );
      dialog.setMessage(view.message);
      dialog.setProgressState(view.progressState);
      dialog.setSummary(view.summary);
    },
    setSummary(nextStats) {
      const summary = typeof nextStats === "string"
        ? nextStats
        : nextStats
          ? dashcamUploadSummaryLabel(nextStats)
          : "";
      dialog.setSummary(summary);
    },
    async settle() {
      const remaining = DASHCAM_UPLOAD_PROGRESS_MIN_VISIBLE_MS - (Date.now() - openedAt);
      if (remaining > 0) await waitMs(remaining);
      await waitMs(DASHCAM_UPLOAD_PROGRESS_FINISH_HOLD_MS);
    },
    close: dialog.close,
  });
}

function rememberDashcamUploadJob(jobId) {
  dashcamUploadActiveJobId = jobId || null;
  try {
    if (jobId) localStorage.setItem(DASHCAM_UPLOAD_JOB_STORAGE_KEY, jobId);
  } catch {}
}

function clearRememberedDashcamUploadJob(jobId = null) {
  if (!jobId || dashcamUploadActiveJobId === jobId) dashcamUploadActiveJobId = null;
  try {
    const saved = localStorage.getItem(DASHCAM_UPLOAD_JOB_STORAGE_KEY);
    if (!jobId || saved === jobId) localStorage.removeItem(DASHCAM_UPLOAD_JOB_STORAGE_KEY);
  } catch {}
}

function getRememberedDashcamUploadJob() {
  try {
    return localStorage.getItem(DASHCAM_UPLOAD_JOB_STORAGE_KEY) || "";
  } catch {
    return "";
  }
}

async function pollDashcamUploadJob(jobId, progress, totalFallback = 0) {
  let snapshot = null;
  while (jobId) {
    snapshot = await getJson(`/api/dashcam/upload/job?id=${encodeURIComponent(jobId)}`);
    progress.update(snapshot, totalFallback);
    if (snapshot.status === "canceled" || snapshot.result?.canceled) {
      throw makeDashcamUploadCanceledError();
    }
    if (snapshot.done) break;
    await waitMs(DASHCAM_UPLOAD_POLL_INTERVAL_MS);
  }

  const result = snapshot?.result || {};
  if (result.canceled) throw makeDashcamUploadCanceledError();
  if (!result || !Array.isArray(result.results)) {
    throw new Error(snapshot?.error || getUIText("error", "Error"));
  }
  return result;
}

async function resumeDashcamUploadJobIfNeeded(options = {}) {
  if (dashcamUploadResumePromise) return dashcamUploadResumePromise;
  const jobId = getRememberedDashcamUploadJob();
  const force = options.force === true;
  if (!jobId || (!force && jobId === dashcamUploadActiveJobId)) return null;

  dashcamUploadResumePromise = (async () => {
    let snapshot = null;
    try {
      snapshot = await getJson(`/api/dashcam/upload/job?id=${encodeURIComponent(jobId)}`);
    } catch {
      clearRememberedDashcamUploadJob(jobId);
      dashcamUploadResumePromise = null;
      return null;
    }

    if (snapshot.done) {
      clearRememberedDashcamUploadJob(jobId);
      if (snapshot.result?.results) await showDashcamUploadResult(snapshot.result);
      dashcamUploadResumePromise = null;
      return snapshot.result || null;
    }

    rememberDashcamUploadJob(jobId);
    const total = Number(snapshot.step_total || 0);
    let cancelRequested = false;
    const progress = openDashcamUploadProgress(total, null, {
      onCancel: async () => {
        cancelRequested = true;
        const cancelSnapshot = await cancelDashcamUploadJob(jobId);
        progress.update(cancelSnapshot, total);
      },
    });
    let activityId = typeof beginAppActivity === "function"
      ? beginAppActivity("logs", getUIText("log_uploading", "Uploading logs"))
      : null;

    try {
      progress.update(snapshot, total);
      const result = await pollDashcamUploadJob(jobId, progress, total);
      clearRememberedDashcamUploadJob(jobId);
      const resultStats = dashcamUploadStats(result.results || []);
      progress.update({
        phase: result.ok ? "complete" : "failed",
        status: result.ok ? "done" : "failed",
        step_current: Number(result.uploaded || 0),
        step_total: Number(result.total || total),
        progress: result.ok ? 100 : null,
        bytes_current: resultStats.bytes,
        bytes_total: resultStats.bytes,
      }, total);
      progress.setSummary(resultStats);
      await progress.settle();
      showAppToast(getUIText("upload_complete_count", "Upload complete {uploaded}/{total}", {
        uploaded: result.uploaded || 0,
        total: result.total || total,
      }), { tone: result.ok ? "default" : "error", duration: 3600 });
      await progress.close();
      if (activityId && typeof endAppActivity === "function") {
        endAppActivity(activityId);
        activityId = null;
      }
      await showDashcamUploadResult(result);
      return result;
    } catch (e) {
      progress.close();
      clearRememberedDashcamUploadJob(jobId);
      if (isDashcamUploadCanceledError(e)) {
        showAppToast(getUIText("upload_canceled", "Upload canceled"), { duration: 2600 });
      } else {
        showAppToast(`${getUIText("log_upload", "Upload Logs")} ${getUIText("error", "Error")}: ${e.message || e}`, { tone: "error", duration: 4200 });
      }
      return null;
    } finally {
      if (activityId && typeof endAppActivity === "function") endAppActivity(activityId);
      if (dashcamUploadActiveJobId === jobId) dashcamUploadActiveJobId = null;
      dashcamUploadResumePromise = null;
    }
  })();

  return dashcamUploadResumePromise;
}

async function uploadDashcamSegments(segments, options = {}) {
  if (dashcamUploadActiveJobId) {
    showAppToast(getUIText("upload_already_running", "Upload already running."), { tone: "error", duration: 3200 });
    return;
  }
  if (getRememberedDashcamUploadJob()) {
    resumeDashcamUploadJobIfNeeded().catch(() => {});
    return;
  }

  let targets = Array.from(new Set(segments || [])).filter(Boolean);
  if (!targets.length) {
    showAppToast(getUIText("no_selected_segments", "No segments selected."), { tone: "error" });
    return;
  }
  let uploadStats = {
    segments: targets.length,
    segmentNames: targets,
    files: 0,
    qcamera: 0,
    rlog: 0,
    bytes: 0,
  };
  let includeAllFiles = false;
  const target = "web";
  let share = false;
  let reason = null;
  if (options.confirm !== false) {
    let reasonSupported = false;
    // A scene is always sent as the player offers it; which files to send is asked only for segments picked by hand.
    const scope = options.sceneLabel ? "default" : await openAppDialog({
      mode: "choice",
      title: getUIText("log_upload", "Upload Logs"),
      message: getUIText("upload_scope_help", "Choose which files to send. All files includes ecamera, fcamera and other files in the selected folders, and may take longer."),
      choiceLayout: "list",
      choices: [
        { label: getUIText("upload_scope_default", "Default: qcamera + rlog"), value: "default", current: true },
        { label: getUIText("upload_scope_all", "All files in selected folders"), value: "all" },
      ],
    });
    if (scope !== "default" && scope !== "all") return;
    includeAllFiles = scope === "all";
    try {
      const summarize = () => postJson("/api/dashcam/upload/summary", { segments: targets, includeAllFiles });
      let summary;
      try {
        summary = await summarize();
      } catch (error) {
        // The minute beside the scene may have no complete log; the scene's own minute still goes.
        if (!options.sceneSegment || targets.length < 2) throw error;
        targets = [options.sceneSegment];
        summary = await summarize();
      }
      if (!Array.isArray(summary?.summaries) || summary.summaries.length !== targets.length) {
        throw new Error(getUIText("upload_summary_unavailable", "Upload information is unavailable."));
      }
      uploadStats = dashcamUploadStats(summary.summaries);
      reasonSupported = summary.reasonSupported === true;
    } catch (error) {
      showAppToast(`${getUIText("log_upload", "Upload Logs")} ${getUIText("error", "Error")}: ${error?.message || error}`, {
        tone: "error",
        duration: 4200,
      });
      return;
    }
    const problemAt = options.problemAt || null;
    const reasonHtml = reasonSupported
      ? uploadReasonFormHtml({
        at: problemAt,
        escapeHtml,
        getUIText,
        formatClock: (epoch) => dashcamDateParts(epoch)?.time || "",
      })
      : "";
    const confirmed = appConfirm("", {
      title: getUIText("log_upload", "Upload Logs"),
      html: true,
      messageHtml: (options.sceneLabel ? `<p class="drive-send__scene">${escapeHtml(options.sceneLabel)}</p>` : "")
        + dashcamUploadConfirmHtml(uploadStats) + reasonHtml + shareOptionHtml(),
      confirmLabel: getUIText("upload_send", "Send"),
    });
    // The dialog body is filled synchronously, so the form can be wired before anyone touches it.
    const readReason = reasonSupported
      ? bindUploadReasonForm(document.getElementById("appDialogBody"), problemAt)
      : () => null;
    const shareField = document.getElementById("dashcamShare");
    const ok = await confirmed;
    if (!ok) return;
    share = shareField?.checked === true;
    reason = readReason();
  }
  const silentProgress = {
    setCancelHandler() {},
    setCanceling() {},
    setMessage() {},
    setProgressState() {},
    update() {},
    setSummary() {},
    settle() {
      return Promise.resolve();
    },
    close() {
      return Promise.resolve();
    },
  };
  let cancelRequested = false;
  const progress = options.showProgress === false
    ? silentProgress
    : openDashcamUploadProgress(targets.length, uploadStats, {
      onCancel: async () => {
        cancelRequested = true;
        if (jobId) {
          const cancelSnapshot = await cancelDashcamUploadJob(jobId);
          progress.update(cancelSnapshot, targets.length);
        } else {
          progress.update({
            phase: "canceling",
            step_current: 0,
            step_total: targets.length,
            progress: null,
          }, targets.length);
        }
      },
    });
  let activityId = options.showProgress !== false && typeof beginAppActivity === "function"
    ? beginAppActivity("logs", getUIText("log_uploading", "Uploading logs"))
    : null;
  let jobId = null;
  try {
    progress.update({
      phase: "preparing",
      step_current: 0,
      step_total: targets.length,
      progress: null,
    }, targets.length);
    if (cancelRequested) throw makeDashcamUploadCanceledError();
    const started = await postJson("/api/dashcam/upload/start", { segments: targets, includeAllFiles, target, share, ...(reason ? { reason } : {}) });
    jobId = started.job_id;
    rememberDashcamUploadJob(jobId);
    if (cancelRequested) {
      await cancelDashcamUploadJob(jobId);
      throw makeDashcamUploadCanceledError();
    }
    const result = await pollDashcamUploadJob(jobId, progress, targets.length);
    clearRememberedDashcamUploadJob(jobId);
    const resultStats = dashcamUploadStats(result.results || []);
    progress.update({
      phase: result.ok ? "complete" : "failed",
      status: result.ok ? "done" : "failed",
      step_current: Number(result.uploaded || 0),
      step_total: Number(result.total || targets.length),
      progress: result.ok ? 100 : null,
      bytes_current: resultStats.bytes,
      bytes_total: resultStats.bytes,
    }, targets.length);
    progress.setSummary(resultStats);
    await progress.settle();
    const message = getUIText("upload_complete_count", "Upload complete {uploaded}/{total}", {
      uploaded: result.uploaded || 0,
      total: result.total || targets.length,
    });
    if (options.showSuccessToast !== false) {
      showAppToast(message, {
        tone: result.ok ? "default" : "error",
        duration: Number(options.toastDuration) || 3600,
      });
    }
    await progress.close();
    if (activityId && typeof endAppActivity === "function") {
      endAppActivity(activityId);
      activityId = null;
    }
    if (options.showResult !== false) await showDashcamUploadResult(result);
  } catch (e) {
    progress.close();
    if (jobId) clearRememberedDashcamUploadJob(jobId);
    const runningJobId = e?.payload?.job_id || e?.payload?.job?.id || null;
    if (runningJobId) {
      rememberDashcamUploadJob(runningJobId);
      showAppToast(getUIText("upload_already_running", "Upload already running"), { tone: "error", duration: 3200 });
      resumeDashcamUploadJobIfNeeded({ force: true }).catch(() => {});
    } else if (isDashcamUploadCanceledError(e)) {
      showAppToast(getUIText("upload_canceled", "Upload canceled"), { duration: 2600 });
    } else {
      showAppToast(`${getUIText("log_upload", "Upload Logs")} ${getUIText("error", "Error")}: ${e.message || e}`, {
        tone: "error",
        duration: Number(options.toastDuration) || 4200,
      });
    }
  } finally {
    if (activityId && typeof endAppActivity === "function") endAppActivity(activityId);
    if (jobId && dashcamUploadActiveJobId === jobId) dashcamUploadActiveJobId = null;
  }
}

async function uploadRecentDashcamSegments(limit) {
  const count = Number(limit);
  if (![2, 5, 10].includes(count)) return;
  try {
    const payload = await getJson(`/api/dashcam/recent?limit=${count}`);
    const segments = Array.isArray(payload?.segments) ? payload.segments : [];
    if (!segments.length) {
      showAppToast(getUIText("no_completed_logs", "No completed logs available."), { tone: "error" });
      return;
    }
    await uploadDashcamSegments(segments);
  } catch (error) {
    showAppToast(`${getUIText("recent_log_upload", "Upload recent logs")}: ${error.message || error}`, {
      tone: "error",
      duration: 4200,
    });
  }
}

async function showDashcamSegmentMenu(route, segment, options = {}) {
  const entry = dashcamRouteEntry(route);
  const timeLabel = formatDashcamSegmentTimeLabel(entry, segment);
  const fullTime = formatDashcamSegmentFullTime(entry, segment);
  const message = fullTime ? `${segment}\n${fullTime}` : segment;
  const selected = await openAppDialog({
    mode: "choice",
    title: timeLabel,
    message,
    choiceLayout: "list",
    choices: [
      ...(options.closePlayer ? [] : [{ label: getUIText("play", "Play"), value: "play" }]),
      { label: getUIText("drive_replay", "Replay"), value: "drive_replay" },
      { label: getUIText("log_upload", "Upload Logs"), value: "upload" },
      { label: dashcamDownloadLabel(), value: "download_range" },
      { label: `fcamera ${getUIText("download", "Download")}`, value: "download_road" },
      { label: `ecamera ${getUIText("download", "Download")}`, value: "download_wide" },
      { label: `dcamera ${getUIText("download", "Download")}`, value: "download_driver" },
      { label: `qcamera ${getUIText("download", "Download")}`, value: "download_qcamera" },
      { label: `qcamera MP4 ${getUIText("download", "Download")}`, value: "video_mp4" },
      { label: `rlog ${getUIText("download", "Download")}`, value: "download_rlog" },
      { label: `qlog ${getUIText("download", "Download")}`, value: "download_qlog" },
    ],
  });
  if (selected === "drive_replay") {
    options.closePlayer?.();
    await openDashcamDriveReplay(route, segment);
  } else if (selected === "play") await openDashcamPlayer(route, segment);
  else if (selected === "upload") await uploadDashcamSegments([segment]);
  else if (selected === "download_range") {
    await openDashcamDownload({
      bounds: dashcamDownloadBounds([dashcamSegmentTime(entry, segment)]),
      source: segment,
    });
  }
  else if (selected === "video_mp4") window.open(`${dashcamApiPath("video", segment)}?download=1`, "_blank", "noopener");
  else if (selected?.startsWith?.("download_")) {
    const kind = selected.replace("download_", "");
    window.open(dashcamApiPath(`download/${encodeURIComponent(segment)}`, kind), "_blank", "noopener");
  }
}

// Parse a range expression like "1, 1-2, 1,2,3,4" into a Set of segment indices.
// Supports single numbers and "a-b" / "a~b" ranges (a>b is auto-swapped).
function parseDashcamRangeInput(input) {
  const out = new Set();
  String(input || "").split(",").forEach((token) => {
    const t = token.trim();
    if (!t) return;
    const single = t.match(/^(\d+)$/);
    if (single) {
      out.add(Number.parseInt(single[1], 10));
      return;
    }
    const range = t.match(/^(\d+)\s*[-~]\s*(\d+)$/);
    if (!range) return;
    let a = Number.parseInt(range[1], 10);
    let b = Number.parseInt(range[2], 10);
    if (a > b) [a, b] = [b, a];
    if (b - a > 100000) b = a + 100000; // guard against runaway ranges
    for (let i = a; i <= b; i += 1) out.add(i);
  });
  return out;
}

// Pull every segment folder name for a route (paged), so range selection works
// even for not-yet-loaded segments and skips gaps (missing indices).
async function fetchAllDashcamSegmentNames(route) {
  // A deletion between two pages shifts the rest, so that list is not the drive.
  for (let attempt = 0; attempt < 3; attempt += 1) {
    const names = await fetchDashcamSegmentNamesOnce(route);
    if (names) return names;
  }
  throw new Error(getUIText("dashcam_load_failed", "Failed to load dashcam list"));
}

async function fetchDashcamSegmentNamesOnce(route) {
  const all = [];
  const seen = new Set();
  const segmentTimes = {};
  const sort = dashcamSortDirection();
  let offset = 0;
  let total = null;
  for (let guard = 0; guard < 1000; guard += 1) {
    const json = await getJson(`/api/dashcam/segments/${encodeURIComponent(route)}?offset=${offset}&limit=${DASHCAM_SEGMENT_NAME_LIMIT_MAX}&sort=${sort}`);
    const segs = Array.isArray(json.segments) ? json.segments : [];
    if (total !== null && json.total !== total) return null;
    total = json.total;
    Object.assign(segmentTimes, json.segmentTimes || {});
    for (const segment of segs) {
      if (segment && !seen.has(segment)) {
        seen.add(segment);
        all.push(segment);
      }
    }
    if (!json.hasMore || !segs.length) break;
    offset = json.nextOffset == null ? all.length : (Number(json.nextOffset) || all.length);
  }
  const entry = (dashcamState.routes || []).find((item) => item.route === route);
  if (entry) entry.segmentTimes = { ...(entry.segmentTimes || {}), ...segmentTimes };
  return all;
}

async function showDashcamRangeSelect(route) {
  const entry = (dashcamState.routes || []).find((item) => item.route === route);
  if (!entry) return;

  // Load the full name list up front so we can show the available index range
  // in the dialog title and select segments that aren't lazily loaded yet.
  let names;
  try {
    names = await fetchAllDashcamSegmentNames(route);
  } catch {
    names = dashcamSegmentsForRoute(entry);
  }
  if (!names.length) names = dashcamSegmentsForRoute(entry);

  const presentIndices = names.map((name) => dashcamSegmentIndex(name));
  const minIndex = presentIndices.length ? Math.min(...presentIndices) : 0;
  const maxIndex = presentIndices.length ? Math.max(...presentIndices) : 0;
  const rangeLabel = presentIndices.length
    ? (minIndex === maxIndex ? `${minIndex}` : `${minIndex}–${maxIndex}`)
    : "";
  const title = rangeLabel
    ? `${getUIText("select_range", "Select range")} (${rangeLabel})`
    : getUIText("select_range", "Select range");

  const input = await appPrompt("", {
    title,
    placeholder: getUIText("range_input_hint", "1, 1-2, 1,2,3,4"),
  });
  if (input == null) return; // canceled
  const indices = parseDashcamRangeInput(input);
  if (!indices.size) {
    showAppToast(getUIText("range_invalid", "Enter a valid range"), { tone: "error" });
    return;
  }

  const current = (dashcamState.routes || []).find((item) => item.route === route);
  if (!current) return;

  const byIndex = new Map();
  names.forEach((name) => byIndex.set(dashcamSegmentIndex(name), name));
  let added = 0;
  indices.forEach((index) => {
    const name = byIndex.get(index);
    if (name && !dashcamState.selected.has(name)) {
      dashcamState.selected.add(name);
      added += 1;
    }
  });

  // Merge the full name list into the route so the selection count and tile
  // checkboxes reflect segments that weren't lazily loaded yet.
  if (names.length > dashcamSegmentsForRoute(current).length) {
    current.segmentFolders = mergeDashcamSegments(dashcamSegmentsForRoute(current), names);
    current.segmentCount = Math.max(dashcamSegmentCountForRoute(current), current.segmentFolders.length);
    current.segmentsHasMore = current.segmentFolders.length < current.segmentCount;
    current.segmentsNextOffset = current.segmentsHasMore ? current.segmentFolders.length : null;
    dashcamState.signature = dashcamRoutesSignature(dashcamState.routes);
  }

  if (!renderDashcamRoute(route)) renderDashcamRoutes({ animate: false });
  const total = dashcamSelectedForRoute(current).length;
  showAppToast(getUIText("range_selected", "{count} selected", { count: total }), {
    tone: added ? "default" : "error",
  });
}

async function setDashcamSort(next) {
  const dir = next === "desc" ? "desc" : "asc";
  // No menu state to refresh: the logs menu reads the direction when it opens.
  if (dashcamState.sort === dir) return;
  dashcamState.sort = dir;
  try {
    localStorage.setItem(DASHCAM_SORT_STORAGE_KEY, dir);
  } catch {}

  // Reorder sub-segments in place — no route-list reload (no full-page refresh).
  // Fully-loaded visible groups flip instantly (no network). Partially-loaded
  // visible groups keep their order until a single background fetch completes.
  // Off-screen / empty groups drop their page and lazy-load fresh in the new
  // order when shown (offset paging is order-relative).
  const routes = dashcamState.routes || [];
  const needFull = [];
  routes.forEach((entry) => {
    // One with picked segments keeps them: what is picked is counted in the names that are loaded.
    const rendered = dashcamState.expanded.has(entry.route) || dashcamSelectedForRoute(entry).length > 0;
    const loaded = dashcamSegmentsForRoute(entry).length;
    if (rendered && loaded > 0) {
      if (dashcamRouteHasMoreSegments(entry)) {
        needFull.push(entry);
      } else {
        entry.segmentFolders = mergeDashcamSegments(dashcamSegmentsForRoute(entry), [], dir);
      }
    } else {
      const total = dashcamSegmentCountForRoute(entry);
      entry.segmentFolders = [];
      entry.segmentsNextOffset = 0;
      entry.segmentsHasMore = total > 0;
    }
  });

  const host = document.getElementById("dashcamRoutes");
  dashcamState.signature = dashcamRoutesSignature(routes);
  if (host) host.dataset.signature = "";
  if (isLogsPageActive()) renderDashcamRoutes({ animate: false });
  requestAnimationFrame(() => maybeLoadVisibleDashcamSegments());

  if (!needFull.length) return;
  await Promise.all(needFull.map(async (entry) => {
    let names = [];
    try {
      names = await fetchAllDashcamSegmentNames(entry.route);
    } catch {
      names = [];
    }
    if (dashcamSortDirection() !== dir) return; // sort changed again mid-flight
    if (names.length) {
      entry.segmentFolders = mergeDashcamSegments(names, [], dir);
      entry.segmentCount = Math.max(dashcamSegmentCountForRoute(entry), entry.segmentFolders.length);
      entry.segmentsHasMore = entry.segmentFolders.length < entry.segmentCount;
      entry.segmentsNextOffset = entry.segmentsHasMore ? entry.segmentFolders.length : null;
    } else {
      entry.segmentFolders = mergeDashcamSegments(dashcamSegmentsForRoute(entry), [], dir);
    }
  }));
  if (dashcamSortDirection() !== dir) return;
  dashcamState.signature = dashcamRoutesSignature(routes);
  if (host) host.dataset.signature = "";
  if (isLogsPageActive()) renderDashcamRoutes({ animate: false });
}

// "Select all" for a group: pull the full segment list (covers not-yet-loaded
// segments) then select every one. Clearing only needs the loaded set.
async function toggleDashcamRouteSelectAll(route, shouldClear) {
  const entry = (dashcamState.routes || []).find((item) => item.route === route);
  if (!entry) return;

  if (shouldClear) {
    for (const item of dashcamSegmentsForRoute(entry)) dashcamState.selected.delete(item);
    if (!updateDashcamRouteSelectionUi(route)) renderDashcamRoutes({ animate: false });
    return;
  }

  let names = [];
  try {
    names = await fetchAllDashcamSegmentNames(route);
  } catch {}
  const current = (dashcamState.routes || []).find((item) => item.route === route);
  if (!current) return;
  if (!names.length) {
    // Never pass off the loaded part of a drive as all of it.
    showAppToast(getUIText("dashcam_load_failed", "Failed to load dashcam list"), { tone: "error" });
    if (!renderDashcamRoute(route)) renderDashcamRoutes({ animate: false });
    return;
  }

  // The device deletes old segments by itself. Its list replaces the loaded one, or the upload would ask for them.
  current.segmentFolders = mergeDashcamSegments(names, []);
  current.segmentCount = current.segmentFolders.length;
  current.segmentsHasMore = false;
  current.segmentsNextOffset = null;
  dashcamState.signature = dashcamRoutesSignature(dashcamState.routes);

  for (const item of dashcamSegmentsForRoute(current)) dashcamState.selected.add(item);
  if (!renderDashcamRoute(route)) renderDashcamRoutes({ animate: false });
}

function openSelectedDashcamDownload() {
  const ranges = [];
  for (const entry of dashcamState.routes || []) {
    for (const segment of dashcamSelectedForRoute(entry)) ranges.push(dashcamSegmentTime(entry, segment));
  }
  return openDashcamDownload({
    bounds: dashcamDownloadBounds(ranges),
    source: ranges.length ? getUIText("dashcam_download_selected", "{count} segments selected", { count: ranges.length }) : "",
    selectedCount: ranges.length,
  });
}

function toggleDashcamSegments(route) {
  if (dashcamState.expanded.has(route)) dashcamState.expanded.delete(route);
  else dashcamState.expanded.add(route);
  delete dashcamState.routeHeights[route];
  if (!renderDashcamRoute(route)) renderDashcamRoutes({ animate: false });
}

// What can be done with a whole drive, from its card or, with the scene on screen, from the player.
async function showDashcamRouteMenu(route, { scene = null, closePlayer = null } = {}) {
  const entry = dashcamRouteEntry(route);
  if (!entry) return;
  const unfold = Boolean(scene) || !dashcamState.expanded.has(route);
  const selected = await openAppDialog({
    mode: "choice",
    title: dashcamRouteWhen(entry),
    message: dashcamRouteTitle(route),
    choiceLayout: "list",
    choices: [
      { label: getUIText("route_summary", "주행요약"), value: "summary" },
      { label: getUIText("drive_send_all", "Send this whole drive"), value: "upload_all" },
      { label: dashcamDownloadLabel(), value: "download_range" },
      ...(scene ? [{ label: getUIText("drive_minute_menu", "The minute on screen…"), value: "minute" }] : []),
      { label: unfold ? getUIText("drive_minutes_show", "Show minute by minute") : getUIText("drive_minutes_hide", "Hide the minutes"), value: "minutes" },
    ],
  });
  if (selected === "summary") {
    closePlayer?.();
    await openRouteSummary(route);
  } else if (selected === "upload_all") {
    await uploadDashcamSegments(mergeDashcamSegments(await fetchAllDashcamSegmentNames(route), [], "asc"));
  } else if (selected === "download_range") {
    const bound = { startEpoch: entry.routeStartEpoch, endEpoch: entry.routeEndEpoch };
    await openDashcamDownload({ bounds: dashcamDownloadBounds([bound]), source: dashcamRouteTitle(route) });
  } else if (selected === "minute") {
    await showDashcamSegmentMenu(route, scene.item.segment, { closePlayer });
  } else if (selected === "minutes") {
    closePlayer?.();
    if (!scene || !dashcamState.expanded.has(route)) toggleDashcamSegments(route);
    dashcamRouteCard(route)?.scrollIntoView({ block: "nearest" });
  }
}

export {
  cancelDashcamRouteRender,
  dashcamDefaultRouteHeight,
  dashcamLayoutKey,
  loadDashcamReadState,
  dashcamSelectedForRoute,
  dashcamSortDirection,
  dashcamState,
  dashcamWindowNeedsRender,
  loadDashcamRoutes,
  markDashcamScrollBusy,
  maybeLoadMoreDashcamRoutes,
  openDashcamPlayer,
  openSelectedDashcamDownload,
  renderDashcamRoute,
  renderDashcamRoutes,
  resumeDashcamUploadJobIfNeeded,
  scheduleDashcamWindowRender,
  scheduleSegmentListScrollPersist,
  setDashcamLoadingMoreUi,
  setDashcamSort,
  showDashcamRangeSelect,
  showDashcamRouteMenu,
  showDashcamSegmentMenu,
  startDashcamAutoRefresh,
  syncDashcamCardWatches,
  toggleDashcamRouteSelectAll,
  toggleDashcamSegments,
  updateDashcamRouteSelectionUi,
  uploadDashcamSegments,
  uploadRecentDashcamSegments,
};
