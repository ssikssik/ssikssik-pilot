"use strict";
(() => {
  const $ = (id) => document.getElementById(id);
  let language = navigator.language || "ko";
  try {
    language = localStorage.getItem("carrot_web_lang") || localStorage.getItem("language") || language;
  } catch {
    // The browser may block local storage.
  }
  const ko = language.startsWith("ko");
  const tr = (k, e) => ko ? k : e;
  document.documentElement.lang = tr("ko", "en");
  const labels = {
    title: tr("씩씩 네비게이션", "ssikssik Navigation"),
    webLink: tr("씩씩파일럿 웹", "ssikssik pilot Web"),
    sourceLabel: tr("경로 안내", "Guidance priority"),
    sourceStatus: tr("외부 내비 우선", "External navigation first"),
    keyStatus: tr("확인 중", "Checking"),
    keySettings: tr("키 설정", "Key settings"),
    searchTitle: tr("목적지 검색", "Find a destination"),
    search: tr("검색", "Search"),
    currentTitle: tr("현재 목적지", "Current destination"),
    current: tr("확인 중", "Checking"),
    clear: tr("Mapbox 목적지 취소", "Clear Mapbox destination"),
    previewTitle: tr("지도 미리보기", "Map preview"),
    refresh: tr("상태 새로고침", "Refresh status"),
    previewNote: tr("지도 미리보기 · 모델 입력 상태는 별도 확인", "Map preview · Check model input separately"),
    pipelineReason: tr("주행 화면이 켜져 있고 현재 위치와 안내 경로가 있으면 지도가 표시됩니다.", "The map needs an active driving screen, a current position and route guidance."),
    billingTitle: tr("Mapbox 요금 발생 주의", "Mapbox usage may incur charges"),
    billingUsage: tr("목적지 검색·경로 계산·지도 표시는 요금제와 무료 한도에 따라 비용이 발생할 수 있습니다.", "Destination search, routing and map display may incur charges depending on your plan and free limits."),
    billingDetails: tr("요금 안내", "Pricing details"),
    billingExternal: tr("외부 내비의 안내·경로 수신 자체는 Mapbox 검색을 사용하지 않습니다. 다만 Mapbox 키로 배경 지도를 표시하면 지도 사용량이 발생할 수 있습니다.", "Receiving guidance and routes from external navigation does not use Mapbox search. Displaying a background map with a Mapbox key can still generate Mapbox map usage."),
    billingPricing: tr("Mapbox 요금 확인 ↗", "View Mapbox pricing ↗"),
    note: tr("외부 내비 안내가 끝나면 선택한 목적지를 사용합니다. 주행이 끝나거나 기기가 재시작되면 목적지가 지워집니다.", "The selected destination resumes when external guidance ends. It is cleared when the drive ends or the device restarts."),
  };
  for (const [id, label] of Object.entries(labels)) $(id).textContent = label;
  document.title = labels.title;
  $("query").setAttribute("aria-label", tr("목적지", "Destination"));
  $("query").placeholder = tr("장소 또는 주소", "Place or address");
  $("results").setAttribute("aria-label", tr("검색 결과", "Search results"));
  $("map").alt = tr("경로 지도 미리보기", "Route map preview");

  async function api(path, options) {
    const response = await fetch(`/api/navigation/${path}`, { ...options, cache: "no-store" });
    const value = await response.json();
    if (!response.ok) throw new Error(value.error || `HTTP ${response.status}`);
    return value;
  }

  let hasDestination = false;
  function setBusy(busy) {
    $("refresh").disabled = busy;
    $("search").disabled = busy;
    $("clear").disabled = busy || !hasDestination;
    for (const button of $("results").querySelectorAll("button")) button.disabled = busy;
  }

  async function updateDestination(options) {
    setBusy(true);
    try {
      const value = await api("destination", options);
      hasDestination = Boolean(value.destination);
      $("current").textContent = value.destination?.place_name || tr("선택한 목적지가 없습니다.", "No current destination");
      if (!options) {
        $("keyStatus").textContent = value.key_configured ? tr("등록됨", "Configured") : tr("미등록", "Not configured");
        $("status").textContent = "";
      } else {
        $("status").textContent = hasDestination
          ? tr("이번 주행의 목적지로 설정했습니다.", "Destination set for this drive.")
          : tr("목적지를 취소했습니다.", "Destination cleared.");
      }
    } catch (error) {
      if (!options) {
        $("keyStatus").textContent = $("current").textContent = tr("확인 불가", "Unavailable");
      }
      $("status").textContent = error.message;
    } finally {
      setBusy(false);
    }
  }

  $("form").addEventListener("submit", async (event) => {
    event.preventDefault();
    if ($("search").disabled) return;
    setBusy(true);
    $("results").replaceChildren();
    $("status").textContent = tr("검색 중…", "Searching…");
    try {
      const value = await api(`search?q=${encodeURIComponent($("query").value.trim())}`);
      for (const place of value.results) {
        const row = document.createElement("li");
        const button = document.createElement("button");
        button.textContent = place.place_name;
        button.addEventListener("click", () => updateDestination({
          method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(place),
        }));
        row.append(button);
        $("results").append(row);
      }
      $("status").textContent = value.results.length ? tr("목적지를 선택하세요.", "Select a destination.") : tr("검색 결과 없음", "No results.");
    } catch (error) {
      $("status").textContent = error.message;
    } finally {
      setBusy(false);
    }
  });
  $("clear").addEventListener("click", () => updateDestination({ method: "DELETE" }));

  const reasons = {
    tiles: tr("지도 데이터를 받지 못했습니다. Mapbox 키와 네트워크를 확인하세요.", "Map data unavailable. Check your Mapbox key and network."),
    route: tr("목적지를 검색해 선택하거나 외부 내비 안내를 시작하세요. 키 등록만으로는 경로 지도가 표시되지 않습니다.", "Search for and select a destination or start external navigation guidance. Saving keys alone does not display a route map."),
    offroad: tr("차량의 주행 화면이 켜지면 경로 지도를 표시합니다. 먼저 목적지를 선택하세요.", "The route map is available when the vehicle's driving screen is active. Select a destination first."),
    waiting: tr("지도 서비스를 기다리는 중입니다. 목적지와 현재 위치를 확인하세요.", "Waiting for the map service. Check your destination and current position."),
    position: tr("현재 GPS 위치를 기다리는 중입니다.", "Waiting for a current GPS position."),
    instruction: tr("현재 경로의 안내를 기다리는 중입니다.", "Waiting for current route instructions."),
    route_position: tr("현재 위치가 안내 경로에서 벗어나 있습니다.", "Current position is away from the route."),
    route_match: tr("순정 내비 안내에 맞는 주변 도로를 확인하고 있습니다.", "Matching stock navigation guidance to nearby map roads."),
    slow: tr("지도 로딩 중입니다. 잠시 기다려 주세요.", "Loading map data. Please wait."),
    offline: tr("지도 상태를 받지 못했습니다. 차량과의 연결을 확인하세요.", "Unable to read map status. Check your connection to the vehicle."),
  };

  let imageUrl;
  function showMap(next, message) {
    if (next) $("map").src = next;
    else $("map").removeAttribute("src");
    if (imageUrl) URL.revokeObjectURL(imageUrl);
    imageUrl = next;
    $("map").hidden = !next;
    $("mapStatus").hidden = Boolean(next);
    if ($("mapStatus").textContent !== message) $("mapStatus").textContent = message;
    const status = next ? tr("경로 지도 표시 중", "Route map available") : tr("경로 지도 대기 중", "Waiting for route map");
    if ($("pipelineStatus").textContent !== status) $("pipelineStatus").textContent = status;
    $("pipelineStatus").dataset.ready = String(Boolean(next));
    $("pipelineReason").hidden = Boolean(next);
  }

  let timer;
  let refreshing = false;
  async function refreshMap() {
    if (refreshing) return;
    refreshing = true;
    if (!document.hidden) {
      try {
        const response = await fetch("/api/navigation/map.png", { cache: "no-store" });
        if (response.status !== 200 && response.status !== 204) throw new Error("Map unavailable");
        const reason = response.headers.get("X-Nav-Map-Status");
        if (response.status === 200 && reason === "ready") {
          showMap(URL.createObjectURL(await response.blob()), "");
        } else {
          showMap(null, reasons[reason] || reasons.waiting);
        }
      } catch {
        showMap(null, reasons.offline);
      }
    }
    refreshing = false;
    timer = setTimeout(refreshMap, 500);
  }

  $("refresh").addEventListener("click", () => {
    clearTimeout(timer);
    refreshMap();
    updateDestination();
  });
  showMap(null, tr("현재 위치와 목적지를 확인하고 있습니다.", "Checking position and destination."));
  updateDestination();
  refreshMap();
})();
