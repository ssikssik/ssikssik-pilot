const endpoint = "/api/jetlink/wifi";
const label = key => getUIText("jetlink_wifi_" + key);
const unavailable = { state: "unavailable" };

// Only retain the public fields returned by wifi_view. Additional approval
// outcomes are display-only, even if a response still contains an old peer.
function publicView(value) {
  if (!value || typeof value !== "object" || Array.isArray(value)) return unavailable;
  const { state, enabled, editable, trusted, peer } = value;
  if ([enabled, editable, trusted].some(flag => typeof flag !== "boolean")) return unavailable;
  if (!enabled) return { state: "usb" };
  if (["pending", "denied", "cancelled", "expired", "disconnected"].includes(state)) return { state };
  if (peer !== null && (typeof peer !== "string" || !/^[0-9a-f]{64}$/.test(peer))) return unavailable;
  if (state === "confirm") {
    if (trusted || !peer) return unavailable;
  } else if (trusted) {
    // Python retry() returns search with the trusted fingerprint still set.
    const supported = ["search", "paired", "sent", "missing", "unsupported", "different", "upgrade", "busy", "failed"];
    if (!peer || !supported.includes(state)) return unavailable;
  } else if (peer !== null || !["off", "search", "upgrade", "failed"].includes(state)) {
    return unavailable;
  }
  return { state, enabled, editable, trusted, peer };
}

export function wifiActions(value) {
  const view = publicView(value);
  if (!view.editable) return [];
  if (view.trusted) return view.state === "different" ? ["stop"] : ["sync", "stop"];
  if (view.state === "off") return ["find"];
  if (view.state === "confirm") return ["trust", "stop"];
  // Python search has no deadline, so trusted search above keeps sync as its
  // only retry. Rust rejects find during search; stop and find again instead.
  if (view.state === "search") return ["stop"];
  return ["find", "stop"];
}

function errorState(status) {
  if (status === 403) return "denied";
  if (status === 409) return "changed";
  if (status === 410) return "expired";
  return "unavailable";
}

// Only poll while the sharing card is visible on the Jetson page.
if (globalThis.customElements) {
  customElements.define("jetlink-wifi", class extends HTMLElement {
    connectedCallback() {
      this.onVisibility = () => this.visible() ? this.refresh() : this.reset();
      document.addEventListener("visibilitychange", this.onVisibility);
      const observer = this.observer = new IntersectionObserver(entries => {
        if (observer !== this.observer) return;
        this.intersecting = entries.at(-1).isIntersecting;
        this.onVisibility();
      });
      observer.observe(this);
    }

    visible() {
      return this.isConnected && this.intersecting && !document.hidden && this.getClientRects().length > 0;
    }

    disconnectedCallback() {
      document.removeEventListener("visibilitychange", this.onVisibility);
      this.observer.disconnect();
      this.observer = null;
      this.intersecting = false;
      this.reset();
    }

    reset() {
      clearTimeout(this.timer);
      this.request?.abort();
      this.request = this.view = this.signature = null;
      this.replaceChildren();
      delete this.dataset.state;
    }

    async refresh(action = null) {
      if (!this.visible() || this.request) return;
      const previous = this.view;
      if (action && !wifiActions(previous).includes(action)) return;
      const focused = this.contains(document.activeElement) ? document.activeElement : null;
      this.querySelectorAll("button").forEach(button => { button.disabled = true; });
      clearTimeout(this.timer);
      const request = this.request = new AbortController();
      this.timer = setTimeout(() => request.abort(), 8000);
      const options = { signal: request.signal, cache: "no-store", redirect: "error" };
      if (action) {
        options.method = "POST";
        options.headers = { "Content-Type": "application/json" };
        options.body = JSON.stringify({ action, peer: previous.peer });
      }
      let view, status;
      try {
        view = publicView(await requestJson(endpoint, options));
        if (request.signal.aborted) view = unavailable;
      } catch (error) {
        status = error?.status;
        view = { state: errorState(status) };
      }
      // A hidden or reconnected card must never accept an earlier response.
      if (request !== this.request) return;
      clearTimeout(this.timer);
      this.request = null;
      if (!this.visible()) return this.reset();
      this.render(view, focused);
      if (action && (status || view.state === "unavailable")) showAppToast(label(view.state), { tone: "error" });
      // Poll for fresh status only. Never replay an action, even on timeout.
      if (status !== 404 && status !== 405) this.timer = setTimeout(() => this.refresh(), 2500);
    }

    render(view, focused) {
      const title = label("title");
      const signature = JSON.stringify([title, view]);
      if (this.signature === signature) {
        this.querySelectorAll("button").forEach(button => { button.disabled = false; });
        if (focused && document.activeElement === document.body) focused.focus({ preventScroll: true });
        return;
      }
      this.signature = signature;
      this.view = view;
      const heading = document.createElement("strong");
      heading.textContent = title;
      const status = document.createElement("span");
      status.setAttribute("role", "status");
      status.textContent = label(view.state);
      heading.append(status);
      this.replaceChildren(heading);
      this.dataset.state = view.state;
      const detail = message => {
        const p = document.createElement("p");
        p.textContent = message;
        this.append(p);
      };
      if (view.enabled && !view.editable) detail(label("park"));
      if (view.peer) detail(label("id") + " · " + view.peer.slice(0, 12));
      const actions = wifiActions(view);
      if (!actions.length) return;
      if (view.trusted) detail(label("keep"));
      else if (view.state === "confirm" || view.state === "off") detail(label("consent"));
      const row = document.createElement("div");
      for (const action of actions) {
        const button = document.createElement("button");
        button.type = "button";
        button.dataset.action = action;
        button.textContent = label(action === "stop" && !view.trusted ? "cancel" :
          action === "find" && view.state !== "off" ? "retry" : action);
        button.onclick = () => {
          if (this.view === view) return this.refresh(action);
        };
        row.append(button);
      }
      this.append(row);
    }
  });
}
