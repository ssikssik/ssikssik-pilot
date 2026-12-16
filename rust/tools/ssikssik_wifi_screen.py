"""Offline JetLink approval screen check using the actual Rust-served web bundle.

Run with Python Playwright + Chromium on a disposable loopback-only Linux
host with private tmpfs /data and /dev/shm. Never starts jetlinkd and never
enables the USB setting. Three parts:

- the real Rust route: jetlinkd absent gives the USB-off view (200) for status
  while the USB setting is not "1", 503 once it is, and every POST
  refusal (origin, type, length, body, peer, USB/parking) uses the fixed codes
  of rust/crates/jetlink/WIFI.md with Cache-Control: no-store. Raw Params
  files in the server's private namespace (USB=1, IsOffroad=1, IsOnroad=0)
  let a well-formed POST reach the absent device: 503, never a retry;
- the real page against that route: USB hint with the setting off,
  unavailable with it on and recovery when it changes; no automatic POST,
  only status polling, which stops when the card is hidden;
- intercepted device fixtures: approval/cancel, fingerprint mismatch, late
  replies from an earlier page, expiry, driving, service loss and recovery.
"""
import argparse
import asyncio
import http.client
import json
import os
import tempfile
from contextlib import closing
from pathlib import Path
from urllib.parse import urlsplit

from playwright.async_api import async_playwright
from ssikssik_web_offline import check_host, copy_assets, require
from ssikssik_web_transition import HOST, environment, free_port, running, web_settings

ENDPOINT = "/api/jetlink/wifi"
SOCKET = Path("/dev/shm/carrot-jetlink.wifi.sock")  # openpilot_jetlink::wifi::SOCKET
PEER = "ab01" * 16
SENTINEL = "OFFLINE_PRIVATE_FIELD"
LIMIT = 1024
USB = "SsikssikJetlinkUSB"
# Python wifi_view with the USB setting off; the Rust route returns it for a
# status read when jetlinkd is unreachable and the setting is not exactly "1".
DIRECTORY, UNREADABLE = object(), object()  # check_gate USB read-error fixtures
USB_OFF = {"enabled": False, "editable": False, "state": "off", "trusted": False, "peer": None}


def view(state, peer=None, **values):
  return {"enabled": True, "editable": True, "state": state, "trusted": False, "peer": peer, **values}


def call(port, method, body=None, headers=(), chunked=False):
  """One request; headers may be a list to repeat a name (e.g. two Origins)."""
  with closing(http.client.HTTPConnection(HOST, port, timeout=4)) as client:
    client.putrequest(method, ENDPOINT)
    for name, value in headers.items() if isinstance(headers, dict) else headers:
      client.putheader(name, value)
    if chunked:
      client.putheader("Transfer-Encoding", "chunked")
    elif body is not None:
      client.putheader("Content-Length", str(len(body)))
    client.endheaders()
    if chunked:
      client.send(b"%X\r\n%s\r\n0\r\n\r\n" % (len(body), body))
    elif body is not None:
      client.send(body)
    reply = client.getresponse()
    return reply.status, {k.lower(): v for k, v in reply.getheaders()}, reply.read()


def expect_reply(name, reply, code, error):
  status, head, data = reply
  require(status == code, f"{name}: status {status}, expected {code}")
  require(head.get("cache-control") == "no-store", f"{name}: cacheable reply")
  if error is None:
    require(data == b"", f"{name}: body on HEAD")
  else:
    expected = error if isinstance(error, dict) else {"ok": False, "error": error}
    require(head.get("content-type", "").startswith("application/json"), f"{name}: not JSON")
    require(json.loads(data) == expected, f"{name}: unexpected body {data[:80]!r}")
  require(SENTINEL.encode() not in data and PEER.encode() not in data, f"{name}: request reflected")
  print("PASS server", name, status, error)


def check_server(port):
  """Real route with jetlinkd absent and the USB setting absent (fresh params)."""
  require(not SOCKET.exists(), "a JetLink Wi-Fi socket exists; this check needs jetlinkd absent")
  origin = f"http://{HOST}:{port}"
  same = {"Content-Type": "application/json", "Origin": origin, "Sec-Fetch-Site": "same-origin"}
  encode = lambda value: json.dumps(value).encode()
  find = encode({"action": "find", "peer": None})
  trust = encode({"action": "trust", "peer": PEER})
  cases = [
    # Status reads go to the device; without jetlinkd and with USB off the
    # route shows the USB-off view instead of the unreachable service.
    ("status", "GET", None, {}, 200, USB_OFF),
    ("status head", "HEAD", None, {}, 200, None),
    ("no origin", "POST", find, {"Content-Type": "application/json"}, 403, "origin"),
    ("foreign origin", "POST", find, {**same, "Origin": f"http://192.0.2.1:{port}"}, 403, "origin"),
    ("https origin", "POST", find, {**same, "Origin": f"https://{HOST}:{port}"}, 403, "origin"),
    ("two origins", "POST", find, [*same.items(), ("Origin", origin)], 403, "origin"),
    ("null origin", "POST", find, {**same, "Origin": "null"}, 403, "origin"),
    ("cross-site", "POST", find, {**same, "Sec-Fetch-Site": "cross-site"}, 403, "origin"),
    ("same-site", "POST", find, {**same, "Sec-Fetch-Site": "same-site"}, 403, "origin"),
    ("text/plain", "POST", find, {**same, "Content-Type": "text/plain"}, 415, "json only"),
    ("form", "POST", b"action=find", {**same, "Content-Type": "application/x-www-form-urlencoded"}, 415, "json only"),
    ("1025 bytes", "POST", find + b" " * (LIMIT + 1 - len(find)), same, 400, "invalid"),
    ("undeclared length", "POST", find, same, 400, "invalid", True),
    ("not json", "POST", b"{" + SENTINEL.encode(), same, 400, "invalid"),
    ("array", "POST", encode(["find", None]), same, 400, "invalid"),
    ("view action", "POST", encode({"action": "view", "peer": None}), same, 400, "invalid"),
    ("unknown action", "POST", encode({"action": "send", "peer": None}), same, 400, "invalid"),
    ("missing peer", "POST", encode({"action": "find"}), same, 400, "invalid"),
    ("extra field", "POST", encode({"action": "find", "peer": None, "profile": SENTINEL}), same, 400, "invalid"),
    ("short peer", "POST", encode({"action": "trust", "peer": PEER[:12]}), same, 400, "invalid"),
    ("63-char peer", "POST", encode({"action": "trust", "peer": PEER[:63]}), same, 400, "invalid"),
    ("upper peer", "POST", encode({"action": "trust", "peer": PEER.upper()}), same, 400, "invalid"),
    ("non-hex peer", "POST", encode({"action": "trust", "peer": "g" * 64}), same, 400, "invalid"),
    ("numeric peer", "POST", encode({"action": "trust", "peer": 1}), same, 400, "invalid"),
    # Well-formed requests stop at the USB/parking precondition (keys absent).
    ("find", "POST", find, same, 403, "denied"),
    ("1024 bytes", "POST", find + b" " * (LIMIT - len(find)), same, 403, "denied"),
    ("trust fetch-site none", "POST", trust, {**same, "Sec-Fetch-Site": "none"}, 403, "denied"),
    ("sync no fetch-site", "POST", encode({"action": "sync", "peer": PEER}),
     {k: v for k, v in same.items() if k != "Sec-Fetch-Site"}, 403, "denied"),
    ("stop", "POST", encode({"action": "stop", "peer": None}), same, 403, "denied"),
    ("put", "PUT", find, same, 405, "method"),
  ]
  for name, method, body, headers, code, error, *chunked in cases:
    reply = call(port, method, body, headers, chunked=bool(chunked))
    expect_reply(name, reply, code, error)
    if method == "PUT":
      require(reply[1].get("allow") == "GET,HEAD,POST", f"{name}: missing Allow")
  require(not SOCKET.exists(), "the web route created a device socket")


def check_gate(port, params):
  """Raw Params files gate actions: USB=1 and IsOffroad=1/IsOnroad=0 reach
  the device call, which then fails (503) because jetlinkd is absent."""
  require(params.is_dir(), f"server params directory missing: {params}")
  same = {"Content-Type": "application/json", "Origin": f"http://{HOST}:{port}", "Sec-Fetch-Site": "same-origin"}
  find = json.dumps({"action": "find", "peer": None}).encode()
  keys = ("SsikssikJetlinkUSB", "IsOffroad", "IsOnroad")
  cases = [
    ("usb parked", (b"1", b"1", b"0"), 503, "unavailable"),
    ("usb onroad", (b"1", b"1", b"1"), 403, "denied"),
    ("usb not offroad", (b"1", b"0", b"0"), 403, "denied"),
    ("usb off parked", (b"0", b"1", b"0"), 403, "denied"),
    ("usb malformed", (b"true", b"1", b"0"), 403, "denied"),
    ("usb newline", (b"1\n", b"1", b"0"), 403, "denied"),
    ("usb missing", (None, b"1", b"0"), 403, "denied"),
    ("onroad missing", (b"1", b"1", None), 403, "denied"),
    # Unreadable USB values are neither "off" nor "1": status keeps 503.
    ("usb directory", (DIRECTORY, b"1", b"0"), 403, "denied"),
    ("usb unreadable", (UNREADABLE, b"1", b"0"), 403, "denied"),
  ]

  def clear(path):
    if path.is_dir() and not path.is_symlink():
      path.rmdir()
    else:
      path.unlink(missing_ok=True)

  try:
    for name, values, code, error in cases:
      for key, value in zip(keys, values):
        clear(params / key)
        if value is DIRECTORY:
          (params / key).mkdir()
        elif value is UNREADABLE:
          (params / key).write_bytes(b"1")
          os.chmod(params / key, 0)
        elif value is not None:
          (params / key).write_bytes(value)
      expect_reply(f"{name} find", call(port, "POST", find, same), code, error)
      if values[0] in (b"1", DIRECTORY, UNREADABLE):
        expect_reply(f"{name} status", call(port, "GET"), 503, "unavailable")
        expect_reply(f"{name} status head", call(port, "HEAD"), 503, None)
      else:
        expect_reply(f"{name} status", call(port, "GET"), 200, USB_OFF)
    # Format checks still precede the gate when it would pass.
    for key, value in zip(keys, (b"1", b"1", b"0")):
      clear(params / key)
      (params / key).write_bytes(value)
    expect_reply("usb parked bad peer", call(port, "POST", json.dumps({"action": "trust", "peer": PEER[:12]}).encode(), same), 400, "invalid")
    expect_reply("usb parked foreign", call(port, "POST", find, {**same, "Origin": "http://192.0.2.1"}), 403, "origin")
  finally:
    for key in keys:
      clear(params / key)
  require(not SOCKET.exists(), "the web route created a device socket")


def body_of(request):
  try:
    return json.loads(request.post_data or "")
  except ValueError:
    return request.post_data


async def open_card(page, url):
  await page.goto(url, wait_until="domcontentloaded")
  await page.locator("#btnSetting").click()
  await page.locator("#settingTabDevice").click()
  await page.locator('[data-device-group="Jetson"]').click()
  card = page.locator("jetlink-wifi")
  await card.scroll_into_view_if_needed()
  return card


async def check_live(browser, port, params):
  """The unmodified page against the real route: status polls only, no POST."""
  url = f"http://{HOST}:{port}"
  page = await browser.new_page(locale="ko-KR")
  page.set_default_timeout(8000)
  errors, calls = [], []
  page.on("pageerror", lambda error: errors.append(type(error).__name__))
  page.on("request", lambda r: calls.append((r.method, None, None))
          if r.url == url + ENDPOINT and r.method != "GET" else None)
  page.on("response", lambda r: calls.append((r.request.method, r.status, r.headers.get("cache-control")))
          if r.url == url + ENDPOINT and r.request.method == "GET" else None)
  # Every request to the route from page load on, including query variants.
  sent = []
  page.on("request", lambda r: sent.append(r.method) if urlsplit(r.url).path == ENDPOINT else None)
  card = await open_card(page, url)

  async def shows(state, status, phase):
    await page.locator(f'jetlink-wifi[data-state="{state}"] [role="status"]').wait_for()
    text = await card.locator('[role="status"]').inner_text()
    require(text.strip() and "jetlink_wifi_" not in text, f"{phase}: missing {state} label")
    require(await card.locator("button").count() == 0, f"{phase}: actions offered without the device")
    start = len(calls)
    await page.wait_for_timeout(2800)
    window = calls[start:]
    require(window and set(window) == {("GET", status, "no-store")}, f"{phase}: unexpected calls {window}")
    print(f"PASS live {phase}: {state}, {len(window)} status polls ({status} no-store), no POST", text)

  usb = params / USB
  require(not usb.exists(), "USB setting already present")
  await shows("usb", 200, "usb absent")
  try:
    usb.write_bytes(b"1")  # jetlinkd stays absent: unreachable service
    await shows("unavailable", 503, "usb on, no jetlinkd")
  finally:
    usb.unlink(missing_ok=True)
  await shows("usb", 200, "usb removed again")
  await page.locator("#btnHome").click()
  await page.locator("#pageSsikssik").wait_for(state="visible")
  await page.locator('jetlink-wifi [role="status"]').first.wait_for(state="detached")
  count = len(calls)
  await page.wait_for_timeout(2800)
  require(len(calls) == count, "hidden card kept polling")
  require(not errors, f"browser errors {errors}")
  require(sent and set(sent) == {"GET"}, f"non-status requests during the whole visit: {sent}")
  print(f"PASS live {count} status calls in total, {len(sent)} requests all GET, no POST, polling stops when hidden")
  await page.close()


async def check(browser, port):
  url = f"http://{HOST}:{port}"
  page = await browser.new_page(locale="ko-KR")
  page.set_default_timeout(8000)
  errors, posts, gets = [], [], []
  current = view("off")
  reply = None
  hold = None
  page.on("pageerror", lambda error: errors.append(type(error).__name__))
  # Independent of the route handler: every request to the endpoint path from
  # page load on, and the POSTs the scenario itself triggered by clicking.
  sent, clicked = [], []
  page.on("request", lambda r: sent.append((r.method, body_of(r) if r.method == "POST" else None))
          if urlsplit(r.url).path == ENDPOINT else None)

  async def respond(route):
    nonlocal current, hold
    request = route.request
    if request.method == "POST":
      if request.headers.get("origin") != url or request.headers.get("content-type") != "application/json":
        errors.append("request headers")
      posts.append(request.post_data_json)
      current = reply
    else:
      gets.append(request.method)
    payload = current
    if hold and request.method == "GET":
      started, release, done = hold
      hold = None
      started.set()
      await asyncio.wait_for(release.wait(), 6)
      await route.fulfill(json=payload, headers={"Cache-Control": "no-store"})
      done.set()
      return
    if payload is None:
      await route.abort("connectionfailed")
      return
    status = payload if isinstance(payload, int) else 200
    data = {"error": SENTINEL} if status != 200 else {**payload, "network": SENTINEL}
    await route.fulfill(status=status, json=data, headers={"Cache-Control": "no-store"})

  await page.route(url + ENDPOINT, respond)
  card = await open_card(page, url)

  async def expect(state, actions=(), peer=False):
    await page.locator(f'jetlink-wifi[data-state="{state}"] [role="status"]').wait_for()
    text = await card.locator('[role="status"]').inner_text()
    require(text.strip() and "jetlink_wifi_" not in text, f"missing label for {state}")
    require(SENTINEL not in await page.locator("body").text_content(), "response data visible")
    require(SENTINEL not in await card.evaluate("el => JSON.stringify([el.signature, el.view])"), "private data retained")
    body = await card.inner_text()
    require((PEER[:12] in body) == peer and PEER not in body, f"unexpected fingerprint for {state}")
    buttons = await card.locator("button").evaluate_all("nodes => nodes.map(n => n.dataset.action)")
    require(buttons == list(actions), f"unexpected actions for {state}: {buttons}")
    print("PASS", state, text, buttons)

  async def click(action, peer, result, state):
    nonlocal reply
    reply = result
    count = len(posts)
    clicked.append({"action": action, "peer": peer})
    await card.locator(f'button[data-action="{action}"]').click()
    await expect(state)
    require(posts[count:] == [{"action": action, "peer": peer}], "wrong action or unexpected resubmission")

  await expect("off", ["find"])
  current = view("search")
  await expect("search", ["stop"])
  current = view("confirm", PEER)
  await expect("confirm", ["trust", "stop"], True)
  trust = card.locator('[data-action="trust"]')
  await trust.focus()
  async with page.expect_response(url + ENDPOINT):
    pass
  await page.wait_for_function("document.activeElement?.dataset.action === 'trust' && !document.activeElement.disabled")
  require(not posts, "automatic sharing")
  await click("stop", PEER, view("cancelled"), "cancelled")

  # Presentation fixtures only. These names do not define a device protocol.
  for state in ("pending", "denied", "expired", "disconnected"):
    current = view(state, PEER, trusted=True)
    await expect(state)
  require(len(posts) == 1, "stale trust triggered a write")

  current = view("confirm", PEER, editable=False)
  await expect("confirm", peer=True)
  require("정차" in await card.inner_text(), "missing parked-only hint")
  current = view("confirm", PEER, enabled=False, editable=False)
  await expect("usb")
  current = view("confirm", "bad")
  await expect("unavailable")
  current = view("different", PEER, trusted=True)
  await expect("different", ["stop"], True)

  for code, state in ((403, "denied"), (409, "changed"), (410, "expired"), (None, "unavailable")):
    current = view("confirm", PEER)
    await expect("confirm", ["trust", "stop"], True)
    await click("trust", PEER, code, state)

  # While an old poll is pending, actions must be inert. Leaving the page
  # invalidates its reply even if the network delivers it after navigation.
  current = view("confirm", PEER)
  await expect("confirm", ["trust", "stop"], True)
  started, release, done = hold = (asyncio.Event(), asyncio.Event(), asyncio.Event())
  await asyncio.wait_for(started.wait(), 6)
  require(await card.locator("button:enabled").count() == 0, "approval active during a pending poll")
  await page.locator("#btnHome").click()
  await page.locator("#pageSsikssik").wait_for(state="visible")
  await page.locator("jetlink-wifi button").first.wait_for(state="detached")
  current = view("off")
  release.set()
  await asyncio.wait_for(done.wait(), 4)
  await page.locator("#btnSetting").click()
  await page.locator("#pageSetting").wait_for()
  if not await card.is_visible():
    await page.locator("#settingTabDevice").click()
    if not await card.is_visible():
      await page.locator('[data-device-group="Jetson"]').click()
  await card.scroll_into_view_if_needed()
  await expect("off", ["find"])
  await click("find", None, view("pending"), "pending")

  current = view("sent", PEER, trusted=True)
  await expect("sent", ["sync", "stop"], True)
  await click("sync", PEER, view("disconnected"), "disconnected")
  # USB is on (enabled fixtures) and jetlinkd stops: the Rust route answers
  # 503, as check_live shows with the real route. Status polling continues
  # (GET only) so the card recovers when the service returns.
  current = 503
  await expect("unavailable")
  count = len(gets)
  await page.wait_for_timeout(2800)
  require(len(gets) > count, "status polling stopped on 503")
  current = view("off")
  await expect("off", ["find"])
  # A server without the route (404/405) is not polled again.
  current = 404
  await expect("unavailable")
  count = len(gets)
  await page.wait_for_timeout(2800)
  require(len(gets) == count, "missing route was polled")
  require(len(posts) == 7 and set(gets) == {"GET"} and not errors, "unexpected retries or browser errors")
  sent_posts = [body for method, body in sent if method == "POST"]
  require({method for method, _ in sent} <= {"GET", "POST"}, f"unexpected methods {sent}")
  require(sent_posts == clicked == posts, f"POSTs other than explicit clicks: {sent_posts} vs {clicked}")
  print(f"PASS {len(gets)} status calls, {len(posts)} explicit clicks, no automatic POSTs "
        f"({len(sent)} requests checked from page load)")


async def run(port, params):
  async with async_playwright() as pw:
    browser = await pw.chromium.launch(headless=True, args=["--disable-background-networking"])
    try:
      await check_live(browser, port, params)
      await check(browser, port)
    finally:
      await browser.close()


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("server", type=Path)
  args = parser.parse_args()
  check_host()
  mounts = {line.split()[1] for line in Path("/proc/mounts").read_text().splitlines() if line.split()[2] == "tmpfs"}
  require({"/data", "/dev/shm"} <= mounts, "fresh private tmpfs required")
  with tempfile.TemporaryDirectory(prefix="rust-probe-wifi-") as temp:
    root = Path(temp)
    copy_assets(root)
    (Path("/dev/shm") / f"msgq_{root.name}").mkdir()
    port = free_port()
    command = [args.server.resolve(strict=True), "--host", HOST, "--port", str(port)]
    with running(command, environment(root), port):
      web_settings(port, {"web_language": "ko"})
      check_server(port)
      params = root / "params" / root.name
      check_gate(port, params)
      asyncio.run(run(port, params))
      check_server(port)


if __name__ == "__main__":
  main()
