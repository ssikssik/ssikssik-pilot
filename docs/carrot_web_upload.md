# ssikssik pilot NAS uploads

Dashcam uploads, onroad diagnostics, crash reports, recovery logs and Vision
diagnostics use only `https://logs.ssikssik.synology.me`. The receiver issues a
short-lived session bound to the device ID and source IP. The upload address
in **Tools > Web settings > Web upload** is read-only. **Test connection**
checks the health endpoint and requests a test session.

Previous web settings and environment overrides cannot redirect an upload.
Upload requests reject HTTP redirects. The automatic onroad report includes
`tmux.log` and `toggle_values.json`. Vision diagnostics include the console
and server snapshot in one text file.

Uploads use three concurrent HTTPS streams per device by default, configurable
from one to six with `CARROT_WEB_UPLOAD_CONCURRENCY`. There is no bandwidth
throttle.

Dashcam uploads offer a per-upload file scope before the size confirmation:
the default sends one original `qcamera` and one `rlog`; **All files in selected
folders** also includes `ecamera`, `fcamera`, `qlog`, and every other regular
file directly in those segment folders. Subdirectories and symlinks are not
followed. A usable `rlog` remains required. The summary, transfer byte totals,
and completion manifest use the selected scope. The choice is not saved for
future uploads, and requests without `includeAllFiles: true` keep the default.

## API and protection policy

- `GET /api/v1/health` is public and reports readiness and limits.
- `POST /api/v1/session` validates a Dongle ID and returns a random,
  short-lived session bound to that device and source IP.
- `PUT /api/v1/upload/{device}/{segment}/{filename}` streams one file. The
  client sends `X-File-Size`; the server writes to a temporary file, verifies
  the exact size, fsyncs it, and atomically renames it.
- `POST /api/v1/complete` stores the completed dashcam-upload manifest.
- `POST /api/v1/tmux/upload` accepts the tmux log and optional settings file as
  multipart data.

The deployed defaults are:

- 1 GiB per Dongle ID per UTC day
- 8 GiB per source IP per UTC day
- no transfer-speed limit
- 3 concurrent uploads per device and 16 globally
- 512 MiB maximum per dashcam file and 16 MiB per tmux request
- 10 GiB free-space floor; existing files are never deleted automatically
- strict device, segment, filename, file-type, and path-confinement checks

Uploaded content has no public download route and is never executed. The DSM
container runs without root privileges, with a read-only root filesystem and a
single writable data volume.

## DSM deployment

Use the standalone receiver in `tools/carrot_upload_server`. The ssikssik
Container Manager project stores its files in the named volume
`ssikssik-upload_upload_logs`, under `/data/openpilot/data` in the receiver. Route HTTPS requests for
`logs.ssikssik.synology.me` on port 443 to `http://127.0.0.1:18080` through the
DSM reverse proxy. Match this exact hostname and leave the DSM management
hostname unchanged. Verify that `/api/v1/health` returns JSON with `ok: true`
and `service: "carrot-upload"` before testing a segment. The default DSM
landing page can return HTTP 200 with HTML even when no receiver is running.

Session issuance is automatic for clients with a valid device ID format.
Any installation that can reach the server can upload.

### File Station

Use the separate [File Station project](../tools/carrot_upload_server/compose.filestation.yml)
alongside the named-volume receiver. Leave the receiver and reverse proxy running.

1. In File Station, create `docker/ssikssik-upload/logs` if missing. Use a
   private folder on volume 1 owned by the DSM user who will view the logs.
   Check inherited permissions before copying location data or video.
2. In Container Manager create a **new** project called `ssikssik-files` in
   a separate empty folder such as `docker/ssikssik-files`. Upload the YAML
   linked above. Leave Web Station disabled. No proxy or port is needed.
3. Start the project. In File Station look under `docker/ssikssik-upload/logs`.
   Drives are in `routes/<CarName> <DongleID>/<segment>`, diagnostics and
   toggle snapshots in `<GitBranch>/<CarName> <DongleID>`. The container log
   reports copy and error counts. Empty folders are expected before uploads.

The exporter mounts the original volume read-only. It reads as the receiver
UID and writes as the destination folder owner. It never changes existing
permissions or deletes originals. It scans on startup and 15 seconds after
each pass. It skips staging files and internal session data. A different
file at the same path is preserved and the new copy gets a timestamp prefix.
Deleting an exported file causes a fresh copy on the next scan. To stop
copying, stop only `ssikssik-files`.

Allow space for a second copy. The exporter pauses new copies that would
leave less than 10 GiB free. The receiver and exporter may share a disk.
Do not remove the receiver volume when managing the projects.
