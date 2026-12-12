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
Synology package mounts `./logs` as `/data/openpilot`. Give the user in the
Compose file write access to this directory. Route HTTPS requests for
`logs.ssikssik.synology.me` on port 443 to `http://127.0.0.1:18080` through the
DSM reverse proxy. Match this exact hostname and leave the DSM management
hostname unchanged. Verify that `/api/v1/health` returns JSON with `ok: true`
and `service: "carrot-upload"` before testing a segment. The default DSM
landing page can return HTTP 200 with HTML even when no receiver is running.

Dashcam files go under `logs/routes/<CarName> <DongleID>/<segment>` and
diagnostics under `logs/<GitBranch>/<CarName> <DongleID>`. View the files
in File Station. Session issuance is automatic for clients with a valid
device ID format. Any installation that can reach the server can upload.
