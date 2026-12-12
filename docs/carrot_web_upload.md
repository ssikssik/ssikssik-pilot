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

Uploaded content has no public download route and is never executed.
Session issuance is automatic for clients with a valid device ID format.
Any installation that can reach the server can upload.

## DSM deployment with direct File Station storage

Use the standalone [receiver YAML](../tools/carrot_upload_server/compose.filestation.yml)
in the **ssikssik-upload** project. The file embeds the server for DSM's
single-file editor. The packaging test checks it against the Python source.

1. In File Station, check that `docker/ssikssik-upload/logs` exists, belongs
   to a regular DSM user and is private. The receiver needs write access.
   A root-owned or anonymous directory fails startup. Leave existing files
   in place. Folder ownership alone may not grant access through a DSM ACL.
   In File Station check Properties > Permission on `logs`. Allow its owner
   read/write access on this folder, its subfolders and files. The process
   does not inherit the DSM user's supplementary groups. Avoid granting
   access to Everyone or changing the entire docker share.
2. If the old `ssikssik-files` copy project is installed, stop it and
   disable its automatic restart. Wait for active uploads to finish.
3. Edit the existing **ssikssik-upload** project's YAML and redeploy it
   in place. Keep the project path `docker/ssikssik-upload`. Do not clean
   or delete the project or remove the old volume. For a new installation
   create the receiver project in that directory with Web Station disabled.
4. The storage and dependency containers exit after setup. The receiver
   drops privileges to the folder owner before importing the server. It
   tests writes under `routes` and `main` before accepting traffic. Check
   its log for `File Station direct storage ready` and the listening port.
   If the probe gets permission denied, the receiver stays offline and
   retries every 15 seconds in the same process. The proxy may return 502
   while it waits. Once the owner can write, startup resumes automatically.
   Keep the same folder owner so the private database remains accessible.
5. Keep the reverse proxy from HTTPS `logs.ssikssik.synology.me` on port
   443 to `http://127.0.0.1:18080`. Leave the DSM management hostname and
   public ports unchanged. Check that `/api/v1/health` returns JSON with
   `ok: true` and `service: "carrot-upload"`. Check an uploaded segment
   and a diagnostic in File Station to confirm the destination.

The receiver streams new files directly into the project's `logs` directory.
Temporary files are renamed there after validation. There is no second log
store, copy job or backfill. Paths relative to that directory are:

- Drive logs and video: `routes/<CarName> <DongleID>/<segment>/`
- Diagnostics and settings: `<GitBranch>/<CarName> <DongleID>/`

The old `ssikssik-upload_upload_logs` volume stays detached. Files already
exported to File Station stay there. As before, a new upload to the same
path replaces the file. Sessions, daily counters and completion manifests
use a separate private `receiver_state` volume. Switching from the old
layout starts new sessions and counters once. Later restarts reuse them.
