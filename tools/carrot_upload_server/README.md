# Carrot upload server

This is the HTTP(S) receiver for public Carrot dashcam and tmux uploads. Users
do not create or enter tokens. A client requests a short-lived session that is
bound to its Dongle ID and source IP.

Sessions last four hours so a slow 1 GiB upload can finish without user action.

The default policy is 1 GiB per Dongle ID per UTC day with no bandwidth
throttle. Abuse and storage safeguards are enforced independently: 8 GiB per
source IP/day, three concurrent uploads per device, sixteen globally, 512 MiB
per file, a 10 GiB free-space floor, and safe path validation. Existing files
are never removed automatically.

## Synology DSM

For ssikssik pilot use [the standalone direct-storage project](compose.filestation.yml).
Follow the [File Station instructions](../../docs/carrot_web_upload.md#dsm-deployment-with-direct-file-station-storage)
to upgrade the existing receiver in place. No second project is required.

The separate `compose.dsm.yml` is a legacy build-from-source example with a
different storage layout and account. It is not used by the standalone project.
