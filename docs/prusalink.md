# Sending G-code to PrusaLink: `campanion send`

**NOT yet tried on a real printer.** The upload has been tested only against a local mock server
that follows Prusa's published API description. Check the file on the printer before you print.

`campanion send` uploads G-code written by `campanion fff` to a printer running PrusaLink (for
example PrusaLink on a Raspberry Pi), using only PrusaLink's documented local API: the OpenAPI
description `spec/openapi.yaml` in Prusa's
[Prusa-Link-Web](https://github.com/prusa3d/Prusa-Link-Web) repository.

**It uploads only.** The print starts only when you add `--start` (CLI) or tick "Start printing
after upload" (GUI). That box clears itself after every send.

## Settings

Enter your own values once:

```sh
printf '%s' 'YOUR-PASSWORD' | campanion link set NAME --host HOST[:PORT] --username USER --storage STORAGE --password-stdin
campanion link list
campanion link show NAME     # the password is never printed
```

- `HOST` is the printer's address on your network, with an optional port (`http://` may be
  written; `https://` is refused, because PrusaLink's local API is plain HTTP).
- `USER` and the password are the ones shown in your printer's PrusaLink settings. PrusaLink's v1
  API uses HTTP Digest authentication; the password itself is never sent.
- `STORAGE` is the storage name as PrusaLink lists it at `GET /api/v1/storage`, without the slash
  (the storage at path `/local` is `local`).
- Every value is required. Nothing is filled in for you and there are no example credentials.
- The password is not accepted on the command line (it would end up in your shell history).

The file is `CONFIG/prusalink/NAME.json` (`campanion-prusalink/1`), where `CONFIG` is
`CAMPANION_CONFIG_DIR`, else `XDG_CONFIG_HOME/campanion`, else `~/.config/campanion`. It is
written readable only by you (mode 0600 on Unix). **The password is stored in that file in plain
text.**

## Sending

```sh
campanion send part.gcode --link NAME                       # upload only
campanion send part.gcode --link NAME --name jobs/cube.gcode # another name or folder on the printer
campanion send part.gcode --link NAME --overwrite            # replace a file with the same name
campanion send part.gcode --link NAME --start                # upload, then start printing
```

In the GUI, the FDM workspace's Export tab has a PrusaLink row: pick saved settings (or enter new
ones with **Settings…**), optionally a name on the printer, **Overwrite**, **Start printing after
upload**, then **Send to PrusaLink**.

## What it does, in order

1. Refuses a file whose first line is not CAMpanion's FFF header.
2. `GET /api/version`, answering PrusaLink's Digest challenge. Refuses unless it reports
   `capabilities.upload-by-put: true`.
3. `GET /api/v1/storage`. Refuses unless your storage is listed, `available`, and not `read_only`.
4. `PUT /api/v1/files/STORAGE/NAME` with the file as `application/octet-stream`,
   `Print-After-Upload: ?0` (or `?1` with `--start`) and `Overwrite: ?0` (or `?1` with
   `--overwrite`). `201 Created` is success. `409 Conflict` means the file exists (use
   `--overwrite`) or the printer is busy; `401` means the user name or password was refused.

A stale Digest nonce is retried once. No other request is made, and no request is retried after
the upload has been answered.

## Limits

- Plain HTTP on your local network only: anyone who can watch that network can read the G-code.
- No timeouts beyond the operating system's defaults.
- Binary G-code (`.bgcode`) is not produced or sent.
- Not tested against a real printer yet.
