# Board Builder v0

Local-only prompt-to-board prototype.

## Run

```bash
mise run site:builder
```

Then open the Astro site at `/builder`. The daemon listens on
`http://127.0.0.1:8787` and supervises `codex app-server` on
`ws://127.0.0.1:8788`.

## Shape

- Browser talks to the board-builder daemon, not directly to Codex.
- The daemon starts `codex app-server`, owns sessions under `.board-builder/`,
  and streams updates with server-sent events.
- The KiCad resolver indexes installed KiCad symbols/footprints plus
  project-local hardware libraries.
- Prompt sessions produce structured board intent JSON, then can generate
  session-local DesignGraph TOML under `.board-builder/sessions/<id>/design`.
- Pipeline execution is available as an explicit local action. It writes outputs
  inside the same session directory and does not publish into `hardware/design`.
- Pipeline renders, DRC output, router failures, GLB, and TurboCase artifacts
  are served back through the daemon as session artifacts for the `/builder`
  preview.
- The builder preview opens on the interactive GLB view when available, with
  tabs for schematics, PCB top/bottom/all-layer renders, and enclosure output.
- Follow-up messages reuse the same Codex thread and revise the current board
  intent. Regenerate TOML and rerun the pipeline after an intent tweak.
