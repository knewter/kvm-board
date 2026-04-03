# Live Preview (Phase 4) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Stream convergence engine state to the browser in real-time so the user watches placement and routing converge, with a board visualization, convergence chart, and round-by-round metrics.

**Architecture:** The convergence engine (Phase 2) already writes `convergence_state.json` and `convergence_metrics.csv` to `site/public/pcb/`. The live preview polls these files from the Astro site and renders a dashboard with: board render (updated per round), convergence chart (violations over rounds), and per-round metrics table. No WebSocket needed for v1 — file polling is simpler and the convergence engine already writes the files.

**Tech Stack:** Astro (existing site), vanilla JS + Canvas/SVG for board render, Chart.js or inline SVG for convergence chart, polling `convergence_state.json` at 2s intervals.

---

### Task 1: Convergence Dashboard Page

**Files:**
- Create: `site/src/pages/converge.astro`

- [ ] **Step 1: Create the dashboard page**

Create `site/src/pages/converge.astro`:

```astro
---
import Layout from '../layouts/Layout.astro';
---
<Layout title="Convergence — kehVM">
  <div class="min-h-screen bg-base-200">
    <div class="bg-base-100 border-b border-base-300 px-6 py-3 flex items-center justify-between sticky top-12 z-40">
      <div class="flex items-center gap-4">
        <span id="pulse" class="w-2 h-2 rounded-full bg-base-content/20"></span>
        <span class="text-xs font-bold uppercase tracking-widest">Convergence</span>
        <span id="status-badge" class="text-xs px-2 py-0.5 font-mono bg-base-200">idle</span>
      </div>
      <div class="flex gap-2">
        <a href="/dev" class="btn btn-xs btn-ghost">Pipeline</a>
        <a href="/tscircuit" class="btn btn-xs btn-ghost">tscircuit</a>
      </div>
    </div>

    <div class="max-w-[1400px] mx-auto p-4 grid grid-cols-12 gap-4">
      <!-- Left: Convergence chart -->
      <div class="col-span-4 space-y-3">
        <div class="bg-base-100 p-3">
          <div class="text-[0.6rem] font-bold uppercase tracking-widest text-base-content/30 mb-2">Violations per Round</div>
          <canvas id="chart" class="w-full" height="200"></canvas>
        </div>

        <div class="bg-base-100 p-3">
          <div class="text-[0.6rem] font-bold uppercase tracking-widest text-base-content/30 mb-2">Best Result</div>
          <div class="grid grid-cols-3 gap-2 text-center">
            <div>
              <div id="best-round" class="text-2xl font-bold tabular-nums text-base-content/15">--</div>
              <div class="text-[0.55rem] uppercase tracking-wider text-base-content/30">Round</div>
            </div>
            <div>
              <div id="best-shorts" class="text-2xl font-bold tabular-nums text-base-content/15">--</div>
              <div class="text-[0.55rem] uppercase tracking-wider text-base-content/30">Shorts</div>
            </div>
            <div>
              <div id="best-unconnected" class="text-2xl font-bold tabular-nums text-base-content/15">--</div>
              <div class="text-[0.55rem] uppercase tracking-wider text-base-content/30">Open</div>
            </div>
          </div>
        </div>
      </div>

      <!-- Center: Board render -->
      <div class="col-span-5">
        <div class="bg-base-100 p-3">
          <div class="text-[0.6rem] font-bold uppercase tracking-widest text-base-content/30 mb-2">Board — Round <span id="render-round">--</span></div>
          <div id="render-container" class="bg-base-300/50 flex items-center justify-center aspect-[4/3] overflow-hidden">
            <img id="board-render" class="w-full h-full object-contain hidden" />
            <span id="no-render" class="text-base-content/15 text-xs">Waiting for convergence...</span>
          </div>
        </div>
      </div>

      <!-- Right: Round details -->
      <div class="col-span-3 space-y-3">
        <div class="bg-base-100 p-3">
          <div class="text-[0.6rem] font-bold uppercase tracking-widest text-base-content/30 mb-2">Rounds</div>
          <div id="rounds-table" class="space-y-0.5 text-xs">
            <div class="text-base-content/20 py-4 text-center">No data yet</div>
          </div>
        </div>

        <div class="bg-base-100 p-3">
          <div class="text-[0.6rem] font-bold uppercase tracking-widest text-base-content/30 mb-2">Feedback</div>
          <div id="feedback-panel" class="space-y-1 text-xs">
            <div class="text-base-content/20">No feedback yet</div>
          </div>
        </div>
      </div>
    </div>
  </div>

  <style>
    @keyframes pulse-glow {
      0%, 100% { opacity: 0.3; }
      50% { opacity: 1; }
    }
    .pulse-active {
      animation: pulse-glow 1.5s ease-in-out infinite;
      background-color: oklch(var(--p));
    }
  </style>

  <script is:inline>
    const POLL_MS = 2000;
    const STATE_URL = '/pcb/convergence_state.json';
    const RENDER_URL = '/pcb/pipeline-render.png';

    const $ = id => document.getElementById(id);
    let prevState = null;

    async function poll() {
      try {
        const resp = await fetch(STATE_URL + '?t=' + Date.now());
        if (!resp.ok) return;
        const state = await resp.json();

        if (JSON.stringify(state) === JSON.stringify(prevState)) return;
        prevState = state;

        // Status
        const badge = $('status-badge');
        const pulse = $('pulse');
        if (state.status === 'running') {
          badge.textContent = `round ${state.current_round}`;
          pulse.className = 'w-2 h-2 rounded-full pulse-active';
        } else {
          badge.textContent = state.status;
          pulse.className = 'w-2 h-2 rounded-full bg-success';
        }

        // Best result
        $('best-round').textContent = state.best_round >= 0 ? state.best_round : '--';
        const bestRound = state.rounds?.find(r => r.round === state.best_round);
        if (bestRound) {
          $('best-shorts').textContent = bestRound.shorts;
          $('best-unconnected').textContent = bestRound.unconnected;
        }

        // Rounds table
        const roundsHtml = (state.rounds || []).map(r => {
          const isBest = r.round === state.best_round;
          const cls = isBest ? 'bg-primary/10 font-bold' : '';
          return `<div class="flex justify-between px-2 py-1 ${cls}">
            <span>R${r.round}</span>
            <span class="tabular-nums">${r.shorts}S ${r.unconnected}U</span>
            <span class="tabular-nums text-base-content/40">${r.violations}</span>
          </div>`;
        }).join('');
        $('rounds-table').innerHTML = roundsHtml || '<div class="text-base-content/20 py-4 text-center">No data yet</div>';

        // Chart (simple inline SVG bar chart)
        drawChart(state.rounds || []);

        // Board render
        const img = $('board-render');
        const noRender = $('no-render');
        img.src = RENDER_URL + '?t=' + Date.now();
        img.onload = () => { img.classList.remove('hidden'); noRender.classList.add('hidden'); };
        $('render-round').textContent = state.current_round;

      } catch (e) {
        // State file doesn't exist yet — engine hasn't started
      }
    }

    function drawChart(rounds) {
      const canvas = $('chart');
      const ctx = canvas.getContext('2d');
      const w = canvas.width = canvas.offsetWidth * 2;
      const h = canvas.height = 400;
      ctx.clearRect(0, 0, w, h);

      if (rounds.length === 0) return;

      const maxV = Math.max(...rounds.map(r => r.violations), 1);
      const barW = Math.min(60, (w - 40) / rounds.length);
      const pad = 20;

      ctx.fillStyle = 'rgba(255,255,255,0.05)';
      ctx.fillRect(0, 0, w, h);

      rounds.forEach((r, i) => {
        const x = pad + i * (barW + 8);
        const barH = (r.violations / maxV) * (h - 2 * pad);
        const y = h - pad - barH;

        // Shorts in red
        const shortsH = (r.shorts / maxV) * (h - 2 * pad);
        const unconH = barH - shortsH;

        ctx.fillStyle = 'rgba(255,100,100,0.6)';
        ctx.fillRect(x, y + unconH, barW, shortsH);

        ctx.fillStyle = 'rgba(100,150,255,0.4)';
        ctx.fillRect(x, y, barW, unconH);

        // Label
        ctx.fillStyle = 'rgba(255,255,255,0.4)';
        ctx.font = '18px monospace';
        ctx.textAlign = 'center';
        ctx.fillText(`R${r.round}`, x + barW / 2, h - 4);
        ctx.fillText(r.violations.toString(), x + barW / 2, y - 4);
      });
    }

    setInterval(poll, POLL_MS);
    poll();
  </script>
</Layout>
```

- [ ] **Step 2: Verify page renders**

Start the site dev server and check the page:
```bash
mise run site:dev &
sleep 3
curl -s http://localhost:4321/converge | head -5
```

Expected: HTML response with the convergence dashboard.

- [ ] **Step 3: Commit**

```bash
git add site/src/pages/converge.astro
git commit -m "feat: convergence dashboard page with polling + chart + board render"
```

---

### Task 2: Test with Mock State File

**Files:**
- None (manual testing)

- [ ] **Step 1: Create a mock convergence_state.json**

```bash
mkdir -p site/public/pcb
cat > site/public/pcb/convergence_state.json << 'EOF'
{
  "current_round": 2,
  "best_round": 1,
  "best_violations": 38,
  "rounds": [
    {"round": 0, "shorts": 1, "unconnected": 45, "violations": 46},
    {"round": 1, "shorts": 0, "unconnected": 38, "violations": 38},
    {"round": 2, "shorts": 0, "unconnected": 41, "violations": 41}
  ],
  "status": "complete"
}
EOF
```

- [ ] **Step 2: Verify dashboard renders with mock data**

Open `http://localhost:4321/converge` in browser. Should see:
- Status: "complete" (green dot)
- Best result: Round 1, 0 shorts, 38 unconnected
- Bar chart with 3 bars (46, 38, 41)
- Rounds table with R0, R1, R2

- [ ] **Step 3: Clean up mock file**

```bash
rm site/public/pcb/convergence_state.json
```

- [ ] **Step 4: Commit (no file changes — this was verification only)**

No commit needed.

---

### Task 3: Wire Dashboard into Site Navigation

**Files:**
- Modify: `site/src/pages/dev.astro` (add link to converge page)

- [ ] **Step 1: Add navigation link**

Add a link to the convergence dashboard in the dev page header. Find the nav area in `dev.astro` and add:

```html
<a href="/converge" class="btn btn-xs btn-ghost">Converge</a>
```

- [ ] **Step 2: Commit**

```bash
git add site/src/pages/dev.astro
git commit -m "feat: add convergence dashboard link to dev page nav"
```

---

### Task 4: Add mise task for combined dev + converge

**Files:**
- Modify: `mise.toml`

- [ ] **Step 1: Add combined task**

Add to `mise.toml`:

```toml
[tasks."kicad:converge:watch"]
description = "Run convergence loop with site dev server for live preview"
run = """
#!/usr/bin/env bash
# Start site dev server in background
cd {{config_root}}/site && npx astro dev &
SITE_PID=$!

# Wait for site to start
sleep 3
echo "Site dev server running at http://localhost:4321/converge"

# Run convergence
cd {{config_root}} && uv run scripts/kicad/converge.py "$@"
RESULT=$?

# Keep site running for review
echo ""
echo "Convergence complete. Site still running at http://localhost:4321/converge"
echo "Press Ctrl+C to stop."
wait $SITE_PID
exit $RESULT
"""
```

- [ ] **Step 2: Commit**

```bash
git add mise.toml
git commit -m "feat: mise run kicad:converge:watch — convergence + live site"
```
