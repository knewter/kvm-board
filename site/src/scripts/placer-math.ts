// ═══════════════════════════════════════════════════════════════════
// Analytical Placement — Interactive Math Visualizations
// All 8 sections + shared utilities in one bundled module.
// ═══════════════════════════════════════════════════════════════════

// === TYPES ===

interface Point { x: number; y: number }
interface Rect { x: number; y: number; w: number; h: number; label?: string }
interface Canvas { ctx: CanvasRenderingContext2D; W: number; H: number; el: HTMLCanvasElement }

// === SHARED STATE ===

let gamma = 1
const events: Record<string, Array<(data?: unknown) => void>> = {}

function on(evt: string, fn: () => void) {
  ;(events[evt] ||= []).push(fn)
}

function emit(evt: string) {
  for (const fn of events[evt] || []) fn()
}

function setGamma(v: number) {
  gamma = v
  emit('gamma')
}

// === THEME COLORS ===

function color(name: string): string {
  return getComputedStyle(document.documentElement).getPropertyValue(`--color-${name}`).trim()
}

function alpha(name: string, a: number): string {
  return hexAlpha(color(name), a)
}

function hexAlpha(hex: string, a: number): string {
  if (hex.charAt(0) === '#' && hex.length === 7) {
    const r = parseInt(hex.slice(1, 3), 16)
    const g = parseInt(hex.slice(3, 5), 16)
    const b = parseInt(hex.slice(5, 7), 16)
    return `rgba(${r},${g},${b},${a})`
  }
  return hex
}

// === CANVAS SETUP ===

function initCanvas(id: string, h: number): Canvas | null {
  const el = document.getElementById(id) as HTMLCanvasElement | null
  if (!el) return null
  const W = 860
  const dpr = devicePixelRatio || 1
  el.width = W * dpr
  el.height = h * dpr
  el.style.width = `${W}px`
  el.style.height = `${h}px`
  const ctx = el.getContext('2d')!
  ctx.scale(dpr, dpr)
  return { ctx, W, H: h, el }
}

// === MATH ===

function lse(vals: number[], g: number): number {
  let mx = -Infinity
  for (const v of vals) if (v > mx) mx = v
  let s = 0
  for (const v of vals) s += Math.exp(g * (v - mx))
  return mx + Math.log(s) / g
}

function lseMin(vals: number[], g: number): number {
  return -lse(vals.map(v => -v), g)
}

function softmax(vals: number[], g: number): number[] {
  let mx = -Infinity
  for (const v of vals) if (v > mx) mx = v
  const e = vals.map(v => Math.exp(g * (v - mx)))
  const s = e.reduce((a, b) => a + b, 0)
  return e.map(v => v / s)
}

function softmin(vals: number[], g: number): number[] {
  return softmax(vals.map(v => -v), g)
}

// Heatmap: 0 = cool blue, 1 = hot red
function heat(t: number): string {
  t = Math.max(0, Math.min(1, t))
  let r: number, g: number, b: number
  if (t < 0.2) { r = 0; g = 0; b = 0.5 + t * 2.5 }
  else if (t < 0.4) { const u = (t - 0.2) / 0.2; r = 0; g = u; b = 1 }
  else if (t < 0.6) { const u = (t - 0.4) / 0.2; r = 0; g = 1; b = 1 - u }
  else if (t < 0.8) { const u = (t - 0.6) / 0.2; r = u; g = 1; b = 0 }
  else { const u = (t - 0.8) / 0.2; r = 1; g = 1 - u; b = 0 }
  return `rgb(${r * 255 | 0},${g * 255 | 0},${b * 255 | 0})`
}

// === INTERACTION ===

function drag(canvas: HTMLCanvasElement, pts: Point[], cb: (i: number) => void, radius = 14) {
  let active = -1
  const pos = (e: PointerEvent): [number, number] => {
    const r = canvas.getBoundingClientRect()
    return [e.clientX - r.left, e.clientY - r.top]
  }
  canvas.addEventListener('pointerdown', (e: PointerEvent) => {
    const [mx, my] = pos(e)
    for (let i = 0; i < pts.length; i++) {
      if (Math.pow(mx - pts[i].x, 2) + Math.pow(my - pts[i].y, 2) < radius * radius) {
        active = i
        canvas.setPointerCapture(e.pointerId)
        break
      }
    }
  })
  canvas.addEventListener('pointermove', (e: PointerEvent) => {
    if (active < 0) {
      const [mx, my] = pos(e)
      let hover = false
      for (const p of pts) {
        if (Math.pow(mx - p.x, 2) + Math.pow(my - p.y, 2) < radius * radius) { hover = true; break }
      }
      canvas.style.cursor = hover ? 'grab' : 'default'
      return
    }
    canvas.style.cursor = 'grabbing'
    const [mx, my] = pos(e)
    pts[active].x = mx
    pts[active].y = my
    cb(active)
  })
  canvas.addEventListener('pointerup', () => { active = -1 })
}

function dragRects(canvas: HTMLCanvasElement, rects: Rect[], cb: (i: number) => void) {
  let active = -1, ox = 0, oy = 0
  const pos = (e: PointerEvent): [number, number] => {
    const r = canvas.getBoundingClientRect()
    return [e.clientX - r.left, e.clientY - r.top]
  }
  canvas.addEventListener('pointerdown', (e: PointerEvent) => {
    const [mx, my] = pos(e)
    for (let i = rects.length - 1; i >= 0; i--) {
      const c = rects[i]
      if (mx >= c.x - c.w / 2 && mx <= c.x + c.w / 2 && my >= c.y - c.h / 2 && my <= c.y + c.h / 2) {
        active = i; ox = mx - c.x; oy = my - c.y
        canvas.setPointerCapture(e.pointerId)
        break
      }
    }
  })
  canvas.addEventListener('pointermove', (e: PointerEvent) => {
    if (active < 0) {
      const [mx, my] = pos(e)
      let hover = false
      for (let i = rects.length - 1; i >= 0; i--) {
        const c = rects[i]
        if (mx >= c.x - c.w / 2 && mx <= c.x + c.w / 2 && my >= c.y - c.h / 2 && my <= c.y + c.h / 2) {
          hover = true; break
        }
      }
      canvas.style.cursor = hover ? 'grab' : 'default'
      return
    }
    canvas.style.cursor = 'grabbing'
    const [mx, my] = pos(e)
    rects[active].x = mx - ox
    rects[active].y = my - oy
    cb(active)
  })
  canvas.addEventListener('pointerup', () => { active = -1 })
}

// === DRAWING HELPERS ===

function drawArrow(ctx: CanvasRenderingContext2D, x: number, y: number, dx: number, dy: number, col: string, head = 8) {
  const len = Math.sqrt(dx * dx + dy * dy)
  if (len < 1) return
  ctx.strokeStyle = col; ctx.fillStyle = col; ctx.lineWidth = 2
  ctx.beginPath(); ctx.moveTo(x, y); ctx.lineTo(x + dx, y + dy); ctx.stroke()
  const a = Math.atan2(dy, dx)
  ctx.beginPath()
  ctx.moveTo(x + dx, y + dy)
  ctx.lineTo(x + dx - head * Math.cos(a - 0.4), y + dy - head * Math.sin(a - 0.4))
  ctx.lineTo(x + dx - head * Math.cos(a + 0.4), y + dy - head * Math.sin(a + 0.4))
  ctx.closePath(); ctx.fill()
}

function drawGrid(ctx: CanvasRenderingContext2D, W: number, H: number, step: number, col: string) {
  ctx.strokeStyle = col; ctx.lineWidth = 0.5
  for (let x = 0; x <= W; x += step) { ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, H); ctx.stroke() }
  for (let y = 0; y <= H; y += step) { ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(W, y); ctx.stroke() }
}


// ═══════════════════════════════════════════════════════════════════
// SECTION 1: LOG-SUM-EXP AS SMOOTH MAX
// ═══════════════════════════════════════════════════════════════════

function initS1() {
  const c1 = initCanvas('s1-line', 170)
  const c2 = initCanvas('s1-curve', 220)
  if (!c1 || !c2) return
  const { ctx: ctx1, W, H: H1 } = c1
  const { ctx: ctx2, H: H2 } = c2
  const VL = 80, VR = W - 40
  const toX = (v: number) => VL + (v / 10) * (VR - VL)
  const toV = (x: number) => Math.max(0, Math.min(10, (x - VL) / (VR - VL) * 10))
  const lineY = H1 / 2
  const pts: Point[] = [{ x: toX(5), y: lineY }, { x: toX(6.5), y: lineY }, { x: toX(8), y: lineY }]
  const labels = ['a', 'b', 'c']

  function render() {
    const a = toV(pts[0].x), b = toV(pts[1].x), c = toV(pts[2].x)
    const g = gamma, arr = [a, b, c]
    const tMax = Math.max(a, b, c), tMin = Math.min(a, b, c)
    const sMax = lse(arr, g), sMin = lseMin(arr, g)

    // Number line
    ctx1.clearRect(0, 0, W, H1)
    ctx1.strokeStyle = alpha('base-content', 0.08); ctx1.lineWidth = 1
    ctx1.fillStyle = alpha('base-content', 0.3)
    ctx1.font = '10px JetBrains Mono'; ctx1.textAlign = 'center'
    for (let v = 0; v <= 10; v++) {
      const x = toX(v)
      ctx1.beginPath(); ctx1.moveTo(x, lineY - 6); ctx1.lineTo(x, lineY + 6); ctx1.stroke()
      ctx1.fillText(String(v), x, lineY + 20)
    }
    ctx1.strokeStyle = alpha('base-content', 0.25); ctx1.lineWidth = 2
    ctx1.beginPath(); ctx1.moveTo(VL, lineY); ctx1.lineTo(VR, lineY); ctx1.stroke()

    const triUp = (x: number, y: number, sz: number, col: string) => {
      ctx1.fillStyle = col; ctx1.beginPath()
      ctx1.moveTo(x, y - sz); ctx1.lineTo(x - sz * 0.7, y); ctx1.lineTo(x + sz * 0.7, y)
      ctx1.closePath(); ctx1.fill()
    }
    const triDn = (x: number, y: number, sz: number, col: string) => {
      ctx1.fillStyle = col; ctx1.beginPath()
      ctx1.moveTo(x, y + sz); ctx1.lineTo(x - sz * 0.7, y); ctx1.lineTo(x + sz * 0.7, y)
      ctx1.closePath(); ctx1.fill()
    }

    triUp(toX(tMax), lineY - 22, 7, color('primary'))
    triUp(toX(sMax), lineY - 36, 7, color('secondary'))
    triDn(toX(tMin), lineY + 22, 7, color('primary'))
    triDn(toX(sMin), lineY + 36, 7, color('secondary'))

    ctx1.font = '9px JetBrains Mono'; ctx1.textAlign = 'left'
    ctx1.fillStyle = color('primary')
    ctx1.fillText(`MAX ${tMax.toFixed(1)}`, toX(tMax) + 10, lineY - 24)
    ctx1.fillStyle = color('secondary')
    ctx1.fillText(`LSE ${sMax.toFixed(2)}`, toX(sMax) + 10, lineY - 38)
    ctx1.fillStyle = color('primary')
    ctx1.fillText(`MIN ${tMin.toFixed(1)}`, toX(tMin) + 10, lineY + 30)
    ctx1.fillStyle = color('secondary')
    ctx1.fillText(`LSE ${sMin.toFixed(2)}`, toX(sMin) + 10, lineY + 44)

    for (let i = 0; i < 3; i++) {
      ctx1.fillStyle = color('accent')
      ctx1.beginPath(); ctx1.arc(pts[i].x, lineY, 9, 0, Math.PI * 2); ctx1.fill()
      ctx1.fillStyle = color('accent-content'); ctx1.font = 'bold 10px JetBrains Mono'
      ctx1.textAlign = 'center'; ctx1.fillText(labels[i], pts[i].x, lineY + 4)
    }

    // γ curve
    ctx2.clearRect(0, 0, W, H2)
    const pL = 80, pR = W - 40, pT = 15, pB = H2 - 30
    const gMin = 0.1, gMax = 50
    // Clamp y-axis to show padding around true values
    const yLo = tMin - 3, yHi = tMax + 4
    // Log scale for γ axis — all the action is at low γ
    const logMin = Math.log(gMin), logMax = Math.log(gMax)
    const gX = (gv: number) => pL + (Math.log(gv) - logMin) / (logMax - logMin) * (pR - pL)
    const vY = (v: number) => pB - (v - yLo) / (yHi - yLo) * (pB - pT)

    ctx2.strokeStyle = alpha('base-content', 0.15); ctx2.lineWidth = 1
    ctx2.beginPath(); ctx2.moveTo(pL, pT); ctx2.lineTo(pL, pB); ctx2.stroke()
    ctx2.beginPath(); ctx2.moveTo(pL, pB); ctx2.lineTo(pR, pB); ctx2.stroke()
    ctx2.fillStyle = alpha('base-content', 0.3); ctx2.font = '10px JetBrains Mono'
    ctx2.textAlign = 'center'; ctx2.fillText('γ →', pR + 20, pB + 4)
    // Log-scale tick labels
    for (const tick of [0.1, 0.5, 1, 2, 5, 10, 20, 50]) {
      const tx = gX(tick)
      ctx2.strokeStyle = alpha('base-content', 0.07)
      ctx2.beginPath(); ctx2.moveTo(tx, pT); ctx2.lineTo(tx, pB); ctx2.stroke()
      ctx2.fillStyle = alpha('base-content', 0.3)
      ctx2.fillText(tick < 1 ? tick.toFixed(1) : String(tick), tx, pB + 14)
    }

    ctx2.setLineDash([4, 4])
    ctx2.strokeStyle = alpha('primary', 0.4); ctx2.lineWidth = 1
    ctx2.beginPath(); ctx2.moveTo(pL, vY(tMax)); ctx2.lineTo(pR, vY(tMax)); ctx2.stroke()
    ctx2.beginPath(); ctx2.moveTo(pL, vY(tMin)); ctx2.lineTo(pR, vY(tMin)); ctx2.stroke()
    ctx2.setLineDash([])

    ctx2.strokeStyle = color('secondary'); ctx2.lineWidth = 2; ctx2.beginPath()
    for (let px = pL; px <= pR; px += 2) {
      const gv = Math.exp(logMin + (px - pL) / (pR - pL) * (logMax - logMin))
      const y = vY(lse(arr, gv))
      px === pL ? ctx2.moveTo(px, y) : ctx2.lineTo(px, y)
    }
    ctx2.stroke()

    ctx2.strokeStyle = color('accent'); ctx2.lineWidth = 2; ctx2.beginPath()
    for (let px = pL; px <= pR; px += 2) {
      const gv = Math.exp(logMin + (px - pL) / (pR - pL) * (logMax - logMin))
      const y = vY(lseMin(arr, gv))
      px === pL ? ctx2.moveTo(px, y) : ctx2.lineTo(px, y)
    }
    ctx2.stroke()

    const cgx = gX(g)
    ctx2.strokeStyle = alpha('base-content', 0.25); ctx2.setLineDash([2, 3])
    ctx2.beginPath(); ctx2.moveTo(cgx, pT); ctx2.lineTo(cgx, pB); ctx2.stroke()
    ctx2.setLineDash([])

    ctx2.fillStyle = color('secondary')
    ctx2.beginPath(); ctx2.arc(cgx, vY(sMax), 5, 0, Math.PI * 2); ctx2.fill()
    ctx2.fillStyle = color('accent')
    ctx2.beginPath(); ctx2.arc(cgx, vY(sMin), 5, 0, Math.PI * 2); ctx2.fill()

    ctx2.font = '9px JetBrains Mono'; ctx2.textAlign = 'right'
    ctx2.fillStyle = alpha('primary', 0.5)
    ctx2.fillText('TRUE MAX', pL - 5, vY(tMax) + 3)
    ctx2.fillText('TRUE MIN', pL - 5, vY(tMin) + 3)
  }

  drag(c1.el, pts, (i) => {
    pts[i].y = lineY
    pts[i].x = Math.max(VL, Math.min(VR, pts[i].x))
    render()
  })
  on('gamma', render); on('theme', render)
  render()
}


// ═══════════════════════════════════════════════════════════════════
// SECTION 2: HALF-PERIMETER WIRELENGTH (HPWL)
// ═══════════════════════════════════════════════════════════════════

function initS2() {
  const c = initCanvas('s2-canvas', 420)
  if (!c) return
  const { ctx, W, H } = c
  const pins: Point[] = [
    { x: 200, y: 100 }, { x: 600, y: 80 }, { x: 450, y: 300 },
    { x: 150, y: 280 }, { x: 700, y: 200 }
  ]

  function render() {
    const g = gamma
    ctx.clearRect(0, 0, W, H)
    drawGrid(ctx, W, H, 40, alpha('base-content', 0.04))

    const xs = pins.map(p => p.x), ys = pins.map(p => p.y)
    const xMin = Math.min(...xs), xMax = Math.max(...xs)
    const yMin = Math.min(...ys), yMax = Math.max(...ys)
    const hpwl = (xMax - xMin) + (yMax - yMin)

    const sxMax = lse(xs, g), sxMin = lseMin(xs, g)
    const syMax = lse(ys, g), syMin = lseMin(ys, g)
    const shpwl = (sxMax - sxMin) + (syMax - syMin)

    // Smooth bbox
    ctx.strokeStyle = alpha('secondary', 0.5); ctx.lineWidth = 2; ctx.setLineDash([6, 4])
    ctx.strokeRect(sxMin, syMin, sxMax - sxMin, syMax - syMin)
    ctx.fillStyle = alpha('secondary', 0.04)
    ctx.fillRect(sxMin, syMin, sxMax - sxMin, syMax - syMin)
    ctx.setLineDash([])

    // True bbox
    ctx.strokeStyle = alpha('primary', 0.6); ctx.lineWidth = 2; ctx.setLineDash([4, 4])
    ctx.strokeRect(xMin, yMin, xMax - xMin, yMax - yMin)
    ctx.setLineDash([])

    // Net lines
    ctx.strokeStyle = alpha('base-content', 0.1); ctx.lineWidth = 1
    for (let i = 0; i < pins.length; i++)
      for (let j = i + 1; j < pins.length; j++) {
        ctx.beginPath(); ctx.moveTo(pins[i].x, pins[i].y); ctx.lineTo(pins[j].x, pins[j].y); ctx.stroke()
      }

    // Pins
    for (let i = 0; i < pins.length; i++) {
      ctx.fillStyle = color('accent')
      ctx.beginPath(); ctx.arc(pins[i].x, pins[i].y, 8, 0, Math.PI * 2); ctx.fill()
      ctx.fillStyle = color('accent-content'); ctx.font = 'bold 9px JetBrains Mono'
      ctx.textAlign = 'center'; ctx.fillText(`P${i + 1}`, pins[i].x, pins[i].y + 3)
    }

    // Dimensions
    ctx.font = '10px JetBrains Mono'; ctx.textAlign = 'center'
    ctx.fillStyle = alpha('primary', 0.6)
    ctx.fillText(`${(xMax - xMin).toFixed(0)}px`, (xMin + xMax) / 2, yMin - 8)
    ctx.save(); ctx.translate(xMax + 14, (yMin + yMax) / 2); ctx.rotate(Math.PI / 2)
    ctx.fillText(`${(yMax - yMin).toFixed(0)}px`, 0, 0); ctx.restore()

    document.getElementById('s2-hpwl')!.textContent = `HPWL = ${hpwl.toFixed(1)}`
    document.getElementById('s2-shpwl')!.textContent = `SMOOTH HPWL = ${shpwl.toFixed(1)}`
    document.getElementById('s2-err')!.textContent = `ERROR = +${(shpwl - hpwl).toFixed(1)}`
  }

  drag(c.el, pins, () => render(), 12)
  on('gamma', render); on('theme', render)
  render()
}


// ═══════════════════════════════════════════════════════════════════
// SECTION 3: GRADIENTS OF SMOOTH HPWL
// ═══════════════════════════════════════════════════════════════════

function initS3() {
  const c = initCanvas('s3-canvas', 420)
  if (!c) return
  const { ctx, W, H } = c
  const pins: Point[] = [
    { x: 180, y: 100 }, { x: 620, y: 90 }, { x: 400, y: 280 },
    { x: 160, y: 300 }, { x: 680, y: 210 }
  ]

  function render() {
    const g = gamma
    ctx.clearRect(0, 0, W, H)
    drawGrid(ctx, W, H, 40, alpha('base-content', 0.04))

    const xs = pins.map(p => p.x), ys = pins.map(p => p.y)
    const sxMax = lse(xs, g), sxMin = lseMin(xs, g)
    const syMax = lse(ys, g), syMin = lseMin(ys, g)

    ctx.strokeStyle = alpha('primary', 0.2); ctx.lineWidth = 1; ctx.setLineDash([4, 4])
    ctx.strokeRect(sxMin, syMin, sxMax - sxMin, syMax - syMin)
    ctx.setLineDash([])

    const smaxX = softmax(xs, g), sminX = softmin(xs, g)
    const smaxY = softmax(ys, g), sminY = softmin(ys, g)

    let maxMag = 0
    const grads = pins.map((_, i) => {
      const gx = smaxX[i] - sminX[i]
      const gy = smaxY[i] - sminY[i]
      const mag = Math.sqrt(gx * gx + gy * gy)
      if (mag > maxMag) maxMag = mag
      return { gx, gy, mag }
    })

    const arrowScale = 120
    for (let i = 0; i < pins.length; i++) {
      const gr = grads[i]
      const t = maxMag > 0 ? gr.mag / maxMag : 0
      const hex = t > 0.5 ? color('error') : t > 0.2 ? color('warning') : color('info')
      const arrowCol = hexAlpha(hex, 0.3 + t * 0.7)
      drawArrow(ctx, pins[i].x, pins[i].y, gr.gx * arrowScale, gr.gy * arrowScale, arrowCol, 10)
      ctx.font = '9px JetBrains Mono'; ctx.textAlign = 'left'
      ctx.fillStyle = hexAlpha(hex, 0.3 + t * 0.7)
      ctx.fillText(gr.mag.toFixed(3), pins[i].x + gr.gx * arrowScale + 8, pins[i].y + gr.gy * arrowScale)
    }

    for (let i = 0; i < pins.length; i++) {
      ctx.fillStyle = color('accent')
      ctx.beginPath(); ctx.arc(pins[i].x, pins[i].y, 8, 0, Math.PI * 2); ctx.fill()
      ctx.fillStyle = color('accent-content'); ctx.font = 'bold 9px JetBrains Mono'
      ctx.textAlign = 'center'; ctx.fillText(`P${i + 1}`, pins[i].x, pins[i].y + 3)
    }
  }

  drag(c.el, pins, () => render(), 12)
  on('gamma', render); on('theme', render)
  render()
}


// ═══════════════════════════════════════════════════════════════════
// SECTION 4: DENSITY AS ELECTRIC FIELD
// ═══════════════════════════════════════════════════════════════════

function initS4() {
  const c = initCanvas('s4-canvas', 440)
  if (!c) return
  const { ctx, W, H } = c
  const N = 24
  const cellW = W / N, cellH = H / N
  let rhoTarget = 0.8

  const comps: Rect[] = [
    { x: 200, y: 150, w: 80, h: 50 }, { x: 400, y: 200, w: 60, h: 70 },
    { x: 550, y: 120, w: 90, h: 45 }, { x: 300, y: 320, w: 70, h: 55 },
    { x: 650, y: 280, w: 55, h: 65 }, { x: 150, y: 300, w: 75, h: 50 }
  ]

  const rho = new Float64Array(N * N)
  const phi = new Float64Array(N * N)

  function computeDensity() {
    rho.fill(0)
    for (const comp of comps) {
      const area = comp.w * comp.h
      for (let j = 0; j < N; j++) {
        for (let i = 0; i < N; i++) {
          const cx = (i + 0.5) * cellW, cy = (j + 0.5) * cellH
          const dx = (cx - comp.x) / (comp.w * 0.8)
          const dy = (cy - comp.y) / (comp.h * 0.8)
          const d2 = dx * dx + dy * dy
          if (d2 < 9) rho[j * N + i] += Math.exp(-d2 * 0.5) * area / (comp.w * comp.h * 0.5)
        }
      }
    }
  }

  function solvePoisson() {
    phi.fill(0)
    for (let iter = 0; iter < 80; iter++) {
      for (let j = 1; j < N - 1; j++) {
        for (let i = 1; i < N - 1; i++) {
          phi[j * N + i] = 0.25 * (
            phi[j * N + (i - 1)] + phi[j * N + (i + 1)] +
            phi[(j - 1) * N + i] + phi[(j + 1) * N + i] +
            (rho[j * N + i] - rhoTarget)
          )
        }
      }
    }
  }

  function render() {
    computeDensity()
    solvePoisson()
    ctx.clearRect(0, 0, W, H)

    let maxRho = 0
    for (let k = 0; k < rho.length; k++) if (rho[k] > maxRho) maxRho = rho[k]
    if (maxRho < 0.01) maxRho = 1

    for (let j = 0; j < N; j++) {
      for (let i = 0; i < N; i++) {
        const t = rho[j * N + i] / (maxRho * 1.2)
        ctx.fillStyle = heat(t)
        ctx.globalAlpha = 0.35
        ctx.fillRect(i * cellW, j * cellH, cellW + 0.5, cellH + 0.5)
      }
    }
    ctx.globalAlpha = 1
    drawGrid(ctx, W, H, cellW, alpha('base-content', 0.06))

    // Force arrows
    for (const comp of comps) {
      let gi = Math.floor(comp.x / cellW), gj = Math.floor(comp.y / cellH)
      gi = Math.max(1, Math.min(N - 2, gi))
      gj = Math.max(1, Math.min(N - 2, gj))
      const fx = -(phi[gj * N + (gi + 1)] - phi[gj * N + (gi - 1)]) / 2
      const fy = -(phi[(gj + 1) * N + gi] - phi[(gj - 1) * N + gi]) / 2
      const fmag = Math.sqrt(fx * fx + fy * fy)
      if (fmag > 0.001) drawArrow(ctx, comp.x, comp.y, fx * 600, fy * 600, color('warning'), 10)
    }

    for (let ci = 0; ci < comps.length; ci++) {
      const comp = comps[ci]
      ctx.fillStyle = alpha('accent', 0.7)
      ctx.fillRect(comp.x - comp.w / 2, comp.y - comp.h / 2, comp.w, comp.h)
      ctx.strokeStyle = color('accent'); ctx.lineWidth = 2
      ctx.strokeRect(comp.x - comp.w / 2, comp.y - comp.h / 2, comp.w, comp.h)
      ctx.fillStyle = color('accent-content'); ctx.font = 'bold 9px JetBrains Mono'
      ctx.textAlign = 'center'; ctx.fillText(`U${ci + 1}`, comp.x, comp.y + 4)
    }
  }

  dragRects(c.el, comps, () => render())
  const rhoSlider = document.getElementById('s4-rho') as HTMLInputElement
  const rhoVal = document.getElementById('s4-rho-val')!
  rhoSlider.addEventListener('input', () => {
    rhoTarget = parseFloat(rhoSlider.value)
    rhoVal.textContent = rhoTarget.toFixed(2)
    render()
  })
  on('theme', render)
  render()
}


// ═══════════════════════════════════════════════════════════════════
// SECTION 5: BELL-SHAPED BASIS FUNCTIONS
// ═══════════════════════════════════════════════════════════════════

function initS5() {
  const c1 = initCanvas('s5-1d', 180)
  const c2 = initCanvas('s5-2d', 360)
  if (!c1 || !c2) return
  const { ctx: ctx1, W, H: H1 } = c1
  const { ctx: ctx2, H: H2 } = c2
  let compW = 80
  const compX = W / 2
  const comp2D: Point = { x: W / 2, y: H2 / 2 }

  function bell(d: number, w: number): number {
    const ad = Math.abs(d)
    if (ad <= w) return 0.75 - Math.pow(d / w, 2)
    if (ad <= 1.5 * w) { const t = 1.5 - ad / w; return 0.5 * t * t }
    return 0
  }

  function render1D() {
    ctx1.clearRect(0, 0, W, H1)
    const hw = compW / 2
    const baseY = H1 - 30, topY = 20, maxBell = 0.75
    const yOf = (v: number) => baseY - (v / maxBell) * (baseY - topY)

    drawGrid(ctx1, W, H1, 40, alpha('base-content', 0.04))
    ctx1.strokeStyle = alpha('base-content', 0.2); ctx1.lineWidth = 1
    ctx1.beginPath(); ctx1.moveTo(20, baseY); ctx1.lineTo(W - 20, baseY); ctx1.stroke()

    ctx1.fillStyle = alpha('primary', 0.2)
    ctx1.fillRect(compX - hw, yOf(0.75), compW, baseY - yOf(0.75))
    ctx1.strokeStyle = alpha('primary', 0.5); ctx1.lineWidth = 2
    ctx1.strokeRect(compX - hw, yOf(0.75), compW, baseY - yOf(0.75))

    ctx1.strokeStyle = color('secondary'); ctx1.lineWidth = 2.5; ctx1.beginPath()
    for (let px = 20; px <= W - 20; px++) {
      const y = yOf(bell(px - compX, hw))
      px === 20 ? ctx1.moveTo(px, y) : ctx1.lineTo(px, y)
    }
    ctx1.stroke()

    ctx1.font = '9px JetBrains Mono'; ctx1.textAlign = 'center'
    ctx1.fillStyle = alpha('primary', 0.6); ctx1.fillText('HARD RECT', compX, yOf(0.75) - 8)
    ctx1.fillStyle = color('secondary'); ctx1.fillText('BELL BASIS', compX + hw + 30, yOf(bell(hw + 30, hw)) - 8)

    ctx1.setLineDash([2, 3]); ctx1.strokeStyle = alpha('base-content', 0.2); ctx1.lineWidth = 1
    ctx1.beginPath(); ctx1.moveTo(compX - 1.5 * hw, topY); ctx1.lineTo(compX - 1.5 * hw, baseY); ctx1.stroke()
    ctx1.beginPath(); ctx1.moveTo(compX + 1.5 * hw, topY); ctx1.lineTo(compX + 1.5 * hw, baseY); ctx1.stroke()
    ctx1.setLineDash([])
    ctx1.fillStyle = alpha('base-content', 0.3); ctx1.font = '8px JetBrains Mono'
    ctx1.fillText('−1.5w', compX - 1.5 * hw, baseY + 12)
    ctx1.fillText('+1.5w', compX + 1.5 * hw, baseY + 12)
  }

  function render2D() {
    ctx2.clearRect(0, 0, W, H2)
    const hw = compW / 2, cellSz = 8, maxBell = 0.75
    for (let py = 0; py < H2; py += cellSz) {
      for (let px = 0; px < W; px += cellSz) {
        const bx = bell(px + cellSz / 2 - comp2D.x, hw)
        const by = bell(py + cellSz / 2 - comp2D.y, hw * 0.7)
        const val = bx * by
        if (val > 0.001) {
          ctx2.fillStyle = heat(val / (maxBell * maxBell) * 1.5)
          ctx2.globalAlpha = 0.6
          ctx2.fillRect(px, py, cellSz + 0.5, cellSz + 0.5)
        }
      }
    }
    ctx2.globalAlpha = 1
    drawGrid(ctx2, W, H2, 40, alpha('base-content', 0.04))
    ctx2.strokeStyle = color('accent'); ctx2.lineWidth = 2
    ctx2.strokeRect(comp2D.x - hw, comp2D.y - hw * 0.7, compW, compW * 0.7)
    ctx2.fillStyle = color('accent-content'); ctx2.font = 'bold 10px JetBrains Mono'
    ctx2.textAlign = 'center'; ctx2.fillText('DRAG ME', comp2D.x, comp2D.y + 4)
  }

  function renderAll() { render1D(); render2D() }

  drag(c2.el, [comp2D], () => render2D(), 60)
  const wSlider = document.getElementById('s5-width') as HTMLInputElement
  const wVal = document.getElementById('s5-width-val')!
  wSlider.addEventListener('input', () => {
    compW = parseInt(wSlider.value)
    wVal.textContent = `${compW} px`
    renderAll()
  })
  on('theme', renderAll)
  renderAll()
}


// ═══════════════════════════════════════════════════════════════════
// SECTION 6: THE COMBINED OBJECTIVE LANDSCAPE
// ═══════════════════════════════════════════════════════════════════

function initS6() {
  const c = initCanvas('s6-canvas', 450)
  if (!c) return
  const { ctx, W, H } = c
  let wWL = 1.0, wDN = 0.5

  const fixedComps = [
    { x: 250, y: 160, label: 'A' },
    { x: 520, y: 180, label: 'B' },
    { x: 600, y: 330, label: 'C' }
  ]

  const probeStart = { x: 400, y: 280 }
  const probe: Point = { x: probeStart.x, y: probeStart.y }
  let vel = { x: 0, y: 0 }
  let trail: Point[] = []
  let animating = false
  let useNesterov = true
  const lr = 0.8, mu = 0.9
  let landscape: Float64Array & { min?: number; max?: number } | null = null
  const LG = 60
  const stepW = W / LG, stepH = H / LG

  function wlCost(px: number, py: number, g: number): number {
    const ax = fixedComps[0].x, ay = fixedComps[0].y
    const bx = fixedComps[1].x, by = fixedComps[1].y
    const n0 = (lse([ax, bx, px], g) - lseMin([ax, bx, px], g)) +
               (lse([ay, by, py], g) - lseMin([ay, by, py], g))
    const n2 = (lse([ax, px], g) - lseMin([ax, px], g)) +
               (lse([ay, py], g) - lseMin([ay, py], g))
    return n0 + n2
  }

  function dnCost(px: number, py: number): number {
    let cost = 0
    const sigma = 100
    for (const fc of fixedComps) {
      const dx = px - fc.x, dy = py - fc.y
      cost += Math.exp(-(dx * dx + dy * dy) / (2 * sigma * sigma))
    }
    return cost * 400
  }

  function totalCost(px: number, py: number): number {
    return wWL * wlCost(px, py, gamma) + wDN * dnCost(px, py)
  }

  function computeLandscape() {
    landscape = Object.assign(new Float64Array(LG * LG), { min: Infinity, max: -Infinity })
    let minL = Infinity, maxL = -Infinity
    for (let j = 0; j < LG; j++) {
      for (let i = 0; i < LG; i++) {
        const v = totalCost((i + 0.5) * stepW, (j + 0.5) * stepH)
        landscape[j * LG + i] = v
        if (v < minL) minL = v
        if (v > maxL) maxL = v
      }
    }
    landscape.min = minL; landscape.max = maxL
  }

  function gradient(px: number, py: number): Point {
    const eps = 1.5
    return {
      x: (totalCost(px + eps, py) - totalCost(px - eps, py)) / (2 * eps),
      y: (totalCost(px, py + eps) - totalCost(px, py - eps)) / (2 * eps)
    }
  }

  function render() {
    ctx.clearRect(0, 0, W, H)
    if (!landscape) computeLandscape()
    const range = (landscape!.max! - landscape!.min!) || 1

    for (let j = 0; j < LG; j++) {
      for (let i = 0; i < LG; i++) {
        const t = (landscape![j * LG + i] - landscape!.min!) / range
        ctx.fillStyle = heat(t); ctx.globalAlpha = 0.4
        ctx.fillRect(i * stepW, j * stepH, stepW + 0.5, stepH + 0.5)
      }
    }
    ctx.globalAlpha = 1

    // Nets
    ctx.strokeStyle = alpha('base-content', 0.15); ctx.lineWidth = 1
    ctx.beginPath(); ctx.moveTo(fixedComps[0].x, fixedComps[0].y)
    ctx.lineTo(fixedComps[1].x, fixedComps[1].y); ctx.lineTo(probe.x, probe.y)
    ctx.lineTo(fixedComps[0].x, fixedComps[0].y); ctx.stroke()
    ctx.beginPath(); ctx.moveTo(fixedComps[1].x, fixedComps[1].y)
    ctx.lineTo(fixedComps[2].x, fixedComps[2].y); ctx.stroke()
    ctx.strokeStyle = alpha('base-content', 0.25)
    ctx.beginPath(); ctx.moveTo(fixedComps[0].x, fixedComps[0].y)
    ctx.lineTo(probe.x, probe.y); ctx.stroke()

    // Trail
    if (trail.length > 1) {
      ctx.strokeStyle = alpha('warning', 0.6); ctx.lineWidth = 1.5
      ctx.beginPath(); ctx.moveTo(trail[0].x, trail[0].y)
      for (const t of trail) ctx.lineTo(t.x, t.y)
      ctx.stroke()
      trail.forEach((t, i) => {
        ctx.fillStyle = hexAlpha(color('warning'), 0.1 + 0.5 * (i / trail.length))
        ctx.beginPath(); ctx.arc(t.x, t.y, 2, 0, Math.PI * 2); ctx.fill()
      })
    }

    // Fixed components
    for (const fc of fixedComps) {
      ctx.fillStyle = alpha('neutral', 0.8)
      ctx.beginPath(); ctx.arc(fc.x, fc.y, 14, 0, Math.PI * 2); ctx.fill()
      ctx.strokeStyle = color('neutral-content'); ctx.lineWidth = 2
      ctx.beginPath(); ctx.arc(fc.x, fc.y, 14, 0, Math.PI * 2); ctx.stroke()
      ctx.fillStyle = color('neutral-content'); ctx.font = 'bold 11px JetBrains Mono'
      ctx.textAlign = 'center'; ctx.fillText(fc.label, fc.x, fc.y + 4)
    }

    // Probe
    ctx.fillStyle = color('accent')
    ctx.beginPath(); ctx.arc(probe.x, probe.y, 12, 0, Math.PI * 2); ctx.fill()
    ctx.fillStyle = color('accent-content'); ctx.font = 'bold 11px JetBrains Mono'
    ctx.textAlign = 'center'; ctx.fillText('D', probe.x, probe.y + 4)

    // Gradient arrow
    const g = gradient(probe.x, probe.y)
    const gmag = Math.sqrt(g.x * g.x + g.y * g.y)
    if (gmag > 0.01) {
      const scale = Math.min(50, 30 / gmag * 10)
      drawArrow(ctx, probe.x, probe.y, -g.x * scale, -g.y * scale, color('error'), 10)
    }
  }

  function step() {
    let grad: Point
    if (useNesterov) {
      const lx = probe.x + mu * vel.x, ly = probe.y + mu * vel.y
      grad = gradient(lx, ly)
      vel.x = mu * vel.x - lr * grad.x
      vel.y = mu * vel.y - lr * grad.y
    } else {
      grad = gradient(probe.x, probe.y)
      vel.x = -lr * grad.x
      vel.y = -lr * grad.y
    }
    probe.x = Math.max(10, Math.min(W - 10, probe.x + vel.x))
    probe.y = Math.max(10, Math.min(H - 10, probe.y + vel.y))
    trail.push({ x: probe.x, y: probe.y })
    if (trail.length > 200) trail.shift()
    render()
    if (animating) requestAnimationFrame(step)
  }

  const playBtn = document.getElementById('s6-play')!
  playBtn.addEventListener('click', () => {
    animating = !animating
    playBtn.textContent = animating ? '⏸ PAUSE' : '▶ PLAY'
    if (animating) requestAnimationFrame(step)
  })
  document.getElementById('s6-reset')!.addEventListener('click', () => {
    animating = false; playBtn.textContent = '▶ PLAY'
    probe.x = probeStart.x; probe.y = probeStart.y
    vel = { x: 0, y: 0 }; trail = []
    render()
  })
  document.getElementById('s6-nesterov')!.addEventListener('change', function (this: HTMLInputElement) {
    useNesterov = this.checked
  })

  function recompute() { landscape = null; render() }
  const wwlS = document.getElementById('s6-wwl') as HTMLInputElement
  const wdnS = document.getElementById('s6-wdn') as HTMLInputElement
  wwlS.addEventListener('input', () => {
    wWL = parseFloat(wwlS.value)
    document.getElementById('s6-wwl-val')!.textContent = wWL.toFixed(2)
    recompute()
  })
  wdnS.addEventListener('input', () => {
    wDN = parseFloat(wdnS.value)
    document.getElementById('s6-wdn-val')!.textContent = wDN.toFixed(2)
    recompute()
  })

  drag(c.el, [probe], () => { trail = []; vel = { x: 0, y: 0 }; render() }, 16)
  on('gamma', recompute); on('theme', render)
  render()
}


// ═══════════════════════════════════════════════════════════════════
// SECTION 7: γ SCHEDULING (COARSE-TO-FINE)
// ═══════════════════════════════════════════════════════════════════

function initS7() {
  const c = initCanvas('s7-canvas', 340)
  if (!c) return
  const { ctx, W, H } = c
  const plotL = 60, plotR = W - 30, plotT = 30, plotB = H - 30
  let animating = false, scheduleT = 0
  const gLow = 0.3, gHigh = 30
  let optX = 1.5, optV = 0
  let optTrail: Array<{ x: number; y: number }> = []

  function landscape(x: number, g: number): number {
    // Wirelength: two nets pulling toward [2,8] and [5,7]
    const n1 = lse([x, 2, 8], g) - lseMin([x, 2, 8], g)
    const n2 = lse([x, 5, 7], g) - lseMin([x, 5, 7], g)
    // Density obstacles: scale with γ (mirrors real placer's weight schedule)
    // At low γ: density ≈ 0, pure wirelength → one smooth basin
    // At high γ: density kicks in → creates local minima
    const densityScale = Math.min(1, g / 5)
    const d1 = Math.exp(-Math.pow((x - 3.5) / 1.0, 2))
    const d2 = Math.exp(-Math.pow((x - 6.5) / 1.0, 2))
    return 0.8 * (n1 + n2) + 3.0 * densityScale * (d1 + d2)
  }

  function grad(x: number, g: number): number {
    const eps = 0.005
    return (landscape(x + eps, g) - landscape(x - eps, g)) / (2 * eps)
  }

  // Log-scale γ schedule: spend equal visual time at each order of magnitude
  function currentGamma(): number {
    return Math.exp(Math.log(gLow) + scheduleT * (Math.log(gHigh) - Math.log(gLow)))
  }

  function render() {
    ctx.clearRect(0, 0, W, H)
    const g = currentGamma()

    const vals: number[] = []
    const steps = 300
    for (let i = 0; i <= steps; i++) vals.push(landscape(i / steps * 10, g))
    const minV = Math.min(...vals), maxV = Math.max(...vals)
    const rangeV = maxV - minV || 1
    const xOf = (v: number) => plotL + (v / 10) * (plotR - plotL)
    const yOf = (v: number) => plotB - (v - minV) / rangeV * (plotB - plotT)

    // Grid
    ctx.strokeStyle = alpha('base-content', 0.05); ctx.lineWidth = 1
    for (let v = 0; v <= 10; v++) {
      const x = xOf(v)
      ctx.beginPath(); ctx.moveTo(x, plotT); ctx.lineTo(x, plotB); ctx.stroke()
    }
    ctx.strokeStyle = alpha('base-content', 0.15); ctx.lineWidth = 1
    ctx.beginPath(); ctx.moveTo(plotL, plotB); ctx.lineTo(plotR, plotB); ctx.stroke()
    ctx.beginPath(); ctx.moveTo(plotL, plotT); ctx.lineTo(plotL, plotB); ctx.stroke()
    ctx.fillStyle = alpha('base-content', 0.3); ctx.font = '9px JetBrains Mono'; ctx.textAlign = 'center'
    for (let v = 0; v <= 10; v += 2) ctx.fillText(String(v), xOf(v), plotB + 14)

    // Landscape fill
    ctx.beginPath(); ctx.moveTo(xOf(0), plotB)
    for (let i = 0; i <= steps; i++) ctx.lineTo(xOf(i / steps * 10), yOf(vals[i]))
    ctx.lineTo(xOf(10), plotB); ctx.closePath()
    ctx.fillStyle = alpha('primary', 0.08); ctx.fill()

    // Landscape line
    ctx.strokeStyle = color('primary'); ctx.lineWidth = 2; ctx.beginPath()
    for (let i = 0; i <= steps; i++) {
      const x = i / steps * 10
      i === 0 ? ctx.moveTo(xOf(x), yOf(vals[i])) : ctx.lineTo(xOf(x), yOf(vals[i]))
    }
    ctx.stroke()

    // Density obstacles
    ctx.fillStyle = alpha('error', 0.15)
    ctx.beginPath(); ctx.arc(xOf(3.5), plotB - 5, 12, 0, Math.PI * 2); ctx.fill()
    ctx.beginPath(); ctx.arc(xOf(6.5), plotB - 5, 12, 0, Math.PI * 2); ctx.fill()
    ctx.fillStyle = alpha('error', 0.4); ctx.font = '8px JetBrains Mono'; ctx.textAlign = 'center'
    ctx.fillText('ρ', xOf(3.5), plotB - 2); ctx.fillText('ρ', xOf(6.5), plotB - 2)

    // Trail
    if (optTrail.length > 1) {
      ctx.strokeStyle = alpha('warning', 0.5); ctx.lineWidth = 1.5; ctx.beginPath()
      for (let i = 0; i < optTrail.length; i++) {
        const tx = xOf(optTrail[i].x), ty = yOf(optTrail[i].y)
        i === 0 ? ctx.moveTo(tx, ty) : ctx.lineTo(tx, ty)
      }
      ctx.stroke()
    }

    // Optimizer dot
    const oy = landscape(optX, g)
    ctx.fillStyle = color('accent')
    ctx.beginPath(); ctx.arc(xOf(optX), yOf(oy), 8, 0, Math.PI * 2); ctx.fill()

    ctx.fillStyle = color('primary'); ctx.font = '11px JetBrains Mono'; ctx.textAlign = 'right'
    ctx.fillText(`γ = ${g.toFixed(1)}`, plotR, plotT - 8)

    document.getElementById('s7-progress')!.style.width = `${scheduleT * 100}%`
    document.getElementById('s7-gamma-val')!.textContent = `γ = ${g.toFixed(1)}`
  }

  function animate() {
    if (!animating) return
    scheduleT = Math.min(1, scheduleT + 0.002)
    const g = currentGamma()
    const lx = optX + 0.9 * optV
    const grd = grad(lx, g)
    optV = 0.9 * optV - 0.12 * grd
    optX = Math.max(0.1, Math.min(9.9, optX + optV))
    optTrail.push({ x: optX, y: landscape(optX, g) })
    if (optTrail.length > 300) optTrail.shift()
    render()
    if (scheduleT < 1) requestAnimationFrame(animate)
    else { animating = false; document.getElementById('s7-play')!.textContent = '▶ ANIMATE' }
  }

  const playBtn = document.getElementById('s7-play')!
  playBtn.addEventListener('click', () => {
    animating = !animating
    playBtn.textContent = animating ? '⏸ PAUSE' : '▶ ANIMATE'
    if (animating) requestAnimationFrame(animate)
  })
  document.getElementById('s7-reset')!.addEventListener('click', () => {
    animating = false; scheduleT = 0; optX = 1.5; optV = 0; optTrail = []
    playBtn.textContent = '▶ ANIMATE'
    render()
  })
  on('theme', render)
  render()
}


// ═══════════════════════════════════════════════════════════════════
// SECTION 8: RUDY CONGESTION
// ═══════════════════════════════════════════════════════════════════

function initS8() {
  const c = initCanvas('s8-canvas', 440)
  if (!c) return
  const { ctx, W, H } = c
  const N = 28
  const cellW = W / N, cellH = H / N
  let supply = 2.0

  const comps: (Rect & { label: string })[] = [
    { x: 150, y: 120, w: 60, h: 45, label: 'U1' },
    { x: 400, y: 100, w: 70, h: 50, label: 'U2' },
    { x: 650, y: 150, w: 55, h: 55, label: 'U3' },
    { x: 250, y: 300, w: 65, h: 45, label: 'U4' },
    { x: 550, y: 320, w: 60, h: 50, label: 'U5' }
  ]

  const nets = [
    { pins: [0, 1, 3], color: '#e06c75' },
    { pins: [1, 2, 4], color: '#61afef' },
    { pins: [0, 2], color: '#98c379' },
    { pins: [3, 4, 2], color: '#c678dd' }
  ]

  const demand = new Float64Array(N * N)

  function computeDemand() {
    demand.fill(0)
    for (const net of nets) {
      const xs = net.pins.map(i => comps[i].x)
      const ys = net.pins.map(i => comps[i].y)
      const x0 = Math.min(...xs), x1 = Math.max(...xs)
      const y0 = Math.min(...ys), y1 = Math.max(...ys)
      const ci0 = Math.max(0, Math.floor(x0 / cellW))
      const ci1 = Math.min(N - 1, Math.floor(x1 / cellW))
      const cj0 = Math.max(0, Math.floor(y0 / cellH))
      const cj1 = Math.min(N - 1, Math.floor(y1 / cellH))
      const area = Math.max(1, (ci1 - ci0 + 1) * (cj1 - cj0 + 1))
      const demandPerCell = 1.0 / Math.sqrt(area)
      for (let j = cj0; j <= cj1; j++)
        for (let i = ci0; i <= ci1; i++)
          demand[j * N + i] += demandPerCell
    }
  }

  function render() {
    computeDemand()
    ctx.clearRect(0, 0, W, H)

    for (let j = 0; j < N; j++) {
      for (let i = 0; i < N; i++) {
        const ratio = demand[j * N + i] / supply
        if (ratio > 0.05) {
          ctx.fillStyle = heat(Math.min(1, ratio))
          ctx.globalAlpha = 0.4
          ctx.fillRect(i * cellW, j * cellH, cellW + 0.5, cellH + 0.5)
        }
      }
    }
    ctx.globalAlpha = 1
    drawGrid(ctx, W, H, cellW, alpha('base-content', 0.04))

    // Net bounding boxes and lines
    for (const net of nets) {
      const xs = net.pins.map(i => comps[i].x)
      const ys = net.pins.map(i => comps[i].y)
      const x0 = Math.min(...xs), x1 = Math.max(...xs)
      const y0 = Math.min(...ys), y1 = Math.max(...ys)
      ctx.strokeStyle = hexAlpha(net.color, 0.4); ctx.lineWidth = 1.5; ctx.setLineDash([4, 3])
      ctx.strokeRect(x0, y0, x1 - x0, y1 - y0)
      ctx.setLineDash([])
      ctx.strokeStyle = hexAlpha(net.color, 0.3); ctx.lineWidth = 1
      for (let pi = 0; pi < net.pins.length; pi++)
        for (let pj = pi + 1; pj < net.pins.length; pj++) {
          ctx.beginPath()
          ctx.moveTo(comps[net.pins[pi]].x, comps[net.pins[pi]].y)
          ctx.lineTo(comps[net.pins[pj]].x, comps[net.pins[pj]].y)
          ctx.stroke()
        }
    }

    // Components
    for (const comp of comps) {
      ctx.fillStyle = alpha('accent', 0.8)
      ctx.fillRect(comp.x - comp.w / 2, comp.y - comp.h / 2, comp.w, comp.h)
      ctx.strokeStyle = color('accent'); ctx.lineWidth = 2
      ctx.strokeRect(comp.x - comp.w / 2, comp.y - comp.h / 2, comp.w, comp.h)
      ctx.fillStyle = color('accent-content'); ctx.font = 'bold 9px JetBrains Mono'
      ctx.textAlign = 'center'; ctx.fillText(comp.label, comp.x, comp.y + 4)
    }
  }

  dragRects(c.el, comps, () => render())
  const supSlider = document.getElementById('s8-supply') as HTMLInputElement
  const supVal = document.getElementById('s8-supply-val')!
  supSlider.addEventListener('input', () => {
    supply = parseFloat(supSlider.value)
    supVal.textContent = supply.toFixed(1)
    render()
  })
  on('theme', render)
  render()
}


// ═══════════════════════════════════════════════════════════════════
// BOOT
// ═══════════════════════════════════════════════════════════════════

initS1(); initS2(); initS3(); initS4()
initS5(); initS6(); initS7(); initS8()

// Global γ slider — logarithmic mapping
// Slider goes 0..1000 linearly, maps to 0.1..50 exponentially
const gSlider = document.getElementById('gamma-slider') as HTMLInputElement | null
const gVal = document.getElementById('gamma-val')
const G_MIN = 0.1, G_MAX = 50
const G_LOG_MIN = Math.log(G_MIN), G_LOG_MAX = Math.log(G_MAX)
function sliderToGamma(v: number): number {
  return Math.exp(G_LOG_MIN + (v / 1000) * (G_LOG_MAX - G_LOG_MIN))
}
if (gSlider && gVal) {
  // Set initial slider position for γ=1
  gSlider.min = '0'; gSlider.max = '1000'; gSlider.step = '1'
  gSlider.value = String(Math.round((Math.log(1) - G_LOG_MIN) / (G_LOG_MAX - G_LOG_MIN) * 1000))
  gSlider.addEventListener('input', () => {
    const g = sliderToGamma(parseFloat(gSlider.value))
    setGamma(g)
    gVal.textContent = `γ = ${g.toFixed(1)}`
  })
}

// Re-render all sections on theme change
new MutationObserver(() => emit('theme')).observe(
  document.documentElement, { attributes: true, attributeFilter: ['data-theme'] }
)
