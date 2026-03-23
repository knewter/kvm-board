// atx.ts — ATX LED polling and power control

type LedCallback = (power: boolean, hdd: boolean) => void;
let onLedChange: LedCallback | null = null;
let pollInterval: ReturnType<typeof setInterval> | null = null;

export function setLedCallback(cb: LedCallback) {
  onLedChange = cb;
}

async function pollAtx() {
  try {
    const r = await fetch('/api/atx');
    if (r.ok) {
      const d = await r.json();
      onLedChange?.(d.power_led, d.hdd_led);
    }
  } catch (_) {}
}

export function startPolling(intervalMs = 2000) {
  pollAtx();
  pollInterval = setInterval(pollAtx, intervalMs);
}

export function stopPolling() {
  if (pollInterval) clearInterval(pollInterval);
}

export async function powerPress() {
  await fetch('/api/atx/power', { method: 'POST' });
}

export async function forceOff() {
  await fetch('/api/atx/power-long', { method: 'POST' });
}

export async function resetPress() {
  await fetch('/api/atx/reset', { method: 'POST' });
}
