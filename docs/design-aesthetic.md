# Design Aesthetic

All frontend work in this project follows the design language described here. This aesthetic is inspired by [U.S. Graphics Company](https://usgraphics.com) (industrial-catalog functionalism) and the [omfreebdy docs site](https://omfreebdy.dba.wtf) (DaisyUI + Tailwind implementation).

## Core Principles

- **Utilitarian, not decorative.** Every element earns its space. No ornament.
- **Terminal-native.** Monospace type, square corners, information-dense layouts.
- **Theme-aware.** All 17 omfreebdy themes must work. Never hard-code colors — use DaisyUI semantic tokens (`base-100`, `base-200`, `base-300`, `base-content`, `primary`, `secondary`, `accent`, `neutral`, `info`, `success`, `warning`, `error`).
- **The UI disappears.** For the KVM control specifically, the video feed is the product. Controls exist to serve it, not compete with it.

## Typography

- **Font:** JetBrains Mono everywhere (body, headings, labels, buttons).
- **Body:** 0.875rem, weight 300, line-height 1.7.
- **Headings:** weight 700, negative letter-spacing (-0.04em for h1, -0.02em for h2).
- **Labels/buttons:** 0.55rem-0.65rem, uppercase, letter-spacing 0.1em-0.2em, weight 600-700.
- **Hierarchy through weight contrast:** thin body text against bold headings.

## Border Radius

**Zero. Everywhere.** No rounded corners on any element — buttons, cards, inputs, badges, code blocks, modals. Set DaisyUI variables:

```css
--rounded-box: 0;
--rounded-btn: 0;
--rounded-badge: 0;
```

## Color

- Never use raw hex values in components. Always DaisyUI semantic tokens.
- Use `base-100` (darkest bg), `base-200` (card/section bg), `base-300` (borders, dividers).
- `base-content` for text, `primary` for accents/links/active states.
- Status colors: `success` (power on, connected), `error` (force off, disconnected), `warning` (reset, caution).
- LED indicators use `success` and `warning` with subtle box-shadow glow matching the theme's color.

## Spacing

- Multiples of 0.25rem. Common values: 0.5rem, 0.75rem, 1rem, 1.5rem.
- Compact UI elements (toolbars, status bars): 0.5rem-0.75rem padding.
- Generous negative space between major sections.

## Buttons

- Uppercase, tracked (letter-spacing 0.1em), small (0.65rem).
- Variants follow DaisyUI: `btn-primary`, `btn-error`, `btn-warning`, `btn-ghost`.
- No border-radius. 1px borders. Subtle hover transitions (0.15s-0.2s).

## Interactive Elements

- Transitions: 0.15s-0.2s ease for color, border, opacity changes.
- Hover: border-color change or slight brightness shift. No dramatic transforms.
- Active/focus: `primary` border color, optional subtle box-shadow.
- Keyboard shortcut indicators use `kbd` class (monospace, square, 1px border).

## Section Labels

- Tiny (0.55rem), uppercase, tracked (0.15em-0.2em), muted (`base-content` at reduced opacity or `neutral`).
- Placed above content blocks as categorical markers.

## USGC Part-Number Convention

Where appropriate, use alphanumeric designations for components/features in documentation (e.g., `KV-01 Video Stream`, `AT-01 Power Control`). This is a documentation convention, not a UI element.

## Reference Implementation

The omfreebdy docs site at `~/src/gitlab.daringbit.com/josh/omfreebdy/docs-site` is the canonical reference for this aesthetic. Key files:

- `src/styles/global.css` — Global styling, component overrides
- `src/styles/omfreebdy-themes.css` — DaisyUI theme definitions (17 themes)
- `src/data/themes.json` — Theme metadata with color values
- `docs-site/scripts/generate-themes.js` — Theme generation from `colors.toml`

## Tech Stack (Frontend)

- **Astro** — Static site generator / build pipeline
- **Tailwind CSS v4** — Utility-first CSS
- **DaisyUI v5** — Component library (heavily customized: zero border-radius, monospace type)
- **Vite** — Dev server with proxy to kvmd backend for API/WS
