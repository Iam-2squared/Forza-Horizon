# Coastline GT — HOME preview V3

Cloudflare: https://coastline-gt-home-preview.yosuke-gw.workers.dev/
Source: `index.html`, commit `b3763dfe049e73552749e6245408a284eb523316`.
Deployment: `bb08caa6bd3845238c44bb817e523d55`.

2026-12-11: compact single-column menu stack; World/Solo side by side, Ranking, selected car below. Static inline SVG for the default vehicle; three provisional illustrated cars. Responsive compact landscape CSS. Browser Rendering on the deployed URL verified 390x700 and 844x340 with document width/height equal to viewport, header/menu/car/footer bounds inside viewport, no overlap, and initial vehicle visible. At 390x700, opening the car picker displayed three choices and selecting Storm RS updated the HOME label. Physical iPhone Safari and attachment viewer not verified.

World is an explicitly labeled local test of readiness, late-join cancellation and two 5-second countdowns, not a real multiplayer lobby. Solo is a start-countdown preview. No real KGS session, races or ranking data; no fake ranking records. Production integration remains pending. Do not treat this isolated preview Worker as the game release. No database or other project changes.

Deployment through Cloudflare API; no automatic GitHub deployment configured for this preview.

## Solo V1 — playable prototype

Source commits: `0e05aad` (WebGL game and physics), `8f53996` (HOME integration), `9489aad` (HUD and countdown adjustment). Cloudflare deployment: `502087ad4c7b4e139475c6edec7eb855`.

Closed 2.137 km coastal course, 2 laps, three provisional cars, fixed 120 Hz physics, 5-second countdown, acceleration/brake and right-side drag steering, keyboard controls, drift, wall slowdown, minimap, speed and elapsed time HUD, finish/retry/home and car-specific local best. No cloud ranking or KGS authentication yet. The World lobby remains a labeled preview. Low-poly procedural WebGL assets, no external dependencies. No engine audio yet.

Tests: deterministic controller completed two laps for Aero X1 (89.550s), Storm RS (89.691s), Nova GT (89.440s); lap transition, finish freeze, brake and drift tested. Cloudflare Browser Rendering at 844x340 verified real WebGL, countdown, keyboard acceleration, drift, viewport-bounded HUD and final screenshot after speed HUD reposition. Physical touch device and end-to-end manual full race remain unverified. The elapsed time is a local simulation timer and is not suitable for an official competitive ranking. No changes to KGS or D1.
