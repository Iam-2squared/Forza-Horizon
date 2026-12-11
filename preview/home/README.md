# Coastline GT — HOME preview V3

Cloudflare: https://coastline-gt-home-preview.yosuke-gw.workers.dev/
Source: `index.html`, commit `b3763dfe049e73552749e6245408a284eb523316`.
Deployment: `bb08caa6bd3845238c44bb817e523d55`.

2026-12-11: compact single-column menu stack; World/Solo side by side, Ranking, selected car below. Static inline SVG for the default vehicle; three provisional illustrated cars. Responsive compact landscape CSS. Browser Rendering on the deployed URL verified 390x700 and 844x340 with document width/height equal to viewport, header/menu/car/footer bounds inside viewport, no overlap, and initial vehicle visible. At 390x700, opening the car picker displayed three choices and selecting Storm RS updated the HOME label. Physical iPhone Safari and attachment viewer not verified.

World is an explicitly labeled local test of readiness, late-join cancellation and two 5-second countdowns, not a real multiplayer lobby. Solo is a start-countdown preview. No real KGS session, races or ranking data; no fake ranking records. Production integration remains pending. Do not treat this isolated preview Worker as the game release. No database or other project changes.

Deployment through Cloudflare API; no automatic GitHub deployment configured for this preview.