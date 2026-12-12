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


## Solo V2 — independent steering and coastal resort

Source commits `10cfa51`, `2fef129`, `006f28f`, `a6e4468`; Cloudflare deployment `6c7919e6c80e4355bca85d8673d0421f`.

World-space position and heading; steering modifies the heading only while steering input is nonzero. Releasing the wheel returns only its visual/input position to neutral, not vehicle heading. Camera follows vehicle heading. Track is used for local signed progress and boundary collision; a collision slows the vehicle without aligning its heading. Hold brake after stopping to reverse. Same icon on both pedals; brake red, accelerator green, no visible text. More winding 1.794 km circuit, two laps; left/right curvature, elevation changes. Procedural shoreline, water shader, beach umbrellas, hotels, villas, sidewalks, street lights, palms, rocks, guardrails and improved sports-car mesh. Local best key version bumped because course/physics changed.

Deterministic test controller (not in playable game) completed both laps without contact: Aero X1 95.297s, Storm RS 94.903s, Nova GT 95.649s. Zero-steer acceleration reached a boundary with no heading change; releasing steering maintained heading exactly. Deployed browser screenshot at 844x340 verified rendering and textless pedals. Physical iPhone touch and manual two-lap play still require real-device validation. Graphics remain procedural stylized 3D, not photorealistic. KGS, World and shared ranking not changed.


## Solo V3 — collision response, larger controls and richer scenery

Source commits `a725530`, `e583b0c`; Cloudflare deployment `86c2192baf1b48d2ab7dc0c375b81a2d`.

Barrier collisions resolve velocity into normal and tangential components. Glancing impacts preserve tangential momentum with light friction; more perpendicular collisions lose more speed and may rebound. Collision-only yaw impulse; free-driving steering remains independent of the road. Enlarged icon-only pedals and steering wheel. Procedural sunlight using screen-space normals where supported, finer asphalt, landscaping, villas/hotel balconies, marina/sailboats, roadside furniture, curbs and layered hills. Graphics remain stylized procedural WebGL; real-device GPU performance and touch play not yet tested.

Physics checks at 40 m/s initial speed: 0.12 rad glancing hit retained 37.484 m/s, 0.4 rad 34.004 m/s, 0.8 rad 25.623 m/s, normal impact rebounded at 9.596 m/s. All three cars completed two laps without contact (94.9–95.7s) under deterministic test input, with no automatic free-driving heading change. New local record namespace for changed physics. Cloudflare screenshot confirmed rendering at 844×340. No changes to World networking, KGS or cloud ranking.


## Solo V4 — visual upgrade and portrait controls

Source commits `07d8e45`, `9763ac1`, `804fe97`; Cloudflare deployment `404e4498d62a4334b2568aa851ac7a86`. Retains the V3 real WebGL game and physics (unchanged), not the separate local 2D mockup. Portrait pedals now share a horizontal row. Smooth vertex normals and subdivided car body and cabin, paint/glass environment reflections, procedural 3D sky/clouds, distance-filtered waves, detailed palm leaflets, rock formations, terrain, windows and paving. Initial V4 landscape screenshot verified 3D rendering; final wave refinement deployed. Final browser verification initially rate-limited; real-device performance and full manual race not verified. No KGS/World/ranking changes.
