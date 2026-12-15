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


## KGS authentication V1 — deployed 2026-12-12

KGS01 PR #54 merged as `3fa357c` into `migration/cloudflare-workers`; Cloudflare build `cfe1697f-8b9a-482d-9e74-717bd09648da` succeeded. Coastline HOME/auth source commits `fea7adc`, `cb6731c`; Worker version `954b062f5bce462abac6523ca129bffc`. Existing Solo V4 JS unchanged. KGS login requires cohort (11th or 12th), attendance number, and existing four-digit personal PIN. The dedicated integration key was generated and installed in both Workers' secret bindings, not committed or exposed. `KGS_AUTH` service binding calls the existing KGS Worker; preserve secret binding on subsequent uploads. No DB migration. Host-only Secure HttpOnly SameSite=Lax cookies, server-generated device attempt ID, origin check, bounded JSON, no-store, server-verified session for HOME, solo.js and Solo start, escaped display name, revoking logout. Existing shared KGS attempt limits apply. Login and session failure fail closed; no guest bypass. World and shared ranking remain unimplemented previews.

Live browser verification at 390x700: cohort options, login form, no unauthenticated HOME, session and solo.js 401, invalid input 400, random invalid token sent to KGS and rejected 401, stale cookie cleared, logout without session 200, viewport no overflow. No real student's PIN or account used; successful live login/logout with a permitted real account remains unverified. No new data collected other than KGS's existing dedicated sessions; local solo best remains device-local. KGS secret values must never be printed, copied to clients, or committed.


## Online presence V1 — 2026-12-12

Source commits `bc8b866`, `b550459`, `103cbd0`, `fec30c9`; Worker version `ce22e481aad440ac889b11ca208d8916`. HOME menu moved toward the top; ONLINE panel below car selection and below login form. Existing KGS account badge and Solo JS preserved. New SQLite Durable Object `CoastlinePresence` binding `PRESENCE`, migration tag `presence-v1`; preserve this binding and the existing KGS service/secret on future deploys (do not rerun the migration). Authenticated heartbeat every 30s while visible, expires after 90s without renewal, immediate session removal on successful logout, member deduplication across sessions, alarm cleanup. Public list exposes only ephemeral random aliases and count; authenticated list uses KGS display names, never IDs in the response. No KGS Worker/database changes. Live browser login at 390×700 confirmed panel below form, no overflow, public endpoint 200, private endpoint 401 without a session, UI count rendered. Positive live login/presence with real accounts and multi-device behavior not tested in this update; HOME layout check initially rate limited.


## World / ranked Solo V1 — 2026-12-12

Source commits `d9637b3`, `16c4b4f`, `5f75250`, `70076fb`, `2bf3071`, `e9df670`, `495ea33`, `18f243c`, `af14cce`; Cloudflare Worker version `479015b8b8b24bbf8a02ad47ea1e7a50`. New SQLite Durable Object class `CoastlineRace`, binding `RACE`, migration tag `race-v1` (previous `presence-v1`); preserve RACE, PRESENCE, KGS_AUTH and secret binding on later uploads, do not rerun migrations. One shared World lobby (2–8 drivers), one Solo room per KGS identity, one leaderboard object. KGS verifies race API requests; no client time or position submission. Server advances shared physics at 120 Hz on incoming commands, client polls every 350 ms with prediction/extrapolation. Waiting order determines staggered starting grid. All READY -> 5s join window; late arrival resets it -> 5s cinematic orbit -> 5s starting countdown. World name labels, momentum-based approximate vehicle collisions, race standings, finish spectator NEXT/SKIP and live standings until completion. Personal best per KGS member shared between modes, ascending two-lap course time measured from crossing start line; race placement uses finish order. Only newly completed server races count; prior local records not imported. 4 minute race cap and 18s disconnected-driver DNF. No test identities or times entered into production rankings. No changes to KGS or presence storage.

Verification: isolated mock clock/storage tests passed all-ready, late join reset, ordered grid, intro/countdown, start, collision momentum transfer, finish/ranking callback. Full simulated Solo through server command loop completed 3.587 km in 103.092s and invoked best record once. Cloudflare live unauthenticated login, race/solo script and ranking API access denial (401), public presence 200. Browser Rendering with synthetic four-driver state verified WebGL error 0, cinematic GRID and four name labels; this did not access or alter live authenticated game sessions. Real KGS multi-device play, live authenticated rank persistence, latency and mobile GPU performance not yet verified; polling is a first-version approach, not a low-latency WebSocket implementation. Collision uses approximate vehicle radius, not full mesh physics.


## Four-lane circuit and manual drift — 2026-12-12

Source commits `97bbb79`, `700822c`, `ff0868f`, `0d17b3c`, `dcf385a`, `6c2dc74`; deployed Worker version `c32724f123d7460bb5f0cd27a7c03734`. Road width 20m (4 x 5m), extra curvature, 1.730km/lap, 3.460km total. Roadside scenery moved outward, four-wide staggered start grid. Stronger steering response and drag sensitivity. Dedicated purple drift toggle (tap to engage/disengage; steer while engaged; Shift hold on keyboard); controlled slip and handbrake drag, restores grip on release. Same server and browser physics; drift boolean validated and synchronized. New course version 2 and room/leaderboard namespaces; old best records retained in old storage, not mixed into new ranking. Existing KGS, presence, race bindings and migration tags preserved. Physics tests: all three cars finished without contact in 91.49–92.35s; server command loop completed in 92.667s, invoked new best save once. Simulated 30m/s drift produced 0.463rad slip, decayed to 0.00070rad after release. Eight grid cars minimum center spacing 5.025m. Synthetic browser test 844x340: WebGL error 0, drift on/off propagated to input, all four controls inside viewport, no overlap. Portrait test rate-limited; real authenticated multiplayer and mobile handling remain unverified. No test times written into production leaderboard.


## Asphalt-inspired drift / nitro / launch — 2026-12-12

Source commits `3ff3997`, `ab57b1e`, `0b353ee`, `ab12d6d`, `31e9798`; Worker version `1144018074774bbd8a845bb957525917`. Dedicated drift button removed; tap brake during driving to toggle drift, steer to charge nitro, tap brake again or nitro to cancel; sustained brake applies braking. Manual accelerator and wheel retained (not TouchDrive). Nitro button on right, HUD charge meter, single tap normal, blue timing window second tap perfect, near-full quick double tap shockwave, up to +35% speed cap. Keyboard N/Shift nitro. Countdown inputs accepted server-side; accelerator rising edge 3.2–1.7s before GO and held through GO arms 1.8s launch boost, no movement before GO. New ruleset/course API version 3 and separate room/leaderboard namespaces; previous records retained. Client snapshot correction now uses a consistent authoritative pose rather than mixing coordinates with mismatched track progress; slightly reduced steering sensitivity. No KGS or persistence migration. Tests: three cars 91.55–92.42s without wall hits; mock server launch timing success at 2.9s and rejection of 4.5s, 0.9s and release; drift charge, perfect and shockwave verified. Synthetic browser at 390x700 confirms countdown control visibility, accelerator input, brake drift, double tap shockwave, WebGL error 0 and no overlap. Real authenticated races, actual touch and user-reported unspecified bug not fully verified; 350ms poll and network latency remain limitations.


## Motion stability and rendering optimization — 2026-12-12

Source commits `976c7f9`, `d40b63d`, `857ad8e`, `2377d33`, `a2b760c`, `138701f`; deployed Worker version `ce1300c5aee743528f958b82e4d06cc2`. Server snapshots include simulation timestamp, retain fixed-step elapsed time across irregular requests; client clock is monotonic with bounded RTT correction. Active polls 200ms, lobby 450ms. Local and remote display transforms absorb server corrections separately from physics, decay gradually, and limit prediction during connection stalls. Camera follows smoothed pose. Spatial chunk culling, adaptive render resolution, shared noise texture, depth-first rendering and simplified water/sky shading reduce GPU work. Physics, controls, course version 3 and ranking namespace unchanged. Mock server with intervals up to 2.2s preserved 4.45s elapsed time. Synthetic two-car browser scene with deliberate 6m coordinate correction: no full-position snap, final error below 1mm, WebGL error 0; in two seconds rendered frames increased from 13 (first smoothing build) to 28 (optimized build), not a physical iPhone FPS benchmark. Real-device FPS and authenticated multiplayer stability remain unverified; 200ms HTTP polling remains a limitation. No production ranking records modified.
