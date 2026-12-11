# Coastline GT — HOME preview

Source: `index.html` (self-contained HTML with supplied background). This is a design preview, not the authenticated game. The preview label, placeholder player name and disabled race/logout actions are intentional. Local settings are browser-only.

Cloudflare Worker: `coastline-gt-home-preview`
URL: https://coastline-gt-home-preview.yosuke-gw.workers.dev/
Source commit: `ccfe2036199c0abe1c3f29f95def2b30e2cb80ea`

2026-12-11: Cloudflare API reported successful deployment and enabled workers.dev. External HTTP/browser verification could not be completed. The deployment is a separate static preview Worker, not the game's production Worker. It has no DB, KGS credentials, authentication or game bindings. The source HTML is embedded in the Worker response; this deployment was made through the Cloudflare API, not an automatic GitHub deployment. Do not treat it as the final release.

For game integration, reuse the visual design in the actual authenticated start screen, replace the placeholder with the verified display name, and connect actions to real game APIs. Keep KGS changes separate and preserve the existing services.
