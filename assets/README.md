# VEGA visual identity

| File | Use |
|---|---|
| `banner.svg` | README header (1280 × 400) |
| `vega-logo.svg` | square logo / avatar (256 × 256) |
| `vega-wordmark.svg` | “V.E.G.A” wordmark, drawn like the robot's printed back plate |
| `social-preview.png` | GitHub social preview (1280 × 640) |
| `../docs/img/*.jpg` | photos of the prototype, resized for the web |

Colours: orange `#FF5A1F` (legs and wheels), white `#F4F5F7` (body),
ink `#14181F`, background `#0D1117 → #1B2230`. Font: Inter (converted to
paths, so the SVGs do not depend on installed fonts). Every piece carries
its own background, so it reads on GitHub's light and dark themes.

Regenerate everything with:

```bash
pip install fonttools
python assets/fuente/generar.py      # needs Inter, rsvg-convert and ImageMagick
```
