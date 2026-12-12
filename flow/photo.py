"""Рисует кристалл из GDS (sky130) в стиле фото под микроскопом: слои металла цветами меди и золота.
python flow/photo.py chip.gds out.jpg [размер]
"""
import sys
import gdstk
import numpy as np
from PIL import Image, ImageDraw, ImageFilter

gds, out = sys.argv[1], sys.argv[2]
N = int(sys.argv[3]) if len(sys.argv) > 3 else 2400

lib = gdstk.read_gds(gds)
top = lib.top_level()[0]
(x0, y0), (x1, y1) = top.bounding_box()
pad = (x1 - x0) * 0.03
x0 -= pad; y0 -= pad; x1 += pad; y1 += pad
s = N / max(x1 - x0, y1 - y0)

# слой sky130 -> (цвет, непрозрачность); снизу вверх, как свет проходит через стопку
LAYERS = [
    ((65, 20), (70, 92, 60), 0.85),    # диффузия
    ((66, 20), (120, 70, 45), 0.70),   # поликремний (затворы)
    ((67, 20), (95, 110, 125), 0.55),  # li1
    ((68, 20), (150, 85, 45), 0.55),   # met1
    ((69, 20), (175, 105, 55), 0.55),  # met2
    ((70, 20), (195, 130, 70), 0.60),  # met3
    ((71, 20), (215, 160, 90), 0.70),  # met4
    ((72, 20), (235, 200, 120), 0.85), # met5 — шины питания сверху
]

img = np.zeros((N, N, 3), np.float32)
img[:] = (28, 32, 30)
for (l, d), col, a in LAYERS:
    polys = top.get_polygons(layer=l, datatype=d)
    m = Image.new("L", (N, N), 0)
    dr = ImageDraw.Draw(m)
    for p in polys:
        pts = p.points
        xy = [((x - x0) * s, (y1 - y) * s) for x, y in pts]
        if len(xy) >= 3:
            dr.polygon(xy, fill=255)
    mask = np.asarray(m, np.float32)[..., None] / 255.0 * a
    img = img * (1 - mask) + np.array(col, np.float32) * mask
    print(f"слой {l}/{d}: {len(polys)} полигонов", flush=True)

# лёгкий блеск и виньетка, как у снимка под микроскопом
yy, xx = np.mgrid[0:N, 0:N].astype(np.float32) / N
v = 1.0 - 0.35 * ((xx - 0.5) ** 2 + (yy - 0.5) ** 2) * 2
g = 1.0 + 0.12 * np.exp(-(((xx - 0.3) ** 2 + (yy - 0.25) ** 2) / 0.08))
img = np.clip(img * v[..., None] * g[..., None], 0, 255).astype(np.uint8)
im = Image.fromarray(img).filter(ImageFilter.GaussianBlur(0.6))
im.save(out, quality=90)
print("готово:", out)
