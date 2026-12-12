"""Раскраска размещённого кристалла по блокам ядра (как подписанные фото кристаллов).
python flow/unitmap.py cells.tsv.gz out.png
Триггеры сохраняют имена регистров из RTL (prf, iq_, rb_...), по ним и красим;
комбинационную логику — цветом блока, чьих триггеров рядом больше всего.
"""
import gzip, re, sys
import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

UNITS = [  # (имя, цвет, регулярка по началу имени регистра)
    ("Регистровый файл", (240, 90, 70), r"prf"),
    ("Очередь выдачи", (250, 190, 60), r"iq_"),
    ("ROB", (90, 170, 250), r"rb_|rob_"),
    ("Очередь памяти", (120, 220, 120), r"lq_|wtab|resv|dr[01]|amo"),
    ("Предсказатель", (200, 120, 240), r"pht|bim|cho|btb|ras|aras|gh|t_"),
    ("Переименование", (60, 220, 220), r"rat|arat|ck_|freev|rdy|rec"),
    ("Выборка", (250, 140, 200), r"fq_|pcf"),
    ("Умножение/деление", (230, 230, 230), r"m_|md_|dv_|div"),
]
RX = [re.compile(r"^\\?(" + u[2] + r")") for u in UNITS]

src, out = sys.argv[1], sys.argv[2]
op = gzip.open if src.endswith(".gz") else open
rows = [l.rstrip("\n").split("\t") for l in op(src, "rt", encoding="utf-8", errors="replace")]
dw, dh = float(rows[0][2]), float(rows[0][3])
N = 900
sx = N / max(dw, dh)
W, H = int(dw * sx) + 1, int(dh * sx) + 1
cnt = np.zeros((len(UNITS), H, W), np.float32)
dens = np.zeros((H, W), np.float32)
nff = [0] * len(UNITS)
for name, master, x, y in rows[1:]:
    if "fill" in master or "tap" in master or "decap" in master:
        continue
    gx, gy = min(W - 1, int(float(x) * sx)), min(H - 1, int(float(y) * sx))
    dens[H - 1 - gy, gx] += 1
    if "df" in master or "dl" in master:
        for k, rx in enumerate(RX):
            if rx.match(name):
                cnt[k, H - 1 - gy, gx] += 1; nff[k] += 1
                break


def blur(a, r):
    im = Image.fromarray(a)
    return np.asarray(im.filter(ImageFilter.GaussianBlur(r)), np.float32)


# своё размытие на float через сдвиги (PIL не размывает режим F у старых версий)
def gblur(a, r):
    k = np.exp(-0.5 * (np.arange(-3 * r, 3 * r + 1) / r) ** 2); k /= k.sum()
    a = np.apply_along_axis(lambda v: np.convolve(v, k, "same"), 0, a)
    return np.apply_along_axis(lambda v: np.convolve(v, k, "same"), 1, a)


sm = np.stack([gblur(c, 6) for c in cnt])
lab = sm.argmax(0)
has = sm.max(0) > 1e-3
d = gblur(dens, 1.2); d = np.clip(d / (np.percentile(d[d > 0], 95) + 1e-6), 0, 1)
col = np.array([u[1] for u in UNITS], np.float32)
img = np.zeros((H, W, 3), np.float32) + 14
rgb = col[lab] * (0.25 + 0.75 * d[..., None])
img = np.where(has[..., None], rgb, 40 + 140 * d[..., None])
# лёгкая «металлическая» фактура: шум и виньетка
rng = np.random.default_rng(1)
img *= (0.92 + 0.08 * rng.random((H, W, 1)))
yy, xx = np.mgrid[0:H, 0:W]
vig = 1 - 0.35 * (((xx - W / 2) / W) ** 2 + ((yy - H / 2) / H) ** 2) * 2
img *= vig[..., None]
im = Image.fromarray(np.clip(img, 0, 255).astype(np.uint8)).resize((W * 2, H * 2), Image.LANCZOS)

# легенда справа
try:
    font = ImageFont.truetype("C:/Windows/Fonts/segoeui.ttf", 26)
    fb = ImageFont.truetype("C:/Windows/Fonts/segoeuib.ttf", 30)
except OSError:
    font = fb = ImageFont.load_default()
LW = 520
canvas = Image.new("RGB", (im.width + LW, max(im.height, 60 + 46 * len(UNITS) + 140)), (10, 10, 12))
canvas.paste(im, (0, 0))
dr = ImageDraw.Draw(canvas)
x0 = im.width + 30
dr.text((x0, 24), "Блоки ядра шириной 4", fill=(240, 240, 240), font=fb)
for k, (n, c, _) in enumerate(UNITS):
    y = 80 + 46 * k
    dr.rectangle([x0, y + 6, x0 + 28, y + 34], fill=c)
    dr.text((x0 + 44, y), f"{n}  ({nff[k]} триггеров)", fill=(220, 220, 220), font=font)
y = 80 + 46 * len(UNITS) + 20
dr.text((x0, y), f"кристалл {dw/1000:.2f} × {dh/1000:.2f} мм, sky130", fill=(170, 170, 170), font=font)
dr.text((x0, y + 36), f"ячеек: {len(rows)-1}", fill=(170, 170, 170), font=font)
canvas.save(out, quality=90)
print("сохранено", out, canvas.size, "триггеров по блокам:", dict(zip([u[0] for u in UNITS], nff)))
