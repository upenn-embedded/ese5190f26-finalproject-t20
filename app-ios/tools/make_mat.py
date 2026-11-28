"""Draws tools/mat.jpg, a handheld photo of the mat with four tape markers and four blocks."""

from pathlib import Path

from PIL import Image, ImageChops, ImageDraw, ImageFilter

W, H, PX, M = 1016, 762, 3, 200
canvas = Image.new("RGB", ((W + 2 * M) * PX, (H + 2 * M) * PX), (122, 92, 66))
draw = ImageDraw.Draw(canvas)


def p(x, y):
    return (x + M) * PX, (y + M) * PX


draw.rectangle([p(-30, -30), p(W + 30, H + 30)], fill=(206, 204, 198))
for x in range(100, W, 100):
    draw.line([p(x, 0), p(x, H)], fill=(170, 168, 162), width=3)
for y in range(100, H, 100):
    draw.line([p(0, y), p(W, y)], fill=(170, 168, 162), width=3)
for x, y in [(0, 0), (W, 0), (W, H), (0, H)]:
    draw.rectangle([p(x - 20, y - 18), p(x + 20, y + 18)], fill=(234, 196, 38))
for (x, y), color in [
    ((430, 230), (200, 40, 36)),
    ((740, 200), (36, 84, 180)),
    ((560, 470), (48, 140, 70)),
    ((860, 520), (230, 110, 40)),
]:
    draw.rectangle([p(x - 30, y - 30), p(x + 30, y + 30)], fill=color)


def unit(v):
    n = sum(c * c for c in v) ** 0.5
    return [c / n for c in v]


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


# A phone about 1.1 m above the floor, behind the front edge of the mat.
size, focal = (4032, 3024), 3900
cam = [W / 2 + 40, H + 450, 1100]
fwd = unit([W / 2 - cam[0], H / 2 + 40 - cam[1], -cam[2]])
right = unit(cross([0, 0, 1], fwd))
down = cross(right, fwd)
# The ray through photo pixel (x, y) is x * right + y * down + c. Where it meets the floor gives the
# canvas pixel, so the photo to canvas map is a homography.
c = [focal * f - size[0] / 2 * r - size[1] / 2 * d for f, r, d in zip(fwd, right, down)]
rx, ry, rz = zip(right, down, c)
u = [PX * ((cam[0] + M) * k - cam[2] * i) for i, k in zip(rx, rz)]
v = [PX * ((cam[1] + M) * k - cam[2] * j) for j, k in zip(ry, rz)]
coeffs = [n / rz[2] for n in u + v + list(rz[:2])]
photo = canvas.transform(size, Image.PERSPECTIVE, coeffs, Image.BICUBIC, fillcolor=(122, 92, 66))
noise = Image.merge("RGB", [Image.effect_noise(size, 4) for _ in "RGB"])
photo = ImageChops.add(photo, noise, offset=-128)
photo.filter(ImageFilter.GaussianBlur(1.2)).save(Path(__file__).with_name("mat.jpg"), quality=92)
