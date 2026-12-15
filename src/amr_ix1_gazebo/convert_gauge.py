import sys
import cv2
import numpy as np

if len(sys.argv) < 3:
    print("Usage: python3 convert_gauge.py <input_image> <output_png>")
    sys.exit(1)

src_path = sys.argv[1]
dst_path = sys.argv[2]

bgr = cv2.imread(src_path, cv2.IMREAD_COLOR)
if bgr is None:
    raise RuntimeError(f"Could not read image: {src_path}")

h, w = bgr.shape[:2]

# 1. Flood-fill background from all 4 corners with tight tolerance
ff_mask = np.zeros((h + 2, w + 2), dtype=np.uint8)
for seed in [(0, 0), (w - 1, 0), (0, h - 1), (w - 1, h - 1)]:
    if ff_mask[seed[1] + 1, seed[0] + 1] == 0:
        cv2.floodFill(
            bgr.copy(), ff_mask, seed, (0, 0, 0),
            loDiff=(8, 8, 8), upDiff=(8, 8, 8),
            flags=4 | (255 << 8) | cv2.FLOODFILL_MASK_ONLY
        )

bg = ff_mask[1:-1, 1:-1] > 0

# Also handle fake checkerboard backgrounds if present outside the object
b, g, r = cv2.split(bgr)
sat = np.maximum(np.maximum(r, g), b).astype(np.int16) - np.minimum(np.minimum(r, g), b).astype(np.int16)
min_c = np.minimum(np.minimum(r, g), b).astype(np.int16)
checker = (sat < 20) & (min_c > 185)
fg_raw = np.where(bg | checker, 0, 255).astype(np.uint8)

# 2. Fill all interior holes inside the outer gauge silhouette (protects white dial face!)
contours, _ = cv2.findContours(fg_raw, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
solid_mask = np.zeros((h, w), dtype=np.uint8)
if contours:
    # Keep the main gauge contour (and any significant attached parts > 2% of image area)
    min_area = 0.02 * h * w
    valid = [c for c in contours if cv2.contourArea(c) >= min_area]
    if not valid:
        valid = [max(contours, key=cv2.contourArea)]
    cv2.drawContours(solid_mask, valid, -1, 255, thickness=cv2.FILLED)
else:
    solid_mask = np.where(bg, 0, 255).astype(np.uint8)

# Smooth edges slightly
alpha = cv2.GaussianBlur(solid_mask, (3, 3), 0)

bgra = cv2.cvtColor(bgr, cv2.COLOR_BGR2BGRA)
bgra[:, :, 3] = alpha

# 3. Auto-crop transparent margins around the gauge
ys, xs = np.where(alpha > 10)
if len(xs) > 0 and len(ys) > 0:
    pad = 4
    x1, x2 = max(0, xs.min() - pad), min(w, xs.max() + pad + 1)
    y1, y2 = max(0, ys.min() - pad), min(h, ys.max() + pad + 1)
    bgra = bgra[y1:y2, x1:x2]

cv2.imwrite(dst_path, bgra)
print(f"Saved clean transparent gauge to: {dst_path} ({bgra.shape[1]}x{bgra.shape[0]})")
