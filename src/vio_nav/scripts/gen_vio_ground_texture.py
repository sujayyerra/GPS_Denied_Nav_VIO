#!/usr/bin/env python3
"""Generate the vio_ground checkerboard+speckle texture for the PX4 gz-sim
optical-flow demo. Run once:
    python3 scripts/gen_vio_ground_texture.py
Writes into $PX4_AUTOPILOT_DIR/Tools/simulation/gz/models/vio_ground/checkerboard.png
(default PX4_AUTOPILOT_DIR=~/Documents/PX4-Autopilot).
"""
import os
import numpy as np
from PIL import Image

PLANE_SIZE_M = 30.0     # must match <size> in vio_ground/model.sdf
CELL_SIZE_M = 0.25      # ~6-8 cells inside the flow camera's ~2.3m footprint @3m alt
PX_PER_CELL = 16
SEED = 42

px4_dir = os.path.expanduser(os.environ.get('PX4_AUTOPILOT_DIR', '~/Documents/PX4-Autopilot'))
out_path = os.path.join(px4_dir, 'Tools/simulation/gz/models/vio_ground/checkerboard.png')

n_cells = int(PLANE_SIZE_M / CELL_SIZE_M)          # 120
img_size = n_cells * PX_PER_CELL                    # 1920

rng = np.random.default_rng(SEED)

# Base checkerboard with per-cell brightness jitter -- a *pure* regular
# checkerboard is a textbook bad optical-flow texture (aperture problem:
# every cell edge looks identical to its neighbour under axis-aligned
# integer-cell shifts). Jitter + speckle below break the periodicity.
i_idx, j_idx = np.meshgrid(np.arange(n_cells), np.arange(n_cells), indexing='ij')
base = np.where((i_idx + j_idx) % 2 == 0, 220.0, 35.0)
jitter = rng.uniform(-15, 15, size=base.shape)
cells = np.clip(base + jitter, 10, 245)

img = np.repeat(np.repeat(cells, PX_PER_CELL, axis=0), PX_PER_CELL, axis=1)

# Sparse high-contrast speckle overlay
speckle_mask = rng.random((img_size, img_size)) < 0.004
speckle_val = rng.choice([0, 255], size=(img_size, img_size))
img = np.where(speckle_mask, speckle_val, img).astype(np.uint8)

os.makedirs(os.path.dirname(out_path), exist_ok=True)
Image.fromarray(img, mode='L').save(out_path)
print(f'Wrote {img_size}x{img_size} texture -> {out_path}')
print(f'{n_cells}x{n_cells} cells @ {CELL_SIZE_M}m each over a {PLANE_SIZE_M}m plane')
