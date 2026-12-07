"""2-D toy world shared by peel_diagram.py and peel_gif.py: runs study A's peel() logic on a slice."""
import numpy as np
from scipy import ndimage

N = 30
yy, xx = np.mgrid[0:N, 0:N]
ang = np.arctan2(yy - 15, xx - 15)
radius = 12.5 + 1.2 * np.sin(3 * ang) + 0.8 * np.cos(5 * ang + 1)
fk = np.hypot(xx - 15, yy - 15) <= radius                     # where FK says the flange can go
floor_y = 6                                                    # rows below this are under the floor
valid = fk.copy()                                             # does a collision-free candidate exist?
valid &= yy >= floor_y                                        # flange under the floor → collides
valid &= ~((xx >= 11) & (xx <= 18) & (yy >= 9) & (yy <= 21))   # flange inside / against the torso
valid &= ~((xx >= 25) & (yy >= 12) & (yy <= 17))              # bump on the right: arm hits the other arm


def shell_of(occ, checked):
    six = ndimage.generate_binary_structure(2, 1)
    lab, _ = ndimage.label(~occ, structure=six)
    border = np.unique(np.concatenate([lab[[0, -1]].ravel(), lab[:, [0, -1]].ravel()]))
    outside = np.isin(lab, border[border > 0])
    return occ & ndimage.binary_dilation(outside, structure=six) & ~checked


occ, checked = fk.copy(), np.zeros_like(fk)
rounds = []                                                   # (shell, removed) per round
while True:
    sh = shell_of(occ, checked)
    if not sh.any():
        break
    rem = sh & ~valid
    rounds.append((sh.copy(), rem.copy()))
    occ &= ~rem
    checked |= sh
kept_checked = checked & occ
interior = occ & ~checked
hidden_bad = interior & ~valid

