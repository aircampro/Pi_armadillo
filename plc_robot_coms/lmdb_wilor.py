#
# Functions to convert lmdb dataset to wilor
#
import numpy as np
import sys

numpy_major_version = int(np.__version__.split('.')[0])
if numpy_major_version < 2:
    print(f"Warning: Detected numpy version {np.__version__}. For optimal performance, please upgrade to numpy 2.x or later.")
    sys.modules['numpy._core'] = sys.modules['numpy.core']
    sys.modules['numpy._core.multiarray'] = sys.modules['numpy.core.multiarray']
    sys.modules['numpy._core.numeric'] = sys.modules['numpy.core.numeric']

# ── Left-hand convention flip ─────────────────────────────────────────────────
# LMDBs store the left hand in true SMPLX-left convention; the model operates in
# right-hand (WiLoR) convention, so the left hand is converted by conjugating
# each joint rotation R with the MANO-frame flip diag(1, -1, -1) (a 180 deg
# rotation about the joint-local x-axis). The element-wise mask below is that
# conjugation: (R_flip @ R @ R_flip)[i,j] = sign_i * sign_j * R[i,j],
# sign = [1, -1, -1]. Uses the Zhou et al. row-based rot6D convention.
_LEFT_HAND_FLIP_MASK = np.array([
    [ 1.0, -1.0, -1.0],
    [-1.0,  1.0,  1.0],
    [-1.0,  1.0,  1.0],
], dtype=np.float32)

def _rot6d_to_matrix_np(d6):
    """6D rotation (Zhou et al., Gram-Schmidt) -> (..., 3, 3). Rows are b1,b2,b3."""
    a1, a2 = d6[..., :3], d6[..., 3:]
    b1 = a1 / np.linalg.norm(a1, axis=-1, keepdims=True)
    b2 = a2 - np.sum(b1 * a2, axis=-1, keepdims=True) * b1
    b2 = b2 / np.linalg.norm(b2, axis=-1, keepdims=True)
    b3 = np.cross(b1, b2, axis=-1)
    return np.stack((b1, b2, b3), axis=-2)

def _matrix_to_rot6d_np(matrix):
    """(..., 3, 3) -> 6D by dropping the last row (rows 0,1)."""
    batch_dim = matrix.shape[:-2]
    return matrix[..., :2, :].copy().reshape(*batch_dim, 6)

def flip_left_hand_features(left_feats):
    """Flip left-hand rot6D features (T, >=90) from SMPLX-left into right-hand
    convention. Operates on the first 90 dims (15 joints x 6D); trailing dims
    pass through. The 6D -> matrix -> 6D round-trip also re-orthonormalizes,
    identical to how the training data was prepared."""
    left = left_feats.astype(np.float32, copy=False)
    T_len = left.shape[0]
    pose_6d = left[:, :90].reshape(T_len * 15, 6)
    mats = _rot6d_to_matrix_np(pose_6d) * _LEFT_HAND_FLIP_MASK
    flipped = _matrix_to_rot6d_np(mats).reshape(T_len, 90)
    if left.shape[-1] > 90:
        return np.concatenate([flipped, left[:, 90:]], axis=-1)
    return flipped
