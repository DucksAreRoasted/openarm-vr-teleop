"""Whole-pose validation split, including an independent near-vertical hold."""
import numpy as np

# Freeze the original full-plan split by ID: removing or reordering poses must
# not move a validation observation into training.
FULL_IDS = frozenset((100, 110, 111, 120, 121, 130, 131, 140, 141,
    200, 210, 211, 220, 221, 230, 300, 310, 311, 320, 321, 322, 323, 360, 361,
    344, 343, 342, 341, 340, 350, 351, 352, 353, 330))
VALIDATION_IDS = frozenset((110, 121, 140, 210, 221, 310, 321, 344, 341, 351, 361))
VERTICAL_IDS = frozenset((350, 351, 352, 353))


def validation_mask(traj: np.ndarray) -> np.ndarray:
    mask = np.isin(traj, list(VALIDATION_IDS))
    # Keep older/custom trajectory IDs supported, with a deterministic split.
    unknown = ~np.isin(traj, list(FULL_IDS))
    for stage in (1, 2, 3):
        ids = np.unique(traj[unknown & (traj // 100 == stage)])
        mask |= np.isin(traj, ids[1::3])
    return mask


def require_vertical_pairs(data: dict, sides=("left", "right")) -> None:
    # Local import avoids a cycle: runtime fitting also uses validation_mask.
    from lib.runtime_gravity_fit import collect_holds
    for side in sides:
        present = {key[0] for key, held in collect_holds(data, side).items()
                   if 1 in held and -1 in held}
        missing = sorted(VERTICAL_IDS - present)
        if missing:
            raise ValueError(f"{side}: 垂直附近姿态缺少双向停稳数据 {missing}，保留原配置")
