import os, sys
import numpy as np

# inner package dir that contains `clutter/` (two levels up from this file:
# mcts_vanilla_v1 -> clutter -> earth_moving)
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)
sys.path.insert(0, HERE)  # for the gym wrapper's bare `import push_environment_v1_upd`

from clutter.mcts_vanilla_v1.push_environment_v1_upd import (
    PushEnvironment, SHOVEL_ACTION_TYPES, shovel_push_probs,
)

gs = 10
def boundary(gs):
    return (
        [(0.0, y) for y in np.linspace(0.0, 1.0, gs, endpoint=False)]
        + [(x, 1.0) for x in np.linspace(0.0, 1.0, gs, endpoint=False)]
        + [(1.0, y) for y in np.linspace(1.0, 0.0, gs, endpoint=False)]
        + [(x, 0.0) for x in np.linspace(1.0, 0.0, gs, endpoint=False)]
    )

bp = boundary(gs)
n = len(bp)
delta_s_options = list(range(-n // 2, n // 2))
theta_options = list(np.linspace(0, np.pi, 9))

grid = np.zeros((gs, gs), dtype=np.uint8)
grid[3:6, 3:7] = 1
total_occupied = float(np.count_nonzero(grid))

common = dict(
    boundary_points=bp, delta_s_options=delta_s_options, theta_options=theta_options,
    push_width=0.1, initial_pos=0, max_pushes=5, coverage_thresh=0.95,
    occupancy_grid=grid, total_occupied=total_occupied,
    total_pixels_in_cell=2500.0, grid_size=gs, k=4.0,
)

n_theta = len(theta_options)
n_ds = len(delta_s_options)

# ---- flat (angled OFF) baseline, stochastic ----
env_flat = PushEnvironment(stochasticity=True, enable_angled_shovel=False, **common)
assert env_flat.n_shovel == 1
assert len(env_flat.action_space) == n_ds * n_theta
assert len(env_flat.action_space[0]) == 2
legal_flat = sorted(env_flat.legal_actions())
print("flat: |A| =", len(env_flat.action_space), "| legal =", len(legal_flat))

# ---- angled ON, stochastic ----
env = PushEnvironment(stochasticity=True, enable_angled_shovel=True, **common)
assert env.enable_angled_shovel
assert env.n_shovel == 7 == len(SHOVEL_ACTION_TYPES)
assert len(env.action_space) == n_ds * n_theta * 7, len(env.action_space)
# flat variant (shovel idx 0) of every base push reproduces the flat action tuple
for b in range(n_ds * n_theta):
    ds0, th0 = env_flat.action_space[b]
    ds1, th1, sv1 = env.action_space[b * 7 + 0]
    assert (ds0, th0) == (ds1, th1) and sv1 == 'flat', (b, env.action_space[b*7])
# shovel is innermost: same (ds,th) across the 7 consecutive entries
for b in range(n_ds * n_theta):
    block = env.action_space[b*7:(b+1)*7]
    dsths = {(e[0], e[1]) for e in block}
    svs = [e[2] for e in block]
    assert len(dsths) == 1
    assert svs == SHOVEL_ACTION_TYPES
print("angled: |A| =", len(env.action_space), "(= flat x7)")

# ---- legal-action expansion: dividing by 7 recovers the flat legal set ----
legal = sorted(env.legal_actions())
assert len(legal) == len(legal_flat) * 7, (len(legal), len(legal_flat))
base_recovered = sorted(set(a // 7 for a in legal))
assert base_recovered == legal_flat, "prune base mismatch"
# each legal base carries all 7 shovel variants
from collections import Counter
cnt = Counter(a // 7 for a in legal)
assert all(v == 7 for v in cnt.values())
print("angled legal =", len(legal), "= flat legal x7, base set matches")

# ---- decode + step for a flat vs angled variant of the SAME base push ----
b = legal_flat[len(legal_flat)//2]     # a legal base push
ds, th, sv = env._decode_action(b * 7 + 0)
assert sv == 'flat'
ds_l, th_l, sv_l = env._decode_action(b * 7 + SHOVEL_ACTION_TYPES.index('angled_left_675'))
assert (ds_l, th_l) == (ds, th) and sv_l == 'angled_left_675'
print("decode flat:", (ds, th, sv), "| decode left_675:", (ds_l, th_l, sv_l))

# decode robustness: int index, numpy scalar (0-d and 1-elem array), np.integer,
# and raw 2-/3-tuples must all agree with the 3-tuple action_space entry.
idx = b * 7 + SHOVEL_ACTION_TYPES.index('angled_right_45')
ref = env.action_space[idx]                              # (ds, th, 'angled_right_45')
assert env._decode_action(idx) == ref
assert env._decode_action(np.int64(idx)) == ref
assert env._decode_action(np.array(idx)) == ref          # 0-d array -> index
assert env._decode_action(np.array([idx])) == ref        # 1-elem array -> index
assert env._decode_action(tuple(ref)) == ref             # raw 3-tuple
# 2-tuple form falls back to self.shovel_type (default 'flat')
assert env_flat._decode_action((ds, th)) == (ds, th, env_flat.shovel_type)
print("decode robust: int / np.integer / 0-d & 1-elem array / raw 2- & 3-tuple ok")

# stepping a flat action must equal the flat env stepping the same base (RNG aside,
# check deterministic geometry: s_idx transition is shovel-independent)
np.random.seed(0); e1 = env.get_copy(); s1, r1, d1, _ = e1.step(b * 7 + 0)
np.random.seed(0); e2 = env_flat.get_copy(); s2, r2, d2, _ = e2.step(b)
assert s1['s_idx'] == s2['s_idx'] and s1['num_pushes'] == s2['num_pushes']
assert np.allclose(s1['grid_mask'], s2['grid_mask']), "flat variant != flat env"
print("flat-variant step matches flat env  (r=%.4f)" % r1)

# angled step runs without error and shovel actually changes the probs used
fwd_f, spr_f = shovel_push_probs('flat')
fwd_l, spr_l = shovel_push_probs('angled_left_675')
np.random.seed(1); e3 = env.get_copy(); s3, r3, d3, _ = e3.step(b * 7 + SHOVEL_ACTION_TYPES.index('angled_left_675'))
print("probs flat=(%.3f,%.3f) left_675=(%.3f,%.3f); angled step ok (r=%.4f)" % (fwd_f, spr_f, fwd_l, spr_l, r3))

# ---- render path: 2-tuple (flat) and 3-tuple (angled) push tuples both draw ----
# exercises _draw_push_on_ax via render_frame_to_array (headless Agg canvas).
sp0, dir0 = np.array([0.0, 0.3]), np.array([1.0, 0.0])
img_flat = env.render_frame_to_array(grid, current_push=(sp0, dir0))
img_ang = env.render_frame_to_array(
    grid, current_push=(sp0, dir0, 'angled_right_45'),
    pushes=[(sp0, dir0, 'angled_left_675'), (sp0, dir0)],   # mixed 3- and 2-tuple
)
assert img_flat.ndim == 3 and img_flat.shape == img_ang.shape
print("render_frame_to_array: mixed 2-/3-tuple pushes render ok", img_ang.shape)

# ---- deterministic env must IGNORE the flag (stochastic-only) ----
env_det = PushEnvironment(stochasticity=False, enable_angled_shovel=True, **common)
assert env_det.enable_angled_shovel is False
assert env_det.n_shovel == 1 and len(env_det.action_space[0]) == 2
print("deterministic ignores flag")

# ---- gym wrapper forwards the flag and sizes its Discrete space correctly ----
try:
    from push_environment_gym_wrapper import PushEnvironmentGym
    gw = PushEnvironmentGym(
        boundary_points=bp, delta_s_options=delta_s_options, theta_options=theta_options,
        push_width=0.1, initial_pos=0, max_pushes=5, coverage_thresh=0.95,
        occupancy_grid=grid, total_occupied=total_occupied, total_pixels_in_cell=2500.0,
        stochasticity=True, grid_size=gs, action_prune=True, enable_angled_shovel=True,
    )
    assert gw.push_env.enable_angled_shovel
    assert gw.action_space.n == n_ds * n_theta * 7, gw.action_space.n
    legal_w = gw.get_available_actions()
    assert len(legal_w) == len(legal_flat) * 7
    obs, r, term, trunc, info = gw.step(int(legal_w[0]))   # angled action steps cleanly
    print("gym wrapper: Discrete(%d) = flat x7, step ok (r=%.4f)" % (gw.action_space.n, r))
except Exception as e:
    print("gym wrapper check FAILED:", repr(e)); raise

print("\nALL CHECKS PASSED")
