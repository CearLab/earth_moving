import numpy as np
import matplotlib.pyplot as plt
import cv2
import copy


# ─────────────────────────────────────────────────────────────────────────────
# Angled-shovel stochastic-push model (stochastic mode only).
# Each shovel type reduces to two knobs consumed by apply_stochastic_rect_push:
#   fwd_prob               - fraction of a dirt pixel that goes straight forward
#   remaining_split_right  - of the sideways remainder, the fraction sent to the
#                            +normal ("right") cell (the rest goes left)
# An angled blade (a) sends LESS forward and (b) biases the sideways squirt toward its
# open side. Simplest model that captures both: PROJECT the flat push onto the tilted
# blade — a cosθ share keeps going forward, the rest is thrown sideways to the open side,
# growing with sinθ:
#     fwd_prob(θ)              = FWD_FLAT · cosθ
#     remaining_split_right(θ) = ½(1 + s·sinθ),   s=+1 right / −1 left
# Both reduce EXACTLY to the flat values (0.75, 0.5) at θ=0 and stay valid probs for
# θ in [0, 90°]. (This replaced a softmax with a κ=ln6 steering sharpness — same monotonic
# shape and same flat anchor, dropped for the plain cos/sin projection.)
# ─────────────────────────────────────────────────────────────────────────────
SHOVEL_GEOM = {                      # (blade angle deg, deflection side)
    'flat':             (0.0,   0),
    'angled_right_225': (22.5, +1),
    'angled_right_45':  (45.0, +1),
    'angled_right_675': (67.5, +1),
    'angled_left_225':  (22.5, -1),
    'angled_left_45':   (45.0, -1),
    'angled_left_675':  (67.5, -1),
}
FWD_FLAT = 0.75                                      # flat-shovel forward prob (the anchor; rest splits sideways)
# STEER_GAIN / KAPPA were the softmax steering constants; the cos/sin projection needs no sharpness constant.


def shovel_push_probs(shovel_type):
    """Return (fwd_prob, remaining_split_right) for a shovel type from the cos/sin
    projection above. Reduces to the flat values (0.75, 0.5) at θ=0."""
    theta_deg, s = SHOVEL_GEOM[shovel_type]
    th = np.radians(theta_deg)
    fwd_prob = FWD_FLAT * np.cos(th)
    remaining_split_right = 0.5 * (1 + s * np.sin(th))
    return fwd_prob, remaining_split_right


# Ordered shovel list used as the extra action dimension when angled-shovel
# actions are enabled (enable_angled_shovel=True, stochastic mode only). Index 0
# is 'flat', so the first shovel variant of every (delta_s, theta) push exactly
# reproduces the old flat-shovel action.
SHOVEL_ACTION_TYPES = list(SHOVEL_GEOM.keys())

# (fwd_prob, remaining_split_right) depend ONLY on FWD_FLAT and the blade's SHOVEL_GEOM
# entry, so they are constant per blade. Precompute them once at import; apply_stochastic_
# rect_push then looks them up per push instead of redoing cos/sin on every action (it runs
# thousands of times in MCTS rollouts).
# NOTE: frozen at import — if you ever change FWD_FLAT / SHOVEL_GEOM at runtime, rebuild this dict.
SHOVEL_PUSH_PROBS = {st: shovel_push_probs(st) for st in SHOVEL_ACTION_TYPES}

class PushEnvironment:
    """
    Original PushEnvironment with MCTS compatibility methods added.
    This maintains your original boundary-based physics and logic.
    """
    def __init__(self, boundary_points, delta_s_options, theta_options, push_width, initial_pos, max_pushes, coverage_thresh, occupancy_grid, total_occupied, total_pixels_in_cell=0.0, stochasticity=False, grid_size=20, action_prune=True, k=2.0, gamma=0.8, enable_angled_shovel=False):
        self.boundary_points = boundary_points
        self.delta_s_options = delta_s_options
        self.theta_options = theta_options
        self.push_width = push_width
        self.boundary_len = len(boundary_points)
        self.max_pushes = max_pushes
        self.coverage_thresh = coverage_thresh
        # self.BB_SIZE = 500                                 # Size of the bounding box in real-world units mm
        self.BB_SIZE = 0.5                                   # Size of the bounding box in real-world units meters
        self.grid_size = grid_size
        self.grid_res = 1.0 / grid_size
        self.grid_real_res = self.BB_SIZE * self.grid_res  # Real-world size of each grid cell
        self.grid_offset = np.array([0.0, 0.0])            # Assuming grid starts at (0,0) in world coordinates
        self.stochastic_push = stochasticity
        self.total_pixels_in_cell = total_pixels_in_cell  # Only used if stochastic_push is True
        self.action_prune = action_prune
        self.gamma = gamma
        self.k = k
        # Max boundary walk is max(|delta_s|): the relative range [-n/2, n/2-1] is asymmetric,
        # so max(delta_s_options) = n/2 - 1 undercounted a walk of delta_s = -n/2 by 1 segment.
        # This also makes the constant match PushEnvironmentMuzero's absolute-actions override
        # (sqrt(2)*gs + n/2), so terminal rewards are on the same scale across both envs.
        self.max_length = np.sqrt(2) * grid_size + np.max(np.abs(delta_s_options))

        if self.stochastic_push:
            print("Stochastic push enabled.")
        else:
            print("Deterministic push enabled.")

        self.total_occupied = total_occupied

        self.initial_state = {
            "s_idx": initial_pos,
            "grid_mask": occupancy_grid.copy(),
            "num_pushes": 0,
            "length": 0.0,
            "len_pushes": 0.0,
            "len_path": 0.0
        }

        self.shovel_type = 'flat'  # Default shovel type (used when angled-shovel actions are OFF)
        # self.shovel_type = 'angled_left_25'
        self.current_state = copy.deepcopy(self.initial_state)

        # Angled shovel is a per-action choice ONLY in stochastic mode (the flat
        # shovel is the only blade the deterministic push model supports). When on,
        # each (delta_s, theta) push is expanded into one action per shovel type,
        # with the shovel as the FASTEST-varying (innermost) index so the base
        # (delta_s, theta) layout -- and the prune cache built on it -- is preserved:
        #     action_idx = (ds_idx * n_theta + theta_idx) * n_shovel + shovel_idx
        # shovel_idx 0 == 'flat', so the first variant reproduces the flat action.
        self.enable_angled_shovel = bool(enable_angled_shovel and self.stochastic_push)
        if enable_angled_shovel and not self.stochastic_push:
            print("enable_angled_shovel ignored: angled shovel is stochastic-mode only.")
        self.shovel_options = list(SHOVEL_ACTION_TYPES) if self.enable_angled_shovel else ['flat']
        self.n_shovel = len(self.shovel_options)

        if self.enable_angled_shovel:
            self.action_space = [
                (delta_s, theta, shovel)
                for delta_s in delta_s_options
                for theta in theta_options
                for shovel in self.shovel_options
            ]
        else:
            self.action_space = [(delta_s, theta) for delta_s in delta_s_options for theta in theta_options]

        # Cache the grid-independent push geometry (ray lengths + bounding boxes)
        # so legal_actions_prune() doesn't redo ~720 ray casts per call inside MCTS.
        self._precompute_prune_geometry()

    def reset(self):
        self.current_state = copy.deepcopy(self.initial_state)
        return self.current_state

    # MCTS Compatibility Methods
    def get_copy(self):
        """Create independent copy for MCTS simulation.
        Only copies mutable state; shares immutable data for speed.
        """
        new_env = object.__new__(type(self))
        
        # Share immutable/read-only data (no deepcopy needed)
        new_env.boundary_points = self.boundary_points
        new_env.delta_s_options = self.delta_s_options
        new_env.theta_options = self.theta_options
        new_env.push_width = self.push_width
        new_env.boundary_len = self.boundary_len
        new_env.max_pushes = self.max_pushes
        new_env.coverage_thresh = self.coverage_thresh
        new_env.BB_SIZE = self.BB_SIZE
        new_env.grid_size = self.grid_size
        new_env.grid_res = self.grid_res
        new_env.grid_real_res = self.grid_real_res
        new_env.grid_offset = self.grid_offset
        new_env.stochastic_push = self.stochastic_push
        new_env.total_pixels_in_cell = self.total_pixels_in_cell
        new_env.total_occupied = self.total_occupied
        new_env.initial_state = self.initial_state
        new_env.shovel_type = self.shovel_type
        new_env.enable_angled_shovel = self.enable_angled_shovel
        new_env.shovel_options = self.shovel_options
        new_env.n_shovel = self.n_shovel
        new_env.action_space = self.action_space
        new_env.action_prune = self.action_prune
        new_env.gamma = self.gamma
        new_env.k = self.k
        new_env.max_length = self.max_length
        # Precomputed prune geometry is grid-independent -> safe to share
        new_env._prune_valid = self._prune_valid
        new_env._prune_hit_mask = self._prune_hit_mask

        # Copy mutable state (only grid_mask array needs deep copy)
        new_env.current_state = {
            's_idx': self.current_state['s_idx'],
            'grid_mask': self.current_state['grid_mask'].copy(),
            'num_pushes': self.current_state['num_pushes'],
            'length': self.current_state['length'],
            'len_pushes': self.current_state['len_pushes'],
            'len_path': self.current_state['len_path']
        }
        
        return new_env

    def legal_actions(self):
        """Get list of legal action indices for MCTS."""
        if self.action_prune:
            return self.legal_actions_prune()
        return list(range(len(self.action_space)))
    
    def get_available_actions(self):
        return self.legal_actions()

    def _resolve_push_start_idx(self, s_idx, delta_s):
        """Boundary index the push starts from. Base: delta_s is RELATIVE to s_idx."""
        return (s_idx + delta_s) % self.boundary_len

    def _boundary_walk_length(self, s_idx, delta_s):
        """Path length of walking along the boundary to the push start point."""
        return abs(delta_s)

    def _precompute_prune_geometry(self):
        """
        Cache the grid-INDEPENDENT geometry used by legal_actions_prune().

        For every (boundary_idx, theta) pair the push start point, direction and
        ray-box intersection depend only on the fixed boundary geometry -- not
        on the grid mask. For each pair we precompute the exact set of grid
        cells whose CENTERS lie inside the push rectangle, using the SAME
        proj/perp test as apply_rect_push. So an action is legal iff the push
        would actually move at least one particle (strict pruning -- more
        accurate than the old bounding-box overlap in _push_hits_particles).

        The grid-DEPENDENT occupancy lookup stays in legal_actions_prune().

        NOTE: the cell test mirrors the deterministic apply_rect_push; with
        stochasticity=True it is the same nominal shovel sweep before noise.
        """
        n = self.boundary_len
        n_theta = len(self.theta_options)
        gs = self.grid_size

        # Cell-center world coordinates, ordered to match grid_mask.ravel()
        # (cell (i, j) -> flat index i * gs + j), same mapping as _grid_to_world.
        ii, jj = np.meshgrid(np.arange(gs), np.arange(gs), indexing='ij')
        centers = np.column_stack([
            (ii.ravel() + 0.5) * self.grid_res,
            (jj.ravel() + 0.5) * self.grid_res,
        ])

        # valid[b, t]    = ray from boundary point b at theta t enters the domain
        # hit_mask[b, t] = flat cell indices whose centers fall inside that push
        #                  rectangle (all False when the ray misses the domain)
        self._prune_valid = np.zeros((n, n_theta), dtype=bool)
        self._prune_hit_mask = np.zeros((n, n_theta, gs * gs), dtype=bool)

        push_width_half_sq = (self.push_width * 0.5) ** 2

        for b_idx in range(n):
            start_point = np.array(self.boundary_points[b_idx])
            for t_idx, theta in enumerate(self.theta_options):
                alpha = self.transform_theta_to_absolute(theta, start_point)
                direction = np.array([np.cos(alpha), np.sin(alpha)])
                t_max = self._compute_ray_box_intersection(start_point, direction)

                if t_max <= 0:
                    continue  # ray doesn't enter the domain -> no cell reachable

                # Same in-rectangle test as apply_rect_push (on cell centers).
                rel_pos = centers - start_point
                proj = np.dot(rel_pos, direction)
                perp_vectors = rel_pos - proj[:, np.newaxis] * direction
                perp_len_sq = np.sum(perp_vectors * perp_vectors, axis=1)

                self._prune_valid[b_idx, t_idx] = True
                self._prune_hit_mask[b_idx, t_idx] = (
                    (proj >= 0) & (proj <= t_max) & (perp_len_sq <= push_width_half_sq)
                )

    def legal_actions_prune(self):
        """Get list of legal action indices for MCTS with dynamic pruning.

        STRICT pruning: an action is legal iff its push rectangle contains the
        CENTER of at least one currently occupied cell -- i.e. the push would
        actually move material. Uses exactly the same in-rectangle test as
        apply_rect_push, precomputed per (boundary_idx, theta) in
        _precompute_prune_geometry(); only the occupancy lookup below touches
        the current grid mask. (Stricter than the old bounding-box check,
        which is kept in _legal_actions_prune_bbox_reference().)
        """
        if self.current_state['num_pushes'] >= self.max_pushes:
            return []

        s_idx = self.current_state["s_idx"]
        grid_mask = self.current_state["grid_mask"]

        # Which (boundary_idx, theta) push rectangles currently contain material.
        occ_flat = (grid_mask != 0).ravel()
        hits_bt = (self._prune_hit_mask & occ_flat).any(axis=2)

        # Resolve the push start index once per delta_s (action_space is
        # delta_s-major) through _resolve_push_start_idx, so subclasses that
        # override the resolution rule stay correct.
        n_theta = len(self.theta_options)
        start_idxs = np.repeat(
            [self._resolve_push_start_idx(s_idx, delta_s) for delta_s in self.delta_s_options],
            n_theta,
        )
        theta_idxs = np.tile(np.arange(n_theta), len(self.delta_s_options))

        base = np.where(hits_bt[start_idxs, theta_idxs])[0]  # legal (delta_s, theta) indices
        if self.n_shovel == 1:
            return base.tolist()
        # Shovel is the innermost action index. Push geometry -- and therefore
        # legality (whether the swath contains material) -- is identical across
        # shovel types, so every legal base push expands to all n_shovel variants.
        return (base[:, None] * self.n_shovel + np.arange(self.n_shovel)).ravel().tolist()

    def _legal_actions_prune_bbox_reference(self):
        """Original per-action loop with the LOOSER bounding-box overlap check.
        Kept for verification (see verify_prune_cache.py): the strict legal set
        from legal_actions_prune() must always be a SUBSET of this one."""
        # print("Legal actions called")
        if self.current_state['num_pushes'] >= self.max_pushes:
            return []

        legal = []
        s_idx = self.current_state["s_idx"]
        grid_mask = self.current_state["grid_mask"]

        for idx, entry in enumerate(self.action_space):
            delta_s, theta = entry[0], entry[1]  # shovel (entry[2], if any) doesn't affect geometry
            new_s_idx = self._resolve_push_start_idx(s_idx, delta_s)
            start_point = np.array(self.boundary_points[new_s_idx])
            alpha = self.transform_theta_to_absolute(theta, start_point)
            direction = np.array([np.cos(alpha), np.sin(alpha)])
            t_max = self._compute_ray_box_intersection(start_point, direction)

            if t_max <= 0:
                continue  # ray doesn't enter the domain

            # --- check quickly if this push rectangle overlaps particles ---
            if self._push_hits_particles(grid_mask, start_point, direction, t_max):
                legal.append(idx)

        return legal
    
    def get_refined_actions(self, coarse_action):
        """Get refined actions from a coarse action."""
        print("Get refined actions called")
        if isinstance(coarse_action, (int, np.integer)):
            delta_s_coarse, theta_coarse = self.action_space[coarse_action][:2]
        else:
            delta_s_coarse, theta_coarse = coarse_action

        refined_actions = []

        # Define refinement parameters
        delta_s_refinements = [delta_s_coarse + ds for ds in np.linspace(-1, 1, num=3, dtype=int)]
        # delta_s_refinements = [delta_s_coarse + ds for ds in np.linspace(-2, 2, num=3, dtype=int)]
        # theta_refinements = [theta_coarse + dt for dt in np.linspace(-np.pi/16, np.pi/16, num=3)]
        theta_refinements = [theta_coarse + dt for dt in np.linspace(0, np.pi/16, num=1)]
        theta_refinements.extend(list(self.theta_options))

        for delta_s in delta_s_refinements:
            for theta in theta_refinements:
                # TODO(angled-shovel): with enable_angled_shovel=True, action_space holds
                # 3-tuples (delta_s, theta, shovel), so this 2-tuple membership test never
                # matches and the branch always appends. This legacy coarse->refine path is
                # currently UNUSED (the gym wrapper's get_refined_actions is commented out),
                # so it is intentionally left as-is. If revived under angled mode, compare
                # against the (delta_s, theta) prefix, e.g.:
                #     if (delta_s, theta) not in {e[:2] for e in self.action_space}:
                if (delta_s, theta) not in self.action_space:
                    refined_actions.append((delta_s, theta))

        return list(set(refined_actions))


    def _push_hits_particles(self, grid_mask, start_point, direction, length):
        """
        Fast check if a push hits any occupied cells.
        """
        if length <= 0:
            return False

        # Define rectangle corners
        alpha = np.arctan2(direction[1], direction[0])
        normal = np.array([-np.sin(alpha), np.cos(alpha)])
        rect_end = start_point + direction * length

        rect = np.array([
            start_point - normal * (self.push_width * 0.5),
            start_point + normal * (self.push_width * 0.5),
            rect_end + normal * (self.push_width * 0.5),
            rect_end - normal * (self.push_width * 0.5),
        ])

        # Convert rectangle to grid coords (bounding box)
        corners = [self._world_to_grid(pt) for pt in rect]
        min_i = max(0, min(c[0] for c in corners))
        max_i = min(self.grid_size - 1, max(c[0] for c in corners))
        min_j = max(0, min(c[1] for c in corners))
        max_j = min(self.grid_size - 1, max(c[1] for c in corners))

        if min_i >= self.grid_size or max_i < 0 or min_j >= self.grid_size or max_j < 0:
            return False

        # Check if there are occupied cells inside bbox
        region = grid_mask[min_i:max_i+1, min_j:max_j+1]
        return np.any(region)  # True if at least one particle inside


    def sample_action(self):
        """Sample random legal action for MCTS."""
        legal_acts = self.legal_actions()
        return np.random.choice(legal_acts) if legal_acts else 0

    def _decode_action(self, action):
        """Map an action to (delta_s, theta, shovel_type). Accepts an int/np.integer
        index into action_space, a scalar numpy array (treated as that index), or a
        raw (delta_s, theta) / (delta_s, theta, shovel) tuple. For the 2-element
        (angled-shovel-off) form the shovel falls back to self.shovel_type, so
        callers stay layout-agnostic across both action spaces."""
        if isinstance(action, np.ndarray) and action.size == 1:
            action = int(action.reshape(-1)[0])          # scalar array -> index
        entry = self.action_space[action] if isinstance(action, (int, np.integer)) else action
        if len(entry) == 3:
            return entry[0], entry[1], entry[2]
        return entry[0], entry[1], self.shovel_type

    def step(self, action_index):
        """
        MCTS-compatible step method.

        Args:
            action_index: Index into action_space

        Returns:
            (state, reward, done, info)
        """
        delta_s, theta, shovel_type = self._decode_action(action_index)
        new_state, reward, done, info = self.apply_push(self.current_state, delta_s, theta, shovel_type=shovel_type)
        self.current_state = new_state
        return new_state, reward, done, info

    def is_terminal(self):
        """Check if current state is terminal."""
        coverage = self.compute_coverage(self.current_state['grid_mask'])
        return (coverage >= self.coverage_thresh or 
                self.current_state['num_pushes'] >= self.max_pushes)


    ########################################## Transformation Functions ##########################################
    
    def grid_to_particles(self, grid_mask):
        particles = []
        for i in range(grid_mask.shape[0]):
            for j in range(grid_mask.shape[1]):
                if grid_mask[i, j]:
                    x = (i + 0.5) * self.grid_res
                    y = (j + 0.5) * self.grid_res
                    particles.append((x, y))
        return np.array(particles)

    def _world_to_grid(self, pos, grid_size=None):
        if grid_size is None:
            grid_size = self.grid_size
        x, y = pos
        i = min(max(int(x * grid_size), 0), grid_size - 1)
        j = min(max(int(y * grid_size), 0), grid_size - 1)
        return i, j
    
    def _grid_to_world(self, grid_pos):
        i, j = grid_pos
        x = (i + 0.5) * self.grid_res
        y = (j + 0.5) * self.grid_res
        return x, y
          
    def transform_theta_to_absolute(self, relative_theta, start_point):
        """
        Transform relative theta to absolute theta based on the current state.
        The absolute theta is the angle from the current boundary point to the next.
        """
        if relative_theta is None:
            return None
        # Normalize to [0, 2*pi). theta_options are in [0, pi], so the push always points inward.
        # theta=0 and theta=pi are the two opposite edge-tangent pushes and must stay distinct.
        # NOTE: regenerate swath_masks_*.npy after changing this, so the spatial action encoding
        # matches the dynamics.
        relative_theta = relative_theta % (2 * np.pi)

        # Convert relative theta to absolute theta
        if start_point[0] == 0:
            boundary_angle = 3*np.pi / 2
        elif start_point[1] == 1:
            boundary_angle = np.pi
        elif start_point[0] == 1:
            boundary_angle = np.pi / 2
        else:
            boundary_angle = 0

        absolute_theta = boundary_angle + relative_theta
        # Normalize absolute theta to be within [0, 2*pi)
        absolute_theta = absolute_theta % (2 * np.pi)
        # Ensure absolute theta is within [0, 2*pi)
        if absolute_theta < 0:
            absolute_theta += 2 * np.pi
        if absolute_theta > 2 * np.pi:
            absolute_theta -= 2 * np.pi

        return absolute_theta
    
    def _compute_ray_box_intersection(self, origin, direction):
        """
        Compute the intersection length (t) for a ray from origin in given direction
        with the axis-aligned bounding box [0,1]^2.
        """
        tmin = float('-inf')
        tmax = float('inf')

        for i in range(2):  # x and y
            if abs(direction[i]) < 1e-8:
                if origin[i] < 0 or origin[i] > 1:
                    return 0.0  # No intersection
            else:
                t1 = (0.0 - origin[i]) / direction[i]
                t2 = (1.0 - origin[i]) / direction[i]
                t_near = min(t1, t2)
                t_far = max(t1, t2)
                tmin = max(tmin, t_near)
                tmax = min(tmax, t_far)

        if tmax >= tmin and tmax > 0:
            return tmax
        else:
            return 0.0

    def transform_s_to_normed_world(self, s_idx):
        # Get the boundary point [x,y] corresponding to s_idx in normalized world coordinates [0,1]^2
        boundary_point = np.array(self.boundary_points[s_idx])
        return boundary_point
    
    def find_boundry_corners_in_ds_path(self, prev_s_idx, delta_s):
        # Given a push from prev_s_idx to new_s_idx = (prev_s_idx + delta_s) % boundary_len, find the corner points if the path crosses corners
        prev_point = self.transform_s_to_normed_world(prev_s_idx)
        prev_side = 0
        if prev_point[0] == 0:
            prev_side = 0
        elif prev_point[1] == 1:
            prev_side = 1
        elif prev_point[0] == 1:
            prev_side = 2
        else:
            prev_side = 3
        
        curr_s_idx = (prev_s_idx + delta_s) % self.boundary_len
        curr_point = self.transform_s_to_normed_world(curr_s_idx)
        curr_side = 0
        if curr_point[0] == 0:
            curr_side = 0
        elif curr_point[1] == 1:
            curr_side = 1
        elif curr_point[0] == 1:
            curr_side = 2
        else:
            curr_side = 3
        
        corner_point2 = None
        if prev_side == curr_side:
            return None, None
        else:
        # add the corner point between prev_point and curr_point to the path
            if prev_side == 0:
                if curr_side == 1:
                    corner_point = np.array([0, 1])
                elif curr_side == 3:
                    corner_point = np.array([0, 0])
                else: # curr_side == 2
                    if delta_s > 0:
                        corner_point = np.array([0, 1])
                        corner_point2 = np.array([1, 1])
                    else:
                        corner_point = np.array([0, 0])
                        corner_point2 = np.array([1, 0])
            elif prev_side == 1:
                if curr_side == 2:
                    corner_point = np.array([1, 1])
                elif curr_side == 0:
                    corner_point = np.array([0, 1])
                else: # curr_side == 3
                    if delta_s > 0:
                        corner_point = np.array([1, 1])
                        corner_point2 = np.array([1, 0])
                    else:
                        corner_point = np.array([0, 1])
                        corner_point2 = np.array([0, 0])
            elif prev_side == 2:
                if curr_side == 3:
                    corner_point = np.array([1, 0])
                elif curr_side == 1:
                    corner_point = np.array([1, 1])
                else: # curr_side == 0
                    if delta_s > 0:
                        corner_point = np.array([1, 0])
                        corner_point2 = np.array([0, 0])
                    else:
                        corner_point = np.array([1, 1])
                        corner_point2 = np.array([0, 1])
            else: # prev_side == 3
                if curr_side == 0:
                    corner_point = np.array([0, 0])
                elif curr_side == 2:
                    corner_point = np.array([1, 0])
                else: # curr_side == 1
                    if delta_s > 0:
                        corner_point = np.array([0, 0])
                        corner_point2 = np.array([0, 1])
                    else:
                        corner_point = np.array([1, 0])
                        corner_point2 = np.array([1, 1])
        return corner_point, corner_point2
    
    def transform_normed_world_to_global(self, point):
        # Convert a point from normalized world coordinates [0,1]^2 to global world coordinates using the bounding box size and offset
        global_point = point * self.BB_SIZE + self.grid_offset
        return global_point
    
    def transform_push_to_normed_world(self, s_idx, delta_s, theta):

        new_s_idx = self._resolve_push_start_idx(s_idx, delta_s)
        start_point = np.array(self.boundary_points[new_s_idx])
        alpha = self.transform_theta_to_absolute(theta, start_point)
        direction = np.array([np.cos(alpha), np.sin(alpha)])
        t_max = self._compute_ray_box_intersection(start_point, direction)
        rect_end = start_point + direction * t_max

        return start_point, rect_end, alpha
    
    def transform_push_to_global_world(self, s_idx, delta_s, theta):

        start_point, rect_end, alpha = self.transform_push_to_normed_world(s_idx, delta_s, theta)
        # Convert to global world coordinates
        start_point_global = self.transform_normed_world_to_global(start_point)
        rect_end_global = self.transform_normed_world_to_global(rect_end)
        alpha_global = alpha

        return start_point_global, rect_end_global, alpha_global
    
    ############################################################################################################

    def apply_push(self, state, delta_s, theta, print_push=0, shovel_type=None):
        done = False
        reward = 0.0
        info = {}
        if shovel_type is None:
            shovel_type = self.shovel_type

        # Check if the action is valid
        if state['num_pushes'] >= self.max_pushes:
            done = True
            coverage = self.compute_coverage(state['grid_mask'])
            info['t_max'] = 0
            info['coverage'] = coverage
            # Compute terminal reward
            reward = self.get_terminal_reward(state, state, coverage)
            if print_push:
                print("Maximum number of pushes reached.")
            return state, reward, done, info  # No change in state

        length = state['length']
        len_pushes = state['len_pushes']
        len_path = state['len_path']

        # Update length and len_path
        walk_len = self._boundary_walk_length(state['s_idx'], delta_s)
        len_path += walk_len
        length += walk_len

        # s_(i+1)' = move along the boundary to the push start point
        new_s_idx = self._resolve_push_start_idx(state['s_idx'], delta_s)

        start_point = np.array(self.boundary_points[new_s_idx])
        alpha = self.transform_theta_to_absolute(theta, start_point)
        direction = np.array([np.cos(alpha), np.sin(alpha)])
        t_max = self._compute_ray_box_intersection(start_point, direction)

        # s_(i+1) = s_(i+1)'+ direction * t_max (end of the push rectangle)
        rect_end = start_point + direction * t_max
        # Find the closest point on the boundary to the end of the push rectangle
        dists = np.linalg.norm(rect_end - self.boundary_points, axis=1)
        new_s_idx = int(np.argmin(dists))
        
        len_pushes += t_max * float(self.grid_size)  # Convert to grid units
        length += t_max * float(self.grid_size)  # Convert to grid units

        if print_push:
            print(f"Push from {start_point} to {rect_end}")
            print(f"New start idx: {new_s_idx}")

        if self.stochastic_push:
            new_mask = self.apply_stochastic_rect_push(state['grid_mask'], shovel_type, start_point, direction, t_max, plot=print_push)
        else:
            new_mask = self.apply_rect_push(state['grid_mask'], start_point, direction, t_max)

        new_state = {
            "s_idx": new_s_idx,
            "grid_mask": new_mask,
            "num_pushes": state['num_pushes'] + 1,
            "length": length,
            "len_pushes": len_pushes,
            "len_path": len_path
        }

        # Compute coverage
        new_coverage = self.compute_coverage(new_mask)
        if print_push:
            print(f"Coverage after push: {new_coverage:.3f}")
        
        # Check if the coverage is sufficient or if maximum pushes reached.
        # Uses coverage_thresh (not a hard-coded full clear) so the episode ends exactly
        # where is_terminal() says it does — otherwise search plans on a terminal the real
        # env never grants, and near-threshold clears are forced into extra pushes.
        if new_coverage >= self.coverage_thresh:
            done = True
            # Compute terminal reward
            reward = self.get_terminal_reward(new_state, state, new_coverage)
            if print_push:
                print("Coverage threshold reached!")
        elif new_state['num_pushes'] == self.max_pushes:
            done = True
            # Compute terminal reward
            reward = self.get_terminal_reward(new_state, state, new_coverage)
            if print_push:
                print("Maximum number of pushes reached.")
        else:
            # Not done yet, compute intermediate reward
            reward = self.get_reward(new_state, state, new_coverage)

        info['t_max'] = t_max
        info['coverage'] = new_coverage

        return new_state, reward, done, info
    
    def compute_coverage(self, grid_mask):
        if self.stochastic_push:
            uncovered = np.sum(grid_mask)
        else:
            uncovered = np.count_nonzero(grid_mask)
        return 1.0 - uncovered / self.total_occupied
    
    def potential_function(self, state, coverage, lambd=0.8):
        """
        Compute the potential function based on the current state.
        """
        phi = (lambd * coverage * self.total_occupied - (1-lambd) * (state["length"] * self.push_width * self.grid_size)) * (self.grid_res)

        return phi
    
    def get_reward(self, new_state, state, new_coverage):
        """
        Intermediate (non-terminal) reward. AlphaZero / vanilla MCTS use a
        terminal-only reward, so this returns 0.0.
        """
        return 0.0
    
    def get_terminal_reward(self, new_state, state, new_coverage):
        """
        Terminal-only reward: coverage/efficiency ratio with bonus for exceeding threshold.
        reward = (coverage + w3 * excess) / (1 + k * length_normed)
        """
        w3 = 2.0
        if new_state['num_pushes'] == 0:
            return 0.0
        # Constant denominator: normalizing by num_pushes made the reward push-count-INVARIANT
        # (3 pushes totaling 45 paid the same as 1 push of 15 — average per-push length, so no
        # incentive to clear early; every learned agent settled at ~2.5-3 pushes). max_pushes is
        # a constant, so total length is what's penalized: 1-push clears now pay ~45% more than
        # 3-push clears of the same per-push length.
        max_length_tot = self.max_length * self.max_pushes
        length_normed = np.clip(new_state['length'] / max_length_tot, 0.0, 1.0)
        excess = np.clip(
            (new_coverage - self.coverage_thresh) / (1.0 - self.coverage_thresh),
            0.0, 1.0
        )
        
        reward = (new_coverage + w3 * excess) / (1.0 + self.k * length_normed)
        return reward
    

    def apply_rect_push(self, grid_mask, start_point, direction, length):
        """
        Apply a rectangular push on the grid mask starting from start_point in the given direction and length.
        The rectangle is defined by the push width and length.
        """
        # Early exit for zero-length pushes
        if length <= 0:
            return grid_mask.copy()
            
        # Copy current grid mask
        new_mask = grid_mask.copy()

        # Extract occupied cells
        occupied_indices = np.where(new_mask)
        
        if len(occupied_indices[0]) > 0:
            # Convert to absolute grid coordinates
            i_coords = occupied_indices[0]
            j_coords = occupied_indices[1]
            
            # Convert to world coordinates
            x_coords, y_coords = self._grid_to_world((i_coords, j_coords))
            
            # Check which particles are inside the push rectangle
            rel_pos = np.column_stack([x_coords, y_coords]) - start_point
            proj = np.dot(rel_pos, direction)
            
            perp_vectors = rel_pos - proj[:, np.newaxis] * direction
            perp_len_sq = np.sum(perp_vectors * perp_vectors, axis=1)
            push_width_half_sq = (self.push_width * 0.5) ** 2
            
            # Find cells within the push rectangle (use squared distances)
            valid_mask = (proj >= 0) & (proj <= length) & (perp_len_sq <= push_width_half_sq)
            
            # Update the grid mask for valid cells
            if np.any(valid_mask):
                valid_i = i_coords[valid_mask]
                valid_j = j_coords[valid_mask]
                new_mask[valid_i, valid_j] = False

        return new_mask


    def apply_stochastic_rect_push(self, grid_mask, shovel_type, start_point, direction, length, plot=False):
        if length <= 0:
            return grid_mask.copy()

        new_mask = grid_mask.copy()
        
        # --- 1. Pre-calculations (Vectorized) ---
        alpha = np.arctan2(direction[1], direction[0])
        normal = np.array([-np.sin(alpha), np.cos(alpha)])
        push_half_width = self.push_width * 0.5
        
        # Push direction components (grid units)
        # fwd_prob / remaining_split_right come from the cos/sin projection model
        # (see shovel_push_probs at module top): 'flat' -> (0.75, 0.5); angled types
        # send less forward (FWD_FLAT·cosθ) and bias the sideways squirt toward the
        # blade's open side (½(1+s·sinθ)).
        # Precomputed once at import (SHOVEL_PUSH_PROBS) — constant per blade, no per-push recompute.
        fwd_prob, remaining_split_right = SHOVEL_PUSH_PROBS[shovel_type]

        di_f = int(round(direction[0]))
        dj_f = int(round(direction[1]))
        di_r = int(round(direction[0] + normal[0]))
        dj_r = int(round(direction[1] + normal[1]))
        di_l = int(round(direction[0] - normal[0]))
        dj_l = int(round(direction[1] - normal[1]))

        # Define Bounding Box (to avoid scanning whole grid)
        rect_end = start_point + direction * length
        pts = np.array([
            start_point - normal * push_half_width,
            start_point + normal * push_half_width,
            rect_end + normal * push_half_width,
            rect_end - normal * push_half_width
        ])
        
        min_i = max(0, int((np.min(pts[:,0]) / self.grid_res) - 1))
        max_i = min(self.grid_size, int((np.max(pts[:,0]) / self.grid_res) + 2))
        min_j = max(0, int((np.min(pts[:,1]) / self.grid_res) - 1))
        max_j = min(self.grid_size, int((np.max(pts[:,1]) / self.grid_res) + 2))
        
        # Create Meshgrid for the Push Area
        i_range = np.arange(min_i, max_i)
        j_range = np.arange(min_j, max_j)
        I_local, J_local = np.meshgrid(i_range, j_range, indexing='ij')
        
        # Convert to World Coords
        X_world = (I_local + 0.5) * self.grid_res
        Y_world = (J_local + 0.5) * self.grid_res
        
        # Calculate Projections for sorting
        RX = X_world - start_point[0]
        RY = Y_world - start_point[1]
        proj_para = RX * direction[0] + RY * direction[1]
        proj_perp = RX * normal[0] + RY * normal[1]

        # Create sub-grid view for density checks
        sub_grid = new_mask[min_i:max_i, min_j:max_j]
        
        # Identify ALL cells that will be part of the push (in the rectangle)
        # We do this once to get the geometry
        valid_geometry_mask = (proj_para >= 0) & (proj_para <= length) & \
                            (np.abs(proj_perp) <= push_half_width)

        # intersect geometry mask with actual dirt presence
        dirt_in_path_mask = valid_geometry_mask & (sub_grid > 0)

        if not np.any(dirt_in_path_mask):
            return new_mask  # Shovel moves through empty space, nothing happens

        # Find the minimum projection distance of any dirt particle
        min_dirt_dist = np.min(proj_para[dirt_in_path_mask])

        # # Calculate the starting slice index
        # # We floor the distance to ensure we include the slice containing the first particle
        # start_k = int(np.floor(min_dirt_dist / self.grid_res))
        # start_k = max(0, start_k) # Safety check

        # --- 2. SLICED EXECUTION (The Wave Effect) ---
        slice_step = self.grid_res
        current_front = np.floor(min_dirt_dist / slice_step) * slice_step
        idx = 0
        
        while current_front < length:
            if plot:
                # start_point = start_point + direction * self.grid_res
                # print("START POINT", start_point)
                start_point1 = current_front
                # print("START POINT", start_point1)
                start_point1 = start_point + current_front * direction
                # print("START POINT", start_point1)
                push = (start_point1, direction, shovel_type)
                self.draw_grid_environment(new_mask, current_push=push)

            idx += 1
            current_front += slice_step
            # Define the distance range for this slice (Row k)
            # dist_min = k * self.grid_res - (self.grid_res * 0.1) # buffer
            # dist_max = (k + 1) * self.grid_res + (self.grid_res * 0.1)
            
            # # Identify cells in this specific slice
            # # Note: We check new_mask > 0 dynamically because previous iterations might have filled these cells!
            # slice_mask = valid_geometry_mask & \
            #             (proj_para >= dist_min) & \
            #             (proj_para < dist_max)
            
            # Extract current state of these cells
            # We act on the sub-grid for speed
            active_slice_mask = valid_geometry_mask & (proj_para <= current_front)
            # active_slice_mask = valid_geometry_mask & (proj_para < current_front)
            # active_slice_mask = slice_mask & (sub_grid > 0)
            
            if not np.any(active_slice_mask):
                continue

            # --- A. Apply Vectorized Push to this Slice ---
            
            # Get Global Indices
            src_i = I_local[active_slice_mask]
            src_j = J_local[active_slice_mask]
            densities = sub_grid[active_slice_mask]
            
            # Clear source
            new_mask[src_i, src_j] = 0.0
            
            # Calculate Moves (Stochastic)
            n_pixels = np.round(densities * self.total_pixels_in_cell).astype(int)
            # Vectorized binomial draws - need to iterate since binomial doesn't accept array of probabilities
            p_fwd = np.clip(fwd_prob + 0.05 - 0.1 * densities, 0.0, 1.0)
            n_fwd = np.array([np.random.binomial(n, p) for n, p in zip(n_pixels, p_fwd)])
            # n_exc_fwd = np.random.binomial(n_excess, fwd_prob)
            remaining = n_pixels - n_fwd
            n_right = np.random.binomial(remaining, remaining_split_right)
            n_left = remaining - n_right
            
            d_fwd = n_fwd / self.total_pixels_in_cell
            d_right = n_right / self.total_pixels_in_cell
            d_left = n_left / self.total_pixels_in_cell
            
            # Helper to add mass
            def add_safe(idx_i, idx_j, d_vals):
                valid = (idx_i >= 0) & (idx_i < self.grid_size) & \
                        (idx_j >= 0) & (idx_j < self.grid_size) & \
                        (d_vals > 0.009)
                if np.any(valid):
                    np.add.at(new_mask, (idx_i[valid], idx_j[valid]), d_vals[valid])

            # Execute moves for this row
            add_safe(src_i + di_f, src_j + dj_f, d_fwd)
            add_safe(src_i + di_r, src_j + dj_r, d_right)
            add_safe(src_i + di_l, src_j + dj_l, d_left)
            
            # --- B. Immediate Spillover (Stabilize *before* next row) ---
            # We run a short spill loop here so the pile is ready for the next slice to pick up.
            # This mimics your inner loop logic.
            
            for _ in range(10): # Small number of iters per slice is usually enough
                saturation = 1.0
                excess_mask = new_mask > saturation
                if not np.any(excess_mask):
                    break
                    
                excess = new_mask[excess_mask] - saturation
                new_mask[excess_mask] = saturation
                
                ovf_i, ovf_j = np.where(excess_mask)
                
                # Distribute excess Forward (Simulating avalanche)
                n_excess = np.round(excess * self.total_pixels_in_cell).astype(int)
                n_exc_fwd = np.random.binomial(n_excess, fwd_prob)
                exc_remaining = n_excess - n_exc_fwd
                n_exc_right = np.random.binomial(exc_remaining, remaining_split_right)
                n_exc_left = exc_remaining - n_exc_right

                exc_fwd = n_exc_fwd / self.total_pixels_in_cell
                exc_right = n_exc_right / self.total_pixels_in_cell
                exc_left = n_exc_left / self.total_pixels_in_cell
                add_safe(ovf_i + di_f, ovf_j + dj_f, exc_fwd)
                add_safe(ovf_i + di_r, ovf_j + dj_r, exc_right)
                add_safe(ovf_i + di_l, ovf_j + dj_l, exc_left)
            
        return new_mask
    
############################################### visualization functions ################################################

    def render_frame_to_array(self, grid_mask, current_push=None, pushes=[], title='', coverage=None):
        """
        Render grid state to a uint8 RGB numpy array (H×W×3) without touching
        any display server.  Uses FigureCanvasAgg directly — safe for headless
        and remote machines.

        Args:
            grid_mask:     2-D occupancy array (grid_size × grid_size)
            current_push:  (start_point, direction[, shovel_type]) tuple — drawn in orange
            pushes:        list of (start_point, direction[, shovel_type]) tuples for past pushes
            title:         string title
            coverage:      float in [0,1]; appended to title if provided
            (the optional 3rd element tilts the drawn blade; omit it for a flat shovel)
        Returns:
            np.ndarray of shape (H, W, 3), dtype uint8
        """
        from matplotlib.figure import Figure
        from matplotlib.backends.backend_agg import FigureCanvasAgg

        fig = Figure(figsize=(5, 5), dpi=100)
        canvas = FigureCanvasAgg(fig)
        ax = fig.add_subplot(111)

        ax.set_xlim(-0.05, 1.05)
        ax.set_ylim(-0.05, 1.05)
        ax.set_aspect('equal')

        ax.imshow(
            grid_mask.T, origin='lower', cmap='Greys', vmin=0, vmax=1,
            extent=[0, 1, 0, 1], alpha=0.85,
        )

        for k in range(self.grid_size + 1):
            v = k * self.grid_res
            ax.axvline(x=v, color='lightgray', linewidth=0.4, alpha=0.6)
            ax.axhline(y=v, color='lightgray', linewidth=0.4, alpha=0.6)

        bx, by = zip(*self.boundary_points)
        ax.plot(list(bx) + [bx[0]], list(by) + [by[0]], 'k-', linewidth=1)

        for push in pushes:
            sp, d = push[0], push[1]
            sv = push[2] if len(push) > 2 else None
            self._draw_push_on_ax(ax, sp, d, color='deepskyblue', alpha=0.25, shovel_type=sv)

        if current_push is not None:
            sp, d = current_push[0], current_push[1]
            sv = current_push[2] if len(current_push) > 2 else None
            self._draw_push_on_ax(ax, sp, d, color='orange', alpha=0.45, shovel_type=sv)

        title_str = title
        if coverage is not None:
            title_str += f'  (cov={coverage:.1%})'
        ax.set_title(title_str, fontsize=9)
        ax.axis('off')
        fig.tight_layout(pad=0.3)

        canvas.draw()
        w, h = canvas.get_width_height()
        buf = np.frombuffer(canvas.buffer_rgba(), dtype=np.uint8).reshape(h, w, 4)
        return buf[:, :, :3].copy()

    def _draw_push_on_ax(self, ax, start_point, direction, color='cyan', alpha=0.3, shovel_type=None):
        """Draw a push rectangle + shovel edge onto a matplotlib Axes (no plt calls).
        shovel_type (default self.shovel_type) tilts ONLY the blade edge by the blade
        angle toward its deflection side, via the shared SHOVEL_GEOM table; the swath
        rectangle (the push footprint) is shovel-independent and stays square."""
        if shovel_type is None:
            shovel_type = self.shovel_type
        theta = np.arctan2(direction[1], direction[0])
        normal = np.array([-np.sin(theta), np.cos(theta)])
        t_max = self._compute_ray_box_intersection(start_point, direction)
        rect_end = start_point + direction * t_max

        rect = np.array([
            start_point + normal * (self.push_width / 2),
            rect_end    + normal * (self.push_width / 2),
            rect_end    - normal * (self.push_width / 2),
            start_point - normal * (self.push_width / 2),
            start_point + normal * (self.push_width / 2),
        ])
        ax.plot(rect[:, 0], rect[:, 1], color=color, linewidth=1.5)
        ax.fill(rect[:, 0], rect[:, 1], color=color, alpha=alpha)

        # Shovel edge: tilt the blade by its angle toward the deflection side
        # (s=+1 right / -1 left); flat / unknown -> (0, 0) = untilted blade.
        theta_deg, s = SHOVEL_GEOM.get(shovel_type, (0.0, 0))
        angle_offset = s * np.radians(theta_deg)
        if angle_offset == 0.0:
            blade_normal = normal
        else:
            rot = np.array([[np.cos(angle_offset), -np.sin(angle_offset)],
                            [np.sin(angle_offset),  np.cos(angle_offset)]])
            push_dir = rot @ direction
            blade_normal = np.array([-push_dir[1], push_dir[0]])
        shovel = np.array([
            start_point + blade_normal * (self.push_width / 2),
            start_point - blade_normal * (self.push_width / 2),
        ])
        ax.plot(shovel[:, 0], shovel[:, 1], color='saddlebrown', linewidth=3)
        ax.scatter(*start_point, color='red', s=20, zorder=5)

    def draw_environment(self, perticles, pushes=[], current_push=None):
        plt.figure(figsize=(8,8))
        plt.xlim(0.0, 1.0)
        plt.ylim(0.0, 1.0)

        # Draw boundary
        boundary_x, boundary_y = zip(*self.boundary_points)
        plt.plot(boundary_x + (boundary_x[0],), boundary_y + (boundary_y[0],), 'k-')

        if len(perticles) > 0:
            plt.scatter(perticles[:,0], perticles[:,1], s=10)

        # Draw all pushes
        for push in pushes:
            # start_point, direction = push
            start_point, end_point, theta = push
            # theta = np.arctan2(direction[1], direction[0])
            # normal = np.array([-np.sin(theta), np.cos(theta)])
            rect_start = np.array(start_point)
            # t_max = self._compute_ray_box_intersection(start_point, direction)
            # rect_end = rect_start + direction * t_max
            rect_end = np.array(end_point)
            rect = np.array([rect_start,
                             rect_start + np.array([-np.sin(theta), np.cos(theta)]) * self.push_width/2,
                             rect_end + np.array([-np.sin(theta), np.cos(theta)]) * self.push_width/2,
                             rect_end + np.array([np.sin(theta), -np.cos(theta)]) * self.push_width/2,
                             rect_start + np.array([np.sin(theta), -np.cos(theta)]) * self.push_width/2])
            plt.plot(rect[:,0], rect[:,1], 'b-')
            plt.fill(rect[:,0], rect[:,1], 'cyan', alpha=0.2)

        # Draw current push in different color
        if current_push is not None:
            # start_point, direction = current_push
            start_point, end_point, theta = push
            # theta = np.arctan2(direction[1], direction[0])
            # normal = np.array([-np.sin(theta), np.cos(theta)])
            rect_start = np.array(start_point)
            # t_max = self._compute_ray_box_intersection(start_point, direction)
            # rect_end = rect_start + direction * t_max
            rect_end = np.array(end_point)
            rect = np.array([rect_start,
                             rect_start + np.array([-np.sin(theta), np.cos(theta)]) * self.push_width/2,
                             rect_end + np.array([-np.sin(theta), np.cos(theta)]) * self.push_width/2,
                             rect_end + np.array([np.sin(theta), -np.cos(theta)]) * self.push_width/2,
                             rect_start + np.array([np.sin(theta), -np.cos(theta)]) * self.push_width/2])
            plt.plot(rect[:,0], rect[:,1], 'r-')
            plt.fill(rect[:,0], rect[:,1], 'orange', alpha=0.4)

        plt.title("Aggregates Environment")
        plt.xlabel("X")
        plt.ylabel("Y")
        # plt.grid(True)
        plt.show()

    def draw_real_environment(self, perticles, pushes=[], current_push=None, save_path=None):
        plt.figure(figsize=(8,8))
        plt.xlim(0.0, self.BB_SIZE)
        plt.ylim(0.0, self.BB_SIZE)
        real_particles = perticles * self.BB_SIZE
        real_push_width = self.push_width * self.BB_SIZE

        # Draw boundary
        boundary_x, boundary_y = zip(*self.boundary_points)
        plt.plot(boundary_x + (boundary_x[0],), boundary_y + (boundary_y[0],), 'k-')

        if len(perticles) > 0:
            plt.scatter(real_particles[:,0], real_particles[:,1], s=10)

        # Draw all pushes
        for push in pushes:
            # start_point, direction = push
            start_point, end_point, theta = push
            # theta = np.arctan2(direction[1], direction[0])
            # normal = np.array([-np.sin(theta), np.cos(theta)])
            rect_start = np.array(start_point)
            # t_max = self._compute_ray_box_intersection(start_point, direction)
            # rect_end = rect_start + direction * t_max
            rect_end = np.array(end_point)
            rect = np.array([rect_start,
                             rect_start + np.array([-np.sin(theta), np.cos(theta)]) * real_push_width/2,
                             rect_end + np.array([-np.sin(theta), np.cos(theta)]) * real_push_width/2,
                             rect_end + np.array([np.sin(theta), -np.cos(theta)]) * real_push_width/2,
                             rect_start + np.array([np.sin(theta), -np.cos(theta)]) * real_push_width/2])
            plt.plot(rect[:,0], rect[:,1], 'b-')
            plt.fill(rect[:,0], rect[:,1], 'cyan', alpha=0.2)

        # Draw current push in different color
        if current_push is not None:
            # start_point, direction = current_push
            start_point, end_point, theta = push
            # theta = np.arctan2(direction[1], direction[0])
            # normal = np.array([-np.sin(theta), np.cos(theta)])
            rect_start = np.array(start_point)
            # t_max = self._compute_ray_box_intersection(start_point, direction)
            # rect_end = rect_start + direction * t_max
            rect_end = np.array(end_point)
            rect = np.array([rect_start,
                             rect_start + np.array([-np.sin(theta), np.cos(theta)]) * real_push_width/2,
                             rect_end + np.array([-np.sin(theta), np.cos(theta)]) * real_push_width/2,
                             rect_end + np.array([np.sin(theta), -np.cos(theta)]) * real_push_width/2,
                             rect_start + np.array([np.sin(theta), -np.cos(theta)]) * real_push_width/2])
            plt.plot(rect[:,0], rect[:,1], 'r-')
            plt.fill(rect[:,0], rect[:,1], 'orange', alpha=0.4)

        plt.title("Aggregates Environment")
        plt.xlabel("X")
        plt.ylabel("Y")
        # plt.grid(True)
        if save_path is not None:
            plt.savefig(save_path, dpi=300, bbox_inches='tight')
            plt.close()
        else:
            plt.show()

    def animate_grid_push(self, action):

        s_idx = self.current_state['s_idx']

        delta_s, theta, shovel_type = self._decode_action(action)
        new_state, _, _, _ = self.apply_push(self.current_state, delta_s, theta, print_push=True, shovel_type=shovel_type)

        grid_mask = new_state['grid_mask']

        plt.figure(figsize=(8, 8))
        plt.xlim(-0.05, 1.05)
        plt.ylim(-0.05, 1.05)

        # Draw grid as image
        plt.imshow(grid_mask.T, origin='lower', cmap='Greys',vmin=0, vmax=1, extent=[0, 1, 0, 1], alpha=0.7)

        for i in range(self.grid_size):    # Loop over plot rows (y-axis)
            for j in range(self.grid_size):  # Loop over plot columns (x-axis)

                # Get the value. Because you plotted grid_mask.T,
                # plot cell (row i, col j) corresponds to grid_mask[j, i]
                value = grid_mask[j, i]

                if value > 0.0:
                    # Calculate the center coordinate of the cell
                    x_center = (j + 0.5) * self.grid_res
                    y_center = (i + 0.5) * self.grid_res
                    
                    # Format the text (e.g., to 2 decimal places)
                    text_label = f"{value:.2f}"
                    
                    text_color = "black"

                    plt.text(x_center, y_center, text_label, 
                            ha="center", va="center", color=text_color, fontsize=6)

        # Draw boundary
        bx, by = zip(*self.boundary_points)
        plt.plot(bx + (bx[0],), by + (by[0],), 'k-')

        plt.title("Occupancy Grid")
        plt.grid(True)
        # Add grid lines at cell boundaries
        for i in range(self.grid_size + 1):
            x = i * self.grid_res
            plt.axvline(x=x, color='lightgray', linewidth=0.5, alpha=0.7)
            plt.axhline(y=x, color='lightgray', linewidth=0.5, alpha=0.7)
        plt.show()

    def animate_transition_push(self, action):

        s_idx = self.current_state['s_idx']

        delta_s, theta, shovel_type = self._decode_action(action)
        new_state, _, _, _ = self.apply_push(self.current_state, delta_s, theta, print_push=2, shovel_type=shovel_type)

        grid_mask = new_state['grid_mask']

        plt.figure(figsize=(8, 8))
        plt.xlim(-0.05, 1.05)
        plt.ylim(-0.05, 1.05)

        # Draw grid as image
        plt.imshow(grid_mask.T, origin='lower', cmap='Greys',vmin=0, vmax=1, extent=[0, 1, 0, 1], alpha=0.7)

        for i in range(self.grid_size):    # Loop over plot rows (y-axis)
            for j in range(self.grid_size):  # Loop over plot columns (x-axis)

                # Get the value. Because you plotted grid_mask.T,
                # plot cell (row i, col j) corresponds to grid_mask[j, i]
                value = grid_mask[j, i]

                if value > 0.0:
                    # Calculate the center coordinate of the cell
                    x_center = (j + 0.5) * self.grid_res
                    y_center = (i + 0.5) * self.grid_res
                    
                    # Format the text (e.g., to 2 decimal places)
                    text_label = f"{value:.2f}"
                    
                    text_color = "black"

                    plt.text(x_center, y_center, text_label, 
                            ha="center", va="center", color=text_color, fontsize=6)

        # Draw boundary
        bx, by = zip(*self.boundary_points)
        plt.plot(bx + (bx[0],), by + (by[0],), 'k-')

        plt.title("Occupancy Grid")
        plt.grid(True)
        # Add grid lines at cell boundaries
        for i in range(self.grid_size + 1):
            x = i * self.grid_res
            plt.axvline(x=x, color='lightgray', linewidth=0.5, alpha=0.7)
            plt.axhline(y=x, color='lightgray', linewidth=0.5, alpha=0.7)
        plt.show()

        return new_state

    def draw_grid_environment(self, grid_mask, pushes=[], current_push=None, save_path=None,
                              annotate_order=False, travel_path=None):
        """Draw the occupancy grid with the push rectangles.

        pushes / current_push entries may be (start_point, direction) or
        (start_point, direction, shovel_type); the optional 3rd element tilts the
        drawn blade (angled-shovel actions). Omit it for a flat shovel.

        Optional (opt-in, default-off so existing callers are unchanged):
          annotate_order : color each push in ``pushes`` by its order and stamp its
                           1-based index at the start point, so which push is first /
                           second / … is unambiguous.
          travel_path    : an iterable of normed [0,1] (x, y) waypoints (home -> push1
                           start -> push1 end -> push2 start -> …). Drawn as a dashed
                           polyline with per-segment direction arrows and a START marker,
                           so the physical shovel trajectory is legible on the grid.
        """
        plt.figure(figsize=(8, 8))
        plt.xlim(-0.05, 1.05)
        plt.ylim(-0.05, 1.05)

        # Draw grid as image
        plt.imshow(grid_mask.T, origin='lower', cmap='Greys',vmin=0, vmax=1, extent=[0, 1, 0, 1], alpha=0.7)

        for i in range(self.grid_size):    # Loop over plot rows (y-axis)
            for j in range(self.grid_size):  # Loop over plot columns (x-axis)

                # Get the value. Because you plotted grid_mask.T,
                # plot cell (row i, col j) corresponds to grid_mask[j, i]
                value = grid_mask[j, i]

                # if value > 0.0:
                if value:
                    # Calculate the center coordinate of the cell
                    x_center = (j + 0.5) * self.grid_res
                    y_center = (i + 0.5) * self.grid_res
                    
                    # Format the text (e.g., to 2 decimal places)
                    text_label = f"{value:.2f}"
                    
                    text_color = "black"

                    plt.text(x_center, y_center, text_label, 
                            ha="center", va="center", color=text_color, fontsize=6)

        # Draw boundary
        bx, by = zip(*self.boundary_points)
        plt.plot(bx + (bx[0],), by + (by[0],), 'k-')

        # Draw previous pushes. With annotate_order, color each push by its order and
        # stamp its 1-based index at the start so the sequence reads unambiguously;
        # otherwise keep the original single-color behaviour.
        _order_colors = ['red', 'green', 'blue', 'orange', 'purple', 'magenta', 'gold', 'teal']
        for i, push in enumerate(pushes):
            start_point, direction = push[0], push[1]
            sv = push[2] if len(push) > 2 else None
            if annotate_order:
                col = _order_colors[i % len(_order_colors)]
                self._draw_push(start_point, direction, color=col, alpha=0.25, shovel_type=sv)
                sp = np.asarray(start_point, dtype=float)
                plt.text(sp[0], sp[1], str(i + 1), ha='center', va='center',
                         fontsize=12, fontweight='bold', color=col, zorder=7,
                         bbox=dict(boxstyle='circle,pad=0.15', fc='white', ec=col, lw=1.5))
            else:
                self._draw_push(start_point, direction, color='cyan', alpha=0.2, shovel_type=sv)
        # # Draw previous pushes
        # for s_idx, delta_s, theta in pushes:
        #     self._draw_push(s_idx, delta_s, theta, color='cyan', alpha=0.2)

        # Draw current push
        if current_push is not None:
            start_point, direction = current_push[0], current_push[1]
            sv = current_push[2] if len(current_push) > 2 else None
            self._draw_push(start_point, direction, color='orange', alpha=0.1, shovel_type=sv)

        # Optional shovel travel trajectory overlay.
        if travel_path is not None and len(travel_path) >= 2:
            tp = np.asarray(travel_path, dtype=float)
            plt.plot(tp[:, 0], tp[:, 1], '--', color='dimgray', linewidth=1.3,
                     alpha=0.9, zorder=5)
            for a, b in zip(tp[:-1], tp[1:]):
                d = b - a
                L = float(np.hypot(d[0], d[1]))
                if L > 1e-6:
                    u = d / L
                    mid = (a + b) / 2.0
                    plt.annotate('', xy=mid + u * 0.02, xytext=mid - u * 0.02,
                                 arrowprops=dict(arrowstyle='-|>', color='dimgray', lw=1.2),
                                 zorder=6)
            plt.scatter(tp[0, 0], tp[0, 1], marker='s', s=80, facecolors='none',
                        edgecolors='black', linewidths=1.8, zorder=7)
            plt.text(tp[0, 0], tp[0, 1] + 0.04, 'START (s=0)', ha='center', va='bottom',
                     fontsize=8, fontweight='bold', color='black', zorder=7)

        plt.title("Occupancy Grid")
        # plt.grid(True)
        # Add grid lines at cell boundaries
        for i in range(self.grid_size + 1):
            x = i * self.grid_res
            plt.axvline(x=x, color='lightgray', linewidth=0.5, alpha=0.7)
            plt.axhline(y=x, color='lightgray', linewidth=0.5, alpha=0.7)

        if save_path is not None:
            plt.savefig(save_path, bbox_inches='tight')
            plt.close()
        else:
            plt.show()

    # def _draw_push(self, s_idx, delta_s, theta, color='cyan', alpha=0.3):
    def _draw_push(self, start_point, direction, color='cyan', alpha=0.3, shovel_type=None):
        # shovel_type is now a per-push choice (angled-shovel actions); default to
        # the env's fixed blade. SHOVEL_GEOM is the single source of truth shared
        # with the stochastic push model (shovel_push_probs): (blade angle deg,
        # deflection side s=+1 right / -1 left); unknown / 'flat' -> (0, 0) = flat.
        if shovel_type is None:
            shovel_type = self.shovel_type
        theta = np.arctan2(direction[1], direction[0])
        normal = np.array([-np.sin(theta), np.cos(theta)])

        rect_start = start_point
        t_max = self._compute_ray_box_intersection(start_point, direction)
        rect_end = rect_start + direction * t_max

        # Tilt the blade edge by the blade angle toward the deflection side.
        theta_deg, s = SHOVEL_GEOM.get(shovel_type, (0.0, 0))
        angle_offset = s * np.radians(theta_deg)
        if angle_offset == 0.0:
            push_normal = normal
        else:
            rot_matrix = np.array([[np.cos(angle_offset), -np.sin(angle_offset)],
                                   [np.sin(angle_offset),  np.cos(angle_offset)]])
            push_dir = rot_matrix @ direction
            push_normal = np.array([-push_dir[1], push_dir[0]])

        
        shovel = np.array([
            rect_start + push_normal * (self.push_width / 2),
            rect_start - push_normal * (self.push_width / 2)
        ])

        rect = np.array([
            rect_start + normal * (self.push_width / 2),
            rect_end + normal * (self.push_width / 2),
            rect_end - normal * (self.push_width / 2),
            rect_start - normal * (self.push_width / 2),
            rect_start + normal * (self.push_width / 2)
        ])

        plt.plot(rect[:, 0], rect[:, 1], color=color)
        plt.fill(rect[:, 0], rect[:, 1], color=color, alpha=alpha)
        plt.scatter(*start_point, color='red', s=30)  # Push origin
        plt.plot(shovel[:, 0], shovel[:, 1], color='brown', linewidth=4, label="Shovel Edge")

    def plot_pushes_original_space(self, pushes, boundary_points, rock_positions, shovel_width, title="Push Rectangles"):

        plt.figure(figsize=(8, 8))

        # Plot the particles
        plt.scatter(rock_positions[:, 0], rock_positions[:, 1], s=10, color='black', label="Particles")

        # # Plot boundary
        # bx, by = zip(*boundary_points)
        # plt.plot(bx + (bx[0],), by + (by[0],), 'gray', linestyle='--', label="Boundary")

        # Rectangle colors
        colors_rect = ['r', 'g', 'b', 'orange', 'purple', 'cyan', 'magenta', 'lime', 'gold', 'teal']

        # for i, (s_idx, delta_s, theta) in enumerate(pushes):
        # for i, (start_point, direction) in enumerate(pushes):
        for i, (start_point, end_point, alpha) in enumerate(pushes):
            color = colors_rect[i % len(colors_rect)]
            # start_point = np.array(boundary_points[s_idx])
            # new_start_idx = (s_idx + delta_s) % len(boundary_points)
            # start_point = np.array(boundary_points[new_start_idx])
            # Transform theta to absolute angle
            # alpha = self.transform_theta_to_absolute(theta, start_point)
            # direction = np.array([np.cos(alpha), np.sin(alpha)])
            # alpha = np.arctan2(direction[1], direction[0])
            normal = np.array([-np.sin(alpha), np.cos(alpha)])

            rect_start = start_point
            # t_max = self._compute_ray_box_intersection(start_point, direction)
            rect_end = end_point

            rect = np.array([
                rect_start + normal * (shovel_width / 2),
                rect_end + normal * (shovel_width / 2),
                rect_end - normal * (shovel_width / 2),
                rect_start - normal * (shovel_width / 2),
                rect_start + normal * (shovel_width / 2)
            ])

            # Plot the rectangle
            plt.plot(rect[:, 0], rect[:, 1], color=color, linewidth=2, label=f"Push {i+1}")
            plt.fill(rect[:, 0], rect[:, 1], color=color, alpha=0.2)
            plt.scatter(*start_point, color='red', s=30)  # Push origin

        plt.title(title)
        plt.xlabel("X")
        plt.ylabel("Y")
        # plt.xlim(0, 1)
        # plt.ylim(0, 1)
        plt.gca().set_aspect("equal")
        plt.legend()
        plt.show()
