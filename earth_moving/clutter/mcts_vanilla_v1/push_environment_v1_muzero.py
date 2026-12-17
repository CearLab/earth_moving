"""
MuZero reward variant of the push environment (used by the MuZero LightZero env only).

Identical to the AlphaZero / vanilla-MCTS PushEnvironment except the intermediate
reward. Three reward modes:

- 'terminal': per-step 0, terminal-only base coverage/efficiency ratio (the exact
  reward AlphaZero / vanilla MCTS solve the task with).
- 'dense': each non-terminal push gets r_t = w1*delta_coverage - w2*delta_length_normed.
  NON-policy-invariant (not telescoped back at the terminal step): the episode return
  gains Phi(s_T) on top of the terminal reward, so coverage progress is double-counted
  linearly — proven exploit: guaranteed +w1*dcov for every pruned contact push.
- 'pbrs': potential-based reward shaping (Ng et al. 1999) with
  Phi(s) = w1*coverage(s) - w2*length(s)/max_length and Phi(terminal) := 0.
  Non-terminal steps pay Phi(s') - Phi(s) (same formula as 'dense'); the terminal
  step pays r_T - Phi(s_{T-1}). With gamma=1 the episode return telescopes to
  r_T - Phi(s_0) = r_T exactly (initial coverage 0, length 0 -> Phi(s_0)=0), so the
  optimal policy AND eval returns are identical to 'terminal' — only the per-step
  credit assignment changes (informative reward targets at every unroll position).
"""
import numpy as np

from clutter.mcts_vanilla_v1.push_environment_v1_upd import PushEnvironment


class PushEnvironmentMuzero(PushEnvironment):

    def __init__(self, *args, w1=2.5, w2=0.3, reward_mode='dense', absolute_actions=False, **kwargs):
        # Set before super().__init__ so the hook overrides are safe even if base init
        # ever resolves actions.
        self.absolute_actions = absolute_actions
        super().__init__(*args, **kwargs)
        self.w1 = w1
        self.w2 = w2
        # 'dense': per-step w1*dcov - w2*dlen shaping (terminal = base coverage ratio).
        # 'terminal': per-step 0, terminal-only base coverage ratio = the exact reward
        # AlphaZero solves the task with (base PushEnvironment behaviour).
        # 'pbrs': dense per-step shaping + terminal correction -Phi(s_{T-1}) -> policy-
        # invariant, episode returns identical to 'terminal' (see module docstring).
        self.reward_mode = reward_mode
        # absolute_actions: delta_s IS the boundary point index of the push start (requires
        # delta_s_options = range(boundary_len)), instead of an offset from the current s_idx.
        # Same MDP — every (start point, theta) push stays reachable each step at the same
        # walk cost — but action index k now always means the same world push, so a static
        # geometric action encoding (swath masks) is well-defined for the dynamics network.
        if absolute_actions:
            assert sorted(self.delta_s_options) == list(range(self.boundary_len)), \
                "absolute_actions=True requires delta_s_options == range(boundary_len)"
            # Base max_length uses max(delta_s_options) as the max boundary walk; with
            # absolute indices the true max walk is half the perimeter (min of both ways).
            self.max_length = np.sqrt(2) * self.grid_size + self.boundary_len // 2

    def get_copy(self):
        new_env = super().get_copy()
        new_env.w1 = self.w1
        new_env.w2 = self.w2
        new_env.reward_mode = self.reward_mode
        new_env.absolute_actions = self.absolute_actions
        return new_env

    def _resolve_push_start_idx(self, s_idx, delta_s):
        if self.absolute_actions:
            return int(delta_s) % self.boundary_len
        return super()._resolve_push_start_idx(s_idx, delta_s)

    def _boundary_walk_length(self, s_idx, delta_s):
        if self.absolute_actions:
            d = (int(delta_s) - int(s_idx)) % self.boundary_len
            return min(d, self.boundary_len - d)
        return super()._boundary_walk_length(s_idx, delta_s)

    def _phi(self, state, coverage=None):
        """PBRS potential. Phi(s_0) = 0 (coverage 0, length 0) by construction."""
        if coverage is None:
            coverage = self.compute_coverage(state['grid_mask'])
        return self.w1 * coverage - self.w2 * state['length'] / self.max_length

    def get_reward(self, new_state, state, new_coverage):
        """
        Dense per-step reward: reward coverage gained, penalise path length.
        'dense' and 'pbrs' share the same non-terminal form, which equals
        Phi(s') - Phi(s); they differ only at the terminal step (see below).
        """
        if self.reward_mode == 'terminal':
            return super().get_reward(new_state, state, new_coverage)
        pre_coverage = self.compute_coverage(state['grid_mask'])
        delta_coverage = new_coverage - pre_coverage
        delta_length_normed = (new_state['length'] - state['length']) / self.max_length
        return self.w1 * delta_coverage - self.w2 * delta_length_normed

    def get_terminal_reward(self, new_state, state, new_coverage):
        reward = super().get_terminal_reward(new_state, state, new_coverage)
        if self.reward_mode == 'pbrs':
            # Force Phi(terminal) = 0: the last step pays r_T + Phi(s_T) - Phi(s_{T-1})
            # = r_T - Phi(s_{T-1}). The episode return telescopes to r_T - Phi(s_0) = r_T,
            # so optima and eval returns match 'terminal' exactly; only per-step credit
            # assignment changes. NOTE: step and terminal rewards can now be NEGATIVE —
            # the reward/value support ranges must include negative atoms.
            reward -= self._phi(state)
        return reward
