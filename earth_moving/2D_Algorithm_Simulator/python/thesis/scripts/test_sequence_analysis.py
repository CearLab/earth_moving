"""Small exhaustive oracles and material replays, not a scientific campaign."""
import contextlib
import copy
import io
import math
import unittest
from unittest.mock import patch
from shapely.geometry import Point,MultiPoint
from source_hull import source_hull

from seminar_scenario import SimulationEnv, build, material
from sequence_analysis import TargetProblem, comparison_configs, solve


def fixture(piles=None):
    return dict(grid_size=9, target=dict(center=[4.5, 7.5], radius=.7),
                material=piles if piles is not None else [[1, 1, 2], [4, 1, 1], [4, 4, 3], [7, 2, 1]],
                planner=dict(target_angle_tolerance=45, max_path_length_factor=2.5),
                spillage=dict(enabled=False))


def exhaustive(config, position, objective,source_rule='all'):
    """Independent enumeration: fresh planner + actual transfer on EVERY edge.

No subset cache, lower-bound pruning or TargetProblem transition logic.
    """
    env = build(config, target_only=True)
    if not env.cells_with_objects:
        return 0.0
    best = math.inf
    if source_rule=='hull':
        target=Point(*config['target']['center']).buffer(config['target']['radius'])
        boundary=MultiPoint([(c.x+.5,c.y+.5) for c in env.cells_with_objects]+list(target.exterior.coords)).convex_hull.boundary
    for source in [(c.x, c.y) for c in env.cells_with_objects]:
        if source_rule=='hull' and boundary.distance(Point(source[0]+.5,source[1]+.5))>1e-8:continue
        branch = build(config, target_only=True)
        cell = branch.get_cell(*source)
        path = list(cell.best_path_target or [])
        if len(path) < 2 or not path[-1].is_target_zone:
            continue
        points = [(c.x + .5, c.y + .5) for c in path]
        cost = sum(math.dist(a, b) for a, b in zip(points, points[1:]))
        if objective == 'total':
            cost += math.dist(position, points[0])
        before = sum(c.num_objects for c in branch.all_cells)
        branch.execute_path(cell, 'target', use_spillage=False)
        assert sum(c.num_objects for c in branch.all_cells) == before
        child = copy.deepcopy(config)
        child['material'] = material(branch)
        best = min(best, cost + exhaustive(child, points[-1], objective,source_rule))
    return best


class SequenceTests(unittest.TestCase):
    def setUp(self):
        self.quiet = contextlib.redirect_stdout(io.StringIO())
        self.quiet.__enter__()

    def tearDown(self):
        self.quiet.__exit__(None, None, None)

    def test_exact_matches_independent_exhaustive_search(self):
        for method in comparison_configs(fixture()).values():
            for objective in ['pushing', 'total']:
                expected = exhaustive(method, (.5, .5), objective)
                actual = solve(method, (.5, .5), objective=objective,
                               time_limit=None, max_expansions=None)
                self.assertEqual(actual['status'], 'optimal')
                self.assertAlmostEqual(actual['upper_bound'], expected)
                self.assertAlmostEqual(actual['lower_bound'], expected)
                self.assertLessEqual(actual['initial_lower_bound'], expected + 1e-9)
                self.assertGreaterEqual(actual['initial_upper_bound'] + 1e-9, expected)

    def test_start_position_changes_optimal_first_source(self):
        config = fixture([[0, 1, 1], [8, 1, 1]])
        config = comparison_configs(config)['narrow_scope']
        left = solve(config, (.5, 1.5), time_limit=None)
        right = solve(config, (8.5, 1.5), time_limit=None)
        self.assertEqual(left['best']['steps'][0]['source_cell'], (0, 1))
        self.assertEqual(right['best']['steps'][0]['source_cell'], (8, 1))

    def test_replay_conservation_distances_and_occupied_target(self):
        config = fixture([[1, 1, 2], [4, 1, 1], [4, 4, 3], [4, 7, 5]])
        result = solve(config, (.5, .5), time_limit=None)
        total = sum(row[2] for row in config['material'])
        current = copy.deepcopy(config)
        position = (.5, .5)
        pushing = approach = 0.0
        for step in result['best']['steps']:
            env = build(current, target_only=True)
            cell = env.get_cell(*step['source_cell'])
            self.assertEqual(tuple((c.x, c.y) for c in cell.best_path_target), step['route_cells'])
            self.assertAlmostEqual(step['repositioning'], math.dist(position, step['start']))
            pushing += step['pushing']
            approach += step['repositioning']
            old_count = len(env.cells_with_objects)
            env.execute_path(cell, 'target', use_spillage=False)
            current['material'] = material(env)
            self.assertEqual(sum(row[2] for row in current['material']), total)
            self.assertLess(sum(not c.is_target_zone for c in env.cells_with_objects), old_count)
            position = step['end']
        self.assertFalse(build(current, target_only=True).cells_with_objects)
        self.assertAlmostEqual(result['best']['total'], pushing + approach)

    def test_limit_and_cancellation_do_not_claim_optimality(self):
        config = fixture()
        expected = exhaustive(config, (.5, .5), 'total')
        for limit in [0, 1, 2]:
            result = solve(config, (.5, .5), time_limit=None, max_expansions=limit)
            self.assertLessEqual(result['lower_bound'], expected + 1e-9)
            self.assertGreaterEqual(result['upper_bound'] + 1e-9, expected)
            if result['status'] != 'optimal':
                self.assertEqual(result['status'], 'expansion_limit')
        cancelled = solve(config, (.5, .5), cancel=lambda: True)
        self.assertEqual(cancelled['status'], 'cancelled')
        self.assertIsNone(cancelled['best'])
        self.assertIsNone(cancelled['upper_bound'])
        timed = solve(config, (.5, .5), time_limit=0)
        self.assertEqual(timed['status'], 'time_limit')

    def test_target_only_skips_heat_and_staging(self):
        with patch.object(SimulationEnv, 'update_heat_map', side_effect=AssertionError('heat called')), \
             patch.object(SimulationEnv, 'calculate_path_to_highway', side_effect=AssertionError('staging called')):
            solve(fixture(), (.5, .5), time_limit=None)

    def test_only_visibility_differs_and_inputs_are_preserved(self):
        config = fixture()
        original = copy.deepcopy(config)
        methods = comparison_configs(config)
        a, b = copy.deepcopy(methods['narrow_scope']), copy.deepcopy(methods['wide_scope'])
        self.assertEqual(a['planner'].pop('target_angle_tolerance'), 3.0)
        self.assertEqual(b['planner'].pop('target_angle_tolerance'), 45.0)
        self.assertEqual(a, b)
        solve(config, (.5, .5), time_limit=None)
        self.assertEqual(config, original)

    def test_no_remaining_material_costs_zero(self):
        result = solve(fixture([[4, 7, 5]]), (.5, .5), time_limit=None)
        self.assertEqual(result['status'], 'optimal')
        self.assertEqual(result['best']['total'], 0)

    def test_invalid_models_are_rejected(self):
        config = fixture()
        config['spillage']['enabled'] = True
        with self.assertRaises(ValueError):
            solve(config, (.5, .5))
        with self.assertRaises(ValueError):
            solve(fixture(), (math.nan, 0))

    def test_action_tables_change_after_collection(self):
        problem = TargetProblem(fixture())
        actions = problem.actions(problem.full)
        multi = next(a for a in actions if a.removed.bit_count() > 1)
        remaining = problem.full & ~multi.removed
        self.assertTrue(remaining)
        for action in problem.actions(remaining):
            self.assertFalse(action.removed & multi.removed)
            self.assertLessEqual(action.removed.bit_count(), remaining.bit_count())

    def test_progress_preserves_valid_bounds_and_complete_incumbents(self):
        config=fixture()
        expected=exhaustive(config,(.5,.5),'total')
        updates=[]
        result=solve(config,(.5,.5),time_limit=None,progress=updates.append)
        self.assertGreaterEqual(len(updates),2)
        self.assertEqual(updates[-1],result)
        for update in updates:
            self.assertLessEqual(update['lower_bound'],expected+1e-9)
            if update['upper_bound'] is not None:
                self.assertGreaterEqual(update['upper_bound']+1e-9,expected)
                self.assertIsNotNone(update['best'])
                self.assertAlmostEqual(update['best']['total'],update['upper_bound'])

    def test_small_nonzero_scope_can_collect_nearly_aligned_piles(self):
        config=fixture([[4,0,1],[4,3,2]])
        config['pickup_mode']='waypoints'  # Historical zero-angle failure under the old pickup contract.
        config['target']['center']=[4.65,7.5]
        zero=solve(comparison_configs(config,narrow_angle=0)['narrow_scope'],(4.5,.5),time_limit=None)
        narrow=solve(comparison_configs(config,narrow_angle=3)['narrow_scope'],(4.5,.5),time_limit=None)
        self.assertTrue(all(s['piles_collected']==1 for s in zero['best']['steps']))
        self.assertTrue(any(s['piles_collected']==2 for s in narrow['best']['steps']))
        self.assertEqual(narrow['status'],'optimal')
        self.assertEqual(len(narrow['best']['steps']),1)
        for angle in [-1,6,math.nan]:
            with self.assertRaises(ValueError):comparison_configs(config,narrow_angle=angle)

    def test_hull_uses_full_target_and_includes_collinear_edge_sources(self):
        config=fixture([[0,0,1],[4,0,1],[8,0,1],[4,8,1],[4,2,1]])
        _,eligible=source_hull(config,config['material'])
        self.assertIn((4,0),eligible)  # Collinear edge point, not just vertices.
        self.assertNotIn((4,2),eligible)
        config=fixture([[0,0,1],[8,0,1],[1,1,1]])
        config['target']=dict(center=[4.5,4.5],radius=2)
        center_only=MultiPoint([(.5,.5),(8.5,.5),(1.5,1.5),(4.5,4.5)]).convex_hull
        self.assertAlmostEqual(center_only.boundary.distance(Point(1.5,1.5)),0)
        self.assertNotIn((1,1),source_hull(config,config['material'])[1])

    def test_hull_recomputed_and_interior_pickups_still_allowed(self):
        config=fixture([[0,0,1],[8,0,1],[4,8,1],[4,2,1]])
        problem=TargetProblem(config,source_rule='hull')
        self.assertNotIn((4,2),[a.source for a in problem.actions(problem.full)])
        inner=1<<problem.index[(4,2)]
        self.assertEqual([a.source for a in problem.actions(inner)],[(4,2)])
        config=fixture([[4,0,1],[4,3,2]])
        config['target']['center']=[4.65,7.5]
        result=solve(comparison_configs(config)['narrow_scope'],(4.5,.5),source_rule='hull',time_limit=None)
        self.assertEqual(len(result['best']['steps']),1)
        self.assertEqual(result['best']['steps'][0]['piles_collected'],2)

    def test_hull_exact_matches_independent_oracle_and_cannot_beat_unrestricted(self):
        for method in comparison_configs(fixture()).values():
            for objective in ['pushing','total']:
                result=solve(method,(.5,.5),objective=objective,source_rule='hull',time_limit=None,max_expansions=None)
                expected=exhaustive(method,(.5,.5),objective,'hull')
                unrestricted=exhaustive(method,(.5,.5),objective)
                self.assertEqual(result['status'],'optimal')
                self.assertAlmostEqual(result['upper_bound'],expected)
                self.assertGreaterEqual(expected+1e-9,unrestricted)
                self.assertEqual(result['source_rule'],'hull')

    def test_hull_restriction_can_change_first_source_and_exact_cost(self):
        config=comparison_configs(fixture([[0,0,1],[8,0,1],[4,2,1]]),narrow_angle=0)['narrow_scope']
        unrestricted=solve(config,(4.5,2.5),time_limit=None)
        restricted=solve(config,(4.5,2.5),time_limit=None,source_rule='hull')
        self.assertEqual(unrestricted['status'],'optimal')
        self.assertEqual(restricted['status'],'optimal')
        self.assertEqual(unrestricted['best']['steps'][0]['source_cell'],(4,2))
        self.assertNotEqual(restricted['best']['steps'][0]['source_cell'],(4,2))
        self.assertGreater(restricted['upper_bound'],unrestricted['upper_bound']+1e-8)


if __name__ == '__main__':
    unittest.main()
