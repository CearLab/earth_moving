"""Dynamic full-state highway analysis: execution, bounds, cycles and replay."""
import contextlib
import copy
import heapq
import io
import itertools
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

from seminar_scenario import build,material
from sequence_analysis import HighwayProblem,solve,sequence_record,validate_sequence,action_cost,comparison_configs,comparison_route_mode
from env import SimulationEnv
from sequence_material import heat_values
from sequence_replay import SequenceReplay


def fixture():
    return dict(grid_size=3,target=dict(center=[2.5,2.5],radius=.4),
                pickup_mode='cell_intersections',material=[[0,0,1],[0,2,1]],
                planner=dict(target_angle_tolerance=45,highway_angle_tolerance=60,max_path_length_factor=3),
                spillage=dict(enabled=False))


def oracle(problem,start,objective):
    counter=itertools.count();queue=[(0.,next(counter),problem.full,tuple(start))]
    seen={(problem.full,tuple(start)):0.}
    while queue:
        cost,_,state,position=heapq.heappop(queue)
        if cost!=seen[(state,position)]:continue
        if problem.is_goal(state):return cost
        for action in problem.actions(state):
            after=problem.transition(state,action)
            following=cost+action.pushing+(math.dist(position,action.start) if objective=='total' else 0.)
            key=(after,action.end)
            if following<seen.get(key,math.inf):
                seen[key]=following;heapq.heappush(queue,(following,next(counter),after,action.end))
    return math.inf


class HighwayAnalysisTests(unittest.TestCase):
    def setUp(self):
        self.quiet=contextlib.redirect_stdout(io.StringIO());self.quiet.__enter__()

    def tearDown(self):self.quiet.__exit__(None,None,None)

    def test_actions_match_real_execution_and_preserve_delivered_material(self):
        config=fixture();config['material'].append([2,2,7])
        problem=HighwayProblem(config)
        self.assertTrue(any(a.kind=='highway' for a in problem.actions(problem.full)))
        for action in problem.actions(problem.full):
            env=build(config);env.execute_path(env.get_cell(*action.source),action.kind,use_spillage=False)
            actual=tuple(sorted(tuple(p) for p in material(env)))
            self.assertEqual(actual,action.next_state)
            self.assertEqual(sum(p[2] for p in actual),9)
            self.assertGreaterEqual(dict((p[:2],p[2]) for p in actual)[(2,2)],7)

    def test_changed_distribution_rebuilds_heat_and_cache_ignores_rover_position(self):
        with patch('sequence_analysis.build',wraps=build) as builder:
            problem=HighwayProblem(fixture())
            transfer=next(a for a in problem.actions(problem.full) if a.kind=='highway')
            state=transfer.next_state
            problem.actions(state);problem.actions(state)
            problem.lower_bound(state,(.5,.5),'total');problem.lower_bound(state,(2.5,.5),'total')
            self.assertEqual(builder.call_count,2)
            self.assertTrue(all(not c.kwargs.get('target_only',False) for c in builder.call_args_list))
        values=heat_values(problem.snapshot(state),3,state)
        fresh=build(problem.config,material=[list(p) for p in state])
        for cell in fresh.all_cells:self.assertAlmostEqual(values[cell.x*3+cell.y],cell.heat_map,places=5)
        self.assertNotEqual(problem.snapshot(state)['material_sha256'],problem.snapshot(problem.full)['material_sha256'])

    def test_full_search_matches_independent_oracle_for_both_objectives(self):
        for objective in ['total','pushing']:
            problem=HighwayProblem(fixture())
            expected=oracle(problem,(.5,.5),objective)
            result=solve(fixture(),(.5,.5),objective=objective,route_mode='target_highway',
                         search_mode='bound',time_limit=None,max_expansions=None)
            self.assertEqual(result['status'],'optimal')
            self.assertAlmostEqual(result['upper_bound'],expected)
            self.assertAlmostEqual(result['lower_bound'],expected)
            self.assertLessEqual(problem.lower_bound(problem.full,(.5,.5),objective),expected+1e-8)
            validate_sequence(HighwayProblem(fixture()),result['best'],(.5,.5))

    def test_highway_solution_can_beat_target_only_with_identical_full_cost(self):
        baseline=solve(fixture(),(.5,.5),search_mode='bound',time_limit=None,max_expansions=None)
        combined=solve(fixture(),(.5,.5),route_mode='target_highway',search_mode='bound',time_limit=None,max_expansions=None)
        self.assertLess(combined['upper_bound'],baseline['upper_bound']-1e-6)
        best=combined['best']
        self.assertGreater(best['highway_actions'],0)
        self.assertAlmostEqual(best['pushing'],best['target_pushing']+best['highway_pushing'])
        self.assertAlmostEqual(best['total'],best['target_pushing']+best['highway_pushing']+best['repositioning'])

    def test_replay_stages_merges_and_uses_correct_heatmap_without_planning(self):
        config=fixture();config['material'].append([2,2,7])
        result=solve(config,(.5,.5),route_mode='target_highway',search_mode='bound',time_limit=None,max_expansions=None)
        request=dict(config=config,start=(.5,.5),routes='target_highway')
        with patch('sequence_analysis.build',side_effect=AssertionError('Replay rebuilt the planner')):
            replay=SequenceReplay(request,'wide_scope',result)
            for i,frame in enumerate(replay.frames):
                replay.index=i
                self.assertEqual(sum(frame['material'].values()),9)
                self.assertEqual(len(replay.heat()),9)
                if frame['phase']=='push' and not replay.steps[frame['step']]['delivers']:
                    self.assertEqual(frame['delivered'],0)
                    self.assertEqual(replay.remaining(),2)
            self.assertEqual(replay.remaining(),0)
            self.assertTrue(all(v==0 for v in replay.heat()))
        final_material=[[x,y,n] for (x,y),n in replay.frame['material'].items()]
        fresh=build(config,material=final_material)
        self.assertTrue(all(c.heat_map==0 for c in fresh.all_cells))
        bad=copy.deepcopy(result)
        bad['best']['heatmaps'][1]=bad['best']['heatmaps'][0]
        replay=SequenceReplay(request,'wide_scope',bad);replay.index=2
        with self.assertRaises(ValueError):replay.heat()
        bad=copy.deepcopy(result);bad['best']['steps'][0]['objects_delivered']+=1
        with self.assertRaises(ValueError):SequenceReplay(request,'wide_scope',bad)

    def test_deadlines_cancellation_and_annealing_keep_honest_certificates(self):
        for mode in ['hybrid','annealing','bound']:
            result=solve(fixture(),(.5,.5),route_mode='target_highway',search_mode=mode,time_limit=.08,stochastic_iterations=10)
            self.assertIn(result['status'],['optimal','time_limit','iteration_limit'])
            if result['best']:
                self.assertLessEqual(result['lower_bound'],result['upper_bound'])
                validate_sequence(HighwayProblem(fixture()),result['best'],(.5,.5))
        result=solve(fixture(),(.5,.5),route_mode='target_highway',cancel=lambda:True)
        self.assertEqual(result['status'],'cancelled')
        self.assertIsNone(result['best'])

    def test_hull_filters_relocated_sources_and_narrow_remains_target_only(self):
        config=fixture();problem=HighwayProblem(config,'hull')
        for action in problem.actions(problem.full):
            self.assertIn(action.source,problem.hull_cache[problem.full])
            problem.actions(action.next_state)
            for next_action in problem.actions(action.next_state):
                self.assertIn(next_action.source,problem.hull_cache[action.next_state])
        config['planner'].update(target_visibility_mode='dynamic',highway_visibility_mode='dynamic')
        methods=comparison_configs(config,respect_scene_settings=True,route_mode='target_highway')
        self.assertEqual(methods['wide_scope']['planner'],config['planner'])
        self.assertEqual(methods['narrow_scope']['planner']['target_visibility_mode'],'fixed')
        self.assertEqual(methods['narrow_scope']['planner']['target_angle_tolerance'],3)
        for name in ['narrow_scope','narrow_hull']:
            self.assertEqual(comparison_route_mode(name,'target_highway'),'target')
        for name in ['wide_scope','wide_hull']:
            self.assertEqual(comparison_route_mode(name,'target_highway'),'target_highway')

    def test_narrow_comparison_never_builds_heat_or_staging(self):
        config=comparison_configs(fixture(),route_mode='target_highway')['narrow_scope']
        with patch.object(SimulationEnv,'update_heat_map',side_effect=AssertionError('Narrow built heat')), \
             patch.object(SimulationEnv,'calculate_path_to_highway',side_effect=AssertionError('Narrow built highways')):
            result=solve(config,(.5,.5),search_mode='bound',time_limit=None,max_expansions=None,
                         route_mode=comparison_route_mode('narrow_scope','target_highway'))
        self.assertEqual(result['route_mode'],'target')
        self.assertEqual(result['best']['highway_actions'],0)
        self.assertTrue(all(s['action_type']=='target' and s['delivers'] for s in result['best']['steps']))

    def test_cli_applies_target_only_narrow_rule_to_both_source_variants(self):
        with tempfile.TemporaryDirectory(prefix='narrow_routes_test_') as temporary:
            folder=Path(temporary);scenario=folder/'scene.json';output=folder/'result.json'
            scenario.write_text(json.dumps(fixture()),encoding='utf-8')
            subprocess.run([sys.executable,str(Path(__file__).with_name('sequence_analysis.py')),
                            '--scenario',str(scenario),'--output',str(output),'--start','.5','.5',
                            '--routes','target_highway','--compare-hull','--search-mode','bound','--seconds','2'],
                           check=True,capture_output=True,text=True,timeout=15)
            methods=json.loads(output.read_text(encoding='utf-8'))['methods']
        for name,result in methods.items():
            self.assertEqual(result['route_mode'],'target' if name.startswith('narrow') else 'target_highway')
            if name.startswith('narrow'):self.assertEqual(result['best']['highway_actions'],0)
            else:self.assertGreater(result['best']['highway_actions'],0)

    def test_heat_parameters_and_highway_length_limit_affect_the_actual_action_table(self):
        config=fixture();original=HighwayProblem(config)
        self.assertTrue(any(a.kind=='highway' for a in original.actions(original.full)))
        config['planner']['own_path_heat_weight']=1
        own=HighwayProblem(config)
        self.assertFalse(any(a.kind=='highway' for a in own.actions(own.full)))
        config=fixture();config['planner']['highway_max_path_length_factor']=1
        limited=HighwayProblem(config)
        for action in limited.actions(limited.full):
            if action.kind=='highway':self.assertLessEqual(action.pushing,math.dist(action.path[0],action.path[-1])+1e-9)

    def test_same_occupied_cells_with_different_counts_are_different_states(self):
        config=fixture();config['material'][0][2]=2
        with patch('sequence_analysis.build',wraps=build) as builder:
            problem=HighwayProblem(config)
            alternative=((0,0,1),(0,2,2))
            old=next(a for a in problem.actions(problem.full) if a.source==(0,0) and a.kind=='target')
            new=next(a for a in problem.actions(alternative) if a.source==(0,0) and a.kind=='target')
            self.assertEqual(builder.call_count,2)
        self.assertNotEqual(old.objects,new.objects)
        self.assertNotEqual(problem.snapshot(problem.full)['material_sha256'],problem.snapshot(alternative)['material_sha256'])


if __name__=='__main__':unittest.main()
