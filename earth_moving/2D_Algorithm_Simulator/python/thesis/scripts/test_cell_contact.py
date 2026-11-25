"""Cell-edge/corner pickup, accounting, cell-valid bounds, and exact sequencing."""
import contextlib
import copy
import io
import math
import unittest
from shapely.geometry import LineString,box
from seminar_scenario import build,material,compare
from pickup_geometry import contacted_cells
from sequence_analysis import solve,TargetProblem,comparison_configs
from sequence_replay import SequenceReplay
from test_sequence_analysis import exhaustive


def scene():
    return dict(grid_size=6,target=dict(center=[4.5,4.5],radius=.7),
                material=[[0,0,2],[0,1,3],[2,3,4],[4,4,7]],
                pickup_mode='cell_intersections',
                planner=dict(target_angle_tolerance=0,max_path_length_factor=3),
                spillage=dict(enabled=False))


class CellContactTests(unittest.TestCase):
    def setUp(self):
        self.quiet=contextlib.redirect_stdout(io.StringIO());self.quiet.__enter__()
    def tearDown(self):self.quiet.__exit__(None,None,None)

    def test_closed_corner_edge_fraction_near_miss_and_no_double_pickup(self):
        route=[(0,0),(3,3),(0,0)]
        candidates=[(0,0),(0,1),(1,0),(1,1),(2,3),(3,2),(0,2),(0,1)]
        touched=contacted_cells(route,candidates)
        self.assertEqual(set(touched),{(0,0),(0,1),(1,0),(1,1),(2,3),(3,2)})
        self.assertEqual(len(touched),len(set(touched)))
        self.assertEqual(set(contacted_cells([(0,.5),(3,.5)],[(1,0),(1,1),(1,2)])),{(1,0),(1,1)})
        # Independent closed-square predicate includes a tiny intersection but
        # rejects a nearby square with no contact.
        line=LineString([(.5,.5),(3.5,3.5)])
        self.assertTrue(line.intersects(box(0,1,1,2)))
        self.assertFalse(line.intersects(box(0,2,1,3)))

    def test_prediction_execution_and_full_refresh_match_fresh(self):
        config=scene();config['material'].append([5,0,1]);env=build(config)
        source=env.get_cell(0,0)
        self.assertEqual(source.total_objects_target,9)
        pickups={(c.x,c.y) for c in env.pickup_cells(source.best_path_target)}
        self.assertIn((0,1),pickups)
        self.assertNotIn((0,1),[(c.x,c.y) for c in source.best_path_target])
        env.execute_path(source,'target',use_spillage=False)
        self.assertEqual(sum(c.num_objects for c in env.all_cells),17)
        self.assertEqual(env.get_cell(4,4).num_objects,16)
        self.assertEqual(env.get_cell(0,1).num_objects,0)
        self.assertEqual(env.get_cell(5,0).num_objects,1)
        env.update_environment()
        after=copy.deepcopy(config);after['material']=material(env)
        self.assertTrue(compare(env,build(after))['passed'])
        env.max_path_length_factor=.001
        env.update_environment()
        after['planner']['max_path_length_factor']=.001
        self.assertEqual(env.get_cell(5,0).best_path_target,[])
        self.assertTrue(compare(env,build(after))['passed'])

    def test_contact_bounds_are_valid_where_center_mst_is_too_large(self):
        config=scene();config['material']=[[0,0,1],[0,1,1]]
        result=solve(config,(.5,.5),time_limit=None)
        self.assertEqual(result['status'],'optimal')
        self.assertAlmostEqual(result['upper_bound'],math.sqrt(32))
        old_center_mst=1+5
        self.assertGreater(old_center_mst,result['upper_bound'])
        self.assertLessEqual(result['initial_lower_bound'],result['upper_bound']+1e-9)
        self.assertEqual(result['best']['steps'][0]['piles_collected'],2)

    def test_four_method_exact_results_match_independent_enumeration_and_replay(self):
        config=scene()
        config['material']=[[0,0,2],[0,1,3],[4,0,1],[2,3,2],[4,4,7]]
        for name,method in comparison_configs(config,include_hull=True).items():
            rule='hull' if name.endswith('_hull') else 'all'
            for objective in ['pushing','total']:
                expected=exhaustive(method,(.5,.5),objective,rule)
                result=solve(method,(.5,.5),objective=objective,source_rule=rule,time_limit=None,max_expansions=None)
                self.assertEqual(result['status'],'optimal')
                self.assertAlmostEqual(result['upper_bound'],expected)
                self.assertLessEqual(result['initial_lower_bound'],expected+1e-9)
                replay=SequenceReplay(dict(config=method,start=(.5,.5),wide_angle=45,narrow_angle=3),name,result)
                current=copy.deepcopy(method)
                while replay.index<len(replay.frames)-1:
                    before=replay.frame['material'].copy();replay.move(1)
                    self.assertEqual(replay.frame['material'],before)
                    step=replay.steps[replay.frame['step']]
                    env=build(current,target_only=True)
                    env.execute_path(env.get_cell(*step['source_cell']),'target',use_spillage=False)
                    current['material']=material(env)
                    replay.move(1)
                    self.assertEqual(replay.frame['material'],{(x,y):n for x,y,n in current['material']})
                self.assertEqual(replay.remaining(),0)

    def test_legacy_waypoint_mode_and_replay_remain_available(self):
        config=scene();config['pickup_mode']='waypoints'
        env=build(config,target_only=True)
        source=env.get_cell(0,0)
        env.execute_path(source,'target',use_spillage=False)
        self.assertEqual(env.get_cell(0,1).num_objects,3)
        result=solve(config,(.5,.5),time_limit=None)
        replay=SequenceReplay(dict(config=config,start=(.5,.5)), 'narrow_scope',result)
        replay.move(100);self.assertEqual(replay.remaining(),0)


if __name__=='__main__':unittest.main()
