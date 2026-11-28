"""Fixed-extent deployment, shared geometry and spill-state analysis contracts."""
import contextlib
import copy
import io
import unittest
from shapely.geometry import Point
from seminar_scenario import build,material
from scene_geometry import SHAPES,cell_size,deploy,regrid,set_shape,target_polygon,move_target,resize_target
from sequence_analysis import make_problem,solve,validate_sequence,comparison_configs,comparison_route_mode
from sequence_replay import SequenceReplay


def scene():
    return dict(grid_size=9,target=dict(center=[4.5,4.5],radius=1.9),
                pickup_mode='cell_intersections',material=[[0,0,5],[1,1,2],[4,4,7]],
                planner=dict(target_angle_tolerance=45,max_path_length_factor=2.5),spillage=dict(enabled=False))


class DeploymentSpillageTests(unittest.TestCase):
    def setUp(self):
        self.quiet=contextlib.redirect_stdout(io.StringIO());self.quiet.__enter__()

    def tearDown(self):self.quiet.__exit__(None,None,None)

    def test_deployment_is_seeded_exact_and_outside_target(self):
        config=scene();original=copy.deepcopy(config)
        a=deploy(config,450,17);b=deploy(config,450,17);c=deploy(config,450,18)
        self.assertEqual(a,b);self.assertNotEqual(a['material'],c['material'])
        self.assertEqual(sum(p[2] for p in a['material']),450)
        self.assertTrue(all(not target_polygon(a).contains(Point(x+.5,y+.5)) for x,y,n in a['material']))
        self.assertEqual(deploy(a,0,17)['material'],[]);self.assertEqual(config,original)
        with self.assertRaises(ValueError):deploy(config,-1,17)

    def test_regrid_preserves_extent_area_counts_and_delivery_membership(self):
        config=deploy(scene(),200,17);config['material'].append([4,4,7])
        def delivered(c):return sum(n for x,y,n in c['material'] if target_polygon(c).contains(Point(x+.5,y+.5)))
        for n in [5,18,45]:
            c=regrid(config,n)
            self.assertEqual(c['grid_size'],n);self.assertEqual(c['world_size'],9)
            self.assertEqual(sum(p[2] for p in c['material']),207)
            self.assertEqual(delivered(c),7)
            self.assertAlmostEqual(target_polygon(c).area*cell_size(c)**2,target_polygon(config).area)
            self.assertEqual(len({(x,y) for x,y,k in c['material']}),len(c['material']))
        self.assertLess(len(regrid(config,5)['material']),len(config['material']))

    def test_all_shared_shapes_build_move_resize_and_keep_equal_area(self):
        config=scene();area=target_polygon(config).area
        for shape in SHAPES:
            with self.subTest(shape=shape):
                c=set_shape(config,shape);self.assertAlmostEqual(target_polygon(c).area,area)
                env=build(c,target_only=True)
                self.assertTrue(any(cell.is_target_zone for cell in env.all_cells))
                moved=move_target(c,[3.5,3.5]);self.assertAlmostEqual(target_polygon(moved).centroid.x,3.5)
                resized=resize_target(moved,1.1);self.assertAlmostEqual(target_polygon(resized).area,area*1.21)
                self.assertEqual(sum(p[2] for p in regrid(c,18)['material']),14)

    def test_map_units_scale_push_reposition_bounds_and_replay(self):
        config=dict(grid_size=3,target=dict(center=[2.5,2.5],radius=.4),pickup_mode='cell_intersections',
                    material=[[0,0,1],[0,2,1]],planner=dict(target_angle_tolerance=45),spillage=dict(enabled=False))
        for route in ['target','target_highway']:
            base=solve(config,(.5,.5),route_mode=route,search_mode='bound',time_limit=None,max_expansions=None)
            c=copy.deepcopy(config);c['world_size']=6
            scaled=solve(c,(.5,.5),route_mode=route,search_mode='bound',time_limit=None,max_expansions=None)
            for name in ['upper_bound','lower_bound']:
                self.assertAlmostEqual(scaled[name],2*base[name])
            for name in ['pushing','repositioning','total']:
                self.assertAlmostEqual(scaled['best'][name],2*base['best'][name])
            replay=SequenceReplay(dict(config=c,start=(.5,.5)),'wide_scope',scaled)
            self.assertEqual(replay.remaining_at(replay.frames[-1]),0)

    def test_spill_prediction_execution_and_dynamic_actions_agree(self):
        config=scene();config['material']=[[0,0,50],[1,1,20],[0,1,10],[4,4,7]]
        config['spillage']=dict(enabled=True,factor=.04,threshold=.01)
        env=build(config);raw=[env.get_cell(*p) for p in [(0,0),(2,2),(4,2),(4,4)]]
        prediction=env.predict_transfer(raw,True)
        self.assertIn((0,1),prediction['pickups']) # diagonal touches its corner
        self.assertEqual(sum(prediction['deposits'].values()),80)
        self.assertGreater(prediction['spilled'],0)
        self.assertEqual(prediction,env.predict_transfer(raw,True))
        env.execute_path(raw[0],'target',True,dict(path=raw,objects=80))
        actual={(x,y):n for x,y,n in material(env)}
        expected=dict(prediction['deposits']);expected[(4,4)]=expected.get((4,4),0)+7
        self.assertEqual(actual,expected)
        # Every action applies the same shared estimator used by real execution.
        for routes in ['target','target_highway']:
            problem=make_problem(config,routes,'all')
            for action in problem.actions(problem.full):
                e=build(config,target_only=routes=='target')
                e.execute_path(e.get_cell(*action.source),action.kind,True)
                self.assertEqual(tuple(sorted(tuple(p) for p in material(e))),action.next_state)
                self.assertEqual(sum(p[2] for p in action.next_state),87)
                self.assertGreaterEqual(dict((p[:2],p[2]) for p in action.next_state).get((4,4),0),7)

    def test_spillage_search_and_replay_conserve_and_certify(self):
        config=dict(grid_size=3,target=dict(center=[2.5,2.5],radius=.4),pickup_mode='cell_intersections',
                    material=[[0,0,2],[0,2,1]],planner=dict(target_angle_tolerance=45),
                    spillage=dict(enabled=True,factor=.005,threshold=.1))
        for route in ['target','target_highway']:
            result=solve(config,(.5,.5),route_mode=route,search_mode='bound',time_limit=3,max_expansions=500)
            self.assertIsNotNone(result['best']);self.assertTrue(result['spillage_enabled'])
            self.assertLessEqual(result['lower_bound'],result['upper_bound'])
            validate_sequence(make_problem(config,route,'all'),result['best'],(.5,.5))
            replay=SequenceReplay(dict(config=config,start=(.5,.5)),'wide_scope',result)
            self.assertTrue(all(sum(f['material'].values())==3 for f in replay.frames))
            self.assertEqual(replay.remaining_at(replay.frames[-1]),0)

    def test_wide_comparison_has_independent_route_families_and_shared_parameters(self):
        config=scene();config['spillage']['enabled']=True
        variants=comparison_configs(config,45,3,True,compare_wide=True)
        self.assertEqual(set(variants),{'narrow_scope','narrow_hull','wide_target','wide_target_hull','wide_scope','wide_hull'})
        for name,c in variants.items():
            self.assertTrue(c['spillage']['enabled'])
            mode=comparison_route_mode(name,'target',True)
            self.assertEqual(mode,'target_highway' if name in ['wide_scope','wide_hull'] else 'target')
        self.assertEqual(variants['wide_target']['planner'],variants['wide_scope']['planner'])

    def test_nonzero_spills_create_sources_rebuild_and_replay_actual_execution(self):
        config=dict(grid_size=3,target=dict(center=[2.5,2.5],radius=.4),pickup_mode='cell_intersections',
                    material=[[0,0,20],[0,1,20]],planner=dict(target_angle_tolerance=60,max_path_length_factor=3),
                    spillage=dict(enabled=True,factor=.0005,threshold=0))
        result=solve(config,(.5,.5),time_limit=3,max_expansions=0)
        self.assertIsNotNone(result['best'])
        self.assertGreater(sum(s['spilled_objects'] for s in result['best']['steps']),0)
        replay=SequenceReplay(dict(config=config,start=(.5,.5)),'wide_target',result)
        counts=config['material']
        original_sources={tuple(p[:2]) for p in counts}
        self.assertTrue(any(tuple(s['source_cell']) not in original_sources for s in result['best']['steps']))
        for i,step in enumerate(result['best']['steps']):
            env=build(config,material=counts,target_only=True)
            env.execute_path(env.get_cell(*step['source_cell']),'target',True)
            counts=material(env)
            self.assertEqual({(x,y):n for x,y,n in counts},replay.frames[2*i+2]['material'])
            self.assertEqual(sum(n for x,y,n in counts),40)
        validate_sequence(make_problem(config,'target','all'),result['best'],(.5,.5))
        self.assertEqual(replay.remaining_at(replay.frames[-1]),0)


if __name__=='__main__':unittest.main()
