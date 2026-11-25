"""Replay material/distance invariants against solver outputs and root execution."""
import contextlib
import copy
import io
import unittest
from unittest.mock import patch

from seminar_scenario import build,material
from sequence_analysis import solve,comparison_configs
from sequence_replay import SequenceReplay


class ReplayTests(unittest.TestCase):
    def setUp(self):
        self.quiet=contextlib.redirect_stdout(io.StringIO());self.quiet.__enter__()

    def tearDown(self):self.quiet.__exit__(None,None,None)

    def test_both_methods_match_real_transfers_and_totals(self):
        config=dict(grid_size=9,target=dict(center=[4.5,7.5],radius=.7),
                    material=[[1,1,2],[4,1,1],[4,4,3],[7,2,1],[4,7,5]],
                    planner=dict(target_angle_tolerance=45,max_path_length_factor=2.5))
        for name,effective in comparison_configs(config).items():
            result=solve(effective,(.5,.5),time_limit=None)
            request=dict(config=config,start=(.5,.5),wide_angle=45,objective='total')
            replay=SequenceReplay(request,name,result)
            original_request=copy.deepcopy(request);original_result=copy.deepcopy(result)
            current=copy.deepcopy(effective)
            previous=copy.deepcopy(replay.frame)
            with patch('sequence_analysis.build',side_effect=AssertionError('Replay called planner')):
                replay.move(1)
            self.assertEqual(replay.frame['material'],previous['material'])
            replay.index=0
            for step in result['best']['steps']:
                replay.move(1)
                self.assertEqual(replay.frame['material'],previous['material'])
                self.assertEqual(replay.frame['position'],tuple(step['start']))
                env=build(current,target_only=True)
                env.execute_path(env.get_cell(*step['source_cell']),'target',use_spillage=False)
                current['material']=material(env)
                replay.move(1)
                self.assertEqual(replay.frame['material'],{(x,y):n for x,y,n in current['material']})
                self.assertEqual(sum(replay.frame['material'].values()),12)
                previous=copy.deepcopy(replay.frame)
            self.assertEqual(replay.remaining(),0)
            self.assertAlmostEqual(replay.frame['pushing'],result['best']['pushing'])
            self.assertAlmostEqual(replay.frame['repositioning'],result['best']['repositioning'])
            replay.move(1000);self.assertEqual(replay.index,len(replay.frames)-1)
            replay.move(-1000);self.assertEqual(replay.index,0)
            self.assertEqual(request,original_request);self.assertEqual(result,original_result)

    def test_replay_freezes_live_best_and_handles_empty_sequence(self):
        config=dict(grid_size=3,target=dict(center=[1.5,1.5],radius=.7),material=[],planner={})
        result=solve(config,(.5,.5),time_limit=None)
        replay=SequenceReplay(dict(config=config,start=(.5,.5)), 'narrow_scope',result)
        result['best']['steps'].append({'new':'live update'})
        config['material'].append([0,0,10])
        self.assertEqual(replay.steps,[])
        self.assertEqual(replay.remaining(),0)
        self.assertEqual(len(replay.frames),1)
        replay.move(1);self.assertEqual(replay.index,0)

    def test_no_complete_sequence_is_not_replayed(self):
        with self.assertRaises(ValueError):SequenceReplay({},'narrow_scope',dict(best=None))


if __name__=='__main__':unittest.main()
