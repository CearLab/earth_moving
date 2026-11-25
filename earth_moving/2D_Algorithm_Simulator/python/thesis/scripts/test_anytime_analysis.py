"""Regression for proof-first stagnation and honest nested-action-set incumbents."""
import contextlib
import copy
import io
import time
import unittest

from sequence_analysis import solve,share_hull_solution,TargetProblem,validate_sequence
from analysis_job import AnalysisJob
from test_sequence_analysis import exhaustive


def fixture():
    return dict(grid_size=9,target=dict(center=[4.5,7.5],radius=.7),
                material=[[4,2,1],[0,4,1],[5,4,1],[3,0,1],[3,5,1]],
                pickup_mode='cell_intersections',
                planner=dict(target_angle_tolerance=3,max_path_length_factor=2.5))


class AnytimeTests(unittest.TestCase):
    def setUp(self):
        self.quiet=contextlib.redirect_stdout(io.StringIO());self.quiet.__enter__()
    def tearDown(self):self.quiet.__exit__(None,None,None)

    def seeds(self):
        return (solve(fixture(),(.5,.5),max_expansions=0,time_limit=None),
                solve(fixture(),(.5,.5),max_expansions=0,time_limit=None,source_rule='hull'))

    def test_validated_hull_sequence_improves_upper_not_unrestricted_proof(self):
        all_result,hull=self.seeds()
        original=copy.deepcopy(all_result)
        self.assertLess(hull['upper_bound'],all_result['upper_bound'])
        event=share_hull_solution(all_result,hull)
        self.assertTrue(event['adopted'])
        self.assertAlmostEqual(all_result['upper_bound'],hull['upper_bound'])
        self.assertEqual(all_result['lower_bound'],original['lower_bound'])
        self.assertEqual(all_result['status'],'expansion_limit')
        self.assertEqual(all_result['independent_upper_bound'],original['upper_bound'])
        self.assertEqual(all_result['incumbent_origin'],'validated hull solution')
        self.assertEqual(all_result['incumbent_improvements'],original['incumbent_improvements'])

    def test_rejects_forged_incomplete_or_incompatible_solutions(self):
        all_result,hull=self.seeds()
        for kind in ['route','distance','incomplete','angle']:
            receiver=copy.deepcopy(all_result);donor=copy.deepcopy(hull)
            if kind=='route':donor['best']['steps'][0]['route_cells']=((0,0),(4,7))
            if kind=='distance':donor['best']['total']-=1
            if kind=='incomplete':donor['best']['steps'].pop()
            if kind=='angle':donor['config']['planner']['target_angle_tolerance']=45
            with self.assertRaises(ValueError):share_hull_solution(receiver,donor)
            self.assertEqual(receiver,all_result)

    def test_certificate_contradiction_is_an_error_not_a_cosmetic_fix(self):
        receiver,hull=self.seeds()
        receiver['status']='optimal'
        receiver['lower_bound']=receiver['upper_bound']
        with self.assertRaises(ValueError):share_hull_solution(receiver,hull)

    def test_unrestricted_builds_hull_first_seed_and_completes_prefixes(self):
        old,hull=self.seeds()
        result=solve(fixture(),(.5,.5),max_expansions=1,time_limit=None)
        self.assertLess(result['upper_bound'],old['upper_bound'])
        self.assertLessEqual(result['upper_bound'],hull['upper_bound']+1e-8)
        self.assertGreater(result['rollout_improvements'],0)
        self.assertGreaterEqual(result['rollout_attempts'],2)
        optimum=exhaustive(fixture(),(.5,.5),'total')
        self.assertLessEqual(result['lower_bound'],optimum+1e-8)
        self.assertGreaterEqual(result['upper_bound']+1e-8,optimum)
        validate_sequence(TargetProblem(fixture()),result['best'],(.5,.5))

    def test_cancelled_validation_leaves_original_upper_untouched(self):
        all_result,hull=self.seeds();original=copy.deepcopy(all_result)
        with self.assertRaises(InterruptedError):share_hull_solution(all_result,hull,cancel=lambda:True)
        self.assertEqual(all_result,original)

    def test_real_worker_preserves_independent_results_and_records_sharing(self):
        request=dict(config=fixture(),start=(.5,.5),wide_angle=45,narrow_angle=3,
                     compare_hull=True,objective='total',seconds=10,max_expansions=0,share_incumbents=True)
        job=AnalysisJob(request)
        try:
            deadline=time.monotonic()+20
            while not job.done:
                job.poll()
                self.assertLess(time.monotonic(),deadline)
                time.sleep(.01)
            self.assertEqual(job.payload['status'],'complete',job.payload)
            methods=job.payload['methods'];raw=job.payload['independent_methods']
            self.assertGreater(raw['narrow_scope']['upper_bound'],raw['narrow_hull']['upper_bound'])
            self.assertLessEqual(methods['narrow_scope']['upper_bound'],methods['narrow_hull']['upper_bound']+1e-8)
            self.assertEqual(methods['narrow_scope']['lower_bound'],raw['narrow_scope']['lower_bound'])
            self.assertEqual(methods['narrow_scope']['status'],'expansion_limit')
            self.assertTrue(any(e['adopted'] for e in job.payload['shared_incumbents']))
        finally:job.close()


if __name__=='__main__':unittest.main()
