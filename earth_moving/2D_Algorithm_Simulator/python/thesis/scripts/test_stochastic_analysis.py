"""Seeded legal-sequence annealing, independent budgets and honest gap display data."""
import contextlib
import io
import time
import unittest

from sequence_analysis import solve,gap_metrics,validate_sequence,TargetProblem
from analysis_job import AnalysisJob
from test_anytime_analysis import fixture
from test_sequence_analysis import exhaustive


class StochasticTests(unittest.TestCase):
    def setUp(self):
        self.quiet=contextlib.redirect_stdout(io.StringIO());self.quiet.__enter__()
    def tearDown(self):self.quiet.__exit__(None,None,None)

    def test_seeded_fixed_iteration_search_is_reproducible_and_can_accept_worse(self):
        kwargs=dict(time_limit=None,search_mode='annealing',random_seed=13,stochastic_iterations=80)
        a=solve(fixture(),(.5,.5),**kwargs);b=solve(fixture(),(.5,.5),**kwargs)
        self.assertEqual(a['best'],b['best'])
        self.assertEqual(a['stochastic_completions'],80)
        self.assertEqual(a['stochastic_improvements'],b['stochastic_improvements'])
        self.assertGreater(a['worse_moves_accepted'],0)
        self.assertGreater(a['restarts'],1)
        costs=[p['cost'] for p in a['incumbent_history']]
        self.assertEqual(costs,sorted(costs,reverse=True))
        validate_sequence(TargetProblem(fixture()),a['best'],(.5,.5))

    def test_stochastic_results_do_not_claim_optimality_and_have_valid_gap(self):
        config=fixture();optimum=exhaustive(config,(.5,.5),'total')
        result=solve(config,(.5,.5),time_limit=None,search_mode='annealing',stochastic_iterations=20)
        self.assertEqual(result['status'],'iteration_limit')
        self.assertFalse(result['optimality_proven'])
        self.assertEqual(result['expanded_states'],0)
        self.assertEqual(result['bound_source'],'geometric root relaxation')
        self.assertLessEqual(result['lower_bound'],optimum+1e-8)
        self.assertGreaterEqual(result['upper_bound']+1e-8,optimum)
        self.assertLessEqual(result['upper_bound']-optimum,result['absolute_gap']+1e-8)

    def test_gap_denominators_unknown_and_zero_cases(self):
        gap=gap_metrics(80,100)
        self.assertEqual(gap['absolute_gap'],20)
        self.assertAlmostEqual(gap['relative_bound_gap'],.2)
        self.assertAlmostEqual(gap['max_relative_suboptimality'],.25)
        self.assertEqual(gap_metrics(0,0)['relative_bound_gap'],0)
        self.assertIsNone(gap_metrics(0,10)['max_relative_suboptimality'])
        self.assertIsNone(gap_metrics(10,None)['absolute_gap'])

    def test_hybrid_and_bound_modes_still_match_exact_oracle(self):
        config=fixture();expected=exhaustive(config,(.5,.5),'total')
        for mode in ['bound','hybrid']:
            result=solve(config,(.5,.5),time_limit=None,max_expansions=None,search_mode=mode,stochastic_iterations=1000 if mode=='hybrid' else 20)
            self.assertEqual(result['status'],'optimal')
            self.assertAlmostEqual(result['upper_bound'],expected)
            self.assertEqual(result['relative_bound_gap'],0)
            if mode=='hybrid':self.assertEqual(result['effective_stochastic_iteration_limit'],256)

    def test_cancellation_during_annealing_preserves_valid_complete_incumbent(self):
        stop=[False]
        def progress(value):
            if value.get('phase','').startswith('Annealing'):stop[0]=True
        result=solve(fixture(),(.5,.5),time_limit=None,search_mode='annealing',
                     stochastic_iterations=100000,cancel=lambda:stop[0],progress=progress)
        self.assertEqual(result['status'],'cancelled')
        self.assertLess(result['stochastic_attempts'],100000)
        validate_sequence(TargetProblem(fixture()),result['best'],(.5,.5))

    def test_default_worker_never_shares_independent_results(self):
        request=dict(config=fixture(),start=(.5,.5),wide_angle=45,narrow_angle=3,
                     compare_hull=True,objective='total',seconds=10,max_expansions=0)
        job=AnalysisJob(request)
        try:
            deadline=time.monotonic()+20
            while not job.done:
                job.poll();self.assertLess(time.monotonic(),deadline);time.sleep(.01)
            self.assertEqual(job.payload['status'],'complete',job.payload)
            self.assertFalse(job.payload['sharing_enabled'])
            self.assertEqual(job.payload['shared_incumbents'],[])
            self.assertEqual(job.payload['methods'],job.payload['independent_methods'])
        finally:job.close()


if __name__=='__main__':unittest.main()
