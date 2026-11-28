"""Independent cost oracles, zero-fee compatibility and replay accounting."""
import contextlib
import copy
import heapq
import io
import itertools
import math
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from sequence_analysis import Action,make_problem,solve,sequence_record,action_cost,validate_sequence
from sequence_cost import enabled_fees,penalty_settings
from sequence_replay import SequenceReplay
from test_highway_analysis import fixture


def oracle(problem,start,objective,mode,push_fee,approach_fee):
    # Compute fees directly, independently of action_cost/sequence_cost helpers.
    counter=itertools.count();queue=[(0.,next(counter),problem.full,tuple(start))]
    distances={(problem.full,tuple(start)):0.}
    while queue:
        cost,_,state,position=heapq.heappop(queue)
        if cost!=distances[(state,position)]:continue
        if problem.is_goal(state):return cost
        for action in problem.actions(state):
            approach=math.dist(position,action.start)*problem.distance_scale
            fee=(push_fee if mode in ('push','both') else 0.)+(approach_fee if mode in ('approach','both') and approach>1e-9 else 0.)
            following=cost+action.pushing+(approach if objective=='total' else 0.)+fee
            key=(problem.transition(state,action),action.end)
            if following<distances.get(key,math.inf):
                distances[key]=following;heapq.heappush(queue,(following,next(counter),*key))
    return math.inf


class ActionCostTests(unittest.TestCase):
    def setUp(self):
        self.quiet=contextlib.redirect_stdout(io.StringIO());self.quiet.__enter__()

    def tearDown(self):self.quiet.__exit__(None,None,None)

    def test_fee_is_per_complete_push_and_approach_requires_movement(self):
        action=Action((0,0),((0,0),(0,1),(1,1)),1,2.,3,push_fee=2.5,approach_fee=7.)
        self.assertEqual(action_cost(action,(.5,.5),'total'),4.5)
        self.assertEqual(action_cost(action,(.5,.5),'pushing'),4.5)
        self.assertEqual(action_cost(action,(.5,1.5),'total'),12.5)
        self.assertEqual(action_cost(action,(.5,1.5),'pushing'),11.5)
        record=sequence_record([action],(.5,.5))
        self.assertEqual(record['total'],2.);self.assertEqual(record['penalties'],2.5)
        self.assertEqual(record['total_score'],4.5);self.assertEqual(record['approach_actions'],0)

    def test_all_modes_and_objectives_match_independent_exact_oracle(self):
        for routes,mode,objective in itertools.product(['target','target_highway'],['push','approach','both'],['total','pushing']):
            with self.subTest(routes=routes,mode=mode,objective=objective):
                config=fixture();config['world_size']=6
                config['action_penalties']=dict(mode=mode,per_push=2.5,per_approach=3.)
                problem=make_problem(config,routes)
                expected=oracle(problem,(.5,.5),objective,mode,2.5,3.)
                result=solve(config,(.5,.5),route_mode=routes,objective=objective,search_mode='bound',time_limit=None,max_expansions=None)
                self.assertEqual(result['status'],'optimal')
                self.assertAlmostEqual(result['upper_bound'],expected)
                self.assertAlmostEqual(result['lower_bound'],expected)
                first=problem.lower_bound(problem.full,(.5,.5),objective)
                self.assertEqual(first,problem.lower_bound(problem.full,(.5,.5),objective))
                self.assertLessEqual(first,expected+1e-8)
                validate_sequence(make_problem(config,routes),result['best'],(.5,.5))
                replay=SequenceReplay(dict(config=config,start=(.5,.5)),'wide_scope',result)
                last=replay.frames[-1]
                self.assertAlmostEqual(last[objective+'_score'],expected)
                self.assertEqual(last['penalties'],result['best']['penalties'])
                self.assertAlmostEqual(last['total_score'],last['pushing']+last['repositioning']+last['penalties'])

    def test_zero_fees_keep_the_same_sequence_distance_and_bounds(self):
        for routes in ['target','target_highway']:
            config=fixture()
            a=solve(config,(.5,.5),route_mode=routes,search_mode='bound',time_limit=None,max_expansions=None)
            config['action_penalties']=dict(mode='both',per_push=0,per_approach=0)
            b=solve(config,(.5,.5),route_mode=routes,search_mode='bound',time_limit=None,max_expansions=None)
            for name in ['upper_bound','lower_bound','initial_lower_bound']:self.assertEqual(a[name],b[name])
            self.assertEqual(a['best'],b['best']);self.assertEqual(a['best']['penalties'],0)

    def test_push_penalty_can_replace_tiny_highway_moves_with_fewer_pushes(self):
        config=fixture()
        a=solve(config,(.5,.5),route_mode='target_highway',search_mode='bound',time_limit=None,max_expansions=None)
        config['action_penalties']=dict(mode='push',per_push=3.)
        b=solve(config,(.5,.5),route_mode='target_highway',search_mode='bound',time_limit=None,max_expansions=None)
        self.assertLess(len(b['best']['steps']),len(a['best']['steps']))
        self.assertLess(b['best']['highway_actions'],a['best']['highway_actions'])
        self.assertGreater(b['best']['total'],a['best']['total']) # Longer travel can have the better score.
        old_score=a['best']['total']+3*len(a['best']['steps'])
        self.assertLess(b['upper_bound'],old_score)

    def test_pushing_only_search_keeps_position_when_approaches_have_fees(self):
        config=dict(grid_size=5,target=dict(center=[4.5,4.5],radius=.4),material=[[0,0,1]])
        actions={
            's':(Action((0,0),((0,0),(0,1)),1,1.,1,next_state='m',approach_fee=10.),
                 Action((0,0),((0,0),(2,0)),1,2.,1,next_state='m',approach_fee=10.)),
            'm':(Action((2,0),((2,0),(3,0)),1,1.,1,next_state='g',approach_fee=10.),),'g':()}
        problem=SimpleNamespace(config=config,dynamic=True,full='s',piles=((0,0,1),),total_objects=1,
                                distance_scale=1.,push_fee=0.,approach_fee=10.,target_builds=1,cache=actions,
                                is_goal=lambda s:s=='g',actions=lambda s:actions[s],transition=lambda s,a:a.next_state,
                                action_id=lambda a:(a.source,a.path),material_items=lambda s:((0,0,1),),lower_bound=lambda *args:0.)
        with patch('sequence_analysis.make_problem',return_value=problem):
            r=solve(config,(.5,.5),objective='pushing',search_mode='bound',time_limit=None,max_expansions=None)
        self.assertEqual(r['status'],'optimal');self.assertEqual(r['upper_bound'],3.)
        self.assertEqual(r['best']['steps'][0]['end'],(2.5,.5))

    def test_replay_charges_phases_and_rejects_altered_penalties(self):
        config=fixture();config['action_penalties']=dict(mode='both',per_push=2.,per_approach=3.)
        result=solve(config,(2.5,.5),route_mode='target_highway',search_mode='bound',time_limit=None,max_expansions=None)
        request=dict(config=config,start=(2.5,.5))
        replay=SequenceReplay(request,'wide_scope',result)
        self.assertEqual(replay.frames[0]['penalties'],0.)
        for i,step in enumerate(result['best']['steps']):
            before=replay.frames[2*i];approach=replay.frames[2*i+1];push=replay.frames[2*i+2]
            self.assertAlmostEqual(approach['penalties']-before['penalties'],step['approach_penalty'])
            self.assertAlmostEqual(push['penalties']-approach['penalties'],step['push_penalty'])
        bad=copy.deepcopy(result);bad['best']['steps'][0]['push_penalty']+=1
        with self.assertRaises(ValueError):SequenceReplay(request,'wide_scope',bad)
        with self.assertRaises(ValueError):validate_sequence(make_problem(config,'target_highway'),bad['best'],request['start'])
        bad=copy.deepcopy(result);bad['best']['total_score']+=1
        with self.assertRaises(ValueError):SequenceReplay(request,'wide_scope',bad)

    def test_spillage_deposits_and_setup_fees_are_independent_accounting(self):
        config=dict(grid_size=3,target=dict(center=[2.5,2.5],radius=.4),pickup_mode='cell_intersections',
                    material=[[0,0,20],[0,1,20]],planner=dict(target_angle_tolerance=60,max_path_length_factor=3),
                    spillage=dict(enabled=True,factor=.0005,threshold=0),
                    action_penalties=dict(mode='both',per_push=1.,per_approach=.25))
        result=solve(config,(.5,.5),time_limit=3,max_expansions=0)
        self.assertTrue(result['best']);best=result['best']
        self.assertGreater(sum(s['spilled_objects'] for s in best['steps']),0)
        self.assertAlmostEqual(best['push_penalties'],len(best['steps']))
        self.assertAlmostEqual(best['approach_penalties'],.25*best['approach_actions'])
        self.assertAlmostEqual(result['upper_bound'],best['total']+best['penalties'])
        self.assertLessEqual(result['lower_bound'],result['upper_bound'])
        validate_sequence(make_problem(config),best,(.5,.5))
        replay=SequenceReplay(dict(config=config,start=(.5,.5)),'wide_target',result)
        self.assertTrue(all(sum(f['material'].values())==40 for f in replay.frames))
        self.assertEqual(replay.remaining_at(replay.frames[-1]),0)
        self.assertEqual(replay.frames[-1]['total_score'],best['total_score'])

    def test_invalid_values_and_inactive_modes(self):
        for value in [-1,math.inf,math.nan,True,'2']:
            with self.assertRaises(ValueError):penalty_settings(dict(action_penalties=dict(per_push=value)))
        with self.assertRaises(ValueError):penalty_settings(dict(action_penalties=dict(mode='invalid')))
        self.assertEqual(enabled_fees(dict(action_penalties=dict(mode='push',per_push=2,per_approach=99))),(2.,0.))
        self.assertEqual(enabled_fees(dict(action_penalties=dict(mode='approach',per_push=99,per_approach=2))),(0.,2.))


if __name__=='__main__':unittest.main()
