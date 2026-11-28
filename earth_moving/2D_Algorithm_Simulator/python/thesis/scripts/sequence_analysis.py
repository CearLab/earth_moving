"""Explicitly invoked offline target-delivery sequencing; importing runs no analysis.

Routes come from the authoritative planner, not a second path planner.
Target-only states cache remaining-pile subsets. Highway-enabled states cache
complete material distributions and rebuild target routes, heat and connectors.
Optional spillage uses the shared deterministic material-transfer predictor.
"""
from __future__ import annotations

import argparse
import copy
from dataclasses import dataclass
import hashlib
import heapq
import itertools
import json
import math
import random
from pathlib import Path
import time

from seminar_scenario import ROOT, build
from source_hull import source_hull
from pickup_geometry import point_cell_distance,cell_cell_distance
from sequence_material import heat_snapshot
from scene_geometry import cell_size
from sequence_cost import penalty_settings,enabled_fees,penalty_components,objective_value,has_approach


def material_lower_bound(piles,terminals,position,objective,cell_contact,nearest=None):
    """Relaxed geometric bound shared by fixed and relocated material states."""
    if not piles:return 0.
    cells=[(x,y) for x,y,n in piles]
    if nearest is None:
        nearest=[min(point_cell_distance(t,p) if cell_contact else math.dist((p[0]+.5,p[1]+.5),t)
                     for t in terminals) for p in cells]
    if objective=='pushing':return max(nearest)
    points=[position]+[(x+.5,y+.5) for x,y in cells]
    target_dist=[min(math.dist(position,t) for t in terminals)]+list(nearest)
    n=len(points);best=[math.inf]*(n+1);best[0]=0.;used=set();total=0.
    # Virtual-target edges independently choose any inside-target center.
    # The chronological rover walk contacts every required pile region and
    # ends inside the target, so its spanning path cannot be shorter than MST.
    for _ in range(n+1):
        j=min((j for j in range(n+1) if j not in used),key=best.__getitem__)
        used.add(j);total+=best[j]
        for k in range(n+1):
            if k in used:continue
            distance=(target_dist[k] if j==n else target_dist[j] if k==n else math.dist(points[j],points[k]))
            if cell_contact and j!=n and k!=n:
                distance=(point_cell_distance(position,cells[k-1]) if j==0 else
                          point_cell_distance(position,cells[j-1]) if k==0 else cell_cell_distance(cells[j-1],cells[k-1]))
            best[k]=min(best[k],distance)
    return total


@dataclass(frozen=True)
class Action:
    source: tuple
    path: tuple
    removed: int
    pushing: float
    objects: int
    collected_cells: tuple=()
    kind: str='target'
    next_state: tuple | None=None
    delivers: bool=True
    endpoint_objects: int=0
    distance_scale: float=1.
    delivered_amount: int | None=None
    deposits: tuple=()
    spilled: int=0
    push_fee: float=0.
    approach_fee: float=0.

    @property
    def start(self):
        return tuple(v + .5 for v in self.source)

    @property
    def end(self):
        return tuple(v + .5 for v in self.path[-1])


class TargetProblem:
    """State-independent action table keyed by remaining material, for one method.

Delivered material is absent from canonical builds: in this no-spillage model
it is never picked up again and cannot affect target-route selection. A replay
test checks this against actual material transfer including occupied endpoints.
    """
    def __init__(self, config,source_rule='all'):
        self.dynamic=False;self.distance_scale=cell_size(config)
        self.push_fee,self.approach_fee=enabled_fees(config)
        if source_rule not in ['all','hull']:raise ValueError('source_rule must be all or hull')
        self.source_rule=source_rule
        self.hull_cache={}
        if config.get('spillage', {}).get('enabled', False):
            raise ValueError('Sequence analysis currently requires spillage OFF.')
        self.config = copy.deepcopy(config)
        self.cell_contact=self.config.get('pickup_mode','waypoints')=='cell_intersections'
        env = build(self.config, target_only=True)
        self.terminals = tuple((c.x + .5, c.y + .5) for c in env.all_cells if c.is_target_zone)
        if not self.terminals:
            raise ValueError('Target must contain at least one grid-cell center.')
        self.piles = tuple(sorted((c.x, c.y, c.num_objects) for c in env.cells_with_objects))
        self.index = {(x, y): i for i, (x, y, _) in enumerate(self.piles)}
        self.full = (1 << len(self.piles)) - 1
        self.cache = {}
        self.target_builds = 1
        self._record(self.full, env)
        self.nearest = tuple(min(point_cell_distance(t,(x,y)) for t in self.terminals)
                             if self.cell_contact else self.to_target((x+.5,y+.5)) for x,y,_ in self.piles)
        self.mst_cache = {}

    def to_target(self, point):
        return min(math.dist(point, t) for t in self.terminals)

    def is_goal(self,state):return not state

    def transition(self,state,action):return state & ~action.removed

    def material_items(self,state):
        return tuple(p for i,p in enumerate(self.piles) if state & (1<<i))

    def action_id(self,action):return (action.source,action.kind,action.path)

    def _record(self, mask, env):
        actions = []
        for c in sorted(env.cells_with_objects, key=lambda c: (c.x, c.y)):
            route = tuple((p.x, p.y) for p in (c.best_path_target or []))
            if len(route) < 2 or not env.get_cell(*route[-1]).is_target_zone:
                continue  # No direct fallback invented outside the method's actions.
            if route[0] != (c.x, c.y) or len(set(route)) != len(route):
                raise ValueError('Planner returned an invalid or cyclic target route.')
            if any(env.get_cell(*p).is_target_zone for p in route[:-1]):
                raise ValueError('Target route enters the target before its endpoint.')
            removed = 0
            objects = 0
            collected=tuple(sorted((p.x,p.y) for p in env.pickup_cells(c.best_path_target)))
            for point in collected:
                i = self.index.get(point)
                if i is not None and mask & (1 << i):
                    removed |= 1 << i
                    objects += self.piles[i][2]
            if not removed & (1 << self.index[(c.x, c.y)]):
                raise ValueError('Action does not remove its source.')
            length = sum(math.dist(a, b) for a, b in zip(route, route[1:]))
            actions.append(Action((c.x, c.y), route, removed, length*self.distance_scale, objects,collected,
                                  distance_scale=self.distance_scale,push_fee=self.push_fee,approach_fee=self.approach_fee))
        self.cache[mask] = tuple(actions)

    def actions(self, mask):
        if mask not in self.cache:
            items = [list(p) for i, p in enumerate(self.piles) if mask & (1 << i)]
            env = build(self.config, material=items, target_only=True)
            self.target_builds += 1
            self._record(mask, env)
        if self.source_rule=='hull':
            if mask not in self.hull_cache:
                items=[p for i,p in enumerate(self.piles) if mask & (1<<i)]
                self.hull_cache[mask]=set(source_hull(self.config,items)[1])
            return tuple(a for a in self.cache[mask] if a.source in self.hull_cache[mask])
        return self.cache[mask]

    def lower_bound(self, mask, position, objective):
        if not mask:
            return 0.0
        key = (mask, position,objective)
        if key in self.mst_cache:
            return self.mst_cache[key]
        bound=self.distance_scale*material_lower_bound(self.material_items(mask),self.terminals,position,objective,self.cell_contact,
                                   [d for i,d in enumerate(self.nearest) if mask & (1<<i)])
        self.mst_cache[key] = bound+self.push_fee
        return bound+self.push_fee


class HighwayProblem:
    """Dynamic target/heat/highway graph; full material state includes deliveries.

    Builds are keyed only by canonical material counts, never rover position.
    Deposits into the target remain present in builds and cannot be collected
    again. No highway, heat or route is reused from a different distribution.
    """
    def __init__(self,config,source_rule='all',include_highways=True):
        if source_rule not in ('all','hull'):raise ValueError('source_rule must be all or hull')
        self.dynamic=True;self.include_highways=include_highways
        self.spillage_enabled=config.get('spillage',{}).get('enabled',False)
        self.distance_scale=cell_size(config)
        self.push_fee,self.approach_fee=enabled_fees(config)
        self.config=copy.deepcopy(config);self.source_rule=source_rule
        self.cell_contact=config.get('pickup_mode','waypoints')=='cell_intersections'
        env=build(self.config,target_only=not include_highways)
        self.target_cells=frozenset((c.x,c.y) for c in env.all_cells if c.is_target_zone)
        self.terminals=tuple((x+.5,y+.5) for x,y in sorted(self.target_cells))
        if not self.terminals:raise ValueError('Target must contain at least one grid-cell center.')
        self.full=tuple(sorted((c.x,c.y,c.num_objects) for c in env.all_cells if c.num_objects))
        self.piles=self.material_items(self.full)
        self.total_objects=sum(n for x,y,n in self.full)
        self.cache={};self.hull_cache={};self.mst_cache={};self.heat_cache={}
        self.target_builds=1;self._record(self.full,env)

    def is_goal(self,state):return not any((x,y) not in self.target_cells for x,y,n in state)

    def material_items(self,state):return tuple(p for p in state if p[:2] not in self.target_cells)

    def action_id(self,action):return (action.source,action.kind,action.path)

    def transition(self,state,action):
        if action.next_state is None:raise ValueError('Highway action lacks a resulting material distribution.')
        return action.next_state

    def _record(self,state,env):
        self.heat_cache[state]=heat_snapshot(self.config['grid_size'],state,env)
        counts={(x,y):n for x,y,n in state};items=self.material_items(state)
        index={p[:2]:i for i,p in enumerate(items)};actions=[]
        for cell in sorted(env.cells_with_objects,key=lambda c:(c.x,c.y)):
            for kind in (('target','highway') if self.include_highways else ('target',)):
                raw=getattr(cell,'best_path_'+kind) or []
                route=tuple((c.x,c.y) for c in raw)
                if len(route)<2:continue
                if route[0]!=(cell.x,cell.y) or len(set(route))!=len(route):
                    raise ValueError('Planner returned an invalid or cyclic route.')
                endpoint=route[-1];delivers=endpoint in self.target_cells
                if kind=='target' and not delivers:raise ValueError('Target route does not reach the target.')
                if kind=='target' and any(p in self.target_cells for p in route[:-1]):
                    raise ValueError('Target route enters the target before its endpoint.')
                if kind=='highway':
                    anchor=cell.chosen_highway_target
                    if anchor is None or endpoint!=(anchor.x,anchor.y):
                        raise ValueError('Highway route does not reach its selected anchor.')
                    factor=getattr(env,'highway_max_path_length_factor',None)
                    if factor is not None and sum(math.dist(a,b) for a,b in zip(route,route[1:]))>factor*math.dist(route[0],endpoint)+1e-9:
                        raise ValueError('Highway route exceeds the configured length cap.')
                collected=tuple(sorted((c.x,c.y) for c in env.pickup_cells(raw)))
                if (cell.x,cell.y) not in collected:raise ValueError('Route does not collect its source.')
                prediction=env.predict_transfer(raw,self.spillage_enabled)
                following=counts.copy();amount=sum(following.pop(p,0) for p in collected)
                for p,n in prediction['deposits'].items():following[p]=following.get(p,0)+n
                next_state=tuple(sorted((x,y,n) for (x,y),n in following.items() if n))
                if sum(n for x,y,n in next_state)!=self.total_objects:raise ValueError('Material conservation failed.')
                if next_state==state:continue
                # Counts already inside the target cannot be removed or reduced.
                if any(following.get(p,0)<n for p,n in counts.items() if p in self.target_cells):
                    raise ValueError('An action disturbed delivered material.')
                removed=sum(1<<index[p] for p in collected)
                length=sum(math.dist(a,b) for a,b in zip(route,route[1:]))
                actions.append(Action((cell.x,cell.y),route,removed,length*self.distance_scale,amount,collected,
                                      kind,next_state,delivers,counts.get(endpoint,0) if not delivers else 0,
                                      distance_scale=self.distance_scale,delivered_amount=prediction['delivered'],
                                      deposits=tuple((x,y,n) for (x,y),n in sorted(prediction['deposits'].items())),
                                      spilled=prediction['spilled'] if self.spillage_enabled else 0,
                                      push_fee=self.push_fee,approach_fee=self.approach_fee))
        self.cache[state]=tuple(actions)

    def snapshot(self,state):
        if state not in self.heat_cache:
            if not self.is_goal(state):raise ValueError('Unbuilt material state in a complete sequence.')
            # With no material outside the target, no source contributes heat.
            self.heat_cache[state]=heat_snapshot(self.config['grid_size'],state)
        return self.heat_cache[state]

    def actions(self,state):
        if state not in self.cache:
            env=build(self.config,material=[list(p) for p in state],target_only=not self.include_highways)
            self.target_builds+=1;self._record(state,env)
        actions=self.cache[state]
        if self.source_rule=='hull':
            if state not in self.hull_cache:
                self.hull_cache[state]=set(source_hull(self.config,self.material_items(state))[1])
            actions=tuple(a for a in actions if a.source in self.hull_cache[state])
        return actions

    def lower_bound(self,state,position,objective):
        if self.is_goal(state):return 0.
        items=self.material_items(state)
        if self.spillage_enabled or (objective=='pushing' and self.cell_contact):
            # Intermediate whole-cell deposits permit picking a pile up from a
            # different contact point on its new square. The old farthest-pile
            # push bound is not valid across arbitrarily many such transfers.
            # A final nonzero grid-center push still costs at least one unit.
            return self.distance_scale+self.push_fee
        key=(state,position,objective)
        if key not in self.mst_cache:
            self.mst_cache[key]=self.distance_scale*material_lower_bound(items,self.terminals,position,objective,self.cell_contact)
        return self.mst_cache[key]+self.push_fee


def action_cost(action, position, objective):
    reposition = math.dist(position, action.start)*action.distance_scale
    fees=sum(penalty_components(reposition,action.push_fee,action.approach_fee))
    return action.pushing + (reposition if objective == 'total' else 0.0)+fees


def gap_metrics(lower,upper):
    """A certificate gap, NOT an estimate of actual error from the unknown optimum."""
    if lower is None or upper is None or not math.isfinite(lower) or not math.isfinite(upper):
        return dict(absolute_gap=None,relative_bound_gap=None,max_relative_suboptimality=None)
    gap=max(0.,upper-lower)
    return dict(absolute_gap=gap,relative_bound_gap=gap/abs(upper) if upper else (0. if not gap else None),
                max_relative_suboptimality=gap/lower if lower>0 else (0. if not gap else None))


def sequence_record(sequence, initial_position,problem=None):
    position = initial_position
    pushing = repositioning = target_pushing = highway_pushing = 0.0
    push_penalties=approach_penalties=0.;approach_actions=0
    steps = []
    for action in sequence:
        approach = math.dist(position, action.start)*action.distance_scale
        push_fee,approach_fee=penalty_components(approach,action.push_fee,action.approach_fee)
        push_penalties+=push_fee;approach_penalties+=approach_fee
        approach_actions+=int(has_approach(approach))
        pushing += action.pushing
        if action.kind=='highway':highway_pushing+=action.pushing
        else:target_pushing+=action.pushing
        repositioning += approach
        steps.append(dict(source_cell=action.source, route_cells=action.path,
                          start=action.start, end=action.end,
                          action_type=action.kind,objects_delivered=(action.delivered_amount if action.delivered_amount is not None else action.objects if action.delivers else 0),
                          objects_collected=action.objects,objects_transferred=action.objects-action.endpoint_objects,
                          merged_objects=action.endpoint_objects,delivers=action.delivers,
                          piles_collected=action.removed.bit_count(),
                          collected_cells=action.collected_cells,
                          pushing=action.pushing, repositioning=approach,
                          push_penalty=push_fee,approach_penalty=approach_fee,penalty=push_fee+approach_fee,
                          total_score=action.pushing+approach+push_fee+approach_fee,
                          pushing_score=action.pushing+push_fee+approach_fee,
                          deposits=action.deposits,spilled_objects=action.spilled))
        position = action.end
    record=dict(steps=steps, pushing=pushing, repositioning=repositioning,
                target_pushing=target_pushing,highway_pushing=highway_pushing,
                target_actions=sum(a.kind=='target' for a in sequence),
                highway_actions=sum(a.kind=='highway' for a in sequence),
                total=pushing + repositioning,
                push_penalties=push_penalties,approach_penalties=approach_penalties,
                penalties=push_penalties+approach_penalties,approach_actions=approach_actions,
                total_score=pushing+repositioning+push_penalties+approach_penalties,
                pushing_score=pushing+push_penalties+approach_penalties)
    if isinstance(problem,HighwayProblem) and problem.include_highways:
        states=[problem.full]+[action.next_state for action in sequence]
        record['heatmaps']=[problem.snapshot(state) for state in states]
    return record


def validate_sequence(problem,best,initial_position,cancel=None):
    """Rebuild each state's legal actions; never trust a donated route or total."""
    mask=problem.full;sequence=[]
    for step in best['steps']:
        if cancel is not None and cancel():raise InterruptedError('Sequence validation cancelled')
        action=next((a for a in problem.actions(mask) if a.source==tuple(step['source_cell']) and
                     a.kind==step.get('action_type','target') and a.path==tuple(map(tuple,step['route_cells']))),None)
        if action is None or action.path!=tuple(map(tuple,step['route_cells'])):
            raise ValueError('Shared sequence is not a legal planner-selected route sequence.')
        delivered=action.delivered_amount if action.delivered_amount is not None else action.objects if action.delivers else 0
        if delivered!=step['objects_delivered'] or set(action.collected_cells)!=set(map(tuple,step['collected_cells'])):
            raise ValueError('Shared sequence pickup accounting does not match the planner.')
        if step.get('objects_collected',action.objects)!=action.objects:raise ValueError('Invalid pickup accounting.')
        if step.get('objects_transferred',action.objects-action.endpoint_objects)!=action.objects-action.endpoint_objects:
            raise ValueError('Invalid highway transfer amount.')
        if step.get('merged_objects',action.endpoint_objects)!=action.endpoint_objects or step.get('delivers',action.delivers)!=action.delivers:
            raise ValueError('Invalid merge or delivery accounting.')
        if (getattr(problem,'spillage_enabled',False) or step.get('deposits')) and tuple(map(tuple,step.get('deposits',())))!=action.deposits:
            raise ValueError('Saved deposits disagree with material-transfer prediction')
        expected_push,expected_approach=penalty_components(math.dist(initial_position if not sequence else sequence[-1].end,action.start)*action.distance_scale,
                                                        action.push_fee,action.approach_fee)
        for name,value in [('push_penalty',expected_push),('approach_penalty',expected_approach),('penalty',expected_push+expected_approach)]:
            if name in step and not math.isclose(step[name],value,abs_tol=1e-8):raise ValueError('Saved setup penalties do not match settings')
        sequence.append(action);mask=problem.transition(mask,action)
    if not problem.is_goal(mask):raise ValueError('Shared sequence does not finish delivery.')
    actual=sequence_record(tuple(sequence),initial_position,problem)
    for field in ['pushing','repositioning','total','target_pushing','highway_pushing',
                  'push_penalties','approach_penalties','penalties','total_score','pushing_score','approach_actions']:
        if field not in best:continue
        if not math.isclose(actual[field],best[field],rel_tol=1e-10,abs_tol=1e-8):
            raise ValueError('Shared sequence distance does not match its geometry.')
    return actual


def share_hull_solution(unrestricted,hull,cancel=None):
    """Adopt a validated feasible upper bound, retaining the receiver's OWN proof.

Independent results remain separately stored by the comparison runner. This
does not transfer a hull lower bound, count as independent search improvement,
or claim unrestricted optimality merely because a hull search was optimal.
    """
    if hull.get('best') is None:return dict(adopted=False,reason='no complete hull solution')
    if unrestricted.get('source_rule')!='all' or hull.get('source_rule')!='hull':
        raise ValueError('Only hull-to-unrestricted solution sharing is supported.')
    for field in ['config','initial_position','objective','pickup_mode','route_mode']:
        if unrestricted.get(field)!=hull.get(field):raise ValueError('Incompatible shared-solution settings: '+field)
    upper=unrestricted.get('upper_bound')
    if upper is not None and hull['upper_bound']>=upper-1e-9:
        return dict(adopted=False,reason='unrestricted incumbent already at least as good')
    started=time.monotonic()
    problem=make_problem(unrestricted['config'],unrestricted.get('route_mode','target'))
    actual=validate_sequence(problem,hull['best'],unrestricted['initial_position'],cancel)
    cost=objective_value(actual,unrestricted['objective'])
    if not math.isclose(cost,hull['upper_bound'],rel_tol=1e-10,abs_tol=1e-8):
        raise ValueError('Donated upper bound does not match the validated sequence.')
    if upper is not None and cost>=upper-1e-9:return dict(adopted=False,reason='no numerical improvement')
    lower=unrestricted.get('lower_bound')
    if unrestricted['status']=='infeasible' or (lower is not None and lower>cost+1e-8):
        raise ValueError('Validated hull solution contradicts unrestricted search certificate.')
    if unrestricted['status']=='optimal' and upper is not None and cost<upper-1e-8:
        raise ValueError('Validated hull solution contradicts unrestricted optimality.')
    unrestricted['independent_upper_bound']=upper
    unrestricted['best']=actual
    unrestricted['upper_bound']=cost
    unrestricted.update(gap_metrics(lower,cost))
    unrestricted['incumbent_origin']='validated hull solution'
    unrestricted['independent_best_found_seconds']=unrestricted.get('best_found_seconds')
    unrestricted['best_found_seconds']=None
    unrestricted['shared_solution_validation_seconds']=time.monotonic()-started
    unrestricted['shared_solution_validation_builds']=problem.target_builds
    return dict(adopted=True,previous_upper_bound=upper,validated_upper_bound=cost,
                validation_seconds=time.monotonic()-started)


def make_problem(config,route_mode='target',source_rule='all'):
    if route_mode=='target_highway' or config.get('spillage',{}).get('enabled',False):
        return HighwayProblem(config,source_rule,include_highways=route_mode=='target_highway')
    return TargetProblem(config,source_rule)


def solve(config, initial_position, *, objective='total', time_limit=30.0,
          max_expansions=10000, cancel=None, progress=None,source_rule='all',
          search_mode='hybrid',random_seed=0,stochastic_iterations=256,route_mode='target'):
    """Independent legal-sequence annealing and/or certified bound search.

Hybrid uses about 65% of its wall budget for stochastic repair (up to the sample
cap) before bound search. Biased proposals and reheating are optimization
heuristics; no Boltzmann sampling or asymptotic convergence guarantee is claimed.

Limits are checked between planner builds; a single existing planner call is
not preemptible. Cancellation is callable and polled at the same boundaries.
No result is labelled optimal just because its time/expansion limit was reached.
    """
    if objective not in ('total', 'pushing'):
        raise ValueError('objective must be total or pushing')
    if route_mode not in ('target','target_highway'):raise ValueError('Unknown analysis route mode')
    if search_mode not in ['hybrid','bound','annealing']:raise ValueError('Unknown search_mode')
    if not isinstance(random_seed,int):raise ValueError('random_seed must be an integer')
    if not isinstance(stochastic_iterations,int) or stochastic_iterations<0:raise ValueError('stochastic_iterations must be a nonnegative integer')
    rng=random.Random(random_seed)
    initial_position = tuple(float(v) for v in initial_position)
    size = config['grid_size']
    if len(initial_position) != 2 or any(not math.isfinite(v) or not 0 <= v <= size
                                         for v in initial_position):
        raise ValueError('Initial position must be two finite coordinates inside the grid.')
    if time_limit is not None and (not math.isfinite(time_limit) or time_limit < 0):
        raise ValueError('time_limit must be nonnegative and finite, or None.')
    if max_expansions is not None and max_expansions < 0:
        raise ValueError('max_expansions must be nonnegative, or None.')
    started = time.monotonic()
    problem = make_problem(config,route_mode,source_rule)
    spill=config.get('spillage',{}).get('enabled',False)
    effective_iterations=min(stochastic_iterations,256) if search_mode=='hybrid' and len(problem.piles)<=12 else stochastic_iterations
    root_lb = problem.lower_bound(problem.full, initial_position, objective)
    improvements=0
    initial_upper_for_report=None
    best_found_seconds=None
    rollout_attempts=0
    rollout_improvements=0
    incumbent_origin='initial greedy sequence'
    stochastic_attempts=stochastic_completions=stochastic_improvements=worse_moves_accepted=restarts=0
    incumbent_history=[]
    last_report = -math.inf
    def report(phase, lower, upper=math.inf, sequence=None, expanded=0, force=False):
        nonlocal last_report
        now = time.monotonic()
        if progress is not None and (force or now - last_report >= .2):
            last_report = now
            progress(dict(status='running', phase=phase, objective=objective,
                          search_mode=search_mode,random_seed=random_seed,
                          route_mode=route_mode,
                          action_penalties=penalty_settings(config),
                          cost_measure='distance plus setup penalties' if problem.push_fee or problem.approach_fee else 'distance',
                          stochastic_attempts=stochastic_attempts,stochastic_completions=stochastic_completions,
                          stochastic_improvements=stochastic_improvements,worse_moves_accepted=worse_moves_accepted,restarts=restarts,
                          source_rule=source_rule,
                          pickup_mode=problem.config.get('pickup_mode','waypoints'),
                          incumbent_improvements=improvements,initial_upper_bound=initial_upper_for_report,
                          best_found_seconds=best_found_seconds,
                          incumbent_origin=incumbent_origin,rollout_attempts=rollout_attempts,
                          rollout_improvements=rollout_improvements,
                          lower_bound=lower if math.isfinite(lower) else None,
                          upper_bound=upper if math.isfinite(upper) else None,
                          best=sequence_record(sequence, initial_position,problem) if sequence is not None else None,
                          expanded_states=expanded, target_builds=problem.target_builds,
                          elapsed_seconds=now-started,**gap_metrics(lower,upper)))
    report('Finding a complete sequence', root_lb, force=True)
    def stopped():
        if cancel is not None and cancel():
            return 'cancelled'
        if time_limit is not None and time.monotonic() - started >= time_limit:
            return 'time_limit'
        return None
    def finish_sequence(mask,position,prefix=(),prefer_hull=False,randomized=False,avoid_first=None,target_only=False):
        sequence=list(prefix)
        first=True
        visited={mask}
        horizon=max(16,4*len(problem.piles),4*getattr(problem,'total_objects',0) if spill else 0)
        while not problem.is_goal(mask) and not stopped():
            choices=problem.actions(mask)
            if target_only:choices=tuple(a for a in choices if a.kind=='target')
            if problem.dynamic:
                choices=tuple(a for a in choices if problem.transition(mask,a) not in visited)
                if len(sequence)-len(prefix)>=horizon:return None
            if prefer_hull:
                items=problem.material_items(mask)
                eligible=set(source_hull(problem.config,items)[1])
                boundary_choices=tuple(a for a in choices if a.source in eligible)
                if boundary_choices:choices=boundary_choices
            if not choices:return None
            ranked=sorted(choices,key=lambda a:(action_cost(a,position,objective)/a.removed.bit_count(),problem.action_id(a)))
            if randomized and (first or rng.random()<.05):
                if first and avoid_first is not None and len(ranked)>1:
                    # A source can offer both a target and a highway action.
                    ranked=[a for a in ranked if problem.action_id(a)!=avoid_first]
                exponent=0. if rng.random()<.1 else rng.choice([1.,2.,4.])
                action=rng.choices(ranked,weights=[(i+1)**(-exponent) for i in range(len(ranked))],k=1)[0]
            else:action=ranked[0]
            sequence.append(action);mask=problem.transition(mask,action);visited.add(mask);position=action.end
            first=False
        return tuple(sequence) if problem.is_goal(mask) else None
    # A fast feasible incumbent, not an assumed straight-delivery upper bound.
    mask, position, greedy = problem.full, initial_position, []
    greedy_visited={mask}
    while not problem.is_goal(mask) and not stopped():
        choices = problem.actions(mask)
        if problem.dynamic:
            choices=tuple(a for a in choices if a.kind=='target' and problem.transition(mask,a) not in greedy_visited)
        if not choices:
            break
        action = min(choices, key=lambda a: (action_cost(a, position, objective) / a.removed.bit_count(),
                                            a.source))
        greedy.append(action)
        mask = problem.transition(mask,action)
        greedy_visited.add(mask)
        position = action.end
        report('Finding a complete sequence', root_lb)
    incumbent = tuple(greedy) if problem.is_goal(mask) else None
    best_record = sequence_record(incumbent, initial_position) if incumbent is not None else None
    upper = objective_value(best_record,objective) if best_record is not None else math.inf
    initial_upper = upper
    initial_upper_for_report=upper if math.isfinite(upper) else None
    if incumbent is not None:best_found_seconds=time.monotonic()-started
    if incumbent is not None:incumbent_history.append(dict(seconds=best_found_seconds,cost=upper,origin=incumbent_origin))
    report('Improving sequence / proving bounds',root_lb,upper,incumbent,force=True)
    # Hull-first is a constructive heuristic INSIDE the unrestricted action
    # graph, not a restriction on its proof search. Charge it to the same budget.
    if source_rule=='all' and not stopped() and max_expansions!=0:
        rollout_attempts+=1
        candidate=finish_sequence(problem.full,initial_position,prefer_hull=True)
        if candidate is not None:
            cost=objective_value(sequence_record(candidate,initial_position),objective)
            if cost<upper-1e-9:
                incumbent,upper=candidate,cost
                improvements+=1;rollout_improvements+=1
                incumbent_origin='hull-first constructive rollout'
                best_found_seconds=time.monotonic()-started
                incumbent_history.append(dict(seconds=best_found_seconds,cost=upper,origin=incumbent_origin))
        report('Improving sequence / proving bounds',root_lb,upper,incumbent,force=True)
    # Independent stochastic neighborhood search. A neighbor keeps a legal
    # prefix, then REBUILDS its continuation in the changed material states.
    # We never permute stale trajectories. The incumbent only improves; the
    # annealing chain may accept worse complete solutions to cross barriers.
    if search_mode!='bound' and max_expansions!=0 and not problem.is_goal(problem.full):
        phase_end=(started+time_limit*(.65 if search_mode=='hybrid' else 1.)) if time_limit is not None else math.inf
        current=incumbent
        current_cost=upper
        for iteration in range(effective_iterations):
            if stopped() or time.monotonic()>=phase_end:break
            stochastic_attempts+=1
            # Alternate improvement around the best with genuine uphill chain
            # exploration, rather than letting a long bad chain consume the run.
            if incumbent is not None and iteration%4==0:
                current,current_cost=incumbent,upper
            restart=current is None or iteration%8==0
            if restart:
                restarts+=1;prefix=();avoid=None
            else:
                cut=rng.randrange(len(current)) if current else 0
                prefix=current[:cut] if current else ()
                avoid=problem.action_id(current[cut]) if current else None
            remaining=problem.full;position=initial_position
            for action in prefix:remaining=problem.transition(remaining,action);position=action.end
            candidate=finish_sequence(remaining,position,prefix,randomized=True,avoid_first=avoid,
                                      prefer_hull=(source_rule=='all' and iteration%3!=2))
            if candidate is not None:
                stochastic_completions+=1
                cost=objective_value(sequence_record(candidate,initial_position),objective)
                temperature=max(1e-8,(.08*upper if math.isfinite(upper) else 1.)*(.90**(iteration%32)))
                delta=cost-current_cost
                accept=current is None or delta<=0 or rng.random()<math.exp(-min(745.,delta/temperature))
                if accept:
                    if current is not None and delta>1e-9:worse_moves_accepted+=1
                    current,current_cost=candidate,cost
                if cost<upper-1e-9:
                    incumbent,upper=candidate,cost
                    improvements+=1;stochastic_improvements+=1
                    incumbent_origin='independent simulated annealing'
                    best_found_seconds=time.monotonic()-started
                    incumbent_history.append(dict(seconds=best_found_seconds,cost=upper,origin=incumbent_origin))
            report('Annealing: randomized sequence repair',root_lb,upper,incumbent)
        report('Annealing phase complete',root_lb,upper,incumbent,force=True)
    counter = itertools.count()
    frontier = [(root_lb, next(counter), 0.0, problem.full, initial_position, ())]
    def key(mask, position):
        # Even a pushing-only score depends on rover position when nonzero
        # empty approaches incur a fee. Do not merge those distinct arrivals.
        return (mask, position if objective == 'total' or problem.approach_fee>0 else None)
    arrivals = {key(problem.full, initial_position): 0.0}
    expanded = 0
    reason = None
    while frontier:
        # Discard stale/dominated entries before interpreting the frontier bound.
        f, _, g, mask, position, sequence = frontier[0]
        if g != arrivals.get(key(mask, position)) or f >= upper:
            heapq.heappop(frontier)
            continue
        if search_mode=='annealing':
            reason=stopped() or 'iteration_limit'
            break
        report('Improving sequence / proving bounds', min(upper, f), upper, incumbent, expanded)
        reason = stopped()
        if reason:
            break
        if max_expansions is not None and expanded >= max_expansions:
            reason = 'expansion_limit'
            break
        # Best-first proof search can examine huge numbers of short prefixes
        # without reaching a goal. Periodically complete a prefix to obtain an
        # anytime incumbent. Keep the parent ON the frontier until done so an
        # interrupted rollout cannot lose the unresolved lower bound.
        if expanded%16==0:
            rollout_attempts+=1
            candidate=finish_sequence(mask,position,sequence,prefer_hull=(source_rule=='all' and (expanded//16)%2==0))
            if candidate is not None:
                cost=objective_value(sequence_record(candidate,initial_position),objective)
                if cost<upper-1e-9:
                    incumbent,upper=candidate,cost
                    improvements+=1;rollout_improvements+=1
                    incumbent_origin='completed search-prefix rollout'
                    best_found_seconds=time.monotonic()-started
                    incumbent_history.append(dict(seconds=best_found_seconds,cost=upper,origin=incumbent_origin))
            reason=stopped()
            if reason:break
        # Keep this entry on the frontier until its expansion is complete, so a
        # stop during route construction cannot lose its unresolved lower bound.
        choices = problem.actions(mask)
        reason = stopped()
        if reason:
            break
        heapq.heappop(frontier)
        expanded += 1
        for action in choices:
            remaining = problem.transition(mask,action)
            next_g = g + action_cost(action, position, objective)
            next_sequence = sequence + (action,)
            if problem.is_goal(remaining):
                if next_g < upper:
                    meaningful=not math.isfinite(upper) or upper-next_g>1e-9
                    incumbent, upper = next_sequence, next_g
                    if meaningful:improvements+=1
                    best_found_seconds=time.monotonic()-started
                    incumbent_origin='exact search completion'
                    if meaningful:incumbent_history.append(dict(seconds=best_found_seconds,cost=upper,origin=incumbent_origin))
                continue
            next_key = key(remaining, action.end)
            if next_g >= upper or next_g >= arrivals.get(next_key, math.inf):
                continue
            bound = next_g + problem.lower_bound(remaining, action.end, objective)
            if bound >= upper:
                continue
            arrivals[next_key] = next_g
            heapq.heappush(frontier, (bound, next(counter), next_g, remaining, action.end, next_sequence))
    if not frontier:
        status = 'optimal' if incumbent is not None else 'infeasible'
        lower = upper
    else:
        status = reason
        lower = min(upper, frontier[0][0])
    result = dict(schema_version=4 if problem.push_fee or problem.approach_fee else 3 if spill else 2 if route_mode=='target_highway' else 1, status=status, objective=objective,
                  route_mode=route_mode,spillage_enabled=spill,distance_scale=problem.distance_scale,
                  action_penalties=penalty_settings(config),
                  cost_measure='distance plus setup penalties' if problem.push_fee or problem.approach_fee else 'distance',
                  penalty_bound_note='At least one pushing setup fee is required if material remains; approach setup fees are optimistically zero in the geometric relaxation.',
                  search_mode=search_mode,random_seed=random_seed,stochastic_iterations=stochastic_iterations,
                  effective_stochastic_iteration_limit=effective_iterations,
                  stochastic_attempts=stochastic_attempts,stochastic_completions=stochastic_completions,
                  stochastic_improvements=stochastic_improvements,worse_moves_accepted=worse_moves_accepted,restarts=restarts,
                  incumbent_history=incumbent_history,
                  bound_source='geometric root relaxation' if search_mode=='annealing' else 'branch-and-bound frontier',
                  optimality_proven=status=='optimal',
                  stochastic_policy=dict(phase_fraction={'hybrid':.65,'annealing':1.,'bound':0.}[search_mode],
                                         repair_random_probability=.05,restart_interval=8,
                                         intensification_interval=4,hull_guided_proposal_fraction=2/3,
                                         uniform_exploration_probability=.1,
                                         reheat_interval=32,cooling=.90,temperature_cost_fraction=.08),
                  repair_step_limit=max(16,4*len(problem.piles),4*problem.total_objects if spill else 0) if problem.dynamic else None,
                  source_rule=source_rule,
                  pickup_mode=problem.config.get('pickup_mode','waypoints'),
                  initial_position=initial_position, config=copy.deepcopy(config),
                  search_limits=dict(seconds=time_limit, max_expansions=max_expansions),
                  initial_lower_bound=root_lb,
                  initial_upper_bound=initial_upper if math.isfinite(initial_upper) else None,
                  incumbent_improvements=improvements,best_found_seconds=best_found_seconds,
                  incumbent_origin=incumbent_origin,rollout_attempts=rollout_attempts,
                  rollout_improvements=rollout_improvements,
                  lower_bound=lower if math.isfinite(lower) else None,
                  upper_bound=upper if math.isfinite(upper) else None,
                  best=sequence_record(incumbent, initial_position,problem) if incumbent is not None else None,
                  expanded_states=expanded, target_builds=problem.target_builds,
                  cached_material_states=len(problem.cache), elapsed_seconds=time.monotonic() - started,
                  scope=('best sequence of planner-selected '+('target and highway' if route_mode=='target_highway' else 'target')+' routes with modeled spillage' if spill else
                         'best sequence of planner-selected target and highway routes; dynamic heat; no spillage' if route_mode=='target_highway'
                         else 'best sequence of planner-selected target routes; no spillage or staging'),
                  distance_units='map units; cell centers; complete waypoint polylines' if 'world_size' in config else 'grid units; cell centers; complete waypoint polylines',
                  route_update=('fresh target routes with spillage per unseen full material distribution' if spill and route_mode=='target' else
                                'fresh target routes, velocity, heatmap and highway routes per unseen full material distribution' if route_mode=='target_highway'
                                else 'fresh target-only build once per unseen remaining-pile subset'),
                  lower_bound_note=('Spillage uses a conservative one-grid-step lower bound; deposit predictions do not justify the no-spillage geometric bound.' if spill else
                                    'Whole-cell intermediate deposits: pushing-only lower bound is one mandatory grid step; total-travel bound is the region MST.'
                                    if route_mode=='target_highway' and problem.cell_contact else 'Geometric region/center relaxation.'),
                  numeric_precision='Python double precision; bounds subject to floating-point roundoff')
    result.update(gap_metrics(lower,upper))
    if progress is not None:
        progress(result)
    return result


def comparison_route_mode(method,route_mode='target',compare_wide=False):
    """The Tom-like narrow baseline never includes highway/staging actions."""
    if route_mode not in ('target','target_highway'):raise ValueError('Unknown analysis route mode')
    if method not in ('narrow_scope','narrow_hull','wide_scope','wide_hull','wide_target','wide_target_hull'):
        raise ValueError('Unknown comparison method')
    return 'target' if method.startswith(('narrow','wide_target')) else 'target_highway' if compare_wide else route_mode


def comparison_configs(config, wide_angle=45.0, narrow_angle=3.0,include_hull=False,*,respect_scene_settings=False,route_mode='target',compare_wide=False):
    """Build paired arms; the UI wide arm follows the scene when requested.

    Legacy explicit-angle comparisons remain available for frozen experiments.
    The narrow arm is a fixed target-only comparison, not full Tom equivalence.
    """
    if not math.isfinite(wide_angle) or not 0 < wide_angle <= 180:
        raise ValueError('wide_angle must be in (0, 180].')
    if not math.isfinite(narrow_angle) or not 0 <= narrow_angle <= 5:
        raise ValueError('narrow_angle must be in [0, 5].')
    result = {}
    for name, angle in [('narrow_scope', narrow_angle), ('wide_scope', wide_angle)]:
        method = copy.deepcopy(config)
        method.setdefault('pickup_mode','cell_intersections')
        method.setdefault('spillage', {}).setdefault('enabled',False)
        if not respect_scene_settings or name=='narrow_scope':
            method.setdefault('planner', {}).update(target_visibility_mode='fixed',
                                                     target_angle_tolerance=angle)
            if comparison_route_mode(name,route_mode,compare_wide)=='target_highway':
                method['planner'].update(highway_visibility_mode='fixed',highway_angle_tolerance=angle)
        result[name] = method
    if compare_wide:result={'narrow_scope':result['narrow_scope'],'wide_target':copy.deepcopy(result['wide_scope']),'wide_scope':result['wide_scope']}
    if include_hull:
        expanded={}
        for name,method in result.items():
            expanded[name]=method;expanded[name.replace('_scope','')+'_hull']=copy.deepcopy(method)
        result=expanded
    return result


def provenance():
    paths = ['thesis/scripts/sequence_analysis.py', 'thesis/scripts/seminar_scenario.py',
             'thesis/scripts/analysis_job.py', 'thesis/scripts/interactive_scenario.py',
             'thesis/scripts/sequence_replay.py',
             'thesis/scripts/sequence_material.py',
             'thesis/scripts/sequence_cost.py',
             'thesis/scripts/scene_geometry.py','Hybrid Orchestrator/target_zones.py',
             'Hybrid Orchestrator/scenario_configs.py','Hybrid Orchestrator/pebble_profiles.py',
             'thesis/scripts/source_hull.py',
             'Hybrid Orchestrator/env.py', 'Hybrid Orchestrator/search.py',
             'Hybrid Orchestrator/cell.py', 'Hybrid Orchestrator/spillage_model.py']
    paths.append('Hybrid Orchestrator/pickup_geometry.py')
    return {p: hashlib.sha256((ROOT / p).read_bytes()).hexdigest() for p in paths}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scenario', type=Path, required=True)
    parser.add_argument('--start', type=float, nargs=2, required=True, metavar=('X', 'Y'))
    parser.add_argument('--wide-angle', type=float, default=45.0)
    parser.add_argument('--narrow-angle', type=float, default=3.0)
    parser.add_argument('--compare-hull',action='store_true')
    parser.add_argument('--compare-wide',action='store_true',help='Independently compare wide target-only and target+highway variants')
    parser.add_argument('--share-hull-solutions',action='store_true',help='Explicit optional sharing; OFF for independent comparison')
    parser.add_argument('--search-mode',choices=['hybrid','bound','annealing'],default='hybrid')
    parser.add_argument('--routes',choices=['target','target_highway'],default='target',help='Wide-arm actions; the narrow comparison always uses target routes only')
    parser.add_argument('--seed',type=int,default=0)
    parser.add_argument('--stochastic-iterations',type=int,default=256)
    parser.add_argument('--objective', choices=['total', 'pushing'], default='total')
    parser.add_argument('--seconds', type=float, default=30.0, help='Time limit per method')
    parser.add_argument('--max-expansions', type=int, default=10000)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        parser.error('Output already exists; choose a new path to preserve results.')
    config = json.loads(args.scenario.read_text(encoding='utf-8'))
    # CLI is a separate process. Do not use process-global stdout redirection in
    # a future UI thread; integrate via a worker process instead.
    import contextlib
    import os
    with open(os.devnull, 'w') as quiet, contextlib.redirect_stdout(quiet):
        results = {name: solve(method, args.start, objective=args.objective,
                               time_limit=args.seconds, max_expansions=args.max_expansions,
                               source_rule='hull' if name.endswith('_hull') else 'all',
                               search_mode=args.search_mode,random_seed=args.seed,stochastic_iterations=args.stochastic_iterations,
                               route_mode=comparison_route_mode(name,args.routes,args.compare_wide))
                   for name, method in comparison_configs(config, args.wide_angle,args.narrow_angle,args.compare_hull,route_mode=args.routes,compare_wide=args.compare_wide).items()}
        independent=copy.deepcopy(results)
        transfers=[]
        if args.compare_hull and args.share_hull_solutions:
            for name,donor in [('narrow_scope','narrow_hull'),('wide_scope','wide_hull')]:
                transfers.append(dict(receiver=name,donor=donor,**share_hull_solution(results[name],results[donor])))
            if args.compare_wide:
                transfers.append(dict(receiver='wide_target',donor='wide_target_hull',**share_hull_solution(results['wide_target'],results['wide_target_hull'])))
    payload = dict(source_sha256=provenance(), original_scene=config, methods=results,
                   independent_methods=independent,shared_incumbents=transfers,
                   sharing_enabled=args.share_hull_solutions,
                   comparison_policy='independent searches' if not args.share_hull_solutions else 'explicit validated hull-to-all sharing')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('x', encoding='utf-8') as handle:
        json.dump(payload, handle, indent=2, allow_nan=False)
    for name, result in results.items():
        print(name, result['status'], 'bounds:', result['lower_bound'], result['upper_bound'])
    print('Saved', args.output)


if __name__ == '__main__':
    main()
