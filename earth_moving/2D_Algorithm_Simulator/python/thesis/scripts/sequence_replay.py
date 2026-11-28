"""Cheap, read-only replay of a saved complete sequence; never calls a planner."""
import copy
import math
from shapely.geometry import Point
from source_hull import source_hull
from seminar_scenario import ROOT  # Sets the authoritative planner import path, without running it.
from pickup_geometry import contacted_cells
from sequence_material import heat_values
from scene_geometry import target_polygon,cell_size
from sequence_cost import enabled_fees,penalty_components,has_approach


class SequenceReplay:
    def __init__(self,request,method,result):
        if result.get('best') is None:
            raise ValueError('No complete sequence is available to replay yet.')
        self.request=copy.deepcopy(request)
        self.method=method
        self.result=copy.deepcopy(result)
        self.pickup_mode=result.get('pickup_mode',request['config'].get('pickup_mode','waypoints'))
        self.steps=self.result['best']['steps']
        self.index=0
        self.hull_cache={}
        self.heat_cache={}
        target=self.request['config']['target']
        self.target=target_polygon(self.request['config'])
        self.distance_scale=cell_size(self.request['config'])
        push_fee,approach_fee=enabled_fees(self.result.get('config',self.request['config']))
        size=self.request['config']['grid_size']
        self.target_cells=frozenset((x,y) for x in range(size) for y in range(size)
                                   if self.target.contains(Point(x+.5,y+.5)))
        counts={(x,y):n for x,y,n in self.request['config']['material'] if n}
        self.total_objects=sum(counts.values())
        position=tuple(request['start'])
        pushing=repositioning=target_pushing=highway_pushing=0.0
        push_penalties=approach_penalties=0.;approach_actions=0
        def costs():
            penalties=push_penalties+approach_penalties
            return dict(push_penalties=push_penalties,approach_penalties=approach_penalties,penalties=penalties,
                        total_score=pushing+repositioning+penalties,pushing_score=pushing+penalties)
        self.frames=[dict(phase='initial',step=None,material=counts.copy(),position=position,
                          pushing=0.0,repositioning=0.0,collected=0,target_pushing=0.,highway_pushing=0.,heat_index=0,**costs())]
        for i,step in enumerate(self.steps):
            route=[tuple(p) for p in step['route_cells']]
            start=tuple(v+.5 for v in route[0])
            end=tuple(v+.5 for v in route[-1])
            approach=math.dist(position,start)*self.distance_scale
            push=sum(math.dist(a,b) for a,b in zip(route,route[1:]))*self.distance_scale
            pushing_fee,empty_fee=penalty_components(approach,push_fee,approach_fee)
            for name,value in [('push_penalty',pushing_fee),('approach_penalty',empty_fee),('penalty',pushing_fee+empty_fee),
                               ('total_score',push+approach+pushing_fee+empty_fee),('pushing_score',push+pushing_fee+empty_fee)]:
                if name in step and not math.isclose(step[name],value,abs_tol=1e-8):
                    raise ValueError('Saved setup penalties or score do not match settings')
            if not math.isclose(approach,step['repositioning'],abs_tol=1e-8) or not math.isclose(push,step['pushing'],abs_tol=1e-8):
                raise ValueError('Saved sequence distances do not match its geometry.')
            repositioning+=approach
            approach_penalties+=empty_fee;approach_actions+=int(has_approach(approach))
            self.frames.append(dict(phase='approach',step=i,material=counts.copy(),position=start,
                                    pushing=pushing,repositioning=repositioning,collected=0,
                                    target_pushing=target_pushing,highway_pushing=highway_pushing,heat_index=i,**costs()))
            candidates=[p for p in counts if p not in self.target_cells]
            if self.pickup_mode=='cell_intersections':
                pickups=contacted_cells(route,candidates)
            else:pickups=tuple(p for p in route if p in candidates)
            if 'collected_cells' in step and set(map(tuple,step['collected_cells']))!=set(p for p in pickups if counts.get(p,0)):
                raise ValueError('Saved pickup cells disagree with replay geometry.')
            delivers=route[-1] in self.target_cells
            if step.get('action_type','target') not in ('target','highway') or (step.get('action_type','target')=='target' and not delivers):
                raise ValueError('Saved action type or target endpoint is invalid.')
            endpoint_pile=counts.get(route[-1],0) if not delivers else 0
            collected=sum(counts.pop(point,0) for point in pickups)
            deposits=step.get('deposits') or [(route[-1][0],route[-1][1],collected)]
            if sum(n for x,y,n in deposits)!=collected or any(n<0 or int(n)!=n or not 0<=x<size or not 0<=y<size for x,y,n in deposits):
                raise ValueError('Saved spill deposits do not conserve material')
            delivered=sum(n for x,y,n in deposits if (x,y) in self.target_cells)
            if delivered!=step['objects_delivered'] or step.get('objects_collected',collected)!=collected:
                raise ValueError('Saved sequence pickups do not match its material snapshot.')
            if step.get('delivers',delivers)!=delivers or step.get('merged_objects',endpoint_pile)!=endpoint_pile:
                raise ValueError('Saved highway merge/delivery does not match replay.')
            if step.get('objects_transferred',collected-endpoint_pile)!=collected-endpoint_pile:
                raise ValueError('Saved highway transfer amount does not match replay.')
            for x,y,n in deposits:counts[(x,y)]=counts.get((x,y),0)+n
            if sum(counts.values())!=self.total_objects:
                raise ValueError('Replay material conservation failed.')
            pushing+=push
            push_penalties+=pushing_fee
            if step.get('action_type','target')=='highway':highway_pushing+=push
            else:target_pushing+=push
            self.frames.append(dict(phase='push',step=i,material=counts.copy(),position=end,
                                    pushing=pushing,repositioning=repositioning,collected=collected,
                                    delivered=delivered,spill_cells=tuple((x,y) for x,y,n in deposits if (x,y)!=route[-1]),
                                    target_pushing=target_pushing,highway_pushing=highway_pushing,heat_index=i+1,**costs()))
            position=end
        if self.remaining_at(self.frames[-1])!=0:raise ValueError('Saved sequence leaves undelivered material.')
        best=self.result['best']
        for name,value in [('pushing',pushing),('repositioning',repositioning),('total',pushing+repositioning),
                           ('target_pushing',target_pushing),('highway_pushing',highway_pushing),
                           ('approach_actions',approach_actions),*costs().items()]:
            if name in best and not math.isclose(best[name],value,abs_tol=1e-8):
                raise ValueError('Saved cumulative distance does not match replay.')

    @property
    def frame(self):return self.frames[self.index]

    def move(self,amount):
        self.index=max(0,min(len(self.frames)-1,self.index+amount))

    def remaining(self):
        return self.remaining_at(self.frame)

    def remaining_at(self,frame):
        return sum(n for (x,y),n in frame['material'].items()
                   if (x,y) not in self.target_cells)

    def heat(self):
        snapshots=self.result['best'].get('heatmaps')
        if snapshots is None:return None
        if len(snapshots)!=len(self.steps)+1:raise ValueError('Invalid replay heatmap count.')
        i=self.frame['heat_index']
        if i not in self.heat_cache:
            material=[(x,y,n) for (x,y),n in self.frame['material'].items()]
            self.heat_cache[i]=heat_values(snapshots[i],self.request['config']['grid_size'],material)
        return self.heat_cache[i]

    def approach(self,index):
        start=self.request['start'] if index==0 else self.steps[index-1]['end']
        return (tuple(start),tuple(self.steps[index]['start']))

    def hull(self):
        if self.index not in self.hull_cache:
            material=[[x,y,n] for (x,y),n in self.frame['material'].items()]
            self.hull_cache[self.index]=source_hull(self.request['config'],material)
        return self.hull_cache[self.index]
