"""Distance-cap feasibility, planner wiring and saved-state compatibility."""
import contextlib
import io
import math
import unittest
from unittest.mock import patch

from seminar_scenario import build
from search import a_star_search_highway
from test_analysis_ui import scene


class Node:
    def __init__(self,x,y,amount):self.x=x;self.y=y;self.num_objects=amount


class Graph:
    def __init__(self,edges):self.edges=edges
    def highway_visibility_angle(self,*args):return 60
    def calculate_highway_visibility(self,node,target,angle_tolerance=None):
        children=self.edges.get(node,[])
        return ([{'cell':child} for child in children],
                {(child.x,child.y):math.hypot(child.x-node.x,child.y-node.y) for child in children})


class HighwayLengthTests(unittest.TestCase):
    def test_cap_rejects_long_collection_detour_but_retains_direct_connector(self):
        start,side,anchor=Node(0,0,1),Node(0,3,5),Node(4,0,0)
        graph=Graph({start:[side,anchor],side:[anchor]})
        unlimited=a_star_search_highway(start,anchor,env=graph)
        self.assertEqual(unlimited[0]['objects'],6)
        self.assertAlmostEqual(unlimited[0]['distance'],8)
        for factor in [1.,1.5,2.]:
            routes=a_star_search_highway(start,anchor,max_path_length_factor=factor,env=graph)
            self.assertTrue(routes)
            for route in routes:
                self.assertIs(route['path'][-1],anchor)
                self.assertLessEqual(route['distance'],factor*4+1e-9)
            self.assertEqual(routes[0]['objects'],6 if factor==2 else 1)

    def test_dead_end_is_not_a_completed_connector(self):
        start,side,anchor=Node(0,0,1),Node(0,3,5),Node(4,0,0)
        self.assertEqual(a_star_search_highway(start,anchor,env=Graph({start:[side]})),[])
        self.assertEqual(a_star_search_highway(start,anchor,max_path_length_factor=1,env=Graph({start:[side]})),[])

    def test_factor_one_allows_collinear_pickups_despite_roundoff(self):
        start,side,anchor=Node(0,0,1),Node(1,1,5),Node(3,3,0)
        graph=Graph({start:[side,anchor],side:[anchor]})
        routes=a_star_search_highway(start,anchor,max_path_length_factor=1,env=graph)
        self.assertEqual(routes[0]['objects'],6)
        self.assertAlmostEqual(routes[0]['distance'],math.sqrt(18))

    def test_planner_forwards_independent_cap_and_restores_it(self):
        config=scene();config['planner'].update(highway_max_path_length_factor=1.5,highway_threshold_ratio=1.01)
        with contextlib.redirect_stdout(io.StringIO()),patch('env.a_star_search_highway',wraps=a_star_search_highway) as search:
            env=build(config)
        self.assertTrue(search.called)
        self.assertTrue(all(c.kwargs['max_path_length_factor']==1.5 for c in search.call_args_list))
        self.assertEqual(env.max_path_length_factor,2.5)
        for cell in env.cells_with_objects:
            if not cell.best_path_highway:continue
            route=cell.best_path_highway;anchor=cell.chosen_highway_target
            self.assertIs(route[-1],anchor)
            length=sum(math.hypot(a.x-b.x,a.y-b.y) for a,b in zip(route,route[1:]))
            self.assertLessEqual(length,1.5*math.hypot(cell.x-anchor.x,cell.y-anchor.y)+1e-9)
        state=env.get_state();env.highway_max_path_length_factor=None;env.set_state(state)
        self.assertEqual(env.highway_max_path_length_factor,1.5)
        state.pop('highway_max_path_length_factor');env.set_state(state)
        self.assertIsNone(env.highway_max_path_length_factor)

    def test_invalid_factors_are_rejected(self):
        for factor in [0,-1,.5,math.nan,math.inf]:
            config=scene();config['planner']['highway_max_path_length_factor']=factor
            with self.assertRaises(ValueError),contextlib.redirect_stdout(io.StringIO()):build(config)

    def test_default_is_125_and_explicit_saved_values_are_preserved(self):
        for supplied,expected in [('missing',1.25),(None,None),(1.75,1.75)]:
            config=scene()
            if supplied!='missing':config['planner']['highway_max_path_length_factor']=supplied
            with contextlib.redirect_stdout(io.StringIO()):env=build(config)
            self.assertEqual(env.highway_max_path_length_factor,expected)
            self.assertEqual(env.get_state()['highway_max_path_length_factor'],expected)


if __name__=='__main__':unittest.main()
