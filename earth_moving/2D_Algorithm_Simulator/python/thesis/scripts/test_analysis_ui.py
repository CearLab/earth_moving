"""Real child-process integration checks for the on-demand analysis controls."""
import contextlib
import copy
import io
import json
import os
import subprocess
import sys
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch

os.environ.setdefault('SDL_VIDEODRIVER','dummy')
os.environ.setdefault('SDL_AUDIODRIVER','dummy')
import pygame
import interactive_scenario as ui
from analysis_job import AnalysisJob,atomic_json


def scene():
    return dict(grid_size=9,target=dict(center=[4.5,7.5],radius=.7),
                pickup_mode='cell_intersections',
                material=[[1,1,2],[4,1,1],[4,4,3],[7,2,1]],
                planner=dict(target_angle_tolerance=45,max_path_length_factor=2.5),
                analysis_settings=dict(routes='target'),
                spillage=dict(enabled=False))


class AnalysisUITests(unittest.TestCase):
    def setUp(self):
        self.quiet=contextlib.redirect_stdout(io.StringIO());self.quiet.__enter__()
        self.folder=tempfile.TemporaryDirectory(prefix='analysis_ui_test_')
        self.previous_out=ui.OUT;ui.OUT=Path(self.folder.name)
        self.editor=ui.Editor(scene())
        self.editor.future.result(timeout=10);self.editor.collect()

    def tearDown(self):
        if self.editor.analysis:self.editor.analysis.close()
        self.editor.pool.shutdown(wait=True);pygame.quit()
        ui.OUT=self.previous_out;self.folder.cleanup();self.quiet.__exit__(None,None,None)

    def click(self,key):
        self.editor.draw()
        rect=next(rect for rect,k,_ in self.editor.buttons if k==key)
        self.editor.event(pygame.event.Event(pygame.MOUSEBUTTONDOWN,button=1,pos=rect.center))

    def pump(self,condition,timeout=20):
        until=time.monotonic()+timeout
        frames=0
        while not condition():
            self.assertLess(time.monotonic(),until,'Child process did not finish')
            self.editor.collect()
            for event in pygame.event.get():self.editor.event(event)
            self.editor.draw();frames+=1
            time.sleep(.01)
        return frames

    def test_no_automatic_analysis_and_editable_start(self):
        self.assertEqual(self.editor.env.highway_max_path_length_factor,1.25)
        self.assertEqual(self.editor.PARAMETERS['highway_max_path_length_factor'][1],1.25)
        self.click('analysis_page')
        self.assertIsNone(self.editor.analysis)
        self.click('analysis_budget');self.click('analysis_objective')
        self.click('analysis_search_mode');self.click('analysis_seed')
        self.assertEqual(self.editor.analysis_search_mode,'annealing')
        self.assertEqual(self.editor.analysis_seed,1)
        self.assertFalse(self.editor.analysis_request()['share_incumbents'])
        self.click('analysis_start')
        self.editor.event(pygame.event.Event(pygame.MOUSEBUTTONDOWN,button=1,pos=(200,200)))
        self.assertEqual(self.editor.analysis_start,(2.5,2.5))
        self.assertIsNone(self.editor.analysis)
        self.click('analysis_page')
        self.editor.edit_count((0,0),1)
        self.editor.future.result(timeout=10);self.editor.collect()
        self.assertIsNone(self.editor.analysis)
        self.editor.save()
        saved_start=self.editor.analysis_start
        self.editor.analysis_start=(.5,.5)
        self.editor.command('load')
        self.editor.future.result(timeout=10);self.editor.collect()
        self.assertEqual(self.editor.analysis_start,saved_start)
        self.assertIsNone(self.editor.analysis)

    def test_real_worker_progress_results_and_saved_snapshot(self):
        self.click('analysis_page');self.click('analyze')
        job=self.editor.analysis
        self.assertNotEqual(job.process.pid,os.getpid())
        self.assertIsNone(self.editor.future)
        self.assertGreater(self.pump(lambda:job.done),0)
        self.assertFalse(self.editor.analysis_outdated())
        for method in job.payload['methods'].values():
            self.assertEqual(method['status'],'optimal')
            self.assertAlmostEqual(method['lower_bound'],method['upper_bound'])
            best=method['best']
            self.assertAlmostEqual(best['total'],best['pushing']+best['repositioning'])
        self.click('save_analysis')
        saved=json.loads(next(ui.OUT.glob('analysis_*.json')).read_text())
        self.assertEqual(saved['request']['config'],scene())
        self.assertFalse(saved['outdated_for_current_scene'])
        self.click('analysis_angle_up')
        self.assertTrue(self.editor.analysis_outdated())
        self.editor.future.result(timeout=10);self.editor.collect()
        self.click('analysis_narrow_up')
        self.assertTrue(self.editor.analysis_outdated())
        self.assertEqual(job.request['narrow_angle'],3)

    def test_shared_parameters_dynamic_worker_and_scene_round_trip(self):
        self.click('analysis_page');self.click('analysis_parameters')
        self.click('param:highway_max_path_length_factor:-1')
        self.editor.future.result(timeout=10);self.editor.collect()
        self.assertEqual(self.editor.config['planner']['highway_max_path_length_factor'],1)
        self.click('param:highway_max_path_length_factor:1')
        self.editor.future.result(timeout=10);self.editor.collect()
        self.click('param:target_angle_tolerance:1')
        self.editor.future.result(timeout=10);self.editor.collect()
        self.assertEqual(self.editor.analysis_angle,50)
        self.click('dynamic');self.editor.future.result(timeout=10);self.editor.collect()
        self.assertIsNone(self.editor.analysis)
        self.click('analyze');self.pump(lambda:self.editor.analysis.done)
        job=self.editor.analysis
        self.assertTrue(job.request['respect_scene_settings'])
        wide=job.payload['methods']['wide_scope']['config']['planner']
        narrow=job.payload['methods']['narrow_scope']['config']['planner']
        self.assertEqual(wide,self.editor.config['planner'])
        self.assertEqual(wide['target_visibility_mode'],'dynamic')
        self.assertEqual(narrow['target_visibility_mode'],'fixed')
        self.assertEqual(narrow['target_angle_tolerance'],3)
        self.assertEqual(wide['highway_max_path_length_factor'],1.25)
        self.editor.save()
        self.editor.command('param:highway_max_path_length_factor:-1')
        self.editor.future.result(timeout=10);self.editor.collect()
        self.assertTrue(self.editor.analysis_outdated())
        self.assertEqual(job.request['config']['planner']['highway_max_path_length_factor'],1.25)
        self.editor.command('load');self.editor.future.result(timeout=10);self.editor.collect()
        self.assertEqual(self.editor.config['planner']['highway_max_path_length_factor'],1.25)
        self.assertEqual(self.editor.config['planner']['target_visibility_mode'],'dynamic')
        self.assertFalse(self.editor.analysis_outdated())

    def test_spillage_is_explicitly_blocked_not_silently_overridden(self):
        self.click('analysis_page');self.click('analysis_parameters');self.click('spill')
        self.editor.future.result(timeout=10);self.editor.collect()
        self.click('analyze')
        self.assertIsNone(self.editor.analysis)
        self.assertIn('Spillage is ON',self.editor.analysis_error)
        self.assertTrue(self.editor.config['spillage']['enabled'])
        self.assertEqual(self.editor.page,'analysis')

    def test_scene_parameter_edits_and_unlimited_toggle_reflect_in_analysis(self):
        self.click('page');self.click('param:target_angle_tolerance:-1')
        self.editor.future.result(timeout=10);self.editor.collect()
        self.assertEqual(self.editor.analysis_request()['wide_angle'],40)
        self.click('param:highway_max_path_length_factor:-1')
        self.editor.future.result(timeout=10);self.editor.collect()
        self.click('param:highway_max_path_length_factor:-1')
        self.editor.future.result(timeout=10);self.editor.collect()
        self.assertIsNone(self.editor.config['planner']['highway_max_path_length_factor'])
        self.click('page');self.click('analysis_page');self.click('analysis_parameters')
        self.click('parameter_group')
        self.click('param:own_path_heat_weight:1')
        self.editor.future.result(timeout=10);self.editor.collect()
        self.assertAlmostEqual(self.editor.analysis_request()['config']['planner']['own_path_heat_weight'],.1)
        self.assertIsNone(self.editor.analysis)

    def test_highway_worker_replay_and_mode_snapshot(self):
        from test_highway_analysis import fixture
        self.editor.submit(fixture());self.editor.future.result(timeout=10);self.editor.collect()
        self.click('analysis_page');self.click('analysis_routes')
        self.assertEqual(self.editor.analysis_routes,'target_highway')
        self.assertIsNone(self.editor.analysis)
        self.click('analysis_hull_compare');self.click('analyze')
        request=copy.deepcopy(self.editor.analysis.request)
        self.pump(lambda:self.editor.analysis.done)
        self.assertEqual(self.editor.analysis.payload['status'],'complete',self.editor.analysis.payload)
        for name,result in self.editor.analysis.payload['methods'].items():
            expected='target' if name.startswith('narrow') else 'target_highway'
            self.assertEqual(result['route_mode'],expected)
            self.assertEqual(self.editor.analysis.payload['route_modes'][name],expected)
            self.assertIsNotNone(result['best'])
            if name.startswith('narrow'):
                self.assertEqual(result['best']['highway_actions'],0)
                self.assertTrue(all(s['action_type']=='target' and s['delivers'] for s in result['best']['steps']))
            else:self.assertGreater(result['best']['highway_actions'],0)
            if self.editor.analysis_view_hull!=name.endswith('_hull'):self.click('analysis_source_view')
            self.click('replay_method:'+name)
            replay=self.editor.replay
            while replay.index<len(replay.frames)-1:
                if name.startswith('wide'):self.assertIsNotNone(replay.heat())
                else:self.assertIsNone(replay.heat())
                if result['source_rule']=='hull' and replay.frame['phase'] in ['initial','push']:
                    next_step=0 if replay.frame['step'] is None else replay.frame['step']+1
                    if next_step<len(replay.steps):
                        self.assertIn(tuple(replay.steps[next_step]['source_cell']),replay.hull()[1])
                self.click('replay_next')
            self.assertEqual(replay.remaining(),0)
            self.click('replay_heat');self.assertFalse(self.editor.replay_heat)
            self.click('replay_heat')
            self.click('analysis_page')
        self.click('analysis_routes')
        self.assertTrue(self.editor.analysis_outdated())
        self.assertEqual(self.editor.analysis.request,request)
        self.editor.command('save')
        self.editor.command('load');self.editor.future.result(timeout=10);self.editor.collect()
        self.assertEqual(self.editor.analysis_routes,'target')

    def test_cancel_highway_worker_and_change_parameters_without_autostart(self):
        self.editor.analysis_routes='target_highway'
        self.click('analysis_page');self.click('analyze')
        job=self.editor.analysis
        self.click('analysis_parameters');self.click('param:highway_max_path_length_factor:1')
        self.editor.future.result(timeout=10);self.editor.collect()
        self.assertTrue(self.editor.analysis_outdated())
        self.assertIs(self.editor.analysis,job)
        self.editor.command('cancel_analysis');self.pump(lambda:job.done,timeout=5)
        self.assertEqual(job.payload['status'],'cancelled')
        self.assertNotIn('highway_max_path_length_factor',job.request['config']['planner'])

    def test_edit_while_worker_runs_does_not_mutate_snapshot(self):
        self.click('analysis_page');self.click('analyze')
        job=self.editor.analysis;request=copy.deepcopy(job.request)
        self.click('analysis_page')
        self.editor.edit_count((0,0),1)
        self.assertIsNotNone(self.editor.future)
        self.assertTrue(self.editor.analysis_outdated())
        self.editor.future.result(timeout=10);self.editor.collect()
        self.assertEqual(job.request,request)
        self.assertNotEqual(self.editor.config,job.request['config'])
        self.assertTrue(self.editor.analysis_outdated())
        self.editor.command('cancel_analysis')
        self.pump(lambda:job.done,timeout=5)

    def test_cancel_and_restart_without_blocking(self):
        self.click('analysis_page');self.click('analyze')
        job=self.editor.analysis
        before=time.monotonic();self.click('cancel_analysis')
        self.assertLess(time.monotonic()-before,.5)
        self.pump(lambda:job.done,timeout=5)
        self.assertEqual(job.payload['status'],'cancelled')
        for method in job.payload['methods'].values():
            self.assertEqual(method['status'],'cancelled')
        self.click('analyze')
        self.assertIsNot(self.editor.analysis,job)
        self.pump(lambda:self.editor.analysis.done)
        self.assertEqual(self.editor.analysis.payload['status'],'complete',self.editor.analysis.payload)

    def test_force_stop_keeps_last_safe_bounds(self):
        # Controlled owned child that cannot honor the cancellation file. This
        # exercises the fallback for a non-preemptible planner call without
        # launching an expensive scene search.
        real_popen=subprocess.Popen
        def unresponsive_worker(command,**kwargs):
            return real_popen([sys.executable,'-c','import time; time.sleep(30)'],**kwargs)
        with patch('analysis_job.subprocess.Popen',side_effect=unresponsive_worker):
            job=AnalysisJob(self.editor.analysis_request())
        self.editor.analysis=job
        atomic_json(job.path/'progress.json',dict(status='running',methods={
            'narrow_scope':dict(status='optimal',lower_bound=10.,upper_bound=10.),
            'wide_scope':dict(status='running',lower_bound=8.,upper_bound=12.)}))
        job.poll();job.cancel();job.cancel_at-=2
        self.pump(lambda:job.done,timeout=5)
        self.assertEqual(job.payload['status'],'cancelled')
        self.assertEqual(job.payload['methods']['narrow_scope']['status'],'optimal')
        other=job.payload['methods']['wide_scope']
        self.assertEqual(other['status'],'cancelled')
        self.assertEqual((other['lower_bound'],other['upper_bound']),(8.,12.))

    def test_replay_controls_are_read_only_and_work_for_both_methods(self):
        self.click('analysis_page');self.click('analyze')
        self.pump(lambda:self.editor.analysis.done)
        original_config=copy.deepcopy(self.editor.config)
        original_material=ui.material(self.editor.env)
        for name in ['narrow_scope','wide_scope']:
            self.click('replay_method:'+name)
            self.assertEqual(self.editor.page,'replay')
            self.click('replay_next');self.assertEqual(self.editor.replay.frame['phase'],'approach')
            self.editor.event(pygame.event.Event(pygame.KEYDOWN,key=pygame.K_RIGHT))
            self.assertEqual(self.editor.replay.frame['phase'],'push')
            self.click('replay_all');self.editor.draw()
            self.click('replay_last');self.assertEqual(self.editor.replay.remaining(),0)
            self.click('replay_first');self.assertEqual(self.editor.replay.index,0)
            self.click('replay_play');self.assertTrue(self.editor.replay_playing)
            self.editor.replay_next_tick=0;self.editor.collect()
            self.assertEqual(self.editor.replay.index,1)
            self.click('replay_play');self.assertFalse(self.editor.replay_playing)
            self.editor.event(pygame.event.Event(pygame.KEYDOWN,key=pygame.K_RETURN))
            self.editor.event(pygame.event.Event(pygame.MOUSEBUTTONDOWN,button=3,pos=(100,100)))
            self.assertIsNone(self.editor.future)
            self.assertEqual(self.editor.config,original_config)
            self.assertEqual(ui.material(self.editor.env),original_material)
            self.click('replay_refresh');self.assertEqual(self.editor.replay.index,0)
            self.click('analysis_page')
            self.assertEqual(self.editor.page,'analysis')

    def test_optional_hull_comparison_is_explicit_and_replayable(self):
        self.click('analysis_page');self.click('analysis_hull_compare')
        self.assertTrue(self.editor.analysis_compare_hull)
        self.assertIsNone(self.editor.analysis)
        self.click('analyze');self.pump(lambda:self.editor.analysis.done)
        methods=self.editor.analysis.payload['methods']
        self.assertEqual(list(methods),['narrow_scope','narrow_hull','wide_scope','wide_hull'])
        self.assertEqual(methods['narrow_hull']['source_rule'],'hull')
        self.assertEqual(methods['narrow_scope']['source_rule'],'all')
        self.assertEqual(methods['wide_hull']['source_rule'],'hull')
        self.assertGreaterEqual(methods['narrow_hull']['upper_bound']+1e-9,methods['narrow_scope']['upper_bound'])
        self.click('analysis_source_view')
        self.click('replay_method:wide_hull')
        while self.editor.replay.index<len(self.editor.replay.frames)-1:
            replay=self.editor.replay
            if replay.frame['phase'] in ['initial','push']:
                next_step=0 if replay.frame['step'] is None else replay.frame['step']+1
                if next_step<len(replay.steps):
                    self.assertIn(tuple(replay.steps[next_step]['source_cell']),replay.hull()[1])
            self.click('replay_next')
        self.assertEqual(self.editor.replay.remaining(),0)
        self.click('analysis_page');self.click('analysis_hull_compare')
        self.assertTrue(self.editor.analysis_outdated())

    def test_independent_and_shared_views_replay_the_displayed_sequence(self):
        from test_anytime_analysis import fixture
        config=fixture();config['spillage']=dict(enabled=False)
        self.editor.submit(config);self.editor.future.result(timeout=10);self.editor.collect()
        self.editor.analysis_compare_hull=True
        self.editor.analysis_independent_view=False
        request=self.editor.analysis_request();request['max_expansions']=0;request['share_incumbents']=True
        self.editor.analysis=AnalysisJob(request);self.editor.page='analysis'
        self.pump(lambda:self.editor.analysis.done)
        best=self.editor.analysis_method_results()['narrow_scope']['best']['total']
        self.click('replay_method:narrow_scope')
        self.assertAlmostEqual(self.editor.replay.result['best']['total'],best)
        self.click('analysis_page');self.click('analysis_value_view')
        independent=self.editor.analysis_method_results()['narrow_scope']['best']['total']
        self.assertGreater(independent,best)
        self.click('replay_method:narrow_scope')
        self.assertAlmostEqual(self.editor.replay.result['best']['total'],independent)
        self.click('analysis_page');self.click('analysis_value_view')
        self.assertAlmostEqual(self.editor.analysis_method_results()['narrow_scope']['best']['total'],best)


if __name__=='__main__':unittest.main()
