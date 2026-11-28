"""Small real-worker integration check usable in source and frozen releases."""
import copy
import json
from pathlib import Path
import time


def analysis_self_test(output):
    import pygame
    from interactive_scenario import Editor
    from sequence_analysis import HighwayProblem,TargetProblem,validate_sequence
    output=Path(output);output.mkdir(parents=True,exist_ok=True)
    config=dict(grid_size=3,target=dict(center=[2.5,2.5],radius=.4),
                pickup_mode='cell_intersections',material=[[0,0,1],[0,2,1]],
                planner=dict(target_angle_tolerance=45,highway_angle_tolerance=60,max_path_length_factor=3),
                spillage=dict(enabled=False))
    editor=Editor(config)
    try:
        editor.future.result(timeout=15);editor.collect()
        assert editor.env.highway_max_path_length_factor==1.25
        assert editor.analysis is None
        editor.page='analysis';editor.analysis_routes='target_highway'
        editor.analysis_search_mode='bound';editor.analysis_seconds=10;editor.analysis_compare_hull=True
        editor.start_analysis();request=copy.deepcopy(editor.analysis.request)
        deadline=time.monotonic()+25;frames=0
        while not editor.analysis.done:
            if time.monotonic()>deadline:raise RuntimeError('Analysis smoke test exceeded deadline')
            editor.collect();editor.draw();frames+=1;time.sleep(.01)
        assert editor.analysis.payload['status']=='complete',editor.analysis.payload
        results=editor.analysis.payload['methods']
        for name,result in results.items():
            mode='target' if name.startswith('narrow') else 'target_highway'
            assert result['route_mode']==mode
            assert result['best'] is not None and result['status']=='optimal'
            if mode=='target':
                assert result['best']['highway_actions']==0
                assert all(s['action_type']=='target' and s['delivers'] for s in result['best']['steps'])
            else:assert result['best']['highway_actions']>0
            problem=(TargetProblem if mode=='target' else HighwayProblem)(result['config'],source_rule=result['source_rule'])
            validate_sequence(problem,result['best'],request['start'])
            editor.open_replay(name)
            while editor.replay.index<len(editor.replay.frames)-1:
                editor.replay.move(1);editor.draw()
                if mode=='target_highway':assert editor.replay.heat() is not None
            assert editor.replay.remaining()==0
            editor.page='analysis'
        editor.analysis_view_hull=False;editor.draw()
        pygame.image.save(editor.screen,str(output/'analysis_results.png'))
        editor.open_replay('wide_scope');editor.replay.index=2;editor.draw()
        pygame.image.save(editor.screen,str(output/'analysis_replay.png'))
        record=dict(passed=True,frames_while_worker_ran=frames,highway_factor_default=1.25,
                    methods={name:dict(status=r['status'],route_mode=r['route_mode'],
                                       total=r['best']['total'],highway_actions=r['best']['highway_actions']) for name,r in results.items()},
                    checks=['real owned worker','narrow target only','wide highway transfers',
                            'full material conservation','fresh route validation','saved heat replay','default highway cap'])
        print('PASS: analysis worker, both routing profiles, hull variants, defaults and heat replay.')
    finally:
        if editor.analysis:editor.analysis.close()
        editor.pool.shutdown(wait=True);pygame.quit()
    record['latest_features']=release_features_self_test(output)
    (output/'analysis_self_test.json').write_text(json.dumps(record,indent=2),encoding='utf-8')
    return record


def release_features_self_test(output):
    """Check new release features inside the actual frozen app and child worker."""
    import pygame
    from interactive_scenario import Editor
    from scene_geometry import deploy,regrid,set_shape,SHAPES,target_polygon
    from sequence_analysis import make_problem,validate_sequence,solve
    from sequence_replay import SequenceReplay
    output=Path(output)
    config=dict(grid_size=9,target=dict(center=[4.5,4.5],radius=1.9),pickup_mode='cell_intersections',
                material=[[0,0,2]],planner=dict(target_angle_tolerance=45),spillage=dict(enabled=False))
    assert deploy(config,0,17)['material']==[]
    deployed=deploy(config,80,17);assert deployed==deploy(config,80,17)
    resized=regrid(deployed,18)
    assert resized['world_size']==9 and sum(p[2] for p in resized['material'])==80
    for shape in SHAPES:
        changed=set_shape(resized,shape);problem=make_problem(changed)
        assert problem.terminals and target_polygon(changed).is_valid
    editor=Editor(resized)
    try:
        editor.future.result(timeout=20);editor.collect()
        editor.page='deployment';editor.draw();pygame.image.save(editor.screen,str(output/'release_deployment.png'))
        assert editor.analysis is None and editor.reused_paths_unavailable()=='full target refresh'
        editor.command('pickup_rule');editor.future.result(timeout=20);editor.collect()
        assert editor.env.pickup_mode=='waypoints' and editor.analysis is None
        editor.command('pickup_rule');editor.future.result(timeout=20);editor.collect()
        editor.page='analysis_settings';editor.parameter_group=2
        editor.command('penalty:per_push:1');editor.command('penalty:per_approach:1')
        editor.command('penalty_mode');editor.command('penalty_mode')
        assert editor.config['action_penalties']==dict(mode='both',per_push=.25,per_approach=.25)
        assert editor.future is None and editor.analysis is None
        editor.draw();pygame.image.save(editor.screen,str(output/'release_cost_controls.png'))
        small=dict(grid_size=3,world_size=6,target=dict(center=[2.5,2.5],radius=.4),
                   pickup_mode='cell_intersections',material=[[0,0,2],[0,2,1]],
                   planner=dict(target_angle_tolerance=45),spillage=dict(enabled=True,factor=.005,threshold=.1),
                   action_penalties=dict(mode='both',per_push=.25,per_approach=.25))
        editor.submit(small);editor.future.result(timeout=20);editor.collect()
        editor.analysis_start=(.5,.5);editor.analysis_routes='target_highway';editor.analysis_compare_wide=True
        editor.analysis_compare_hull=True;editor.analysis_seconds=1;editor.analysis_search_mode='bound'
        editor.page='analysis';editor.start_analysis();request=copy.deepcopy(editor.analysis.request)
        deadline=time.monotonic()+25;frames=0
        while not editor.analysis.done:
            if time.monotonic()>deadline:raise RuntimeError('Latest-features worker exceeded deadline')
            editor.collect();editor.draw();frames+=1;time.sleep(.01)
        assert editor.analysis.payload['status']=='complete',editor.analysis.payload
        methods=editor.analysis.payload['methods'];assert len(methods)==6
        for name,result in methods.items():
            mode='target_highway' if name in ('wide_scope','wide_hull') else 'target'
            assert result['route_mode']==mode and result['spillage_enabled'] and result['distance_scale']==2
            best=result['best'];assert best and abs(result['upper_bound']-best['total_score'])<1e-8
            assert abs(best['total_score']-best['total']-best['penalties'])<1e-8
            validate_sequence(make_problem(result['config'],mode,result['source_rule']),best,request['start'])
            editor.open_replay(name);assert editor.page=='replay',editor.analysis_error
            editor.replay.index=len(editor.replay.frames)-1;editor.draw()
            assert editor.replay.remaining()==0
            assert all(sum(f['material'].values())==3 for f in editor.replay.frames)
            editor.page='analysis'
        editor.draw();pygame.image.save(editor.screen,str(output/'release_scored_results.png'))
        spill=copy.deepcopy(small);spill.pop('world_size')
        spill['material']=[[0,0,20],[0,1,20]]
        spill['planner'].update(target_angle_tolerance=60,max_path_length_factor=3)
        spill['spillage']=dict(enabled=True,factor=.0005,threshold=0)
        result=solve(spill,(.5,.5),time_limit=3,max_expansions=0)
        assert result['best'] and any(s['spilled_objects'] for s in result['best']['steps'])
        replay=SequenceReplay(dict(config=spill,start=(.5,.5)),'wide_target',result)
        assert all(sum(f['material'].values())==40 for f in replay.frames)
        assert replay.remaining_at(replay.frames[-1])==0
        record=dict(passed=True,seeded_deployment=True,clear_piles=True,fixed_extent_regrid=True,
                    target_shapes=list(SHAPES),pickup_toggle=True,fee_controls=True,
                    six_independent_methods=True,spillage_enabled=True,nonzero_spill_replay=True,
                    score_bounds_and_replay=True,frames_while_worker_ran=frames)
        (output/'latest_features_self_test.json').write_text(json.dumps(record,indent=2),encoding='utf-8')
        print('PASS: deployment, shapes, pickup toggles, setup fees, six-method spillage analysis and replay.')
        return record
    finally:
        if editor.analysis:editor.analysis.close()
        editor.pool.shutdown(wait=True);pygame.quit()
