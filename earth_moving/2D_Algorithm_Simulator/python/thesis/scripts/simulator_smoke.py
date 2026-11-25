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
        (output/'analysis_self_test.json').write_text(json.dumps(record,indent=2),encoding='utf-8')
        print('PASS: analysis worker, both routing profiles, hull variants, defaults and heat replay.')
        return record
    finally:
        if editor.analysis:editor.analysis.close()
        editor.pool.shutdown(wait=True);pygame.quit()
