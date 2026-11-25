"""Repeat only non-time-capped runs, preserving all original evidence.

Selection depends solely on work counters, never cost. Every selected repeat
replaces its original result, even if the independent repeat finds a worse cost.
Run after the full primary plan to avoid concurrent timed searches.
"""
from pathlib import Path
import argparse
import json
import subprocess
import sys

from compare_search_modes import check_plan,dump,prepare


def read(path):return json.loads(path.read_text(encoding='utf-8'))


def main(folder):
    plan=read(folder/'plan.json');check_plan(plan)
    if read(folder/'status.json')['status']!='complete':
        raise RuntimeError('Primary timed experiment must finish first.')
    chosen=[]
    reasons={}
    for run in plan['runs']:
        record=read(folder/'runs'/f"{run['run_id']}.json")
        result=record.get('result') or {}
        caps=[]
        if result.get('stochastic_attempts',0)>=result.get('effective_stochastic_iteration_limit',float('inf')):
            caps.append('stochastic proposal safeguard reached')
        if result.get('expanded_states',0)>=plan['max_expansions']:
            caps.append('proof-state safeguard reached')
        if caps:chosen.append(run);reasons[run['run_id']]=caps
    repeat_folder=folder/'time_cap_repeats'
    manifest_path=folder/'full_budget_repeats.json'
    if not manifest_path.exists():
        prepare(folder/'scene.json',repeat_folder,plan['seconds'],plan['seeds'])
        repeat_plan=read(repeat_folder/'plan.json')
        assert repeat_plan['runs']==plan['runs']
        repeat_plan['stochastic_iterations']=2000000
        repeat_plan['max_expansions']=1000000
        repeat_plan['selected_run_ids']=[r['run_id'] for r in chosen]
        repeat_plan['selection_rule']='Any primary run reaching a non-time work cap; use every repeat irrespective of resulting cost.'
        dump(repeat_folder/'plan.json',repeat_plan)
        dump(manifest_path,dict(folder='time_cap_repeats',plan_file='time_cap_repeats/plan.json',
                               selected_run_ids=repeat_plan['selected_run_ids'],reasons=reasons,
                               selection_rule=repeat_plan['selection_rule'],
                               note='Fresh full-budget runs, not continuation or best-of selection. Uncapped primary runs retain their original records.'))
    else:
        manifest=read(manifest_path)
        assert manifest['selected_run_ids']==[r['run_id'] for r in chosen]
        repeat_plan=read(repeat_folder/'plan.json');check_plan(repeat_plan)
    print('Resource-cap repeats:',len(chosen),flush=True)
    for i,run in enumerate(chosen):
        dump(repeat_folder/'status.json',dict(status='running',completed=i,total=len(chosen),active=run['run_id']))
        destination=repeat_folder/'runs'/f"{run['run_id']}.json"
        if not destination.exists():
            with (repeat_folder/f"worker_{run['index']:02}.log").open('x',encoding='utf-8') as log:
                child=subprocess.Popen([sys.executable,str(Path(__file__).with_name('compare_search_modes.py')),
                                        '--worker',str(repeat_folder/'plan.json'),str(run['index'])],
                                       stdout=log,stderr=log,stdin=subprocess.DEVNULL,
                                       creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
                try:code=child.wait(timeout=max(30,plan['seconds']*3+20))
                except subprocess.TimeoutExpired:
                    child.kill();child.wait();raise RuntimeError('Repeat exceeded watchdog: '+run['run_id'])
                if code!=0:raise RuntimeError('Repeat failed: '+run['run_id'])
        record=read(destination);result=record['result']
        assert record['outcome']=='recorded' and record['validation']['status']=='passed'
        assert result['stochastic_attempts']<result['effective_stochastic_iteration_limit']
        assert result['expanded_states']<repeat_plan['max_expansions']
        print(f"{i+1}/{len(chosen)} full-budget repeat {run['run_id']}: {result['upper_bound']} ({result['elapsed_seconds']:.3f} s)",flush=True)
    dump(repeat_folder/'status.json',dict(status='complete',completed=len(chosen),total=len(chosen)))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('folder',type=Path)
    main(parser.parse_args().folder.resolve())
