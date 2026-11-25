"""Check hull results in unrestricted problems without modifying either search.

Run only after the timed experiment: cold planner validation has a CPU cost.
The audit is evidence of feasibility, never solution sharing or optimality.
"""
from pathlib import Path
import argparse
import contextlib
import hashlib
import json
import math
import statistics
import time

from sequence_analysis import TargetProblem, validate_sequence
from search_comparison_records import selected_record
from source_hull import source_hull


def read(path):
    return json.loads(path.read_text(encoding='utf-8'))


def deadline_cost(record, seconds):
    events=record['result']['incumbent_history']
    costs=[e['cost'] for e in events if e['seconds']<=seconds]
    return costs[-1] if costs else None


def audit(folder, baseline=None):
    plan=read(folder/'plan.json')
    if read(folder/'status.json')['status']!='complete':
        raise RuntimeError('Wait until the timed experiment has finished.')
    records=[selected_record(folder,plan,r)[0] for r in plan['runs']]
    lookup={(r['run']['arm'],r['run']['mode'],r['run']['seed']):r for r in records}
    pairs=[]
    started=time.monotonic()
    with (folder/'containment_audit.planner.log').open('x',encoding='utf-8') as log:
        for hull in records:
            run=hull['run']
            if run['source_rule']!='hull':continue
            unrestricted=lookup[(run['arm'].replace('_hull','_scope'),run['mode'],run['seed'])]
            assert unrestricted['run']['config']==run['config']
            assert hull['sharing_enabled'] is False and unrestricted['sharing_enabled'] is False
            assert hull['outcome']==unrestricted['outcome']=='recorded'
            donor=hull['result'];receiver=unrestricted['result']
            assert donor['initial_position']==receiver['initial_position']==plan['initial_position']
            assert donor['objective']==receiver['objective']==plan['objective']
            with contextlib.redirect_stdout(log):
                problem=TargetProblem(unrestricted['run']['config'],source_rule='all')
                actual=validate_sequence(problem,donor['best'],plan['initial_position'])
            mask=problem.full;branching=[]
            for step in actual['steps']:
                actions=problem.actions(mask)
                items=[p for i,p in enumerate(problem.piles) if mask & (1<<i)]
                eligible=set(source_hull(problem.config,items)[1])
                branching.append(dict(all_actions=len(actions),hull_actions=sum(a.source in eligible for a in actions)))
                action=next(a for a in actions if a.source==tuple(step['source_cell']))
                mask &= ~action.removed
            assert math.isclose(actual['total'],donor['upper_bound'],abs_tol=1e-8)
            assert receiver['lower_bound']<=actual['total']+1e-8, 'Unrestricted lower bound excludes a legal hull solution!'
            difference=receiver['upper_bound']-actual['total']
            assert receiver['status']!='optimal' or difference<=1e-8
            pairs.append(dict(hull_run=run['run_id'],all_run=unrestricted['run']['run_id'],
                              validation='passed in unrestricted graph',
                              all_returned=receiver['upper_bound'],hull_returned=actual['total'],
                              all_minus_hull=difference,
                              all_deadline=deadline_cost(unrestricted,plan['seconds']),
                              hull_deadline=deadline_cost(hull,plan['seconds']),
                              pushing=actual['pushing'],repositioning=actual['repositioning'],
                              actions=len(actual['steps']),all_status=receiver['status'],
                              legal_source_counts_along_hull_sequence=branching,
                              all_lower=receiver['lower_bound']))
            print('Validated',run['run_id'],'in all-source graph',flush=True)
    comparison=[]
    if baseline is not None:
        old=read(baseline/'summary.json');new=read(folder/'summary.json')
        assert old['plan']['scenario_sha256']==plan['scenario_sha256']
        assert old['plan']['source_sha256']==plan['source_sha256']
        assert old['plan']['seeds']==plan['seeds']
        old_groups={(g['arm'],g['mode']):g for g in old['summary']}
        for group in new['summary']:
            previous=old_groups[(group['arm'],group['mode'])]
            a,b=previous['median'],group['median']
            comparison.append(dict(arm=group['arm'],mode=group['mode'],
                                   baseline_seconds=old['plan']['seconds'],seconds=plan['seconds'],
                                   baseline_median=a,median=b,improvement=a-b,
                                   improvement_percent=100*(a-b)/a))
    result=dict(purpose='Independent post-search feasibility check; no scores or solver states changed.',
                validated_pairs=len(pairs),pairs=pairs,
                all_source_searches_above_hull=sum(p['all_minus_hull']>1e-8 for p in pairs),
                median_all_minus_hull=statistics.median(p['all_minus_hull'] for p in pairs),
                comparison_to_baseline=comparison,seconds=time.monotonic()-started,
                audit_source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    (folder/'containment_audit.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
    print(json.dumps({k:v for k,v in result.items() if k not in ['pairs','comparison_to_baseline']},indent=2))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    parser.add_argument('--baseline',type=Path)
    args=parser.parse_args()
    audit(args.folder.resolve(),args.baseline.resolve() if args.baseline else None)
