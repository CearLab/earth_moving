"""Render a completed frozen-plan search comparison without changing raw runs."""
from pathlib import Path
import argparse
import hashlib
import html
import json
import math
import statistics
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from search_comparison_records import selected_record


MODES=['hybrid','annealing','bound']
ARMS=['narrow_scope','narrow_hull','wide_scope','wide_hull']
LABELS=dict(narrow_scope='Narrow · all sources',narrow_hull='Narrow · hull only',
            wide_scope='Wide · all sources',wide_hull='Wide · hull only')
COLORS=dict(hybrid='#087f8c',annealing='#df7d12',bound='#8456ad')


def known_at(events,t,key):
    value=None
    for event in events:
        seconds=event.get('elapsed_seconds',event.get('seconds'))
        if seconds is not None and seconds<=t and event.get(key) is not None:value=event[key]
    return value


def number(value,digits=2):
    return '—' if value is None else f'{value:.{digits}f}'


def median(values):
    values=[v for v in values if v is not None and math.isfinite(v)]
    return statistics.median(values) if values else None


def render(folder):
    plan=json.loads((folder/'plan.json').read_text(encoding='utf-8'))
    records=[]
    for run in plan['runs']:
        record,limits,path=selected_record(folder,plan,run)
        assert record['run']==run and record['source_sha256']==plan['source_sha256']
        assert record['sharing_enabled'] is False
        trace_path=path.with_suffix('.progress.jsonl')
        trace=[json.loads(line) for line in trace_path.read_text(encoding='utf-8').splitlines()] if trace_path.exists() else []
        result=record.get('result') or {}
        if result:
            assert result['config']==run['config']
            assert result['search_mode']==run['mode'] and result['random_seed']==run['seed']
            assert result['source_rule']==run['source_rule'] and result['objective']==plan['objective']
            assert result['initial_position']==plan['initial_position']
            assert result['search_limits']['seconds']==plan['seconds']
            assert result['stochastic_iterations']==limits['stochastic_iterations']
            assert result.get('incumbent_origin')!='validated hull solution'
        history=result.get('incumbent_history',[])
        for a,b in zip(history,history[1:]):
            assert a['seconds']<=b['seconds'] and b['cost']<=a['cost']+1e-8
        if result.get('best'):
            assert record['validation']['status']=='passed'
            best=result['best']
            assert math.isclose(best['total'],best['pushing']+best['repositioning'],abs_tol=1e-8)
            assert math.isclose(best['total'],result['upper_bound'],abs_tol=1e-8)
            assert result['lower_bound']<=result['upper_bound']+1e-8
        records.append(dict(record=record,trace=trace,history=history,
                            raw_file=path.relative_to(folder).as_posix(),
                            stochastic_cap=limits['stochastic_iterations'],proof_cap=limits['max_expansions']))
    budget=plan['seconds'];groups={}
    checkpoint_times=sorted(set([t for t in [1.,2.,5.,10.,30.,60.,90.] if t<budget]+[budget]))
    grid=np.linspace(0,budget,201)
    for arm in ARMS:
        for mode in MODES:
            rows=[r for r in records if r['record']['run']['arm']==arm and r['record']['run']['mode']==mode]
            assert len(rows)==len(plan['seeds'])
            group=dict(arm=arm,mode=mode,runs=len(rows),validated=sum(r['record']['validation']['status']=='passed' for r in rows),
                       upper_at_deadline=[],final_returned_upper=[],gap_at_deadline=[],lower_at_deadline=[],checkpoints={})
            for row in rows:
                result=row['record'].get('result') or {}
                upper=known_at(row['history'],budget,'cost')
                lower=known_at(row['trace'],budget,'lower_bound')
                group['upper_at_deadline'].append(upper)
                group['lower_at_deadline'].append(lower)
                group['gap_at_deadline'].append(max(0.,upper-lower)/upper if upper is not None and lower is not None and upper else None)
                group['final_returned_upper'].append(result.get('upper_bound'))
            feasible=[v for v in group['upper_at_deadline'] if v is not None]
            group.update(feasible_at_deadline=len(feasible),median=median(feasible),
                         best=min(feasible) if feasible else None,worst=max(feasible) if feasible else None,
                         median_gap=median(group['gap_at_deadline']),
                         optimal_runs=sum((r['record'].get('result') or {}).get('status')=='optimal' for r in rows))
            for t in checkpoint_times:
                values=[known_at(r['history'],t,'cost') for r in rows]
                group['checkpoints'][str(t)]=dict(median=median(values),feasible=sum(v is not None for v in values),values=values)
            groups[(arm,mode)]=(group,rows)
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':11,'axes.spines.top':False,'axes.spines.right':False})
    for kind in ['distance','gap']:
        fig,axes=plt.subplots(2,2,figsize=(14,9),sharex=True)
        for arm,ax in zip(ARMS,axes.ravel()):
            for mode in MODES:
                group,rows=groups[(arm,mode)]
                trajectories=[]
                for row in rows:
                    upper=[known_at(row['history'],t,'cost') for t in grid]
                    if kind=='distance':values=upper
                    else:
                        lower=[known_at(row['trace'],t,'lower_bound') for t in grid]
                        values=[100*max(0.,u-l)/u if u is not None and l is not None and u else None for u,l in zip(upper,lower)]
                    values=np.asarray([np.nan if v is None else v for v in values])
                    trajectories.append(values)
                    ax.plot(grid,values,color=COLORS[mode],alpha=.18,linewidth=.8,drawstyle='steps-post')
                array=np.asarray(trajectories)
                complete=np.all(np.isfinite(array),axis=0)
                center=np.full(len(grid),np.nan);low=center.copy();high=center.copy()
                if np.any(complete):
                    center[complete]=np.median(array[:,complete],axis=0)
                    low[complete]=np.min(array[:,complete],axis=0);high[complete]=np.max(array[:,complete],axis=0)
                ax.fill_between(grid,low,high,color=COLORS[mode],alpha=.10,step='post')
                ax.plot(grid,center,color=COLORS[mode],linewidth=2.2,label=mode.title(),drawstyle='steps-post')
            ax.set_title(LABELS[arm],loc='left',fontweight='bold')
            ax.grid(alpha=.18);ax.set_xlim(0,budget)
            ax.set_xlabel('Elapsed search time (s)')
            ax.set_ylabel('Best total distance (grid units)' if kind=='distance' else 'Certified bound gap (%)')
            if kind=='gap':ax.set_ylim(0,100)
        if kind=='distance':
            # Match scales within each visibility family for honest comparison.
            for a,b in [(axes[0,0],axes[0,1]),(axes[1,0],axes[1,1])]:
                limits=[a.get_ylim(),b.get_ylim()]
                lo=min(v[0] for v in limits);hi=max(v[1] for v in limits)
                a.set_ylim(lo,hi);b.set_ylim(lo,hi)
        handles,labels=axes[0,0].get_legend_handles_labels()
        fig.legend(handles,labels,loc='lower center',ncol=3,frameon=False,bbox_to_anchor=(.5,.035))
        title='Independent best distance over time' if kind=='distance' else 'Optimality uncertainty over time — not measured error'
        fig.suptitle(title,fontsize=17,fontweight='bold',y=.99)
        fig.text(.5,.008,'Solid: median of 3 runs • Shade: full min–max range, not a confidence interval • Bound runs are timing repeats',ha='center',fontsize=10)
        fig.tight_layout(rect=(0,.09,1,.96))
        fig.savefig(folder/f'{kind}_over_time.png',dpi=150)
        fig.savefig(folder/f'{kind}_preview.png',dpi=80)
        fig.savefig(folder/f'{kind}_over_time.svg')
        plt.close(fig)
    summaries=[groups[(arm,mode)][0] for arm in ARMS for mode in MODES]
    by_arm={}
    for arm in ARMS:
        candidates=[g for g in summaries if g['arm']==arm and g['feasible_at_deadline']==g['runs']]
        best=min((g['median'] for g in candidates),default=None)
        by_arm[arm]=dict(lowest_median=best,modes=[g['mode'] for g in candidates if abs(g['median']-best)<1e-8])
    results=[r['record'].get('result') for r in records if r['record'].get('result')]
    summary=dict(plan=plan,summary=summaries,lowest_median_by_arm=by_arm,
                 validated_runs=sum(r['record']['validation']['status']=='passed' for r in records),
                 failures=[r['record']['run']['run_id'] for r in records if r['record']['outcome']!='recorded'],
                 search_elapsed_range=[min(r['elapsed_seconds'] for r in results),max(r['elapsed_seconds'] for r in results)],
                 max_search_overshoot=max(r['record'].get('search_overshoot_seconds') or 0 for r in records),
                 report_source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                 selected_raw_runs=[dict(run_id=r['record']['run']['run_id'],file=r['raw_file'],
                                         stochastic_cap=r['stochastic_cap'],proof_cap=r['proof_cap']) for r in records],
                 note='Strict deadline checkpoint uses only improvements recorded by the common budget. Raw final returned results and soft-limit overshoot remain separately preserved.')
    (folder/'summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False),encoding='utf-8')
    def table(headers,body):
        return '<table><thead><tr>'+''.join('<th>'+html.escape(v)+'</th>' for v in headers)+'</tr></thead><tbody>'+''.join('<tr>'+''.join('<td>'+html.escape(str(v))+'</td>' for v in row)+'</tr>' for row in body)+'</tbody></table>'
    body=[]
    for g in summaries:
        body.append([LABELS[g['arm']],g['mode'].title(),f"{g['feasible_at_deadline']}/{g['runs']}",number(g['median']),
                     number(g['best'])+'–'+number(g['worst']),number(100*g['median_gap'],1)+'%' if g['median_gap'] is not None else '—',
                     f"{g['optimal_runs']}/{g['runs']}"])
    checkpoints=[]
    for g in summaries:
        checkpoints.append([LABELS[g['arm']],g['mode'].title()]+[number(g['checkpoints'][str(t)]['median']) for t in checkpoint_times])
    detailed=[]
    for row in records:
        record=row['record'];run=record['run'];r=record.get('result') or {}
        detailed.append([run['arm'],run['mode'],run['seed'],r.get('status','worker error'),
                         number(known_at(row['history'],budget,'cost')),number(r.get('upper_bound')),
                         number(r.get('lower_bound')),number(r.get('elapsed_seconds'),3),record['validation']['status']])
    findings=''.join('<li>'+html.escape(LABELS[arm])+': '+html.escape(' / '.join(mode.title() for mode in data['modes']))+
                     ' had the lowest median deadline distance ('+number(data['lowest_median'])+').</li>' for arm,data in by_arm.items())
    scene=json.loads((folder/'scene.json').read_text())
    page='''<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width"><title>Independent search comparison</title>
<style>body{font:16px/1.55 system-ui,sans-serif;color:#24384b;max-width:1320px;margin:32px auto;padding:0 24px}h1,h2{line-height:1.2}h2{margin-top:36px}table{border-collapse:collapse;width:100%;font-size:14px}td,th{padding:9px 12px;border-bottom:1px solid #dce4eb;text-align:left}th{background:#edf3f7}img{width:100%;height:auto}.note{padding:18px 22px;background:#edf6f8;border-left:4px solid #087f8c}a{color:#087f8c}.scroll{overflow-x:auto}</style>
<h1>Hybrid, Annealing and Bound: independent comparison</h1>'''
    page+=f'<p>23 November 2026 · One saved scene · {len(plan["runs"])} serial fresh-process runs · {budget:g} seconds per run · Seeds '+', '.join(map(str,plan['seeds']))+'.</p>'
    page+=f'<p>{sum(v[2] for v in scene["material"])} objects; {len(scene["material"])} occupied cells; grid {scene["grid_size"]}×{scene["grid_size"]}; target {scene["target"]["center"]}, radius {scene["target"]["radius"]}; rover start {plan["initial_position"]}. Narrow 3°, wide 45°. Total distance includes pushing and straight empty repositioning. Whole-cell edge/corner contact pickup; no spill or staging.</p>'
    page+='<div class="note"><b>No solution sharing.</b> Each run used its own budget and cache. Median values and the full three-run ranges are descriptive. This is one scene and a few seeds, not evidence of a general winner. Bound ignores the seed: its three runs measure timing variation. Run order was rotated before launch.</div>'
    repeat_path=folder/'full_budget_repeats.json'
    if repeat_path.exists():
        repeats=json.loads(repeat_path.read_text(encoding='utf-8'))
        page+=f'<p><b>Full-budget correction:</b> {len(repeats["selected_run_ids"])} primary runs reached a non-time work safeguard. Each was repeated from scratch with higher safeguards. Every repeat replaces its original score, whether better or worse; selection used work counters only. Uncapped primary runs retain their original scores. All primary evidence remains intact. <a href="full_budget_repeats.json">Declared repeat selection and reasons</a>; selected raw files and limits are listed in summary.json.</p>'
    page+=f'<p><b>Validation:</b> {summary["validated_runs"]}/{len(records)} complete sequences checked against freshly generated legal actions. Failures: {len(summary["failures"])}. Search time range: {number(summary["search_elapsed_range"][0],3)}–{number(summary["search_elapsed_range"][1],3)} s; maximum soft-limit overshoot {number(summary["max_search_overshoot"],3)} s. Startup and sequence validation were outside the search timer.</p>'
    source_rows=[]
    for family in ['narrow','wide']:
        for mode in MODES:
            a=groups[(family+'_scope',mode)][0]['median']
            h=groups[(family+'_hull',mode)][0]['median']
            source_rows.append([family.title(),mode.title(),number(a),number(h),number(a-h) if a is not None and h is not None else '—'])
    page+='<h2>All sources versus hull only</h2><p>Median best-found distance over the three seed labels at the common deadline. A positive difference means hull-only returned the shorter median route. These are interrupted-search results, not the two exact optima.</p>'
    page+='<div class="scroll">'+table(['Scope','Search','All sources','Hull only','All minus hull'],source_rows)+'</div>'
    page+='<h2>Which found better sequences?</h2><ul>'+findings+'</ul><p>Lower distance is better. The main table uses only improvements timestamped by the common deadline, so an after-deadline completion cannot silently improve its comparison score. Range is min–max, not a confidence interval. No-feasible runs remain in denominators.</p><div class="scroll">'
    page+=table(['Variant','Search','Feasible','Median distance','Three-run range','Median bound gap','Optimal statuses'],body)+'</div>'
    audit_path=folder/'containment_audit.json'
    if audit_path.exists():
        audit=json.loads(audit_path.read_text(encoding='utf-8'))
        pairs=audit['pairs']
        paired_rows=[[p['all_run'].replace('_scope_',' / '),number(p['all_deadline']),
                      number(p['hull_deadline']),number(p['all_deadline']-p['hull_deadline']),
                      p['validation']] for p in pairs]
        page+='<h2>Does all-source really include the hull solutions?</h2>'
        page+=f'<p><b>{audit["validated_pairs"]}/{len(pairs)} hull sequences were independently rebuilt and validated under all-source rules.</b> Routes, pickups, pushing and repositioning costs agreed. These checks ran after the timed searches; neither search adopted a checked sequence. No unrestricted lower bound excluded a checked legal hull sequence.</p>'
        page+='<p>The exact optimum with all sources cannot be worse than the hull-only optimum. Returned feasible distances from interrupted searches need not satisfy that ordering. A positive difference below means the independent all-source search missed a better sequence that its own rules allow; it does not establish that the hull restriction improves the optimum.</p>'
        page+='<div class="scroll">'+table(['All-source run','All by deadline','Hull by deadline','All minus hull','Hull route check'],paired_rows)+'</div>'
        comparisons=audit.get('comparison_to_baseline',[])
        if comparisons:
            changes=[[LABELS[c['arm']],c['mode'].title(),number(c['baseline_median']),number(c['median']),
                      number(c['improvement_percent'],2)+'%'] for c in comparisons]
            page+='<h2>Compared with the previous 10-second experiment</h2><p>Median distances from fresh runs of identical engine sources, scene and seed labels. Positive reduction is better. Hybrid changes its stochastic/proof phase switch with the total budget, so this is not a resumed ten-second search.</p>'
            page+='<div class="scroll">'+table(['Variant','Search','10 s median',f'{budget:g} s median','Distance reduction'],changes)+'</div>'
        page+='<p><a href="containment_audit.json">Full independent containment audit and baseline comparison</a>.</p>'
    page+='<h2>How distance improved over time</h2><p>Step curves show completed solutions, never partial plans. The bold curve is the median; shading is the full run range. An aggregate curve starts only after all three runs have a feasible solution.</p><a href="distance_over_time.svg"><img src="distance_over_time.svg" alt="Best total distance over time for the three algorithms across four variants"></a>'
    page+='<h2>Deadline checkpoints</h2><div class="scroll">'+table(['Variant','Search']+[f'{t:g} s' for t in checkpoint_times],checkpoints)+'</div>'
    page+='<h2>Proof progress and remaining uncertainty</h2><p>Bound gap = (Upper−Lower)/Upper. It is a certificate of unresolved uncertainty, not the actual error from the unknown optimum. A weak lower bound can leave a large gap even for a good solution. Annealing retains the geometric lower bound; Hybrid and Bound also explore a proof frontier. A smaller gap alone does not mean a shorter route.</p><a href="gap_over_time.svg"><img src="gap_over_time.svg" alt="Certified bound gaps over time"></a>'
    page+='<h2>Every run retained</h2><div class="scroll">'+table(['Variant','Search','Seed/repeat','Status','Distance by deadline','Returned distance','Returned lower','Search seconds','Validation'],detailed)+'</div>'
    page+='<h2>Reproduction and evidence</h2><p><a href="plan.json">Frozen plan</a> · <a href="scene.json">Scene</a> · <a href="summary.json">Full summary</a> · <a href="frozen_sources.zip">Frozen solver and runner sources</a> · <a href="distance_over_time.png">Distance PNG</a> · <a href="gap_over_time.png">Gap PNG</a>. Raw independent runs, progress traces, full chosen sequences and logs are in the runs folder. Seeds reproduce fixed-work random choices; wall-clock stopping can change which improvements fit inside a budget.</p></html>'
    (folder/'report.html').write_text(page,encoding='utf-8')
    print(json.dumps(dict(validated=summary['validated_runs'],lowest_medians=by_arm,overshoot=summary['max_search_overshoot']),indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('folder',type=Path)
    render(p.parse_args().folder.resolve())
