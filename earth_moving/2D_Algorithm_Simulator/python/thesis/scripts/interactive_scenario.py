"""Mouse-editable Pygame scenes backed by the current 2D planner."""
from pathlib import Path
import os,sys,json,copy,random,math,datetime,traceback,contextlib,io,argparse,webbrowser,time
from concurrent.futures import ThreadPoolExecutor
from simulator_paths import ROOT,SEMINAR,FROZEN,writable_folder
OUT=None
os.environ['PYGAME_HIDE_SUPPORT_PROMPT']='1'
import pygame
from shapely.geometry import Point
from seminar_scenario import build,material,compare,xy
from analysis_job import AnalysisJob,fingerprint
from sequence_replay import SequenceReplay
from scene_geometry import target_polygon,cell_size,deploy,regrid,set_shape,move_target,resize_target,SHAPES,LABELS
from sequence_cost import penalty_settings,enabled_fees,objective_value,MODES

def output_folder():
    global OUT
    if OUT is None:OUT=writable_folder('Saved Scenarios')
    return OUT

def original_scene():
    # Matches demo_main.py's scene parameters and core_env.py's sampling order.
    c=json.loads((SEMINAR/'scenarios/corridor.json').read_text())
    c.update(name='Original demo layout: 55 objects, seed 31',grid_size=25,
             target={'center':[12,12],'radius':3},action_type='target')
    c['planner'].update(target_angle_tolerance=45,max_path_length_factor=2)
    rng=random.Random(31);counts={};target=Point(12,12).buffer(3)
    while sum(counts.values())<55:
        p=(rng.randint(0,24),rng.randint(0,24))
        if not target.contains(Point(p[0]+.5,p[1]+.5)):counts[p]=counts.get(p,0)+1
    c['material']=[[x,y,n] for (x,y),n in counts.items()]
    c['focus_source']=c['action_source']=list(next(iter(counts)))
    return c

def moved(config,source,destination):
    c=copy.deepcopy(config);counts={(x,y):n for x,y,n in c['material']}
    if source!=destination and source in counts:
        counts[destination]=counts.get(destination,0)+counts.pop(source)
    c['material']=[[x,y,n] for (x,y),n in sorted(counts.items())]
    return c

def clone_environment(previous):
    # Preseed graph nodes so copying adjacency links cannot recurse across the grid.
    e=copy.copy(previous);memo={id(previous):e}
    for cell in previous.all_cells:memo[id(cell)]=copy.copy(cell)
    for cell in previous.all_cells:
        memo[id(cell)].__dict__=copy.deepcopy(cell.__dict__,memo)
    e.__dict__=copy.deepcopy(previous.__dict__,memo)
    return e

def calculate(config,previous=None,source=None,kind='target'):
    """Worker owns its environment; never mutates the displayed one."""
    log=io.StringIO()
    with contextlib.redirect_stdout(log):
        groups={};check=None;searched=[]
        if previous is None:
            e=build(config);message='Rebuilt after editing. Choose a pile to preview a path.'
        else:
            e=clone_environment(previous);s=e.get_cell(*source)
            path=getattr(s,'best_path_'+kind,[]) if s else []
            if len(path)<2:raise ValueError('No path of this type. Choose another pile or Target / Staging.')
            old={(x,y):n for x,y,n in material(e)};total=sum(old.values())
            original=e.calculate_potential_field
            def traced(*args,**kwargs):
                searched.extend((c.x,c.y) for c in kwargs.get('affected_cells',e.cells_with_objects))
                kwargs['visualize']=False
                return original(*args,**kwargs)
            e.calculate_potential_field=traced
            spill=config.get('spillage',{}).get('enabled',False)
            deposits=copy.deepcopy(getattr(s,'impacted_cells_'+kind,{})) if spill else {}
            endpoint=(path[-1].x,path[-1].y)
            e.execute_path(s,kind,use_spillage=spill);e.update_environment()
            del e.calculate_potential_field
            new={(x,y):n for x,y,n in material(e)}
            if sum(new.values())!=total:raise ValueError('Conservation check failed. Action was not accepted.')
            config=copy.deepcopy(config);config['material']=material(e)
            fresh=build(config);check=compare(e,fresh)
            changed={p for p in old.keys()|new.keys() if old.get(p,0)!=new.get(p,0)}
            groups={'E':{p for p in changed if not new.get(p,0)},
                    'D':{p for p in changed if new.get(p,0)},
                    'R':set(searched)-changed,
                    'U':{(c.x,c.y) for c in fresh.cells_with_objects}-set(searched)}
            groups['S']={p for p,n in deposits.items() if n>0 and p!=endpoint}
            message=f'{len(set(searched))} target searches / {len(fresh.cells_with_objects)} fresh. '
            if e.pickup_mode=='cell_intersections' and not spill:
                message=f'Cell-contact FULL refresh: {len(set(searched))} target searches. '
            if check['passed']:message+='Matches fresh calculation.'
            else:
                e=fresh
                message+='Selective mismatch: displaying FULL rebuild. See saved diagnostic.'
                output_folder().mkdir(parents=True,exist_ok=True)
                stamp=datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')
                (output_folder()/f'mismatch_{stamp}.json').write_text(json.dumps({'configuration':config,'check':check},indent=2))
    return config,e,groups,message,check,log.getvalue()

class Editor:
    MAP=750;PANEL=400
    PARAMETERS={
        'target_angle_tolerance':('Target angle',30,5,5,90),
        'highway_angle_tolerance':('Staging angle',60,5,5,120),
        'dynamic_visibility_min_angle':('Dynamic min angle',30,5,5,90),
        'dynamic_visibility_max_angle':('Dynamic max angle',60,5,5,120),
        'target_zone_gate_factor':('Visibility range factor',1,.1,.1,3),
        'max_path_length_factor':('Target path length factor',2.5,.25,1,5),
        'highway_max_path_length_factor':('Highway path length factor',1.25,.25,1,5),
        'own_path_heat_weight':('Own-path heat weight',0,.1,0,1),
        'heat_alignment_power':('Alignment exponent',1,.25,.25,4),
        'heat_radial_gate_angle_deg':('Heat radial gate',75,5,5,90),
        'highway_min_heat_ratio':('Anchor min heat ratio',.2,.05,.05,1),
        'highway_threshold_ratio':('High-heat threshold',.5,.05,.05,1),
        'highway_heat_weight':('Heat weight (rest: distance)',.7,.05,0,1),
        'factor':('Spillage coefficient',.05,.01,0,.5),
        'threshold':('Minimum spill',.03,.01,0,.5),
    }
    def __init__(self,config):
        config=copy.deepcopy(config)
        config.setdefault('pickup_mode','cell_intersections')
        pygame.init();pygame.display.set_caption('2D Algorithm Simulator — current planner')
        self.screen=pygame.display.set_mode((self.MAP+self.PANEL,self.MAP))
        self.font=pygame.font.SysFont('segoeui',17);self.small=pygame.font.SysFont('segoeui',14)
        self.clock=pygame.time.Clock();self.pool=ThreadPoolExecutor(max_workers=1)
        self.config=copy.deepcopy(config);self.initial=copy.deepcopy(config)
        self.env=None;self.groups={};self.history=[];self.future=None;self.pending=None
        self.mode='piles';self.kind='target';self.selected=None;self.drag=None
        self.heat=True;self.scope=False;self.scope_all=False;self.show_reused=False;self.page='scene'
        self.paths='selected';self.vectors=False;self.show_updates=True;self.scope_lines=True
        self.running=True;self.status='Calculating scene...';self.last_saved=None
        self.parameter_group=0
        self.pending_start=None;self.deployment_focus=None
        deployment=config.get('deployment',{})
        self.deployment_fields=dict(count=str(deployment.get('pebbles',sum(n for x,y,n in config['material']))),
                                    seed=str(deployment.get('seed',31)),cells=str(config['grid_size']))
        self.check=None;self.log='';self.buttons=[]
        settings=config.get('analysis_settings',{})
        self.analysis=None;self.analysis_error='';self.analysis_saved=False
        self.replay=None;self.replay_playing=False;self.replay_all=False;self.replay_next_tick=0
        self.analysis_start=tuple(settings.get('start',[.5,.5]))
        self.analysis_objective=settings.get('objective','total')
        self.analysis_seconds=settings.get('seconds',30)
        self.analysis_narrow_angle=settings.get('narrow_angle',3.0)
        self.analysis_compare_hull=settings.get('compare_hull',False)
        self.analysis_view_hull=False
        self.analysis_independent_view=True
        self.analysis_search_mode=settings.get('search_mode','hybrid')
        self.analysis_seed=settings.get('random_seed',0)
        self.analysis_routes=settings.get('routes','target_highway')
        self.analysis_compare_wide=settings.get('compare_wide',False);self.analysis_view_wide_target=False
        self.replay_heat=True
        if config.get('presentation_preset')=='visibility':
            self.command('visibility_only');self.scope_lines=False;self.page='display'
            self.selected=tuple(config['action_source'])
        self.submit(config,remember=False)

    def submit(self,c,action=False,remember=True,start_position=None):
        if self.future:return
        c=copy.deepcopy(c);c.setdefault('pickup_mode','cell_intersections')
        self.pending=(copy.deepcopy(self.config),remember)
        self.pending_start=start_position
        self.status='Calculating... editing is paused.'
        self.future=self.pool.submit(calculate,copy.deepcopy(c),self.env if action else None,self.selected,self.kind)

    def collect(self):
        if self.future and self.future.done():
            try:
                c,e,g,msg,check,log=self.future.result()
                if self.pending[1]:self.history.append(self.pending[0])
                old_size=self.config['grid_size']
                if self.pending_start is not None:self.analysis_start=tuple(self.pending_start)
                elif c['grid_size']!=old_size:self.analysis_start=tuple(v*c['grid_size']/old_size for v in self.analysis_start)
                self.config,self.env,self.groups,self.status,self.check,self.log=c,e,g,msg,check,log
                self.deployment_fields['cells']=str(c['grid_size'])
            except Exception as ex:self.status=str(ex)
            self.future=None;self.pending=None;self.pending_start=None
        if self.analysis:self.analysis.poll()
        if self.page=='replay' and self.replay and self.replay_playing and pygame.time.get_ticks()>=self.replay_next_tick:
            self.replay.move(1);self.replay_next_tick=pygame.time.get_ticks()+900
            if self.replay.index==len(self.replay.frames)-1:self.replay_playing=False

    def open_replay(self,method):
        result=self.analysis_method_results().get(method,{})
        if result.get('best') is None:
            self.analysis_error='No complete sequence is available for this method yet.';return
        try:
            self.replay=SequenceReplay(self.analysis.request,method,result)
            self.replay_playing=False;self.drag=None;self.page='replay'
        except ValueError as ex:self.analysis_error=str(ex)

    def analysis_method_results(self):
        if not self.analysis:return {}
        methods=self.analysis.payload.get('methods',{})
        if self.analysis_independent_view:
            methods={**methods,**self.analysis.payload.get('independent_methods',{})}
        return methods

    @property
    def analysis_angle(self):
        # One source of truth: scene edits, analysis edits, load and undo agree.
        return float(self.config.get('planner',{}).get('target_angle_tolerance',30))

    def analysis_request(self):
        return dict(config=copy.deepcopy(self.config),start=self.analysis_start,
                    objective=self.analysis_objective,seconds=self.analysis_seconds,
                    wide_angle=self.analysis_angle,narrow_angle=self.analysis_narrow_angle,
                    compare_hull=self.analysis_compare_hull,max_expansions=10000,
                    search_mode=self.analysis_search_mode,random_seed=self.analysis_seed,
                    stochastic_iterations=100000,share_incumbents=False,respect_scene_settings=True,routes=self.analysis_routes,
                    compare_wide=self.analysis_compare_wide)

    def reused_paths_unavailable(self):
        if self.env and self.env.pickup_mode=='cell_intersections':return 'full target refresh'
        if self.check and not self.check['passed']:return 'full rebuild after verification'
        if not self.check:return 'run an action first'
        if not self.show_updates:return 'Updates is off'
        if not self.groups.get('U'):return 'no source paths were reused'
        return None

    def analysis_outdated(self):
        return bool(self.analysis and (self.future or self.analysis.identity!=fingerprint(self.analysis_request())))

    def start_analysis(self):
        if self.future:
            self.analysis_error='Wait for the scene calculation to finish.';return
        if self.analysis and not self.analysis.done:return
        try:
            if self.analysis:self.analysis.close()
            self.analysis=None
            self.analysis=AnalysisJob(self.analysis_request())
            self.analysis_error='';self.analysis_saved=False
        except Exception as ex:self.analysis_error='Could not start analysis: '+str(ex)

    def save_analysis(self):
        if not self.analysis:return
        payload=copy.deepcopy(self.analysis.payload)
        payload['outdated_for_current_scene']=self.analysis_outdated()
        payload['snapshot_identity']=self.analysis.identity
        payload['displayed_result_view']='independent search' if self.analysis_independent_view else 'best known with validated sharing'
        payload['request']=copy.deepcopy(self.analysis.request)
        stamp=datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        path=output_folder()/f'analysis_{stamp}.json'
        path.parent.mkdir(parents=True,exist_ok=True)
        with path.open('x',encoding='utf8') as handle:json.dump(payload,handle,indent=2,allow_nan=False)
        self.analysis_saved=True

    def cell_at(self,pos):
        x,y=pos;n=self.config['grid_size']
        return (min(n-1,int(x*n/self.MAP)),min(n-1,int(y*n/self.MAP))) if 0<=x<self.MAP and 0<=y<self.MAP else None

    def count_at(self,p):return next((n for x,y,n in self.config['material'] if (x,y)==p),0)

    def edit_count(self,p,delta):
        c=copy.deepcopy(self.config);counts={(x,y):n for x,y,n in c['material']}
        counts[p]=max(0,counts.get(p,0)+delta)
        c['material']=[[x,y,n] for (x,y),n in counts.items() if n]
        self.selected=p;self.submit(c)

    def save(self):
        output_folder().mkdir(parents=True,exist_ok=True);stamp=datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        c=copy.deepcopy(self.config)
        candidates=[v for v in material(self.env) if not self.env.get_cell(v[0],v[1]).is_target_zone]
        chosen=self.selected if self.selected and any(v[:2]==list(self.selected) for v in candidates) else (candidates[0][:2] if candidates else None)
        if chosen:c['action_source']=list(chosen);c['focus_source']=list(chosen)
        c['action_type']=self.kind
        c['analysis_settings']=dict(start=self.analysis_start,objective=self.analysis_objective,
                                   seconds=self.analysis_seconds,wide_angle=self.analysis_angle,narrow_angle=self.analysis_narrow_angle,
                                   compare_hull=self.analysis_compare_hull,
                                   search_mode=self.analysis_search_mode,random_seed=self.analysis_seed,routes=self.analysis_routes,
                                   compare_wide=self.analysis_compare_wide)
        self.last_saved=output_folder()/f'scene_{stamp}.json';self.last_saved.write_text(json.dumps(c,indent=2))
        pygame.image.save(self.screen,str(self.last_saved.with_suffix('.png')))
        self.last_saved.with_suffix('.log.txt').write_text(self.log,encoding='utf8')
        self.status='Saved scene + screenshot in '+('Saved Scenarios.' if FROZEN else 'interactive_saved.')

    def command(self,key):
        if key.startswith('replay_method:'):
            self.open_replay(key.split(':')[1]);return
        if key=='replay_refresh':
            if self.replay:self.open_replay(self.replay.method)
            return
        if key=='replay_play':
            if self.replay:
                if self.replay.index==len(self.replay.frames)-1:self.replay.index=0
                self.replay_playing=not self.replay_playing;self.replay_next_tick=pygame.time.get_ticks()+900
            return
        if key in ['replay_previous','replay_next','replay_first','replay_last']:
            if self.replay:
                self.replay_playing=False
                if key=='replay_first':self.replay.index=0
                elif key=='replay_last':self.replay.index=len(self.replay.frames)-1
                else:self.replay.move(1 if key=='replay_next' else -1)
            return
        if key=='replay_all':self.replay_all=not self.replay_all;return
        if key=='replay_heat':self.replay_heat=not self.replay_heat;return
        # Analysis controls remain available while an ordinary scene rebuild is
        # pending; none of these controls submits optimization automatically.
        if key=='analysis_page':
            self.replay_playing=False;self.page='scene' if self.page=='analysis' else 'analysis';return
        if key=='analysis_parameters':self.page='analysis_settings';return
        if key=='deployment_page':self.page='scene' if self.page=='deployment' else 'deployment';self.deployment_focus=None;return
        if key.startswith('deployment_focus:'):self.deployment_focus=key.split(':')[1];self.deployment_replace=True;return
        if key=='parameter_group':self.parameter_group=(self.parameter_group+1)%3;return
        if key=='analyze':self.page='analysis';self.start_analysis();return
        if key=='cancel_analysis':
            if self.analysis:self.analysis.cancel()
            return
        if key=='save_analysis':
            try:self.save_analysis()
            except Exception as ex:self.analysis_error='Could not save report: '+str(ex)
            return
        if key=='analysis_objective':
            self.analysis_objective='pushing' if self.analysis_objective=='total' else 'total';return
        if key=='analysis_budget':
            values=[10,30,60,120]
            self.analysis_seconds=values[(values.index(self.analysis_seconds)+1)%len(values)] if self.analysis_seconds in values else 30
            return
        if key in ['analysis_angle_down','analysis_angle_up']:
            self.command('param:target_angle_tolerance:'+('-1' if key.endswith('down') else '1'));return
        if key in ['analysis_narrow_down','analysis_narrow_up']:
            self.analysis_narrow_angle=max(0,min(5,self.analysis_narrow_angle+(-1 if key.endswith('down') else 1)));return
        if key=='analysis_hull_compare':self.analysis_compare_hull=not self.analysis_compare_hull;return
        if key=='analysis_source_view':self.analysis_view_hull=not self.analysis_view_hull;return
        if key=='analysis_wide_view':self.analysis_view_wide_target=not self.analysis_view_wide_target;return
        if key=='analysis_value_view':self.analysis_independent_view=not self.analysis_independent_view;return
        if key=='analysis_search_mode':
            modes=['hybrid','annealing','bound']
            self.analysis_search_mode=modes[(modes.index(self.analysis_search_mode)+1)%len(modes)] if self.analysis_search_mode in modes else 'hybrid'
            return
        if key=='analysis_seed':self.analysis_seed+=1;return
        if key=='analysis_routes':
            if self.analysis_compare_wide:self.analysis_compare_wide=False;self.analysis_routes='target'
            elif self.analysis_routes=='target':self.analysis_routes='target_highway'
            else:self.analysis_compare_wide=True
            return
        if key=='analysis_start':self.mode='analysis_start';return
        if self.page=='replay':return  # Read-only snapshot: no Enter pushes, edits or scene saves.
        if self.future:return
        if key=='pickup_rule':
            c=copy.deepcopy(self.config)
            c['pickup_mode']='waypoints' if c.get('pickup_mode','cell_intersections')=='cell_intersections' else 'cell_intersections'
            self.show_reused=False;self.submit(c);return
        if key=='penalty_mode' or key.startswith('penalty:'):
            c=copy.deepcopy(self.config);settings=penalty_settings(c)
            if key=='penalty_mode':settings['mode']=MODES[(MODES.index(settings['mode'])+1)%len(MODES)]
            else:
                _,field,direction=key.split(':')
                settings[field]=round(max(0.,settings[field]+int(direction)*.25),5)
            c['action_penalties']=settings
            self.history.append(copy.deepcopy(self.config));self.config=c
            self.status='Setup penalty updated. Press Analyze to recalculate sequences.'
            return  # Setup fees affect sequencing only; no scene rebuild needed.
        if key.startswith('deployment:'):
            try:
                action=key.split(':')[1]
                if action in ['count_down','count_up','seed_down','seed_up','cells_down','cells_up']:
                    field=action.split('_')[0];field='count' if field=='count' else field
                    step=5 if field in ('count','cells') else 1
                    value=int(self.deployment_fields[field])+(-step if action.endswith('down') else step)
                    self.deployment_fields[field]=str(max(5 if field=='cells' else 0,value));return
                c=copy.deepcopy(self.config)
                if action=='clear':c['material']=[];self.selected=None
                elif action=='generate':c=deploy(c,int(self.deployment_fields['count']),int(self.deployment_fields['seed']));self.selected=None
                elif action=='grid':
                    n=int(self.deployment_fields['cells']);start=tuple(v*n/c['grid_size'] for v in self.analysis_start)
                    self.selected=None;self.submit(regrid(c,n),start_position=start);return
                elif action=='shape':
                    shape=c['target'].get('preset',c['target'].get('shape','circle'))
                    c=set_shape(c,SHAPES[(SHAPES.index(shape)+1)%len(SHAPES)] if shape in SHAPES else 'circle')
                elif action in ['smaller','larger']:c=resize_target(c,1/1.1 if action=='smaller' else 1.1)
                elif action=='reset':c=copy.deepcopy(self.initial)
                self.submit(c)
            except (ValueError,TypeError) as ex:self.status=str(ex)
            return
        if key=='page':self.page='settings' if self.page=='scene' else 'scene';return
        if key=='display_page':self.page='display' if self.page=='scene' else 'scene';return
        if key=='scope_lines':self.scope_lines=not self.scope_lines;return
        if key=='scope':
            if not self.scope:self.scope=True;self.scope_all=False
            elif not self.scope_all:self.scope_all=True
            else:self.scope=False;self.scope_all=False
            return
        if key=='paths':self.paths={'off':'selected','selected':'all','all':'off'}[self.paths];return
        if key=='vectors':self.vectors=not self.vectors;return
        if key=='updates':
            self.show_updates=not self.show_updates
            if self.show_updates:self.show_reused=False
            return
        if key=='visibility_only':
            self.heat=False;self.paths='off';self.vectors=False;self.show_updates=False
            self.scope=True;self.scope_all=False;self.kind='target';return
        if key=='reused':
            self.show_reused=not self.show_reused if self.reused_paths_unavailable() is None else False
            return
        if key=='spill':
            c=copy.deepcopy(self.config);s=c.setdefault('spillage',{});s['enabled']=not s.get('enabled',False)
            self.submit(c);return
        if key=='dynamic':
            c=copy.deepcopy(self.config);p=c['planner'];mode='dynamic' if p.get('target_visibility_mode','fixed')=='fixed' else 'fixed'
            p['target_visibility_mode']=p['highway_visibility_mode']=mode;self.submit(c);return
        if key.startswith('param:'):
            _,name,direction=key.split(':');label,default,step,lo,hi=self.PARAMETERS[name]
            c=copy.deepcopy(self.config);section=c.setdefault('spillage' if name in ['factor','threshold'] else 'planner',{})
            value=section.get(name,default)
            if name=='highway_max_path_length_factor':
                # Minus from 1 -> Unlimited; plus from Unlimited -> 1.
                section[name]=(lo if int(direction)>0 else hi) if value is None else (
                    None if value+int(direction)*step<lo else round(min(hi,value+int(direction)*step),5))
            else:section[name]=round(max(lo,min(hi,value+int(direction)*step)),5)
            if name=='highway_heat_weight':section['highway_distance_weight']=round(1-section[name],5)
            if name=='dynamic_visibility_min_angle':section['dynamic_visibility_max_angle']=max(section.get('dynamic_visibility_max_angle',60),section[name])
            if name=='dynamic_visibility_max_angle':section['dynamic_visibility_min_angle']=min(section.get('dynamic_visibility_min_angle',30),section[name])
            self.submit(c);return
        if key in ['piles','target','add','erase']:self.mode=key
        elif key in ['target_path','highway_path']:self.kind='target' if key=='target_path' else 'highway'
        elif key=='heat':self.heat=not self.heat
        elif key=='run':
            if self.selected:self.submit(self.config,action=True)
            else:self.status='Select an occupied pile first.'
        elif key=='undo' and self.history:
            self.submit(self.history.pop(),remember=False)
        elif key=='reset':self.submit(self.initial)
        elif key=='save' and self.env:self.save()
        elif key=='load':
            saved=sorted(output_folder().glob('scene_*.json'))
            if saved:
                c=json.loads(saved[-1].read_text())
                settings=c.get('analysis_settings',{})
                self.analysis_objective=settings.get('objective',self.analysis_objective)
                self.analysis_seconds=settings.get('seconds',self.analysis_seconds)
                self.analysis_narrow_angle=settings.get('narrow_angle',3.0)
                self.analysis_compare_hull=settings.get('compare_hull',False)
                self.analysis_search_mode=settings.get('search_mode','hybrid')
                self.analysis_seed=settings.get('random_seed',0)
                self.analysis_routes=settings.get('routes','target_highway')
                self.analysis_compare_wide=settings.get('compare_wide',False)
                d=c.get('deployment',{});self.deployment_fields.update(count=str(d.get('pebbles',sum(n for x,y,n in c['material']))),seed=str(d.get('seed',31)))
                self.submit(c,start_position=tuple(settings.get('start',self.analysis_start)))
            else:self.status='No saved scene yet.'

    def event(self,event):
        if event.type==pygame.QUIT:self.running=False;return
        if event.type==pygame.KEYDOWN:
            if self.page=='deployment' and self.deployment_focus:
                field=self.deployment_focus
                if event.key in [pygame.K_RETURN,pygame.K_ESCAPE]:self.deployment_focus=None;return
                if event.key==pygame.K_BACKSPACE:
                    self.deployment_fields[field]='' if self.deployment_replace else self.deployment_fields[field][:-1]
                    self.deployment_replace=False;return
                text=getattr(event,'unicode','')
                if text.isdigit() or (text=='-' and field=='seed' and (self.deployment_replace or not self.deployment_fields[field])):
                    if self.deployment_replace:self.deployment_fields[field]='';self.deployment_replace=False
                    self.deployment_fields[field]=(self.deployment_fields[field]+text)[-9:]
                return
            if event.key==pygame.K_ESCAPE:self.running=False
            if event.key in [pygame.K_F1,pygame.K_F2]:
                guide='SIMULATOR_QUICK_GUIDE.html' if event.key==pygame.K_F1 else 'SIMULATOR_ALGORITHM_GUIDE.html'
                webbrowser.open((SEMINAR/guide).as_uri())
            if self.page=='replay':
                keys={pygame.K_LEFT:'replay_previous',pygame.K_RIGHT:'replay_next',pygame.K_SPACE:'replay_play',
                      pygame.K_HOME:'replay_first',pygame.K_END:'replay_last'}
                if event.key in keys:self.command(keys[event.key])
                return
            mapping={pygame.K_RETURN:'run',pygame.K_t:'target_path',pygame.K_h:'highway_path',pygame.K_v:'heat',pygame.K_u:'undo',pygame.K_s:'save',pygame.K_l:'load'}
            if event.key in mapping:self.command(mapping[event.key])
        if event.type==pygame.MOUSEBUTTONDOWN and event.button==1:
            for rect,key,_ in self.buttons:
                if rect.collidepoint(event.pos):self.command(key);return
        if self.page=='replay':return
        if self.future:return
        if event.type==pygame.MOUSEBUTTONDOWN:
            pos=event.pos
            p=self.cell_at(pos)
            if p is None:return
            if event.button==3:self.edit_count(p,-self.count_at(p));return
            if event.button!=1:return
            if self.mode=='analysis_start':
                self.analysis_start=(p[0]+.5,p[1]+.5);self.mode='piles';return
            if self.mode=='target':self.drag=('target',p)
            elif self.mode=='add':self.edit_count(p,1)
            elif self.mode=='erase':self.edit_count(p,-self.count_at(p))
            elif self.count_at(p):self.selected=p;self.drag=('pile',p)
            else:
                self.selected=None;self.drag=None
                self.status='Preview cleared. Select another occupied cell.'
        elif event.type==pygame.MOUSEBUTTONUP and event.button==1 and self.drag:
            kind,origin=self.drag;self.drag=None;p=self.cell_at(event.pos)
            if p is None:return
            if kind=='pile' and p!=origin:
                self.selected=p;self.submit(moved(self.config,origin,p))
            elif kind=='target':
                try:self.submit(move_target(self.config,[v*self.config['grid_size']/self.MAP for v in event.pos]))
                except ValueError as ex:self.status=str(ex)
        elif event.type==pygame.MOUSEWHEEL:
            p=self.cell_at(pygame.mouse.get_pos())
            if p is None:return
            if self.mode=='target':
                try:self.submit(resize_target(self.config,1.1**event.y))
                except ValueError as ex:self.status=str(ex)
            else:self.edit_count(p,event.y)

    def text(self,words,x,y,color=(220,229,239),small=False):
        self.screen.blit((self.small if small else self.font).render(str(words),True,color),(x,y))

    def wrap(self,words,y,color=(220,229,239)):
        line=''
        for word in words.split():
            candidate=(line+' '+word).strip()
            if self.font.size(candidate)[0]>self.PANEL-32:
                self.text(line,self.MAP+16,y,color);y+=23;line=word
            else:line=candidate
        self.text(line,self.MAP+16,y,color);return y+27

    def draw_target(self,config,size,color):
        polygon=target_polygon(config)
        for ring in [polygon.exterior,*polygon.interiors]:
            points=[(round(x*size),round(y*size)) for x,y in ring.coords]
            if len(points)>2:pygame.draw.lines(self.screen,color,True,points,3)

    def draw_deployment(self):
        x=self.MAP+16
        def button(key,label,left,top,width=175):
            rect=pygame.Rect(left,top,width,32);pygame.draw.rect(self.screen,(51,65,85),rect,border_radius=5)
            self.text(label,left+7,top+6,small=True);self.buttons.append((rect,key,label))
        button('deployment_page','< Scene controls',x,75);button('undo','Undo deployment',x+183,75)
        button('deployment:clear','Clear all piles',x,115);button('deployment:reset','Reset original scene',x+183,115)
        for field,label,y in [('count','Pebbles',165),('seed','Seed',205),('cells','Cells per side',285)]:
            self.text(label,x,y+6,small=True)
            rect=pygame.Rect(x+144,y,126,32)
            pygame.draw.rect(self.screen,(44,111,133) if self.deployment_focus==field else (34,46,63),rect,border_radius=4)
            self.text(self.deployment_fields[field] or '_',rect.x+8,y+6,small=True)
            self.buttons.append((rect,'deployment_focus:'+field,label))
            button('deployment:'+field+'_down','-',x+280,y,34);button('deployment:'+field+'_up','+',x+324,y,34)
        button('deployment:generate','Generate new deployment',x,245,358)
        button('deployment:grid','Apply cell resolution (fixed map extent)',x,325,358)
        self.text(f"Map side: {self.config.get('world_size',self.config['grid_size']):g} | Cell edge: {cell_size(self.config):.3f} map units",x,367,small=True)
        shape=self.config['target'].get('preset',self.config['target'].get('shape','circle'))
        button('deployment:shape','Target: '+LABELS.get(shape,shape)+' (next shape)',x,395,358)
        button('deployment:smaller','Smaller target',x,435);button('deployment:larger','Larger target',x+183,435)
        self.text(f"Current: {sum(n for a,b,n in self.config['material'])} pebbles in {len(self.config['material'])} cells",x,478,small=True)
        y=self.wrap('Generate uses count and seed. Clear empties every pile; Undo restores the previous scene.',505)
        y=self.wrap('Cell resolution keeps map extent fixed. Piles snap and merge; total count is preserved.',y)
        self.wrap('Shapes start at equal area. Move target and the mouse wheel work with every shape.',y)
        self.text(self.status if len(self.status)<=52 else self.status[:49]+'...',x,724,(130,240,190),small=True)

    def draw_analysis(self):
        x=self.MAP+16
        active=bool(self.analysis and not self.analysis.done)
        def button(key,label,left,top,width=175):
            rect=pygame.Rect(left,top,width,32)
            pygame.draw.rect(self.screen,(44,111,133) if key=='analyze' else (51,65,85),rect,border_radius=5)
            self.text(label,left+7,top+6,small=True);self.buttons.append((rect,key,label))
        button('analysis_page','< Scene controls',x,75)
        button('analyze','Analyze' if not active else 'Analysis running...',x+183,75)
        button('cancel_analysis','Cancel',x,115,114)
        button('save_analysis','Report saved' if self.analysis_saved else 'Save report',x+122,115,114)
        button('analysis_routes','Compare Wide' if self.analysis_compare_wide else 'Wide + Hwy' if self.analysis_routes=='target_highway' else 'Target only',x+244,115,114)
        self.text(f'Initial rover: {self.analysis_start}',x,160,small=True)
        button('analysis_start','Set on map',x+252,153,106)
        fees_active=any(enabled_fees(self.config))
        objective_label=('total score' if self.analysis_objective=='total' else 'push score') if fees_active else ('total travel' if self.analysis_objective=='total' else 'pushing')
        button('analysis_objective','Minimize: '+objective_label,x,195)
        button('analysis_budget',f'Limit: {self.analysis_seconds:g}s / method',x+183,195)
        mode=self.config.get('planner',{}).get('target_visibility_mode','fixed')
        wide_label=f'Wide: scene angle {self.analysis_angle:g} deg' if mode=='fixed' else 'Wide: scene dynamic visibility'
        self.text(wide_label,x,242,small=True)
        if mode=='fixed':
            button('analysis_angle_down','-',x+280,234,34)
            button('analysis_angle_up','+',x+324,234,34)
        else:button('dynamic','Use fixed',x+280,234,78)
        self.text(f'Narrow half-angle: {self.analysis_narrow_angle:g} deg',x,279,small=True)
        button('analysis_narrow_down','-',x+280,271,34)
        button('analysis_narrow_up','+',x+324,271,34)
        button('analysis_parameters','Parameters (shared) >',x,308)
        button('analysis_hull_compare','Hull comparison: '+('ON' if self.analysis_compare_hull else 'off'),x+183,308)
        outdated=self.analysis_outdated()
        if self.mode=='analysis_start':note='Click a map cell to set the initial rover position.'
        elif self.analysis_error:note=self.analysis_error
        elif outdated:note='OUTDATED: results belong to the analyzed snapshot.'
        elif self.analysis and self.analysis.payload.get('error'):note=self.analysis.payload['error']
        elif self.analysis and self.analysis.cancel_at is not None:note='Cancelling...' if active else 'Cancelled; completed results retained.'
        elif active:note=('Explicit legacy sharing enabled.' if self.analysis.payload.get('sharing_enabled') else 'Independent search; sharing OFF. You can still edit.')
        elif self.analysis:note=('Explicit legacy sharing enabled; raw results retained.' if self.analysis.payload.get('sharing_enabled') else 'Independent results; sharing OFF. Analyze again after edits.')
        else:note='Press Analyze to start. Editing never starts analysis.'
        self.wrap(note,345,(255,205,120) if outdated or self.analysis_error else (130,240,190))
        methods=self.analysis_method_results()
        labels={'optimal':'Optimal sequence','time_limit':'Best found - time limit',
                'expansion_limit':'Best found - state limit','infeasible':'No complete sequence exists',
                'iteration_limit':'Best found - sample limit',
                'cancelled':'Cancelled','error':'Analysis error','waiting':'Waiting','running':'Running'}
        display_request=self.analysis.request if self.analysis else self.analysis_request()
        include_hull=display_request.get('compare_hull',False)
        compare_wide=display_request.get('compare_wide',False)
        entries=[('narrow_scope','Narrow scope'),('wide_scope','Wide scope')]
        if include_hull and self.analysis_view_hull:entries=[('narrow_hull','Narrow + hull'),('wide_hull','Wide + hull')]
        if compare_wide:
            wide='wide_target' if self.analysis_view_wide_target else 'wide_scope'
            if include_hull and self.analysis_view_hull:wide='wide_target_hull' if self.analysis_view_wide_target else 'wide_hull'
            entries[1]=(wide,'Wide target only' if self.analysis_view_wide_target else 'Wide + highways')
            button('analysis_wide_view','Wide: '+('target only' if self.analysis_view_wide_target else 'target + Hwy'),x+183 if include_hull else x,389,175 if include_hull else 358)
        if include_hull:
            button('analysis_source_view',('Sources: '+('HULL' if self.analysis_view_hull else 'ALL')) if compare_wide else 'Results: '+('HULL-ONLY sources' if self.analysis_view_hull else 'ALL sources')+' (switch)',x,389,175 if compare_wide else 358)
        for i,(name,title) in enumerate(entries):
            y=(435 if include_hull or compare_wide else 395)+i*145
            pygame.draw.rect(self.screen,(34,46,63),(x-4,y-5,366,139),border_radius=6)
            value=methods.get(name,{})
            # Titles/metrics must describe the saved request, even after settings change.
            angle=display_request['wide_angle'] if name.startswith('wide') else display_request.get('narrow_angle',0)
            actual_mode=value.get('config',display_request['config']).get('planner',{}).get('target_visibility_mode','fixed')
            is_dynamic=name.startswith('wide') and display_request.get('respect_scene_settings') and actual_mode=='dynamic'
            title+=' (dynamic)' if is_dynamic else f' ({angle:g} deg)'
            self.text(title,x+4,y)
            button('replay_method:'+name,'Replay >',x+280,y-2,76)
            status=labels.get(value.get('status'),'Not analyzed')
            if value.get('status')=='running':
                phase=value.get('phase','')
                status=('Preparing routes' if phase.startswith('Preparing') else
                        'Finding sequence' if phase.startswith('Finding') else
                        'Annealing / exploring' if phase.startswith('Annealing') else 'Searching / proving bound')
            if value.get('best') is not None:status+=f" | Improvements: {value.get('incumbent_improvements',0)}"
            if value.get('incumbent_origin')=='validated hull solution':
                status=labels.get(value.get('status'),'Best known')+' | Hull solution shared'
            self.text(status,x+4,y+22,small=True)
            fmt=lambda v:'--' if v is None else f'{v:.2f}'
            scored=any(enabled_fees(value.get('config',display_request['config'])))
            self.text(f"{'Score ' if scored else ''}Lower: {fmt(value.get('lower_bound'))}    Upper: {fmt(value.get('upper_bound'))}",x+4,y+41,small=True)
            best=value.get('best')
            if best:
                multi=sum(s.get('piles_collected',0)>1 for s in best['steps'])
                if value.get('route_mode')=='target_highway':
                    self.text(f"Target: {best['target_pushing']:.2f}  Hwy: {best['highway_pushing']:.2f}  Empty: {best['repositioning']:.2f}",x+4,y+60,small=True)
                    self.text(f"Travel: {best['total']:.2f} | Pushes: {len(best['steps'])} (Hwy: {best['highway_actions']})",x+4,y+79,small=True)
                else:
                    self.text(f"Target only: {best['pushing']:.2f}  Empty: {best['repositioning']:.2f}",x+4,y+60,small=True)
                    self.text(f"Travel: {best['total']:.2f} | Pushes: {len(best['steps'])} | Multi: {multi}",x+4,y+79,small=True)
            else:self.text('No complete sequence found yet.',x+4,y+72,small=True)
            elapsed=value.get('elapsed_seconds',0)
            if value.get('status')=='running' and self.analysis:
                elapsed=max(elapsed,time.monotonic()-self.analysis.payload.get('method_started_monotonic',time.monotonic()))
            if scored and best:
                score=objective_value(best,value.get('objective',display_request['objective']))
                self.text(f"Fees: {best.get('penalties',0):.2f} | Score: {score:.2f} | {elapsed:.1f}s",x+4,y+98,small=True)
            else:self.text(f"{elapsed:.1f}s | Samples: {value.get('stochastic_completions',0)} | Uphill: {value.get('worse_moves_accepted',0)} | States: {value.get('expanded_states',0)}",x+4,y+98,small=True)
            lower=value.get('lower_bound');upper=value.get('upper_bound')
            if lower is not None and upper is not None:
                gap=max(0.,upper-lower);relative=100*gap/abs(upper) if upper else 0.
                self.text(f"Bound gap: {relative:.1f}% | {'Score' if scored else 'Distance'} gap <= {gap:.2f}",x+4,y+116,small=True)
            else:self.text('Gap: unavailable until bounds exist',x+4,y+116,small=True)
            if value.get('status')=='running':
                # Moving pulse, NOT a percentage of an unknown search space.
                phase=pygame.time.get_ticks()/250
                pygame.draw.circle(self.screen,(100,225,200),(x+265,y+10),4+int(2*(1+math.sin(phase))))
        request=self.analysis.request if self.analysis else self.analysis_request()
        if not include_hull and not compare_wide:self.text('Narrow: target only | Wide: '+('target + highways' if display_request.get('routes')=='target_highway' else 'target only'),x,687,small=True)
        if self.analysis and self.analysis.payload.get('sharing_enabled'):
            button('analysis_value_view','Legacy sharing view (switch)',x,715,358)
        else:
            button('analysis_search_mode','Search: '+self.analysis_search_mode.title(),x,715)
            button('analysis_seed',f'Seed: {self.analysis_seed} (+1)',x+183,715)

    def draw_parameters(self,analysis_context=False):
        x=self.MAP+16
        def button(key,label,left,top,width=175):
            rect=pygame.Rect(left,top,width,32)
            pygame.draw.rect(self.screen,(51,65,85),rect,border_radius=5)
            self.text(label,left+7,top+6,small=True);self.buttons.append((rect,key,label))
        button('analysis_page' if analysis_context else 'page','< Analyze' if analysis_context else '< Scene controls',x,75)
        button('analyze' if analysis_context else 'scope','Analyze' if analysis_context else 'Show scope',x+183,75)
        button('spill','Spillage: '+('ON' if self.config.get('spillage',{}).get('enabled') else 'off'),x,115)
        button('dynamic','Scope: '+self.config.get('planner',{}).get('target_visibility_mode','fixed'),x+183,115)
        button('parameter_group',['Paths / visibility','Heat / spillage','Pickup / action costs'][self.parameter_group]+' (switch)',x,155,358)
        self.text('Shared scene settings; edits update both pages.',x,201,small=True)
        if self.parameter_group==2:
            pickup=self.config.get('pickup_mode','cell_intersections')=='cell_intersections'
            button('pickup_rule','Pickup: '+('any cell contact' if pickup else 'path waypoints only'),x,232,358)
            self.text('Setup penalties (equivalent map distance)',x,282,small=True)
            settings=penalty_settings(self.config)
            label={'push':'pushing actions','approach':'nonzero approaches','both':'pushes + approaches'}[settings['mode']]
            button('penalty_mode','Charge: '+label,x,308,358)
            for field,label,y in [('per_push','Per pushing action',356),('per_approach','Per nonzero approach',398)]:
                active=settings['mode'] in (('push','both') if field=='per_push' else ('approach','both'))
                self.text(f"{label}: {settings[field]:g}"+(' *' if not active else ''),x,y+6,small=True)
                button('penalty:'+field+':-1','-',x+280,y,34)
                button('penalty:'+field+':1','+',x+324,y,34)
            y=self.wrap('Zero fees keep pure distance. A complete target or highway path is one push, including the first. * Inactive in this mode.',450)
            y=self.wrap('Approach fees need nonzero empty travel. Score adds setup fees to the chosen distance objective; travel stays separate.',y)
            self.wrap('Pickup changes rebuild paths. Fees affect sequencing only. Press Analyze after edits; analysis never starts automatically.',y,(255,205,120))
            return
        names=list(self.PARAMETERS)
        paths=set(names[:7])
        names=[n for n in names if (n in paths)==(self.parameter_group==0)]
        inactive={'highway_angle_tolerance','highway_max_path_length_factor','own_path_heat_weight',
                  'heat_alignment_power','heat_radial_gate_angle_deg','highway_min_heat_ratio',
                  'highway_threshold_ratio','highway_heat_weight'}
        planner=self.config.get('planner',{})
        both=self.analysis_routes=='target_highway'
        if both:
            inactive=set()
            if planner.get('highway_visibility_mode','fixed')=='dynamic':inactive.add('highway_angle_tolerance')
        if planner.get('target_visibility_mode','fixed')=='dynamic':
            inactive.add('target_angle_tolerance')
        if planner.get('target_visibility_mode','fixed')!='dynamic' and (not both or planner.get('highway_visibility_mode','fixed')!='dynamic'):
            inactive.update(['dynamic_visibility_min_angle','dynamic_visibility_max_angle'])
        y=232
        for name in names:
            label,default,step,lo,hi=self.PARAMETERS[name]
            section=self.config.get('spillage' if name in ['factor','threshold'] else 'planner',{})
            value=section.get(name,default)
            value_label='Unlimited' if value is None else f'{value:g}'
            mark=' *' if analysis_context and name in inactive else ''
            self.text(f'{label}: {value_label}{mark}',x,y+4,small=True)
            for i,direction in enumerate([-1,1]):
                rect=pygame.Rect(x+290+i*38,y,32,26)
                pygame.draw.rect(self.screen,(51,65,85),rect,border_radius=4)
                self.text('-' if direction<0 else '+',rect.x+11,y+1)
                self.buttons.append((rect,f'param:{name}:{direction}',label))
            y+=34
        y=max(y+12,525)
        if analysis_context:
            y=self.wrap('Narrow uses target paths only. Scene scopes, heat and highways apply to Wide.',y)
            y=self.wrap('* Inactive in this mode. Spillage ON uses predicted deposits and full material updates.' if self.config.get('spillage',{}).get('enabled') else
                        '* Inactive in this mode. Wide updates heat after each push.' if both else
                        '* Inactive for target-only analysis. Select Routes: both to include heat and highway transfers.',y,(255,205,120))
        else:y=self.wrap('Target and highway length factors are independent. Heat and distance weights sum to 1.',y)
        if self.parameter_group==0:self.wrap('Highway limit: minus below 1 selects Unlimited; plus from Unlimited selects 1.',y)
        self.text(self.status if len(self.status)<=52 else self.status[:49]+'...',x,718,(130,240,190),small=True)

    def draw_replay(self):
        replay=self.replay;frame=replay.frame
        config=replay.request['config'];n=config['grid_size'];size=self.MAP/n
        x=self.MAP+16
        pygame.draw.rect(self.screen,(245,247,250),(0,0,self.MAP,self.MAP))
        heat=replay.heat() if self.replay_heat else None
        if heat is not None:
            outside=[heat[cx*n+cy] for cx in range(n) for cy in range(n)
                     if (cx,cy) not in replay.target_cells]
            low=min(outside,default=0);high=max(outside,default=0)
            for cx in range(n):
                for cy in range(n):
                    if (cx,cy) in replay.target_cells:continue
                    v=(heat[cx*n+cy]-low)/(high-low) if high>low else 0
                    pygame.draw.rect(self.screen,(int(255*v),0,int(255*(1-v))),
                                     (round(cx*size),round(cy*size),math.ceil(size),math.ceil(size)))
        for i in range(n+1):
            pygame.draw.line(self.screen,(205,212,220),(round(i*size),0),(round(i*size),self.MAP))
            pygame.draw.line(self.screen,(205,212,220),(0,round(i*size)),(self.MAP,round(i*size)))
        self.draw_target(config,size,(225,65,65))
        hull_only=replay.result.get('source_rule','all')=='hull'
        if hull_only:
            hull,eligible=replay.hull()
            points=[(p[0]*size,p[1]*size) for p in hull.exterior.coords]
            pygame.draw.lines(self.screen,(125,75,170),True,points,2)
            for cx,cy in eligible:
                pygame.draw.circle(self.screen,(125,75,170),(round((cx+.5)*size),round((cy+.5)*size)),max(10,round(size*.4)),2)
        point=lambda p:tuple(v*size for v in p)
        def line(a,b,color,width=2,dashed=False):
            a,b=point(a),point(b);length=math.dist(a,b)
            if length<.01:return
            if dashed:
                for offset in range(0,math.ceil(length),16):
                    lo=offset/length;hi=min(1,(offset+9)/length)
                    pygame.draw.line(self.screen,color,tuple(a[j]+lo*(b[j]-a[j]) for j in range(2)),tuple(a[j]+hi*(b[j]-a[j]) for j in range(2)),width)
            else:pygame.draw.line(self.screen,color,a,b,width)
            angle=math.atan2(b[1]-a[1],b[0]-a[0])
            pygame.draw.polygon(self.screen,color,[b,(b[0]-9*math.cos(angle-.45),b[1]-9*math.sin(angle-.45)),(b[0]-9*math.cos(angle+.45),b[1]-9*math.sin(angle+.45))])
        current=frame['step'] if frame['step'] is not None else (0 if replay.steps else None)
        for i,step in enumerate(replay.steps):
            if i!=current and not self.replay_all:continue
            approach=replay.approach(i)
            line(*approach,(0,140,190) if i==current else (170,200,210),3 if i==current else 1,True)
            route=[(cx+.5,cy+.5) for cx,cy in step['route_cells']]
            highway=step.get('action_type')=='highway'
            color=(190,80,230) if highway else (235,145,15)
            for a,b in zip(route,route[1:]):line(a,b,color if i==current else (205,192,160),4 if i==current else 1)
            if highway:
                end=point(step['end']);pygame.draw.circle(self.screen,(190,80,230),end,13,2)
                self.text('H',end[0]-23,end[1]+9,(190,80,230),small=True)
            label=point(step['start'])
            self.text(str(i+1),max(1,label[0]-15),max(1,label[1]-25),(80,70,45),small=True)
            if i==current:
                for cx,cy in step.get('collected_cells',[]):
                    pygame.draw.rect(self.screen,(230,155,20),(round(cx*size+1),round(cy*size+1),round(size-2),round(size-2)),2)
        if replay.result.get('spillage_enabled'):
            for cx,cy in frame.get('spill_cells',()):
                pygame.draw.rect(self.screen,(190,80,230),(round(cx*size+3),round(cy*size+3),round(size-6),round(size-6)),3)
                self.text('S',round(cx*size+5),round(cy*size+5),(160,55,200),small=True)
        for (cx,cy),count in frame['material'].items():
            center=(round((cx+.5)*size),round((cy+.5)*size))
            pygame.draw.circle(self.screen,(45,185,90),center,max(6,int(min(size*.32,8+count*2))))
            label=self.small.render(str(count),True,(0,0,0));self.screen.blit(label,label.get_rect(center=center))
        rover=tuple(round(v) for v in point(frame['position']))
        pygame.draw.circle(self.screen,(25,50,70),rover,12)
        pygame.draw.circle(self.screen,(80,220,245),rover,12,2)
        self.text('R',rover[0]-5,rover[1]-11,(230,255,255),small=True)
        rover_cell=(int(frame['position'][0]),int(frame['position'][1]))
        if frame['material'].get(rover_cell):
            badge=(min(self.MAP-13,rover[0]+20),max(12,rover[1]-18))
            pygame.draw.circle(self.screen,(45,185,90),badge,11)
            label=self.small.render(str(frame['material'][rover_cell]),True,(0,0,0))
            self.screen.blit(label,label.get_rect(center=badge))
        self.text('BEST SEQUENCE REPLAY',x,12)
        method=(f"Wide + hull ({replay.request['wide_angle']:g} deg)" if replay.method=='wide_hull' else
                f"Narrow + hull ({replay.request.get('narrow_angle',0):g} deg)" if replay.method=='narrow_hull' else
                f"Narrow scope ({replay.request.get('narrow_angle',0):g} deg)" if replay.method in ['narrow_scope','zero_scope'] else f"Wide scope ({replay.request['wide_angle']:g} deg)")
        if (replay.method.startswith('wide') and replay.request.get('respect_scene_settings') and
                replay.result.get('config',replay.request['config']).get('planner',{}).get('target_visibility_mode')=='dynamic'):
            method='Wide + hull (dynamic)' if replay.method=='wide_hull' else 'Wide scope (dynamic)'
        if replay.method.startswith('wide_target'):method='Wide target only'+(' + hull' if replay.method.endswith('_hull') else '')
        self.text(method+(' | Optimal' if replay.result.get('status')=='optimal' else ' | Best found'),x,42,small=True)
        self.buttons=[]
        def button(key,label,left,top,width=175):
            rect=pygame.Rect(left,top,width,32)
            pygame.draw.rect(self.screen,(51,65,85),rect,border_radius=5)
            self.text(label,left+7,top+6,small=True);self.buttons.append((rect,key,label))
        button('analysis_page','< Analysis results',x,75)
        button('replay_refresh','Refresh best sequence',x+183,75)
        button('replay_previous','< Previous [Left]',x,117)
        button('replay_next','Next [Right] >',x+183,117)
        button('replay_first','First [Home]',x,159,114)
        button('replay_last','Last [End]',x+122,159,114)
        button('replay_heat','Heat: '+('ON' if self.replay_heat else 'off'),x+244,159,114)
        button('replay_play','Pause [Space]' if self.replay_playing else 'Play [Space]',x,201)
        button('replay_all','All routes: '+('ON' if self.replay_all else 'off'),x+183,201)
        y=248
        original=bool(self.analysis and fingerprint(replay.request)==self.analysis.identity)
        warning='Snapshot replay; editor scene is unchanged.'
        if not original or self.analysis_outdated():warning='Snapshot replay; current scene/settings differ.'
        y=self.wrap(warning,y,(255,205,120))
        if hull_only:y=self.wrap('Purple: current hull and eligible boundary sources.',y,(200,170,235))
        phase='Initial position; first route preview'
        if frame['step'] is not None:
            step=replay.steps[frame['step']]
            phase=f"Push {frame['step']+1}/{len(replay.steps)}: "+('approach to source' if frame['phase']=='approach' else
                  f"delivered {step['objects_delivered']} objects" if step.get('delivers',True) else 'material staged on highway')
            if step.get('spilled_objects',0):phase+=f" | spill: {step['spilled_objects']}"
        y=self.wrap(phase,y,(130,240,190))
        if any(enabled_fees(replay.result.get('config',replay.request['config']))):
            best=replay.result['best'];objective=replay.result.get('objective',replay.request.get('objective','total'))
            if current is not None:
                step=replay.steps[current]
                self.text(f"Source {tuple(step['source_cell'])} | {step.get('action_type','target').title()} | {step.get('objects_collected',step['objects_delivered'])} objects",x,y,small=True);y+=26
                self.text(f"This path: {step['pushing']:.2f} | Approach: {step['repositioning']:.2f}",x,y,small=True);y+=26
                self.text(f"Setup: push {step.get('push_penalty',0):.2f} + approach {step.get('approach_penalty',0):.2f}",x,y,small=True);y+=30
            self.text('CUMULATIVE (completed phases)',x,y,small=True);y+=25
            self.text(f"Target {frame['target_pushing']:.2f} | Hwy {frame['highway_pushing']:.2f} | Empty {frame['repositioning']:.2f}",x,y,small=True);y+=25
            self.text(f"Travel: {frame['pushing']+frame['repositioning']:.2f} | Remaining: {replay.remaining()} objects",x,y,small=True);y+=25
            self.text(f"Fees: push {frame['push_penalties']:.2f} + approach {frame['approach_penalties']:.2f}",x,y,small=True);y+=25
            self.text(f"{'Total' if objective=='total' else 'Pushing'} score: {objective_value(frame,objective):.2f}",x,y,(130,240,190),small=True);y+=30
            y=self.wrap(f"Complete: {best['total']:.2f} travel; {best.get('penalties',0):.2f} fees. {'Total' if objective=='total' else 'Pushing'} score: {objective_value(best,objective):.2f}.",y)
            y=self.wrap('Blue dashed: empty travel. Orange: target push. Purple/H: highway connector/anchor.',y,(255,205,120))
            if replay.result.get('spillage_enabled'):y=self.wrap('Purple S cells: non-endpoint deposits.',y,(200,150,230))
            self.wrap('Next shows approach, then push. Refresh loads the latest best sequence; the editor scene stays unchanged.',y)
            return
        self.text(f'Frame {replay.index+1}/{len(replay.frames)}',x,y,small=True);y+=27
        if current is not None:
            step=replay.steps[current]
            piles=step.get('piles_collected')
            pickup=f"{piles} piles / " if piles is not None else ''
            y=self.wrap(f"Source: {tuple(step['source_cell'])} | {step.get('action_type','target').title()} route | Collects {pickup}{step.get('objects_collected',step['objects_delivered'])} objects",y)
            y=self.wrap(f"This push: {step['pushing']:.2f} | Approach: {step['repositioning']:.2f}",y)
        y=self.wrap(f"So far - target: {frame['target_pushing']:.2f}, highway: {frame['highway_pushing']:.2f}, empty: {frame['repositioning']:.2f}",y)
        y=self.wrap(f"Travel so far: {frame['pushing']+frame['repositioning']:.2f} | Objects outside target: {replay.remaining()}",y)
        best=replay.result['best']
        y=self.wrap(f"Complete sequence: {best['total']:.2f} total ({len(replay.steps)} pushes).",y)
        y=self.wrap('Blue dashed: empty travel. Orange: target push. Purple/H: highway connector/anchor.',y,(255,205,120))
        if replay.result.get('spillage_enabled'):y=self.wrap('Purple S cells: deposits away from the endpoint in this push.',y,(200,150,230))
        y=self.wrap('Next advances approach, then push. Piles change only after the push.',y)
        self.wrap('Chosen for the full sequence cost, not necessarily the cheapest next push. Replay stays fixed while analysis continues; Refresh loads its latest best.',y, (160,195,220))

    def draw(self):
        self.screen.fill((24,33,48));n=self.config['grid_size'];size=self.MAP/n
        if self.page=='replay' and self.replay:
            self.draw_replay();pygame.display.flip();return
        pygame.draw.rect(self.screen,'white',(0,0,self.MAP,self.MAP))
        if self.env:
            outside=[c for c in self.env.all_cells if not c.is_target_zone]
            low=min((c.heat_map for c in outside),default=0);high=max((c.heat_map for c in outside),default=0)
            for c in self.env.all_cells:
                rect=pygame.Rect(round(c.x*size),round(c.y*size),math.ceil(size),math.ceil(size))
                if self.heat and not c.is_target_zone:
                    v=(c.heat_map-low)/(high-low) if high>low else 0
                    pygame.draw.rect(self.screen,(int(255*v),0,int(255*(1-v))),rect)
                pygame.draw.rect(self.screen,(135,145,160),rect,1)
            self.draw_target(self.config,size,(255,55,55))
            if self.paths=='all':
                for source in self.env.cells_with_objects:
                    points=[((v.x+.5)*size,(v.y+.5)*size) for v in getattr(source,'best_path_'+self.kind,[]) or []]
                    if len(points)>1:pygame.draw.lines(self.screen,(165,195,225) if self.heat else (75,110,145),False,points,1)
            if self.selected:
                c=self.env.get_cell(*self.selected)
                path=getattr(c,'best_path_'+self.kind,[]) if c else []
                points=[((v.x+.5)*size,(v.y+.5)*size) for v in path or []]
                if path and self.paths!='off' and self.env.pickup_mode=='cell_intersections' and not self.env.use_spillage_model:
                    for picked in self.env.pickup_cells(path):
                        pygame.draw.rect(self.screen,(255,190,20),(round(picked.x*size+1),round(picked.y*size+1),round(size-2),round(size-2)),2)
                for a,b in (zip(points,points[1:]) if self.paths!='off' else []):
                    pygame.draw.line(self.screen,(255,190,20),a,b,3)
                    angle=math.atan2(b[1]-a[1],b[0]-a[0])
                    pygame.draw.polygon(self.screen,(255,190,20),[b,(b[0]-10*math.cos(angle-.45),b[1]-10*math.sin(angle-.45)),(b[0]-10*math.cos(angle+.45),b[1]-10*math.sin(angle+.45))])
                pygame.draw.rect(self.screen,'white' if self.heat else (25,65,115),(*[int(v*size) for v in self.selected],int(size),int(size)),3)
            for x,y,count in material(self.env):
                center=(round((x+.5)*size),round((y+.5)*size))
                pygame.draw.circle(self.screen,(0,240,70),center,max(5,min(int(size*.36),int(size*.17*count))))
                label=self.small.render(str(count),True,(0,0,0));self.screen.blit(label,label.get_rect(center=center))
            sources=self.env.cells_with_objects if self.scope_all else ([self.env.get_cell(*self.selected)] if self.selected else [])
            for source in (sources if self.scope else []):
                if source:
                    origin=((source.x+.5)*size,(source.y+.5)*size)
                    if self.kind=='target' and not source.is_target_zone:
                        angle=math.atan2(source.closest_y-source.y-.5,source.closest_x-source.x-.5)
                        degrees=self.env.target_visibility_angle(source)
                        if degrees is None:degrees=self.env.get_angle_tolerance_deg(source)
                        half=math.radians(degrees)
                        radius=source.distance_to_target*self.env.target_zone_gate_factor*size
                        points=[origin]+[(origin[0]+radius*math.cos(angle-half+2*half*i/40),origin[1]+radius*math.sin(angle-half+2*half*i/40)) for i in range(41)]
                        overlay=pygame.Surface((self.MAP,self.MAP),pygame.SRCALPHA)
                        tint=(255,255,255) if self.heat else (65,115,190)
                        pygame.draw.polygon(overlay,(*tint,8 if self.scope_all else 42),points);self.screen.blit(overlay,(0,0))
                    scope_color=(255,255,255) if self.heat else (35,85,150)
                    for info in getattr(source,'visible_cells_'+self.kind,[]):
                        c=info['cell'];center=((c.x+.5)*size,(c.y+.5)*size)
                        if self.scope_lines:pygame.draw.line(self.screen,scope_color,origin,center,1)
                        pygame.draw.circle(self.screen,scope_color,center,int(size*.46),2)
            if self.vectors:
                for source in self.env.cells_with_objects:
                    if source.is_target_zone:continue
                    vx,vy=getattr(source,'velocity_'+self.kind,(0,0))
                    if math.hypot(vx,vy)<1e-6:continue
                    a=((source.x+.5)*size,(source.y+.5)*size)
                    b=(a[0]+vx*size*.85,a[1]+vy*size*.85)
                    color=(0,245,240) if self.heat else (0,100,100)
                    pygame.draw.line(self.screen,color,a,b,2)
                    angle=math.atan2(vy,vx)
                    pygame.draw.polygon(self.screen,color,[b,(b[0]-7*math.cos(angle-.45),b[1]-7*math.sin(angle-.45)),(b[0]-7*math.cos(angle+.45),b[1]-7*math.sin(angle+.45))])
            colors={'E':(255,70,220),'D':(0,235,255),'R':(255,235,0),'U':(145,255,165),'S':(200,115,255)}
            for tag,items in self.groups.items():
                if not self.show_updates:continue
                if tag=='U' and not self.show_reused:continue
                for x,y in items:
                    rect=pygame.Rect(round(x*size+1),round(y*size+1),int(size-2),int(size-2))
                    pygame.draw.rect(self.screen,colors[tag],rect,2)
                    self.text(tag,rect.x+1,rect.y,colors[tag],small=True)
        if self.drag:
            pos=pygame.mouse.get_pos()
            pygame.draw.circle(self.screen,(255,255,255),pos,12,2)
        if self.page=='analysis' or self.mode=='analysis_start':
            pos=tuple(round(v*size) for v in self.analysis_start)
            pygame.draw.circle(self.screen,(20,40,60),pos,12)
            pygame.draw.circle(self.screen,(120,255,230),pos,12,2)
            self.text('R',pos[0]-5,pos[1]-11,(120,255,230),small=True)
        x=self.MAP+16
        header='2D ALGORITHM SIMULATOR'
        if self.page=='analysis':
            config=self.analysis.request['config'] if self.analysis else self.config
            header='ANALYZE | Spillage: '+('ON' if config.get('spillage',{}).get('enabled',False) else 'off')
        self.text(header,x,12)
        self.text('F1: User guide | F2: Algorithm and math',x,40,small=True)
        self.buttons=[]
        if self.page=='analysis':
            self.draw_analysis();pygame.display.flip();return
        if self.page=='deployment':self.draw_deployment();pygame.display.flip();return
        if self.page in ['settings','analysis_settings']:
            self.draw_parameters(self.page=='analysis_settings');pygame.display.flip();return
        options=[('piles','Move piles'),('target','Move target'),('add','Add pile'),('erase','Erase pile'),('target_path','Target path [T]'),('highway_path','Staging path [H]'),('run','Run action [Enter]'),('undo','Undo [U]'),('save','Save scene [S]'),('load','Load latest [L]'),('display_page','Display >'),('page','Parameters >'),('analysis_page','Analyze >'),('deployment_page','Deployment >')]
        if self.page=='display':
            options=[('display_page','< Scene controls'),('visibility_only','Visibility only'),('heat','Heat: '+('ON' if self.heat else 'off')),('paths','Paths: '+self.paths),('vectors','Vectors: '+('ON' if self.vectors else 'off')),('scope','Scope: '+('all' if self.scope_all else 'selected' if self.scope else 'off')),('scope_lines','Scope lines: '+('ON' if self.scope_lines else 'off')),('updates','Updates: '+('ON' if self.show_updates else 'off')),('reset','Reset scene')]
        for i,(key,label) in enumerate(options):
            rect=pygame.Rect(x+(i%2)*183,75+(i//2)*42,175,34)
            active=key==self.mode or key==self.kind+'_path'
            pygame.draw.rect(self.screen,(44,111,133) if active else (51,65,85),rect,border_radius=5)
            self.text(label,rect.x+8,rect.y+5);self.buttons.append((rect,key,label))
        if self.page=='display':
            reason=self.reused_paths_unavailable()
            rect=pygame.Rect(x,285,358,34)
            pygame.draw.rect(self.screen,(34,46,63) if reason else (51,65,85),rect,border_radius=5)
            label='Reused source paths: '+('unavailable' if reason else 'ON' if self.show_reused else 'off')
            self.text(label,x+8,291,(135,150,165) if reason else (210,220,230),small=True)
            self.buttons.append((rect,'reused',label))
            y=self.wrap('Unavailable: '+reason+'.' if reason else 'Green U outlines mark sources whose target paths were reused without recalculation.',332,(255,205,120))
            y=self.wrap('Display controls hide or reveal layers; they do not recalculate the planner.',y)
            y=self.wrap('Scope lines connects the selected source to its visible successors. Turn it OFF to keep just the cone and successor circles.',y)
            y=self.wrap('Visibility only is the starting view for the live demo. Then reveal paths, vectors and heat in order.',y)
            y=self.wrap('In Move piles mode, click an empty cell to clear the selected preview. Global layers such as all paths remain controlled here.',y)
            self.wrap(self.status,y+15,(130,240,190));pygame.display.flip();return
        y=385
        y=self.wrap('Drag to edit; wheel changes counts (or target radius). Right-click erases. Edits rebuild ALL target paths.',y)
        if self.env:
            y=self.wrap(f'Objects: {sum(v[2] for v in material(self.env))} | Grid: {n} x {n} | Selected: {self.selected}',y)
            y=self.wrap(f'Preview: {self.kind}. Heat scale: {low:.2f} to {high:.2f} (auto per state).',y)
        legend='E emptied (pink) | D changed (cyan) | R dependent (yellow) | S spill (purple). Reused cells hidden by default.'
        if self.env and self.env.pickup_mode=='cell_intersections':
            legend='E emptied | D changed | R refreshed. Orange outlines: cells collected by the previewed push.'
        if self.check and not self.check['passed']:
            legend='Selective attempt: E emptied | D changed | R searched | S spill. Display uses FULL rebuild.'
        y=self.wrap(legend,y,(255,220,120))
        description=('Cell-touch actions: FULL target refresh + verification.' if self.env and self.env.pickup_mode=='cell_intersections' else 'Actions: selective attempt + FULL verification. Heat and connectors refresh globally.')
        y=self.wrap(description,y)
        self.wrap(self.status,y,(255,164,120) if 'mismatch' in self.status.lower() else (130,240,190))
        pygame.display.flip()

    def run(self):
        try:
            while self.running:
                self.collect()
                for event in pygame.event.get():self.event(event)
                self.draw();self.clock.tick(30)
        finally:
            if self.analysis:self.analysis.close()
            self.pool.shutdown(wait=True);pygame.quit()

def main():
    global OUT
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--scenario',type=Path);p.add_argument('--self-test',action='store_true');p.add_argument('--test-output',type=Path)
    p.add_argument('--analysis-worker',nargs=2,metavar=('REQUEST','DIRECTORY'))
    p.add_argument('--analysis-self-test',action='store_true')
    a=p.parse_args()
    if a.analysis_worker:
        from analysis_job import run_worker
        run_worker(*a.analysis_worker);return
    if a.test_output:OUT=a.test_output.resolve()
    if a.analysis_self_test:
        os.environ['SDL_VIDEODRIVER']='dummy'
        from simulator_smoke import analysis_self_test
        analysis_self_test(output_folder());return
    scenario=a.scenario or (SEMINAR/'scenarios/seminar_live_55.json' if FROZEN and not a.self_test else None)
    config=json.loads(scenario.read_text(encoding='utf8')) if scenario else original_scene()
    if a.self_test:
        OUT=output_folder();os.environ['SDL_VIDEODRIVER']='dummy';OUT.mkdir(parents=True,exist_ok=True)
        assert (SEMINAR/'SIMULATOR_QUICK_GUIDE.html').exists()
        assert (SEMINAR/'SIMULATOR_ALGORITHM_GUIDE.html').exists()
        pinned=json.loads((SEMINAR/'scenarios/seminar_live_55.json').read_text())
        pinned_state=calculate(pinned)
        pinned_action=calculate(pinned,pinned_state[1],tuple(pinned['action_source']),'target')
        assert pinned_action[4]['passed']
        result=calculate(config);assert sum(v[2] for v in material(result[1]))==55
        source=next((c.x,c.y) for c in result[1].cells_with_objects if len(c.best_path_target)>1)
        before=material(result[1]);action=calculate(config,result[1],source,'target')
        assert sum(v[2] for v in material(action[1]))==55
        assert material(result[1])==before, 'Worker mutated the displayed environment'
        assert compare(action[1],build(action[0]))['passed'], 'Displayed fallback must match fresh state'
        changed=moved(config,tuple(config['material'][0][:2]),(1,1));assert sum(v[2] for v in changed['material'])==55
        changed['target']['center']=[14,12];calculate(changed)
        editor=Editor(config);editor.future.result();editor.collect();editor.selected=source;editor.draw()
        pygame.image.save(editor.screen,str(OUT/'editor_preview.png'))
        old_config=copy.deepcopy(editor.config)
        empty=next((x,y) for x in range(25) for y in range(25) if not editor.count_at((x,y)))
        editor.event(pygame.event.Event(pygame.MOUSEBUTTONDOWN,button=1,pos=(int((empty[0]+.5)*30),int((empty[1]+.5)*30))))
        assert editor.selected is None and editor.drag is None and editor.future is None
        assert editor.config==old_config
        editor.selected=source;editor.command('display_page');assert editor.page=='display'
        editor.command('scope_lines');assert not editor.scope_lines
        editor.draw();pygame.image.save(editor.screen,str(OUT/'editor_display_panel.png'))
        editor.command('display_page');assert editor.page=='scene'
        displayed=editor.env
        editor.command('visibility_only');editor.draw()
        assert not editor.heat and editor.paths=='off' and not editor.vectors
        assert editor.env is displayed and editor.future is None
        pygame.image.save(editor.screen,str(OUT/'editor_visibility_only.png'))
        editor.command('scope');assert editor.scope_all;editor.draw()
        editor.command('scope');assert not editor.scope
        editor.command('vectors');editor.command('paths');editor.draw()
        assert editor.vectors and editor.paths=='selected'
        pygame.image.save(editor.screen,str(OUT/'editor_vectors.png'))
        editor.command('paths');assert editor.paths=='all';editor.draw()
        editor.command('paths');assert editor.paths=='off'
        editor.command('heat');editor.command('updates');editor.command('vectors');editor.command('paths')
        editor.show_reused=True;editor.show_updates=False;editor.command('updates')
        assert editor.show_updates and not editor.show_reused
        # Exercise the actual mouse handlers, rather than only the model helpers.
        pos=(int((source[0]+.5)*30),int((source[1]+.5)*30))
        editor.event(pygame.event.Event(pygame.MOUSEBUTTONDOWN,button=1,pos=pos))
        editor.event(pygame.event.Event(pygame.MOUSEBUTTONUP,button=1,pos=(45,45)))
        editor.future.result();editor.collect();assert editor.count_at((1,1))>=1
        editor.command('target')
        editor.event(pygame.event.Event(pygame.MOUSEBUTTONDOWN,button=1,pos=(360,360)))
        editor.event(pygame.event.Event(pygame.MOUSEBUTTONUP,button=1,pos=(420,360)))
        editor.future.result();editor.collect();assert editor.config['target']['center']==[14,12]
        editor.command('undo');editor.future.result();editor.collect()
        assert editor.config['target']['center']==[12,12]
        editor.command('param:own_path_heat_weight:1');editor.future.result();editor.collect()
        assert editor.config['planner']['own_path_heat_weight']==.1
        editor.command('spill');editor.future.result();editor.collect()
        assert editor.env.use_spillage_model
        spill_source=next((c.x,c.y) for c in editor.env.cells_with_objects if len(c.best_path_target)>1)
        spill_action=calculate(editor.config,editor.env,spill_source,'target')
        assert sum(v[2] for v in material(spill_action[1]))==55
        editor.command('dynamic');editor.future.result();editor.collect()
        assert editor.env.target_visibility_mode=='dynamic'
        editor.selected=spill_source;editor.scope=True;editor.page='settings';editor.draw()
        pygame.image.save(editor.screen,str(OUT/'editor_parameters.png'))
        editor.page='scene'
        editor.config,editor.env,editor.groups,editor.status,editor.check,editor.log=action
        editor.draw();pygame.image.save(editor.screen,str(OUT/'editor_after_action.png'))
        editor.save();saved_path=editor.last_saved
        assert saved_path.exists() and saved_path.with_suffix('.png').exists()
        editor.command('load');editor.future.result();editor.collect()
        assert material(editor.env)==material(action[1])
        editor.pool.shutdown();pygame.quit()
        (OUT/'self_test.json').write_text(json.dumps({'initial_objects':55,'action_check':action[4],'message':action[3],
            'frozen':FROZEN,'executable':sys.executable,'asset_root':str(SEMINAR),'module_paths':{name:getattr(sys.modules.get(name),'__file__',None) for name in ['numpy','scipy','shapely','pygame','env']},
            'save_reload_passed':True,'seminar_action_passed':pinned_action[4]['passed']},indent=2))
        print('PASS: default scene, material move, target edit, action conservation, render. '+action[3])
        from simulator_smoke import analysis_self_test
        analysis_self_test(OUT)
    else:Editor(config).run()

if __name__=='__main__':main()
