"""Traffic-performance tables and headless plots; no simulator or training side effects."""
import csv
import json
import math
from pathlib import Path

import numpy as np


def _number(value):
    return float(value) if isinstance(value,(int,float)) and not isinstance(value,bool) and math.isfinite(value) else None


def episode_metric_rows(history):
    """Normalize current and older histories; missing measurements stay unknown."""
    result=[];cursor=0
    for index,episode in enumerate(history.get('episodes',[]),1):
        seconds=_number(episode.get('simulated_seconds'));start=episode.get('training_step_start',cursor)
        end=episode.get('training_step_end',start+episode.get('steps',0));cursor=end
        reward=_number(episode.get('return_sum'));arrivals=_number(episode.get('arrivals'))
        choices=episode.get('choice_steps',0);greedy=episode.get('greedy_choice_steps',0)
        row=dict(run_id=history.get('validation_run_id',''),episode=episode.get('index',index),seed=episode.get('seed'),
                 completed=bool(episode.get('completed')),training_step_start=start,training_step_end=end,
                 simulation_seconds=seconds,max_vehicles=episode.get('max_vehicles'),
                 mean_stopped_s=episode.get('mean_stopped_s'),max_stopped_s=episode.get('max_stopped_s'),
                 current_mean_stop_s=episode.get('current_mean_stop_s'),current_max_stop_s=episode.get('current_max_stop_s'),
                 camera_stopped_vehicle_seconds=episode.get('camera_stopped_vehicle_seconds'),
                 reward_cost_per_s=-reward/seconds if reward is not None and seconds else None,
                 arrivals=arrivals,throughput_per_hour=arrivals*3600/seconds if arrivals is not None and seconds else None,
                 requested_spawns=episode.get('requested_spawns'),inserted_spawns=episode.get('inserted_spawns'),
                 active_vehicles=episode.get('active_vehicles'),
                 removed_open_junction_vehicles=episode.get('removed_open_junction_vehicles'),
                 physical_collisions=episode.get('physical_collisions'),
                 voluntary_hold_fraction=episode.get('voluntary_holds',0)/choices if choices else None,
                 greedy_hold_fraction=episode.get('greedy_voluntary_holds',0)/greedy if greedy else None,
                 epsilon_start=episode.get('epsilon_start'),epsilon_end=episode.get('epsilon_end'),
                 mean_ddqn_loss=episode.get('loss_total',0)/episode['updates'] if episode.get('updates') else None,
                 queued_but_unserved_groups=episode.get('queued_but_unserved_groups'))
        result.append(row)
    return result


def _write_csv(path,rows):
    if not rows:return
    with path.open('w',newline='',encoding='utf-8') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(dict.fromkeys(k for row in rows for k in row)))
        writer.writeheader()
        for row in rows:
            writer.writerow({k:json.dumps(v) if isinstance(v,(dict,list,tuple)) else v for k,v in row.items()})


def _values(rows,key):
    return np.asarray([np.nan if _number(r.get(key)) is None else float(r[key]) for r in rows])


def _line(axis,x,rows,key,label=None,**kwargs):
    y=_values(rows,key)
    if np.isfinite(y).any():axis.plot(x,y,marker='o',markersize=3,label=label,**kwargs)
    return y


def _finish_axis(axis,title,xlabel,ylabel):
    axis.set(title=title,xlabel=xlabel,ylabel=ylabel);axis.grid(alpha=.2)
    if not axis.lines:
        axis.text(.5,.5,'Not recorded',ha='center',va='center',transform=axis.transAxes)
        axis.set_xticks([]);axis.set_yticks([])
    if axis.get_legend_handles_labels()[1]:axis.legend(fontsize=8)


def validation_metric_rows(records,stage):
    result=[]
    for record in records:
        episodes=record.get('episodes',[])
        def mean(key):
            values=[_number(e.get(key)) for e in episodes];values=[v for v in values if v is not None]
            return sum(values)/len(values) if values else None
        choices=sum(e.get('choice_steps',0) for e in episodes)
        seconds=sum(e.get('simulation_seconds',0) for e in episodes)
        result.append(dict(stage=stage,checkpoint=record.get('epoch',record.get('step')),
            mean_stopped_s=record.get('mean_stopped_s'),max_stopped_s=record.get('worst_max_stopped_s'),
            throughput_per_hour=record.get('total_arrivals',0)*3600/seconds if seconds else None,
            camera_stopped_vehicle_seconds=mean('camera_stopped_vehicle_seconds'),
            reward_cost_per_s=record.get('mean_reward_cost_per_s'),
            voluntary_hold_fraction=sum(e.get('voluntary_holds',0) for e in episodes)/choices if choices else None,
            arrivals=record.get('total_arrivals'),removed_open_junction_vehicles=record.get('total_removals'),
            validation_episodes=len(episodes)))
    return result


def save_training_performance(live=None,offline=None,output_dir='.',show=False,display_state=None):
    """Save raw-point charts/CSV and optionally update notebook image slots in place."""
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    live=live or {};offline=offline or {};root=Path(output_dir);root.mkdir(parents=True,exist_ok=True)
    artifacts=[]
    panels=[('mean_stopped_s','Average accumulated vehicle stop','Seconds / vehicle'),
            ('max_stopped_s','Maximum accumulated vehicle stop','Seconds'),
            ('throughput_per_hour','Completed-trip throughput','Vehicles / simulated hour'),
            ('camera_stopped_vehicle_seconds','Total camera-visible stopped time','Stopped vehicle-seconds'),
            ('reward_cost_per_s','Physical traffic cost rate','Cost / simulated second'),
            ('current_max_stop_s','Current max wait since last light','Seconds')]
    def save_panels(rows,xlabel,title,name,partial=False,records=None):
        fig=Figure(figsize=(13,7.5),layout='constrained');FigureCanvasAgg(fig);axes=fig.subplots(2,3).reshape(-1)
        x=[r.get('episode',r.get('checkpoint')) for r in rows]
        for axis,(key,caption,unit) in zip(axes,panels):
            if key=='current_max_stop_s' and records is not None:
                key,caption,unit='voluntary_hold_fraction','Voluntary Hold (switch eligible)','Fraction (0-1)'
            y=_line(axis,x,rows,key,label='Current maximum' if key=='current_max_stop_s' else None)
            if key=='current_max_stop_s':
                _line(axis,x,rows,'current_mean_stop_s',label='Current mean')
                caption='Current wait since last light'
            if records is not None and key in ('mean_stopped_s','camera_stopped_vehicle_seconds','reward_cost_per_s'):
                seeds=sorted({e['seed'] for r in records for e in r.get('episodes',[])})
                for seed in seeds:
                    points=[next((e for e in r.get('episodes',[]) if e['seed']==seed),{}) for r in records]
                    _line(axis,x,points,key,alpha=.25,linewidth=.8)
            if partial:
                missing=[i for i,r in enumerate(rows) if not r['completed'] and np.isfinite(y[i])]
                if missing:axis.scatter(np.asarray(x)[missing],y[missing],marker='x',s=65,color='crimson',label='Partial episode')
            _finish_axis(axis,caption,xlabel,unit)
        fig.suptitle(title,fontsize=12);path=root/name;fig.savefig(path,dpi=150);artifacts.append(path);fig.clear()
    episodes=episode_metric_rows(live)
    if episodes:
        _write_csv(root/'live_episode_metrics.csv',episodes)
        save_panels(episodes,'Training simulation episode',
            'Exploratory training episodes: traffic settings vary; use fixed-seed validation to judge policy improvement',
            'training_episode_performance.png',partial=True)
        fig=Figure(figsize=(11,6.5),layout='constrained');FigureCanvasAgg(fig);axes=fig.subplots(2,2).reshape(-1)
        x=[r['episode'] for r in episodes]
        for axis,series,title,ylabel in [
            (axes[0],[('max_vehicles','Vehicle cap')],'Training traffic conditions','Vehicles'),
            (axes[1],[('epsilon_end','Exploration probability'),('voluntary_hold_fraction','All voluntary Holds'),('greedy_hold_fraction','Greedy voluntary Holds')],'Exploration and Hold preference','Fraction (0-1)'),
            (axes[2],[('removed_open_junction_vehicles','Cleanup removals'),('physical_collisions','Physical collisions')],'Removals and collisions','Events'),
            (axes[3],[('mean_ddqn_loss','Mean episode DDQN loss')],'Learning loss (not a traffic score)','Loss')]:
            for key,label in series:_line(axis,x,episodes,key,label=label)
            _finish_axis(axis,title,'Training simulation episode',ylabel)
        fig.suptitle('Training context: changes in demand, exploration and cleanup affect episode comparisons',fontsize=12)
        path=root/'training_episode_context.png';fig.savefig(path,dpi=150);artifacts.append(path);fig.clear()
    for records,stage,xlabel,name in [
        (offline.get('traffic_validation',[]),'offline_cql','Offline CQL epoch','cql_epoch_performance.png'),
        (live.get('validation_rollouts',[]),'live_ddqn','Live training step','greedy_validation_performance.png')]:
        if not records:continue
        rows=validation_metric_rows(records,stage);_write_csv(root/(stage+'_validation_metrics.csv'),rows)
        per_seed=[dict(stage=stage,checkpoint=r.get('epoch',r.get('step')),**e) for r in records for e in r.get('episodes',[])]
        _write_csv(root/(stage+'_validation_per_seed.csv'),per_seed)
        save_panels(rows,xlabel,'Greedy Native validation: fixed seeds and traffic settings, exploration = 0\nMaximum stop is the worst across seeds; faint lines show individual seeds',name,records=records)
    summary=dict(training_episodes=len(episodes),complete_episodes=sum(r['completed'] for r in episodes),
                 partial_episodes=sum(not r['completed'] for r in episodes),
                 offline_validation_checkpoints=len(offline.get('traffic_validation',[])),
                 live_validation_checkpoints=len(live.get('validation_rollouts',[])),
                 exported_live_step=live.get('exported_live_step'),
                 offline_selected_epoch=offline.get('selected_epoch'),
                 figures=[p.name for p in artifacts])
    for stage,records in [('offline_cql',offline.get('traffic_validation',[])),('live_ddqn',live.get('validation_rollouts',[]))]:
        if records:
            first,last=records[0],records[-1];best=min(records,key=lambda r:r['mean_reward_cost_per_s'])
            summary[stage]=dict(first_checkpoint=first.get('epoch',first.get('step')),
                last_checkpoint=last.get('epoch',last.get('step')),best_cost_checkpoint=best.get('epoch',best.get('step')),
                mean_stop_first_s=first.get('mean_stopped_s'),mean_stop_last_s=last.get('mean_stopped_s'),
                worst_max_first_s=first.get('worst_max_stopped_s'),worst_max_last_s=last.get('worst_max_stopped_s'),
                cost_per_s_first=first['mean_reward_cost_per_s'],cost_per_s_last=last['mean_reward_cost_per_s'])
    (root/'performance_summary.json').write_text(json.dumps(summary,indent=2),encoding='utf-8')
    if show and artifacts:
        try:
            from IPython import get_ipython
            from IPython.display import Image,display
            if get_ipython() is not None:
                handles=display_state if display_state is not None else {}
                for path in artifacts:
                    picture=Image(data=path.read_bytes(),format='png')
                    if path.name in handles:handles[path.name].update(picture)
                    else:handles[path.name]=display(picture,display_id=True)
        except ImportError:pass
    return summary
