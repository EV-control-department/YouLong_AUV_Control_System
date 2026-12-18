#!/usr/bin/env python3
"""Audit a full route using episode evidence and wall-clock dispatch times."""
import argparse
from collections import defaultdict
from datetime import datetime
import json
import math
from pathlib import Path
import re
import time


def summarize(run, episode):
    log = (run/'agent.log').read_text()
    records = [json.loads(line) for line in (episode/'decisions.jsonl').read_text().splitlines() if line.strip()]
    start = re.search(r'\[([0-9]+\.[0-9]+)\].*mission bootstrap: start completed', log)
    dispatch = {int(n)-1: float(t) for t,n in re.findall(
        r'\[([0-9]+\.[0-9]+)\].*\[agent\]: \[(\d+)/\d+\]', log)}
    final = bool(records and records[-1].get('kind') == 'final')
    end = datetime.fromisoformat(records[-1]['ts'].replace('Z','+00:00')).timestamp() if final else time.time()
    skills = defaultdict(lambda: dict(calls=0, wall_s=0.))
    alignments, contacts, failures = [], [], []
    for r in records:
        call, result = r.get('skill_call', {}), r.get('skill_result', {})
        name = call.get('skill')
        if name:
            skills[name]['calls'] += 1
            t = dispatch.get(r['mission_step'])
            if t:
                skills[name]['wall_s'] += datetime.fromisoformat(r['ts'].replace('Z','+00:00')).timestamp()-t
            if not result.get('success'): failures.append(dict(step=r['mission_step'], skill=name, result=result))
        if name == 'align_to_class' and result.get('success'):
            alignments.append(result.get('data', {}))
        contact = result.get('data', {}).get('contact')
        if contact: contacts.append(contact)
    latest = records[-1] if records else {}
    obs = latest.get('execution_observation') or latest.get('observation') or {}
    g = obs.get('mission_guard', {})
    actual_final = latest.get('parsed_action', {}).get('final', {})
    milestones = []
    previous_count = 0
    last_cross = None
    for record in records:
        state = record.get('execution_observation') or record.get('observation') or {}
        context = state.get('mission_guard', {})
        count = context.get('gate_traversals', 0)
        if count > previous_count:
            pose = state['pose']; ox,oy,oz,angle = pose['origin']; a=math.radians(angle)
            milestones.append(dict(count=count, step=record['mission_step'],
                map_pose=[ox+math.cos(a)*pose['x']-math.sin(a)*pose['y'],
                          oy+math.sin(a)*pose['x']+math.cos(a)*pose['y'],
                          oz+pose['z'], (angle+pose['yaw']+180)%360-180],
                prior_cross_step=last_cross.get('mission_step') if last_cross else None,
                prior_cross_success=last_cross.get('skill_result',{}).get('success') if last_cross else False,
                entry_authority=(last_cross.get('execution_observation',{}).get('mission_guard',{}).get('entry_authority')
                                 if last_cross else None)))
        previous_count = count
        if context.get('phase') == 'cross' and record.get('skill_call',{}).get('skill') in ('move_body','nudge_body'):
            last_cross=record
    return dict(run=str(run), episode=str(episode), final=final, final_decision=actual_final,
        elapsed_s=round(end-float(start[1]),2) if start else None,
        phase=g.get('phase'), gate_traversals=g.get('gate_traversals'),
        blue_hover_checkpoints=g.get('blue_hover_checkpoints'),
        flare_completed=g.get('flare_sequence', {}).get('completed'),
        steps=len(records), actions=sum(v['calls'] for v in skills.values()),
        model_calls=sum(r.get('inference',{}).get('called', True) for r in records),
        macro_choices=sum(bool(r.get('macro_choice')) for r in records),
        executed_macro_entries=sum(bool(r.get('macro_choice')) and r.get('local_substep',False)
                                   and r.get('skill_call',{}).get('skill') != 'hold'
                                   for r in records),
        local_continuations=sum(r.get('local_substep',False) and not r.get('macro_choice') for r in records),
        model_latency_s=round(sum(r.get('inference',{}).get('latency_ms',0) for r in records)/1000,2),
        guard_overrides=sum(bool(r.get('guard_override')) for r in records),
        skills=dict(skills), alignments=alignments, contacts=contacts, failures=failures,
        gate_reviews=[r['gate_review'] for r in records if r.get('gate_review')],
        gate_milestones=milestones,
        final_hold_verified=bool(final and len(records)>1 and records[-2].get('skill_call',{}).get('skill')=='hold'
                                 and records[-2].get('skill_result',{}).get('success')))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('episode', type=Path)
    parser.add_argument('--output', type=Path)
    args=parser.parse_args()
    result=summarize(args.run,args.episode)
    if args.output: args.output.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2))


if __name__ == '__main__': main()
