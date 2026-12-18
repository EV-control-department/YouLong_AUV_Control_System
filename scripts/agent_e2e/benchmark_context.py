#!/usr/bin/env python3
"""Replay saved observations to compare prompts without moving the vehicle."""
import argparse
from copy import deepcopy
import json
from pathlib import Path
import statistics

import yaml

from uv_agent.backend import BackendConfig, OpenAIBackend
from uv_agent.mission_guard import GUARDED_SKILLS
from uv_agent.prompts import build_messages, RESPONSE_FORMAT_JSON_OBJECT
from uv_agent.protocol import Action, parse_llm_output
from uv_agent.skills import build_catalog


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('episode', type=Path)
    parser.add_argument('--steps', type=int, nargs='+', default=[2, 10])
    parser.add_argument('--repeats', type=int, default=3)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    config = yaml.safe_load(Path('workspace_auv/src/uv_agent/config/agent_backend.yaml').read_text())
    cfg = BackendConfig.from_env('online', config['online'], config['output'])
    cfg.max_retries = 0
    backend = OpenAIBackend(cfg)
    catalog = [s for s in build_catalog(available_only=True) if s['name'] in GUARDED_SKILLS]
    records = [json.loads(line) for line in (args.episode/'decisions.jsonl').read_text().splitlines()]
    rows = []
    try:
        for step in args.steps:
            record = records[step]
            images = [(args.episode/record['images'][role]).read_bytes() for role in ('front', 'down')]
            for repeat in range(args.repeats):
                # Interleave AB / BA to reduce order/cache/load bias.
                for compact in ([False, True] if repeat % 2 == 0 else [True, False]):
                    obs = deepcopy(record['observation'])
                    obs.pop('visual_assessment', None)  # Produced AFTER the original request.
                    obs['compact_context'] = compact
                    response = backend.chat(build_messages(obs, images, catalog, history=records[max(0,step-5):step]),
                                            response_format=RESPONSE_FORMAT_JSON_OBJECT)
                    parsed = parse_llm_output(response.text, catalog)
                    row = dict(step=step, phase=obs['mission_guard']['phase'], repeat=repeat,
                               compact=compact, ok=response.ok, action_valid=isinstance(parsed, Action),
                               latency_ms=response.latency_ms, usage=response.usage_summary(),
                               skill=getattr(parsed, 'skill', None), model=response.model)
                    rows.append(row)
                    args.output.write_text(json.dumps(dict(samples=rows), indent=2)+'\n')
                    print(json.dumps(row), flush=True)
    finally:
        backend.close()
    summaries = []
    for step in args.steps:
        for compact in (False, True):
            group = [r for r in rows if r['step']==step and r['compact']==compact]
            summaries.append(dict(step=step, compact=compact, samples=len(group),
                median_latency_ms=statistics.median(r['latency_ms'] for r in group),
                max_latency_ms=max(r['latency_ms'] for r in group),
                median_prompt_tokens=statistics.median(r['usage'].get('prompt_tokens',0) for r in group),
                valid_actions=sum(r['action_valid'] for r in group)))
    args.output.write_text(json.dumps(dict(samples=rows, summaries=summaries), indent=2)+'\n')
    print(json.dumps(summaries), flush=True)


if __name__ == '__main__':
    main()
