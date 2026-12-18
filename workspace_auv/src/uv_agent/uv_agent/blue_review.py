"""Focused, image-only verification of executive blue-drum sightings."""
from dataclasses import replace
import hashlib
import json
import math
from .backend import OpenAIBackend
from .prompts import image_to_data_url, RESPONSE_FORMAT_JSON_OBJECT
from .protocol import extract_json

VERSION='2026-10-22.1'
PROMPT='''Classify this underwater DOWN camera image independently. Look only at actual geometry. Target: a physical blue cylindrical barrel/drum, including a partial curved rim at an image edge. Blue colour alone does not identify a barrel. Pool tiles and straight lane stripes are flat floor markings. A blurred angular rectangle on the floor can be the vehicle shadow; a shadow has floor tiles visible through it and is not a barrel. A visible barrel has a curved rim or cylindrical side. Do not confuse the desired target with a blue patch. Return JSON: {"kind":"blue_barrel|vehicle_shadow|pool_markings|other|uncertain","visible":boolean,"reason":"one sentence describing the geometry","center":[u,v],"clipped":boolean,"edge":"top|bottom|left|right|none","overhead":boolean,"certainty":"high|medium|low"}. Coordinates refer to the entire single image. overhead requires a full barrel centred within 0.12 of the image centre. If no barrel is visible, center may be null and overhead=false. Be honest when absent.'''


def review_backend(primary):
    if not isinstance(primary,OpenAIBackend):return None
    body=dict(primary.config.extra_body or {})
    body['enable_thinking']=False
    return OpenAIBackend(replace(primary.config,timeout_s=15.,max_retries=0,
                                 max_tokens=384,temperature=.1,extra_body=body))


def parse_review(text, *, allow_clipped=False):
    raw=json.loads(extract_json(text) or 'null')
    if not isinstance(raw,dict):raise ValueError('review must be an object')
    if raw.get('kind') not in ('blue_barrel','vehicle_shadow','pool_markings','other','uncertain'):
        raise ValueError('unknown visual kind')
    if raw.get('certainty') not in ('high','medium','low'):raise ValueError('unknown certainty')
    if any(type(raw.get(k)) is not bool for k in ('visible','clipped','overhead')):
        raise ValueError('visual flags must be boolean')
    if raw['visible'] and raw['kind']!='blue_barrel':raise ValueError('positive contradicts geometry')
    result=dict(visible=raw['visible'],certainty=raw['certainty'],view='down_left',
                clipped=raw['clipped'],edge=raw.get('edge','none'),overhead=False)
    if result['edge'] not in ('top','bottom','left','right','none'):raise ValueError('invalid edge')
    if raw['visible']:
        center=raw.get('center')
        if (not isinstance(center,list) or len(center)!=2
                or any(type(v) not in (int,float) or not math.isfinite(v) or not 0<=v<=1 for v in center)):
            raise ValueError('positive needs a measured centre')
        result['center']=center
        result['center_supported']=raw.get('center_supported') is True
        result['overhead']=(raw['overhead'] and (not raw['clipped'] or allow_clipped and result['center_supported']) and raw['certainty']=='high'
                            and all(abs(v-.5)<=.12 for v in center))
    return result,raw['kind'],str(raw.get('reason',''))[:300]


def classify_blue(backend,image, *, allow_clipped=False):
    result={'version':VERSION,'ok':False,'reason':'focused review unavailable'}
    if backend is None or not image:return result
    result['image_sha256']=hashlib.sha256(image).hexdigest()
    prompt=PROMPT
    if allow_clipped:
        prompt+='\nFor this camera, a large barrel rim may be clipped. Also return center_supported (boolean). You MAY mark overhead=true for a partly clipped barrel only when opposite rim sides and their curvature let you reliably measure its centre inside the image, within 0.12 of (0.5,0.5). Set center_supported=false if only one ambiguous arc or a shadow is visible. This overrides the full-barrel requirement above; clipping alone is not an alignment error.'
    response=backend.chat([{'role':'user','content':[
        {'type':'text','text':prompt},
        {'type':'image_url','image_url':{'url':image_to_data_url(image)}}]}],
        response_format=RESPONSE_FORMAT_JSON_OBJECT)
    result.update(model=response.model,latency_ms=response.latency_ms)
    if not response.ok:
        result['reason']='focused classifier request failed'
        return result
    try:
        perception,kind,reason=parse_review(response.text,allow_clipped=allow_clipped)
        result.update(ok=True,perception=perception,kind=kind,reason=reason)
    except (ValueError,TypeError,KeyError):result['reason']='focused classifier output invalid'
    return result
