#!/usr/bin/env python3
"""Pre-flight check for an OpenAI-compatible *online* backend (no ROS needed).

Why this exists: before launching the SIL stack with ``backend:=online``, we want
to know in five seconds whether the provider/key/model/image path actually works
— instead of reading a SAFE_HOLD episode after a 90-second launch.

Checks, in order:

1. ``GET  <base>/models``      — key auth + model present in the catalog;
2. ``POST <base>/chat/completions`` (text) — auth, balance, JSON/latency, and
   whether top-level ``enable_thinking=false`` really suppresses the
   Qwen3.5 thinking content (otherwise the 128-token decision budget is eaten);
3. optionally (``--image``) a vision request with a real/synthetic JPEG.

Exit codes: 0 = ready, 2 = auth/balance, 3 = model missing, 4 = chat/vision
failure, 5 = usage error.  Never prints the API key.

Usage::

    export AGENT_LLM_API_KEY=sk-...
    python3 scripts/agent_e2e/check_online_backend.py --image /tmp/frame.jpg

Defaults match ``uv_agent/config/agent_backend.yaml`` (SiliconFlow Qwen3.5-9B).
"""

from __future__ import annotations

import argparse
import base64
import json
import os
import sys
import time
import urllib.error
import urllib.request

DEFAULT_BASE_URL = "https://api.siliconflow.cn/v1"
DEFAULT_MODEL = "Qwen/Qwen3.5-9B"


def _join(base: str, path: str) -> str:
    base = (base or "").strip().rstrip("/")
    if base.endswith("/chat/completions"):
        base = base[: -len("/chat/completions")]
    if not base.endswith("/v1") and "/v1/" not in base:
        base += "/v1"
    return base + "/" + path.lstrip("/")


def _request(url: str, key: str, payload: dict | None = None,
             timeout: float = 30.0) -> tuple[int, dict | str]:
    headers = {"Authorization": f"Bearer {key}"}
    data = None
    if payload is not None:
        data = json.dumps(payload).encode()
        headers["Content-Type"] = "application/json"
    req = urllib.request.Request(url, data=data, headers=headers)
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            return int(resp.status), json.loads(resp.read().decode())
    except urllib.error.HTTPError as exc:
        raw = exc.read().decode(errors="replace")
        try:
            body: dict | str = json.loads(raw)
        except (json.JSONDecodeError, ValueError):
            body = raw[:500]
        return int(exc.code), body
    except Exception as exc:  # noqa: BLE001 - network layer, report verbatim
        return 0, f"{type(exc).__name__}: {exc}"


def _message_text(data: dict) -> tuple[str, str]:
    try:
        message = data["choices"][0]["message"]
    except (KeyError, IndexError, TypeError):
        return "", ""
    content = message.get("content") or ""
    reasoning = message.get("reasoning_content") or message.get("reasoning") or ""
    return str(content), str(reasoning)


def _diagnose_http(code: int, body: dict | str) -> str:
    blob = json.dumps(body, ensure_ascii=False) if isinstance(body, dict) else str(body)
    low = blob.lower()
    if code == 401:
        return "API key 无效/未授权（401）"
    if code == 402 or "balance" in low or "insufficient" in low:
        return ("账户余额不足（402）。硅基流动即使免费模型也可能拒绝 0 余额请求："
                "请先在控制台充值任意金额，或换一个有余额的 key。")
    if code == 403:
        return "key 无该模型权限（403）"
    if code == 404 or "model" in low and "not found" in low:
        return "模型不存在或 base_url 不对（404）"
    if code == 429:
        return "触发限流（429），稍后重试"
    return f"HTTP {code}: {blob[:300]}"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--base-url", default=os.environ.get("AGENT_LLM_BASE_URL",
                                                             DEFAULT_BASE_URL))
    parser.add_argument("--model", default=os.environ.get("AGENT_LLM_MODEL",
                                                          DEFAULT_MODEL))
    parser.add_argument("--api-key", default=os.environ.get("AGENT_LLM_API_KEY", ""))
    parser.add_argument("--image", help="optional JPEG/PNG path for the vision check")
    parser.add_argument("--timeout", type=float, default=30.0)
    parser.add_argument("--json", action="store_true", help="print one JSON summary line")
    args = parser.parse_args(argv)

    if not args.api_key:
        print("ERROR: 未提供 API key（--api-key 或 AGENT_LLM_API_KEY）", file=sys.stderr)
        return 5

    summary: dict = {"base_url": args.base_url, "model": args.model,
                     "image": args.image or None}
    print(f"[1/3] GET  {_join(args.base_url, 'models')}")
    code, body = _request(_join(args.base_url, "models"), args.api_key,
                          timeout=args.timeout)
    if code != 200:
        print(f"      FAIL: {_diagnose_http(code, body)}", file=sys.stderr)
        summary.update(ok=False, failed_at="models", http=code)
        if args.json:
            print(json.dumps(summary, ensure_ascii=False))
        return 2
    ids = [str(m.get("id")) for m in body.get("data", [])
           if isinstance(m, dict)] if isinstance(body, dict) else []
    print(f"      OK: key 有效，目录共 {len(ids)} 个模型")
    summary["catalog_size"] = len(ids)
    if args.model not in ids:
        near = [i for i in ids if args.model.split("/")[-1].lower() in i.lower()][:5]
        print(f"      FAIL: 目录里没有 {args.model!r}；相近: {near or '无'}", file=sys.stderr)
        summary.update(ok=False, failed_at="model_missing", near=near)
        if args.json:
            print(json.dumps(summary, ensure_ascii=False))
        return 3

    payload = {
        "model": args.model,
        "messages": [{"role": "user",
                      "content": "只输出 JSON：{\"ok\": true}，不要任何其他文字。"}],
        "max_tokens": 64,
        "temperature": 0.1,
        # SiliconFlow/vLLM 实测只认顶层 enable_thinking；nested kwargs 无效。
        "enable_thinking": False,
    }
    started = time.perf_counter()
    print(f"[2/3] POST {_join(args.base_url, 'chat/completions')} (text)")
    code, body = _request(_join(args.base_url, "chat/completions"), args.api_key,
                          payload, timeout=args.timeout)
    latency = round(time.perf_counter() - started, 2)
    if code != 200:
        print(f"      FAIL ({latency}s): {_diagnose_http(code, body)}", file=sys.stderr)
        summary.update(ok=False, failed_at="chat", http=code, latency_s=latency)
        if args.json:
            print(json.dumps(summary, ensure_ascii=False))
        return 2
    content, reasoning = _message_text(body)
    usage = body.get("usage") or {}
    print(f"      OK ({latency}s): content={content[:120]!r}")
    print(f"      usage={usage} reasoning_chars={len(reasoning)}")
    summary.update(ok=True, latency_s=latency, text=content[:200],
                   usage=usage, reasoning_chars=len(reasoning))
    if not content.strip():
        print("      FAIL: content 为空，可能是思考模式未关闭/输出被截断", file=sys.stderr)
        summary.update(ok=False, failed_at="empty_content")
        if args.json:
            print(json.dumps(summary, ensure_ascii=False))
        return 4
    if reasoning.strip():
        print("      WARN: 仍返回 reasoning_content —— 思考模式可能没关掉；"
              "决策可能吃光 128 token 预算", file=sys.stderr)
        summary["thinking_warning"] = True

    if args.image:
        try:
            raw = open(args.image, "rb").read()
        except OSError as exc:
            print(f"      FAIL: 读不到图片 {args.image}: {exc}", file=sys.stderr)
            return 5
        mime = "image/png" if raw[:8].startswith(b"\x89PNG") else "image/jpeg"
        data_url = f"data:{mime};base64," + base64.b64encode(raw).decode()
        vision_payload = {
            "model": args.model,
            "messages": [{"role": "user", "content": [
                {"type": "image_url", "image_url": {"url": data_url}},
                {"type": "text", "text": "用一句话描述这张图里最显眼的东西。"},
            ]}],
            "max_tokens": 96,
            "temperature": 0.1,
            "enable_thinking": False,
        }
        started = time.perf_counter()
        print(f"[3/3] POST chat/completions (image={args.image})")
        code, body = _request(_join(args.base_url, "chat/completions"), args.api_key,
                              vision_payload, timeout=max(args.timeout, 60.0))
        latency = round(time.perf_counter() - started, 2)
        if code != 200:
            print(f"      FAIL ({latency}s): {_diagnose_http(code, body)}", file=sys.stderr)
            summary.update(ok=False, failed_at="vision", http=code, latency_s=latency)
            if args.json:
                print(json.dumps(summary, ensure_ascii=False))
            return 4
        vcontent, vreason = _message_text(body)
        print(f"      OK ({latency}s): {vcontent[:150]!r}")
        print(f"      usage={body.get('usage')} reasoning_chars={len(vreason)}")
        summary.update(vision_ok=True, vision_latency_s=latency,
                       vision_text=vcontent[:200],
                       vision_usage=body.get("usage"),
                       vision_reasoning_chars=len(vreason))
    else:
        print("[3/3] 跳过图片检查（--image 未提供）；真实视觉链路仍未验证")

    print("READY: online backend 可用。启动影子模式：")
    print("  ros2 launch uv_agent agent_launch.py backend:=online actuation_enabled:=false "
          "image_source:=mjpeg mission:=\"...\"")
    summary["ok"] = bool(summary.get("ok"))
    if args.json:
        print(json.dumps(summary, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
