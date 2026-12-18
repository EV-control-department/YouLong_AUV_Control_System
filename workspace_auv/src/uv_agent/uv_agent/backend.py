"""LLM backends for the YouLong AUV agent (pure Python, OpenAI-compatible).

One implementation (:class:`OpenAIBackend`) talks to any OpenAI-compatible
``/v1/chat/completions`` endpoint, so the cloud API and a local ``llama-server``
only differ in ``base_url`` / ``model`` / key.  :class:`MockBackend` is a
deterministic scripted/state-machine backend used for key-less E2E tests and
offline replay (plan §10.3, mvp_interfaces §5).

Frozen API::

    backend.chat(messages, tools=None, response_format=None) -> ChatResult
    make_backend("auto" | "online" | "local" | "mock", cfg=None) -> LLMBackend

Environment variables (lowest priority, overridden by explicit ``cfg``):
``AGENT_LLM_BASE_URL``, ``AGENT_LLM_MODEL``, ``AGENT_LLM_API_KEY``,
``AGENT_LLM_TIMEOUT_S``.

No ROS imports here: this module is importable and testable on a plain laptop.
"""

from __future__ import annotations

import json
import logging
import os
import time
from dataclasses import dataclass, field
from typing import Any, Mapping, Optional, Sequence, Union

from .protocol import extract_json

try:  # requests is an exec_depend of uv_agent; keep import defensive for L0 tests.
    import requests
except Exception:  # pragma: no cover - only hit on a bare Python env
    requests = None  # type: ignore[assignment]

__all__ = [
    "ChatResult",
    "LLMBackend",
    "NullBackend",
    "OpenAIBackend",
    "MockBackend",
    "BackendConfig",
    "make_backend",
    "DEFAULT_ONLINE_BASE_URL",
    "DEFAULT_LOCAL_BASE_URL",
    "ENV_BASE_URL",
    "ENV_MODEL",
    "ENV_API_KEY",
    "ENV_TIMEOUT_S",
]

log = logging.getLogger(__name__)

ENV_BASE_URL = "AGENT_LLM_BASE_URL"
ENV_MODEL = "AGENT_LLM_MODEL"
ENV_API_KEY = "AGENT_LLM_API_KEY"
ENV_TIMEOUT_S = "AGENT_LLM_TIMEOUT_S"

# 2026-10-20 选型：仿真在线用同款 Qwen3.5-9B（能力 ≤ 实机本地 9B，见 deployment.md §0）。
DEFAULT_ONLINE_BASE_URL = "https://api.siliconflow.cn/v1"
DEFAULT_LOCAL_BASE_URL = "http://127.0.0.1:8080/v1"
DEFAULT_ONLINE_MODEL = "Qwen/Qwen3.5-9B"
DEFAULT_LOCAL_MODEL = "qwen3.5-9b"

#: HTTP statuses worth retrying (transient server / rate limit / gateway).
_RETRYABLE_STATUS = frozenset({408, 409, 425, 429, 500, 502, 503, 504})


# ---------------------------------------------------------------------------
# Result type
# ---------------------------------------------------------------------------

@dataclass
class ChatResult:
    """Normalized result of one chat-completion call."""

    ok: bool
    text: str = ""
    backend: str = ""
    model: str = ""
    latency_ms: float = 0.0
    usage: dict = field(default_factory=dict)
    status_code: Optional[int] = None
    error: str = ""
    attempts: int = 1
    raw: Optional[dict] = None

    # Convenience accessors used by decisions.jsonl writers / summary metrics.
    @property
    def prompt_tokens(self) -> Optional[int]:
        value = self.usage.get("prompt_tokens")
        return int(value) if isinstance(value, (int, float)) else None

    @property
    def completion_tokens(self) -> Optional[int]:
        value = self.usage.get("completion_tokens")
        return int(value) if isinstance(value, (int, float)) else None

    @property
    def total_tokens(self) -> Optional[int]:
        value = self.usage.get("total_tokens")
        return int(value) if isinstance(value, (int, float)) else None

    @property
    def image_tokens(self) -> Optional[int]:
        for key in ("image_tokens", "prompt_image_tokens"):
            value = self.usage.get(key)
            if isinstance(value, (int, float)):
                return int(value)
        return None

    def usage_summary(self) -> dict:
        """JSON-safe usage dict (only the keys the black box records)."""
        out: dict = {}
        for key in ("prompt_tokens", "completion_tokens", "total_tokens",
                    "image_tokens"):
            value = getattr(self, key)
            if value is not None:
                out[key] = value
        return out

    def to_dict(self) -> dict:
        return {
            "ok": self.ok,
            "backend": self.backend,
            "model": self.model,
            "latency_ms": self.latency_ms,
            "usage": dict(self.usage),
            "status_code": self.status_code,
            "error": self.error,
            "attempts": self.attempts,
        }


class LLMBackend:
    """Backend interface.  Subclasses implement :meth:`chat` (and maybe health)."""

    kind = "base"

    def chat(self, messages: Sequence[dict], tools: Optional[list] = None,
             response_format: Optional[dict] = None) -> ChatResult:  # pragma: no cover
        raise NotImplementedError

    def health(self, timeout_s: Optional[float] = None) -> bool:
        return True

    def close(self) -> None:
        pass


class NullBackend(LLMBackend):
    """Backend that never succeeds (``backend:=none`` fallback)."""

    kind = "none"

    def chat(self, messages, tools=None, response_format=None) -> ChatResult:
        return ChatResult(ok=False, backend=self.kind,
                          error="no LLM backend configured")

    def health(self, timeout_s=None) -> bool:
        return False


# ---------------------------------------------------------------------------
# Config
# ---------------------------------------------------------------------------

@dataclass
class BackendConfig:
    """Resolved configuration of one OpenAI-compatible backend."""

    kind: str = "online"
    base_url: str = DEFAULT_ONLINE_BASE_URL
    model: str = DEFAULT_ONLINE_MODEL
    api_key: str = ""
    timeout_s: float = 20.0
    max_retries: int = 1
    retry_backoff_s: float = 0.5
    temperature: float = 0.1
    max_tokens: int = 128
    supports_tools: bool = False
    supports_json_schema: bool = False
    extra_headers: dict = field(default_factory=dict)
    #: Provider-specific request fields merged verbatim into the JSON body
    #: (e.g. Qwen ``enable_thinking: false``, llama.cpp ``chat_template_kwargs``).
    extra_body: dict = field(default_factory=dict)

    # -- URL helpers ---------------------------------------------------------
    def chat_url(self) -> str:
        return _chat_url(self.base_url)

    def root_url(self) -> str:
        return _root_url(self.base_url)

    def health_urls(self) -> list:
        root = self.root_url().rstrip("/")
        base = self.base_url.rstrip("/")
        if base.endswith("/chat/completions"):
            base = base[: -len("/chat/completions")]
        if not base.endswith("/v1"):
            base = base + "/v1"
        urls = []
        if root:
            urls.append(root + "/health")
        urls.append(base + "/models")
        return urls

    # -- construction --------------------------------------------------------
    @classmethod
    def from_env(cls, kind: str = "online",
                 overrides: Optional[Mapping[str, Any]] = None,
                 output: Optional[Mapping[str, Any]] = None) -> "BackendConfig":
        """Build a config; explicit ``overrides`` (YAML) win over env defaults."""
        kind = (kind or "online").strip().lower()
        if kind == "local":
            default_url, default_model = DEFAULT_LOCAL_BASE_URL, DEFAULT_LOCAL_MODEL
        else:
            default_url, default_model = DEFAULT_ONLINE_BASE_URL, DEFAULT_ONLINE_MODEL

        base_url = os.environ.get(ENV_BASE_URL) or default_url
        model = os.environ.get(ENV_MODEL) or default_model
        api_key = os.environ.get(ENV_API_KEY, "")
        timeout_s = _env_float(ENV_TIMEOUT_S, 20.0)

        cfg = cls(kind=kind, base_url=base_url, model=model, api_key=api_key,
                  timeout_s=timeout_s)

        if overrides:
            over = dict(overrides)
            for key in ("base_url", "model", "api_key", "timeout_s",
                        "max_retries", "retry_backoff_s", "temperature",
                        "max_tokens", "supports_tools", "supports_json_schema"):
                if key in over and over[key] is not None:
                    setattr(cfg, key, _coerce(key, over[key], getattr(cfg, key)))
            headers = over.get("extra_headers")
            if isinstance(headers, Mapping):
                cfg.extra_headers = {str(k): str(v) for k, v in headers.items()}
            body = over.get("extra_body")
            if isinstance(body, Mapping):
                cfg.extra_body = dict(body)
            api_key_env = over.get("api_key_env")
            if api_key_env and not over.get("api_key"):
                cfg.api_key = os.environ.get(str(api_key_env), cfg.api_key)
        if output:
            if output.get("temperature") is not None:
                cfg.temperature = _coerce("temperature", output["temperature"],
                                          cfg.temperature)
            if output.get("max_tokens") is not None:
                cfg.max_tokens = int(_coerce("max_tokens", output["max_tokens"],
                                             cfg.max_tokens))
        return cfg


def _coerce(key: str, value: Any, default: Any) -> Any:
    try:
        if isinstance(default, bool):
            return bool(value)
        if isinstance(default, int) and not isinstance(default, bool):
            return int(value)
        if isinstance(default, float):
            return float(value)
        return str(value)
    except (TypeError, ValueError):
        return default


def _env_float(name: str, default: float) -> float:
    raw = os.environ.get(name)
    if raw is None or raw.strip() == "":
        return default
    try:
        return float(raw)
    except ValueError:
        return default


def _chat_url(base_url: str) -> str:
    base = (base_url or "").strip().rstrip("/")
    if not base:
        raise ValueError("empty LLM base_url")
    if base.endswith("/chat/completions"):
        return base
    if base.endswith("/v1"):
        return base + "/chat/completions"
    if "/v1/" in base:  # e.g. a full custom path: just append
        return base.rstrip("/") + "/chat/completions"
    return base + "/v1/chat/completions"


def _root_url(base_url: str) -> str:
    base = (base_url or "").strip().rstrip("/")
    for suffix in ("/chat/completions", "/v1"):
        if base.endswith(suffix):
            base = base[: -len(suffix)]
            break
    return base.rstrip("/")


def _truncate(text: Any, limit: int = 400) -> str:
    value = "" if text is None else str(text)
    return value if len(value) <= limit else value[:limit] + "…"


# ---------------------------------------------------------------------------
# OpenAI-compatible backend
# ---------------------------------------------------------------------------

class OpenAIBackend(LLMBackend):
    """OpenAI-compatible Chat Completions client (cloud or local llama.cpp).

    Supports text + ``image_url`` data-URL content parts, optional native
    ``tools`` and ``response_format`` (JSON schema) pass-through, request
    timeouts, bounded retries on transient failures, and a startup health check.
    """

    kind = "openai"

    def __init__(self, config: Union[BackendConfig, Mapping[str, Any], None] = None,
                 *, session: Any = None):
        if config is None:
            config = BackendConfig()
        elif isinstance(config, Mapping):
            config = BackendConfig(**dict(config))
        self.config = config
        # Friendly name used by logs / episode meta ('online' or 'local').
        self.name = getattr(config, "kind", "openai")
        self._session = session
        self.last_error = ""

    # -- plumbing ------------------------------------------------------------
    @property
    def model(self) -> str:
        return self.config.model

    def _headers(self) -> dict:
        headers = {"Content-Type": "application/json"}
        if self.config.api_key:
            headers["Authorization"] = f"Bearer {self.config.api_key}"
        headers.update(self.config.extra_headers or {})
        return headers

    def _get_session(self) -> Any:
        if requests is None:
            raise RuntimeError(
                "python3-requests is not installed; install python3-requests "
                "or use MockBackend")
        if self._session is None:
            self._session = requests.Session()
        return self._session

    def _payload(self, messages: Sequence[dict], tools: Optional[list],
                 response_format: Optional[dict]) -> dict:
        payload: dict = {
            "model": self.config.model,
            "messages": list(messages),
            "temperature": self.config.temperature,
            "max_tokens": self.config.max_tokens,
            "stream": False,
        }
        if tools:
            payload["tools"] = list(tools)
        if response_format:
            payload["response_format"] = dict(response_format)
        # Deployment-specific fields (e.g. ``enable_thinking: false`` for Qwen,
        # ``chat_template_kwargs`` for a local llama.cpp template) are merged
        # last; the structural keys stay authoritative so a stray config can
        # never replace the conversation.
        for key, value in (self.config.extra_body or {}).items():
            payload[key] = value
        payload["model"] = self.config.model
        payload["messages"] = list(messages)
        payload["stream"] = False
        return payload

    # -- health --------------------------------------------------------------
    def health(self, timeout_s: Optional[float] = None) -> bool:
        """Probe ``/health`` (llama.cpp) then ``/v1/models``; never raises."""
        if requests is None:
            self.last_error = "python3-requests missing"
            return False
        timeout = float(timeout_s if timeout_s is not None
                        else min(self.config.timeout_s, 5.0))
        session = self._get_session()
        for url in self.config.health_urls():
            try:
                resp = session.get(url, headers=self._headers(), timeout=timeout)
                if 200 <= int(resp.status_code) < 300:
                    return True
            except Exception as exc:  # noqa: BLE001 - health must not raise
                self.last_error = f"{url}: {type(exc).__name__}"
        return False

    # -- chat ----------------------------------------------------------------
    def chat(self, messages: Sequence[dict], tools: Optional[list] = None,
             response_format: Optional[dict] = None,
             timeout_s: Optional[float] = None) -> ChatResult:
        timeout = float(timeout_s if timeout_s is not None
                        else self.config.timeout_s)
        attempts = max(1, int(self.config.max_retries) + 1)
        payload = self._payload(messages, tools, response_format)
        last_error = ""
        last_status: Optional[int] = None
        attempted = 0
        started = time.perf_counter()

        for attempt in range(1, attempts + 1):
            attempted = attempt
            try:
                session = self._get_session()
                resp = session.post(self.config.chat_url(), json=payload,
                                    headers=self._headers(), timeout=timeout)
                last_status = int(resp.status_code)
                latency_ms = round((time.perf_counter() - started) * 1000.0, 1)
                if 200 <= last_status < 300:
                    return self._parse_response(resp, latency_ms, attempt)
                last_error = self._http_error(resp)
                if last_status not in _RETRYABLE_STATUS or attempt >= attempts:
                    break
            except Exception as exc:  # noqa: BLE001 - network layer
                latency_ms = round((time.perf_counter() - started) * 1000.0, 1)
                last_error = f"{type(exc).__name__}: {exc}"
                if attempt >= attempts:
                    return ChatResult(ok=False, backend=self.kind,
                                      model=self.config.model,
                                      latency_ms=latency_ms, error=last_error,
                                      attempts=attempt)
            # backoff before the next attempt
            if attempt < attempts and self.config.retry_backoff_s > 0:
                time.sleep(self.config.retry_backoff_s * attempt)

        latency_ms = round((time.perf_counter() - started) * 1000.0, 1)
        self.last_error = last_error
        log.warning("LLM request failed after %d attempt(s): %s",
                    attempts, last_error)
        return ChatResult(ok=False, backend=self.kind, model=self.config.model,
                          latency_ms=latency_ms, status_code=last_status,
                          error=last_error, attempts=attempted)

    def _parse_response(self, resp: Any, latency_ms: float, attempt: int) -> ChatResult:
        try:
            data = resp.json()
        except Exception as exc:  # noqa: BLE001 - malformed body
            return ChatResult(ok=False, backend=self.kind, model=self.config.model,
                              latency_ms=latency_ms, status_code=resp.status_code,
                              error=f"invalid JSON response: {type(exc).__name__}",
                              attempts=attempt)
        if not isinstance(data, dict):
            return ChatResult(ok=False, backend=self.kind, model=self.config.model,
                              latency_ms=latency_ms, status_code=resp.status_code,
                              error="response body is not a JSON object",
                              attempts=attempt)
        text = _extract_message_text(data)
        usage = data.get("usage") if isinstance(data.get("usage"), dict) else {}
        return ChatResult(ok=True, text=text, backend=self.kind,
                          model=str(data.get("model") or self.config.model),
                          latency_ms=latency_ms, usage=dict(usage or {}),
                          status_code=resp.status_code, attempts=attempt,
                          raw=data)

    @staticmethod
    def _http_error(resp: Any) -> str:
        body = ""
        try:
            body = _truncate(resp.text, 400)
        except Exception:  # noqa: BLE001
            body = ""
        return f"HTTP {resp.status_code}: {body}".strip()

    def close(self) -> None:
        if self._session is not None:
            try:
                self._session.close()
            except Exception:  # noqa: BLE001
                pass
            self._session = None


def _extract_message_text(data: dict) -> str:
    """Normalize ``choices[0].message.content`` (str or content-part list)."""
    choices = data.get("choices")
    if not isinstance(choices, list) or not choices:
        return ""
    choice = choices[0] if isinstance(choices[0], dict) else {}
    message = choice.get("message") if isinstance(choice, dict) else None
    if not isinstance(message, dict):
        # Legacy completions shape (``{"choices":[{"text": "..."}]}``).
        text = choice.get("text")
        return text if isinstance(text, str) else ""
    content = message.get("content")
    if isinstance(content, str):
        return content
    if isinstance(content, list):
        parts = []
        for part in content:
            if isinstance(part, str):
                parts.append(part)
            elif isinstance(part, Mapping):
                ptype = part.get("type")
                if ptype in (None, "text", "output_text"):
                    value = part.get("text")
                    if isinstance(value, str):
                        parts.append(value)
        return "".join(parts)
    return ""


# ---------------------------------------------------------------------------
# Mock backend (deterministic; key-less E2E)
# ---------------------------------------------------------------------------

#: Default mission used when no script is supplied: start -> move -> hold -> finish.
DEFAULT_SCRIPT: list = [
    {"thought": "先初始化 odom 原点", "skill": "start", "params": {}},
    {"thought": "前往目标点", "skill": "move_to_point",
     "params": {"x": 1.0, "y": 0.0, "z": 0.0, "yaw": 0.0}},
    {"thought": "原地保持", "skill": "hold", "params": {}},
    {"thought": "任务完成", "final": {"status": "success",
                                     "report": "mock 默认脚本完成"}},
]

_DEFAULT_FINAL = {"thought": "脚本已执行完毕",
                  "final": {"status": "success", "report": "mock 脚本完成"}}


class MockBackend(LLMBackend):
    """Deterministic backend for tests / key-less E2E.

    Two modes:

    * **scripted** — ``script`` is a list of JSON strings or dicts returned in
      order (one per ``chat`` call).  When the script runs out, a deterministic
      ``final`` success is returned (so an E2E loop terminates).
    * **observation-driven** — with an empty script the backend reads the
      observation JSON from the last user message and picks a step from
      ``DEFAULT_SCRIPT`` (by ``mission.step``, else by ``last_skill``), which
      makes repeated identical observations produce identical actions.
    """

    kind = "mock"

    def __init__(self, script: Optional[Sequence[Union[str, dict]]] = None,
                 *, name: str = "mock", final_text: Optional[str] = None):
        self.name = name
        self.model = name
        self.script: list = list(script or [])
        self.final_text = final_text if final_text is not None else json.dumps(
            _DEFAULT_FINAL, ensure_ascii=False)
        self._index = 0
        self.calls: list = []

    # -- helpers -------------------------------------------------------------
    @property
    def exhausted(self) -> bool:
        return self._index >= len(self.script)

    def reset(self) -> None:
        self._index = 0
        self.calls = []

    def health(self, timeout_s: Optional[float] = None) -> bool:
        return True

    @staticmethod
    def _last_user_text(messages: Sequence[dict]) -> str:
        for message in reversed(list(messages or [])):
            if not isinstance(message, Mapping) or message.get("role") != "user":
                continue
            content = message.get("content")
            if isinstance(content, str):
                return content
            if isinstance(content, list):
                parts = []
                for part in content:
                    if isinstance(part, str):
                        parts.append(part)
                    elif isinstance(part, Mapping) and isinstance(
                            part.get("text"), str):
                        parts.append(part["text"])
                return "\n".join(parts)
        return ""

    @staticmethod
    def _observation(messages: Sequence[dict]) -> dict:
        text = MockBackend._last_user_text(messages)
        json_text = extract_json(text)
        if json_text is None:
            return {}
        try:
            value = json.loads(json_text)
        except (json.JSONDecodeError, ValueError):
            return {}
        return value if isinstance(value, dict) else {}

    def _observation_action(self, obs: dict) -> dict:
        safety = obs.get("safety") if isinstance(obs.get("safety"), dict) else {}
        if safety.get("estop"):
            return {"thought": "急停锁存，保持", "skill": "hold", "params": {}}
        last = obs.get("last_skill") if isinstance(obs.get("last_skill"), dict) else {}
        if last and last.get("ok") is False:
            return {"thought": "上一步失败，先保持", "skill": "hold", "params": {}}

        mission = obs.get("mission") if isinstance(obs.get("mission"), dict) else {}
        step = mission.get("step")
        if isinstance(step, (int, float)) and not isinstance(step, bool):
            index = max(0, int(step))
        elif not last:
            index = 0
        elif last.get("name") == "start":
            index = 1
        elif last.get("name") == "move_to_point":
            index = 2
        else:
            index = len(DEFAULT_SCRIPT) - 1
        index = min(index, len(DEFAULT_SCRIPT) - 1)
        return dict(DEFAULT_SCRIPT[index])

    # -- chat ----------------------------------------------------------------
    def chat(self, messages: Sequence[dict], tools: Optional[list] = None,
             response_format: Optional[dict] = None) -> ChatResult:
        started = time.perf_counter()
        if self.script:
            if self._index < len(self.script):
                entry = self.script[self._index]
                self._index += 1
            else:
                entry = self.final_text
        else:
            entry = self._observation_action(self._observation(messages))
        if isinstance(entry, Mapping):
            text = json.dumps(entry, ensure_ascii=False)
        else:
            text = str(entry)
        result = ChatResult(ok=True, text=text, backend=self.name,
                            model=self.name,
                            latency_ms=round((time.perf_counter() - started) * 1000.0, 1),
                            usage={}, status_code=None, attempts=1)
        self.calls.append({"messages": list(messages), "tools": tools,
                           "response_format": response_format,
                           "text": text})
        return result


# ---------------------------------------------------------------------------
# Factory
# ---------------------------------------------------------------------------

def _as_mapping(cfg: Any) -> dict:
    if cfg is None:
        return {}
    if isinstance(cfg, Mapping):
        return dict(cfg)
    return {}


def _section(config: Mapping[str, Any], kind: str) -> dict:
    """Return the per-backend config section (supports flat and YAML shapes)."""
    section = config.get(kind)
    if isinstance(section, Mapping):
        return dict(section)
    # Flat single-backend config: {base_url, model, api_key_env, timeout_s...}.
    if any(key in config for key in ("base_url", "url", "model", "api_key",
                                     "api_key_env", "timeout_s")):
        return dict(config)
    return {}


def make_backend(name: str = "auto", cfg: Optional[Mapping[str, Any]] = None) -> LLMBackend:
    """Build a backend by name.

    ``name`` is one of ``"auto" | "online" | "local" | "mock"`` (``"cloud"`` is
    accepted as an alias of ``"online"``).  ``cfg`` may be the parsed
    ``config/agent_backend.yaml`` mapping (sections ``online``/``local``/
    ``output``) or a flat backend-config mapping.

    ``auto`` probes the online endpoint first (only if an API key is resolved)
    and falls back to the local llama.cpp endpoint — never to the network at
    decision time.  The returned backend object is always usable; the node calls
    :meth:`LLMBackend.health` before declaring READY.
    """
    config = _as_mapping(cfg)
    kind = (name or "auto").strip().lower()
    if kind == "cloud":
        kind = "online"
    output = config.get("output") if isinstance(config.get("output"), Mapping) else None

    if kind == "mock":
        mock_cfg = _section(config, "mock")
        script = config.get("script") or mock_cfg.get("script") or []
        return MockBackend(script=script, name="mock")

    if kind == "online":
        return OpenAIBackend(BackendConfig.from_env(
            "online", _section(config, "online"), output))
    if kind == "local":
        return OpenAIBackend(BackendConfig.from_env(
            "local", _section(config, "local"), output))
    if kind == "auto":
        online_cfg = BackendConfig.from_env(
            "online", _section(config, "online"), output)
        local_cfg = BackendConfig.from_env(
            "local", _section(config, "local"), output)
        if online_cfg.api_key:
            probe = OpenAIBackend(online_cfg)
            try:
                if probe.health(timeout_s=min(3.0, online_cfg.timeout_s)):
                    log.info("make_backend(auto): using online backend")
                    return probe
            finally:
                probe.close()
        local = OpenAIBackend(local_cfg)
        log.info("make_backend(auto): using local backend %s", local_cfg.base_url)
        return local
    raise ValueError(
        f"unknown backend name {name!r}; expected auto|online|local|mock")
