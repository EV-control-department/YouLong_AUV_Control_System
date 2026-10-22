"""Unit tests for :mod:`uv_agent.backend` (OpenAI-compatible + mock, no real API).

The HTTP layer is exercised against a stdlib ``http.server`` fixture from
``conftest.py``: success, retry, non-retryable errors, timeouts, health checks,
image/tools/response_format pass-through, and the deterministic MockBackend.
"""

from __future__ import annotations

import json
import threading
import time
from http.server import BaseHTTPRequestHandler

import pytest

import uv_agent.backend as backend_mod
from uv_agent.backend import (
    BackendConfig,
    ChatResult,
    LLMBackend,
    MockBackend,
    NullBackend,
    OpenAIBackend,
    make_backend,
)
from uv_agent.protocol import Final, parse_llm_output


# ---------------------------------------------------------------------------
# local OpenAI-compatible server
# ---------------------------------------------------------------------------

def _completion(content="ok", usage=None, model="test-model"):
    return {
        "model": model,
        "choices": [{"index": 0, "message": {"role": "assistant",
                                             "content": content}}],
        "usage": usage or {"prompt_tokens": 10, "completion_tokens": 4,
                           "total_tokens": 14},
    }


def build_server(http_server, *, statuses=(200,), contents=("ok",),
                 health_status=200, models_status=200, model="test-model"):
    state = {"posts": [], "gets": []}
    statuses = list(statuses)
    contents = list(contents)

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *args):
            pass

        def _body(self):
            length = int(self.headers.get("Content-Length") or 0)
            raw = self.rfile.read(length) if length else b"{}"
            return json.loads(raw or b"{}")

        def _send(self, status, payload):
            data = json.dumps(payload).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_POST(self):
            body = self._body()
            state["posts"].append({"path": self.path, "body": body,
                                   "headers": dict(self.headers)})
            index = len(state["posts"]) - 1
            status = statuses[min(index, len(statuses) - 1)]
            content = contents[min(index, len(contents) - 1)]
            self._send(status, _completion(content, model=model))

        def do_GET(self):
            state["gets"].append(self.path)
            status = health_status if self.path.endswith("/health") else models_status
            self._send(status, {"ok": status == 200})

    return http_server(Handler), state


def build_timeout_server(http_server):
    state = {"posts": 0}

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *args):
            pass

        def do_POST(self):
            length = int(self.headers.get("Content-Length") or 0)
            if length:
                self.rfile.read(length)
            state["posts"] += 1
            # Promise a body larger than what is sent, then stall: the client
            # socket read hits its timeout without a server-side exception.
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", "200")
            self.end_headers()
            self.wfile.write(b'{"choices": [')
            self.wfile.flush()
            time.sleep(0.6)

    return http_server(Handler), state


def make_backend_at(base_url, **overrides):
    config = dict(base_url=base_url, model="test-model", timeout_s=2.0,
                  max_retries=0, retry_backoff_s=0.0)
    config.update(overrides)
    return OpenAIBackend(BackendConfig(**config))


# ---------------------------------------------------------------------------
# URL helpers / config
# ---------------------------------------------------------------------------

def test_chat_url_normalization():
    def chat_url(base):
        return BackendConfig(base_url=base).chat_url()

    assert chat_url("http://127.0.0.1:8080") == \
        "http://127.0.0.1:8080/v1/chat/completions"
    assert chat_url("http://127.0.0.1:8080/") == \
        "http://127.0.0.1:8080/v1/chat/completions"
    assert chat_url("http://127.0.0.1:8080/v1") == \
        "http://127.0.0.1:8080/v1/chat/completions"
    assert chat_url("https://api.deepseek.com/v1/chat/completions") == \
        "https://api.deepseek.com/v1/chat/completions"


def test_health_urls():
    urls = BackendConfig(base_url="http://127.0.0.1:8080/v1").health_urls()
    assert urls[0] == "http://127.0.0.1:8080/health"
    assert urls[1] == "http://127.0.0.1:8080/v1/models"


def test_config_from_env(monkeypatch):
    monkeypatch.setenv("AGENT_LLM_BASE_URL", "http://env-host:9000/v1")
    monkeypatch.setenv("AGENT_LLM_MODEL", "env-model")
    monkeypatch.setenv("AGENT_LLM_API_KEY", "sk-env")
    monkeypatch.setenv("AGENT_LLM_TIMEOUT_S", "7.5")
    cfg = BackendConfig.from_env("online")
    assert cfg.base_url == "http://env-host:9000/v1"
    assert cfg.model == "env-model"
    assert cfg.api_key == "sk-env"
    assert cfg.timeout_s == 7.5

    # explicit cfg (YAML) wins over env defaults
    cfg2 = BackendConfig.from_env("online", {"base_url": "http://yaml:1/v1",
                                             "model": "yaml-model",
                                             "max_retries": 3})
    assert cfg2.base_url == "http://yaml:1/v1"
    assert cfg2.model == "yaml-model"
    assert cfg2.max_retries == 3


def test_config_api_key_env_indirection(monkeypatch):
    monkeypatch.setenv("MY_SECRET_KEY", "sk-indirect")
    monkeypatch.setenv("AGENT_LLM_API_KEY", "")
    cfg = BackendConfig.from_env("online", {"api_key_env": "MY_SECRET_KEY"})
    assert cfg.api_key == "sk-indirect"


# ---------------------------------------------------------------------------
# OpenAI backend: success paths
# ---------------------------------------------------------------------------

def test_chat_success(http_server):
    server, state = build_server(http_server, contents=('{"thought": "t"}',))
    client = make_backend_at(server.url + "/v1")
    result = client.chat([{"role": "user", "content": "hi"}])

    assert result.ok is True
    assert result.text == '{"thought": "t"}'
    assert result.backend == "openai"
    assert result.model == "test-model"
    assert result.status_code == 200
    assert result.attempts == 1
    assert result.prompt_tokens == 10
    assert result.completion_tokens == 4
    assert result.total_tokens == 14
    assert result.latency_ms >= 0.0
    assert state["posts"][0]["path"] == "/v1/chat/completions"
    body = state["posts"][0]["body"]
    assert body["model"] == "test-model"
    assert body["messages"] == [{"role": "user", "content": "hi"}]
    assert body["temperature"] == 0.1
    assert body["max_tokens"] == 128
    assert body["stream"] is False


def test_chat_image_tools_and_response_format(http_server):
    server, state = build_server(http_server)
    client = make_backend_at(server.url + "/v1")
    messages = [{
        "role": "user",
        "content": [
            {"type": "image_url",
             "image_url": {"url": "data:image/jpeg;base64,/9j/AAA="}},
            {"type": "text", "text": "decide"},
        ],
    }]
    tools = [{"type": "function", "function": {"name": "hold"}}]
    response_format = {"type": "json_object"}
    result = client.chat(messages, tools=tools, response_format=response_format)
    assert result.ok
    body = state["posts"][0]["body"]
    assert body["messages"] == messages
    assert body["tools"] == tools
    assert body["response_format"] == response_format


def test_chat_extra_body_passthrough(http_server):
    """Provider fields (e.g. Qwen ``enable_thinking: false``) reach the body,
    but cannot replace the structural request keys."""
    server, state = build_server(http_server)
    client = make_backend("online", {
        "online": {"base_url": server.url + "/v1", "model": "m",
                   "timeout_s": 2.0,
                   "extra_body": {
                       "enable_thinking": False,
                       "chat_template_kwargs": {"enable_thinking": False},
                       "top_p": 0.9,
                       "messages": [{"role": "user",
                                     "content": "stray config"}],
                   }},
    })
    messages = [{"role": "user", "content": "decide"}]
    result = client.chat(messages)
    assert result.ok
    body = state["posts"][0]["body"]
    assert body["enable_thinking"] is False
    assert body["chat_template_kwargs"] == {"enable_thinking": False}
    assert body["top_p"] == 0.9
    assert body["messages"] == messages
    assert body["model"] == "m"
    assert body["stream"] is False


def test_chat_content_parts_are_joined(http_server):
    payload = {
        "model": "m",
        "choices": [{"message": {"role": "assistant", "content": [
            {"type": "text", "text": "part1"},
            {"type": "text", "text": "part2"},
        ]}}],
        "usage": {},
    }

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_POST(self):
            length = int(self.headers.get("Content-Length") or 0)
            self.rfile.read(length)
            data = json.dumps(payload).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

    server = http_server(Handler)
    result = make_backend_at(server.url + "/v1").chat([{"role": "user", "content": "x"}])
    assert result.ok
    assert result.text == "part1part2"


# ---------------------------------------------------------------------------
# OpenAI backend: failure handling
# ---------------------------------------------------------------------------

def test_retry_on_500_then_success(http_server):
    server, state = build_server(http_server, statuses=(500, 200))
    client = make_backend_at(server.url + "/v1", max_retries=1)
    result = client.chat([{"role": "user", "content": "x"}])
    assert result.ok is True
    assert result.attempts == 2
    assert len(state["posts"]) == 2


def test_non_retryable_401_not_retried(http_server):
    server, state = build_server(http_server, statuses=(401, 200))
    client = make_backend_at(server.url + "/v1", max_retries=2)
    result = client.chat([{"role": "user", "content": "x"}])
    assert result.ok is False
    assert result.status_code == 401
    assert "401" in result.error
    assert len(state["posts"]) == 1


def test_timeout_returns_error(http_server):
    server, state = build_timeout_server(http_server)
    client = make_backend_at(server.url + "/v1", timeout_s=0.15)
    result = client.chat([{"role": "user", "content": "x"}])
    assert result.ok is False
    error = result.error.lower()
    assert "timed out" in error or "timeout" in error
    assert state["posts"] == 1


def test_connection_refused_is_error_not_exception():
    import socket

    sock = socket.socket()
    sock.bind(("127.0.0.1", 0))
    port = sock.getsockname()[1]
    sock.close()
    client = OpenAIBackend(BackendConfig(base_url=f"http://127.0.0.1:{port}/v1",
                                         timeout_s=0.3, max_retries=0,
                                         retry_backoff_s=0.0))
    result = client.chat([{"role": "user", "content": "x"}])
    assert result.ok is False
    assert result.error


def test_health_checks(http_server):
    server, _ = build_server(http_server, health_status=200)
    assert make_backend_at(server.url + "/v1").health(timeout_s=1.0) is True

    # llama.cpp style: /health exists; OpenAI style: only /v1/models exists
    server2, _ = build_server(http_server, health_status=404, models_status=200)
    assert make_backend_at(server2.url + "/v1").health(timeout_s=1.0) is True

    server3, _ = build_server(http_server, health_status=404, models_status=404)
    assert make_backend_at(server3.url + "/v1").health(timeout_s=1.0) is False


def test_malformed_success_body(http_server):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_POST(self):
            length = int(self.headers.get("Content-Length") or 0)
            self.rfile.read(length)
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", "3")
            self.end_headers()
            self.wfile.write(b"not")

    server = http_server(Handler)
    result = make_backend_at(server.url + "/v1").chat([{"role": "user", "content": "x"}])
    assert result.ok is False
    assert result.error


# ---------------------------------------------------------------------------
# Factory
# ---------------------------------------------------------------------------

def test_make_backend_mock():
    mock = make_backend("mock", {"script": [
        {"thought": "t", "skill": "hold", "params": {}}]})
    assert isinstance(mock, MockBackend)
    result = mock.chat([{"role": "user", "content": "{}"}])
    assert result.ok
    assert json.loads(result.text)["skill"] == "hold"


def test_make_backend_online_and_local(http_server):
    server, state = build_server(http_server)
    online = make_backend("online", {"online": {"base_url": server.url + "/v1",
                                                "model": "m",
                                                "timeout_s": 2.0}})
    assert isinstance(online, OpenAIBackend)
    assert online.model == "m"
    assert online.chat([{"role": "user", "content": "x"}]).ok
    assert state["posts"][0]["path"] == "/v1/chat/completions"

    local = make_backend("local", {"local": {"base_url": server.url + "/v1",
                                             "model": "local-m"}})
    assert isinstance(local, OpenAIBackend)
    assert local.model == "local-m"


def test_make_backend_auto(monkeypatch):
    # Force the online probe result to keep the test offline/deterministic.
    monkeypatch.setenv("AGENT_LLM_API_KEY", "sk-test")
    monkeypatch.setattr(OpenAIBackend, "health",
                        lambda self, timeout_s=None: True)
    picked = make_backend("auto", {"online": {"base_url": "http://127.0.0.1:1/v1",
                                              "model": "cloud"},
                                   "local": {"base_url": "http://127.0.0.1:2/v1",
                                             "model": "local"}})
    assert isinstance(picked, OpenAIBackend)
    assert picked.model == "cloud"

    monkeypatch.setattr(OpenAIBackend, "health",
                        lambda self, timeout_s=None: False)
    fallback = make_backend("auto", {"online": {"base_url": "http://127.0.0.1:1/v1",
                                                "model": "cloud"},
                                     "local": {"base_url": "http://127.0.0.1:2/v1",
                                               "model": "local"}})
    assert isinstance(fallback, OpenAIBackend)
    assert fallback.model == "local"


def test_make_backend_unknown_raises():
    with pytest.raises(ValueError):
        make_backend("gpt-9000")


def test_null_backend():
    null = NullBackend()
    assert null.health() is False
    assert null.chat([]).ok is False


# ---------------------------------------------------------------------------
# MockBackend
# ---------------------------------------------------------------------------

def test_mock_script_sequence_then_final():
    mock = MockBackend(script=[
        {"thought": "t", "skill": "start", "params": {}},
        '{"thought": "t2", "skill": "hold", "params": {}}',
    ])
    first = mock.chat([{"role": "user", "content": "{}"}])
    second = mock.chat([{"role": "user", "content": "{}"}])
    third = mock.chat([{"role": "user", "content": "{}"}])
    assert json.loads(first.text)["skill"] == "start"
    assert json.loads(second.text)["skill"] == "hold"
    parsed = parse_llm_output(third.text)
    assert isinstance(parsed, Final)
    assert parsed.status == "success"
    assert len(mock.calls) == 3


def test_mock_observation_driven_steps():
    mock = MockBackend()

    def action_for(step):
        obs = {"mission": {"step": step}, "last_skill": None}
        text = json.dumps(obs)
        return json.loads(mock.chat([{"role": "user", "content": text}]).text)

    assert action_for(0)["skill"] == "start"
    assert action_for(1)["skill"] == "move_to_point"
    assert action_for(2)["skill"] == "hold"
    assert action_for(3).get("final", {}).get("status") == "success"
    # steps beyond the script stay on the final step
    assert action_for(10).get("final", {}).get("status") == "success"


def test_mock_observation_driven_last_skill():
    mock = MockBackend()
    obs = {"last_skill": {"name": "start", "ok": True}}
    text = mock.chat([{"role": "user", "content": json.dumps(obs)}]).text
    assert json.loads(text)["skill"] == "move_to_point"

    obs = {"last_skill": {"name": "move_to_point", "ok": True}}
    text = mock.chat([{"role": "user", "content": json.dumps(obs)}]).text
    assert json.loads(text)["skill"] == "hold"

    # failed last skill -> conservative hold
    obs = {"last_skill": {"name": "move_to_point", "ok": False,
                          "message": "timeout"}}
    text = mock.chat([{"role": "user", "content": json.dumps(obs)}]).text
    assert json.loads(text)["skill"] == "hold"


def test_mock_estop_forces_hold():
    mock = MockBackend()
    obs = {"safety": {"estop": True}, "mission": {"step": 1}}
    text = mock.chat([{"role": "user", "content": json.dumps(obs)}]).text
    assert json.loads(text)["skill"] == "hold"


def test_mock_is_deterministic():
    mock = MockBackend()
    obs = {"mission": {"step": 1}, "last_skill": None}
    first = mock.chat([{"role": "user", "content": json.dumps(obs)}]).text
    second = mock.chat([{"role": "user", "content": json.dumps(obs)}]).text
    assert first == second


def test_mock_reads_observation_from_multimodal_content():
    mock = MockBackend()
    obs = {"mission": {"step": 2}}
    messages = [{"role": "user", "content": [
        {"type": "image_url", "image_url": {"url": "data:image/jpeg;base64,x"}},
        {"type": "text", "text": "观测：" + json.dumps(obs)},
    ]}]
    text = mock.chat(messages).text
    assert json.loads(text)["skill"] == "hold"


def test_mock_reset_and_health():
    mock = MockBackend(script=["not-json"])
    mock.chat([])
    assert mock.chat([]).text
    assert mock.health() is True
    mock.reset()
    assert mock.calls == []
    assert mock._index == 0


def test_backend_base_class_chat_not_implemented():
    with pytest.raises(NotImplementedError):
        LLMBackend().chat([])


def test_chat_result_helpers():
    result = ChatResult(ok=True, usage={"prompt_tokens": 3,
                                        "completion_tokens": 2,
                                        "total_tokens": 5})
    assert result.prompt_tokens == 3
    assert result.completion_tokens == 2
    assert result.total_tokens == 5
    assert result.image_tokens is None
    assert result.usage_summary() == {"prompt_tokens": 3,
                                      "completion_tokens": 2,
                                      "total_tokens": 5}
    as_dict = result.to_dict()
    assert as_dict["ok"] is True and as_dict["backend"] == ""


def test_make_backend_flat_config(http_server):
    server, state = build_server(http_server)
    client = make_backend("online", {"base_url": server.url + "/v1",
                                     "model": "flat-model",
                                     "timeout_s": 2.0})
    assert isinstance(client, OpenAIBackend)
    assert client.model == "flat-model"
    assert client.chat([{"role": "user", "content": "x"}]).ok
    assert state["posts"][0]["path"] == "/v1/chat/completions"


def test_make_backend_whole_yaml_config(http_server):
    server, _ = build_server(http_server)
    cfg = {
        "backend": "auto",
        "online": {"base_url": server.url + "/v1", "model": "cloud",
                   "api_key_env": "AGENT_LLM_API_KEY"},
        "local": {"base_url": "http://127.0.0.1:1/v1", "model": "local"},
        "image": {"max_side_px": 960, "jpeg_quality": 85, "max_images": 2},
        "output": {"max_tokens": 64, "temperature": 0.2},
    }
    client = make_backend("online", cfg)
    assert isinstance(client, OpenAIBackend)
    assert client.model == "cloud"
    assert client.config.max_tokens == 64
    assert client.config.temperature == 0.2


def test_backend_names_for_logging():
    online = make_backend("online", {"online": {"base_url": "http://127.0.0.1:1/v1",
                                                "model": "m"}})
    assert online.name == "online" and online.kind == "openai"
    local = make_backend("local", {"local": {"base_url": "http://127.0.0.1:2/v1",
                                             "model": "m"}})
    assert local.name == "local"
    mock = make_backend("mock")
    assert mock.name == "mock" and mock.model == "mock"


def test_make_backend_auto_without_key_goes_local(monkeypatch):
    monkeypatch.delenv("AGENT_LLM_API_KEY", raising=False)
    monkeypatch.delenv("AGENT_LLM_BASE_URL", raising=False)
    picked = make_backend("auto", {
        "online": {"base_url": "http://127.0.0.1:1/v1", "model": "cloud"},
        "local": {"base_url": "http://127.0.0.1:2/v1", "model": "local"},
    })
    # No API key: the online probe is skipped entirely (no network dependency).
    assert isinstance(picked, OpenAIBackend)
    assert picked.name == "local"
    assert picked.model == "local"
