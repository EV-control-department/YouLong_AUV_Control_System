"""Minimal OpenAI-compatible stub used ONLY for the key-less online-path E2E.

It proves the agent's online HTTP backend / JSON protocol works end-to-end.
Set a real online model with AGENT_LLM_BASE_URL/MODEL/API_KEY instead.
"""
import json
from http.server import BaseHTTPRequestHandler, HTTPServer

SCRIPT = [
    {"thought": "初始化 odom", "skill": "start", "params": {}},
    {"thought": "前往目标点", "skill": "move_to_point",
     "params": {"x": 0.8, "y": 0.0, "z": 0.0, "yaw": 0.0}},
    {"thought": "原地保持", "skill": "hold", "params": {}},
    {"thought": "完成", "final": {"status": "success", "report": "fake-online E2E ok"}},
]
COUNT = {"n": 0}


class Handler(BaseHTTPRequestHandler):
    def _send(self, code, obj):
        body = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path.rstrip("/") in ("/v1/models", "/v1"):
            self._send(200, {"object": "list",
                             "data": [{"id": "fake-online", "object": "model"}]})
        else:
            self._send(200, {"ok": True})

    def do_POST(self):
        n = int(self.headers.get("Content-Length", "0"))
        self.rfile.read(n)
        idx = min(COUNT["n"], len(SCRIPT) - 1)
        COUNT["n"] += 1
        content = json.dumps(SCRIPT[idx], ensure_ascii=False)
        self._send(200, {
            "id": "chatcmpl-fake", "object": "chat.completion",
            "model": "fake-online",
            "choices": [{"index": 0, "finish_reason": "stop",
                         "message": {"role": "assistant", "content": content}}],
            "usage": {"prompt_tokens": 100, "completion_tokens": 20,
                      "total_tokens": 120},
        })

    def log_message(self, *args):
        pass


if __name__ == "__main__":
    HTTPServer(("127.0.0.1", 18080), Handler).serve_forever()
