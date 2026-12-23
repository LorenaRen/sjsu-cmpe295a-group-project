"""The replanner's LLM on the agents' backend (pure Python, no ROS).

The replanner (mrs_ethical_gate.llm_replanner) talks to a chat(messages, json_schema) client that
returns an LLMResponse and never raises. ChatAdapter gives it that on top of any LLMClient, so a
rejected plan is repaired by the same model that wrote it. Ollama and the scripted fake backend keep
the replanner's own Ollama client (coordinator_node).
"""
from __future__ import annotations

import time

from mrs_common import reasons as R
from mrs_ethical_gate.llm_replanner.ollama_client import LLMResponse

from .llm_client import LLMClient, LLMError, Message

REPLAN_BACKENDS = frozenset({"openai", "openai_compatible", "anthropic"})


class ChatAdapter:
    def __init__(self, client: LLMClient, *, temperature: float, timeout: float):
        self.client = client
        self.model = client.model_name
        self.temperature = temperature
        self.timeout = timeout

    def chat(self, messages, json_schema=None) -> LLMResponse:
        msgs = [Message(m["role"], m["content"]) for m in messages]
        start = time.perf_counter()
        try:
            try:
                out = self.client.complete(msgs, temperature=self.temperature, schema=json_schema)
            except LLMError as e:
                # as the agents do: a refused request (HTTP 4xx) may be a refused schema
                if json_schema is None or e.reason != R.LLM_ERROR or not str(e).startswith("HTTP 4"):
                    raise
                out = self.client.complete(msgs, temperature=self.temperature)
        except LLMError as e:
            return LLMResponse(success=False, error_reason=e.reason, error_detail=str(e),
                               latency_ms=(time.perf_counter() - start) * 1e3, model_name=self.model)
        return LLMResponse(success=True, content=out.text, tokens_in=out.tokens_in, tokens_out=out.tokens_out,
                           latency_ms=out.latency_ms, model_name=self.model)
