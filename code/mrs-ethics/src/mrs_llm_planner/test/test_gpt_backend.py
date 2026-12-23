"""The GPT backend: request format, spending cap, replanning and config. Fake transport only: these
tests never reach OpenAI, need no key and cost nothing."""
import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import pytest
import yaml

from mrs_common import reasons as R
from mrs_llm_planner.llm_client import Completion, LLMConfig, LLMError, LLMTimeout, Message, make_client
from mrs_llm_planner.replan_client import ChatAdapter
from mrs_llm_planner.settings import PARAMETERS, SettingsError, load_settings
from mrs_llm_planner.spend import BudgetExceeded, SpendLedger

MSGS = [Message("system", "be brief"), Message("user", "hi")]
SCHEMA = {"type": "object"}
CONFIG = Path(__file__).resolve().parents[1] / "config" / "planner_gpt.yaml"


def answer(text='{"kind": "agreement"}', tin=1000, tout=100):
    return 200, {"choices": [{"message": {"content": text}}],
                 "usage": {"prompt_tokens": tin, "completion_tokens": tout}}


class Transport:
    def __init__(self, *responses):
        self.responses, self.bodies = list(responses), []

    def __call__(self, url, headers, body, timeout_s):
        self.bodies.append(json.loads(body))
        r = self.responses.pop(0)
        if isinstance(r, Exception):
            raise r
        return r[0], json.dumps(r[1]).encode()


def client(tmp_path, transport, **kw):
    cfg = {"backend": "openai", "model": "gpt-x", "max_tokens": 1000, "max_cost_usd": 1.0, "price_in_usd": 1.0,
           "price_out_usd": 10.0, "spend_file": str(tmp_path / "spend.sqlite"), "max_retries": 0, **kw}
    return make_client(LLMConfig(**cfg), transport=transport, sleep=lambda s: None, api_key="k")


def spent(tmp_path):
    return SpendLedger(tmp_path / "spend.sqlite", 1.0).total()


def test_request_uses_max_completion_tokens_and_can_omit_temperature(tmp_path):
    t = Transport(answer(), answer())
    client(tmp_path, t).complete(MSGS, temperature=0.7)
    client(tmp_path, t, send_temperature=False).complete(MSGS, temperature=0.7)
    assert all(b["max_completion_tokens"] == 1000 and "max_tokens" not in b for b in t.bodies)
    assert t.bodies[0]["temperature"] == 0.7 and "temperature" not in t.bodies[1]


def test_compatible_servers_keep_the_old_request():
    t = Transport(answer())
    make_client(LLMConfig(backend="openai_compatible", model="m", base_url="http://x/v1", send_temperature=False),
                transport=t).complete(MSGS, temperature=0.7)
    assert t.bodies[0]["max_tokens"] == 2000 and t.bodies[0]["temperature"] == 0.7
    assert "max_completion_tokens" not in t.bodies[0]


def test_a_call_is_charged_what_it_used(tmp_path):
    client(tmp_path, Transport(answer(tin=1000, tout=100))).complete(MSGS, temperature=0)
    assert spent(tmp_path) == pytest.approx(0.002)   # 1000 x $1/M + 100 x $10/M


def test_over_the_cap_nothing_is_sent(tmp_path):
    t = Transport(answer())
    with pytest.raises(BudgetExceeded) as e:         # 1000 answer tokens could cost $0.01
        client(tmp_path, t, max_cost_usd=0.005).complete(MSGS, temperature=0)
    assert e.value.reason == R.LLM_ERROR and t.bodies == [] and spent(tmp_path) == 0


def test_the_total_is_shared_and_survives_a_restart(tmp_path):
    client(tmp_path, Transport(answer(tout=900))).complete(MSGS, temperature=0)   # $0.01
    t = Transport(answer())
    with pytest.raises(BudgetExceeded):
        client(tmp_path, t, max_cost_usd=0.015).complete(MSGS, temperature=0)
    assert t.bodies == []


def test_a_timeout_keeps_its_reservation_and_a_refusal_does_not(tmp_path):
    with pytest.raises(LLMError):
        client(tmp_path, Transport((401, {"error": "bad key"}))).complete(MSGS, temperature=0)
    assert spent(tmp_path) == 0
    with pytest.raises(LLMTimeout):
        client(tmp_path, Transport(TimeoutError())).complete(MSGS, temperature=0)
    assert spent(tmp_path) >= 0.01


def test_an_answer_without_usage_is_charged_the_worst_case(tmp_path):
    client(tmp_path, Transport(answer(tin=0, tout=0))).complete(MSGS, temperature=0)
    assert spent(tmp_path) >= 0.01


def test_simultaneous_calls_cannot_pass_the_cap(tmp_path):
    ledger = SpendLedger(tmp_path / "s.sqlite", 1.0)

    def one(_):
        try:
            ledger.reserve("m", 0.3)
            return 1
        except BudgetExceeded:
            return 0
    with ThreadPoolExecutor(8) as pool:
        assert sum(pool.map(one, range(16))) == 3
    assert ledger.total() == pytest.approx(0.9)


def test_replan_chat_answers_and_never_raises(tmp_path):
    t = Transport(answer('{"assignments": []}'), TimeoutError())
    chat = ChatAdapter(client(tmp_path, t), temperature=0.7, timeout=5)
    msgs = [{"role": "user", "content": "fix it"}]
    r = chat.chat(msgs, json_schema=SCHEMA)
    assert r.success and r.content == '{"assignments": []}' and (r.tokens_in, r.tokens_out) == (1000, 100)
    assert r.model_name == "openai/gpt-x" and t.bodies[0]["response_format"]["json_schema"]["schema"] == SCHEMA
    r = chat.chat(msgs, json_schema=SCHEMA)
    assert not r.success and r.error_reason == R.LLM_TIMEOUT


def test_replan_chat_goes_on_without_a_refused_schema(tmp_path):
    t = Transport((400, {"error": "schema"}), answer())
    assert ChatAdapter(client(tmp_path, t), temperature=0, timeout=5).chat(
        [{"role": "user", "content": "x"}], json_schema=SCHEMA).success
    assert t.bodies[1]["response_format"] == {"type": "json_object"}


def test_the_replanner_repairs_a_plan_through_the_adapter():
    from mrs_common import load_sample, plan_from_json
    from mrs_ethical_gate.llm_replanner import LLMReplanner
    plan = plan_from_json(load_sample("valid_two_robots.json"))

    class Fixed:
        model_name = "openai/gpt-x"

        def complete(self, messages, *, temperature, json_mode=True, schema=None):
            return Completion(plan.model_dump_json(), self.model_name, 1.0, 10, 5)

    replanner = LLMReplanner(max_attempts=1, client=ChatAdapter(Fixed(), temperature=0, timeout=5))
    result = replanner._replan_with_llm(plan, [], "rejected", 0)
    assert result.success, result.error_detail
    assert [a.robot_id for a in result.plan.assignments] == [a.robot_id for a in plan.assignments]


def gpt_params():
    return yaml.safe_load(CONFIG.read_text())["/**"]["ros__parameters"]


def test_config_refuses_to_start_until_model_and_prices_are_filled_in():
    p = gpt_params()
    assert set(p) <= set(PARAMETERS)
    for filled in ({}, {"model": "gpt-x"}, {"model": "gpt-x", "price_in_usd": 1.0}):
        with pytest.raises(SettingsError):
            load_settings({**p, **filled}, agent=False)
    s = load_settings({**p, "model": "gpt-x", "price_in_usd": 1.0, "price_out_usd": 10.0}, agent=False)
    assert s.llm.model_name == "openai/gpt-x" and s.llm.max_cost_usd == 2.0 and not s.llm.send_temperature


def test_openai_without_a_cap_is_refused():
    with pytest.raises(SettingsError, match="costs money"):
        load_settings({"backend": "openai", "model": "gpt-x"}, agent=False)


def test_only_model_settings_differ_from_the_default_config():
    default = yaml.safe_load((CONFIG.parent / "planner.yaml").read_text())
    base = {**default["/**"]["ros__parameters"], **default["/**/mrs_agent"]["ros__parameters"],
            **default["mrs_coordinator"]["ros__parameters"]}
    differ = {k for k, v in gpt_params().items() if base.get(k, PARAMETERS[k][1]) != v}
    assert differ == {"backend", "model", "max_cost_usd", "send_temperature", "max_tokens"}
