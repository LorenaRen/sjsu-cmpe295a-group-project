"""A hard spending cap for paid LLM backends (pure Python, no ROS).

Every agent and the coordinator's replanner is its own process, so the running total lives in one
SQLite file they share. Before a call, its worst-case cost is reserved; if that would pass the cap,
the call is refused and never sent. After the call the reservation is replaced by the real cost.

The worst case is an upper bound: a token is at least one byte, so the request's bytes bound the
prompt tokens, and max_tokens bounds the answer (reasoning tokens included). A call that may have
been billed without telling us its usage (a timeout, a lost connection) keeps its full reservation.
Not covered: a connection lost and then retried inside one call counts once.

The total covers everything ever recorded in the file, not one run. To start over, use a new file.
Costs are only as right as the prices in the settings: also set a limit in the provider's console.
"""
from __future__ import annotations

import json
import sqlite3
import time
from contextlib import closing
from pathlib import Path
from typing import Optional, Sequence, Union

from .llm_client import Completion, LLMClient, LLMError, Message

OVERHEAD_TOKENS = 100   # chat formatting around the messages


class BudgetExceeded(LLMError):
    """The call was not sent: it could have passed the spending cap."""


class SpendLedger:
    def __init__(self, path: Union[str, Path], cap_usd: float):
        if cap_usd <= 0:
            raise ValueError("cap_usd must be > 0")
        self.path = Path(path).expanduser()
        self.cap_usd = cap_usd
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with closing(self._connect()) as db:
            db.execute("CREATE TABLE IF NOT EXISTS spend (id INTEGER PRIMARY KEY, wall_time REAL NOT NULL,"
                       " model TEXT NOT NULL, usd REAL NOT NULL, settled INTEGER NOT NULL)")

    def _connect(self) -> sqlite3.Connection:
        return sqlite3.connect(self.path, timeout=30.0, isolation_level=None)

    def total(self) -> float:
        with closing(self._connect()) as db:
            return db.execute("SELECT COALESCE(SUM(usd), 0) FROM spend").fetchone()[0]

    def reserve(self, model: str, usd: float) -> int:
        """Book the worst case, or raise BudgetExceeded. Checked and written under one lock."""
        with closing(self._connect()) as db:
            db.execute("BEGIN IMMEDIATE")
            try:
                (spent,) = db.execute("SELECT COALESCE(SUM(usd), 0) FROM spend").fetchone()
                if spent + usd > self.cap_usd:
                    raise BudgetExceeded(f"spending cap: ${spent:.4f} of ${self.cap_usd:.2f} used, and this call "
                                         f"could cost ${usd:.4f}; not sent ({self.path})")
                row = db.execute("INSERT INTO spend (wall_time, model, usd, settled) VALUES (?, ?, ?, 0)",
                                 (time.time(), model, usd)).lastrowid
                db.execute("COMMIT")
                return row
            except BaseException:
                db.execute("ROLLBACK")
                raise

    def settle(self, row: int, usd: float) -> None:
        with closing(self._connect()) as db:
            db.execute("UPDATE spend SET usd = ?, settled = 1 WHERE id = ?", (usd, row))


class CappedClient:
    """Wraps an LLMClient: reserves before every call, settles after it."""

    def __init__(self, inner: LLMClient, ledger: SpendLedger, *, price_in: float, price_out: float,
                 max_tokens: int):
        self.inner = inner
        self.ledger = ledger
        self.price_in, self.price_out = price_in, price_out   # USD per million tokens
        self.max_tokens = max_tokens
        self.model_name = inner.model_name

    def _usd(self, tokens_in: int, tokens_out: int) -> float:
        return (tokens_in * self.price_in + tokens_out * self.price_out) / 1e6

    def complete(self, messages: Sequence[Message], *, temperature: float, json_mode: bool = True,
                 schema: Optional[dict] = None) -> Completion:
        request = json.dumps([[m.role, m.content] for m in messages] + [schema], ensure_ascii=False)
        bound = len(request.encode()) + OVERHEAD_TOKENS
        row = self.ledger.reserve(self.model_name, self._usd(bound, self.max_tokens))
        try:
            out = self.inner.complete(messages, temperature=temperature, json_mode=json_mode, schema=schema)
        except LLMError as e:
            if e.status is not None:   # the server refused the request: no answer, nothing billed
                self.ledger.settle(row, 0.0)
            raise
        if out.tokens_in or out.tokens_out:   # no usage reported: keep the worst case
            self.ledger.settle(row, self._usd(out.tokens_in, out.tokens_out))
        return out
