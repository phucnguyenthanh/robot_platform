"""Minimal test case framework for the Python side, exports JSON like the C runner."""
from __future__ import annotations

import json
import time
import traceback
from contextlib import contextmanager


class Suite:
    def __init__(self, name: str):
        self.name = name
        self.results: list[dict] = []
        self._cur: dict | None = None

    @contextmanager
    def case(self, tc_id: str, title: str):
        cur = {"id": tc_id, "title": title, "status": "PASS", "checks": 0, "failed": 0,
               "duration_ms": 0.0, "messages": []}
        self._cur = cur
        t0 = time.perf_counter()
        try:
            yield self
        except Exception as e:  # unexpected error = test case failure
            cur["failed"] += 1
            cur["messages"].append(f"exception: {e!r}")
            traceback.print_exc()
        cur["duration_ms"] = round((time.perf_counter() - t0) * 1000, 2)
        if cur["checks"] == 0:
            cur["failed"] += 1
            cur["messages"].append("test case has no checks")
        if cur["failed"]:
            cur["status"] = "FAIL"
        print(f"[{cur['status']}] {tc_id:<12} {title} ({cur['checks']} checks)")
        for m in cur["messages"]:
            print("    ", m)
        self.results.append(cur)
        self._cur = None

    def check(self, cond: bool, what: str) -> bool:
        assert self._cur is not None
        self._cur["checks"] += 1
        if not cond:
            self._cur["failed"] += 1
            self._cur["messages"].append(what)
        return bool(cond)

    def write_json(self, path: str | None) -> None:
        if path:
            with open(path, "w", encoding="utf-8") as f:
                json.dump({"suite": self.name, "results": self.results}, f, ensure_ascii=False, indent=1)

    def exit_code(self) -> int:
        bad = sum(r["status"] != "PASS" for r in self.results)
        print(f"\n{len(self.results)} test cases, {len(self.results) - bad} passed, {bad} failed")
        return 1 if bad else 0
