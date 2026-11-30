#!/usr/bin/env python3
"""
run_tests.py - Runs every automated test level and generates docs/test/RC-TR-test-report.md.

    python3 tools/run_tests.py            (or: make report)

Data sources:
  docs/spec/RC-SPEC-02-requirements.md   requirements table (REQ-...)
  docs/test/RC-TC-test-cases.md          test case index (TC-...) + traceability
  build/results_*.json                   C / Python / E2E results
  docs/test/hil_results.json             hardware test results (if any, hand-written)
  docs/test/RC-OBS-observations.md       observations (§1 inserted verbatim)
"""
from __future__ import annotations

import datetime as dt
import json
import os
import platform
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / "build"
DOCS = ROOT / "docs"
REPORT = DOCS / "test" / "RC-TR-test-report.md"
WARN = "-Wall -Wextra -Werror -Wshadow -Wdouble-promotion -Wstrict-prototypes -Wundef".split()
LEVEL_ORDER = ["Build", "Unit", "Integration", "Host", "System", "Hardware"]

results: dict[str, dict] = {}


def sh(cmd, timeout=600):
    p = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, timeout=timeout,
                       shell=isinstance(cmd, str))
    return p.returncode, p.stdout, p.stderr


def tail(text: str, n: int = 6) -> list[str]:
    lines = [l for l in text.strip().splitlines() if l.strip()]
    return lines[-n:]


def record(tc_id, title, ok, msgs=(), status=None, checks=1):
    results[tc_id] = {
        "id": tc_id, "title": title,
        "status": status or ("PASS" if ok else "FAIL"),
        "checks": checks, "failed": 0 if ok or status else 1,
        "duration_ms": 0.0, "messages": list(msgs),
    }
    print(f"[{results[tc_id]['status']}] {tc_id:<12} {title}")


def first_line(cmd):
    try:
        rc, out, err = sh(cmd)
        return (out or err).strip().splitlines()[0] if rc == 0 else "none"
    except Exception:
        return "none"


# ---------------------------------------------------------------------------
# Running the tests
# ---------------------------------------------------------------------------
def run_all() -> None:
    if BUILD.exists():
        shutil.rmtree(BUILD)

    rc, out, err = sh(["make", "build/test_rc", "build/rc_sim"])
    record("TC-BLD-001", "GCC build with -Werror", rc == 0, [] if rc == 0 else tail(out + err))
    if rc != 0:
        return

    if shutil.which("clang"):
        files = [str(p) for d in ("src", "drivers", "profiles", "ports/posix") for p in sorted((ROOT / d).glob("*.c"))]
        rc, out, err = sh(["clang", "-std=c11", *WARN, "-Iinclude", "-Iports/posix", "-fsyntax-only", *files])
        record("TC-BLD-002", "Clang build with -Werror", rc == 0, tail(out + err))
    else:
        record("TC-BLD-002", "Clang build with -Werror", True, ["clang not available on this machine"], status="NOT RUN", checks=0)

    rc, out, err = sh(["make", "check-ports"])
    record("TC-BLD-003", "Embedded ports compile with stub headers", rc == 0, [] if rc == 0 else tail(out + err))

    with tempfile.NamedTemporaryFile("w", suffix=".cpp", delete=False) as f:
        f.write("".join(f'#include "rc/{h.name}"\n' for h in sorted((ROOT / "include/rc").glob("*.h"))))
        f.write("int main() { return 0; }\n")
        cpp = f.name
    cxx = shutil.which("g++") or shutil.which("clang++")
    if cxx:
        rc, out, err = sh([cxx, "-std=c++17", "-Wall", "-Wextra", "-Werror", "-Iinclude", "-fsyntax-only", cpp])
        record("TC-BLD-004", "Public headers compile as C++17", rc == 0, tail(out + err))
    else:
        record("TC-BLD-004", "Public headers compile as C++17", True, ["no C++ compiler available"],
               status="NOT RUN", checks=0)
    os.unlink(cpp)

    banned = re.compile(r"\b(malloc|calloc|realloc|free)\s*\(|#\s*include\s*[<\"](FreeRTOS|task|semphr|stm32|main|pthread)")
    hits = []
    for d in ("src", "drivers", "profiles"):
        for p in sorted((ROOT / d).glob("*.[ch]")):
            for i, line in enumerate(p.read_text(encoding="utf-8").splitlines(), 1):
                code = line.split("//")[0]
                if banned.search(code) and not code.strip().startswith("*"):
                    hits.append(f"{p.relative_to(ROOT)}:{i}: {line.strip()}")
    record("TC-BLD-006", "Code scan: no dynamic allocation / RTOS API in the core", not hits, hits[:8])

    rc, out, err = sh(["./build/test_rc", "--json", "build/results_c.json", "--vectors", "build/vectors.txt"])
    print(out)
    san = [l for l in err.splitlines() if "runtime error" in l or "AddressSanitizer" in l or "LeakSanitizer" in l]
    record("TC-BLD-005", "C tests run clean under ASan/UBSan", not san and (BUILD / "results_c.json").exists(), san[:8])

    rc, out, err = sh([sys.executable, "tools/test_rc_proto.py", "--vectors", "build/vectors.txt",
                       "--json", "build/results_py.json"])
    print(out, err)
    rc, out, err = sh([sys.executable, "tools/test_e2e.py", "--sim", "build/rc_sim",
                       "--json", "build/results_e2e.json"], timeout=300)
    print(out, err)

    for name in ("results_c.json", "results_py.json", "results_e2e.json"):
        p = BUILD / name
        if p.exists():
            for r in json.loads(p.read_text(encoding="utf-8"))["results"]:
                results[r["id"]] = r
    hil = DOCS / "test" / "hil_results.json"
    if hil.exists():
        for r in json.loads(hil.read_text(encoding="utf-8"))["results"]:
            r.setdefault("title", "")
            r.setdefault("duration_ms", 0.0)
            r.setdefault("messages", [])
            results[r["id"]] = r


# ---------------------------------------------------------------------------
# Reading the documents
# ---------------------------------------------------------------------------
def md_rows(path: Path, prefix: str, section: str | None = None) -> list[list[str]]:
    """Table rows starting with `| prefix`. If `section` is given, only read within that section."""
    text = path.read_text(encoding="utf-8")
    if section:
        m = re.search(rf"^## {re.escape(section)}.*?$(.*?)(?=^## |\Z)", text, re.S | re.M)
        text = m.group(1) if m else ""
    rows = []
    for line in text.splitlines():
        if line.startswith(f"| {prefix}"):
            rows.append([c.strip() for c in line.strip().strip("|").split("|")])
    return rows


def load_docs():
    reqs = {}
    for c in md_rows(DOCS / "spec" / "RC-SPEC-02-requirements.md", "REQ-"):
        reqs[c[0]] = {"text": c[1], "prio": c[2], "method": c[3]}
    tcs = {}
    for c in md_rows(DOCS / "test" / "RC-TC-test-cases.md", "TC-", section="1. Index"):
        tcs[c[0]] = {"title": c[1], "level": c[2], "reqs": [r.strip() for r in c[3].split(",") if r.strip()],
                     "exec": c[4]}
    return reqs, tcs


def observations() -> str:
    p = DOCS / "test" / "RC-OBS-observations.md"
    if not p.exists():
        return "_None._"
    text = p.read_text(encoding="utf-8")
    m = re.search(r"## 1\. List\s*\n(.*?)(\n## |\Z)", text, re.S)
    return m.group(1).strip() if m else "_None._"


# ---------------------------------------------------------------------------
# Generating the report
# ---------------------------------------------------------------------------
LABEL = {"PASS": "PASS", "FAIL": "FAIL", "NOT RUN": "NOT RUN"}


def status_of(tc_id):
    r = results.get(tc_id)
    return r["status"] if r else "NOT RUN"


def verdict(req_id, req, tcs):
    cov = [t for t, v in tcs.items() if req_id in v["reqs"]]
    st = [status_of(t) for t in cov]
    if not cov:
        if "T" in [m.strip() for m in req["method"].split(",")]:
            return cov, "MISSING TEST"
        return cov, "MANUAL REVIEW"
    if "FAIL" in st:
        return cov, "FAIL"
    if all(s == "PASS" for s in st):
        return cov, "PASS"
    if "PASS" in st:
        return cov, "PASS (PC), AWAITING HIL"
    return cov, "NOT VERIFIED"


def git_info():
    if not (ROOT / ".git").exists():
        return "none (not a git repository)"
    rc, out, _ = sh(["git", "rev-parse", "--short", "HEAD"])
    rc2, dirty, _ = sh(["git", "status", "--porcelain"])
    if rc != 0:
        return "unknown"
    return out.strip() + (" (uncommitted changes)" if dirty.strip() else "")


def write_report(reqs, tcs) -> int:
    now = dt.datetime.now().astimezone()
    version = (ROOT / "VERSION").read_text().strip() if (ROOT / "VERSION").exists() else "?"
    L = []
    w = L.append
    w("# RC-TR — Test Result Report\n")
    w("> **Auto-generated document** by `tools/run_tests.py` (`make report`). Do not edit by hand; "
      "manual notes go in `RC-OBS-observations.md`.\n")
    w("| Item | Value |\n|---|---|")
    w(f"| Document ID | RC-TR |\n| Software | robot_core {version} |")
    w(f"| Run time | {now.strftime('%Y-%m-%d %H:%M:%S %Z (UTC%z)')} |")
    w(f"| Commit | {git_info()} |")
    w("| Reference documents | RC-SPEC-02 (requirements), RC-TC (test cases), RC-TP (plan) |\n")

    w("## 1. Environment\n")
    w("| Component | Version |\n|---|---|")
    w(f"| Operating system | {platform.platform()} |")
    w(f"| GCC | {first_line(['gcc', '--version'])} |")
    w(f"| Clang | {first_line(['clang', '--version']) if shutil.which('clang') else 'none'} |")
    w(f"| Python | {platform.python_version()} |")
    w("| Sanitizer | AddressSanitizer + UndefinedBehaviorSanitizer (test C) |")
    w("| Hardware | None (HIL: see §3, Hardware level) |\n")

    # --- summary
    all_ids = list(tcs.keys()) + [i for i in results if i not in tcs]
    by_level: dict[str, list[str]] = {}
    for i in all_ids:
        lvl = tcs[i]["level"] if i in tcs else "Other"
        by_level.setdefault(lvl, []).append(i)
    w("## 2. Summary\n")
    w("| Level | TCs | Pass | Fail | Not run | Checks |\n|---|---|---|---|---|---|")
    tot = {"n": 0, "PASS": 0, "FAIL": 0, "NOT RUN": 0, "checks": 0}
    for lvl in LEVEL_ORDER + [k for k in by_level if k not in LEVEL_ORDER]:
        ids = by_level.get(lvl, [])
        if not ids:
            continue
        c = {s: sum(status_of(i) == s for i in ids) for s in ("PASS", "FAIL", "NOT RUN")}
        chk = sum(results[i]["checks"] for i in ids if i in results)
        w(f"| {lvl} | {len(ids)} | {c['PASS']} | {c['FAIL']} | {c['NOT RUN']} | {chk} |")
        tot["n"] += len(ids)
        tot["checks"] += chk
        for s in c:
            tot[s] += c[s]
    w(f"| **Total** | **{tot['n']}** | **{tot['PASS']}** | **{tot['FAIL']}** | **{tot['NOT RUN']}** | "
      f"**{tot['checks']}** |\n")

    auto_ids = [i for i in all_ids if not (i in tcs and tcs[i]["exec"] == "HIL")]
    auto_fail = [i for i in auto_ids if status_of(i) == "FAIL"]
    auto_missing = [i for i in auto_ids if status_of(i) == "NOT RUN" and i not in ("TC-BLD-002", "TC-BLD-004")]
    hil_ids = [i for i in tcs if tcs[i]["exec"] == "HIL"]
    hil_pending = [i for i in hil_ids if status_of(i) != "PASS"]

    # --- traceability
    rows, vcount = [], {}
    gaps = []
    for rid, req in reqs.items():
        cov, v = verdict(rid, req, tcs)
        vcount[v] = vcount.get(v, 0) + 1
        if v in ("MISSING TEST", "FAIL") and req["prio"] == "Mandatory":
            gaps.append(rid)
        cov_txt = ", ".join(f"{t} ({LABEL[status_of(t)]})" for t in cov) or "—"
        rows.append(f"| {rid} | {req['prio']} | {req['method']} | {cov_txt} | **{v}** |")

    if not auto_fail and not auto_missing and not gaps:
        concl = ("**All automated tests pass.** Ready to proceed to hardware testing (RC-TP §6.2). "
                 + (f"Not yet ready for the 1.0 release: {len(hil_pending)} HIL tests not yet passed/run."
                    if hil_pending else "All HIL tests have passed."))
    else:
        concl = (f"**Not passed.** {len(auto_fail)} automated tests failed, {len(auto_missing)} automated tests have no result, "
                 f"{len(gaps)} mandatory requirements are not verified.")
    w(f"**Conclusion:** {concl}\n")

    # --- details
    w("## 3. Results by test case\n")
    for lvl in LEVEL_ORDER + [k for k in by_level if k not in LEVEL_ORDER]:
        ids = by_level.get(lvl, [])
        if not ids:
            continue
        w(f"### {lvl}\n")
        w("| ID | Title | Result | Checks | Time (ms) |\n|---|---|---|---|---|")
        for i in ids:
            r = results.get(i)
            title = tcs[i]["title"] if i in tcs else (r or {}).get("title", "")
            if r:
                w(f"| {i} | {title} | {LABEL[r['status']]} | {r['checks'] - r['failed']}/{r['checks']} | "
                  f"{r.get('duration_ms', 0):.1f} |")
            else:
                w(f"| {i} | {title} | NOT RUN | — | — |")
        w("")

    w("## 4. Failure details and notes from the run\n")
    any_msg = False
    for i in all_ids:
        r = results.get(i)
        if r and r.get("messages"):
            any_msg = True
            w(f"- **{i}** ({LABEL[r['status']]}):")
            for m in r["messages"]:
                w(f"  - `{m}`")
    if not any_msg:
        w("_No failures._")
    w("")

    w("## 5. Requirements traceability matrix\n")
    w("| Verdict | Requirements |\n|---|---|")
    for k in ("PASS", "PASS (PC), AWAITING HIL", "NOT VERIFIED", "MANUAL REVIEW", "MISSING TEST", "FAIL"):
        if k in vcount:
            w(f"| {k} | {vcount[k]} |")
    w(f"| **Total** | **{len(reqs)}** |\n")
    w("| Requirement | Priority | Verification | Test cases (result) | Verdict |\n|---|---|---|---|---|")
    L.extend(rows)
    w("")

    w("## 6. Document ↔ result consistency check\n")
    issues = []
    for i in results:
        if i not in tcs:
            issues.append(f"`{i}` has a result but is not in RC-TC.")
    for i, v in tcs.items():
        if v["exec"] != "HIL" and i not in results:
            issues.append(f"`{i}` is in RC-TC but has no automated result.")
        for rq in v["reqs"]:
            if rq not in reqs:
                issues.append(f"`{i}` references a non-existent requirement `{rq}`.")
    w("\n".join(f"- {x}" for x in issues) if issues else "_No discrepancies._")
    w("")

    w("## 7. Observations (from RC-OBS)\n")
    w(observations())
    w("")

    w("## 8. Remaining items\n")
    if hil_pending:
        w("| ID | Title | Status |\n|---|---|---|")
        for i in hil_pending:
            w(f"| {i} | {tcs[i]['title']} | {LABEL[status_of(i)]} |")
    else:
        w("_None remaining._")
    w("")

    REPORT.write_text("\n".join(L) + "\n", encoding="utf-8")
    print(f"\nWrote {REPORT.relative_to(ROOT)}")
    print("Conclusion:", re.sub(r"\*\*", "", concl))
    return 1 if (auto_fail or auto_missing or gaps) else 0


def main() -> int:
    run_all()
    reqs, tcs = load_docs()
    return write_report(reqs, tcs)


if __name__ == "__main__":
    sys.exit(main())
