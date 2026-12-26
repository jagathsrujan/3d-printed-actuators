#!/usr/bin/env python3
"""Antigravity <-> Codex (GPT-6.3-Astra) bridge and continuous verification loop.

Provides deterministic, scriptable control over OpenAI Codex CLI sessions in this
repository so Antigravity can:
  1. Check ChatGPT auth, live Codex quota/rate limits, and saved session state.
  2. Delegate CAD & engineering tasks to Codex (`gpt-6.3-astra`) and persist the
     thread ID for continuous multi-turn context.
  3. Run independent repository verification (`pytest`, `actuators build --verify`,
     `ruff check`).
  4. Execute a continuous engineer (Codex) -> verifier (Antigravity/CI) feedback
     loop that stops cleanly on PASS or rate-limit exhaustion (exit code 42).
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import re
import subprocess
import time
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parent.parent
STATE_DIR = REPO_ROOT / ".codex_state"
SESSION_FILE = STATE_DIR / "session.json"
RUNS_DIR = STATE_DIR / "runs"

DEFAULT_MODEL = "gpt-6.3-astra"
DEFAULT_EFFORT = "high"
RATE_LIMIT_EXIT_CODE = 42

IST = dt.timezone(dt.timedelta(hours=5, minutes=30), name="IST")

RATE_LIMIT_PATTERNS = (
    r"rate.?limit",
    r"usage.?limit",
    r"quota",
    r"too many requests",
    r"429",
    r"try again at",
    r"resets? (?:at|in)",
)


def _ensure_state_dirs() -> None:
    STATE_DIR.mkdir(parents=True, exist_ok=True)
    RUNS_DIR.mkdir(parents=True, exist_ok=True)


def _venv_bin(name: str) -> str:
    candidate = REPO_ROOT / ".venv" / "bin" / name
    if candidate.exists():
        return str(candidate)
    return name


def _load_session() -> dict[str, Any]:
    if SESSION_FILE.exists():
        try:
            return json.loads(SESSION_FILE.read_text(encoding="utf-8"))
        except json.JSONDecodeError:
            return {}
    return {}


def _save_session(data: dict[str, Any]) -> None:
    _ensure_state_dirs()
    SESSION_FILE.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")


def _fmt_epoch(ts: float | None) -> dict[str, str] | None:
    if not ts:
        return None
    utc_dt = dt.datetime.fromtimestamp(ts, tz=dt.UTC)
    ist_dt = utc_dt.astimezone(IST)
    return {
        "utc": utc_dt.strftime("%Y-%m-%d %H:%M:%S UTC"),
        "ist": ist_dt.strftime("%Y-%m-%d %H:%M:%S IST"),
    }


def query_codex_app_server_status() -> dict[str, Any]:
    """Query local `codex app-server --stdio` for account & rate-limit status."""
    proc = subprocess.Popen(
        ["codex", "app-server", "--stdio"],
        cwd=str(REPO_ROOT),
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    assert proc.stdin is not None and proc.stdout is not None

    def rpc(req_id: int, method: str, params: dict[str, Any] | None = None) -> dict[str, Any]:
        msg: dict[str, Any] = {"jsonrpc": "2.0", "id": req_id, "method": method}
        if params is not None:
            msg["params"] = params
        proc.stdin.write(json.dumps(msg) + "\n")
        proc.stdin.flush()
        while True:
            line = proc.stdout.readline()
            if not line:
                return {"error": "EOF from codex app-server"}
            try:
                obj = json.loads(line)
            except json.JSONDecodeError:
                continue
            if obj.get("id") == req_id:
                return obj

    try:
        rpc(1, "initialize", {"clientInfo": {"name": "antigravity-codex-bridge", "version": "0.1.0"}})
        proc.stdin.write(json.dumps({"jsonrpc": "2.0", "method": "initialized"}) + "\n")
        proc.stdin.flush()
        account = rpc(2, "account/read", {}).get("result", {})
        limits = rpc(3, "account/rateLimits/read", {}).get("result", {})
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            proc.kill()

    rl = limits.get("rateLimits") or {}
    primary = rl.get("primary") or {}
    secondary = rl.get("secondary") or {}
    return {
        "account": account.get("account"),
        "ordinaryUsageAllowed": limits.get("ordinaryUsageAllowed"),
        "rateLimitReachedType": rl.get("rateLimitReachedType"),
        "primaryWindow": {
            "usedPercent": primary.get("usedPercent"),
            "windowDurationMins": primary.get("windowDurationMins"),
            "resetsAt": _fmt_epoch(primary.get("resetsAt")),
        },
        "secondaryWindow": {
            "usedPercent": secondary.get("usedPercent"),
            "windowDurationMins": secondary.get("windowDurationMins"),
            "resetsAt": _fmt_epoch(secondary.get("resetsAt")),
        },
    }


def _git_status_files() -> list[str]:
    proc = subprocess.run(
        ["git", "status", "--porcelain"],
        cwd=str(REPO_ROOT),
        capture_output=True,
        text=True,
        check=False,
    )
    return [line.rstrip() for line in proc.stdout.splitlines() if line.strip()]


def _looks_rate_limited(text: str) -> bool:
    low = text.lower()
    return any(re.search(pat, low) for pat in RATE_LIMIT_PATTERNS)


def invoke_codex(
    prompt: str,
    *,
    resume: bool = False,
    thread_id: str | None = None,
    model: str = DEFAULT_MODEL,
    effort: str = DEFAULT_EFFORT,
    sandbox: str = "workspace-write",
    cloud: bool = False,
    env_id: str | None = None,
    timeout_sec: int = 1800,
) -> dict[str, Any]:
    """Run or resume a Codex CLI session and capture structured outputs."""
    _ensure_state_dirs()
    stamp = dt.datetime.now(dt.UTC).strftime("%Y%m%dT%H%M%SZ")
    run_dir = RUNS_DIR / stamp
    run_dir.mkdir(parents=True, exist_ok=True)
    events_path = run_dir / "events.jsonl"
    last_msg_path = run_dir / "last_message.md"
    stderr_path = run_dir / "stderr.log"

    session = _load_session()
    resolved_thread = thread_id or (session.get("thread_id") if resume else None)

    cmd: list[str] = ["codex", "exec"]
    if resume and resolved_thread:
        cmd.append("resume")
        if cloud:
            cmd.append("--cloud")
        cmd.extend(["-m", model, "--effort", effort, "--json", "-o", str(last_msg_path)])
        if not cloud:
            cmd.extend(["--approvals-reviewer", "auto-review"])
        cmd.extend([resolved_thread, prompt])
    else:
        if cloud:
            cmd.append("--cloud")
            if env_id:
                cmd.extend(["--env", env_id])
        else:
            cmd.extend(["-s", sandbox, "-C", str(REPO_ROOT), "--trust", "--approvals-reviewer", "auto-review"])
        cmd.extend(["-m", model, "--effort", effort, "--json", "-o", str(last_msg_path), prompt])

    started = time.time()
    with events_path.open("w", encoding="utf-8") as f_out, stderr_path.open("w", encoding="utf-8") as f_err:
        proc = subprocess.run(
            cmd,
            cwd=str(REPO_ROOT),
            stdin=subprocess.DEVNULL,
            stdout=f_out,
            stderr=f_err,
            text=True,
            timeout=timeout_sec,
            check=False,
        )
    elapsed = round(time.time() - started, 2)

    stdout_text = events_path.read_text(encoding="utf-8", errors="replace")
    stderr_text = stderr_path.read_text(encoding="utf-8", errors="replace")

    discovered_thread = resolved_thread
    errors: list[str] = []
    usage: dict[str, Any] | None = None
    turn_failed = False

    for raw in stdout_text.splitlines():
        raw = raw.strip()
        if not raw:
            continue
        try:
            ev = json.loads(raw)
        except json.JSONDecodeError:
            continue
        ev_type = ev.get("type", "")
        if ev_type == "thread.started" and ev.get("thread_id"):
            discovered_thread = ev["thread_id"]
        elif ev_type == "turn.completed" and isinstance(ev.get("usage"), dict):
            usage = ev["usage"]
        elif ev_type in ("error", "turn.failed"):
            turn_failed = True
            err_msg = ev.get("message") or json.dumps(ev.get("error", ev))
            errors.append(str(err_msg))

    last_message = last_msg_path.read_text(encoding="utf-8").strip() if last_msg_path.exists() else ""
    combined_err = "\n".join(errors + ([stderr_text.strip()] if stderr_text.strip() else []))
    rate_limited = (proc.returncode != 0 or turn_failed) and _looks_rate_limited(combined_err + "\n" + last_message)

    if discovered_thread:
        session.update(
            {
                "thread_id": discovered_thread,
                "model": model,
                "effort": effort,
                "cloud": cloud,
                "updated_at_utc": dt.datetime.now(dt.UTC).isoformat(),
                "last_run_dir": str(run_dir.relative_to(REPO_ROOT)),
            }
        )
        _save_session(session)

    return {
        "ok": proc.returncode == 0 and not turn_failed,
        "exit_code": RATE_LIMIT_EXIT_CODE if rate_limited else proc.returncode,
        "rate_limited": rate_limited,
        "thread_id": discovered_thread,
        "model": model,
        "effort": effort,
        "elapsed_sec": elapsed,
        "usage": usage,
        "errors": errors,
        "stderr_tail": stderr_text.strip()[-1000:] if stderr_text else "",
        "last_message": last_message,
        "git_status": _git_status_files(),
        "run_dir": str(run_dir.relative_to(REPO_ROOT)),
    }


def run_verification(target: str = "all", render: bool = False, skip_build: bool = False) -> dict[str, Any]:
    """Run deterministic repository verification gates."""
    checks: list[dict[str, Any]] = []

    def _run_step(name: str, cmd: list[str], timeout: int = 600) -> bool:
        t0 = time.time()
        proc = subprocess.run(
            cmd,
            cwd=str(REPO_ROOT),
            capture_output=True,
            text=True,
            timeout=timeout,
            check=False,
        )
        ok = proc.returncode == 0
        checks.append(
            {
                "name": name,
                "cmd": " ".join(cmd),
                "ok": ok,
                "returncode": proc.returncode,
                "elapsed_sec": round(time.time() - t0, 2),
                "stdout_tail": proc.stdout.strip()[-2500:],
                "stderr_tail": proc.stderr.strip()[-1500:],
            }
        )
        return ok

    ruff_bin = _venv_bin("ruff")
    if Path(ruff_bin).exists() or subprocess.run(["which", ruff_bin], capture_output=True, check=False).returncode == 0:
        _run_step("ruff", [ruff_bin, "check", "--select", "E9,F63,F7,F82", "src", "tests", "scripts"])

    _run_step("pytest", [_venv_bin("pytest"), "-v"])

    if not skip_build:
        build_cmd = [_venv_bin("actuators"), "build", target, "--out", "outputs", "--verify"]
        if render:
            build_cmd.append("--render")
        _run_step(f"actuators_build_{target}", build_cmd, timeout=900)

    overall_ok = all(c["ok"] for c in checks)
    return {
        "ok": overall_ok,
        "checks": checks,
        "git_status": _git_status_files(),
    }


def _format_verify_feedback(v: dict[str, Any]) -> str:
    lines = ["Independent Antigravity verification FAILED. Fix every failing gate with deterministic proofs:"]
    for c in v["checks"]:
        status = "PASS" if c["ok"] else f"FAIL (rc={c['returncode']})"
        lines.append(f"\n### Check: {c['name']} — {status}")
        if not c["ok"]:
            if c["stdout_tail"]:
                lines.append("STDOUT:\n```\n" + c["stdout_tail"][-1800:] + "\n```")
            if c["stderr_tail"]:
                lines.append("STDERR:\n```\n" + c["stderr_tail"][-1000:] + "\n```")
    lines.append("\nFix all issues, re-run verification locally, and report exact numerical proofs.")
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description="Antigravity <-> Codex (GPT-6.3-Astra) bridge")
    sub = parser.add_subparsers(dest="cmd", required=True)

    sub.add_parser("status", help="Show Codex auth, live rate limits, and saved repo session")

    p_run = sub.add_parser("run", help="Start a new Codex task in this repository")
    p_run.add_argument("prompt", help="Task prompt for Codex")
    p_run.add_argument("-m", "--model", default=DEFAULT_MODEL)
    p_run.add_argument("--effort", default=DEFAULT_EFFORT)
    p_run.add_argument("-s", "--sandbox", default="workspace-write")
    p_run.add_argument("--cloud", action="store_true")
    p_run.add_argument("--env", dest="env_id", default=None)

    p_res = sub.add_parser("resume", help="Resume the saved Codex session with a follow-up prompt")
    p_res.add_argument("prompt", help="Follow-up prompt or verification feedback")
    p_res.add_argument("--thread", default=None, help="Explicit thread UUID (defaults to saved session)")
    p_res.add_argument("-m", "--model", default=DEFAULT_MODEL)
    p_res.add_argument("--effort", default=DEFAULT_EFFORT)
    p_res.add_argument("--cloud", action="store_true")

    p_ver = sub.add_parser("verify", help="Run deterministic repo verification gates")
    p_ver.add_argument("--target", default="all")
    p_ver.add_argument("--render", action="store_true")
    p_ver.add_argument("--skip-build", action="store_true")

    p_loop = sub.add_parser("loop", help="Run continuous Codex engineering -> verification feedback loop")
    p_loop.add_argument("goal", help="Initial CAD/engineering task for Codex")
    p_loop.add_argument("--max-iters", type=int, default=4)
    p_loop.add_argument("--target", default="all")
    p_loop.add_argument("--render", action="store_true")
    p_loop.add_argument("--skip-build", action="store_true")
    p_loop.add_argument("--resume", action="store_true", help="Continue existing saved thread instead of starting fresh")
    p_loop.add_argument("-m", "--model", default=DEFAULT_MODEL)
    p_loop.add_argument("--effort", default=DEFAULT_EFFORT)

    args = parser.parse_args()

    if args.cmd == "status":
        login_proc = subprocess.run(["codex", "login", "status"], capture_output=True, text=True, check=False)
        out = {
            "cli_login_status": login_proc.stdout.strip() or login_proc.stderr.strip(),
            "app_server": query_codex_app_server_status(),
            "saved_session": _load_session(),
            "default_model": DEFAULT_MODEL,
        }
        print(json.dumps(out, indent=2))
        return 0

    if args.cmd == "run":
        res = invoke_codex(
            args.prompt,
            resume=False,
            model=args.model,
            effort=args.effort,
            sandbox=args.sandbox,
            cloud=args.cloud,
            env_id=args.env_id,
        )
        print(json.dumps(res, indent=2))
        return int(res["exit_code"])

    if args.cmd == "resume":
        res = invoke_codex(
            args.prompt,
            resume=True,
            thread_id=args.thread,
            model=args.model,
            effort=args.effort,
            cloud=args.cloud,
        )
        print(json.dumps(res, indent=2))
        return int(res["exit_code"])

    if args.cmd == "verify":
        res = run_verification(target=args.target, render=args.render, skip_build=args.skip_build)
        print(json.dumps(res, indent=2))
        return 0 if res["ok"] else 1

    if args.cmd == "loop":
        history: list[dict[str, Any]] = []
        prompt = args.goal
        use_resume = args.resume
        for idx in range(1, args.max_iters + 1):
            codex_res = invoke_codex(
                prompt,
                resume=use_resume,
                model=args.model,
                effort=args.effort,
            )
            use_resume = True
            if codex_res["rate_limited"]:
                history.append({"iter": idx, "codex": codex_res, "verify": None})
                print(json.dumps({"ok": False, "stopped_reason": "rate_limited", "history": history}, indent=2))
                return RATE_LIMIT_EXIT_CODE
            if not codex_res["ok"]:
                history.append({"iter": idx, "codex": codex_res, "verify": None})
                print(json.dumps({"ok": False, "stopped_reason": "codex_error", "history": history}, indent=2))
                return 1

            ver_res = run_verification(target=args.target, render=args.render, skip_build=args.skip_build)
            history.append({"iter": idx, "codex": codex_res, "verify": ver_res})
            if ver_res["ok"]:
                print(json.dumps({"ok": True, "iterations": idx, "thread_id": codex_res["thread_id"], "history": history}, indent=2))
                return 0
            prompt = _format_verify_feedback(ver_res)

        print(json.dumps({"ok": False, "stopped_reason": "max_iters_reached", "history": history}, indent=2))
        return 2

    return 1


if __name__ == "__main__":
    raise SystemExit(main())
