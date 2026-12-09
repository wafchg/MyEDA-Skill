"""
MyEDA Schematic L1 - CLI Connection & Session Manager
零第三方依赖（仅 Python 标准库），统一处理：
1. 自动检测 lceda-pro / easyeda-pro CLI 安装路径
2. doctor 探测、mode query、session list
3. 跨进程全局互斥锁（OS 内核文件锁，进程崩溃自动释放），支持多 AI 并发自动排队不卡顿
4. 同工程/通用活跃 Session 自动复用与安全销毁（绝不误关 origin=user 用户窗口，杜绝重复弹窗）
5. 所有 invoke 统一走临时 --code-file，彻底避开 Windows 32KB 命令行限制与引号转义问题
"""

from __future__ import annotations

import json
import os
import platform
import subprocess
import tempfile
import threading
import time
from contextlib import contextmanager
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, Iterator, List, Optional

if platform.system().lower() == "windows":
    import msvcrt
else:
    import fcntl


_PROCESS_LOCK = threading.RLock()
_LOCK_DEPTH = 0
_LOCK_FD: Optional[int] = None


def env_flag(name: str, default: bool = False) -> bool:
    """Parse boolean environment variable (1/true/yes/on)."""
    raw = os.environ.get(name)
    if raw is None:
        return default
    return raw.strip().lower() in ("1", "true", "yes", "on")


def _default_lock_path() -> Path:
    custom = os.environ.get("MYEDA_LOCK_FILE")
    if custom:
        return Path(custom).expanduser().resolve()
    return Path(tempfile.gettempdir()) / "myeda_lceda_cli.lock"


def _default_lock_timeout(override: Optional[float] = None) -> float:
    if override is not None:
        return float(override)
    raw = os.environ.get("MYEDA_LOCK_TIMEOUT")
    if raw:
        try:
            return max(1.0, float(raw))
        except ValueError:
            pass
    return 300.0


def _try_lock_fd(fd: int) -> bool:
    if platform.system().lower() == "windows":
        try:
            os.lseek(fd, 0, os.SEEK_SET)
            msvcrt.locking(fd, msvcrt.LK_NBLCK, 1)
            return True
        except OSError:
            return False
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        return True
    except OSError:
        return False


def _unlock_fd(fd: int) -> None:
    if platform.system().lower() == "windows":
        try:
            os.lseek(fd, 0, os.SEEK_SET)
            msvcrt.locking(fd, msvcrt.LK_UNLCK, 1)
        except OSError:
            pass
    else:
        try:
            fcntl.flock(fd, fcntl.LOCK_UN)
        except OSError:
            pass


@contextmanager
def eda_desktop_lock(
    timeout_sec: Optional[float] = None,
    poll_interval: float = 0.25,
    owner: str = "",
) -> Iterator[Path]:
    """
    Cross-process exclusive lock for JLCEDA / EasyEDA Pro single-instance Electron bridge.
    - Reentrant within the same process (nested calls share the outer OS lock).
    - Uses OS kernel file lock (msvcrt on Windows / flock on POSIX), so crashed workers never leave stale locks.
    """
    global _LOCK_DEPTH, _LOCK_FD

    lock_path = _default_lock_path()
    timeout = _default_lock_timeout(timeout_sec)

    with _PROCESS_LOCK:
        if _LOCK_DEPTH > 0 and _LOCK_FD is not None:
            _LOCK_DEPTH += 1
            reentrant = True
        else:
            reentrant = False
            lock_path.parent.mkdir(parents=True, exist_ok=True)
            fd = os.open(str(lock_path), os.O_CREAT | os.O_RDWR)
            # Ensure byte 0 exists for Windows msvcrt byte-range locking
            if os.fstat(fd).st_size == 0:
                try:
                    os.lseek(fd, 0, os.SEEK_SET)
                    os.write(fd, b"L")
                except OSError:
                    pass

            deadline = time.monotonic() + timeout
            acquired = False
            while True:
                if _try_lock_fd(fd):
                    acquired = True
                    break
                if time.monotonic() >= deadline:
                    break
                time.sleep(poll_interval)

            if not acquired:
                try:
                    os.close(fd)
                except OSError:
                    pass
                raise EdaCliError(
                    "CLI_LOCK_TIMEOUT",
                    f"Timed out after {timeout:.1f}s waiting for EasyEDA CLI desktop lock ({lock_path}). "
                    "Another AI worker is currently using JLCEDA Pro.",
                    {"lockPath": str(lock_path), "timeoutSec": timeout, "owner": owner},
                )

            # Write diagnostic metadata after byte 0 (never truncate byte 0 while locked)
            try:
                meta = json.dumps(
                    {"pid": os.getpid(), "owner": owner, "acquiredAt": time.time()},
                    ensure_ascii=False,
                ).encode("utf-8")
                os.lseek(fd, 1, os.SEEK_SET)
                os.write(fd, b"\n" + meta + b" " * 32 + b"\n")
            except OSError:
                pass

            _LOCK_FD = fd
            _LOCK_DEPTH = 1

    try:
        yield lock_path
    finally:
        with _PROCESS_LOCK:
            _LOCK_DEPTH = max(0, _LOCK_DEPTH - 1)
            if not reentrant and _LOCK_DEPTH == 0 and _LOCK_FD is not None:
                fd_to_close = _LOCK_FD
                _LOCK_FD = None
                try:
                    _unlock_fd(fd_to_close)
                finally:
                    try:
                        os.close(fd_to_close)
                    except OSError:
                        pass


class EdaCliError(RuntimeError):
    """Structured error raised when lceda-pro / easyeda-pro CLI returns ok=false or fails."""

    def __init__(self, code: str, message: str, raw: Optional[Dict[str, Any]] = None):
        super().__init__(f"[{code}] {message}")
        self.code = code
        self.message = message
        self.raw = raw or {}


@dataclass
class DetectionInfo:
    ok: bool
    distribution: str
    edition: str
    product: str
    install_dir: str
    executable: str
    command: str
    on_path: bool
    version: str
    build_id: str = ""
    warnings: List[str] = field(default_factory=list)
    raw: Dict[str, Any] = field(default_factory=dict)


def normalize_path(p: str | Path) -> str:
    """Convert any local path to forward-slash absolute string for EasyEDA CLI / JS."""
    return Path(p).expanduser().resolve().as_posix()


def _parse_json_from_stdout(stdout: str, stderr: str, returncode: int) -> Dict[str, Any]:
    text = (stdout or "").strip()
    if not text:
        raise EdaCliError(
            "EMPTY_STDOUT",
            f"CLI returned empty stdout (exit={returncode}). stderr={stderr.strip()[:500]}",
        )
    # Sometimes Electron/CLI prints log lines before or after the JSON object.
    try:
        return json.loads(text)
    except json.JSONDecodeError:
        for line in reversed(text.splitlines()):
            line = line.strip()
            if line.startswith("{") and line.endswith("}"):
                try:
                    return json.loads(line)
                except json.JSONDecodeError:
                    continue
        start = text.find("{")
        end = text.rfind("}")
        if start != -1 and end > start:
            try:
                return json.loads(text[start : end + 1])
            except json.JSONDecodeError:
                pass
        raise EdaCliError(
            "INVALID_JSON",
            f"Failed to parse CLI JSON output (exit={returncode}): {text[:500]}",
        )


class EdaCliClient:
    """Hardened Python wrapper around lceda-pro / easyeda-pro CLI."""

    def __init__(self, executable: Optional[str] = None, timeout_sec: int = 90):
        self.timeout_sec = timeout_sec
        self.detection: Optional[DetectionInfo] = None
        if executable:
            self.executable = normalize_path(executable)
        else:
            self.detection = self.detect_cli()
            if not self.detection.ok or not self.detection.executable:
                raise EdaCliError(
                    "CLI_NOT_FOUND",
                    "No EasyEDA Pro / JLCEDA Pro desktop client (v4.1.70+) detected.",
                    self.detection.raw if self.detection else {},
                )
            self.executable = self.detection.executable
        self._owned_sessions: set[str] = set()

    @staticmethod
    def _skill_root() -> Path:
        # .../MyEDA/schematic/scripts/eda_client.py -> .../MyEDA
        return Path(__file__).resolve().parents[2]

    @classmethod
    def detect_cli(cls, timeout_sec: int = 30) -> DetectionInfo:
        scripts_dir = cls._skill_root() / "scripts"
        system = platform.system().lower()
        if system == "windows":
            ps1 = scripts_dir / "detect-easyeda-cli.ps1"
            cmd = [
                "powershell",
                "-NoProfile",
                "-ExecutionPolicy",
                "Bypass",
                "-File",
                str(ps1),
            ]
        else:
            sh = scripts_dir / "detect-easyeda-cli.sh"
            cmd = ["bash", str(sh)]

        proc = subprocess.run(
            cmd,
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            timeout=timeout_sec,
        )
        data = _parse_json_from_stdout(proc.stdout, proc.stderr, proc.returncode)
        return DetectionInfo(
            ok=bool(data.get("ok")),
            distribution=str(data.get("distribution") or ""),
            edition=str(data.get("edition") or ""),
            product=str(data.get("product") or ""),
            install_dir=str(data.get("installDir") or ""),
            executable=str(data.get("executable") or ""),
            command=str(data.get("command") or ""),
            on_path=bool(data.get("onPath")),
            version=str(data.get("version") or ""),
            build_id=str(data.get("buildId") or ""),
            warnings=list(data.get("warnings") or []),
            raw=data,
        )

    def run_cli(
        self,
        args: List[str],
        timeout_sec: Optional[int] = None,
        check_ok: bool = True,
    ) -> Dict[str, Any]:
        cmd = [self.executable, *args]
        proc = subprocess.run(
            cmd,
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            timeout=timeout_sec or self.timeout_sec,
        )
        data = _parse_json_from_stdout(proc.stdout, proc.stderr, proc.returncode)
        if check_ok and not data.get("ok", False):
            err = data.get("error") or {}
            raise EdaCliError(
                str(err.get("code") or "CLI_ERROR"),
                str(err.get("message") or f"CLI command failed: {args}"),
                data,
            )
        return data

    def doctor(self) -> Dict[str, Any]:
        return self.run_cli(["doctor"])["value"]

    def mode_query(self) -> Dict[str, Any]:
        return self.run_cli(["mode", "query"])["value"]

    def session_list(self) -> List[Dict[str, Any]]:
        val = self.run_cli(["session", "list"])["value"]
        if isinstance(val, list):
            return val
        if isinstance(val, dict) and "sessions" in val:
            return list(val["sessions"])
        return []

    def health_check(self) -> Dict[str, Any]:
        """Return combined detection + doctor + mode + active sessions snapshot."""
        doc = self.doctor()
        mode = self.mode_query()
        sessions = self.session_list() if doc.get("connected") else []
        if doc.get("connected") and doc.get("versionMatch") is False:
            raise EdaCliError(
                "BRIDGE_VERSION_MISMATCH",
                f"CLI version does not match running bridge ({doc.get('bridgeVersion')}). Please restart JLCEDA Pro.",
                doc,
            )
        return {
            "executable": self.executable,
            "detection": self.detection.raw if self.detection else None,
            "doctor": doc,
            "mode": mode,
            "sessions": sessions,
        }

    def desktop_lock(
        self,
        timeout_sec: Optional[float] = None,
        owner: str = "",
    ):
        """Acquire cross-process lock before interacting with JLCEDA Pro desktop bridge."""
        return eda_desktop_lock(timeout_sec=timeout_sec, owner=owner)

    def find_reusable_session(
        self,
        project_path: Optional[str | Path] = None,
        allow_reuse_any: bool = False,
    ) -> Optional[Dict[str, Any]]:
        """
        Find an existing live session to reuse so we do not spawn duplicate windows:
        - When project_path is given: match an open session for the same .eprj3 project.
        - When project_path is None and allow_reuse_any=True: reuse any live session (e.g. library truth pull).
        """
        try:
            sessions = self.session_list()
        except Exception:
            return None

        live = [s for s in sessions if s.get("status") != "closed" and s.get("sessionId")]
        if not live:
            return None

        if project_path is not None:
            p = Path(project_path).expanduser().resolve()
            target = p.as_posix().lower()
            target_stem = p.stem.lower()
            # Prefer exact path match first
            for s in live:
                spath = str(s.get("path") or "").replace("\\", "/").lower()
                if spath and spath == target:
                    return s
            # Fallback to stem match in path or window title
            for s in live:
                spath = str(s.get("path") or "").replace("\\", "/").lower()
                stitle = str(s.get("title") or "").lower()
                if (spath and target_stem in spath) or (stitle and target_stem in stitle):
                    return s
            return None

        if allow_reuse_any:
            # Prefer an existing user or CLI session that is already ready
            for s in live:
                if s.get("status") in ("alive", "ready", "open", "active", None):
                    return s
            return live[0]

        return None

    def open_session(
        self,
        project_path: Optional[str | Path] = None,
        headless: bool = False,
        timeout_sec: int = 120,
    ) -> Dict[str, Any]:
        """Open a project (or bare editor) and return session info. Defaults to visible window."""
        args = ["open", "--headless", "true" if headless else "false"]
        if project_path is not None:
            args.extend(["--path", normalize_path(project_path)])
        val = self.run_cli(args, timeout_sec=timeout_sec)["value"]
        sid = str(val["sessionId"])
        self._owned_sessions.add(sid)
        return val

    def close_session(
        self,
        session_id: str,
        destroy: bool = True,
        allow_non_owned: bool = False,
    ) -> Dict[str, Any]:
        """Close a session. Refuses to destroy user-owned windows unless explicitly overridden."""
        sid = str(session_id)
        if not allow_non_owned and sid not in self._owned_sessions:
            # Double-check origin before touching any session we didn't open
            for s in self.session_list():
                if str(s.get("sessionId")) == sid and s.get("origin") == "user":
                    raise EdaCliError(
                        "USER_SESSION_PROTECTED",
                        f"Refusing to close user-opened session {sid}.",
                        s,
                    )
        args = ["session", "close", "--session", sid]
        if destroy:
            args.append("--destroy")
        res = self.run_cli(args, check_ok=False)
        self._owned_sessions.discard(sid)
        return res

    @contextmanager
    def session(
        self,
        project_path: Optional[str | Path] = None,
        headless: bool = False,
        keep_open: bool = False,
        reuse: bool = True,
        allow_reuse_any: bool = False,
        use_lock: bool = True,
        lock_timeout_sec: Optional[float] = None,
        lock_owner: str = "",
    ) -> Iterator[Dict[str, Any]]:
        """
        Context manager with cross-process desktop lock, session reuse, and guaranteed cleanup:
        - Acquires cross-process lock first so concurrent AI workers queue cleanly without freezing JLCEDA.
        - Reuses an existing matching session when available (never closes a reused session on exit).
        - Otherwise opens a new session and closes it on exit unless keep_open=True.
        """
        @contextmanager
        def _noop_lock():
            yield None

        lock_ctx = (
            self.desktop_lock(timeout_sec=lock_timeout_sec, owner=lock_owner or str(project_path or "session"))
            if use_lock
            else _noop_lock()
        )
        with lock_ctx:
            reused_info = (
                self.find_reusable_session(project_path=project_path, allow_reuse_any=allow_reuse_any)
                if reuse
                else None
            )
            if reused_info is not None:
                info = dict(reused_info)
                info["reused"] = True
                yield info
                return

            info = dict(self.open_session(project_path=project_path, headless=headless))
            info["reused"] = False
            sid = str(info["sessionId"])
            try:
                yield info
            finally:
                if not keep_open:
                    try:
                        self.close_session(sid, destroy=True)
                    except Exception:
                        pass

    def invoke_js(
        self,
        session_id: str,
        js_code: str,
        args: Optional[Dict[str, Any]] = None,
        timeout_ms: int = 60000,
    ) -> Any:
        """
        Execute async JS body inside the editor session via --code-file.
        Avoids Windows 32KB command-line limit and shell escaping hazards.
        """
        tmp_path: Optional[Path] = None
        try:
            if args is not None and not isinstance(args, dict):
                raise ValueError("invoke_js args must be a JSON object (dict)")

            # Embed args directly inside the temp --code-file script via an async IIFE parameter
            # so large payloads (e.g., 48-pin/144-pin MCUs) NEVER hit Windows 32KB WinError 206!
            if args is not None:
                args_json = json.dumps(args, ensure_ascii=False)
                wrapped_js = (
                    f"return await (async (__CLI__) => {{\n"
                    f"{js_code}\n"
                    f"}})({{ args: {args_json} }});\n"
                )
            else:
                wrapped_js = js_code

            with tempfile.NamedTemporaryFile(
                mode="w",
                suffix=".js",
                prefix="myeda_invoke_",
                encoding="utf-8",
                delete=False,
            ) as tf:
                tf.write(wrapped_js)
                tmp_path = Path(tf.name)

            cli_args = [
                "invoke",
                "--session",
                str(session_id),
                "--code-file",
                normalize_path(tmp_path),
                "--timeout",
                str(timeout_ms),
            ]

            proc_timeout = max(30, int(timeout_ms / 1000) + 30)
            res = self.run_cli(cli_args, timeout_sec=proc_timeout)
            return res.get("value")
        finally:
            if tmp_path and tmp_path.exists():
                try:
                    tmp_path.unlink()
                except OSError:
                    pass


if __name__ == "__main__":
    client = EdaCliClient()
    print(json.dumps(client.health_check(), ensure_ascii=False, indent=2))
