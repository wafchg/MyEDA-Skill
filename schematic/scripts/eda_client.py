"""
MyEDA Schematic L1 - CLI Connection & Session Manager
零第三方依赖（仅 Python 标准库），统一处理：
1. 自动检测 lceda-pro / easyeda-pro CLI 安装路径
2. doctor 探测、mode query、session list
3. 可见窗口默认（--headless false）会话打开、复用与安全销毁（绝不误关 origin=user 用户窗口）
4. 所有 invoke 统一走临时 --code-file，彻底避开 Windows 32KB 命令行限制与引号转义问题
"""

from __future__ import annotations

import json
import os
import platform
import subprocess
import tempfile
from contextlib import contextmanager
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, Iterator, List, Optional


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
    ) -> Iterator[Dict[str, Any]]:
        """Context manager that guarantees CLI-created session cleanup on exit/error."""
        info = self.open_session(project_path=project_path, headless=headless)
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
