# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: MPL-2.0
"""Summarize an Unreal automation report (index.json from -ReportExportPath) into a plain text report.
Usage: ue5_summarize_report.py <report_dir> <editor_log> <out_txt>
Exit code 0 only when at least one Miyura.* test ran, none failed, and the editor log has no Error lines from Miyura."""
import json
import os
import re
import sys

report_dir, log_path, out_path = sys.argv[1:4]
lines = []
ok = True
idx = os.path.join(report_dir, "index.json")
tests = []
if os.path.isfile(idx):
    with open(idx, encoding="utf-8-sig") as f:
        data = json.load(f)
    tests = data.get("tests", [])
else:
    lines.append("MISSING: " + idx)
    ok = False

miyura = [t for t in tests if str(t.get("fullTestPath", t.get("testDisplayName", ""))).startswith("Miyura")]
if not miyura:
    lines.append("no Miyura.* test results found")
    ok = False
for t in sorted(miyura, key=lambda x: x.get("fullTestPath", "")):
    state = t.get("state", "?")
    name = t.get("fullTestPath", t.get("testDisplayName", "?"))
    lines.append("%-8s %s  (%.2fs)" % (state, name, t.get("duration", 0.0)))
    if state != "Success":
        ok = False
    for e in t.get("entries", []):
        ev = e.get("event", {})
        typ = ev.get("type", "")
        msg = ev.get("message", "")
        if typ in ("Error", "Warning") or (typ == "Info" and msg):
            lines.append("    [%s] %s" % (typ, msg))
            if typ == "Error":
                ok = False

log_errors = []
if os.path.isfile(log_path):
    # Miyura 自身的 Error / Fatal 全部拦截
    pat = re.compile(r"(LogMiyura\w*|MiyuraRuntime|MiyuraEditor|LogMiyuraTest)\W.*(Error|Fatal)|Error:.*Miyura", re.I)
    # 引擎级真实崩溃 / 致命断言（不再用宽泛的 Crash，免得匹配到启动期的
    # “Started CrashReportClient”、CrashDiagnostics 模块、r.GPUCrashDebugging 等正常行）
    fatal = re.compile(r"Fatal error|Assertion failed|Unhandled Exception|Ensure condition failed|"
                       r"LogWindows: Error: === Critical error:|Crash in runnable thread")
    with open(log_path, encoding="utf-8", errors="replace") as f:
        for ln in f:
            if pat.search(ln) or fatal.search(ln):
                log_errors.append(ln.rstrip())
if log_errors:
    lines.append("editor log error lines:")
    lines += ["    " + l for l in log_errors[:30]]
    ok = False
lines.append("RESULT: " + ("PASS" if ok else "FAIL") + "  (%d Miyura tests)" % len(miyura))
with open(out_path, "w", encoding="utf-8") as f:
    f.write("\n".join(lines) + "\n")
print("\n".join(lines))
sys.exit(0 if ok else 1)
