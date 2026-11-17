#!/usr/bin/env python3
"""Automated scan for the mechanical rules of the Barr Group Embedded C
Coding Standard (BARR-C:2018), run over the team's firmware sources.

Usage:  python tools/barr_check.py            (scan every team .c/.h file)
        python tools/barr_check.py FILE ...   (scan only these files)

Exit status 0 = no findings, 1 = findings were printed.

It checks only what a script can check reliably. Naming quality, comment
quality, design rules and the rest are left to code review. Rules checked:
  1.2   lines at most 80 characters
  1.3   braces on their own line, after every if/else/for/while/do/switch
  1.4b  operands of && and || are parenthesised unless a single name
  1.6   every cast has a comment on its line or the 3 lines above
  1.7   no auto, register, goto, continue
  2.1b  comments do not contain the tokens "/*" or "//"
  3.3c  file ends with the end-of-file comment
  3.5   no tab characters
  3.6   LF line endings only
  4.2b  header files have an include guard
  5.2b  no short / long keywords
  5.3a  no bit-fields of a signed type
  5.4   float / double only through float32_t / float64_t, no == on floats
  6.4   tasks created with xTaskCreate are named *_task
  7.1   variable names: at least 3 characters, no capitals, b_ for bool,
        p_ for pointers, g_ for file-scope variables
  8.4c  infinite loops written as for (;;)
  8.5b  no abort(), exit(), setjmp(), longjmp()
  8.6a  constant on the left of ==
"""

import os
import re
import sys

ROOT = os.path.normpath(os.path.join(os.path.dirname(__file__), ".."))
SOURCE_DIRS = ["config", "rtos", "drivers", "subsystems",
               "vehicle_controller", "tests/host"]
# Configuration headers whose names are fixed by FreeRTOS / lwIP.
SKIP_FILES = {"FreeRTOSConfig.h", "lwipopts.h", "wifi_secrets.h",
              "wifi_secrets_example.h"}

MAX_LINE = 80
EOF_COMMENT = "/*** end of file ***/"
CAST_TYPES = (r"u?int(8|16|32|64)_t|float32_t|float64_t|bool|size_t|char|"
              r"uint|[a-z_][a-z0-9_]*_t")
CAST_RE = re.compile(r"\((?:const\s+)?(?:" + CAST_TYPES +
                     r")(?:\s*const)?\s*\**\s*\)\s*[\w(&*~!-]")
DECL_TYPES = (r"(?:u?int(?:8|16|32|64)_t|float32_t|float64_t|bool|size_t|"
              r"char|uint|TickType_t|BaseType_t|[a-z_][a-z0-9_]*_t)")


def strip_code(text):
    """Blank out comments and string/char literals, keeping line structure.
    Returns (code_only, comment_only)."""
    code = []
    comments = []
    i = 0
    n = len(text)
    state = None
    while i < n:
        ch = text[i]
        nxt = text[i + 1] if i + 1 < n else ""
        if state is None:
            if ch == "/" and nxt == "*":
                state = "block"
                code.append("  ")
                comments.append("  ")
                i += 2
                continue
            if ch == "/" and nxt == "/":
                state = "line"
                code.append("  ")
                comments.append("  ")
                i += 2
                continue
            if ch in "\"'":
                state = ch
                code.append(ch)
                comments.append(" ")
                i += 1
                continue
            code.append(ch)
            comments.append("\n" if ch == "\n" else " ")
        elif state == "block":
            if ch == "*" and nxt == "/":
                state = None
                code.append("  ")
                comments.append("  ")
                i += 2
                continue
            code.append("\n" if ch == "\n" else " ")
            comments.append(ch)
        elif state == "line":
            if ch == "\n":
                state = None
                code.append("\n")
                comments.append("\n")
            else:
                code.append(" ")
                comments.append(ch)
        else:  # inside a string or char literal
            if ch == "\\":
                code.append("  ")
                comments.append("  ")
                i += 2
                continue
            if ch == state:
                state = None
                code.append(ch)
            else:
                code.append("\n" if ch == "\n" else "x")
            comments.append(" ")
        i += 1
    return "".join(code), "".join(comments)


def team_files():
    found = []
    for folder in SOURCE_DIRS:
        for base, _dirs, files in os.walk(os.path.join(ROOT, folder)):
            for name in sorted(files):
                if name.endswith((".c", ".h")) and name not in SKIP_FILES:
                    found.append(os.path.join(base, name))
    return sorted(found)


def check_file(path):
    findings = []

    def report(line_no, rule, message):
        rel = os.path.relpath(path, ROOT)
        findings.append("%s:%d: [%s] %s" % (rel, line_no, rule, message))

    with open(path, "rb") as handle:
        raw = handle.read()
    if b"\r" in raw:
        report(1, "3.6", "CR-LF line endings")
    text = raw.decode("utf-8", "replace").replace("\r", "")
    lines = text.split("\n")
    code, comments = strip_code(text)
    code_lines = code.split("\n")
    comment_lines = comments.split("\n")

    for idx, line in enumerate(lines, 1):
        if len(line) > MAX_LINE:
            report(idx, "1.2", "line is %d characters" % len(line))
        if "\t" in line:
            report(idx, "3.5", "tab character")

    for idx, ctext in enumerate(comment_lines, 1):
        if "//" in ctext or "/*" in ctext:
            report(idx, "2.1b", "comment contains // or /*")

    nonblank = [ln for ln in lines if ln.strip()]
    if not nonblank or nonblank[-1].strip() != EOF_COMMENT:
        report(len(lines), "3.3c", "missing '%s'" % EOF_COMMENT)

    if path.endswith(".h"):
        guard = re.search(r"#ifndef\s+(\w+)\s*\n\s*#define\s+\1\b", text)
        if guard is None:
            report(1, "4.2b", "no include guard")

    prev_code = ""
    brace_kinds = []          # True for a struct/union/enum body.
    for idx, line in enumerate(code_lines, 1):
        stripped = line.strip()
        if not stripped:
            continue
        in_type_body = bool(brace_kinds) and brace_kinds[-1]
        for char in stripped:
            if char == "{":
                brace_kinds.append(bool(re.match(
                    r"^(typedef\s+)?(struct|union|enum)\b", prev_code))
                    or bool(re.match(r"^(typedef\s+)?(struct|union|enum)\b",
                                     stripped)))
            elif char == "}" and brace_kinds:
                brace_kinds.pop()
        if stripped.startswith("#"):
            prev_code = stripped
            continue

        # 1.3: a brace that opens a block must be alone on its line.
        if stripped.endswith("{") and stripped != "{":
            if not re.search(r"=\s*\{$", stripped):
                report(idx, "1.3b", "left brace not on its own line")
        if re.match(r"^\}\s*\S", stripped) and not re.match(r"^\}\s*[;,)]",
                                                            stripped):
            if not re.match(r"^\}\s*\w+\s*;", stripped):
                report(idx, "1.3b", "right brace not alone on its line")
        control = re.match(r"^(?:\}\s*)?(if|else\s+if|for|while|switch)\b",
                           stripped)
        unbalanced = stripped.count("(") > stripped.count(")")
        if (control or re.match(r"^(?:\}\s*)?else\b", stripped) or
                stripped == "do") and not unbalanced:
            body_on_line = re.search(r"\)\s*[^\s{;)]", stripped)
            if stripped.endswith(";") and not stripped.startswith("}"):
                if not (control and control.group(1) == "while"
                        and prev_code == "}"):
                    report(idx, "1.3a", "statement body without braces")
            elif re.match(r"^(?:\}\s*)?else\s+[^i{]", stripped):
                report(idx, "1.3a", "else body without braces")
            elif body_on_line and not stripped.endswith(")"):
                report(idx, "1.3a", "statement body without braces")
            else:
                # Next non-blank code line must be a lone left brace.
                for nxt in code_lines[idx:]:
                    if nxt.strip():
                        if nxt.strip() != "{" and not stripped.endswith(";")\
                                and stripped.endswith(")"):
                            if not nxt.strip().startswith(("&&", "||")):
                                report(idx, "1.3a",
                                       "statement body without braces")
                        break

        for word, rule in (("auto", "1.7a"), ("register", "1.7b"),
                           ("goto", "1.7c"), ("continue", "1.7d"),
                           ("short", "5.2b"), ("long", "5.2b"),
                           ("float", "5.4b"), ("double", "5.4b")):
            if re.search(r"\b%s\b" % word, line):
                if word in ("float", "double") and \
                        re.search(r"typedef\s+(float|double)\s+float", line):
                    continue
                report(idx, rule, "keyword '%s'" % word)
        for op in re.finditer(r"&&|\|\|", line):
            left = line[:op.start()].rstrip()
            right = line[op.end():].lstrip()
            if not left:
                above = [ln for ln in code_lines[:idx - 1] if ln.strip()]
                left = above[-1].rstrip() if above else ""
            if not right:
                below = [ln for ln in code_lines[idx:] if ln.strip()]
                right = below[0].lstrip() if below else ""
            left_ok = (not left) or left.endswith(")") or re.search(
                r"(^|[(&|=?:,;]\s*|return\s*)[A-Za-z_]\w*$|"
                r"(^|[(&|=?:,;]\s*)\d\w*$", left)
            right_ok = (not right) or right.startswith("(") or re.match(
                r"^[A-Za-z_]\w*\s*($|[)&|;?:,])|^\d\w*\s*($|[)&|;?:,])",
                right)
            if not (left_ok and right_ok):
                report(idx, "1.4b", "operand of %s not parenthesised"
                       % op.group(0))
        if re.search(r"\b(abort|exit|setjmp|longjmp)\s*\(", line):
            report(idx, "8.5b", "forbidden library call")
        if re.search(r"\bwhile\s*\(\s*(1|true)\s*\)", line):
            report(idx, "8.4c", "infinite loop not written as for (;;)")
        if re.search(r"\bint(8|16|32|64)_t\s+\w+\s*:\s*\d", line):
            report(idx, "5.3a", "signed bit-field")
        if re.search(r"[\w)\]]\s*==\s*(?:[A-Z_][A-Z0-9_]*\b|\d|'|-\d)", line):
            report(idx, "8.6a", "constant on the right of ==")
        if re.search(r"(==|!=)\s*-?\d+\.\d*f?\b|\d+\.\d*f?\s*(==|!=)", line):
            report(idx, "5.4b", "equality test on a floating-point value")
        if CAST_RE.search(line):
            window = comment_lines[max(0, idx - 4):idx]
            if not any(text.strip() for text in window):
                report(idx, "1.6", "cast without a comment")
        task = re.search(r"xTaskCreate\s*\(\s*(\w+)", line)
        if task and not task.group(1).endswith("_task"):
            report(idx, "6.4", "task function not named *_task")

        # 7.1: names in declarations and parameter lists (not members).
        if in_type_body:
            prev_code = stripped
            continue
        for match in re.finditer(r"\b(?:static\s+|const\s+|volatile\s+)*"
                                 + DECL_TYPES +
                                 r"(?:\s+const|\s+volatile)*\s*(\*+\s*"
                                 r"(?:const\s+)?)?\s*\b([A-Za-z_]\w*)\s*"
                                 r"(?=[=;,)\[])", line):
            name = match.group(2)
            pointer = match.group(1) is not None
            type_text = match.group(0)
            if name in ("void",) or name.endswith("_t"):
                continue
            if re.match(r"^[A-Z0-9_]+$", name):
                continue  # an enum or macro constant, not a variable
            if len(name) < 3:
                report(idx, "7.1e", "name '%s' shorter than 3" % name)
            if re.search(r"[A-Z]", name):
                report(idx, "7.1f", "name '%s' has capitals" % name)
            is_array = line[match.end():].lstrip().startswith("[")
            if pointer and not is_array and not re.match(r"^g?pp?_", name):
                report(idx, "7.1k", "pointer '%s' without p_" % name)
            if re.search(r"\bbool\b", type_text) and not pointer and \
                    not re.match(r"^g?b_", name):
                report(idx, "7.1m", "bool '%s' without b_" % name)
            indent = len(line) - len(line.lstrip())
            if indent == 0 and "static" in type_text and "(" not in \
                    line[:match.start()] and not name.startswith("g"):
                report(idx, "7.1j", "file-scope '%s' without g_" % name)
        prev_code = stripped
    return findings


def main(argv):
    paths = [os.path.abspath(arg) for arg in argv[1:]] or team_files()
    all_findings = []
    for path in paths:
        all_findings.extend(check_file(path))
    for finding in all_findings:
        print(finding)
    print("%d finding(s) in %d file(s)" % (len(all_findings), len(paths)))
    return 1 if all_findings else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
