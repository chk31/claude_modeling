"""config.py のコメントから README の変数一覧を生成し、README.md のマーカー間を置き換える"""
import os
import re

import config as C

HERE = os.path.dirname(os.path.abspath(__file__))
BEGIN, END = "<!-- VARS:BEGIN -->", "<!-- VARS:END -->"


def table():
    out, sec = [], None
    pat = re.compile(r"^([A-Z][A-Z0-9_]*)\s*=\s*(.+?)(?:\s+#\s*(.*))?$")
    for line in open(os.path.join(HERE, "config.py"), encoding="utf-8"):
        m_sec = re.match(r"^# (\d+\. .+)$", line.strip())
        if m_sec:
            sec = m_sec.group(1)
            if sec.startswith("7."):
                break
            out.append(f"\n**{sec}**\n\n| 変数 | 意味 | 初期値 | 式 |\n|---|---|---|---|")
            continue
        m = pat.match(line.rstrip())
        if not m or sec is None:
            continue
        name, expr, comment = m.group(1), m.group(2).strip(), (m.group(3) or "").strip()
        val = getattr(C, name)
        if isinstance(val, float):
            vs = f"{val:g}"
        elif isinstance(val, tuple):
            vs = " × ".join(f"{v:g}" for v in val)
        else:
            vs = str(val)
        is_lit = re.fullmatch(r"[-+0-9.()\s,\"a-z]*", expr) is not None
        out.append(f"| `{name}` | {comment} | {vs} | {'' if is_lit else '`' + expr.replace('|', '/') + '`'} |")
    return "\n".join(out) + "\n"


def main():
    p = os.path.join(HERE, "README.md")
    s = open(p, encoding="utf-8").read()
    a, b = s.index(BEGIN) + len(BEGIN), s.index(END)
    s = s[:a] + "\n" + table() + s[b:]
    open(p, "w", encoding="utf-8").write(s)


if __name__ == "__main__":
    main()
