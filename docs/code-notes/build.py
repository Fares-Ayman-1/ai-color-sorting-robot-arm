"""Build docs/code-explained.html: the real code plus the notes in this folder (English + Arabic).

Run after changing any code file or note:   python docs/code-notes/build.py
It stops with a list of problems if a code line has no explanation, is explained twice, or if
one of the two languages is missing. If you add or remove code lines, fix the line numbers in
the note of that file first.

Note format:  "# file"   "T title ~ Arabic"   "> English intro"   "< Arabic intro"
              "## block title ~ Arabic"   "12-14 English"   "~ Arabic"
"""
import html
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
OUT = HERE.parent / "code-explained.html"
ARABIC = re.compile(r"[\u0600-\u06FF]")

PY_KEYWORDS = ("False None True and as assert break class continue def del elif else except finally for from "
               "global if import in is lambda nonlocal not or pass raise return try while with yield self").split()
C_KEYWORDS = ("bool break char const continue else false float for if int long return struct true uint8_t "
              "uint16_t uint32_t unsigned void while String NULL").split()
PY = re.compile(r'''(?P<s>[rbfRBF]{0,2}(?:"""[\s\S]*?"""|"(?:\\.|[^"\\\n])*"|'(?:\\.|[^'\\\n])*'))'''
                r"|(?P<c>\#[^\n]*)|(?P<n>\b(?:0x[0-9A-Fa-f]+|\d+(?:\.\d+)?(?:e-?\d+)?)\b)|(?P<w>[A-Za-z_]\w*)")
CPP = re.compile(r'''(?P<c>//[^\n]*)|(?P<s>"(?:\\.|[^"\\\n])*"|'(?:\\.|[^'\\\n])*'|<\w+\.h>)'''
                 r"|(?P<n>\b(?:0x[0-9A-Fa-f]+|\d+(?:\.\d+)?)[fUL]*\b)|(?P<w>\#?[A-Za-z_]\w*)")


def highlight(code, is_python):
    """The code as HTML, one string per line."""
    keywords = set(PY_KEYWORDS if is_python else C_KEYWORDS)
    out, at = [], 0
    for m in (PY if is_python else CPP).finditer(code):
        out.append(html.escape(code[at:m.start()], quote=False))
        kind, text = m.lastgroup, m.group()
        if kind == "w":
            kind = "k" if text in keywords or text.startswith("#") else None
        text = html.escape(text, quote=False)
        out.append("\n".join(f"<i class={kind}>{t}</i>" if t else "" for t in text.split("\n")) if kind else text)
        at = m.end()
    out.append(html.escape(code[at:], quote=False))
    return "".join(out).split("\n")


def prose(text, arabic=False):
    """Escape, `code` -> <code>, and keep signed numbers and ranges left-to-right in Arabic."""
    parts = re.split(r"`([^`]+)`", text)
    for i, part in enumerate(parts):
        part = html.escape(part, quote=False)
        if i % 2:
            parts[i] = f'<code dir="ltr">{part}</code>'
        elif arabic:
            parts[i] = re.sub(r"\w+\(\)|[−+]\d[\d.]*[°%]?|\d[\d.,]*[°%]|\d[\d.]*(?:(?:\.\.|[×–])\d[\d.]*)+|r² × log\(r\)",
                              lambda m: f'<bdi dir="ltr">{m.group()}</bdi>', part)
        else:
            parts[i] = part
    return "".join(parts)


def pair(en, ar, tag="p", cls=""):
    return (f'<div class="pair {cls}"><{tag} class="en" lang="en" dir="ltr">{prose(en)}</{tag}>'
            f'<{tag} class="ar" lang="ar" dir="rtl">{prose(ar, True)}</{tag}></div>')


def read_note(path):
    note = {"blocks": []}
    for number, line in enumerate(path.read_text(encoding="utf-8").split("\n"), 1):
        if not line.strip():
            continue
        where = f"{path.name}:{number}"
        if line.startswith("# "):
            note["file"] = line[2:].strip()
        elif line.startswith("T "):
            note["title"] = line[2:].split(" ~ ")
        elif line.startswith("> "):
            note["en"] = line[2:]
        elif line.startswith("< "):
            note["ar"] = line[2:]
        elif line.startswith("## "):
            note["blocks"].append({"title": line[3:].split(" ~ "), "rows": []})
        elif line.startswith("~ "):
            note["blocks"][-1]["rows"][-1]["ar"] = line[2:]
        else:
            m = re.match(r"(\d+)(?:-(\d+))? (.+)", line)
            if not m:
                raise SystemExit(f"{where}: cannot read this line: {line[:60]}")
            note["blocks"][-1]["rows"].append(
                {"a": int(m[1]), "b": int(m[2] or m[1]), "en": m[3], "ar": None, "where": where})
    return note


def check(note, lines):
    bad, done = [], 0
    for block in note["blocks"]:
        if len(block["title"]) != 2 or not ARABIC.search(block["title"][1]):
            bad.append(f"{note['file']}: block title needs both languages: {block['title']}")
        for r in block["rows"]:
            if not r["ar"] or not ARABIC.search(r["ar"]) or ARABIC.search(r["en"]):
                bad.append(f"{r['where']}: a language is missing or swapped")
            if r["a"] <= done or r["b"] < r["a"] or r["b"] > len(lines):
                bad.append(f"{r['where']}: lines {r['a']}-{r['b']} overlap or do not exist")
            bad += [f"{note['file']}:{n} has no explanation: {lines[n - 1].strip()[:60]}"
                    for n in range(done + 1, r["a"]) if lines[n - 1].strip()]
            done = r["b"]
    bad += [f"{note['file']}:{n} has no explanation: {lines[n - 1].strip()[:60]}"
            for n in range(done + 1, len(lines) + 1) if lines[n - 1].strip()]
    return bad


def section(note, lines, colored, number):
    sid = f"f{number}"
    out = [f'<section class="file" id="{sid}"><header class="fhead"><div class="fname" dir="ltr">'
           f'<span>{number}</span>{html.escape(note["file"])}<small>{len(lines)} lines · '
           f'<bdi lang="ar">{len(lines)} سطر</bdi></small></div>',
           pair(*note["title"], "h2"), pair(note["en"], note["ar"], cls="lead"),
           '<ol class="toc" dir="ltr">']
    for i, b in enumerate(note["blocks"], 1):
        en, ar = b["title"]
        out.append(f'<li><a href="#{sid}-{i}"><span class="en">{prose(en)}</span>'
                   f'<span class="ar" lang="ar" dir="rtl">{prose(ar, True)}</span></a></li>')
    out.append("</ol></header>")
    for i, b in enumerate(note["blocks"], 1):
        out.append(f'<article class="block" id="{sid}-{i}">{pair(*b["title"], "h3")}')
        for r in b["rows"]:
            code = "".join(f"<span data-n={n}>{colored[n - 1]}</span>" for n in range(r["a"], r["b"] + 1))
            out.append(f'<div class="row"><pre dir="ltr">{code}</pre>{pair(r["en"], r["ar"])}</div>')
        out.append("</article>")
    out.append("</section>")
    return "\n".join(out)


def main():
    notes, bad, sections, nav, rows, total = [], [], [], [], 0, 0
    for path in sorted(HERE.glob("[0-9]-*.txt")):
        note = read_note(path)
        code = (ROOT / note["file"]).read_text(encoding="utf-8").replace("\r\n", "\n").rstrip("\n")
        lines = code.split("\n")
        bad += check(note, lines)
        notes.append((note, lines, highlight(code, note["file"].endswith(".py"))))
    if bad:
        print("\n".join(bad))
        return 1
    start = (HERE / "start.html").read_text(encoding="utf-8")
    cards = []
    for i, (note, lines, colored) in enumerate(notes, 1):
        sections.append(section(note, lines, colored, i))
        short = note["file"].split("/")[-1]
        nav.append(f'<li><a href="#f{i}"><b>{i}</b>{short}</a></li>')
        cards.append(f'<li><a class="fcard" href="#f{i}"><b dir="ltr">{i} · {short}</b>'
                     f'{pair(*note["title"], "span")}</a></li>')
        rows += sum(len(b["rows"]) for b in note["blocks"])
        total += len(lines)
    page = ((HERE / "page.html").read_text(encoding="utf-8")
            .replace("{{NAV}}", "".join(nav)).replace("{{START}}", start.replace("{{CARDS}}", "".join(cards)))
            .replace("{{FILES}}", "\n".join(sections)))
    OUT.write_text(page, encoding="utf-8", newline="\n")
    print(f"{OUT.name}: {len(notes)} files, {total} lines of code, {rows} explanations in two languages,"
          f" {OUT.stat().st_size // 1024} KB")
    return 0


if __name__ == "__main__":
    sys.exit(main())
