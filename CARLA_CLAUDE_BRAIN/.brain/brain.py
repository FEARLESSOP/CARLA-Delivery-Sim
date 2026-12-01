#!/usr/bin/env python3
"""The CARLA brain (Obsidian vault CARLA_CLAUDE_BRAIN): Claude Code hooks and the link check.

  brain.py start    SessionStart hook: gives the session the brain's start page and the rule to use and update it
  brain.py update   Stop hook: regenerates "Rig docs.md" (every rig doc by full vault path) and checks every link
                    like Obsidian; silent when all is well, a short warning when a note is unlinked or a link broken
  brain.py check    the same check, printed for a human

Both hooks act only for sessions under /home/inouelab/Downloads/CARLA_0.9.16 (the hook's JSON on stdin has "cwd").
Hidden folder: Obsidian does not index .brain/.

CARLA 頭脳（Obsidian 金庫）のフック：開始時に入口ページを渡し、各応答の後に索引を作り直してリンクを検査する。
"""
import collections
import json
import os
import re
import sys
import urllib.parse

VAULT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ROOT = os.path.dirname(VAULT)              # the CARLA folder that holds the vault / 頭脳を含む CARLA フォルダ


def hook_input():
    try:
        return json.loads(sys.stdin.read() or "{}")
    except ValueError:
        return {}


def in_scope(inp):
    cwd = os.path.realpath(inp.get("cwd") or os.getcwd())
    return cwd == ROOT or cwd.startswith(ROOT + os.sep)


def walk_notes():
    notes, allfiles = {}, set()
    for root, dirs, files in os.walk(VAULT, followlinks=True):
        dirs[:] = sorted(d for d in dirs if not d.startswith("."))
        for f in files:
            rel = os.path.relpath(os.path.join(root, f), VAULT)
            allfiles.add(rel)
            if f.endswith(".md"):
                notes[rel] = os.path.join(root, f)
    return notes, allfiles


WL = re.compile(r"(!?)\[\[([^\]|#^]+)(?:[#^][^\]|]*)?(?:\|[^\]]*)?\]\]")
ML = re.compile(r"(!?)\[[^\]]*\]\(([^)\s]+)(?:\s+\"[^\"]*\")?\)")
CODE = re.compile(r"```.*?```", re.S)
INL = re.compile(r"`[^`\n]*`")


def check():
    """(notes, orphans, unresolved, islands) with links resolved like Obsidian (path, else basename)."""
    notes, allfiles = walk_notes()
    by_base = collections.defaultdict(list)
    for rel in notes:
        by_base[os.path.basename(rel)[:-3].lower()].append(rel)
    out = collections.defaultdict(set)
    unresolved = []
    for rel, path in notes.items():
        try:
            txt = open(path, encoding="utf-8", errors="replace").read()
        except OSError:
            continue
        txt = INL.sub("", CODE.sub("", txt))
        for m in WL.finditer(txt):
            t = m.group(2).strip().rstrip("\\")
            t = t[:-3] if t.lower().endswith(".md") else t
            cand = os.path.normpath(t) + ".md"
            if cand in notes:
                tgt = cand
            elif os.path.basename(t).lower() in by_base:
                tgt = sorted(by_base[os.path.basename(t).lower()], key=len)[0]
            elif os.path.normpath(m.group(2)) in allfiles:
                continue
            else:
                unresolved.append((rel, "[[%s]]" % m.group(2)))
                continue
            if tgt != rel:
                out[rel].add(tgt)
        for m in ML.finditer(txt):
            u = m.group(2)
            if re.match(r"^[a-z]+:", u) or u.startswith("#"):
                continue
            u = urllib.parse.unquote(u.split("#")[0])
            if not u:
                continue
            full = os.path.normpath(os.path.join(os.path.dirname(rel), u))
            if full in notes:
                if full != rel:
                    out[rel].add(full)
            elif u.endswith(".md") and full not in allfiles:
                unresolved.append((rel, "(%s)" % u))
    adj = collections.defaultdict(set)
    for a, bs in out.items():
        for b in bs:
            adj[a].add(b)
            adj[b].add(a)
    orphans = sorted(r for r in notes if not adj[r])
    seen, islands = set(), []
    for n in sorted(notes):
        if n in seen:
            continue
        st, comp = [n], []
        seen.add(n)
        while st:
            x = st.pop()
            comp.append(x)
            for y in adj[x]:
                if y not in seen:
                    seen.add(y)
                    st.append(y)
        islands.append(sorted(comp))
    islands.sort(key=len, reverse=True)
    return notes, orphans, unresolved, islands


def rig_docs():
    """Rewrite "Rig docs.md": every .md under Rig/, by full vault path, grouped. Returns True if it changed."""
    rows = []
    for root, dirs, files in os.walk(os.path.join(VAULT, "Rig"), followlinks=True):
        dirs[:] = sorted(d for d in dirs if not d.startswith("."))
        for f in sorted(files):
            if f.endswith(".md"):
                p = os.path.relpath(os.path.join(root, f), VAULT)[:-3]
                t = ""
                try:
                    for line in open(os.path.join(root, f), encoding="utf-8", errors="replace"):
                        if line.startswith("# "):
                            t = line[2:].strip()
                            break
                except OSError:
                    pass
                rows.append((p, re.sub(r"[\[\]|`]", "", t)))
    groups = [("Start and setup / はじめに・セットアップ", lambda p: p.count("/") <= 3 and "/docs/" not in p),
              ("Rig docs / リグの文書", lambda p: "/docs/" in p and "/archive/" not in p),
              ("RL and research / 強化学習と研究", lambda p: "/rl_delivery/" in p or "/rl/" in p),
              ("Maps, buses, web / マップ・バス・Web", lambda p: any(k in p for k in ("/maps/", "/data/", "/web/"))),
              ("Archive (local reading only, never publish) / アーカイブ（公開しない）", lambda p: "/archive/" in p),
              ("Other / その他", lambda p: True)]
    out = ["# Rig docs / リグの文書", "",
           "Every rig document in the vault, linked by its full vault path (so the graph connects even where a document's own",
           "relative links point outside a linked folder). `Rig/` mirrors the CARLA folder. Back to [[00 Start here]].",
           "Regenerated by `.brain/brain.py update` after every Claude Code reply: do not edit by hand.",
           "金庫内の全リグ文書（完全なパスでリンク）。`Rig/` は CARLA フォルダと同じ構成。自動生成（手で編集しない）。", ""]
    used = set()
    for title, test in groups:
        sel = [(p, t) for p, t in sorted(rows) if p not in used and test(p)]
        if not sel:
            continue
        out += ["## " + title, ""]
        for p, t in sel:
            used.add(p)
            out.append("- [[%s|%s]]: %s" % (p, os.path.basename(p), t))
        out.append("")
    text = "\n".join(out)
    path = os.path.join(VAULT, "Rig docs.md")
    old = open(path, encoding="utf-8").read() if os.path.exists(path) else ""
    if old != text:
        with open(path, "w", encoding="utf-8") as f:
            f.write(text)
        return True
    return False


def summary(notes, orphans, unresolved, islands):
    bad = []
    if orphans:
        bad.append("%d unlinked: %s" % (len(orphans), ", ".join(orphans[:5])))
    if unresolved:
        bad.append("%d broken links: %s" % (len(unresolved), ", ".join("%s -> %s" % u for u in unresolved[:4])))
    if len(islands) > 1 and not orphans:
        bad.append("%d separate islands (e.g. %s)" % (len(islands), islands[1][0]))
    return bad


def main():
    cmd = sys.argv[1] if len(sys.argv) > 1 else "check"
    if cmd == "start":
        inp = hook_input()
        if not in_scope(inp):
            return
        start = open(os.path.join(VAULT, "00 Start here.md"), encoding="utf-8").read()
        ctx = ("THE BRAIN (user rule, 2026-12-01): every task in this project uses the Obsidian vault %s. Before acting, "
               "read the notes for the task (start page below; memory indexes, guides, docs; open them by their real "
               "paths or via the vault). After the work, update the brain: record lessons and new facts in the right "
               "linked file (memory note + MEMORY.md line, guide chapter + change log, rig doc), and link any new "
               "note or doc into the vault (symlink, never a copy; never big data). The Stop hook regenerates "
               "'Rig docs.md' and checks links; fix anything it reports.\n\n--- 00 Start here.md ---\n%s" % (VAULT, start))
        print(json.dumps({"hookSpecificOutput": {"hookEventName": "SessionStart", "additionalContext": ctx}}))
    elif cmd == "update":
        inp = hook_input()
        if not in_scope(inp):
            return
        rig_docs()
        bad = summary(*check())
        if bad:
            print(json.dumps({"systemMessage": "Brain (Obsidian vault): " + "; ".join(bad) +
                              ". Link them from a note (run .brain/brain.py check)."}))
    else:
        rig_docs()
        notes, orphans, unresolved, islands = check()
        print("notes %d, unlinked %d, broken %d, islands %d" % (len(notes), len(orphans), len(unresolved), len(islands)))
        for x in summary(notes, orphans, unresolved, islands):
            print(" ", x)


if __name__ == "__main__":
    main()
