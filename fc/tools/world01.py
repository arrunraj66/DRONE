#!/usr/bin/env python3
# World / environment (piece 48): the edits to existing files. The new files come as heredocs in the same message.
# Safe: every old text must be found exactly once, otherwise that file is left untouched and you are told why.
# A file that already has the change is skipped. Backups are kept as <name>.bak_world01.
import re, shutil, sys

bad = 0
def backup(path): shutil.copy(path, path + ".bak_world01")

def patch(path, edits, done_mark):
    s = open(path).read()
    if done_mark in s:
        print(path, ": already applied, skipped"); return
    for old, new in edits:
        n = s.count(old)
        if n != 1:
            print(path, ": expected 1 match, found", n, "for:", old[:70].replace("\n", " ")); global bad; bad += 1; return
    for old, new in edits: s = s.replace(old, new)
    backup(path); open(path, "w").write(s)
    print(path, ": patched (", len(edits), "changes )")

def find(lines, needle):
    hits = [i for i, l in enumerate(lines) if needle in l]
    return hits[0] if len(hits) == 1 else None

def tolerant(path, steps, done_mark):
    """steps: (what, needle, mode, text). mode: before / after = put text as new lines; token = text is (old, new) inside the one line."""
    global bad
    s = open(path).read()
    if done_mark in s:
        print(path, ": already applied, skipped"); return
    lines = s.splitlines(True)
    # find every anchor on the ORIGINAL numbering first, then apply from the bottom up so the numbers stay right
    todo = []
    for what, needle, mode, text in steps:
        i = find(lines, needle)
        if i is None:
            print(path, ": cannot place '%s': the line containing   %s   was found %d times (need 1)" % (what, needle, sum(needle in l for l in lines))); bad += 1; return
        todo.append((i, mode, text))
    for i, mode, text in sorted(todo, key=lambda t: -t[0]):
        if mode == "before": lines.insert(i, text)
        elif mode == "after": lines.insert(i + 1, text)
        else: lines[i] = lines[i].replace(text[0], text[1], 1)
    backup(path); open(path, "w").write("".join(lines))
    print(path, ": patched (", len(steps), "changes )")

