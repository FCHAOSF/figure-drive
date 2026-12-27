#!/usr/bin/env python3
"""图号一致性校验：正文图注 ↔ alt 文本 ↔ §11 索引表 ↔ figs/ 实际文件.

用法：python3 check-figs.py   （在 docs/skeleton 下运行，退出码 0=PASS）
"""
import os
import re
import sys

MD = 'skeleton-v0.md'
lines = open(MD, encoding='utf-8').read().splitlines()

CAP = re.compile(r'^>\s*\*\*图\s*(\d+)')            # > **图 13**　...
IMG = re.compile(r'!\[图\s*(\d+)[^\]]*\]\(([^)]+)\)')  # ![图13 xxx](figs/..)
LNK = re.compile(r'\[[^\]]*\]\(([^)]+)\)')            # [打开 xxx](xxx.html)
IDX = re.compile(r'^\|\s*`([^`]+)`\s*\|\s*图\s*(\d+)')  # | `figs/..` | 图 1 ... |

caps = []   # (n, target, alt_n, lineno)
for i, ln in enumerate(lines):
    m = CAP.match(ln)
    if not m:
        continue
    n = int(m.group(1))
    target = alt_n = None
    link = LNK.search(ln)                      # 交互页：链接与图注同一行
    if link:
        target = link.group(1)
    else:
        for j in range(i - 1, max(i - 5, -1), -1):
            im = IMG.search(lines[j])
            if im:
                alt_n, target = int(im.group(1)), im.group(2)
                break
    caps.append((n, target, alt_n, i + 1))

idx = {}
for ln in lines:
    m = IDX.match(ln)
    if m:
        idx[int(m.group(2))] = m.group(1)

rows, bad = [], []
seen = [c[0] for c in caps]
dups = sorted({n for n in seen if seen.count(n) > 1})
missing = sorted(set(range(1, max(seen) + 1)) - set(seen)) if seen else []

for n, target, alt_n, lineno in caps:
    base = os.path.basename(target) if target else '—'
    ref = idx.get(n, '—')
    exists = os.path.exists(target) if target else False
    alt_ok = alt_n == n if alt_n is not None else True
    idx_ok = (ref != '—' and os.path.basename(ref) == base)
    ok = bool(target) and exists and alt_ok and idx_ok
    rows.append((n, base, os.path.basename(ref) if ref != '—' else '—', lineno, ok))
    if not ok:
        bad.append((n, base, ref, exists, alt_ok, idx_ok))

# 反向：索引表里的编号 / 文件是否都被正文用到
idx_only = sorted(set(idx) - set(seen))
used = {os.path.basename(c[1]) for c in caps if c[1]}
disk_svg = sorted(f for f in os.listdir('figs') if f.endswith('.svg'))
unref = [f for f in disk_svg if f not in used]

print(f'{"图":>3}  {"正文引用":<28}{"索引表":<28}{"行":>5}  判定')
for n, base, ref, lineno, ok in rows:
    print(f'{n:>3}  {base:<28}{ref:<28}{lineno:>5}  {"OK" if ok else "FAIL"}')

print()
print(f'正文图注：{len(caps)} 条，编号 {min(seen)}–{max(seen)}'
      f'，重复 {dups or "无"}，缺号 {missing or "无"}')
print(f'索引表：{len(idx)} 条，仅索引未引用 {idx_only or "无"}')
print(f'figs/ SVG：{len(disk_svg)} 个，未被引用 {unref or "无"}')

if bad:
    print('\n不一致明细：')
    for n, base, ref, exists, alt_ok, idx_ok in bad:
        print(f'  图 {n}: 文件存在={exists} alt号一致={alt_ok} 索引一致={idx_ok}'
              f'（正文 {base} / 索引 {ref}）')

ok = not (dups or missing or bad or idx_only or unref)
print('\nPASS：图号 1–%d 连续、无重复、无缺失，正文 ↔ 索引表 ↔ 文件三方一致' % max(seen)
      if ok else '\nFAIL：见上')
sys.exit(0 if ok else 1)
