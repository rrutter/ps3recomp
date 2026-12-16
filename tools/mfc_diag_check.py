"""mfc_diag_check.py [runtime/spu/spu_dma.h]

The diagnostics of mfc_submit and mfc_do_transfer sit behind `if (diag)`, and
diag is 1 only when one of the environment variables mfc_diag_init lists is
set. This checks that every getenv name inside a guarded block is in that
list: a probe whose variable is missing would never run.
"""
import os, re, sys

path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(__file__), '..', 'runtime', 'spu', 'spu_dma.h')
body = open(path, encoding='utf-8').read()

# Read only inside a block that a listed variable already gates.
INNER = {'YDKJ_DMA_IMG', 'SPU_WATCHEA_EVERY', 'SPU_SMC_LO', 'SPU_SMC_HI'}

init = body[body.index('static inline int mfc_diag_init'):body.index('static inline int mfc_diag_armed')]
listed = set(re.findall(r'"([A-Z0-9_]+)"', init))

def matched(text, start, open_ch, close_ch):
    depth = 0
    i = start
    while True:
        if text[i] == open_ch: depth += 1
        elif text[i] == close_ch:
            depth -= 1
            if depth == 0: return i
        i += 1

bad = 0
blocks = 0
seen = set()
for m in re.finditer(r'\bif \(diag\b', body):
    blocks += 1
    end_cond = matched(body, body.index('(', m.start()), '(', ')')
    r = end_cond + 1
    while body[r] in ' \t\r\n': r += 1
    blk = body[r:matched(body, r, '{', '}') + 1] if body[r] == '{' else body[r:body.index(';', r) + 1]
    for name in re.findall(r'getenv\("([A-Za-z0-9_]+)"\)', blk):
        seen.add(name)
        if name not in listed and name not in INNER:
            line = body.count('\n', 0, m.start()) + 1
            print('%s:%d: %s is read inside an `if (diag)` block but mfc_diag_init does not list it' % (path, line, name))
            bad += 1
print('%d guarded blocks, %d variables read inside them, %d listed, %d problems' % (blocks, len(seen), len(listed), bad))
sys.exit(1 if bad else 0)
