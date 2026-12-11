"""Extrai curvas de figuras vetoriais (MATLAB -> EPS -> PDF) para .mat + .json.

Uso: python -I extrair.py <pdf> <saida_sem_extensao>
Coordenadas de pagina -> dados com calibracao pelos ticks (gridlines/ticks + rotulos).
"""
import sys, json, re, math
import numpy as np
import pymupdf
from scipy.io import savemat

DARK = (0.13, 0.13, 0.13)
GRID = (0.869, 0.869, 0.869)


def rc(c):
    return tuple(round(v, 3) for v in c) if c else None


def parse_num(s):
    s = s.replace('−', '-').replace(' ', '').replace(' ', '')
    if not s:
        return None
    if 'π' in s:  # pi
        m = re.fullmatch(r'(-?)(\d*)π(?:/(\d+))?', s)
        if not m:
            return None
        sign = -1 if m.group(1) else 1
        k = int(m.group(2)) if m.group(2) else 1
        den = int(m.group(3)) if m.group(3) else 1
        return sign * k * math.pi / den
    try:
        return float(s)
    except ValueError:
        return None


def lines_text(page):
    out = []
    for b in page.get_text('dict')['blocks']:
        for l in b.get('lines', []):
            txt = ''.join(s['text'] for s in l['spans'])
            x0 = min(s['bbox'][0] for s in l['spans']); y0 = min(s['bbox'][1] for s in l['spans'])
            x1 = max(s['bbox'][2] for s in l['spans']); y1 = max(s['bbox'][3] for s in l['spans'])
            out.append(dict(text=txt, bbox=(x0, y0, x1, y1), dir=tuple(round(v, 2) for v in l['dir']),
                            size=max(s['size'] for s in l['spans']),
                            spans=[(s['text'], s['font'], round(s['size'], 2), s['bbox']) for s in l['spans']]))
    return out


def path_points(d):
    """Converte itens de linha num ou mais trechos (lista de arrays Nx2)."""
    segs, cur = [], []
    for it in d['items']:
        if it[0] != 'l':
            continue
        a, b = it[1], it[2]
        if cur and abs(cur[-1][0] - a.x) < 1e-6 and abs(cur[-1][1] - a.y) < 1e-6:
            cur.append((b.x, b.y))
        else:
            if cur:
                segs.append(np.array(cur))
            cur = [(a.x, a.y), (b.x, b.y)]
    if cur:
        segs.append(np.array(cur))
    return segs


def fit_axis(pix, val):
    """Ajusta val = f(pix): tenta linear e log10, devolve o melhor."""
    pix = np.asarray(pix, float); val = np.asarray(val, float)
    best = None
    for kind in ('linear', 'log'):
        if kind == 'log':
            if np.any(val <= 0):
                continue
            v = np.log10(val)
        else:
            v = val
        A = np.vstack([pix, np.ones_like(pix)]).T
        coef, *_ = np.linalg.lstsq(A, v, rcond=None)
        res = v - A @ coef
        span = (v.max() - v.min()) or 1.0
        err = float(np.max(np.abs(res)) / span)
        if best is None or err < best[2] - 1e-9:
            best = (kind, coef, err)
    return best


def main(pdf, out):
    doc = pymupdf.open(pdf); page = doc[0]
    W, H = page.rect.width, page.rect.height
    drs = page.get_drawings()
    texts = lines_text(page)
    for t in texts:
        t['num'] = parse_num(t['text']) if t['dir'] == (1.0, 0.0) else None

    # ---- eixos: retangulos brancos com >=2 rotulos numericos logo abaixo
    axes = []
    for d in drs:
        if d['type'] != 'f' or rc(d.get('fill')) != (1.0, 1.0, 1.0):
            continue
        r = d['rect']
        if r.width * r.height > 0.8 * W * H or r.width < 60 or r.height < 15:
            continue
        below = [t for t in texts if t['num'] is not None and 0 <= t['bbox'][1] - r.y1 < 10
                 and r.x0 - 8 <= (t['bbox'][0] + t['bbox'][2]) / 2 <= r.x1 + 8]
        if len(below) >= 2:
            axes.append(dict(rect=(r.x0, r.y0, r.x1, r.y1), xt=below))
    axes.sort(key=lambda a: a['rect'][1])

    # ---- linhas verticais/horizontais candidatas a tick (grid ou tick escuro)
    vlines, hlines = [], []
    for d in drs:
        if d['type'] != 's':
            continue
        col = rc(d.get('color'))
        if col not in (DARK, GRID):
            continue
        for it in d['items']:
            if it[0] != 'l':
                continue
            a, b = it[1], it[2]
            if abs(a.x - b.x) < 1e-3:
                vlines.append((a.x, min(a.y, b.y), max(a.y, b.y)))
            elif abs(a.y - b.y) < 1e-3:
                hlines.append((a.y, min(a.x, b.x), max(a.x, b.x)))

    def snap(c, cands, tol=2.5):
        if not cands:
            return c
        k = min(cands, key=lambda v: abs(v - c))
        return k if abs(k - c) <= tol else c

    result = dict(source=str(pdf), page=[W, H], axes=[], texts=[])
    curves_all = []
    for ia, ax in enumerate(axes):
        x0, y0, x1, y1 = ax['rect']
        vx = [v[0] for v in vlines if x0 - 0.5 <= v[0] <= x1 + 0.5 and v[2] >= y0 - 0.5 and v[1] <= y1 + 0.5]
        hy = [h[0] for h in hlines if y0 - 0.5 <= h[0] <= y1 + 0.5 and h[2] >= x0 - 0.5 and h[1] <= x1 + 0.5]
        xt = [(snap((t['bbox'][0] + t['bbox'][2]) / 2, vx), t['num'], t['text']) for t in ax['xt']]
        yt_lab = [t for t in texts if t['num'] is not None and 0 <= x0 - t['bbox'][2] < 10
                  and y0 - 6 <= (t['bbox'][1] + t['bbox'][3]) / 2 <= y1 + 6]
        yt = [(snap((t['bbox'][1] + t['bbox'][3]) / 2, hy), t['num'], t['text']) for t in yt_lab]
        fx = fit_axis([p for p, _, _ in xt], [v for _, v, _ in xt])
        fy = fit_axis([p for p, _, _ in yt], [v for _, v, _ in yt])

        def conv(c, f):
            kind, coef, _ = f
            v = coef[0] * c + coef[1]
            return 10 ** v if kind == 'log' else v

        ax.update(fx=fx, fy=fy, conv=conv)
        result['axes'].append(dict(
            index=ia, rect=[x0, y0, x1, y1],
            xscale=fx[0], yscale=fy[0],
            xlim=[conv(x0, fx), conv(x1, fx)], ylim=[conv(y1, fy), conv(y0, fy)],
            xticks=[[v, s] for _, v, s in sorted(xt)], yticks=[[v, s] for _, v, s in sorted(yt, reverse=True)],
            calib_err_rel=dict(x=fx[2], y=fy[2])))

    # ---- textos (titulos, rotulos, legendas)
    for t in texts:
        result['texts'].append(dict(text=t['text'], bbox=t['bbox'], dir=t['dir'], size=t['size'],
                                    spans=[[s[0], s[1], s[2]] for s in t['spans']]))

    # ---- curvas coloridas / tracejadas
    legend_samples = []
    for d in drs:
        if d['type'] != 's':
            continue
        col = rc(d.get('color'))
        if col in (DARK, GRID) and (d.get('dashes') in (None, '[] 0')):
            continue
        if col == GRID:
            continue
        segs = path_points(d)
        for seg in segs:
            cx, cy = seg[:, 0].mean(), seg[:, 1].mean()
            horiz = np.ptp(seg[:, 1]) < 1e-3
            # amostra de legenda: trecho horizontal curto com texto logo a direita
            if horiz and len(seg) <= 3 and np.ptp(seg[:, 0]) < 45:
                right = [t for t in texts if 0 <= t['bbox'][0] - seg[:, 0].max() < 8
                         and t['bbox'][1] - 2 <= cy <= t['bbox'][3] + 2]
                if right:
                    legend_samples.append(dict(color=col, width=d.get('width'), dashes=d.get('dashes'),
                                               label=right[0]['text'], xy=[float(cx), float(cy)]))
                    continue
            host = None
            for ia, ax in enumerate(axes):
                X0, Y0, X1, Y1 = ax['rect']
                if X0 - 1 <= cx <= X1 + 1 and Y0 - 1 <= cy <= Y1 + 1:
                    host = ia
            if host is None:
                continue
            ax = axes[host]
            xs = np.array([ax['conv'](v, ax['fx']) for v in seg[:, 0]])
            ys = np.array([ax['conv'](v, ax['fy']) for v in seg[:, 1]])
            curves_all.append(dict(axes=host, color=col, width=d.get('width'), dashes=d.get('dashes'),
                                   n=len(seg), x=xs, y=ys, px=seg))

    # junta legenda <-> curva pela cor + tracejado
    def key(c):
        return (c['color'], (c['dashes'] or '').replace(' ', ''))
    leg = {key(l): l['label'] for l in legend_samples}
    for c in curves_all:
        c['label'] = leg.get(key(c), '')
    result['legend'] = legend_samples
    result['curves'] = [dict(axes=c['axes'], label=c['label'], color=c['color'], width=c['width'],
                             dashes=c['dashes'], n=c['n'],
                             xrange=[float(c['x'].min()), float(c['x'].max())],
                             yrange=[float(c['y'].min()), float(c['y'].max())]) for c in curves_all]

    mat = {}
    for i, c in enumerate(curves_all):
        mat[f'c{i:02d}'] = dict(x=c['x'], y=c['y'], axes=c['axes'] + 1, label=c['label'],
                                color=np.array(c['color']), width=c['width'] or 0,
                                dashes=c['dashes'] or '')
    savemat(out + '.mat', mat, do_compression=True)
    with open(out + '.json', 'w', encoding='utf-8') as f:
        json.dump(result, f, ensure_ascii=False, indent=1, default=float)

    print(f'{pdf}: {len(axes)} eixos, {len(curves_all)} curvas, {len(legend_samples)} legendas')
    for a in result['axes']:
        print(f"  eixo {a['index']}: x {a['xscale']} {a['xlim'][0]:.4g}..{a['xlim'][1]:.4g} (erro {a['calib_err_rel']['x']:.1e})"
              f" | y {a['yscale']} {a['ylim'][0]:.4g}..{a['ylim'][1]:.4g} (erro {a['calib_err_rel']['y']:.1e})")
    for c in result['curves']:
        print(f"   - ax{c['axes']} n={c['n']:4d} cor={c['color']} w={c['width']:.2f} d={c['dashes']} '{c['label']}'"
              f" x[{c['xrange'][0]:.3g},{c['xrange'][1]:.3g}] y[{c['yrange'][0]:.3g},{c['yrange'][1]:.3g}]")


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
