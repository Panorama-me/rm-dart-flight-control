# -*- coding: utf-8 -*-
"""两个焦距下的视线角速率对比表。

数据是同一个 px 序列，只改焦距换算：
    λ = atan(dx / f)
    ω_f = ω_rec · (f_rec/f) · (1+(dx/f_rec)^2) / (1+(dx/f)^2)

用法：
    python tools/focal_compare.py "D:/.../内录/11.21" --f0 640 --f1 600
    python tools/focal_compare.py "D:/.../内录/11.21" --f0 640 --f1 600 --rec 960

输出：
    <dir>/focal_<f0>_vs_<f1>.html   可点表头排序
    <dir>/focal_<f0>_vs_<f1>.csv    原始数值
"""
import argparse
import csv
import glob
import html
import os

import statistics as st

PN_RATE_MAX = 150.0   # DART_PN_RATE_MAX


def frames(path):
    """返回视觉有效帧的 (dx, ω) 序列（不含落地帧）"""
    rows = list(csv.DictReader(open(path, encoding='utf-8', errors='replace')))
    out = []
    for r in rows:
        if not (int(r.get('flags', '0')) & 0x02):
            continue
        if int(r.get('state', '0')) == 8:
            continue
        out.append((float(r['vis_x_px']), float(r['vis_rate_dps'])))
    return out


def scale(dx, f_rec, f_new):
    a = 1.0 + (dx / f_rec) ** 2
    b = 1.0 + (dx / f_new) ** 2
    return (f_rec / f_new) * (a / b)


def metrics(seq, f_rec, f_new):
    w = [v * scale(dx, f_rec, f_new) for dx, v in seq]
    if not w:
        return None
    n = len(w)
    return dict(
        n=n,
        pk=max(abs(v) for v in w),
        rms=(sum(v * v for v in w) / n) ** 0.5,
        mean=sum(abs(v) for v in w) / n,
        over=sum(1 for v in w if abs(v) > PN_RATE_MAX),
        last=w[-1],
    )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dir')
    ap.add_argument('--f0', type=float, default=640.0, help='对比基准焦距')
    ap.add_argument('--f1', type=float, default=600.0, help='新焦距')
    ap.add_argument('--rec', type=float, default=960.0, help='数据记录时的焦距')
    args = ap.parse_args()

    rows = []
    for p in sorted(glob.glob(os.path.join(args.dir, 'telem_*.csv'))):
        seq = frames(p)
        if not seq:
            continue
        a = metrics(seq, args.rec, args.f0)
        b = metrics(seq, args.rec, args.f1)
        rows.append(dict(
            name=os.path.basename(p)[6:-4],
            n=a['n'],
            pk0=a['pk'], pk1=b['pk'],
            rms0=a['rms'], rms1=b['rms'],
            mean0=a['mean'], mean1=b['mean'],
            over1=b['over'],
        ))

    if not rows:
        raise SystemExit('没有可用数据')

    for r in rows:
        r['dpk'] = (r['pk1'] / r['pk0'] - 1.0) * 100.0 if r['pk0'] > 0.5 else 0.0
        r['drms'] = (r['rms1'] / r['rms0'] - 1.0) * 100.0 if r['rms0'] > 0.05 else 0.0

    # 控制台表
    print('%d 发 | %g -> %g（记录焦距 %g）' % (len(rows), args.f0, args.f1, args.rec))
    print('%-7s %5s %9s %9s %7s %9s %9s %7s %6s' %
          ('发次', '帧数', '峰值%.0f' % args.f0, '峰值%.0f' % args.f1, 'Δ峰%',
           'RMS%.0f' % args.f0, 'RMS%.0f' % args.f1, 'ΔRMS%', '>150'))
    for r in rows:
        print('%-7s %5d %9.1f %9.1f %+7.1f %9.1f %9.1f %+7.1f %6d' %
              (r['name'], r['n'], r['pk0'], r['pk1'], r['dpk'],
               r['rms0'], r['rms1'], r['drms'], r['over1']))
    med = lambda k: st.median([r[k] for r in rows])
    print('%-7s %5s %9.1f %9.1f %+7.1f %9.1f %9.1f %+7.1f %6.0f' %
          ('中位', '', med('pk0'), med('pk1'), med('dpk'),
           med('rms0'), med('rms1'), med('drms'), med('over1')))

    # CSV
    out_csv = os.path.join(args.dir, 'focal_%g_vs_%g.csv' % (args.f0, args.f1))
    with open(out_csv, 'w', encoding='utf-8-sig', newline='') as f:
        w = csv.writer(f)
        w.writerow(['发次', '视觉帧数',
                    '峰值_%g' % args.f0, '峰值_%g' % args.f1, '峰值变化%',
                    'RMS_%g' % args.f0, 'RMS_%g' % args.f1, 'RMS变化%',
                    '超150帧数_%g' % args.f1])
        for r in rows:
            w.writerow([r['name'], r['n'],
                        round(r['pk0'], 1), round(r['pk1'], 1), round(r['dpk'], 1),
                        round(r['rms0'], 1), round(r['rms1'], 1), round(r['drms'], 1),
                        r['over1']])

    # HTML
    body = []
    for r in sorted(rows, key=lambda x: -x['pk1']):
        warn = ' class="warn"' if r['over1'] else ''
        body.append(
            '<tr%s><td class="l">%s</td><td>%d</td><td>%.1f</td><td>%.1f</td>'
            '<td class="d">%+.1f%%</td><td>%.1f</td><td>%.1f</td>'
            '<td class="d">%+.1f%%</td><td>%d</td></tr>' % (
                warn, r['name'], r['n'], r['pk0'], r['pk1'], r['dpk'],
                r['rms0'], r['rms1'], r['drms'], r['over1']))

    page = TEMPLATE.format(
        f0='%g' % args.f0, f1='%g' % args.f1, rec='%g' % args.rec,
        n=len(rows),
        med_pk0='%.1f' % med('pk0'), med_pk1='%.1f' % med('pk1'),
        med_dpk='%+.1f' % med('dpk'),
        med_rms0='%.1f' % med('rms0'), med_rms1='%.1f' % med('rms1'),
        med_drms='%+.1f' % med('drms'),
        rows='\n'.join(body),
    )
    out_html = os.path.join(args.dir, 'focal_%g_vs_%g.html' % (args.f0, args.f1))
    open(out_html, 'w', encoding='utf-8', newline='').write(page)
    print('\n已生成 %s\n       %s' % (out_html, out_csv))


TEMPLATE = """<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<title>视线角速率 f={f0} vs f={f1}</title>
<style>
  :root{{ --text:#2C2C2A; --muted:#6B6A66; --line:rgba(0,0,0,.12); --soft:#F7F7F5; }}
  *{{box-sizing:border-box}}
  body{{margin:0;padding:22px 26px 34px;background:#fff;color:var(--text);
       font:13px/1.55 -apple-system,"Segoe UI","Microsoft YaHei",sans-serif;}}
  h1{{font-size:16px;font-weight:500;margin:0 0 4px}}
  p.sub{{font-size:12px;color:var(--muted);margin:0 0 14px;line-height:1.75}}
  code{{background:var(--soft);padding:1px 4px;border-radius:4px;font-size:11.5px}}
  .sum{{display:flex;gap:10px;flex-wrap:wrap;margin:0 0 14px}}
  .kpi{{border:0.5px solid var(--line);border-radius:10px;padding:8px 14px;min-width:132px}}
  .kpi .k{{font-size:11px;color:var(--muted)}}
  .kpi .v{{font-size:17px;font-weight:600;font-variant-numeric:tabular-nums}}
  .kpi .v small{{font-size:11px;font-weight:400;color:var(--muted);margin-left:3px}}
  table{{border-collapse:collapse;font-size:12.5px;width:100%;max-width:860px}}
  th,td{{border-bottom:0.5px solid var(--line);padding:5px 10px;text-align:right;
        font-variant-numeric:tabular-nums}}
  th{{background:var(--soft);font-weight:500;cursor:pointer;user-select:none;
      position:sticky;top:0;white-space:nowrap}}
  th:hover{{background:#EFEFEC}}
  td.l,th.l{{text-align:left}}
  td.d{{color:#4A4945}}
  tr.warn td{{background:rgba(217,130,43,.10)}}
  tr.total td{{border-top:1px solid rgba(0,0,0,.25);font-weight:600;background:var(--soft)}}
  .note{{font-size:11px;color:var(--muted);margin-top:10px;line-height:1.8}}
</style>
</head>
<body>
<h1>视线角速率对比：f={f0} → f={f1}</h1>
<p class="sub">同一段 <code>vis_x_px</code>，只换焦距换算：<code>λ = atan(dx/f)</code>，
所以 <code>ω = ω_rec × ({rec}/f) × (1+(dx/{rec})²)/(1+(dx/f)²)</code>。
单位 °/s，只统计视觉有效帧（<code>flags bit1=1</code>，不含落地）。<br>
共 {n} 发，点击表头可排序。<b>橙色行</b> = 该发在 f={f1} 下峰值超过 PN 限幅 150 °/s。</p>

<div class="sum">
  <div class="kpi"><div class="k">峰值中位 · f={f0}</div><div class="v">{med_pk0}<small>°/s</small></div></div>
  <div class="kpi"><div class="k">峰值中位 · f={f1}</div><div class="v">{med_pk1}<small>°/s</small></div></div>
  <div class="kpi"><div class="k">峰值变化中位</div><div class="v">{med_dpk}<small>%</small></div></div>
  <div class="kpi"><div class="k">RMS 中位 · f={f0} → {f1}</div><div class="v">{med_rms0} → {med_rms1}<small>°/s</small></div></div>
</div>

<table id="t">
<thead>
<tr><th class="l" data-k="name">发次</th><th data-k="n">视觉帧</th>
<th data-k="pk0">峰值 {f0}</th><th data-k="pk1">峰值 {f1}</th><th data-k="dpk">峰值变化</th>
<th data-k="rms0">RMS {f0}</th><th data-k="rms1">RMS {f1}</th><th data-k="drms">RMS 变化</th>
<th data-k="over1">&gt;150 帧</th></tr>
</thead>
<tbody>
{rows}
</tbody>
</table>

<p class="note">峰值变化≈<b>均匀 +6.7%</b>（= {f0}/{f1} − 1）：焦距换算对每个样本是同一个比例，
只有 <code>dx</code> 接近 ±160 的样本因正切非线性略低，所以各发之间只差零点几个百分点。<br>
RMS 变化同理，逐发差异来自峰值/抖动占比不同。<code>&gt;150 帧</code> 是 f={f1} 下 |ω| 超过
<code>DART_PN_RATE_MAX</code> 的帧数 —— 这些帧进 PN 前会被截到 150。<br>
<b>00007 例外</b>：它记录时的 ω 已经顶在 150 限幅上（原始值被截断），所以 225 / 240
是「限幅值 × 比例」，真值只会更大，不能当成实际算出来的速率。</p>

<script>
const tb = document.querySelector('#t tbody');
let dir = {{}};
document.querySelectorAll('#t th').forEach((th, i) => {{
  th.addEventListener('click', () => {{
    const k = th.dataset.k;
    dir[k] = !dir[k];
    const rows = Array.from(tb.rows);
    const val = tr => {{
      const t = tr.cells[i].textContent.replace('%','').replace('+','');
      return k === 'name' ? t : parseFloat(t);
    }};
    rows.sort((a, b) => {{
      const x = val(a), y = val(b);
      if (typeof x === 'string') return dir[k] ? x.localeCompare(y) : y.localeCompare(x);
      return dir[k] ? x - y : y - x;
    }});
    rows.forEach(r => tb.appendChild(r));
  }});
}});
</script>
</body>
</html>
"""

if __name__ == '__main__':
    main()
