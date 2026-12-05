# -*- coding: utf-8 -*-
"""统计一个内录目录里所有发次的上升段 / 下降段时长，输出单页 HTML 图表。

用法：
    python tools/shot_durations.py <内录目录> [--out 路径]

段定义（都以状态机切换时刻为准）：
    上升段 = 首次进入 ASCENT  → 首次进入 DESCENT
    下降段 = 首次进入 DESCENT → 首次进入 LANDED
    全程   = 首次进入 LAUNCHED → 首次进入 LANDED
文件在落地前就结束的，下降段记为「≥ 文件末 - 下降开始」，图上打 * 标。
"""
import argparse
import csv
import glob
import json
import os
import statistics as st

HERE = os.path.dirname(os.path.abspath(__file__))
CHARTJS_CANDIDATES = [
    os.path.join(HERE, 'chart.umd.js'),
    '/tmp/chart.umd.js',
]

S_LAUNCHED, S_ASCENT, S_DESCENT, S_LANDED = 3, 4, 5, 8


def scan(path):
    out = []
    for p in sorted(glob.glob(os.path.join(path, 'telem_*.csv'))):
        rows = list(csv.DictReader(open(p, encoding='utf-8', errors='replace')))
        if not rows:
            continue
        t0 = int(rows[0]['t_ms'])
        first, last = {}, {}
        for r in rows:
            s = int(r.get('state', '0'))
            t = (int(r['t_ms']) - t0) / 1000.0
            first.setdefault(s, t)
            last[s] = t
        end = (int(rows[-1]['t_ms']) - t0) / 1000.0
        name = os.path.basename(p)[6:11]

        if S_ASCENT not in first:
            out.append({'id': name, 'kind': 'debug', 'n': len(rows), 'end': end})
            continue

        a0, d0 = first[S_ASCENT], first.get(S_DESCENT)
        l0 = first.get(S_LANDED)
        up = (d0 - a0) if d0 is not None else None
        truncated = l0 is None
        dn = (l0 - d0) if (d0 is not None and l0 is not None) else \
             (end - d0 if d0 is not None else None)
        out.append({
            'id': name, 'kind': 'flight', 'n': len(rows), 'end': end,
            'up': up, 'dn': dn, 'land': l0,
            'total': (l0 - first[S_LAUNCHED]) if l0 is not None else None,
            'trunc': truncated,
        })
    return out


def summarize(vals):
    if not vals:
        return None
    return {'mean': st.mean(vals), 'med': st.median(vals),
            'min': min(vals), 'max': max(vals),
            'sd': st.pstdev(vals), 'n': len(vals)}


TEMPLATE = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<title>__TITLE__</title>
<style>
  :root{--bg:#0d1117;--panel:#151b23;--border:#232b36;--text:#e6edf3;--muted:#8b949e;}
  *{box-sizing:border-box}
  body{margin:0;padding:22px 26px 34px;background:var(--bg);color:var(--text);
       font:14px/1.6 system-ui,"Microsoft YaHei","Segoe UI",sans-serif;}
  h1{font-size:19px;margin:0 0 4px;font-weight:600}
  .sub{color:var(--muted);font-size:12.5px;margin-bottom:14px}
  .chips{display:flex;flex-wrap:wrap;gap:8px;margin-bottom:16px}
  .chip{background:var(--panel);border:1px solid var(--border);border-radius:999px;
        padding:3px 11px;font-size:12px;color:var(--muted)}
  .chip b{color:var(--text);font-weight:600}
  .stats{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));
         gap:10px;margin-bottom:18px}
  .stat{background:var(--panel);border:1px solid var(--border);border-radius:10px;padding:10px 13px}
  .stat .k{font-size:11.5px;color:var(--muted)}
  .stat .v{font-size:18px;font-weight:600;margin-top:2px;font-variant-numeric:tabular-nums}
  .stat .u{font-size:11px;color:var(--muted);font-weight:400;margin-left:2px}
  .stat .x{font-size:11px;color:var(--muted);margin-top:1px}
  .card{background:var(--panel);border:1px solid var(--border);border-radius:12px;
        padding:12px 14px 10px;margin-bottom:14px}
  .card h2{font-size:13px;margin:0 0 8px;font-weight:600}
  .wrap{position:relative;height:__H1__px}
  .wrap2{position:relative;height:230px}
  table{border-collapse:collapse;width:100%;font-size:12.5px;font-variant-numeric:tabular-nums}
  th,td{padding:5px 9px;border-bottom:1px solid #1d2531;text-align:right}
  th{color:var(--muted);font-weight:500;font-size:11.5px;text-align:right;
     position:sticky;top:0;background:var(--panel)}
  th:first-child,td:first-child{text-align:left}
  tr:hover td{background:#1a222c}
  td.hi{color:#f0b429}
  .bad{color:#f87171}
  .tag{font-size:10.5px;color:#8b949e;border:1px solid #303a48;border-radius:4px;padding:0 5px;margin-left:6px}
  footer{color:var(--muted);font-size:11.5px;margin-top:14px}
</style>
</head>
<body>
<h1>__TITLE__</h1>
<div class="sub">__SUBTITLE__</div>
<div class="chips">__CHIPS__</div>
<div class="stats">__STATS__</div>

<div class="card"><h2>各发次 上升段 / 下降段 时长（堆叠）</h2>
  <div class="wrap"><canvas id="bar"></canvas></div></div>

<div class="card"><h2>逐发时长趋势</h2>
  <div class="wrap2"><canvas id="trend"></canvas></div></div>

<div class="card"><h2>明细</h2>__TABLE__</div>

<footer>* 表示文件在落地前就结束，下降段为下限值（≥ 实际）。全程 = 已起飞到落地。</footer>
<script>__CHARTJS__</script>
<script>
const R = __ROWS__;
const UP='#fbbf24', DN='#a78bfa', GRID='#1e2733', TICK='#8b949e';
const base = () => ({
  responsive:true, maintainAspectRatio:false, animation:false,
  interaction:{mode:'index', intersect:false},
  plugins:{legend:{labels:{color:'#c9d5e3', boxWidth:9, boxHeight:9, font:{size:11}}},
    tooltip:{backgroundColor:'rgba(13,17,23,.94)', borderColor:'#30363d', borderWidth:1,
             titleColor:'#e6edf3', bodyColor:'#c9d5e3', padding:8,
             callbacks:{label: it => it.dataset.label + ' ' + (it.parsed.x ?? it.parsed.y).toFixed(2) + ' s'}}}
});
const ax = (txt) => ({grid:{color:GRID, drawTicks:false}, border:{display:false},
                      ticks:{color:TICK, font:{size:10.5}},
                      title:{display:!!txt, text:txt||'', color:TICK, font:{size:11}}});

/* 条形末端标总时长 */
const BarTotals = {
  id:'barTotals',
  afterDatasetsDraw(chart){
    if(!chart.__totals) return;
    const ctx = chart.ctx;
    const meta = chart.getDatasetMeta(chart.data.datasets.length-1);
    meta.data.forEach((bar,i)=>{
      const v = chart.__totals[i];
      if(v == null) return;
      ctx.save();
      ctx.fillStyle = '#8b949e'; ctx.font = '10.5px system-ui,"Microsoft YaHei"';
      ctx.textAlign = 'left'; ctx.textBaseline = 'middle';
      ctx.fillText(v.toFixed(2) + ' s', bar.x + 6, bar.y);
      ctx.restore();
    });
  }
};
Chart.register(BarTotals);

const fl = R.filter(r => r.kind === 'flight');
const labels = fl.map(r => r.id);
const bar = new Chart(document.getElementById('bar'), {
  type:'bar',
  data:{ labels, datasets:[
    { label:'上升段', data:fl.map(r=>r.up), backgroundColor:UP, borderRadius:2,
      barPercentage:0.72, categoryPercentage:0.86 },
    { label:'下降段', data:fl.map(r=>r.dn), backgroundColor:DN, borderRadius:2,
      barPercentage:0.72, categoryPercentage:0.86 }
  ]},
  options:{...base(), indexAxis:'y',
    scales:{ x:{...ax('s'), stacked:true, beginAtZero:true},
             y:{stacked:true, grid:{display:false}, border:{display:false},
                ticks:{color:TICK, font:{size:10.5}, autoSkip:false}} },
    plugins:{...base().plugins, legend:{labels:{color:'#c9d5e3', boxWidth:9, boxHeight:9, font:{size:11}}}}
  }
});
bar.__totals = fl.map(r => (r.up != null && r.dn != null) ? r.up + r.dn : null);
bar.update('none');

const mean = (a) => a.length ? a.reduce((x,y)=>x+y,0)/a.length : 0;
const mUp = mean(fl.map(r=>r.up).filter(v=>v!=null));
const mDn = mean(fl.map(r=>r.dn).filter(v=>v!=null));
new Chart(document.getElementById('trend'), {
  type:'line',
  data:{ labels, datasets:[
    { label:'上升段', data:fl.map(r=>r.up), borderColor:UP, backgroundColor:UP,
      borderWidth:1.6, pointRadius:2.4, tension:0.25 },
    { label:'下降段', data:fl.map(r=>r.dn), borderColor:DN, backgroundColor:DN,
      borderWidth:1.6, pointRadius:2.4, tension:0.25 },
    { label:'上升段均值', data:labels.map(()=>mUp), borderColor:'rgba(251,191,36,.35)',
      borderDash:[5,4], borderWidth:1, pointRadius:0 },
    { label:'下降段均值', data:labels.map(()=>mDn), borderColor:'rgba(167,139,250,.35)',
      borderDash:[5,4], borderWidth:1, pointRadius:0 }
  ]},
  options:{...base(), scales:{x:{...ax(''), ticks:{color:TICK, font:{size:10.5}}},
                              y:{...ax('s'), beginAtZero:true}}}
});
</script>
</body>
</html>
"""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dir')
    ap.add_argument('--out', default=None)
    args = ap.parse_args()

    rows = scan(args.dir)
    fl = [r for r in rows if r['kind'] == 'flight']
    dbg = [r for r in rows if r['kind'] == 'debug']
    ups = [r['up'] for r in fl if r['up'] is not None]
    dns = [r['dn'] for r in fl if r['dn'] is not None]
    tots = [r['total'] for r in fl if r['total'] is not None]
    su, sd, stt = summarize(ups), summarize(dns), summarize(tots)
    n_tr = sum(1 for r in fl if r['trunc'])

    def chip(k, v):
        return '<span class="chip">%s <b>%s</b></span>' % (k, v)

    chips = ''.join([
        chip('目录', os.path.basename(os.path.abspath(args.dir))),
        chip('发次', '%d' % len(fl)),
        chip('有落地', '%d' % len(tots)),
        chip('截断', '%d' % n_tr),
    ] + ([chip('调试(无飞行段)', '%d' % len(dbg))] if dbg else []))

    def stat(k, s, u):
        if not s:
            return ''
        return ('<div class="stat"><div class="k">%s</div>'
                '<div class="v">%.2f<span class="u">%s</span></div>'
                '<div class="x">中位 %.2f · 范围 %.2f–%.2f · σ %.3f</div></div>'
                % (k, s['mean'], u, s['med'], s['min'], s['max'], s['sd']))

    stats_html = ''.join([
        stat('上升段 均值', su, 's'),
        stat('下降段 均值', sd, 's'),
        stat('全程 均值', stt, 's'),
    ])

    trs = []
    for r in fl:
        note = '<span class="tag">截断</span>' if r['trunc'] else ''
        up = '%.2f' % r['up'] if r['up'] is not None else '--'
        dn = '%.2f' % r['dn'] if r['dn'] is not None else '--'
        dn_cell = ('<td class="hi">%s *</td>' % dn) if r['trunc'] else '<td>%s</td>' % dn
        land = '%.2f' % r['land'] if r['land'] is not None else '--'
        tot = '%.2f' % r['total'] if r['total'] is not None else '--'
        trs.append('<tr><td>%s%s</td><td>%s</td>%s<td>%s</td><td>%s</td><td>%d</td></tr>'
                   % (r['id'], note, up, dn_cell, land, tot, r['n']))
    table = ('<table><thead><tr><th>发次</th><th>上升段 (s)</th><th>下降段 (s)</th>'
             '<th>落地时刻 (s)</th><th>全程 (s)</th><th>帧数</th></tr></thead><tbody>'
             + ''.join(trs) + '</tbody></table>')

    h1 = max(240, len(fl) * 25 + 46)
    html = (TEMPLATE
            .replace('__TITLE__', '%s · 上升段 / 下降段时长统计' % os.path.basename(os.path.abspath(args.dir)))
            .replace('__SUBTITLE__', '按飞行状态机切换时刻计算：上升段 = 进入 ASCENT→进入 DESCENT，'
                                     '下降段 = 进入 DESCENT→进入 LANDED')
            .replace('__CHIPS__', chips)
            .replace('__STATS__', stats_html)
            .replace('__TABLE__', table)
            .replace('__H1__', str(h1))
            .replace('__ROWS__', json.dumps(fl, ensure_ascii=False))
            .replace('__CHARTJS__', open(CHARTJS_CANDIDATES[0], encoding='utf-8').read()
                     if os.path.exists(CHARTJS_CANDIDATES[0]) else ''))

    out = args.out or os.path.join(args.dir, 'shot_durations.html')
    open(out, 'w', encoding='utf-8', newline='').write(html)

    print('written:', out)
    print('%-6s %6s %6s %6s' % ('发次', '上升', '下降', '全程'))
    for r in fl:
        print('%-6s %6s %6s %6s %s' % (
            r['id'],
            '%.2f' % r['up'] if r['up'] is not None else '--',
            '%.2f' % r['dn'] if r['dn'] is not None else '--',
            '%.2f' % r['total'] if r['total'] is not None else '--',
            '*' if r['trunc'] else ''))
    for k, s in (('上升段', su), ('下降段', sd), ('全程', stt)):
        print('%s: 均值 %.3f 中位 %.3f 范围 %.2f-%.2f σ %.3f n=%d'
              % (k, s['mean'], s['med'], s['min'], s['max'], s['sd'], s['n']))


if __name__ == '__main__':
    main()
