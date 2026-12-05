# -*- coding: utf-8 -*-
"""台架测试：机体偏航角速率 gz 与视线角速率 vis_rate 的对照图。

用法：
    python tools/plot_bench_rate.py "D:/.../内录/测试" 1 3
    python tools/plot_bench_rate.py "D:/.../内录/测试" --out xxx.html

输出与每个测试两张图（同一时间轴、各自量程），鼠标悬停四图同步竖线。
"""
import argparse
import csv
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
CHARTJS_CANDIDATES = [
    os.path.join(HERE, 'chart.umd.js'),
    os.path.join(HERE, '..', 'docs', 'chart.umd.js'),
]


def load(path):
    rows = list(csv.DictReader(open(path, encoding='utf-8', errors='replace')))
    if not rows:
        return None
    t0 = int(rows[0]['t_ms'])
    t, gz, om, px = [], [], [], []
    for r in rows:
        ok = bool(int(r.get('flags', '0')) & 0x02)
        t.append(round((int(r['t_ms']) - t0) / 1000.0, 3))
        gz.append(round(float(r['gz_dps']), 1))
        om.append(round(float(r['vis_rate_dps']), 1) if ok else None)
        px.append(int(float(r['vis_x_px'])) if ok else None)

    # 记录中断（掉帧/暂停）处插入空点，否则曲线会把相隔几秒的两点直接连成一条斜线
    t2, g2, o2, p2 = [], [], [], []
    for i in range(len(t)):
        if t2 and t[i] - t2[-1] > 0.1:
            t2.append(round(t2[-1] + 0.001, 3))
            g2.append(None)
            o2.append(None)
            p2.append(None)
        t2.append(t[i]); g2.append(gz[i]); o2.append(om[i]); p2.append(px[i])
    t, gz, om, px = t2, g2, o2, p2

    # 冻结帧：目标已在画面边缘/丢失，固件仍置 valid，om 与 px 连续 >=3 帧一模一样
    frozen = [False] * len(t)
    frozen_segs = []
    run = []
    def close(run):
        if len(run) >= 3:
            for k in run:
                frozen[k] = True
            if t[run[-1]] - t[run[0]] >= 0.25:
                frozen_segs.append([t[run[0]], t[run[-1]]])
    for i in range(len(t)):
        if om[i] is None or px[i] is None:
            close(run); run = []
            continue
        if run and (om[i] != om[run[-1]] or px[i] != px[run[-1]] or t[i] - t[run[-1]] > 0.1):
            close(run); run = []
        run.append(i)
    close(run)

    n_frozen = sum(1 for v in frozen if v)
    n_valid = sum(1 for v in om if v is not None)
    live = [om[i] for i in range(len(t)) if om[i] is not None and not frozen[i]]

    valid = [(x, y) for x, y, fz in zip(gz, om, frozen) if y is not None and not fz]
    rms = lambda a: (sum(v * v for v in a) / len(a)) ** 0.5 if a else 0.0
    corr = 0.0
    if len(valid) > 8:
        xs = [p[0] for p in valid]
        ys = [p[1] for p in valid]
        mx, my = sum(xs) / len(xs), sum(ys) / len(ys)
        vx = sum((v - mx) ** 2 for v in xs)
        vy = sum((v - my) ** 2 for v in ys)
        if vx > 1e-6 and vy > 1e-6:
            corr = sum((a - mx) * (b - my) for a, b in valid) / (vx * vy) ** 0.5

    return dict(
        name=os.path.splitext(os.path.basename(path))[0].split('_')[-1],
        t=t, gz=gz, om=om, frozen=frozen_segs,
        st=dict(
            dur=t[-1], n=len(t), n_ok=n_valid, n_frozen=n_frozen,
            gz_pk=round(max(abs(v) for v in gz if v is not None), 1),
            gz_rms=round(rms([v for v in gz if v is not None]), 1),
            om_pk=round(max(abs(v) for v in live), 1) if live else 0.0,
            om_rms=round(rms(live), 1),
            corr=round(corr, 2),
        ),
    )


TEMPLATE = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<title>台架 · gz 与视线角速率</title>
<style>
  :root{
    --bg:#fff; --soft:#F7F7F5; --border:rgba(0,0,0,.14); --text:#2C2C2A;
    --muted:#6B6A66; --grid:rgba(0,0,0,.055); --gz:#D9822B; --om:#6D5BD0;
  }
  *{box-sizing:border-box}
  body{margin:0;padding:20px 24px 34px;background:var(--bg);color:var(--text);
       font:13.5px/1.6 -apple-system,"Segoe UI","Microsoft YaHei",sans-serif}
  h1{font-size:16px;font-weight:500;margin:0 0 5px}
  .sub{font-size:12px;color:var(--muted);margin:0 0 16px;line-height:1.75}
  h2{font-size:13.5px;font-weight:500;margin:22px 0 8px;display:flex;align-items:center;gap:8px}
  .chips{display:flex;gap:8px;flex-wrap:wrap;margin:0 0 8px}
  .chip{background:var(--soft);border-radius:999px;padding:3px 10px;font-size:11.5px;color:var(--muted)}
  .chip b{color:var(--text);font-weight:600;font-variant-numeric:tabular-nums}
  .card{border:0.5px solid var(--border);border-radius:12px;padding:10px 14px 6px;margin-bottom:10px}
  .card h3{font-size:12.5px;font-weight:500;margin:0 0 2px;display:flex;align-items:center;gap:7px}
  .dot{width:8px;height:8px;border-radius:50%;display:inline-block}
  .hint{font-size:11px;color:var(--muted);margin:0 0 4px 15px}
  .wrap{position:relative;height:160px}
  footer{font-size:11px;color:#8A8985;margin-top:16px;border-top:0.5px solid var(--border);padding-top:9px}
</style>
</head>
<body>
<h1>台架测试 · 机体 gz 与视线角速率</h1>
<p class="sub">数据目录 <b>__DIR__</b>。每个测试两组图共用时间轴、各自量程：gz 摆动幅度比 ω 大一个量级，
放在同一根轴上会把 ω 压平。浅紫带 = 视觉有效帧，灰带 = 冻结超过 0.25 s 的段（目标出画面；所有冻结帧都不计入统计）。<br>
横轴 0 点 = 该文件首帧。悬停任意一张图，四张图同步竖线。</p>
__SECTIONS__
<footer>gz 是陀螺直接测量；ω 是相机 + 加速度计/陀螺融合后的惯性视线角速率。
台架静止靶下理论上 ω 应≈0，它偏离 0 的部分就是滤波残差与滚转泄漏。</footer>
<script>__CHARTJS__</script>
<script>
const DATA = __DATA__;
const css = getComputedStyle(document.documentElement);
const C = {gz: css.getPropertyValue('--gz').trim(), om: css.getPropertyValue('--om').trim()};
const GRID = css.getPropertyValue('--grid').trim(), TICK = '#8B8A86';

const FrozenBand = {
  id:'frozenBand',
  beforeDatasetsDraw(chart){
    const segs = chart.__frozen;
    if(!segs || !segs.length) return;
    const {ctx, chartArea:{top,bottom,left,right}} = chart;
    ctx.save();
    ctx.fillStyle = 'rgba(120,120,120,.17)';
    segs.forEach(s => {
      const x0 = Math.max(left, chart.scales.x.getPixelForValue(s[0]));
      const x1 = Math.min(right, chart.scales.x.getPixelForValue(s[1]));
      if(x1 > x0) ctx.fillRect(x0, top, x1 - x0, bottom - top);
    });
    ctx.restore();
  }
};
Chart.register(FrozenBand);

const Crosshair = {
  id:'crosshair',
  afterDatasetsDraw(chart){
    const v = chart.__cross;
    if(v == null) return;
    const x = chart.scales.x.getPixelForValue(v);
    if(!isFinite(x)) return;
    const {ctx, chartArea:{top,bottom,left,right}} = chart;
    if(x < left || x > right) return;
    ctx.save();
    ctx.beginPath(); ctx.moveTo(x, top); ctx.lineTo(x, bottom);
    ctx.lineWidth = 1; ctx.strokeStyle = 'rgba(44,44,42,.30)'; ctx.stroke();
    ctx.restore();
  }
};
const ValidBand = {
  id:'validBand',
  beforeDatasetsDraw(chart){
    const segs = chart.__segs;
    if(!segs) return;
    const {ctx, chartArea:{top,bottom,left,right}} = chart;
    ctx.save();
    ctx.fillStyle = 'rgba(109,91,208,.06)';
    segs.forEach(s => {
      const x0 = Math.max(left, chart.scales.x.getPixelForValue(s[0]));
      const x1 = Math.min(right, chart.scales.x.getPixelForValue(s[1]));
      if(x1 > x0) ctx.fillRect(x0, top, x1 - x0, bottom - top);
    });
    ctx.restore();
  }
};
Chart.register(Crosshair, ValidBand);

const charts = [];
function mk(canvas, t, arr, color, yTitle, segs, tmin, tmax, frozen){
  let m = 0;
  arr.forEach(v => { if(v !== null) m = Math.max(m, Math.abs(v)); });
  m = Math.max(m * 1.12, 2);
  const c = new Chart(canvas, {
    type:'line',
    data:{datasets:[{
      data: arr.map((v, i) => ({x: t[i], y: v})),
      borderColor: color, backgroundColor: color, borderWidth: 1.4,
      pointRadius: 0, spanGaps: false, tension: 0
    }]},
    options:{
      responsive:true, maintainAspectRatio:false, animation:false,
      interaction:{mode:'nearest', intersect:false, axis:'x'},
      layout:{padding:{left:2, right:6, top:2}},
      plugins:{
        legend:{display:false},
        tooltip:{
          backgroundColor:'rgba(255,255,255,.97)', borderColor:'rgba(0,0,0,.16)', borderWidth:1,
          titleColor:'#2C2C2A', bodyColor:'#4A4945', padding:8,
          callbacks:{
            title: it => 't = ' + it[0].parsed.x.toFixed(2) + ' s',
            label: it => yTitle + ' ' + it.parsed.y.toFixed(1)
          }
        }
      },
      scales:{
        x:{type:'linear', min:tmin, max:tmax, grid:{color:GRID, drawTicks:false},
           border:{color:'rgba(0,0,0,.18)'},
           ticks:{color:TICK, font:{size:10}, maxTicksLimit:12, padding:2,
                  callback:(v,i) => i === 0 ? '' : v.toFixed(1)}},
        y:{min:-m, max:m, grid:{color:GRID, drawTicks:false}, border:{display:false},
           ticks:{color:color, font:{size:10}, maxTicksLimit:5, padding:4,
                  callback:v => Math.abs(v) >= 100 ? v.toFixed(0) : v.toFixed(0)}}
      }
    }
  });
  c.__segs = segs;
  c.__frozen = frozen || [];
  charts.push(c);
  return c;
}

DATA.files.forEach((f, i) => {
  const segs = f.segs || [];
  const tmax = f.t[f.t.length - 1];
  mk(document.getElementById('gz_' + i), f.t, f.gz, C.gz, 'gz °/s', segs, 0, tmax, []);
  mk(document.getElementById('om_' + i), f.t, f.om, C.om, 'ω °/s', segs, 0, tmax, f.frozen);
});

let raf = 0;
function sync(v){
  charts.forEach(c => { c.__cross = v; });
  if(!raf) raf = requestAnimationFrame(() => { raf = 0; charts.forEach(c => c.draw()); });
}
charts.forEach(c => {
  c.canvas.addEventListener('mousemove', ev => {
    const r = c.canvas.getBoundingClientRect();
    const v = c.scales.x.getValueForPixel(ev.clientX - r.left);
    if(v != null) sync(v);
  });
  c.canvas.addEventListener('mouseleave', () => sync(null));
});
</script>
</body>
</html>
"""


def chartjs():
    for p in CHARTJS_CANDIDATES:
        if os.path.exists(p):
            return open(p, encoding='utf-8').read()
    raise SystemExit('找不到 chart.umd.js')


def segs_of(om, t, gap=0.25):
    segs, start, prev = [], None, None
    for i, v in enumerate(om):
        if v is None:
            if start is not None:
                segs.append([t[start], t[prev]])
                start = None
            continue
        if start is None:
            start = i
        elif t[i] - t[prev] > gap:
            segs.append([t[start], t[prev]])
            start = i
        prev = i
    if start is not None:
        segs.append([t[start], t[prev]])
    return segs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dir')
    ap.add_argument('nums', nargs='*', default=['1', '3'])
    ap.add_argument('--out', default='')
    args = ap.parse_args()

    files = []
    for n in args.nums:
        # 卡上偶尔把 CSV 存成 rec_XXXXX.csv、把录像存成 telem_XXXXX.mjpeg，两种都认
        cand = [os.path.join(args.dir, '%s_%05d.csv' % (pre, int(n)))
                for pre in ('telem', 'rec')]
        p = next((c for c in cand if os.path.exists(c)), None)
        if p is None:
            raise SystemExit('找不到 %s' % ' / '.join(cand))
        f = load(p)
        if f:
            f['segs'] = segs_of(f['om'], f['t'])
            files.append(f)
    if not files:
        raise SystemExit('没有可用数据')

    sections = []
    for i, f in enumerate(files):
        k = f['st']
        sections.append(
            '<h2>测试 %s</h2>'
            '<div class="chips">'
            '<span class="chip">时长 <b>%.1f s</b></span>'
            '<span class="chip">帧数 <b>%d</b></span>'
            '<span class="chip">视觉有效 <b>%d</b></span>'
            '<span class="chip">冻结 <b>%d 帧（%.0f%%）</b></span>'
            '<span class="chip">|gz|峰 <b>%.0f</b></span>'
            '<span class="chip">gz RMS <b>%.0f</b></span>'
            '<span class="chip">|ω|峰（非冻结） <b>%.0f</b></span>'
            '<span class="chip">ω RMS <b>%.1f</b></span>'
            '<span class="chip">corr(gz,ω) <b>%+.2f</b></span>'
            '</div>'
            '<div class="card"><h3><span class="dot" style="background:var(--gz)"></span>'
            '机体偏航角速率 gz</h3><p class="hint">陀螺 z 轴直测，°/s</p>'
            '<div class="wrap"><canvas id="gz_%d"></canvas></div></div>'
            '<div class="card"><h3><span class="dot" style="background:var(--om)"></span>'
            '视线角速率 ω（vis_rate_dps）</h3><p class="hint">惯性系估计值，°/s；灰带为冻结段，已剔除出统计</p>'
            '<div class="wrap"><canvas id="om_%d"></canvas></div></div>' % (
                f['name'], k['dur'], k['n'], k['n_ok'],
                k['n_frozen'], 100.0 * k['n_frozen'] / max(1, k['n_ok']),
                k['gz_pk'], k['gz_rms'], k['om_pk'], k['om_rms'], k['corr'], i, i))

    data = dict(files=files)
    html = (TEMPLATE
            .replace('__DIR__', os.path.basename(os.path.normpath(args.dir)))
            .replace('__SECTIONS__', '\n'.join(sections))
            .replace('__DATA__', json.dumps(data, ensure_ascii=False, separators=(',', ':')))
            .replace('__CHARTJS__', chartjs()))
    out = args.out or os.path.join(args.dir, 'bench_rate_%s.html' % '_'.join(args.nums))
    open(out, 'w', encoding='utf-8', newline='').write(html)

    for f in files:
        k = f['st']
        print('%s  时长 %.1fs  帧 %d  有效 %d  |gz|峰 %.0f  gz RMS %.0f  |ω|峰 %.0f  ω RMS %.1f  corr %+0.2f'
              % (f['name'], k['dur'], k['n'], k['n_ok'], k['gz_pk'], k['gz_rms'],
                 k['om_pk'], k['om_rms'], k['corr']))
    print('已生成 %s' % out)


if __name__ == '__main__':
    main()
