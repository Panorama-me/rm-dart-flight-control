# -*- coding: utf-8 -*-
"""把 px 像素误差 / 机体 yaw 角速率 / 视线角速率画成共享时间轴的曲线图。

用法：
    python tools/plot_px_yaw_los.py <csv或目录> [--shot 00003] [--out 路径]

输出单文件 HTML（Chart.js 内联，离线可看），四联图：
  1. vis_x_px        视觉 x 像素误差
  2. gz_dps          机体 yaw 角速率
  3. vis_rate_dps    相机平面惯性视线角速率
  4. gz 与 vis_rate  同单位叠加对比

数据处理约定：
  * 时间轴归零到文件首帧，横轴为相对时间。
  * 无视觉帧（flags bit1 = 0）不画成 0，而是断线。
  * LANDED 之后视觉值是被冻结保持的旧值，同样按断线处理。
  * 纵轴默认自适应（裁掉末尾极少数落地翻滚尖峰），可一键切全量程。
"""
import argparse
import csv
import glob
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
CHARTJS_CANDIDATES = [
    os.path.join(HERE, 'chart.umd.js'),
    os.path.join(HERE, '..', 'docs', 'chart.umd.js'),
    '/tmp/chart.umd.js',
]

STATE_NAMES = {
    0: '就绪', 1: 'IMU就绪', 2: '舵机就绪', 3: '已起飞', 4: '上升段',
    5: '下降段', 6: '视觉错误', 7: '调试', 8: '已落地',
}
STATE_LANDED = 8


def load(path):
    rows = list(csv.DictReader(open(path, encoding='utf-8', errors='replace')))
    if not rows:
        raise SystemExit('空文件: %s' % path)
    t0 = int(rows[0]['t_ms'])
    d = {'t': [], 'px': [], 'gz': [], 'rate': [], 'ok': [], 'events': []}
    prev_state = None
    for r in rows:
        state = int(r.get('state', '0'))
        ok = bool(int(r.get('flags', '0')) & 0x02) and state != STATE_LANDED
        t = (int(r['t_ms']) - t0) / 1000.0
        if state != prev_state:
            d['events'].append([round(t, 3), STATE_NAMES.get(state, 'S%d' % state)])
            prev_state = state
        d['t'].append(t)
        d['ok'].append(ok)
        d['gz'].append(float(r['gz_dps']))
        d['px'].append(float(r['vis_x_px']) if ok else None)
        d['rate'].append(float(r['vis_rate_dps']) if ok else None)
    return d


def stats(d):
    px = [v for v in d['px'] if v is not None]
    rt = [v for v in d['rate'] if v is not None]
    gz = d['gz']
    rms = lambda a: (sum(v * v for v in a) / len(a)) ** 0.5 if a else float('nan')
    mx = lambda a: max((abs(v) for v in a), default=float('nan'))
    return {
        'n': len(d['t']), 'n_ok': len(px), 'dur': d['t'][-1],
        'px_rms': rms(px), 'px_max': mx(px),
        'gz_rms': rms(gz), 'gz_max': mx(gz),
        'rt_rms': rms(rt), 'rt_max': mx(rt),
    }


TEMPLATE = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<title>__TITLE__</title>
<style>
  :root{
    --bg:#0d1117; --panel:#151b23; --border:#232b36;
    --text:#e6edf3; --muted:#8b949e; --grid:#1e2733;
  }
  *{box-sizing:border-box}
  body{margin:0;padding:22px 26px 34px;background:var(--bg);color:var(--text);
       font:14px/1.6 system-ui,"Microsoft YaHei","Segoe UI",sans-serif;}
  h1{font-size:19px;margin:0 0 4px;font-weight:600;letter-spacing:.2px}
  .sub{color:var(--muted);font-size:12.5px;margin-bottom:14px}
  .chips{display:flex;flex-wrap:wrap;gap:8px;margin-bottom:16px;align-items:center}
  .chip{background:var(--panel);border:1px solid var(--border);border-radius:999px;
        padding:3px 11px;font-size:12px;color:var(--muted)}
  .chip b{color:var(--text);font-weight:600}
  button{background:var(--panel);border:1px solid var(--border);border-radius:8px;
         color:var(--text);font:12px system-ui,"Microsoft YaHei";padding:4px 11px;cursor:pointer}
  button:hover{border-color:#3d4a5c}
  .stats{display:grid;grid-template-columns:repeat(auto-fit,minmax(132px,1fr));
         gap:10px;margin-bottom:20px}
  .stat{background:var(--panel);border:1px solid var(--border);border-radius:10px;padding:10px 13px}
  .stat .k{font-size:11.5px;color:var(--muted);letter-spacing:.3px}
  .stat .v{font-size:17px;font-weight:600;margin-top:2px;font-variant-numeric:tabular-nums}
  .stat .u{font-size:11px;color:var(--muted);font-weight:400;margin-left:2px}
  .card{background:var(--panel);border:1px solid var(--border);border-radius:12px;
        padding:12px 14px 8px;margin-bottom:14px}
  .card h2{font-size:13px;margin:0 0 2px;font-weight:600;display:flex;align-items:center;gap:7px}
  .dot{width:8px;height:8px;border-radius:50%;display:inline-block}
  .card .hint{font-size:11.5px;color:var(--muted);margin:0 0 6px 15px}
  .wrap{position:relative;height:172px}
  .wrap.tall{height:200px}
  footer{color:var(--muted);font-size:11.5px;margin-top:16px;border-top:1px solid var(--border);padding-top:10px}
</style>
</head>
<body>
<h1>__TITLE__</h1>
<div class="sub">__SUBTITLE__</div>
<div class="chips">__CHIPS__<button id="ymode">纵轴：自适应</button></div>
<div class="stats">__STATS__</div>
__CARDS__
<footer>横轴为相对内录时间 t（s），四图共用时间轴，鼠标悬停有同步十字线。
无视觉帧与落地后冻结的视觉值均不绘制，曲线在此断开；虚线为飞行状态切换点。</footer>
<script>__CHARTJS__</script>
<script>
const D = __DATA__;
const EV = __EVENTS__;
const GRID='#1e2733', TICK='#8b949e';
const base = (yTitle, yColor) => ({
  responsive:true, maintainAspectRatio:false, animation:false,
  interaction:{mode:'index', intersect:false},
  elements:{point:{radius:0, hoverRadius:3}, line:{borderWidth:1.4, tension:0}},
  plugins:{
    legend:{display:false},
    tooltip:{
      backgroundColor:'rgba(13,17,23,.94)', borderColor:'#30363d', borderWidth:1,
      titleColor:'#e6edf3', bodyColor:'#c9d5e3', padding:8, displayColors:true,
      callbacks:{ title: it => 't = ' + it[0].parsed.x.toFixed(2) + ' s' }
    }
  },
  scales:{
    x:{type:'linear', min:D.t[0], max:D.t[D.t.length-1],
       grid:{color:GRID, drawTicks:false}, border:{color:'#2c3644'},
       ticks:{color:TICK, maxTicksLimit:12, font:{size:10.5}, callback:v=>v.toFixed(2)}},
    y:{grid:{color:GRID, drawTicks:false}, border:{display:false},
       ticks:{color:yColor||TICK, font:{size:10.5}, maxTicksLimit:6},
       title:{display:true, text:yTitle, color:yColor||TICK, font:{size:11}}}
  }
});

/* 飞行状态切换竖线 */
const StateMarks = {
  id:'stateMarks',
  afterDatasetsDraw(chart){
    if(!chart.__events || !chart.__events.length) return;
    const {ctx, chartArea:{top,bottom,left,right}} = chart;
    chart.__events.forEach(e=>{
      const x = chart.scales.x.getPixelForValue(e[0]);
      if(!isFinite(x) || x < left || x > right) return;
      ctx.save();
      ctx.setLineDash([3,3]);
      ctx.beginPath(); ctx.moveTo(x, top); ctx.lineTo(x, bottom);
      ctx.lineWidth = 1; ctx.strokeStyle = 'rgba(148,163,184,.42)'; ctx.stroke();
      ctx.setLineDash([]);
      ctx.fillStyle = 'rgba(160,175,195,.95)';
      ctx.font = '10px system-ui,"Microsoft YaHei"';
      ctx.textAlign = 'left'; ctx.textBaseline = 'top';
      ctx.fillText(e[1], x + 3, top + 1);
      ctx.restore();
    });
  }
};

/* 跨图同步十字线 */
const Crosshair = {
  id:'crosshair',
  afterDatasetsDraw(chart){
    const v = chart.__cross;
    if(v == null) return;
    const x = chart.scales.x.getPixelForValue(v);
    if(!isFinite(x)) return;
    const {ctx, chartArea:{top,bottom}} = chart;
    ctx.save();
    ctx.beginPath(); ctx.moveTo(x, top); ctx.lineTo(x, bottom);
    ctx.lineWidth = 1; ctx.strokeStyle = 'rgba(230,237,243,.32)'; ctx.stroke();
    ctx.restore();
  }
};
Chart.register(StateMarks, Crosshair);

function absSorted(datasets){
  const a = [];
  datasets.forEach(d => d.data.forEach(v => { if(v != null) a.push(Math.abs(v)); }));
  return a.sort((x,y)=>x-y);
}
function mk(id, datasets, yTitle, yColor){
  const s = absSorted(datasets);
  const full = s.length ? s[s.length-1] : 1;
  const idx = Math.max(0, Math.min(s.length-1, s.length-4));
  const rob = s.length ? Math.min(full, (s[idx] || full) * 1.15) : 1;
  const c = new Chart(document.getElementById(id), {
    type:'line',
    data:{ labels:D.t, datasets:datasets },
    options: base(yTitle, yColor)
  });
  c.__rob = rob; c.__full = full * 1.02; c.__events = EV;
  c.options.scales.y.min = -rob; c.options.scales.y.max = rob;
  c.update('none');
  return c;
}
const ds = (label, arr, color) => ({
  label, data:arr, borderColor:color, backgroundColor:color,
  spanGaps:false, borderWidth:1.4, pointRadius:0, tension:0, clip:0
});

const charts = [
  mk('c1', [ds('vis_x_px', D.px, '#38bdf8')], 'px', '#38bdf8'),
  mk('c2', [ds('gz', D.gz, '#fbbf24')], '°/s', '#fbbf24'),
  mk('c3', [ds('vis_rate', D.rate, '#a78bfa')], '°/s', '#a78bfa'),
  mk('c4', [ds('gz', D.gz, '#fbbf24'), ds('vis_rate', D.rate, '#a78bfa')], '°/s', null)
];

/* 自适应 / 全量程切换 */
let mode = 'rob';
document.getElementById('ymode').addEventListener('click', () => {
  mode = (mode === 'rob') ? 'full' : 'rob';
  charts.forEach(c => {
    const m = (mode === 'full') ? c.__full : c.__rob;
    c.options.scales.y.min = -m; c.options.scales.y.max = m;
    c.update('none');
  });
  document.getElementById('ymode').textContent = (mode === 'full') ? '纵轴：全量程' : '纵轴：自适应';
});

/* 同步：hover 时四图同时画竖线 */
let raf = 0;
function sync(v){
  charts.forEach(c => { c.__cross = v; });
  if(!raf) raf = requestAnimationFrame(()=>{ raf = 0; charts.forEach(c=>c.draw()); });
}
charts.forEach(c => {
  c.canvas.addEventListener('mousemove', ev => {
    const r = c.canvas.getBoundingClientRect();
    const val = c.scales.x.getValueForPixel(ev.clientX - r.left);
    if(val != null) sync(val);
  });
  c.canvas.addEventListener('mouseleave', ()=> sync(null));
});
</script>
</body>
</html>
"""


def chartjs():
    for p in CHARTJS_CANDIDATES:
        if os.path.exists(p):
            return open(p, encoding='utf-8').read()
    return ''


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('path', help='CSV 文件或包含 telem_*.csv 的目录')
    ap.add_argument('--shot', default=None, help='目录模式下指定编号，如 00003')
    ap.add_argument('--out', default=None)
    args = ap.parse_args()

    if os.path.isdir(args.path):
        files = sorted(glob.glob(os.path.join(args.path, 'telem_*.csv')))
        if not files:
            raise SystemExit('目录下没有 telem_*.csv')
        if args.shot:
            files = [f for f in files if args.shot in os.path.basename(f)]
            if not files:
                raise SystemExit('没有匹配 --shot %s 的文件' % args.shot)
        path = files[0]
    else:
        path = args.path

    d = load(path)
    s = stats(d)
    name = os.path.basename(path)

    cards = [
        ('c1', '像素误差 vis_x_px', '#38bdf8', '视觉目标在图像 x 方向的像素偏差', ''),
        ('c2', '机体 yaw 角速率 gz_dps', '#fbbf24',
         '陀螺 z 轴（机体 yaw 轴）角速率，PN 中与机体轴视线角速率相减', ''),
        ('c3', '视线角速率 vis_rate_dps', '#a78bfa', '相机平面内的惯性视线角速率，PN 制导的输入量', ''),
        ('c4', 'gz 与 vis_rate 叠加（同为 °/s）', '#8b949e',
         '两条曲线同形同相说明视线角速率主要来自机体转动；分离则来自目标运动', ' tall'),
    ]
    card_html = []
    for cid, title, color, hint, tall in cards:
        card_html.append(
            '<div class="card"><h2><span class="dot" style="background:%s"></span>%s</h2>'
            '<p class="hint">%s</p><div class="wrap%s"><canvas id="%s"></canvas></div></div>'
            % (color, title, hint, tall, cid))

    chip = lambda k, v: '<span class="chip">%s <b>%s</b></span>' % (k, v)
    segs = ' → '.join('%s@%.2fs' % (n, t) for t, n in d['events'])
    chips = ''.join([
        chip('文件', name),
        chip('时长', '%.2f s' % s['dur']),
        chip('帧数', '%d' % s['n']),
        chip('有效视觉', '%d 帧' % s['n_ok']),
        chip('状态', segs),
    ])

    def st(k, v, u):
        return ('<div class="stat"><div class="k">%s</div>'
                '<div class="v">%s<span class="u">%s</span></div></div>' % (k, v, u))

    stat_html = ''.join([
        st('px 最大值', '%.0f' % s['px_max'], 'px'),
        st('px RMS', '%.1f' % s['px_rms'], 'px'),
        st('gz 最大值', '%.1f' % s['gz_max'], '°/s'),
        st('gz RMS', '%.2f' % s['gz_rms'], '°/s'),
        st('视线角速率峰值', '%.1f' % s['rt_max'], '°/s'),
        st('视线角速率 RMS', '%.1f' % s['rt_rms'], '°/s'),
    ])

    html = (TEMPLATE
            .replace('__TITLE__', '内录 · %s' % name)
            .replace('__SUBTITLE__', 'px 像素误差 / 机体 yaw 角速率 / 视线角速率')
            .replace('__CHIPS__', chips)
            .replace('__STATS__', stat_html)
            .replace('__CARDS__', '\n'.join(card_html))
            .replace('__EVENTS__', json.dumps(d['events'], ensure_ascii=False))
            .replace('__DATA__', json.dumps(
                {'t': [round(v, 3) for v in d['t']], 'px': d['px'],
                 'gz': d['gz'], 'rate': d['rate']}, separators=(',', ':')))
            .replace('__CHARTJS__', chartjs()))

    out = args.out or os.path.join(os.path.dirname(path), 'px_yaw_los_%s.html'
                                   % name.replace('telem_', '').replace('.csv', ''))
    open(out, 'w', encoding='utf-8', newline='').write(html)
    print('written:', out)
    print('  frames=%d ok=%d dur=%.2fs px_max=%.0f gz_max=%.1f rate_max=%.1f'
          % (s['n'], s['n_ok'], s['dur'], s['px_max'], s['gz_max'], s['rt_max']))
    print('  states:', segs)


if __name__ == '__main__':
    main()
