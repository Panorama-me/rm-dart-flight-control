# -*- coding: utf-8 -*-
"""出射三轴偏转图：以「起飞检测那一帧」(state 3 首帧) 为 0 点，
   把每发的 yaw / pitch / roll 相对该帧的变化画出来，所有发叠在一张图上。

用法：
    python tools/plot_launch_attitude.py "D:/.../内录/11.21" [--out xxx.html]
"""
import argparse
import csv
import glob
import json
import os
import statistics as st

GRID_MS = 20          # 重采样步长
T_MIN, T_MAX = -200, 1500   # 相对起飞检测的时间窗（毫秒）

COL = {'yaw': '#378ADD', 'pitch': '#1D9E75', 'roll': '#D85A30'}


def unwrap(vals):
    out, off, prev = [], 0.0, None
    for v in vals:
        if prev is not None:
            d = v - prev
            if d > 180.0:
                off -= 360.0
            elif d < -180.0:
                off += 360.0
        prev = v
        out.append(v + off)
    return out


def load(path):
    rows = list(csv.DictReader(open(path, encoding='utf-8', errors='replace')))
    if not rows:
        return None
    st3 = [i for i, r in enumerate(rows) if int(r['state']) == 3]
    st4 = [i for i, r in enumerate(rows) if int(r['state']) == 4]
    if not st3 or not st4:
        return None
    i0 = st3[0]                      # 起飞检测那一帧
    t0 = int(rows[i0]['t_ms'])
    t = [(int(r['t_ms']) - t0) / 1000.0 for r in rows]
    yaw = unwrap([float(r['yaw_deg']) for r in rows])
    pit = [float(r['pitch_deg']) for r in rows]
    rol = unwrap([float(r['roll_deg']) for r in rows])
    # 起飞瞬间的姿态作为基准
    base = {'yaw': yaw[i0], 'pitch': pit[i0], 'roll': rol[i0]}
    # 上升段结束（最后一帧 state 4）
    i1 = st4[-1]
    t_asc = t[i1]
    return dict(
        name=os.path.basename(path)[6:-4],
        t=t, base=base, t_asc=t_asc,
        dyaw=[v - base['yaw'] for v in yaw],
        dpit=[v - base['pitch'] for v in pit],
        drol=[v - base['roll'] for v in rol],
        n=len(rows),
    )


def interp(t, v, x):
    if x <= t[0]:
        return v[0]
    if x >= t[-1]:
        return v[-1]
    lo, hi = 0, len(t) - 1
    while hi - lo > 1:
        m = (lo + hi) // 2
        if t[m] <= x:
            lo = m
        else:
            hi = m
    dt = t[hi] - t[lo]
    return v[lo] if dt <= 0 else v[lo] + (x - t[lo]) / dt * (v[hi] - v[lo])


def resample(shot, key, grid):
    return [round(interp(shot['t'], shot[key], g / 1000.0), 2) for g in grid]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dir')
    ap.add_argument('--out', default='')
    args = ap.parse_args()

    shots = []
    for p in sorted(glob.glob(os.path.join(args.dir, 'telem_*.csv'))):
        s = load(p)
        if s and s['t'][-1] > 1.0:
            shots.append(s)
    if not shots:
        raise SystemExit('没有可用的 telem_*.csv')
    print('%d 发' % len(shots))

    grid = list(range(T_MIN, T_MAX + 1, GRID_MS))
    series = {'yaw': [], 'pitch': [], 'roll': []}
    for s in shots:
        for k, key in (('yaw', 'dyaw'), ('pitch', 'dpit'), ('roll', 'drol')):
            series[k].append(resample(s, key, grid))

    med = {}
    for k in series:
        med[k] = [round(st.median([row[i] for row in series[k]]), 2)
                  for i in range(len(grid))]

    # 逐发汇总（取上升段结束时的偏转）
    table = []
    for s in shots:
        i = len(s['t']) - 1
        for j, tv in enumerate(s['t']):
            if tv >= s['t_asc']:
                i = j
                break
        table.append(dict(
            name=s['name'],
            yaw0=s['base']['yaw'], pitch0=s['base']['pitch'], roll0=s['base']['roll'],
            dy=s['dyaw'][i], dp=s['dpit'][i], dr=s['drol'][i],
            pky=max(abs(v) for v in s['dyaw'][:i + 1]),
            pkp=max(abs(v) for v in s['dpit'][:i + 1]),
            pkr=max(abs(v) for v in s['drol'][:i + 1]),
            tasc=s['t_asc'],
        ))

    def stat(key):
        v = [r[key] for r in table]
        return dict(mean=st.mean(v), sd=st.pstdev(v), lo=min(v), hi=max(v))

    print()
    print('%-6s %8s %8s %8s | %8s %8s %8s | %8s' %
          ('shot', 'yaw0', 'pitch0', 'roll0', 'Δyaw', 'Δpitch', 'Δroll', '上升段s'))
    for r in table:
        print('%-6s %8.2f %8.2f %8.2f | %+8.2f %+8.2f %+8.2f | %8.2f' %
              (r['name'], r['yaw0'], r['pitch0'], r['roll0'],
               r['dy'], r['dp'], r['dr'], r['tasc']))
    print()
    for k, lab in (('dy', 'Δyaw'), ('dp', 'Δpitch'), ('dr', 'Δroll')):
        s = stat(k)
        print('%-8s 均值 %+7.2f  标准差 %6.2f  范围 %+7.2f ~ %+7.2f' %
              (lab, s['mean'], s['sd'], s['lo'], s['hi']))
    for k, lab in (('pky', '|Δyaw|峰'), ('pkp', '|Δpitch|峰'), ('pkr', '|Δroll|峰')):
        v = [r[k] for r in table]
        print('%-8s 中位 %7.2f  最大 %7.2f' % (lab, st.median(v), max(v)))

    # 出射后 0.35 s 内的最大偏转（三轴对比用）
    kick = []
    for s in shots:
        def peak(key, win=0.35):
            v = [abs(x) for t, x in zip(s['t'], s[key]) if 0.0 <= t <= win]
            return round(max(v), 2) if v else 0.0
        kick.append(dict(name=s['name'], yaw=peak('dyaw'),
                         pitch=peak('dpit'), roll=peak('drol')))

    data = dict(grid=grid, series=series, med=med, table=table, kick=kick,
                n=len(shots), dir=os.path.basename(args.dir.rstrip('/\\')))
    out = args.out or os.path.join(args.dir, 'launch_attitude.html')
    html = TEMPLATE.replace('__DATA__', json.dumps(data, ensure_ascii=False))
    open(out, 'w', encoding='utf-8', newline='').write(html)
    print('\n已生成 %s' % out)


TEMPLATE = """<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<title>出射三轴偏转</title>
<script src="https://cdnjs.cloudflare.com/ajax/libs/Chart.js/4.4.1/chart.umd.js"></script>
<style>
  body { margin:0; padding:20px 24px; background:#fff; color:#2C2C2A;
         font-family:-apple-system,"Segoe UI","Microsoft YaHei",sans-serif; }
  h1 { font-size:16px; font-weight:500; margin:0 0 4px; }
  p.sub { font-size:12px; color:#5F5E5A; margin:0 0 18px; line-height:1.7; }
  .panel { border:0.5px solid rgba(0,0,0,0.15); border-radius:12px;
           padding:14px 16px 8px; margin-bottom:18px; }
  .panel h2 { font-size:13px; font-weight:500; margin:0 0 8px; }
  .lg { display:flex; flex-wrap:wrap; gap:14px; font-size:12px; color:#5F5E5A; margin-bottom:6px; }
  .lg span { display:flex; align-items:center; gap:5px; }
  .sw { width:14px; height:0; border-top-width:2px; border-top-style:solid; }
  .wrap { position:relative; height:280px; }
  table { border-collapse:collapse; font-size:12px; margin-top:6px; }
  th,td { border:0.5px solid rgba(0,0,0,0.15); padding:4px 10px; text-align:right; }
  th { background:#F7F7F5; font-weight:500; }
  td.l,th.l { text-align:left; }
  .hint { font-size:11px; color:#8A8985; margin-top:8px; }
</style>
</head>
<body>
<h1>出射三轴偏转（基准 = 起飞检测那一帧）</h1>
<p class="sub">横轴为相对起飞检测的时间（秒），纵轴为该轴相对出射姿态的变化量（度）。
细线是每一发，粗线是全部发的中位数。<br>
<code>state 3 = LAUNCHED</code>（起飞检测）→ <code>state 4 = ASCENT</code>（上升段，约 0.85 s）→ <code>state 5 = DESCENT</code>。<br>
数据目录：<b>__DIR__</b>，共 <b>__N</b> 发。</p>
<div id="panels"></div>
<h2 style="font-size:13px;font-weight:500;margin:26px 0 0">逐发数值（上升段结束时的累计偏转）</h2>
<div id="tbl"></div>
<p class="hint">Δ 为该轴相对出射瞬间的角度变化；「峰」为上升段内 |Δ| 的最大值。</p>
<script>
const DATA = __DATA__;
const COL = { yaw:'#378ADD', pitch:'#1D9E75', roll:'#D85A30' };
const LAB = { yaw:'Δyaw（偏航）', pitch:'Δpitch（俯仰）', roll:'Δroll（横滚）' };

function line(panelKey, key) {
  const wrap = document.createElement('div');
  wrap.className = 'panel';
  const extra = (key === 'roll')
    ? '（纵轴裁到 ±20°，个别发超出——见下方柱状图与表格）' : '';
  wrap.innerHTML = '<h2>' + LAB[key] + extra + '</h2>' +
    '<div class="lg"><span><i class="sw" style="border-top-color:' + COL[key] + '"></i>各发</span>' +
    '<span><i class="sw" style="border-top-color:#2C2C2A"></i>中位数</span></div>' +
    '<div class="wrap"><canvas id="cv_' + key + '"></canvas></div>';
  document.getElementById('panels').appendChild(wrap);

  const ds = DATA.series[key].map((row, i) => ({
    data: row, borderColor: COL[key] + '55', borderWidth: 1, pointRadius: 0,
    tension: 0.12
  }));
  ds.push({ data: DATA.med[key], borderColor: '#2C2C2A', borderWidth: 2.2,
            pointRadius: 0, tension: 0.12 });

  const yScale = { title: { display: true, text: 'Δ (度)', font:{size:11} },
                   ticks: { font:{size:10} }, grid: { color:'rgba(0,0,0,0.05)' } };
  if (key === 'roll') { yScale.suggestedMin = -20; yScale.suggestedMax = 20; }

  new Chart(document.getElementById('cv_' + key), {
    type: 'line',
    data: { labels: DATA.grid.map(g => (g/1000).toFixed(2)), datasets: ds },
    options: {
      responsive: true, maintainAspectRatio: false, animation: false,
      interaction: { mode: 'index', intersect: false },
      plugins: {
        legend: { display: false },
        tooltip: { callbacks: { title: it => 't = ' + it[0].label + ' s' } }
      },
      scales: {
        x: { title: { display: true, text: '相对起飞检测的时间 (s)', font:{size:11} },
             ticks: { maxTicksLimit: 10, font:{size:10} }, grid: { color:'rgba(0,0,0,0.05)' } },
        y: yScale
      }
    }
  });
}

function bars() {
  const wrap = document.createElement('div');
  wrap.className = 'panel';
  wrap.innerHTML = '<h2>各发出射后 0.35 s 内的最大偏转</h2>' +
    '<div class="lg">' +
    '<span><i class="sw" style="border-top-color:' + COL.yaw + '"></i>|Δyaw|</span>' +
    '<span><i class="sw" style="border-top-color:' + COL.pitch + '"></i>|Δpitch|</span>' +
    '<span><i class="sw" style="border-top-color:' + COL.roll + '"></i>|Δroll|</span>' +
    '</div><div class="wrap"><canvas id="cv_bar"></canvas></div>';
  document.getElementById('panels').appendChild(wrap);

  new Chart(document.getElementById('cv_bar'), {
    type: 'bar',
    data: {
      labels: DATA.kick.map(r => r.name),
      datasets: [
        { label:'|Δyaw|',  data: DATA.kick.map(r => r.yaw),   backgroundColor: COL.yaw },
        { label:'|Δpitch|', data: DATA.kick.map(r => r.pitch), backgroundColor: COL.pitch },
        { label:'|Δroll|', data: DATA.kick.map(r => r.roll),  backgroundColor: COL.roll }
      ]
    },
    options: {
      responsive: true, maintainAspectRatio: false, animation: false,
      plugins: { legend: { display: false } },
      scales: {
        x: { ticks: { font:{size:9} }, grid: { display:false } },
        y: { title: { display: true, text: '|Δ| (度)', font:{size:11} },
             ticks: { font:{size:10} }, grid: { color:'rgba(0,0,0,0.05)' } }
      }
    }
  });
}

['yaw','pitch','roll'].forEach(k => line(k, k));
bars();

let h = '<table><tr><th class="l">发次</th><th>出射 yaw</th><th>出射 pitch</th><th>出射 roll</th>' +
        '<th>Δyaw</th><th>Δpitch</th><th>Δroll</th><th>|Δyaw|峰</th><th>|Δpitch|峰</th><th>|Δroll|峰</th><th>上升段(s)</th></tr>';
DATA.table.forEach(r => {
  h += '<tr><td class="l">' + r.name + '</td>' +
       '<td>' + r.yaw0.toFixed(2) + '</td><td>' + r.pitch0.toFixed(2) + '</td><td>' + r.roll0.toFixed(2) + '</td>' +
       '<td>' + r.dy.toFixed(2) + '</td><td>' + r.dp.toFixed(2) + '</td><td>' + r.dr.toFixed(2) + '</td>' +
       '<td>' + r.pky.toFixed(2) + '</td><td>' + r.pkp.toFixed(2) + '</td><td>' + r.pkr.toFixed(2) + '</td>' +
       '<td>' + r.tasc.toFixed(2) + '</td></tr>';
});
h += '</table>';
document.getElementById('tbl').innerHTML = h;
</script>
</body>
</html>
"""

if __name__ == '__main__':
    main()
