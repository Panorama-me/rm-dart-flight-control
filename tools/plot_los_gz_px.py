# -*- coding: utf-8 -*-
"""逐发查看器：视线角速率 vis_rate_dps / 偏航角速率 gz_dps / 航向角 yaw / 绿点像素偏差 vis_x_px。

与「全部叠加」的图不同，这个页面一次只画一发，用下拉框 / 左右方向键切换发次。

用法：
    python tools/plot_los_gz_px.py "D:/.../内录/11.21"
    python tools/plot_los_gz_px.py "D:/.../内录/11.21" --out xxx.html

约定：
  * 时间轴 0 点 = 文件首帧（起飞检测那一帧，state 3），横轴单位秒。
  * 只有 flags bit1 = 1 的帧才画 vis_rate / vis_x_px，其余断线（不画成 0）。
  * vis_x_px 是 OpenMV 发来的 dx = 绿点列 - 160（画面中心），单位像素，左负右正。
  * 浅色带 = 视觉有效窗口；虚线 = 飞行状态切换点。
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
    os.path.join(HERE, '..', 'docs', 'chart.umd.js'),
]

STATE_NAMES = {
    0: '就绪', 1: 'IMU就绪', 2: '舵机就绪', 3: '已起飞', 4: '上升段',
    5: '下降段', 6: '视觉错误', 7: '调试', 8: '已落地',
}
STATE_LANDED = 8


def unwrap(vals):
    """把 ±180 跳变的航向角接成连续角"""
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
    t0 = int(rows[0]['t_ms'])
    t, gy, gz, rate, px, py, yaw_raw = [], [], [], [], [], [], []
    events, vis_marks = [], []
    prev_state = None
    for r in rows:
        state = int(r.get('state', '0'))
        ok = bool(int(r.get('flags', '0')) & 0x02) and state != STATE_LANDED
        tt = (int(r['t_ms']) - t0) / 1000.0
        if state != prev_state:
            events.append([round(tt, 3), STATE_NAMES.get(state, 'S%d' % state)])
            prev_state = state
        t.append(round(tt, 3))
        gy.append(float(r['gy_dps']))
        gz.append(float(r['gz_dps']))
        rate.append(round(float(r['vis_rate_dps']), 2) if ok else None)
        px.append(round(float(r['vis_x_px']), 1) if ok else None)
        py.append(round(float(r['vis_y_px']), 1) if ok else None)
        yaw_raw.append(float(r['yaw_deg']))

    # 航向角：先接绕，再减去出射那一帧 -> 相对出射的偏航角变化
    yaw_abs = unwrap(yaw_raw)
    yaw0 = yaw_abs[0]
    yaw = [round(v - yaw0, 2) for v in yaw_abs]

    idx_ok = [i for i, v in enumerate(rate) if v is not None]
    if not idx_ok:
        return None

    # 视觉有效片段（相邻有效帧间隔 > 120 ms 才算丢帧断开），画成浅色底色
    segs, seg_start, prev_i = [], idx_ok[0], idx_ok[0]
    for i in idx_ok[1:]:
        if t[i] - t[prev_i] > 0.12:
            segs.append([t[seg_start], t[prev_i]])
            seg_start = i
        prev_i = i
    segs.append([t[seg_start], t[prev_i]])
    segs = [[round(a, 3), round(b, 3)] for a, b in segs]

    # 落地时刻：撞地冲击常常比 state=8 早 1~2 帧出现（gz/gy 冲到 ±300~2000 °/s），
    # 留着会把整段信号压成一条直线，所以从 state=8 往前退到冲击出现前的最后一帧
    land = [i for i, r in enumerate(rows) if int(r.get('state', '0')) == STATE_LANDED]
    if land:
        lim = land[0]
        j = lim - 1
        while (j > 0 and (t[lim] - t[j]) <= 0.30 and
               (abs(gz[j]) > 300.0 or abs(gy[j]) > 600.0)):
            j -= 1
        t_land = t[j]
    else:
        t_land = t[-1]

    def pick(arr):
        return [arr[i] for i in idx_ok]

    r_ok, z_ok, x_ok = pick(rate), pick(gz), pick(px)
    yaw_pre = [yaw[i] for i in range(len(t)) if t[i] <= t_land]
    rms = lambda a: (sum(v * v for v in a) / len(a)) ** 0.5 if a else 0.0
    name = os.path.basename(path)[6:-4]

    return dict(
        name=name, t=t, gy=gy, gz=gz, yaw=yaw, rate=rate, px=px, py=py, ev=events,
        vis=[t[idx_ok[0]], t[idx_ok[-1]]], segs=segs, t_land=round(t_land, 3),
        st=dict(
            dur=t[-1], n_ok=len(idx_ok),
            t_vis0=round(t[idx_ok[0]], 2), t_vis1=round(t[idx_ok[-1]], 2),
            t_land=round(t_land, 2),
            rate_pk=round(max(abs(v) for v in r_ok), 1),
            rate_rms=round(rms(r_ok), 1),
            gy_pk=round(max(abs(v) for v in pick(gy)), 1),
            gz_pk=round(max(abs(v) for v in z_ok), 1),
            gz_rms=round(rms(z_ok), 1),
            yaw0=round(yaw0, 1),
            yaw_end=round(yaw_pre[-1], 1),
            yaw_min=round(min(yaw_pre), 1), yaw_max=round(max(yaw_pre), 1),
            px0=round(x_ok[0], 0), px1=round(x_ok[-1], 0),
            px_min=round(min(x_ok), 0), px_max=round(max(x_ok), 0),
        ),
    )


TEMPLATE = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<title>逐发 · 视线角速率 / gz / yaw / px</title>
<style>
  :root{
    --bg:#ffffff; --panel:#ffffff; --soft:#F7F7F5; --border:rgba(0,0,0,.14);
    --text:#2C2C2A; --muted:#6B6A66; --grid:rgba(0,0,0,.055);
    --rate:#6D5BD0; --gz:#D9822B; --yaw:#1D9E75; --px:#2F80C8;
  }
  *{box-sizing:border-box}
  body{margin:0;padding:20px 24px 34px;background:var(--bg);color:var(--text);
       font:13.5px/1.6 -apple-system,"Segoe UI","Microsoft YaHei",sans-serif;}
  h1{font-size:16px;font-weight:500;margin:0 0 5px}
  .sub{font-size:12px;color:var(--muted);margin:0 0 14px;line-height:1.7}
  .bar{display:flex;flex-wrap:wrap;align-items:center;gap:10px;
       border:0.5px solid var(--border);border-radius:12px;padding:10px 13px;margin-bottom:16px}
  select{font:13px -apple-system,"Segoe UI","Microsoft YaHei";padding:4px 8px;
         border:0.5px solid var(--border);border-radius:8px;background:#fff;color:var(--text);
         min-width:112px;cursor:pointer;outline:none}
  button{font:12px -apple-system,"Segoe UI","Microsoft YaHei";padding:4px 10px;cursor:pointer;
         background:#fff;border:0.5px solid var(--border);border-radius:8px;color:var(--text)}
  button:hover{background:var(--soft)}
  button:active{transform:translateY(.5px)}
  .keyhint{font-size:11px;color:#9A9994}
  .chips{display:flex;flex-wrap:wrap;gap:8px;margin-left:auto}
  .chip{background:var(--soft);border-radius:999px;padding:3px 10px;font-size:11.5px;color:var(--muted)}
  .chip b{color:var(--text);font-weight:600;font-variant-numeric:tabular-nums}
  .tg{display:flex;gap:6px;margin-left:4px}
  .tg button.on{background:#2C2C2A;color:#fff;border-color:#2C2C2A}
  .card{border:0.5px solid var(--border);border-radius:12px;padding:11px 14px 7px;margin-bottom:14px}
  .card.half{display:inline-block;width:calc(50% - 7px);vertical-align:top}
  .card.half + .card.half{margin-left:12px}
  .card h2{font-size:12.5px;font-weight:500;margin:0 0 1px;display:flex;align-items:center;gap:7px}
  .card h2 .u{font-size:11px;color:#9A9994;font-weight:400;margin-left:2px}
  .dot{width:8px;height:8px;border-radius:50%;display:inline-block}
  .hint{font-size:11px;color:var(--muted);margin:0 0 4px 15px}
  .wrap{position:relative;height:158px}
  .wrap.sm{height:138px}
  .row{display:flex;gap:12px;flex-wrap:wrap}
  .row > .card{flex:1 1 320px;margin-bottom:0;min-width:300px}
  footer{font-size:11px;color:#8A8985;margin-top:18px;border-top:0.5px solid var(--border);padding-top:9px;line-height:1.7}
</style>
</head>
<body>
<h1>逐发 · 视线角速率 / 机体偏航 gz / 航向 yaw / 绿点像素偏差</h1>
<p class="sub">点下拉框或按 <b>←</b> <b>→</b> 切换发次，一次只看一发。横轴 0 点 = 起飞检测那一帧。
浅紫底色 = 视觉有效片段（<code>flags bit1=1</code>），白色断口 = 丢帧；虚线 = 飞行状态切换。<br>
数据目录：<b>__DIR__</b>，共 <b>__N</b> 发。</p>

<div class="bar">
  <button id="prev" title="上一发">◀</button>
  <select id="sel"></select>
  <button id="next" title="下一发">▶</button>
  <span class="keyhint">← / → 切换</span>
  <span class="tg">
    <button id="tgx" class="on">横轴：视觉段</button>
    <button id="tgY" class="on">纵轴：自适应</button>
    <button id="tgf" class="on">焦距：960（记录）</button>
  </span>
  <span class="chips" id="chips"></span>
</div>

<div class="card">
  <h2><span class="dot" style="background:var(--rate)"></span>视线角速率 vis_rate_dps<span class="u">°/s</span><span class="u" id="ftag"></span></h2>
  <p class="hint">相机平面内 x 向的惯性视线角速率，PN 制导的输入量；f 只改换算比例，不改 px 与 gy/gz</p>
  <div class="wrap"><canvas id="c_rate"></canvas></div>
</div>

<div class="card">
  <h2><span class="dot" style="background:var(--gz)"></span>机体偏航角速率 gz_dps<span class="u">°/s</span></h2>
  <p class="hint">陀螺 z 轴（机体 yaw 轴）：与画面 x 向视线角速率同轴，可直接对比</p>
  <div class="wrap"><canvas id="c_gz"></canvas></div>
</div>

<div class="card">
  <h2><span class="dot" style="background:var(--yaw)"></span>机体航向角 yaw<span class="u">°，相对出射</span></h2>
  <p class="hint">以起飞检测那一帧的航向为 0；对 gz 积分就是这条曲线，可直接看有没有回中/漂移</p>
  <div class="wrap"><canvas id="c_yaw"></canvas></div>
</div>

<div class="card">
  <h2><span class="dot" style="background:var(--px)"></span>绿点像素偏差 px<span class="u">px</span></h2>
  <p class="hint">绿点列坐标 − 160（画面中心），左负右正；虚线为 0 = 正对光轴</p>
  <div class="wrap"><canvas id="c_px"></canvas></div>
</div>

<div class="row">
  <div class="card">
    <h2 style="color:var(--muted);font-weight:400">同轴对比 · 视线角速率 vs gz<span class="u">°/s</span></h2>
    <p class="hint">两条同单位曲线重合度越高，说明画面 x 向转动主要由机体偏航造成（目标近乎静止）</p>
    <div class="wrap sm"><canvas id="c_cmp"></canvas></div>
  </div>
</div>

<footer>纯视觉有效帧才落点：无效帧（目标丢失 / 已落地）留空断线，不会被画成 0。
悬停任意一张图，四条时间轴同步竖线。</footer>

<script>__CHARTJS__</script>
<script>
const DATA = __DATA__;
const CSS = getComputedStyle(document.documentElement);
const C = {
  rate: CSS.getPropertyValue('--rate').trim(),
  gz:   CSS.getPropertyValue('--gz').trim(),
  yaw:  CSS.getPropertyValue('--yaw').trim(),
  px:   CSS.getPropertyValue('--px').trim(),
  grid: CSS.getPropertyValue('--grid').trim()
};
const GRID = C.grid, TICK = '#8B8A86';

/* ---------- 插件：状态虚线 ---------- */
const StateMarks = {
  id:'stateMarks',
  afterDatasetsDraw(chart){
    const ev = chart.__ev;
    if(!ev || !ev.length) return;
    const {ctx, chartArea:{top,bottom,left,right}} = chart;
    ev.forEach(e => {
      const x = chart.scales.x.getPixelForValue(e[0]);
      if(!isFinite(x) || x < left || x > right) return;
      ctx.save();
      ctx.setLineDash([3,3]);
      ctx.beginPath(); ctx.moveTo(x, top); ctx.lineTo(x, bottom);
      ctx.lineWidth = 1; ctx.strokeStyle = 'rgba(90,90,86,.42)'; ctx.stroke();
      ctx.setLineDash([]);
      ctx.fillStyle = 'rgba(90,90,86,.92)';
      ctx.font = '10px -apple-system,"Microsoft YaHei"';
      ctx.textAlign = 'left'; ctx.textBaseline = 'top';
      ctx.fillText(e[1], x + 3, top + 1);
      ctx.restore();
    });
  }
};

/* ---------- 插件：视觉有效片段底色 ---------- */
const VisBand = {
  id:'visBand',
  beforeDatasetsDraw(chart){
    const segs = chart.__segs;
    if(!segs || !segs.length) return;
    const {ctx, chartArea:{top,bottom,left,right}} = chart;
    ctx.save();
    ctx.fillStyle = 'rgba(109,91,208,.075)';
    segs.forEach(sg => {
      const x0 = Math.max(left, Math.floor(chart.scales.x.getPixelForValue(sg[0])));
      const x1 = Math.min(right, Math.ceil(chart.scales.x.getPixelForValue(sg[1])));
      if(isFinite(x0) && isFinite(x1) && x1 > x0) ctx.fillRect(x0, top, x1 - x0, bottom - top);
    });
    ctx.restore();
  }
};

/* ---------- 插件：跨图同步十字线 ---------- */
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
Chart.register(StateMarks, VisBand, Crosshair);

/* ---------- 通用配置 ---------- */
const fmt = v => Math.abs(v) >= 100 ? v.toFixed(0) : (Math.abs(v) >= 10 ? v.toFixed(0) : v.toFixed(1));
function opts(yColor){
  return {
    responsive:true, maintainAspectRatio:false, animation:false,
    layout:{padding:{left:2, right:6, top:2}},
    interaction:{mode:'nearest', intersect:false, axis:'x'},
    elements:{point:{radius:0, hoverRadius:3}, line:{borderWidth:1.6, tension:0}},
    plugins:{
      legend:{display:false},
      tooltip:{
        backgroundColor:'rgba(255,255,255,.97)', borderColor:'rgba(0,0,0,.16)', borderWidth:1,
        titleColor:'#2C2C2A', bodyColor:'#4A4945', padding:8, displayColors:true, caretPadding:6,
        callbacks:{ title: it => 't = ' + it[0].parsed.x.toFixed(2) + ' s' }
      }
    },
    scales:{
      x:{type:'linear', min:0, max:1,
         grid:{color:GRID, drawTicks:false}, border:{color:'rgba(0,0,0,.18)'},
         ticks:{color:TICK, maxTicksLimit:12, font:{size:10}, padding:2,
                /* 第一个刻度正好落在 y 轴根部，会和 y 轴最小值标签叠在一起，隐掉 */
                callback:(v, i) => i === 0 ? '' : v.toFixed(2)}},
      y:{grid:{color:GRID, drawTicks:false}, border:{display:false},
         ticks:{color:yColor||TICK, font:{size:10}, maxTicksLimit:5, padding:4,
                callback:v=>fmt(v)}}
    }
  };
}

/* ---------- 建图 ---------- */
const charts = {};
function mk(key, yColor){
  charts[key] = new Chart(document.getElementById('c_' + key), {
    type:'line',
    data:{datasets:[]},
    options:opts(yColor)
  });
}
mk('rate', C.rate);
mk('gz',   C.gz);
mk('yaw',  C.yaw);
mk('px',   C.px);
mk('cmp',  null);
charts.cmp.options.plugins.legend = {display:true, position:'bottom',
  labels:{boxWidth:10, boxHeight:2, font:{size:10}, color:'#6B6A66'}};

/* 零线插件：三个面板都画 0 线，便于看正负 */
const ZeroLine = {
  id:'zeroLine',
  afterDatasetsDraw(chart){
    const y = chart.scales.y.getPixelForValue(0);
    const {ctx, chartArea:{left,right,top,bottom}} = chart;
    if(!isFinite(y) || y < top || y > bottom) return;
    ctx.save();
    ctx.setLineDash([4,4]);
    ctx.beginPath(); ctx.moveTo(left, y); ctx.lineTo(right, y);
    ctx.lineWidth = 1; ctx.strokeStyle = 'rgba(0,0,0,.18)'; ctx.stroke();
    ctx.restore();
  }
};
Chart.register(ZeroLine);

/* ---------- 数据切片 ---------- */
/* 无效帧保留成 {y:null}，配合 spanGaps:false 让曲线在丢帧处真正断开，
   而不是把两个相隔几百毫秒的点用一条直线连起来 */
const pts = (t, arr) => t.map((tt, i) => ({x: tt, y: arr[i]}));

function symMax(vals, floor){
  let m = 0;
  vals.forEach(v => { if(v !== null){ const a = Math.abs(v); if(a > m) m = a; } });
  return Math.max(m * 1.12, floor);
}

/* 非对称量程：把 0 包含进去，再留 pad 比例余量 */
function zeroRange(vals, pad, floorSpan){
  let lo = 0, hi = 0;
  vals.forEach(v => { if(v !== null){ if(v < lo) lo = v; if(v > hi) hi = v; } });
  if(hi - lo < floorSpan){ const m = floorSpan / 2; lo = Math.min(lo, -m); hi = Math.max(hi, m); }
  const p = (hi - lo) * pad;
  return [lo - p, hi + p];
}

let cur = 0, xMode = 'vis', yMode = 'auto';

/* ---------- 焦距换算 ----------
   记录时 f=960（11.21 那批数据）。同一段 px 在别的 f 下对应的角度不同：
   λ = atan(dx/f)，所以 ω 按 d(atan(dx/f'))/d(atan(dx/960)) 逐点缩放，
   不是简单的 960/f —— dx 大时正切非线性会吃掉几个百分点。 */
const F_REC = 960;
const F_LIST = [960, 640, 600];
let focal = F_REC;

function focalScale(dx, f){
  const a = 1 + (dx / F_REC) * (dx / F_REC);
  const b = 1 + (dx / f) * (dx / f);
  return (F_REC / f) * (a / b);
}
function rateAt(s, f){
  if(f === F_REC) return s.rate;
  return s.rate.map((v, i) => v === null ? null : Math.round(v * focalScale(s.px[i], f) * 10) / 10);
}

function xWindow(s){
  const dur = s.t[s.t.length - 1];
  const end = Math.min(dur, s.t_land || dur);
  if(xMode === 'full') return [0, end];
  const a = Math.max(0, s.vis[0] - 0.12);
  const b = Math.min(end, Math.max(s.vis[1] + 0.18, a + 0.35));
  return [a, b];
}

const inWin = (t, arr, a, b) => {
  const out = [];
  for(let i = 0; i < t.length; i++){
    if(arr[i] !== null && t[i] >= a && t[i] <= b) out.push(arr[i]);
  }
  return out;
};

function render(i){
  const s = DATA.shots[i];
  cur = i;

  const rateArr = rateAt(s, focal);
  const dsRate = {label:'视线角速率', data:pts(s.t, rateArr), borderColor:C.rate,
                  backgroundColor:C.rate, spanGaps:false, borderWidth:1.6, pointRadius:0};
  const dsGz = {label:'gz（偏航）', data:pts(s.t, s.gz), borderColor:C.gz,
                backgroundColor:C.gz, spanGaps:false, borderWidth:1.6, pointRadius:0};
  const dsYaw = {label:'yaw', data:pts(s.t, s.yaw), borderColor:C.yaw,
                 backgroundColor:C.yaw, spanGaps:false, borderWidth:1.6, pointRadius:0};
  const dsPx = {label:'px', data:pts(s.t, s.px), borderColor:C.px,
                backgroundColor:C.px, spanGaps:false, borderWidth:1.6, pointRadius:0};
  const dsRate2 = {...dsRate, borderWidth:1.4, label:'视线角速率'};

  charts.rate.data.datasets = [dsRate];
  charts.gz.data.datasets = [dsGz];
  charts.yaw.data.datasets = [dsYaw];
  charts.px.data.datasets = [dsPx];
  charts.cmp.data.datasets = [dsGz, dsRate2];

  const [xa, xb] = xWindow(s);
  const useFull = (yMode === 'full');

  const rWin = useFull ? rateArr.filter(v => v !== null) : inWin(s.t, rateArr, xa, xb);
  const gWin = useFull ? s.gz.filter((v, k) => s.t[k] <= (s.t_land || 1e9)) : inWin(s.t, s.gz, xa, xb);
  const pWin = useFull ? s.px.filter(v => v !== null) : inWin(s.t, s.px, xa, xb);

  const [rlo, rhi] = zeroRange(rWin, 0.12, 4);
  const mGz = symMax(gWin, 12);
  const [plo, phi] = zeroRange(pWin, 0.15, 24);
  const yWin = useFull ? s.yaw.filter((v, k) => s.t[k] <= (s.t_land || 1e9)) : inWin(s.t, s.yaw, xa, xb);
  const [ylo, yhi] = zeroRange(yWin, 0.15, 4);

  charts.rate.options.scales.y.min = rlo;
  charts.rate.options.scales.y.max = rhi;
  charts.gz.options.scales.y.min = -mGz;
  charts.gz.options.scales.y.max = mGz;
  charts.yaw.options.scales.y.min = ylo;
  charts.yaw.options.scales.y.max = yhi;
  charts.px.options.scales.y.min = plo;
  charts.px.options.scales.y.max = phi;
  const mCmp = Math.max(mGz, Math.abs(rlo), Math.abs(rhi));
  charts.cmp.options.scales.y.min = -mCmp;
  charts.cmp.options.scales.y.max = mCmp;

  Object.values(charts).forEach(c => {
    c.options.scales.x.min = xa;
    c.options.scales.x.max = xb;
    c.__ev = s.ev;
    c.__segs = s.segs;
    c.update('none');
  });

  document.getElementById('sel').value = String(i);

  const k = s.st;
  const rv = rateArr.filter(v => v !== null);
  const pk = rv.length ? Math.max.apply(null, rv.map(Math.abs)) : 0;
  const rms = rv.length ? Math.sqrt(rv.reduce((a, v) => a + v * v, 0) / rv.length) : 0;
  const chip = (a, b) => '<span class="chip">' + a + ' <b>' + b + '</b></span>';
  document.getElementById('ftag').textContent =
    (focal === F_REC) ? '' : '　（按 f=' + focal + ' 换算）';
  document.getElementById('chips').innerHTML = [
    chip('时长', k.dur.toFixed(2) + ' s'),
    chip('视觉', k.n_ok + ' 帧 / ' + k.t_vis0.toFixed(2) + '–' + k.t_vis1.toFixed(2) + ' s'),
    chip('|ω|峰', pk.toFixed(1) + (pk > 150 ? '（超 150 限幅）' : '')),
    chip('ω RMS', rms.toFixed(1)),
    chip('|gz|峰', k.gz_pk.toFixed(0)),
    chip('Δyaw', k.yaw_end.toFixed(1) + '°（' + k.yaw_min.toFixed(1) + '…' + k.yaw_max.toFixed(1) + '）'),
    chip('px', k.px0.toFixed(0) + ' → ' + k.px1.toFixed(0) + '（' + k.px_min.toFixed(0) + '…' + k.px_max.toFixed(0) + '）')
  ].join('');
}

/* ---------- 选择器 ---------- */
const sel = document.getElementById('sel');
DATA.shots.forEach((s, i) => {
  const o = document.createElement('option');
  o.value = String(i);
  o.textContent = '第 ' + s.name + ' 发 · |ω|峰 ' + s.st.rate_pk.toFixed(0) + '°/s';
  sel.appendChild(o);
});
const step = d => render((cur + d + DATA.shots.length) % DATA.shots.length);
sel.addEventListener('change', () => render(+sel.value));
document.getElementById('prev').addEventListener('click', () => step(-1));
document.getElementById('next').addEventListener('click', () => step(1));
window.addEventListener('keydown', e => {
  if(e.key === 'ArrowLeft'){ e.preventDefault(); step(-1); }
  if(e.key === 'ArrowRight'){ e.preventDefault(); step(1); }
});

/* ---------- 横轴 / 纵轴切换 ---------- */
const bx = document.getElementById('tgx'), by = document.getElementById('tgY');
bx.addEventListener('click', () => {
  xMode = (xMode === 'vis') ? 'full' : 'vis';
  bx.textContent = '横轴：' + (xMode === 'vis' ? '视觉段' : '全程');
  bx.classList.toggle('on', xMode === 'vis');
  render(cur);
});
const bf = document.getElementById('tgf');
bf.addEventListener('click', () => {
  focal = F_LIST[(F_LIST.indexOf(focal) + 1) % F_LIST.length];
  bf.textContent = '焦距：' + focal + (focal === F_REC ? '（记录）' : '');
  bf.classList.toggle('on', focal === F_REC);
  render(cur);
});
by.addEventListener('click', () => {
  yMode = (yMode === 'auto') ? 'full' : 'auto';
  by.textContent = '纵轴：' + (yMode === 'auto' ? '自适应' : '全程');
  by.classList.toggle('on', yMode === 'auto');
  render(cur);
});

/* ---------- 同步十字线 ---------- */
let raf = 0;
function sync(v){
  Object.values(charts).forEach(c => { c.__cross = v; });
  if(!raf) raf = requestAnimationFrame(() => { raf = 0; Object.values(charts).forEach(c => c.draw()); });
}
Object.values(charts).forEach(c => {
  c.canvas.addEventListener('mousemove', ev => {
    const r = c.canvas.getBoundingClientRect();
    const v = c.scales.x.getValueForPixel(ev.clientX - r.left);
    if(v != null) sync(v);
  });
  c.canvas.addEventListener('mouseleave', () => sync(null));
});

/* 支持 #6 这样的锚点直接打开某发；?x=full / ?y=full 可预设量程 */
const qs = new URLSearchParams(location.search);
if(qs.get('x') === 'full'){
  xMode = 'full'; bx.textContent = '横轴：全程'; bx.classList.remove('on');
}
if(F_LIST.indexOf(+qs.get('f')) >= 0){
  focal = +qs.get('f');
  bf.textContent = '焦距：' + focal + (focal === F_REC ? '（记录）' : '');
  bf.classList.toggle('on', focal === F_REC);
}
if(qs.get('y') === 'full'){
  yMode = 'full'; by.textContent = '纵轴：全程'; by.classList.remove('on');
}
const hs = (location.hash || '').replace('#', '');
let pick = -1;
if(hs){
  const want = /^\d+$/.test(hs) ? hs.padStart(5, '0') : hs;
  pick = DATA.shots.findIndex(s => s.name === want);
  if(pick < 0){ const n = parseInt(hs, 10); pick = (n >= 0 && n < DATA.shots.length) ? n : -1; }
}
/* 默认打开视觉帧最多的一发：首几发常常只有零星几帧，一进来就一片空白容易误判 */
const defIdx = DATA.shots.reduce((best, s, i) => s.st.n_ok > DATA.shots[best].st.n_ok ? i : best, 0);
render(pick >= 0 ? pick : defIdx);
</script>
</body>
</html>
"""


def chartjs():
    for p in CHARTJS_CANDIDATES:
        if os.path.exists(p):
            return open(p, encoding='utf-8').read()
    raise SystemExit('找不到 chart.umd.js，请放在 tools/ 下')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dir')
    ap.add_argument('--out', default='')
    args = ap.parse_args()

    shots = []
    for p in sorted(glob.glob(os.path.join(args.dir, 'telem_*.csv'))):
        s = load(p)
        if s:
            shots.append(s)
    if not shots:
        raise SystemExit('目录下没有可用的 telem_*.csv')

    print('%d 发（只统计有视觉有效帧的）' % len(shots))
    print('%-7s %6s %7s %9s %9s %9s %8s %7s %14s' %
          ('发次', '帧数', '视觉帧', '视觉起点s', 'ω峰°/s', 'ωRMS', 'gz峰', 'Δyaw', 'px 首→末'))
    for s in shots:
        k = s['st']
        print('%-7s %6d %7d %9.2f %9.1f %9.1f %8.0f %+7.1f %6.0f → %-6.0f' %
              (s['name'], len(s['t']), k['n_ok'], k['t_vis0'],
               k['rate_pk'], k['rate_rms'], k['gz_pk'], k['yaw_end'], k['px0'], k['px1']))

    data = dict(dir=os.path.basename(os.path.normpath(args.dir)), n=len(shots), shots=shots)
    out = args.out or os.path.join(args.dir, 'los_gz_px.html')
    html = (TEMPLATE
            .replace('__DIR__', data['dir'])
            .replace('__N__', str(len(shots)))
            .replace('__DATA__', json.dumps(data, ensure_ascii=False, separators=(',', ':')))
            .replace('__CHARTJS__', chartjs()))
    open(out, 'w', encoding='utf-8', newline='').write(html)
    print('\n已生成 %s' % out)


if __name__ == '__main__':
    main()
