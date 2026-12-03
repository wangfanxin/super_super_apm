#!/usr/bin/env python3
"""从一趟已保存的 SITL 录制生成飞行图册、障碍净空图和索引。"""

from __future__ import annotations

import argparse
import csv
from html import escape
import hashlib
import json
import sys
from pathlib import Path
from types import SimpleNamespace

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection, PatchCollection
from matplotlib.colors import LinearSegmentedColormap
from matplotlib.patches import Circle, Polygon, Rectangle
import numpy as np
import yaml

import _paths
from _figfont import apply as apply_font
from score_sitl import World, clearance_samples, mission_targets, phase_records, truth_samples
sys.path.insert(0, _paths.BRIDGE)
from common import frames
from lidar_imu import _q_nlerp, _R_from_q_batch

ink = "#18253a"
muted = "#54657c"
blue = "#1268b0"
orange = "#c35816"
teal = "#00806d"
plum = "#805caf"
red = "#b1384a"
grid = "#dfe6ef"
obstacle = "#8290a4"



def columns(path, names):
    data = np.genfromtxt(path, delimiter=",", names=True, usecols=names, dtype=float)
    return np.column_stack([data[name] for name in names])


def interp(times, stamp, values):
    return np.column_stack([np.interp(times, stamp, axis, left=np.nan, right=np.nan) for axis in values.T])


def load(run, world_path):
    manifest = json.loads((run / "manifest.json").read_text(encoding="utf-8"))
    report = json.loads((run / "score.json").read_text(encoding="utf-8"))
    phases, start, end, _, done = phase_records(run / "phase.csv")
    target = mission_targets(run / "traj.log")
    stop = done if done is not None else end
    first = next((t for phase, t, _ in phases if phase == "leg2"), end)
    phase_map = np.array([(wall, t) for _, t, wall in phases])
    with (run / "phase.csv").open(encoding="utf-8", newline="") as stream:
        preflight = float(next(csv.DictReader(stream))["t_wall"])
    frame_path = Path(manifest["calib"]["path"])
    frame = json.loads(frame_path.read_text(encoding="utf-8"))
    original_world = Path(manifest["world"]["path"])
    archived_world = run / "world_used.yaml"
    world_path = world_path or (archived_world if archived_world.is_file() else original_world)
    expected = manifest["world"].get("sha256")
    if expected and hashlib.sha256(world_path.read_bytes()).hexdigest() != expected:
        raise ValueError("地图与本趟录制的版本不一致")
    world = World.load(str(world_path))
    planner = manifest["planner"]
    archived_config = run / "planner_used.yaml"
    cfg = archived_config if archived_config.is_file() else Path(planner["config_src"])
    inflation = None
    if cfg.is_file():
        contents = cfg.read_bytes()
        expected_config = planner.get("config_sha256")
        rog_map = (yaml.safe_load(contents).get("rog_map", {})
                   if not expected_config or hashlib.sha256(contents).hexdigest() == expected_config else {})
        if "inflation_resolution" in rog_map and "inflation_step" in rog_map:
            inflation = rog_map["inflation_resolution"] * rog_map["inflation_step"]

    def send_to_sim(stamp):
        return np.interp(stamp * 1e-6, phase_map[:, 0], phase_map[:, 1], left=np.nan, right=np.nan)

    send = columns(run / "setpoints.csv", ["wire_tx_mono_us", *["cmd_" + a for a in "xyz"],
                   *["vel_" + a for a in "xyz"], *["acc_" + a for a in "xyz"],
                   "fcu_boot_ms", "fcu_rx_mono_us", *["fcu_" + a for a in "xyz"]])
    stamp = send_to_sim(send[:, 0])
    selected = (stamp >= start) & (stamp <= end)
    wt, wire = stamp[selected], send[selected, 1:10]
    recv = send_to_sim(send[:, 11])
    f_rows = np.flatnonzero(np.isfinite(recv) & (recv >= start) & (recv <= end) & (send[:, 10] > 0))
    f_rows = f_rows[np.unique(send[f_rows, 10], return_index=True)[1]]
    f_rows = f_rows[np.argsort(recv[f_rows])]
    ft, fp = recv[f_rows], send[f_rows, 12:15]

    t, p, v = truth_samples(run / "tap.csv")
    lio = columns(run / "lio.csv", ["t_us", "x", "y", "z"])
    lt = lio[:, 0] * 1e-6
    lp = lio[:, 1:4] @ np.array(frame["R_WL"]).T + frame["t_WL"]
    li = (lt >= start) & (lt <= end)
    tw, fw = (t >= start) & (t <= end), (t >= start) & (t <= stop)
    err = interp(wt, t, p) - wire[:, :3]
    fcu_on_wire = interp(wt, ft, fp) if len(ft) else np.full((len(wt), 3), np.nan)
    hits = report.get("waypoints", {}).get("hits", [])
    radius = report.get("clearance", {}).get("body_radius_m", .18)
    clearance_start, clearance_end = report.get("clearance_window_s", (start, end))
    cw = (t >= clearance_start) & (t <= clearance_end)
    trunk, wall = clearance_samples(p[cw], world, radius)
    shape = yaml.safe_load(world_path.read_text(encoding="utf-8"))["mission"].get("shape")
    label = {"straight": "100 m 直道", "rectangle": "矩形柱林", "hexagon": "六边形柱林"}.get(shape,
                                                                                              world_path.stem)
    return SimpleNamespace(code="straight" if shape == "straight" else "forest", label=label,
                           tag=run.name, name=original_world.name, report=report, world=world, radius=radius,
                           inflation=inflation, t=t, p=p, v=v, tw=tw, fw=fw, cw=cw, lt=lt[li], lp=lp[li],
                           ft=ft, fp=fp, start=start, end=end, stop=stop, first=first, wt=wt,
                           wire=wire, err=err, fcu_on_wire=fcu_on_wire, target=target, hits=hits,
                           phases=phases, run=run, preflight=preflight, margin=np.minimum(trunk, wall),
                           world_from_lio=np.array(frame["R_WL"]))



def page(title, subtitle, nrows=1, ncols=1, **kwargs):
    fig,axes=plt.subplots(nrows,ncols,figsize=(12.8,8.2),squeeze=False,**kwargs)
    fig.subplots_adjust(left=.087,right=.958,top=.80,bottom=.105,hspace=.46,wspace=.29)
    fig.text(.087,.924,title,ha="left",va="center",fontsize=23,fontweight="bold",color=ink)
    fig.text(.088,.865,subtitle,ha="left",va="center",fontsize=10,color=muted)
    fig.add_artist(plt.Line2D([.087,.958],[.842,.842],transform=fig.transFigure,color=grid,lw=1))
    return fig,axes


def subhead(ax,label):
    ax.set_title(label,loc="left",color=ink,fontsize=11,pad=8,fontweight="bold")
    ax.spines[["top","right"]].set_visible(False)


def legend(ax, loc="best", ncol=1):
    ax.legend(loc=loc,ncol=ncol,handlelength=2.0,labelspacing=.45,columnspacing=1.25)


def draw_map(ax,d, close=None, heat=False):
    w=d.world
    def xy(point):
        return np.asarray(point)[...,::-1] if d.code=="straight" else np.asarray(point)
    patches=[]
    z = float(np.median(d.target[:, 2]))
    for x, y, r, low, high in w.pillars:
        if low <= z < high:
            patches.append(Circle(xy([x, y]), r))
    for x, y, hx, hy, yaw, low, high in rectangles(w):
        if low <= z < high:
            c, s = np.cos(yaw), np.sin(yaw)
            corners = np.array([[-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy]])
            corners = corners @ np.array([[c, s], [-s, c]]) + [x, y]
            patches.append(Polygon(xy(corners), closed=True))
    ax.add_collection(PatchCollection(patches, facecolor="#a5acb6" if heat else obstacle,
                                      edgecolor="none", alpha=.89 if heat else .57, zorder=3))
    if w.walls:
        (xl,xh),(yl,yh)=w.walls["x"],w.walls["y"]
        limits=xy([[xl,yl],[xh,yh]])
        lo,hi=limits
        ax.add_patch(Rectangle(lo,*(hi-lo),fill=False,edgecolor=muted,lw=.9))
        if close is None:
            delta=(hi-lo)*.015
            ax.set_xlim(lo[0]-delta[0],hi[0]+delta[0])
            ax.set_ylim(lo[1]-delta[1],hi[1]+delta[1])
    target = xy(d.target[:, :2])
    ax.plot(*target.T, ls=(0, (2, 3)), color="#fdd171" if heat else muted, lw=1.2,
            label="名义航点直连", zorder=4)
    if heat:
        actual = xy(d.p[d.cw, :2])
        segments = np.stack((actual[:-1], actual[1:]), axis=1)
        min_edge = np.minimum(d.margin[:-1], d.margin[1:])
        map_band = max(0., d.inflation - d.radius) if d.inflation is not None else 0.
        colors = np.select([min_edge <= 0., min_edge < .1, min_edge < map_band],
                           ["#ff557d", "#ffac50", "#f9db72"], default="#51d2fc")
        ax.add_collection(LineCollection(segments, colors=colors, lw=2.35, zorder=5))
        hit = d.margin <= 0.
        if hit.any():
            ax.scatter(*actual[hit].T, s=16, marker="x", color="#ff4981", zorder=8)
    else:
        ax.plot(*xy(d.p[d.cw, :2]).T, color=blue, lw=2.05, label="仿真飞行真值", zorder=5)
    ax.plot(*xy(d.wire[:, :2]).T, ls=(0, (5, 2)), color="#d1b5ff" if heat else orange, lw=1.2,
            label="SUPER 参考（实际下发 PVA）", zorder=6)
    ax.scatter(*target.T, s=38, facecolor="white", edgecolor=ink, linewidth=.9, zorder=7)
    counted=set()
    for i,(x,y) in enumerate(target,1):
        same=tuple(np.round([x,y],5))
        if same in counted:
            continue
        counted.add(same)
        label="/".join(str(j+1) for j,pt in enumerate(target) if np.linalg.norm(pt-[x,y])<1e-5)
        label_offset=(5,6)
        if d.code=="straight":
            label_offset=(4,-12 if i==2 else 8)
        ax.annotate(label,(x,y),xytext=label_offset,textcoords="offset points",
                    fontsize=8, color="#e0e9f4" if heat else ink, zorder=8)
    if close is not None:
        x,y=xy(close)
        zoom = max(1.55, max(0., float(np.min(d.margin))) + .5)
        ax.set_xlim(x-zoom,x+zoom)
        ax.set_ylim(y-zoom,y+zoom)
    ax.set_aspect("equal")
    ax.set_xlabel("北向 (m)" if d.code=="straight" else "东向 (m)")
    ax.set_ylabel("东向 (m)" if d.code=="straight" else "北向 (m)")
    return xy


def time_axis(ax,d, label, full=False):
    ax.set_xlim(0,(d.stop if full else d.end)-d.start)
    ax.set_xlabel("起飞指令后 (s)")
    ax.set_ylabel(label)
    for i,hit in enumerate(d.hits,1):
        ax.axvline(hit["time_s"]-d.start,color=grid,lw=.8,zorder=0)
    if full:
        ax.axvline(d.end-d.start,color=muted,ls="--",lw=.9,zorder=0)


def mapping(d):
    is_straight=d.code=="straight"
    fig, axs = page(d.label + " · 规划参考与实飞航迹",
                    "叠加任务航点直连、实际发往飞控的 SUPER PVA 参考和仿真真值。灰色为任务高度处的障碍投影。",
                    3 if is_straight else 1, 1)
    ax=axs[0,0]
    draw_map(ax,d)
    legend(ax,loc="upper center",ncol=3)
    if is_straight:
        ax.set_ylim(-7,8.5)
        sample=d.p[d.tw]
        limit=(2.,102.)
        for index, title, y, ref in [(1,"主航段横向位置",0,0.),(2,"主航段高度",2,2.)]:
            ax=axs[index,0]
            ax.set_xlim(*limit)
            sel=(sample[:,1]>=2.)&(sample[:,1]<=102.)
            ws=(d.wire[:,1]>=2.)&(d.wire[:,1]<=102.)
            ax.plot(sample[sel,1],sample[sel,y],color=blue,lw=1.6)
            ax.plot(d.wire[ws,1],d.wire[ws,y],color=orange,lw=1.0)
            ax.axhline(ref,color=muted,ls=":",lw=.8)
            ax.set_ylabel("m")
            subhead(ax,title)
            if index==2: ax.set_xlabel("北向 (m)")
    return fig


def position(d):
    fig,axs=page(d.label+" · 位置与高度","真值曲线含起降；下发参考与 FCU 回传覆盖轨迹执行阶段",3,1,sharex=True)
    fig.subplots_adjust(hspace=.38)
    for i,(ax,name) in enumerate(zip(axs.flat,["东向 E","北向 N","高度 U"])):
        ax.plot(d.t[d.fw]-d.start,d.p[d.fw,i],color=blue,lw=1.6,label="真值")
        ax.plot(d.wt-d.start,d.wire[:,i],color=orange,lw=1.21,label="下发参考")
        ax.plot(d.ft-d.start,d.fp[:,i],color=teal,lw=1.0,ls="--",alpha=.9,label="FCU 回传")
        if i==2 and np.ptp(d.target[:,2])<1e-8:
            ax.axhline(d.target[0,2],color=muted,lw=.8,ls=":",label="任务高度")
        time_axis(ax,d,"m",full=True)
        subhead(ax,name)
        if i<2: ax.set_xlabel("")
    legend(axs[0,0],loc="upper left",ncol=3)
    return fig


def route_errors(d):
    p=d.p[d.tw]
    p_time=d.t[d.tw]-d.start
    done=0
    chunks=[]
    for i,h in enumerate(d.hits):
        end=h["index"] if i!=len(d.hits)-1 else len(p)-1
        if i:
            a,b=d.target[i-1],d.target[i]
            span=np.linalg.norm((b-a)[:2])
            if span>.1:
                q=p[done:end+1]
                tangent=(b-a)[:2]/span
                off=q[:,:2]-a[:2]
                along=off@tangent
                trim=min(.75,.20*span)
                use=(along>=trim)&(along<=span-trim)
                h_est=a[2]+(b[2]-a[2])*along[use]/span
                chunks.append((p_time[done:end+1][use],
                               np.abs(off[use]@[-tangent[1],tangent[0]]),
                               np.abs(q[use,2]-h_est)))
        done=end
    return chunks


def tracking(d):
    fig,axs=page(d.label+" · 跟踪误差","左列与同一时刻的下发参考比较；右列以航点直连为基准，并剔除近航点区间",
                 2,2,sharex=True)
    for ax,title in zip(axs.flat,["三维偏差","航段横向偏离","水平与垂直误差","航段高度偏离"]):
        subhead(ax,title)
        time_axis(ax,d,"m")
    t=d.wt-d.start
    xyz=np.linalg.norm(d.err,axis=1)
    axs[0,0].plot(t,xyz,color=blue,lw=1.2,label="真值至下发参考")
    if len(xyz):
        p90 = float(np.percentile(xyz, 90))
        axs[0,0].axhline(p90, ls="--", color=muted, lw=.9, label=f"p90 {p90:.2f} m")
    legend(axs[0,0],loc="upper right")
    axs[1,0].plot(t,np.linalg.norm(d.err[:,:2],axis=1),color=teal,lw=1.2,label="水平")
    axs[1,0].plot(t,np.abs(d.err[:,2]),color=orange,lw=1.2,label="垂直")
    legend(axs[1,0],loc="upper right",ncol=2)
    for t,x,z in route_errors(d):
        axs[0,1].plot(t,x,color=blue,lw=1.35)
        axs[1,1].plot(t,z,color=orange,lw=1.35)
    for ax,key in [(axs[0,1],"cross_track_m"),(axs[1,1],"altitude_error_m")]:
        stats = d.report.get("path", {}).get(key)
        if stats:
            p90 = stats["p90"]
            ax.axhline(p90, color=muted, ls="--", lw=.9, label=f"p90 {p90:.2f} m")
            legend(ax, loc="upper right")
    for ax in axs[0,:]: ax.set_xlabel("")
    return fig


def velocity(d):
    subtitle = "速度按实际下发时刻对齐，速度与加速度分量使用世界 ENU 坐标。"
    ranked = d.report.get("path", {}).get("midleg_speed_descending_mps")
    if ranked:
        floors = " / ".join(f"{ranked[f'top{p}_min']:.2f}" for p in (10, 50, 90))
        subtitle = (f"航段中段水平真值速度由高到低。峰值 {ranked['peak']:.2f} m/s，"
                    f"最快 10% / 50% / 90% 的速度下限为 {floors} m/s。")
    fig,axs=page(d.label+" · 速度与 PVA",subtitle,2,2,sharex=True)
    for ax,title,unit in zip(axs.flat,["水平速度模","垂直速度","东、北速度分量","参考加速度"],
                             ["m/s","m/s","m/s","m/s²"]):
        subhead(ax,title)
        time_axis(ax,d,unit)
    tv=d.t[d.tw]-d.start
    t=d.wt-d.start
    v=d.v[d.tw]
    cmd=d.wire[:,3:6]
    axs[0,0].plot(tv,np.linalg.norm(v[:,:2],axis=1),color=blue,lw=1.35,label="真值")
    axs[0,0].plot(t,np.linalg.norm(cmd[:,:2],axis=1),color=orange,lw=1.1,label="下发")
    axs[0,0].axhline(2.,color=muted,ls=":",lw=.85,label="2 m/s 配置值")
    legend(axs[0,0],loc="lower right",ncol=3)
    axs[0,1].plot(tv,v[:,2],color=blue,lw=1.15,label="真值")
    axs[0,1].plot(t,cmd[:,2],color=orange,lw=1.03,label="下发")
    legend(axs[0,1],loc="lower right",ncol=2)
    for i,name,color in [(0,"东",blue),(1,"北",teal)]:
        axs[1,0].plot(tv,v[:,i],color=color,lw=1.2,label=f"{name}向真值")
        axs[1,0].plot(t,cmd[:,i],color=color,lw=.85,alpha=.72,ls="--",label=f"{name}向下发")
    legend(axs[1,0],loc="lower right",ncol=2)
    axs[1,1].plot(t,np.linalg.norm(d.wire[:,6:8],axis=1),color=orange,lw=1.25,label="水平模")
    axs[1,1].plot(t,d.wire[:,8],color=plum,lw=1.,label="垂直分量")
    legend(axs[1,1],loc="lower right",ncol=2)
    for ax in axs[0,:]: ax.set_xlabel("")
    return fig



def plot_heading_trace(ax, time, angle, **style):
    degrees = (np.degrees(angle) + 180.) % 360. - 180.
    # Break the line at the compass wrap rather than draw a turn through North.
    degrees[1:][np.abs(np.diff(degrees)) > 180.] = np.nan
    ax.plot(time, degrees, **style)


def heading(d):
    fig, axs = page(d.label + " · 机头朝向与地速方向",
                    "北为 0°，东为 +90°。地速方向和偏角仅在真值水平速度大于 0.50 m/s 时绘制。",
                    2, 1, sharex=True)
    angles, error = axs[:, 0]
    time_axis(angles, d, "罗盘角 (°)", full=True)
    time_axis(error, d, "偏角 (°)", full=True)
    angles.set_xlabel("")
    subhead(angles, "真值机头、实际下发航向与地速方向")
    subhead(error, "真值机头朝向 − 地速方向")
    for ax in (angles, error):
        ax.set_ylim(-187, 187)
        ax.set_yticks([-180, -90, 0, 90, 180])
    error.axhline(0, color=muted, lw=.8, ls=":")

    try:
        stamp, w, x, y, z, east, north = columns(
            d.run / "tap.csv", ["t_sim_us", "qw", "qx", "qy", "qz", "ve", "vn"]).T
    except (OSError, ValueError, KeyError):
        error.text(.02, .90, "本次真值记录缺少机头姿态或速度", transform=error.transAxes, va="top")
    else:
        stamp = stamp * 1e-6
        in_flight = (stamp >= d.start) & (stamp <= d.stop)
        t = stamp[in_flight] - d.start
        # The quaternion rotates body FRD into NED; use the body-forward axis.
        forward_n = (w * w + x * x - y * y - z * z)[in_flight]
        forward_e = (2. * (x * y + w * z))[in_flight]
        yaw = np.where(np.hypot(forward_n, forward_e) > 1e-9,
                       np.arctan2(forward_e, forward_n), np.nan)
        ve, vn = east[in_flight], north[in_flight]
        course = np.where(np.hypot(ve, vn) > .5, np.arctan2(ve, vn), np.nan)
        plot_heading_trace(angles, t, yaw, color=blue, lw=1.4, label="真值机头")
        plot_heading_trace(angles, t, course, color=teal, lw=1.1, ls="--", label="真值地速方向")
        delta = (yaw - course + np.pi) % (2. * np.pi) - np.pi
        plot_heading_trace(error, t, delta, color=blue, lw=1.25)
        valid = np.isfinite(delta)
        if valid.any():
            p50, p90 = np.percentile(np.abs(np.degrees(delta[valid])), [50, 90])
            error.text(.02, .92, f"绝对偏角  P50 {p50:.1f}°   P90 {p90:.1f}°",
                       transform=error.transAxes, va="top", color=ink)
        else:
            error.text(.02, .92, "无满足速度门槛的真值样本", transform=error.transAxes, va="top")

    try:
        stamp, yaw_cmd = columns(d.run / "setpoints.csv", ["wire_tx_mono_us", "yaw_cmd"]).T
    except (OSError, ValueError, KeyError):
        angles.text(.02, .92, "本次记录缺少下发航向", transform=angles.transAxes, va="top")
    else:
        wall, sim = np.array([(wall, t) for _, t, wall in d.phases]).T
        sent = np.interp(stamp * 1e-6, wall, sim, left=np.nan, right=np.nan)
        guided = (sent >= d.start) & (sent <= d.end)
        plot_heading_trace(angles, sent[guided] - d.start, yaw_cmd[guided],
                           color=orange, lw=1.05, label="实际下发航向")
    if angles.get_legend_handles_labels()[0]:
        legend(angles, loc="upper right", ncol=3)
    return fig


def estimates(d):
    fig,axs=page(d.label+" · LIO 与飞控状态","LIO 经飞行使用的外参进入世界系；FCU 曲线按遥测接收时刻对齐",2,2,sharex=True)
    for ax,name in zip(axs.flat,["东向位置偏差","北向位置偏差","高度偏差","下发参考与真值的高度差"]):
        time_axis(ax,d,"m")
        subhead(ax,name)
        ax.axhline(0,color=muted,lw=.7,ls=":")
    l_err=d.lp-interp(d.lt,d.t,d.p)
    f_err=d.fp-interp(d.ft,d.t,d.p)
    for i,ax in enumerate([axs[0,0],axs[0,1],axs[1,0]]):
        ax.plot(d.lt-d.start,l_err[:,i],color=blue,lw=1.1,label="LIO − 真值")
        ax.plot(d.ft-d.start,f_err[:,i],color=teal,lw=1.0,label="FCU − 真值")
    legend(axs[0,0],loc="best",ncol=2)
    ax=axs[1,1]
    ax.plot(d.wt-d.start,-d.err[:,2],color=orange,lw=1.3,label="参考 − 真值")
    ax.plot(d.wt-d.start,d.wire[:,2]-d.fcu_on_wire[:,2],color=plum,lw=.92,label="参考 − FCU")
    legend(ax,loc="best")
    for ax in axs[0,:]: ax.set_xlabel("")
    return fig


def visits(d):
    count=len(d.target)
    reached={i: h for i, h in enumerate(d.hits)}
    phases = {name: stamp for name, stamp, _ in d.phases}
    ncols = min(4, count)
    nrows = int(np.ceil(count / ncols))
    fig,axs=page(d.label+" · 航点与转弯细节","包含首次评分命中和实际换点前后的航迹，虚线圆表示评分半径",
                 nrows,ncols)
    fig.set_size_inches(12.8, max(8.2, 2.4 * nrows + 3.4))
    fig.subplots_adjust(left=.09,right=.965,wspace=.34,top=.79,bottom=.135,hspace=.6)
    radius=d.report.get("waypoints", {}).get("radius_m", .50)
    for i,ax in enumerate(axs.flat):
        if i>=count:
            ax.set_visible(False)
            continue
        h = reached.get(i)
        target = d.target[i]
        time = h["time_s"] if h else np.nan
        switch = phases.get(f"leg{i + 2}") if 0 < i < count - 1 else None
        start, end = time - 1.4, time + 1.4
        if switch is not None:
            start = min(switch - 2.5, start) if h else switch - 2.5
            end = max(switch + 1.6, end) if h else switch + 1.6
        tr = (d.t >= start) & (d.t <= end) & d.tw
        re = (d.wt >= start) & (d.wt <= end)
        t1=max(0,i-1); t2=min(len(d.target),i+2)
        xy=d.target[t1:t2,:2]
        ax.plot(*xy.T,"--",color=muted,lw=1,label="航段")
        ax.add_patch(Circle(target[:2],radius,fill=False,ls=":",edgecolor=muted,lw=.9))
        ax.plot(*d.wire[re,:2].T,color=orange,lw=1.45,label="下发")
        ax.plot(*d.p[tr,:2].T,color=blue,lw=1.55,label="真值")
        if h:
            nearest = interp(np.array([time]), d.t, d.p)[0]
            ax.scatter(*nearest[:2], s=22, color=blue, zorder=6)
        if switch is not None:
            at_switch = interp(np.array([switch]), d.t, d.p)[0]
            ax.scatter(*at_switch[:2], marker="x", s=34, color=ink, zorder=7, label="换点")
        ax.scatter(*target[:2],s=26,facecolor="white",edgecolor=ink,zorder=5)
        pos=1.23 if ncols==4 else 1.33
        ax.set_xlim(target[0]-pos,target[0]+pos)
        ax.set_ylim(target[1]-pos,target[1]+pos)
        ax.set_aspect("equal")
        ax.tick_params(labelsize=7)
        ax.set_xlabel("东向 (m)",fontsize=8)
        if i%ncols==0: ax.set_ylabel("北向 (m)",fontsize=8)
        detail = f"{h['error_m']:.2f} m" if h else "未命中"
        subhead(ax, f"航点 {i+1}   {detail}")
    items = {}
    for ax in axs.flat:
        handles, labels = ax.get_legend_handles_labels()
        items.update(zip(labels, handles))
    fig.legend(items.values(), items.keys(), loc="lower center", bbox_to_anchor=(.5,.062), ncol=len(items))
    return fig


def timing(d):
    fig,axs=page(d.label+" · 分段耗时","按该趟历史录制复算；准备时间从 supervisor 的 preflight 事件开始计时",2,1)
    fig.subplots_adjust(hspace=.62)
    ax=axs[0,0]
    chunks=[("准备", next(w for name,_,w in d.phases if name=="takeoff") - d.preflight,muted),
            ("起飞",d.first-d.start,teal),("航线",d.end-d.first,blue),("降落",d.stop-d.end,orange)]
    elapsed=0
    for name,duration,color in chunks:
        ax.barh([0],[duration],left=elapsed,color=color,height=.47)
        if duration > 0.2:
            ax.text(elapsed+duration/2,0,f"{name}\n{duration:.1f} s",ha="center",va="center",fontsize=9,color="white")
        elapsed+=duration
    ax.set_xlim(0,elapsed*1.025)
    ax.set_yticks([])
    ax.set_xlabel("启动 preflight 后 (s)")
    subhead(ax,"阶段时长")
    ax=axs[1,0]
    times=np.array([h["time_s"] for h in d.hits])
    observed=np.full(len(d.target)-1, np.nan)
    observed[:max(0,len(times)-1)]=np.diff(times)
    ideal=np.linalg.norm(np.diff(d.target,axis=0),axis=1)/2
    x=np.arange(len(observed))
    ax.bar(x-.18,observed,width=.36,color=blue,label="真值到点间隔")
    ax.bar(x+.18,ideal,width=.36,color="#a7bed8",label="直连距离 ÷ 2 m/s")
    ax.set_xticks(x,[f"{i+1} → {i+2}" for i in x])
    ax.set_xlabel("航点")
    ax.set_ylabel("s")
    subhead(ax,"实际航点间隔")
    legend(ax,loc="upper left",ncol=2)
    return fig


def rectangles(world):
    for x, y, h, low, high in world.boxes:
        yield x, y, h, h, 0., low, high
    for x, y, h, yaw, low, high in world.obbs:
        yield x, y, h, h, yaw, low, high
    yield from getattr(world, "rect_prisms", ())


def distance_field(world, z, xs, ys, edge):
    """只在每个有限高度障碍附近计算切片距离，足以绘制两条膨胀线。"""
    sdf = np.full((len(ys), len(xs)), edge)
    blocks = [(x, y, hx, hy, yaw, low, high, False)
              for x, y, hx, hy, yaw, low, high in rectangles(world)]
    blocks.extend((x, y, r, r, 0., low, high, True)
                  for x, y, r, low, high in world.pillars)
    for x, y, hx, hy, yaw, low, high, round_column in blocks:
        dz = max(low - z, z - high)
        if dz >= edge:
            continue
        reach = np.hypot(hx, hy) + edge
        i, j = xs.searchsorted([x - reach, x + reach])
        k, l = ys.searchsorted([y - reach, y + reach])
        if i == j or k == l:
            continue
        dx, dy = xs[None, i:j] - x, ys[k:l, None] - y
        if round_column:
            inside = np.hypot(dx, dy) - hx
            outside = np.maximum(inside, 0)
        else:
            c, s = np.cos(yaw), np.sin(yaw)
            u, v = np.abs(c * dx + s * dy) - hx, np.abs(-s * dx + c * dy) - hy
            inside = np.maximum(u, v)
            outside = np.hypot(np.maximum(u, 0), np.maximum(v, 0))
        signed = np.hypot(outside, max(dz, 0)) + np.minimum(np.maximum(inside, dz), 0)
        sdf[k:l, i:j] = np.minimum(sdf[k:l, i:j], signed)
    return sdf


def heat_map(d):
    inflation = d.inflation
    radius = d.radius
    outer = max(radius, inflation) if inflation is not None else radius
    fig, axs = page(d.label + " · 障碍净空与膨胀分布",
                    "底色为任务高度处的障碍净空切片。紫色虚线为下发规划，真值轨迹颜色及红叉依据三维机体净空。")
    ax = axs[0, 0]
    wire_xy = d.wire[:, :2]
    all_xy = np.vstack((d.target[:, :2], wire_xy[np.isfinite(wire_xy).all(axis=1)], d.p[d.cw, :2]))
    low = all_xy.min(axis=0) - 2.
    high = all_xy.max(axis=0) + 2.
    xs = np.linspace(low[0], high[0], max(84, int((high[0] - low[0]) / .055)))
    ys = np.linspace(low[1], high[1], max(84, int((high[1] - low[1]) / .055)))
    field = distance_field(d.world, float(np.median(d.target[:, 2])), xs, ys, outer + .35)
    palette = LinearSegmentedColormap.from_list("pillar-distance",
                                               ["#142131", "#233242", "#86552d", "#c45c72"])
    gx, gy = xs, ys
    if d.code == "straight":
        gx, gy, field = ys, xs, field.T
    ax.pcolormesh(gx, gy, np.exp(-np.maximum(field, 0.) / .29), shading="auto",
                  cmap=palette, vmin=0, vmax=1, rasterized=True)
    contours = [(radius, "#ff879a", (0, (3, 3)), .8)]
    if inflation is not None and inflation != radius:
        contours.append((inflation, "#f1bc60", ":", .75))
    for level, color, style, width in contours:
        if field.min() < level < field.max():
            ax.contour(gx, gy, field, levels=[level], colors=[color],
                       linestyles=[style], linewidths=[width], zorder=2)
    xy = draw_map(ax, d, heat=True)
    q = d.p[d.cw][int(np.argmin(d.margin)), :2]
    if np.isfinite(d.margin).any():
        ax.scatter(*xy(q), facecolors="none", edgecolors="white", s=53, lw=1.0, zorder=9)
    ax.set_xlim(gx[0], gx[-1])
    ax.set_ylim(gy[0], gy[-1])
    ax.grid(False)
    ax.set_facecolor("#142131")
    ax.set_aspect("auto" if d.code == "straight" else "equal")
    handles, _ = ax.get_legend_handles_labels()
    handles.extend([
        plt.Line2D([], [], color="#51b7d9", lw=2, label="仿真真值（净空充足）"),
        plt.Line2D([], [], color="#e9883a", lw=2, label="仿真真值（靠近障碍）"),
        plt.Line2D([], [], color="#ec5579", marker="x", ls="none", label="真值接触样本"),
        plt.Line2D([], [], color="#eb7e8d", ls="--", label=f"机体轮廓 +{radius:g} m"),
    ])
    if inflation is not None:
        same = "（与机体线重合）" if inflation == radius else ""
        handles.append(plt.Line2D([], [], color="#d39b37", ls=":", label=f"地图名义膨胀距离 {inflation:.2f} m{same}"))
    fig.subplots_adjust(bottom=.20)
    fig.legend(handles=handles, ncol=4, loc="lower center", bbox_to_anchor=(.5, .050))
    ax.set_title(f"最小机体净空 {d.margin.min():+.3f} m    ·    接触样本 {np.count_nonzero(d.margin <= 0)}",
                 loc="left", fontsize=11)
    return fig


def locally_aligned_reference(d):
    """Express the sent body's relative reference at the simultaneous truth pose (offline)."""
    attitudes = []
    valid = ((d.wt >= d.lt[0]) & (d.wt <= d.lt[-1]) &
             (d.wt >= d.t[0]) & (d.wt <= d.t[-1]) & np.isfinite(d.wire[:, :3]).all(axis=1))
    for filename, clock in (("lio.csv", "t_us"), ("tap.csv", "t_sim_us")):
        data = columns(d.run / filename, [clock, "qw", "qx", "qy", "qz"])
        data = data[np.isfinite(data).all(axis=1) & (np.linalg.norm(data[:, 1:], axis=1) > 1e-8)]
        stamps, rows = np.unique(data[:, 0] * 1e-6, return_index=True)
        if len(stamps) < 2:
            raise ValueError("synchronized attitude series unavailable")
        quats = data[rows, 1:]
        attitudes.append((stamps, quats / np.linalg.norm(quats, axis=1, keepdims=True)))
        valid &= (d.wt >= stamps[0]) & (d.wt <= stamps[-1])
    ts = d.wt[valid]
    if not len(ts):
        raise ValueError("no shared pose interval")
    rotations = []
    for stamps, quats in attitudes:
        left = np.clip(np.searchsorted(stamps, ts) - 1, 0, len(stamps) - 2)
        fraction = (ts - stamps[left]) / (stamps[left + 1] - stamps[left])
        rotations.append(_R_from_q_batch(_q_nlerp(quats[left], quats[left + 1], fraction[:, None])))
    estimated = d.world_from_lio @ rotations[0]
    actual = frames.P_NED_ENU @ rotations[1] @ frames.F_FRD_FLU
    delta = d.wire[valid, :3] - interp(ts, d.lt, d.lp)
    ref_from_body = np.einsum("nji,nj->ni", estimated, delta)
    return ts, interp(ts, d.t, d.p) + np.einsum("nij,nj->ni", actual, ref_from_body)


def clear_plot(d):
    fig, axs = page(d.label + " · 机体净空",
                    f"真值与下发均对同一份障碍几何扣除 {d.radius:g} m 包络。点线用同期 LIO 和真值位姿重新对齐下发参考，仅供离线诊断。",
                    1, 2, gridspec_kw={"width_ratios": [1.6, 1]})
    fig.subplots_adjust(bottom=.17)
    left = axs[0, 0].get_subplotspec().subgridspec(2, 1, hspace=.65)
    axs[0, 0].remove()
    overview, detail = [fig.add_subplot(left[i]) for i in range(2)]
    time, pos = d.t[d.cw], d.p[d.cw]
    i = int(np.argmin(d.margin))
    traces = [(time, d.margin, "仿真真值（评分）", blue, "-")]
    wire = d.wire[:, :3]
    finite = np.isfinite(wire).all(axis=1)
    if finite.any():
        obstacles, walls = clearance_samples(wire[finite], d.world, d.radius)
        traces.append((d.wt[finite], np.minimum(obstacles, walls), "下发参考（固定 W 系）", orange, "--"))
    try:
        ts, aligned = locally_aligned_reference(d)
    except (OSError, ValueError, KeyError, IndexError):
        aligned = None
    else:
        obstacles, walls = clearance_samples(aligned, d.world, d.radius)
        traces.append((ts, np.minimum(obstacles, walls), "下发参考（同期位姿对齐）", plum, ":"))
    hit = d.margin <= 0
    for ax, full in ((overview, True), (detail, False)):
        for stamp, values, label, color, style in traces:
            visible = np.ones(len(stamp), dtype=bool) if full else np.abs(stamp - time[i]) <= 1.3
            ax.plot(stamp[visible] - d.start, values[visible], label=label, color=color, ls=style,
                    lw=1.5 if full else 1.8)
        near = hit if full else hit & (np.abs(time - time[i]) <= 1.3)
        if near.any():
            ax.scatter(time[near] - d.start, d.margin[near], s=7, color=red, zorder=5)
        ax.axhline(0, color=red, lw=.75)
        time_axis(ax, d, "净空 (m)", full=True)
    subhead(overview, "起飞至落地")
    subhead(detail, f"真值最近处  ·  起飞后 {time[i]-d.start:.2f} s")
    detail.set_xlim(time[i] - d.start - 1.3, time[i] - d.start + 1.3)
    detail.axvline(time[i] - d.start, color=muted, lw=.8)
    ax = axs[0, 1]
    xy = draw_map(ax, d, close=pos[i, :2])
    ax.scatter(*xy(pos[i, :2]), s=55, color=blue, edgecolor="white", lw=.8, zorder=10)
    markers = [(d.wt, wire, orange)]
    if aligned is not None:
        markers.append((ts, aligned, plum))
    for stamp, series, color in markers:
        if len(stamp) >= 2 and stamp[0] <= time[i] <= stamp[-1]:
            same_time = interp(np.array([time[i]]), stamp, series[:, :2])[0]
            ax.scatter(*xy(same_time), s=50, marker="x", color=color, lw=1.6, zorder=10)
    subhead(ax, f"真值最小净空 {d.margin[i]:+.3f} m  ·  标记为同一时刻")
    handles, labels = overview.get_legend_handles_labels()
    fig.legend(handles, labels, loc="lower center", bbox_to_anchor=(.5, .052), ncol=3)
    return fig



def sections_plot(d):
    groups = {}
    for x, y, hx, hy, yaw, low, high in d.world.rect_prisms:
        groups.setdefault((x, y), []).append((hx, hy, low, high))
    examples = sorted(groups.items(), key=lambda item: (
        -len({(row[0], row[1]) for row in item[1]}), -len(item[1])))[:3]
    fig, axes = page(d.label + " · 分段柱体剖面",
                     "每段使用实际射线模型的矩形长宽；截面尺寸取柱体自身坐标。", 1, len(examples))
    for ax, ((east, north), segments) in zip(axes[0], examples):
        for hx, hy, low, high in segments:
            color = blue if hx == .10 else teal
            ax.add_patch(Rectangle((-hx, low), 2 * hx, high - low, facecolor=color,
                                   edgecolor="white", alpha=.86))
            ax.text(.205, .5 * (low + high), f"{2 * hx:.2f} × {2 * hy:.2f}",
                    color=ink, ha="left", va="center", fontsize=8)
        ax.set_xlim(-.22, .55)
        ax.set_ylim(0, max(row[-1] for row in segments) + .22)
        ax.set_xlabel("局部 X (m)")
        ax.set_ylabel("高度 (m)")
        subhead(ax, f"东 {east:.2f} m   北 {north:.2f} m")
    return fig


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", type=Path, required=True)
    parser.add_argument("--world", type=Path)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    output = args.out or args.run / "figures"
    output.mkdir(parents=True, exist_ok=True)
    try:
        data = load(args.run, args.world)
    except (OSError, ValueError, KeyError, StopIteration) as exc:
        parser.exit(2, f"飞行图缺少必要录制  {exc}\n")
    font = apply_font(verbose=False)
    plt.rcParams.update({"font.family": font, "font.size": 10, "text.color": ink,
                         "axes.labelcolor": muted, "axes.edgecolor": "#b7c4d4",
                         "xtick.color": muted, "ytick.color": muted, "axes.grid": True,
                         "grid.color": grid, "grid.linewidth": .62, "axes.axisbelow": True,
                         "legend.frameon": False, "legend.fontsize": 9, "savefig.facecolor": "white"})
    families = [
        ("01-map-and-route", "地图与航迹", mapping),
        ("02-position-and-altitude", "位置与高度", position),
        ("03-tracking-error", "跟踪误差", tracking),
        ("04-velocity-and-pva", "速度与 PVA", velocity),
        ("05-lio-and-ekf", "LIO 与飞控状态", estimates),
        ("06-waypoint-detail", "航点与转弯", visits),
        ("07-clearance", "机体净空", clear_plot),
        ("08-phase-timing", "分段耗时", timing),
        ("09-obstacle-inflation", "障碍净空与膨胀分布", heat_map),
    ]
    if len(getattr(data.world, "rect_prisms", ())):
        families.append(("10-pillar-sections", "分段柱体剖面", sections_plot))
    families.append(("11-heading-and-course", "机头朝向与地速方向", heading))
    cards = []
    for key, name, create in families:
        fig = create(data)
        fig.text(.087, .027, f"{data.tag}  ·  {data.name}", color=muted, fontsize=8)
        filename = key + ".png"
        fig.savefig(output / filename, dpi=145)
        plt.close(fig)
        cards.append(f'<a href="{filename}"><img loading="lazy" src="{filename}" alt="{name}"><b>{name}</b></a>')
    status = {"pass": "通过", "fail": "未通过", "insufficient_data": "数据不完整"}.get(
        data.report.get("status"), "未评分")
    page_title = escape(data.label + " · " + data.tag)
    body = """<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>{title}</title><style>
body{{font-family:system-ui,sans-serif;max-width:1260px;margin:2rem auto;padding:0 1rem;background:#f3f6fa;color:#17263a}}
h1{{margin-bottom:.4rem}} p{{color:#536784}} main{{display:grid;grid-template-columns:repeat(auto-fit,minmax(290px,1fr));gap:16px}}
a{{display:block;background:white;color:inherit;text-decoration:none;border:1px solid #d7e1ef;border-radius:8px;overflow:hidden}}
a:focus-visible{{outline:3px solid #1773bf}} img{{width:100%;display:block}} b{{display:block;padding:.5rem .8rem .8rem}}
</style><h1>{title}</h1><p>{status} · {world}</p><main>{cards}</main></html>
"""
    (output / "index.html").write_text(body.format(title=page_title, status=status,
                                                   world=escape(data.name), cards="".join(cards)),
                                       encoding="utf-8")
    print(f"飞行图册  {output / 'index.html'}")


if __name__ == "__main__":
    main()
