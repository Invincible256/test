# -*- coding: utf-8 -*-
"""
筛选遥操作抖动数据（类似 20261222_164442_episode_005 的 episode）

用法:
    python find_shaky_episodes.py /path/to/dataset.zarr
    python find_shaky_episodes.py a.zarr b.zarr -o shaky_report     # 多个 zarr 一起筛
    python find_shaky_episodes.py dataset.zarr --no-plot            # 只出表格

依赖: numpy, zarr（画图另需 matplotlib）。只读取轨迹，不读图像，不修改原数据。

输出（默认在 ./shaky_report/）:
    suspects.csv      需要人工检查的 episode，最可疑的在最前
    all_episodes.csv  全部 episode 的指标和排名
    page_XX.png       全部 episode 的曲线，按可疑程度排序，方便先看图再决定是否 replay

三个判据，都在"抓取阶段"（夹爪开始闭合前 1.5s 到闭合后 1s）内计算:
    来回次数  末端 xyz 往返晃动的次数，只计 3~40mm 的往返（更大的视为正常动作）
    晃动幅度  末端位置减去自身平滑曲线后的 RMS (mm)
    闭合时长  夹爪从开始闭合到完全闭合的时间 (s)，抖动时操作者往往迟迟合不上
超过 2 项及以上 = 高度疑似，超过 1 项 = 疑似。
"""
import argparse
import csv
import os
import sys

import numpy as np

# 默认阈值取自 5 条已 replay 的数据: 005（坏）与其它 4 条（好）中最差值的中间。
# 样本很少，请结合排名和曲线图判断，必要时用命令行参数调整。
DEFAULT_TURNS = 15
DEFAULT_WOBBLE = 3.6
DEFAULT_CLOSE = 1.1

PRE_S, POST_S = 1.5, 1.0            # 抓取窗口: 闭合开始前 / 闭合完成后 (s)
SWING_MIN, SWING_MAX = 3.0, 40.0    # 计为晃动的往返幅度 (mm)
SMOOTH_S = 0.15                     # 平滑用高斯核的 sigma (s)


def smooth(x, sigma):
    """逐列高斯平滑，边界做奇延拓，避免端点处产生假晃动。"""
    r = min(int(4 * sigma + 0.5), len(x) - 1)
    if r < 1:
        return x.copy()
    k = np.exp(-0.5 * (np.arange(-r, r + 1) / sigma) ** 2)
    k /= k.sum()
    p = np.concatenate([2 * x[0] - x[r:0:-1], x, 2 * x[-1] - x[-2:-r - 2:-1]])
    return np.stack([np.convolve(p[:, i], k, "valid") for i in range(x.shape[1])], 1)


def count_turns(y):
    """一维信号中幅度在 [SWING_MIN, SWING_MAX] 内的往返次数。"""
    pivots, ext, d = [y[0]], y[0], 0
    for v in y[1:]:
        if d == 0:
            if abs(v - pivots[0]) >= SWING_MIN:
                d, ext = np.sign(v - pivots[0]), v
        elif (v - ext) * d > 0:
            ext = v
        elif (ext - v) * d >= SWING_MIN:
            pivots.append(ext)
            d, ext = -d, v
    pivots.append(ext)
    swing = np.abs(np.diff(pivots))
    if len(swing) < 2:
        return 0
    return int((np.minimum(swing[1:], swing[:-1]) <= SWING_MAX).sum())


def find_grasp(g):
    """返回 (开始闭合帧, 完全闭合帧, 闭合次数)；夹爪没有闭合过则返回 None。"""
    hi, lo = g.max(), g.min()
    if hi - lo < 0.005:                         # 行程不足 5mm
        return None
    i = int(np.argmax(g > lo + 0.9 * (hi - lo)))  # 先张开（开头可能是半开）
    below = np.flatnonzero(g[i:] < (hi + lo) / 2)
    if len(below) == 0:
        return None
    c = i + int(below[0])
    a = c
    while a > i and g[a] < hi - 0.03 * (hi - lo):
        a -= 1
    # 这一次闭合的最小开度: 只看到重新张开为止
    up = np.flatnonzero(g[c:] > lo + 0.7 * (hi - lo))
    stop = c + int(up[0]) if len(up) else len(g)
    closed = g[c:stop].min()
    b = c
    while b < stop - 1 and g[b] > closed + 0.03 * (hi - closed):
        b += 1
    # 闭合次数（带滞回）
    n, is_open = 0, True
    for v in g[i:]:
        if is_open and v < lo + 0.3 * (hi - lo):
            n, is_open = n + 1, False
        elif not is_open and v > lo + 0.7 * (hi - lo):
            is_open = True
    return a, b, n


def analyze(x, t, fps, th):
    """x: (T,10) = xyz(m) + rot6d + gripper(m)。返回指标 dict。"""
    r = dict(frames=len(x), duration_s=round(len(x) / fps, 2), turns="", wobble_mm="",
             close_s="", grasp_start_s="", grasp_end_s="", n_close="", irregular_dt="", score=0.0,
             reasons=[], notes=[], window=None)
    if len(x) < fps or not np.isfinite(x).all():
        r["reasons"].append("数据过短或含 NaN/Inf")
        r["score"] = float("inf")
        return r
    if t is not None and len(t) == len(x):
        n_bad = int((np.abs(np.diff(t) * fps - 1) > 0.2).sum())
        r["irregular_dt"] = n_bad
        if n_bad:
            r["notes"].append(f"时间戳间隔异常{n_bad}处")

    p = x[:, :3] * 1000.0
    grasp = find_grasp(x[:, 9])
    if grasp is None:
        r["reasons"].append("未检测到夹爪闭合")
        a, b = 0, len(x) - 1
        w = slice(0, len(x))
    else:
        a, b, r["n_close"] = grasp
        w = slice(max(0, a - int(PRE_S * fps)), min(len(x), b + int(POST_S * fps)))
        r["close_s"] = round((b - a) / fps, 2)
        if r["n_close"] > 1:
            r["notes"].append(f"夹爪闭合{r['n_close']}次")
    r["window"] = (w.start / fps, w.stop / fps)
    r["grasp_start_s"], r["grasp_end_s"] = round(a / fps, 2), round(b / fps, 2)

    res = np.linalg.norm(p - smooth(p, SMOOTH_S * fps), axis=1)
    r["wobble_mm"] = round(float(np.sqrt((res[w] ** 2).mean())), 2)
    r["turns"] = sum(count_turns(p[w, i]) for i in range(3))

    ratios = [r["turns"] / th.turns, r["wobble_mm"] / th.wobble]
    if grasp is not None:
        ratios.append(r["close_s"] / th.close)
    r["score"] = round(float(np.mean(np.minimum(ratios, 3))), 3)   # 截断，避免单项支配排名
    if r["turns"] > th.turns:
        r["reasons"].append(f"来回晃动{r['turns']}次")
    if r["wobble_mm"] > th.wobble:
        r["reasons"].append(f"晃动幅度{r['wobble_mm']}mm")
    if grasp is not None and r["close_s"] > th.close:
        r["reasons"].append(f"夹爪闭合{r['close_s']}s")
    return r


def load(path, key):
    import zarr
    root = zarr.open(path, mode="r")
    act = root[f"data/{key}"]
    if act.ndim != 2 or act.shape[1] != 10:
        sys.exit(f"{path}: data/{key} 形状为 {act.shape}，本脚本只支持单臂 10 维 "
                 "(xyz + rot6d + gripper)")
    x = np.asarray(act[:], float)
    ends = np.asarray(root["meta/episode_ends"][:]).astype(int)

    def optional(name):
        try:
            return np.asarray(root[name][:])
        except KeyError:
            return None
    t, src, scene = optional("data/timestamp"), optional("meta/source_files"), optional("meta/scene_ids")
    fps = float(root.attrs.get("fps", 20))
    start = 0
    for i, e in enumerate(ends):
        yield dict(dataset=os.path.basename(os.path.normpath(path)), index=i, fps=fps,
                   scene=int(scene[i]) if scene is not None else "",
                   source=str(src[i]) if src is not None else f"episode_{i:03d}",
                   x=x[start:e], t=None if t is None else t[start:e])
        start = e


COLUMNS = [("rank", "排名"), ("level", "判定"), ("source", "源文件"), ("scene", "场景"),
           ("reasons", "超标项"), ("notes", "备注"), ("score", "可疑分"), ("turns", "来回次数"),
           ("wobble_mm", "晃动幅度mm"), ("close_s", "闭合时长s"), ("grasp_start_s", "开始闭合s"),
           ("grasp_end_s", "闭合完成s"), ("n_close", "闭合次数"), ("irregular_dt", "时间戳异常数"),
           ("duration_s", "总时长s"), ("frames", "帧数"), ("dataset", "数据集"), ("index", "zarr内序号")]


def write_csv(path, rows):
    with open(path, "w", newline="", encoding="utf-8-sig") as f:      # utf-8-sig: Excel 不乱码
        w = csv.writer(f)
        w.writerow([zh for _, zh in COLUMNS])
        for r in rows:
            w.writerow(["；".join(r[k]) if isinstance(r[k], list) else r[k] for k, _ in COLUMNS])


def plot(rows, out, per_page=8):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    tag = {"高度疑似": "HIGH", "疑似": "SUSPECT", "正常": "ok"}      # 图中用英文，避免缺中文字体
    for page, s in enumerate(range(0, len(rows), per_page), 1):
        chunk = rows[s:s + per_page]
        fig, ax = plt.subplots(len(chunk), 3, figsize=(18, 2.6 * len(chunk)), squeeze=False)
        for r, (a0, a1, a2) in zip(chunk, ax):
            x, fps = r["x"], r["fps"]
            T, p = np.arange(len(x)) / fps, x[:, :3] * 1000
            for i, c in enumerate("xyz"):
                a0.plot(T, p[:, i] - p[0, i], lw=1, label=c)
            a2.plot(T, x[:, 9] * 1000, "k", lw=1)
            if r["window"] and len(x) > 1:
                m = (T >= r["window"][0]) & (T < r["window"][1])
                res = p - smooth(p, SMOOTH_S * fps)
                a1.plot(T[m], res[m], lw=1)
                for a in (a0, a2):
                    a.axvspan(*r["window"], color="orange", alpha=0.15)
            a1.set_ylim(-15, 15)
            a0.set_title(f"#{r['rank']} [{tag[r['level']]}] {r['source']}  scene {r['scene']}",
                         fontsize=9, loc="left", color="k" if r["level"] == "正常" else "r")
            a1.set_title(f"grasp-phase wobble (mm): turns={r['turns']} rms={r['wobble_mm']}", fontsize=9)
            a2.set_title(f"gripper (mm): close={r['close_s']}s", fontsize=9)
            for a in (a0, a1, a2):
                a.grid(alpha=0.3)
                a.tick_params(labelsize=7)
        ax[0, 0].legend(fontsize=7)
        fig.tight_layout()
        fig.savefig(os.path.join(out, f"page_{page:02d}.png"), dpi=70)
        plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description="筛选遥操作抖动的 episode")
    ap.add_argument("zarr", nargs="+", help="一个或多个 .zarr 数据集路径")
    ap.add_argument("-o", "--out", default="shaky_report", help="输出目录")
    ap.add_argument("--key", default="action", choices=["action", "state"], help="分析哪条轨迹")
    ap.add_argument("--turns", type=float, default=DEFAULT_TURNS, help="来回次数阈值")
    ap.add_argument("--wobble", type=float, default=DEFAULT_WOBBLE, help="晃动幅度阈值 mm")
    ap.add_argument("--close", type=float, default=DEFAULT_CLOSE, help="夹爪闭合时长阈值 s")
    ap.add_argument("--no-plot", action="store_true", help="不画曲线图")
    th = ap.parse_args()

    rows = []
    for path in th.zarr:
        if not os.path.isdir(path):
            sys.exit(f"找不到数据集: {path}")
        for ep in load(path, th.key):
            rows.append({**ep, **analyze(ep["x"], ep["t"], ep["fps"], th)})
    for r in rows:
        n = len(r["reasons"])
        r["level"] = "高度疑似" if n >= 2 or r["score"] == float("inf") else "疑似" if n else "正常"
    order = {"高度疑似": 0, "疑似": 1, "正常": 2}
    rows.sort(key=lambda r: (order[r["level"]], -r["score"]))
    for i, r in enumerate(rows, 1):
        r["rank"] = i
    suspects = [r for r in rows if r["level"] != "正常"]

    os.makedirs(th.out, exist_ok=True)
    write_csv(os.path.join(th.out, "all_episodes.csv"), rows)
    write_csv(os.path.join(th.out, "suspects.csv"), suspects)

    print(f"共 {len(rows)} 条，高度疑似 {sum(r['level'] == '高度疑似' for r in rows)} 条，"
          f"疑似 {sum(r['level'] == '疑似' for r in rows)} 条\n")
    for r in suspects:
        print(f"{r['rank']:>3}  {r['level']}  {r['source']}  分数{r['score']}  "
              f"{'；'.join(r['reasons'] + r['notes'])}")
    print("\n全部数据的指标分布（中位数 / 90分位 / 最大）与阈值:")
    for k, name, lim in (("turns", "来回次数", th.turns), ("wobble_mm", "晃动幅度mm", th.wobble),
                         ("close_s", "闭合时长s", th.close)):
        v = [r[k] for r in rows if r[k] != ""]
        if v:
            print(f"  {name}: {np.median(v):.2f} / {np.percentile(v, 90):.2f} / {max(v):.2f}   阈值 {lim}")

    if not th.no_plot:
        try:
            plot(rows, th.out)
        except ImportError:
            print("\n未安装 matplotlib，跳过画图（pip install matplotlib）")
    print(f"\n结果已保存到: {os.path.abspath(th.out)}")


if __name__ == "__main__":
    main()
