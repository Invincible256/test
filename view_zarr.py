"""
查看扩散策略格式的 Zarr 数据集（replay_buffer.zarr），并把某一条演示导出成 MP4 视频。

用法（在装了 zarr 和 opencv 的环境里运行，一般就是训练用的那个环境）：
  1) 只看结构：
     python view_zarr.py 路径/replay_buffer.zarr
  2) 把第 0 条演示导出成视频（帧率填转换时用的帧率）：
     python view_zarr.py 路径/replay_buffer.zarr --episode 0 --fps 20
  3) 全部导出到 zarr_videos/ 文件夹：
     python view_zarr.py 路径/replay_buffer.zarr --all --fps 20
  4) 只导出某几个相机：
     python view_zarr.py 路径/replay_buffer.zarr --episode 0 --fps 20 --keys img_left img_right
导出的视频在 zarr_videos/ 文件夹里，叫 episode_XXX.mp4，用系统自带播放器或 VLC 打开。
"""
import argparse
from pathlib import Path

import numpy as np
import zarr


def walk(group, prefix=""):
    """打印 Zarr 里每个数组的名字、形状、类型、压缩方式。"""
    for name, arr in group.arrays():
        comp = getattr(arr, "compressor", None) or getattr(arr, "compressors", None)
        print(f"  {prefix}{name:24s} 形状 {str(arr.shape):22s} 类型 {str(arr.dtype):8s} 压缩 {comp}")
    for name, sub in group.groups():
        print(f"  {prefix}{name}/")
        walk(sub, prefix + "    ")


def is_image(arr):
    s = arr.shape
    return len(s) == 4 and (s[-1] in (1, 3) or s[1] in (1, 3))


def to_uint8_hwc(frames):
    if frames.shape[1] in (1, 3) and frames.shape[-1] not in (1, 3):  # (N,C,H,W) -> (N,H,W,C)
        frames = frames.transpose(0, 2, 3, 1)
    if frames.dtype != np.uint8:
        mx = float(frames.max()) if frames.size else 0
        frames = frames * 255.0 if mx <= 1.0 else frames
        frames = np.clip(frames, 0, 255).astype(np.uint8)
    if frames.shape[-1] == 1:
        frames = np.repeat(frames, 3, axis=-1)
    return frames


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("path")
    ap.add_argument("--episode", type=int, default=None, help="要导出的演示编号，从 0 开始")
    ap.add_argument("--fps", type=float, default=None)
    ap.add_argument("--keys", nargs="+", default=None, help="要导出的图像字段名，默认全部图像字段")
    ap.add_argument("--all", action="store_true", help="导出全部演示")
    ap.add_argument("--out-dir", default="zarr_videos", help="视频保存目录")
    ap.add_argument("--bgr", action="store_true", help="数据里存的是 BGR 顺序时加上")
    args = ap.parse_args()

    root = zarr.open(args.path, mode="r")
    print("== 结构")
    walk(root)

    ends = np.asarray(root["meta"]["episode_ends"][:])
    lens = np.diff(np.concatenate([[0], ends]))
    print(f"\n== 共 {len(ends)} 条演示，总帧数 {ends[-1] if len(ends) else 0}")
    if len(lens):
        print(f"   每条帧数：最少 {lens.min()}，最多 {lens.max()}，平均 {lens.mean():.0f}")
    for k, v in root["data"].arrays():
        if v.shape[0] != (ends[-1] if len(ends) else 0):
            print(f"   [警告] data/{k} 长度 {v.shape[0]} 和 episode_ends 最后一个值不一致")

    if args.episode is None and not args.all:
        print("\n加 --episode 编号 --fps 帧率 导出一条；加 --all --fps 帧率 全部导出")
        return
    if args.fps is None:
        raise SystemExit("导出视频需要 --fps（填转换时用的帧率）")

    data = root["data"]
    keys = args.keys or [k for k, v in data.arrays() if is_image(v)]
    if not keys:
        raise SystemExit("没找到图像字段，用 --keys 手动指定")
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    eps = range(len(ends)) if args.all else [args.episode]
    print(f"\n== 导出 {len(eps)} 条到 {out_dir}/，相机：{keys}")
    total = 0
    for ep in eps:
        total += export_episode(data, ends, ep, keys, args.fps, args.bgr, out_dir)
    print(f"\n完成，共 {len(eps)} 个视频，合计 {total / 1024 / 1024:.1f} MB，保存在 {out_dir}/")
    print("如果颜色红蓝颠倒，加 --bgr 重新导出；如果播放速度不对，说明 --fps 和转换时的帧率不一致")


def export_episode(data, ends, ep, keys, fps, bgr_in, out_dir):
    import cv2

    start = 0 if ep == 0 else int(ends[ep - 1])
    end = int(ends[ep])
    cams = [to_uint8_hwc(np.asarray(data[k][start:end])) for k in keys]
    h = min(c.shape[1] for c in cams)
    cams = [c if c.shape[1] == h else np.stack([cv2.resize(f, (int(f.shape[1] * h / f.shape[0]), h)) for f in c])
            for c in cams]
    frames = np.concatenate(cams, axis=2)  # 多个相机左右拼在一起

    out = out_dir / f"episode_{ep:03d}.mp4"
    H, W = frames.shape[1:3]
    writer = cv2.VideoWriter(str(out), cv2.VideoWriter_fourcc(*"mp4v"), fps, (W, H))
    for i, f in enumerate(frames):
        bgr = f if bgr_in else cv2.cvtColor(f, cv2.COLOR_RGB2BGR)
        bgr = np.ascontiguousarray(bgr)
        cv2.putText(bgr, f"ep {ep}  frame {i}", (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        writer.write(bgr)
    writer.release()
    size = out.stat().st_size
    print(f"  {out.name}：{end - start} 帧，{(end - start) / fps:.1f} 秒，{size / 1024 / 1024:.1f} MB")
    return size

if __name__ == "__main__":
    main()
