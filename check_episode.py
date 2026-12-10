"""
检查一个采集的 HDF5 文件，确认转换前需要知道的几件事：
  1. 真实采样帧率
  2. action 和 lowdim（状态）是什么关系：是同一时刻的值，还是"下一时刻的状态"
  3. 图片用什么格式压缩，能否正常解码，颜色是否正确（会存几张 png 供肉眼检查）

用法：
  /home/imitation/Pi-0.5/openpi/.venv/bin/python check_episode.py 某个episode.hdf5
"""
import io
import sys
from pathlib import Path

import h5py
import numpy as np
from PIL import Image


def to_bytes(x):
    if isinstance(x, (bytes, bytearray)):
        return bytes(x)
    return np.asarray(x).tobytes()


def main(path):
    out_dir = Path("check_output")
    out_dir.mkdir(exist_ok=True)
    with h5py.File(path, "r") as f:
        n = f["action"].shape[0]
        print(f"帧数: {n}")
        print(f"attrs 里的 capture_fps: {f.attrs.get('capture_fps')}")

        # ---------- 1. 真实帧率 ----------
        print("\n[1] 真实帧率（按各时间戳的相邻间隔算）")
        for key in ["trigger_image", "append_wall_time", "joint_state", "wrist_right_image"]:
            k = f"timestamps/{key}"
            if k not in f:
                continue
            t = f[k][:]
            d = np.diff(t)
            print(f"  {key:20s} 中位间隔 {np.median(d)*1000:7.2f} ms -> 约 {1/np.median(d):6.1f} 帧/秒;"
                  f" 最小 {d.min()*1000:.1f} ms, 最大 {d.max()*1000:.1f} ms, 总时长 {t[-1]-t[0]:.2f} s")

        # ---------- 2. action 和状态的关系 ----------
        print("\n[2] action 与 observations/lowdim 的关系")
        act = f["action"][:]
        low = f["observations/lowdim"][:]
        print(f"  action 形状 {act.shape}, lowdim 形状 {low.shape}")
        if "observations/joint_state" in f:
            rebuilt = np.concatenate([f["observations/joint_state"][:],
                                      f["observations/end_pose"][:],
                                      f["observations/gripper"][:]], axis=1)
            print(f"  lowdim == joint_state+end_pose+gripper 拼接? 最大差 {np.abs(rebuilt-low).max():.6g}")
        if act.shape == low.shape:
            for lag in range(0, 4):
                diff = np.abs(act[: n - lag] - low[lag:]).mean(axis=0)
                print(f"  action[t] vs lowdim[t+{lag}] 各维平均差: {np.array2string(diff, precision=4, suppress_small=True)}")
        print("  各维最小值:", np.array2string(act.min(0), precision=3, suppress_small=True))
        print("  各维最大值:", np.array2string(act.max(0), precision=3, suppress_small=True))

        # ---------- 3. 图片 ----------
        print("\n[3] 图片")
        for cam in f["observations/images"].keys():
            ds = f[f"observations/images/{cam}"]
            raw = to_bytes(ds[0])
            head = raw[:4].hex()
            kind = "JPEG" if raw[:2] == b"\xff\xd8" else "PNG" if raw[:4] == b"\x89PNG" else "未知"
            img = np.array(Image.open(io.BytesIO(raw)).convert("RGB"))
            print(f"  {cam}: 每帧约 {len(raw)/1024:.0f} KB, 文件头 {head} ({kind}), 解码后形状 {img.shape}")
            for idx in [0, n // 2]:
                im = np.array(Image.open(io.BytesIO(to_bytes(ds[idx]))).convert("RGB"))
                p = out_dir / f"{cam}_{idx:04d}.png"
                Image.fromarray(im).save(p)
            print(f"    已保存 {out_dir}/{cam}_0000.png 等，打开看看颜色是否正常（比如红色物体是不是红的）")


if __name__ == "__main__":
    main(sys.argv[1])
