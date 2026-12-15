"""
把 real_20261210_movep_20hz.zarr（74 条）拆成两个新数据集：
  1) 纯净版：干净成功、默认杯子，42 条
  2) 其他：剩下的 32 条（失败/故意失误 14 + 杯子倾斜 10 + 绿杯铁杯成功 8）
新数据集都按原编号从小到大重新编号（000 开始）。原 Zarr 只读，不做任何修改。
每个新数据集旁边生成一个 _清单.txt：新编号 / 原编号 / 帧数 / 类别 / 原因。
写完后自动逐帧和原数据比对，必须完全一致。

用法（用 A2A 的环境，zarr 2.16.1）：
  /home/imitation/A2A/A2A_Flow_Matching/.venv/bin/python split_zarr.py
"""
from pathlib import Path

import numpy as np
import zarr

SRC = Path("/home/imitation/A2A/A2A_Flow_Matching/datasets/real_20261210_movep_20hz.zarr")
OUT_CLEAN = SRC.parent / "real_20261210_movep_20hz_clean42.zarr"
OUT_OTHER = SRC.parent / "real_20261210_movep_20hz_other32.zarr"
BLOCK = 256  # 每次搬运的帧数，控制内存

# ---------------- 分类（来自 data_reply.md 的人工标注） ----------------
CLEAN = (
    list(range(2, 10)) + [11, 13, 14, 19, 21]
    + [10, 22, 23] + list(range(25, 36))      # 035：夹取的面积很小，暂留在纯净版
    + list(range(36, 41)) + [42, 43, 44]
    + list(range(66, 70)) + [71, 72, 73]
)

OTHER = {
    # 失败 & 故意失误
    12: ("失败/故意失误", "夹爪斜角过大，夹取掉落，夹取失败"),
    15: ("失败/故意失误", "转向反，且杯子倒，夹取失败"),
    16: ("失败/故意失误", "转向反，斜角过大，杯子倾斜，夹取成功"),
    17: ("失败/故意失误", "转向反，夹取成功"),
    18: ("失败/故意失误", "转向反，夹取成功"),
    56: ("失败/故意失误", "夹爪故意插到机械臂，杯子倒，多次故障，夹取成功"),
    57: ("失败/故意失误", "夹爪第一次故意夹取空气，夹取成功"),
    58: ("失败/故意失误", "夹爪第一次故意夹取空气，夹取成功"),
    59: ("失败/故意失误", "夹爪插入杯内，夹取空气，夹取失败"),
    60: ("失败/故意失误", "夹爪插入杯内，两次夹取空气，夹取成功"),
    61: ("失败/故意失误", "机械臂故障，夹取失败"),
    62: ("失败/故意失误", "夹爪插入杯内，夹取空气，夹取成功"),
    63: ("失败/故意失误", "放置的位置不对，二次夹取归位"),
    70: ("失败/故意失误", "杯子内有水，夹不起来，夹取失败"),
    # 杯子倾斜
    0: ("杯子倾斜", "杯子倾斜"),
    1: ("杯子倾斜", "杯子倾斜"),
    20: ("杯子倾斜", "杯子倾斜"),
    24: ("杯子倾斜", "杯子倾斜"),
    41: ("杯子倾斜", "杯子倾斜"),
    50: ("杯子倾斜", "杯子倾斜（绿杯）"),
    53: ("杯子倾斜", "杯子倾斜（绿杯）"),
    55: ("杯子倾斜", "杯子倾斜（绿杯）"),
    64: ("杯子倾斜", "杯子倾斜"),
    65: ("杯子倾斜", "杯子倾斜"),
    # 成功，但不是默认杯子
    45: ("铁杯成功", "成功（铁杯）"),
    46: ("铁杯成功", "成功（铁杯）"),
    47: ("铁杯成功", "成功（铁杯）"),
    48: ("铁杯成功", "成功（铁杯）"),
    49: ("铁杯成功", "成功（铁杯）"),
    51: ("绿杯成功", "成功（绿杯）"),
    52: ("绿杯成功", "成功（绿杯）"),
    54: ("绿杯成功", "成功（绿杯）"),
}


def check_groups(n_src):
    clean, other = sorted(CLEAN), sorted(OTHER)
    assert len(clean) == len(set(clean)) == 42, f"纯净版应为 42 条，现在 {len(set(clean))}"
    assert len(other) == 32, f"其他应为 32 条，现在 {len(other)}"
    overlap = set(clean) & set(other)
    assert not overlap, f"两组有重复编号: {sorted(overlap)}"
    missing = set(range(n_src)) - set(clean) - set(other)
    assert not missing, f"有编号没分到任何一组: {sorted(missing)}"
    assert max(clean + other) < n_src
    return clean, other


def build(src, src_ends, eps, out_path, labels=None):
    if out_path.exists():
        raise SystemExit(f"{out_path} 已存在，先改名或删掉再运行（不会覆盖）")
    starts = np.concatenate([[0], src_ends[:-1]])
    lens = np.array([src_ends[e] - starts[e] for e in eps], dtype=np.int64)
    total = int(lens.sum())

    dst = zarr.open_group(str(out_path), mode="w-")
    dst.attrs.update(src.attrs.asdict())
    d_data = dst.create_group("data")
    d_meta = dst.create_group("meta")
    for key, arr in src["data"].arrays():
        new = d_data.create_dataset(
            key, shape=(total,) + arr.shape[1:], chunks=arr.chunks, dtype=arr.dtype,
            compressor=arr.compressor, filters=arr.filters, fill_value=arr.fill_value)
        new.attrs.update(arr.attrs.asdict())
        pos = 0
        for e in eps:
            s, t = int(starts[e]), int(src_ends[e])
            for b in range(s, t, BLOCK):
                b2 = min(b + BLOCK, t)
                new[pos:pos + (b2 - b)] = arr[b:b2]
                pos += b2 - b
        assert pos == total
    src_meta = src["meta"]["episode_ends"]
    d_meta.create_dataset("episode_ends", data=np.cumsum(lens), dtype=src_meta.dtype,
                          compressor=src_meta.compressor)

    # 清单
    lines = ["新编号\t原编号\t帧数\t时长(秒,20Hz)\t类别\t原因"]
    for i, (e, n) in enumerate(zip(eps, lens)):
        cat, why = labels[e] if labels else ("干净成功", "035 夹取的面积很小" if e == 35 else "")
        lines.append(f"{i:03d}\t{e:03d}\t{n}\t{n / 20:.1f}\t{cat}\t{why}")
    txt = out_path.with_name(out_path.stem + "_清单.txt")
    txt.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"已写入 {out_path.name}：{len(eps)} 条，{total} 帧；清单 {txt.name}")
    return dst


def verify(src, src_ends, eps, out_path):
    dst = zarr.open_group(str(out_path), mode="r")
    starts = np.concatenate([[0], src_ends[:-1]])
    d_ends = dst["meta"]["episode_ends"][:]
    d_starts = np.concatenate([[0], d_ends[:-1]])
    assert len(d_ends) == len(eps)
    for key, arr in src["data"].arrays():
        new = dst["data"][key]
        assert new.shape[0] == d_ends[-1], f"{key} 长度和 episode_ends 不一致"
        for i, e in enumerate(eps):
            s, t = int(starts[e]), int(src_ends[e])
            ds = int(d_starts[i])
            assert d_ends[i] - ds == t - s, f"新 {i} / 原 {e} 帧数不一致"
            for b in range(0, t - s, BLOCK):
                b2 = min(b + BLOCK, t - s)
                if not np.array_equal(new[ds + b:ds + b2], arr[s + b:s + b2]):
                    raise SystemExit(f"[失败] {key} 新 {i} / 原 {e} 第 {b}-{b2} 帧内容不一致")
    print(f"核对通过：{out_path.name} 每条每帧都和原数据完全一致")


def main():
    src = zarr.open_group(str(SRC), mode="r")
    src_ends = src["meta"]["episode_ends"][:]
    print(f"原数据：{len(src_ends)} 条，{src_ends[-1]} 帧，字段 {[k for k, _ in src['data'].arrays()]}")
    extra = [k for k, _ in src["meta"].arrays() if k != "episode_ends"]
    if extra:
        raise SystemExit(f"meta 里还有其他字段 {extra}，脚本没处理，先别运行")
    clean, other = check_groups(len(src_ends))

    build(src, src_ends, clean, OUT_CLEAN)
    verify(src, src_ends, clean, OUT_CLEAN)
    build(src, src_ends, other, OUT_OTHER, labels=OTHER)
    verify(src, src_ends, other, OUT_OTHER)
    print("\n全部完成。原数据集未改动。")


if __name__ == "__main__":
    main()
