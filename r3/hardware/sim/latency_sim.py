"""3) 延迟仿真：手机/网页 → 25 关节执行的端到端延迟（20 万次蒙特卡洛）

与 r2 的差别只有三处：节点数 13→25（CPU 逐关节开销上升）、总线分区（关键帧 830→260 us）、
以及多了一条"分区总线启动偏斜"（同一 tick 内 7 条总线不能同时开始）。
"""
import csv, json, os
import numpy as np
from params import BUS

OUT = os.path.join(os.path.dirname(__file__), "out")
os.makedirs(OUT, exist_ok=True)
rng = np.random.default_rng(20261226)
N = 200_000

FRAME_T3_US = 260.0     # 分区关键帧（armL 6 节点 26 B @1 Mbps）
FRAME_T1_US = 830.0     # 单链 25 节点 83 B


def wifi_rtt(n=N):
    """2.4 GHz 家用：90% 直发，9% 一次重传，1% 拥塞/省电唤醒长尾"""
    u = rng.random(n)
    base = rng.uniform(1.8, 4.5, n)
    retry = rng.uniform(8.0, 25.0, n)
    tail = rng.lognormal(np.log(55.0), 0.55, n)
    return np.where(u < 0.90, base, np.where(u < 0.99, retry, tail))


def usb_rtt(n=N):
    return rng.uniform(0.8, 2.0, n)


def build(link="wifi", ring_hz=100.0, frame_us=FRAME_T3_US, n_axis=25, n=N):
    t = {}
    t["UI 事件 + JSON 序列化（25 关节）"] = rng.uniform(0.9, 2.6, n)
    t["Wi-Fi/WS 往返"] = wifi_rtt(n) if link == "wifi" else usb_rtt(n)
    t["ESP32 网络栈 → 应用"] = rng.uniform(0.6, 1.6, n)
    t["协议解析 + CRC（25 关节载荷）"] = rng.uniform(0.22, 0.62, n)
    t["Core1 → Core0 邮箱"] = rng.uniform(0.02, 0.08, n)
    t["环相位等待"] = rng.uniform(0, 1000.0 / ring_hz, n)          # ms
    t["运动环计算（采样/限幅/映射/打包）"] = np.where(
        n_axis > 13, rng.uniform(1.75, 2.15, n), rng.uniform(1.40, 1.90, n))
    t[f"总线 SYNC_WRITE 关键帧（{frame_us:.0f} us）"] = np.full(n, frame_us / 1000)
    t["分区总线启动偏斜"] = rng.uniform(0, BUS["start_skew_us"] / 1000, n)
    t["舵机解码生效"] = np.full(n, BUS["servo_decode_us"] / 1000)
    t["舵机控制环量化"] = rng.uniform(0, BUS["servo_loop_us"] / 1000, n)
    t["机构起转到 5°/s"] = rng.uniform(2.0, 4.5, n)
    return t


def stats(t):
    tot = np.sum(list(t.values()), axis=0)
    return dict(p50=float(np.percentile(tot, 50)), p95=float(np.percentile(tot, 95)),
                p99=float(np.percentile(tot, 99)), mean=float(tot.mean()),
                max=float(np.percentile(tot, 99.9)))


CASES = {
    "Wi-Fi · 100 Hz · 分区总线（推荐）": ("wifi100", dict(link="wifi", ring_hz=100.0)),
    "Wi-Fi · 100 Hz · 单链 25 节点（对照）": ("wifi100_t1", dict(link="wifi", ring_hz=100.0,
                                                          frame_us=FRAME_T1_US)),
    "Wi-Fi · 200 Hz · 分区总线": ("wifi200", dict(link="wifi", ring_hz=200.0)),
    "Wi-Fi · 50 Hz · 分区（降级）": ("wifi50", dict(link="wifi", ring_hz=50.0)),
    "USB CDC · 100 Hz · 分区": ("usb", dict(link="usb", ring_hz=100.0)),
}


def main():
    out = {}
    for name, (tag, kw) in CASES.items():
        t = build(**kw)
        s = stats(t)
        p95_items = {k: float(np.percentile(v, 95)) for k, v in t.items()}
        tot95 = sum(p95_items.values())
        share95 = {k: v / tot95 * 100 for k, v in p95_items.items()}
        tot = np.sum(list(t.values()), axis=0)
        out[name] = dict(stats=s, p95_items=p95_items, share95=share95)
        with open(os.path.join(OUT, f"latency-budget-{tag}.csv"), "w", encoding="utf-8") as f:
            f.write("段,均值_ms,p50_ms,p95_ms,占 p95 分项和_%\n")
            for k, v in t.items():
                f.write(f"{k},{v.mean():.3f},{np.percentile(v,50):.3f},"
                        f"{np.percentile(v,95):.3f},{share95[k]:.1f}\n")
            f.write(f"合计,{tot.mean():.3f},{s['p50']:.3f},{s['p95']:.3f},100\n")
            f.write(f"（p99 合计）,,,{s['p99']:.3f},\n")
        np.savetxt(os.path.join(OUT, f"latency-samples-{tag}.csv"), tot[::20], fmt="%.3f")

    w = out["Wi-Fi · 100 Hz · 分区总线（推荐）"]
    rank = sorted(w["share95"].items(), key=lambda kv: -kv[1])
    with open(os.path.join(OUT, "latency-bottleneck.csv"), "w", encoding="utf-8") as f:
        f.write("rank,segment,p95_ms,share_pct\n")
        for i, (k, v) in enumerate(rank, 1):
            f.write(f"{i},{k},{w['p95_items'][k]:.3f},{v:.1f}\n")

    # 判据：姿势 ≤50 ms / 舞蹈 ≤100 ms
    ver = []
    for name, v in out.items():
        s = v["stats"]
        kind = "舞蹈" if "DANCE" in name else "姿势"
        ver.append(dict(case=name, p50=round(s["p50"], 1), p95=round(s["p95"], 1),
                        p99=round(s["p99"], 1),
                        pose_ok=("通过" if s["p95"] <= 50 else "超"),
                        dance_ok=("通过" if s["p95"] <= 100 else "超"),
                        margin_pose=round(50 / s["p95"], 2),
                        margin_dance=round(100 / s["p95"], 1)))
    with open(os.path.join(OUT, "latency-verdict.csv"), "w", newline="", encoding="utf-8") as f:
        w2 = csv.DictWriter(f, fieldnames=list(ver[0])); w2.writeheader(); w2.writerows(ver)

    json.dump({k: dict(stats=v["stats"], share95=v["share95"]) for k, v in out.items()},
              open(os.path.join(OUT, "latency-summary.json"), "w"), indent=2, ensure_ascii=False)

    for k, v in out.items():
        s = v["stats"]
        print(f"{k:38s} p50 {s['p50']:5.1f}  p95 {s['p95']:5.1f}  p99 {s['p99']:5.1f} ms")
    print("\n瓶颈（p95 分项贡献）：")
    for k, v in rank[:5]:
        print(f"  {v:5.1f}%  {k}  ({w['p95_items'][k]:.2f} ms)")


if __name__ == "__main__":
    main()
