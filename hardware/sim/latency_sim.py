"""3) 时序仿真：手机/网页 → 13 关节执行的端到端延迟分解（蒙特卡洛）"""
import json, os
import numpy as np
from params import BUS

OUT = os.path.join(os.path.dirname(__file__), "out")
os.makedirs(OUT, exist_ok=True)
rng = np.random.default_rng(20261226)
N = 200_000


def wifi_rtt(n=N):
    """2.4 GHz 家用环境：90% 直发，9% 一次重传，1% 拥塞/省电唤醒（长尾）"""
    u = rng.random(n)
    base = rng.uniform(1.8, 4.5, n)
    retry = rng.uniform(8.0, 25.0, n)
    tail = rng.lognormal(np.log(55.0), 0.55, n)
    return np.where(u < 0.90, base, np.where(u < 0.99, retry, tail))


def usb_rtt(n=N):
    return rng.uniform(0.8, 2.0, n)


def build(link="wifi", ring_hz=100.0, n=N):
    t = {}
    t["UI 事件+JSON 序列化"] = rng.uniform(0.6, 2.0, n)
    t["Wi-Fi/WS 往返"] = wifi_rtt(n) if link == "wifi" else usb_rtt(n)
    t["ESP32 网络栈→应用"] = rng.uniform(0.6, 1.6, n)
    t["协议解析+校验"] = rng.uniform(0.15, 0.45, n)
    t["Core1→Core0 邮箱"] = rng.uniform(0.02, 0.08, n)
    t["100Hz 环相位等待"] = rng.uniform(0, 1000.0 / ring_hz, n)      # ms
    t["运动环计算(采样/限幅/映射/打包)"] = rng.uniform(1.4, 1.9, n)
    t["总线 SYNC_WRITE(13 节点)"] = np.full(n, BUS["frame_bytes"] * BUS["bits_per_byte"]
                                          / BUS["baud"] * 1e3)
    t["舵机解码生效"] = np.full(n, BUS["servo_decode_us"] / 1000)
    t["舵机控制环量化"] = rng.uniform(0, BUS["servo_loop_us"] / 1000, n)
    t["机构起转到 5°/s"] = rng.uniform(2.0, 4.5, n)
    return t


def stats(t):
    tot = np.sum(list(t.values()), axis=0)
    return dict(p50=float(np.percentile(tot, 50)), p95=float(np.percentile(tot, 95)),
                p99=float(np.percentile(tot, 99)), mean=float(tot.mean()),
                max=float(tot.max()))


def main():
    cases = {
        "Wi-Fi 2.4G · 100 Hz 环": ("wifi100", dict(link="wifi", ring_hz=100.0)),
        "Wi-Fi 2.4G · 50 Hz 环（降级）": ("wifi50", dict(link="wifi", ring_hz=50.0)),
        "USB CDC · 100 Hz 环": ("usb", dict(link="usb", ring_hz=100.0)),
    }
    out = {}
    for name, (tag, kw) in cases.items():
        t = build(**kw)
        s = stats(t)
        contrib = {k: float(np.percentile(v, 50)) for k, v in t.items()}
        contrib95 = {k: float(np.percentile(v, 95)) for k, v in t.items()}
        tot = np.sum(list(t.values()), axis=0)
        # 贡献占比（用 p95 的分项和归一，反映延迟尾部由谁主导）
        share95 = {k: v / sum(contrib95.values()) * 100 for k, v in contrib95.items()}
        out[name] = dict(stats=s, p50_items=contrib, p95_items=contrib95,
                         share95=share95,
                         hist=dict(bins=np.percentile(tot, np.linspace(0, 100, 201)).tolist()))
        with open(os.path.join(OUT, f"latency-budget-{tag}.csv"), "w") as f:
            f.write("段,均值_ms,p50_ms,p95_ms,占 p95 比例_%\n")
            for k, v in t.items():
                f.write(f"{k},{v.mean():.3f},{np.percentile(v,50):.3f},{np.percentile(v,95):.3f},"
                        f"{share95[k]:.1f}\n")
            f.write(f"合计,{tot.mean():.3f},{s['p50']:.3f},{s['p95']:.3f},100\n")
        np.savetxt(os.path.join(OUT, f"latency-samples-{tag}.csv"),
                   tot[::20], fmt="%.3f")

    # 瓶颈排序（p95 口径）
    w = out["Wi-Fi 2.4G · 100 Hz 环"]
    rank = sorted(w["share95"].items(), key=lambda kv: -kv[1])
    with open(os.path.join(OUT, "latency-bottleneck.csv"), "w") as f:
        f.write("rank,segment,p95_ms,share_pct\n")
        for i, (k, v) in enumerate(rank, 1):
            f.write(f"{i},{k},{w['p95_items'][k]:.3f},{v:.1f}\n")

    json.dump({k: dict(stats=v["stats"], share95=v["share95"]) for k, v in out.items()},
              open(os.path.join(OUT, "latency-summary.json"), "w"), indent=2, ensure_ascii=False)

    for k, v in out.items():
        s = v["stats"]
        print(f"{k:32s} p50 {s['p50']:5.1f}  p95 {s['p95']:5.1f}  p99 {s['p99']:6.1f} ms")
    print("\n瓶颈（p95 贡献）：")
    for k, v in rank[:5]:
        print(f"  {v:5.1f}%  {k}  ({w['p95_items'][k]:.2f} ms)")


if __name__ == "__main__":
    main()
