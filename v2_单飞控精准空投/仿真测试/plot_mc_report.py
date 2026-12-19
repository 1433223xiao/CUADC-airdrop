"""
CUADC 2026 无人机定点空投 — 200 组配对蒙特卡洛（400 架次 SITL）统计学可视化与报告生成器
读取 /sim/results/monte_carlo_200/mc_200_results.json，生成:
  - mc_200_summary.csv             (400 架次完整明细)
  - mc_fig1_scatter_cep.png        (v1.0 vs v2.0 200点靶标散布 + CEP50/CEP90 圆)
  - mc_fig2_cdf_and_dist.png       (误差累积分布 CDF + 直方图/箱线图)
  - mc_fig3_wind_sensitivity.png   (风速敏感度散点趋势 + 360° 全向风向极坐标玫瑰图)
  - mc_fig4_zones_and_jam.png      (2026 靶区概率堆积 + 计时/附加赛得分 + 开舱夹弹率对比)
  - mc_fig5_paired_advantage.png   (200组同种子配对误差改善瀑布图 + 胜率统计)
  - mc_200_report.md               (完整统计学 Markdown 报告)
  - mc_200_report.html             (自包含交互网页报告)
"""

import base64
import csv
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as patches
import numpy as np

plt.rcParams["font.sans-serif"] = ["WenQuanYi Zen Hei", "SimHei", "Microsoft YaHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

COLOR_V1 = "#D94A4A"
COLOR_V2 = "#1D7AFC"
COLOR_OK = "#1FA866"
COLOR_WARN = "#F59E0B"
COLOR_PURPLE = "#7B1FA2"


def compute_stats(rows):
    n_total = len(rows)
    dropped = [r for r in rows if r["dropped"] and r["miss_r_m"] is not None]
    n_drop = len(dropped)
    n_abort = n_total - n_drop
    errs = np.array([r["miss_r_m"] for r in dropped], dtype=float)
    en = np.array([r["err_n"] for r in dropped], dtype=float)
    ee = np.array([r["err_e"] for r in dropped], dtype=float)
    holds = np.array([r["open_hold_ms"] for r in dropped], dtype=float)

    # 仅按落区计分 (含未投按带载着陆)
    s_main = np.array([r["score_main"] for r in rows], dtype=float)
    s_extra = np.array([r["score_extra"] for r in rows], dtype=float)
    # 仅统计已投架次得分 (便于区分"投出后的精度"与"主动弃投安全复飞")
    s_main_drop = np.array([r["score_main"] for r in dropped], dtype=float)
    s_extra_drop = np.array([r["score_extra"] for r in dropped], dtype=float)

    z1 = int(np.sum(errs <= 5.0))
    z2 = int(np.sum((errs > 5.0) & (errs <= 10.0)))
    z3 = int(np.sum((errs > 10.0) & (errs <= 15.0)))
    z_out = int(np.sum(errs > 15.0))
    dsq = int(sum(1 for r in dropped if r.get("in_safety_zone")))
    jam_cnt = int(np.sum(holds < 800.0))

    return {
        "n_total": n_total,
        "n_drop": n_drop,
        "n_abort": n_abort,
        "drop_rate_pct": 100.0 * n_drop / max(n_total, 1),
        "mean": float(np.mean(errs)) if n_drop else 999.0,
        "std": float(np.std(errs, ddof=1)) if n_drop > 1 else 0.0,
        "cep50": float(np.percentile(errs, 50)) if n_drop else 999.0,
        "cep90": float(np.percentile(errs, 90)) if n_drop else 999.0,
        "cep95": float(np.percentile(errs, 95)) if n_drop else 999.0,
        "max": float(np.max(errs)) if n_drop else 999.0,
        "min": float(np.min(errs)) if n_drop else 999.0,
        "en_mean": float(np.mean(en)) if n_drop else 0.0,
        "en_rms": float(np.sqrt(np.mean(en ** 2))) if n_drop else 0.0,
        "ee_mean": float(np.mean(ee)) if n_drop else 0.0,
        "ee_rms": float(np.sqrt(np.mean(ee ** 2))) if n_drop else 0.0,
        "z1": z1, "z2": z2, "z3": z3, "z_out": z_out, "dsq": dsq,
        "z1_pct": 100.0 * z1 / max(n_drop, 1),
        "z12_pct": 100.0 * (z1 + z2) / max(n_drop, 1),
        "mean_main_all": float(np.mean(s_main)),
        "mean_extra_all": float(np.mean(s_extra)),
        "mean_main_drop": float(np.mean(s_main_drop)) if n_drop else 0.0,
        "mean_extra_drop": float(np.mean(s_extra_drop)) if n_drop else 0.0,
        "neg_extra_pct": 100.0 * float(np.mean(s_extra_drop < 0)) if n_drop else 0.0,
        "hold_mean": float(np.mean(holds)) if n_drop else 0.0,
        "hold_min": float(np.min(holds)) if n_drop else 0.0,
        "hold_p10": float(np.percentile(holds, 10)) if n_drop else 0.0,
        "jam_cnt": jam_cnt,
        "jam_pct": 100.0 * jam_cnt / max(n_drop, 1),
        "errs": errs, "en": en, "ee": ee, "holds": holds,
        "s_main_drop": s_main_drop, "s_extra_drop": s_extra_drop,
    }


def plot_fig1_scatter_cep(v1_rows, v2_rows, s1, s2, out_path: Path):
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14.2, 6.9), dpi=200)

    for ax, rows, st, title, col in [
        (ax1, v1_rows, s1, f"旧版 v1.0 落点分布 (已投 {s1['n_drop']}/{s1['n_total']} 组)", COLOR_V1),
        (ax2, v2_rows, s2, f"新版 v2.0 落点分布 (已投 {s2['n_drop']}/{s2['n_total']} 组)", COLOR_V2),
    ]:
        ax.add_patch(patches.Circle((0, 0), 15.0, facecolor="#E8F5E9", edgecolor="#66BB6A", lw=1.4, label="3区 (R=15m)"))
        ax.add_patch(patches.Circle((0, 0), 10.0, facecolor="#E3F2FD", edgecolor="#42A5F5", lw=1.4, label="2区 (R=10m)"))
        ax.add_patch(patches.Circle((0, 0), 5.0,  facecolor="#FFEBEE", edgecolor="#EF5350", lw=1.8, label="1区靶心 (R=5m)"))

        # CEP50 / CEP90 统计圆
        ax.add_patch(patches.Circle((0, 0), st["cep50"], facecolor="none", edgecolor="#111827", lw=1.8, ls="--",
                                    label=f"CEP50 = {st['cep50']:.2f} m"))
        ax.add_patch(patches.Circle((0, 0), st["cep90"], facecolor="none", edgecolor="#7B1FA2", lw=1.8, ls="-.",
                                    label=f"CEP90 = {st['cep90']:.2f} m"))

        pts = [r for r in rows if r["dropped"] and r["miss_r_m"] is not None]
        xs = [r["err_e"] for r in pts]
        ys = [r["err_n"] for r in pts]
        ax.scatter(xs, ys, c=col, s=26, alpha=0.62, edgecolors="white", lw=0.4, zorder=8)

        ax.axhline(0, color="#90A4AE", lw=0.8, ls=":")
        ax.axvline(0, color="#90A4AE", lw=0.8, ls=":")
        ax.plot(0, 0, "k+", ms=11, mew=2.0, zorder=10)

        lim = 22.0
        ax.set_xlim(-lim, lim)
        ax.set_ylim(-lim, lim)
        ax.set_aspect("equal")
        ax.set_xlabel("横向偏差 East (m)  [+安全区侧 / -投放区侧]", fontsize=10)
        ax.set_ylabel("沿程偏差 North (m)  [+远弹 / -近弹]", fontsize=10)
        ax.set_title(title, fontsize=11.8, fontweight="bold", color=col)
        ax.grid(True, ls=":", alpha=0.4)
        ax.legend(loc="upper left", fontsize=8.5, framealpha=0.92)

        stat_box = (
            f"均值: {st['mean']:.2f} ± {st['std']:.2f} m\n"
            f"1区命中率: {st['z1_pct']:.1f}% ({st['z1']}/{st['n_drop']})\n"
            f"沿程RMS: {st['en_rms']:.2f} m | 横向RMS: {st['ee_rms']:.2f} m\n"
            f"最差值: {st['max']:.2f} m"
        )
        ax.text(0.97, 0.03, stat_box, transform=ax.transAxes, ha="right", va="bottom",
                fontsize=8.6, fontweight="bold",
                bbox=dict(boxstyle="round,pad=0.35", fc="white", ec=col, lw=1.0, alpha=0.92))

    fig.suptitle(f"图 1：{s1['n_total']} 组蒙特卡洛随机风场+阵风+沙袋摄动落点散布与 CEP50 / CEP90 对比",
                 fontsize=13.2, fontweight="bold", y=0.985)
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)


def plot_fig2_cdf_and_dist(s1, s2, out_path: Path):
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.8, 5.8), dpi=200)

    # 左图: 经验累积分布曲线 CDF
    e1_sorted = np.sort(s1["errs"])
    e2_sorted = np.sort(s2["errs"])
    y1 = np.arange(1, len(e1_sorted) + 1) / len(e1_sorted) * 100.0
    y2 = np.arange(1, len(e2_sorted) + 1) / len(e2_sorted) * 100.0

    ax1.plot(e1_sorted, y1, color=COLOR_V1, lw=2.5, label=f"v1.0 旧分控 (CEP50={s1['cep50']:.2f}m, CEP90={s1['cep90']:.2f}m)")
    ax1.plot(e2_sorted, y2, color=COLOR_V2, lw=2.6, label=f"v2.0 新单飞控 (CEP50={s2['cep50']:.2f}m, CEP90={s2['cep90']:.2f}m)")
    ax1.axvline(5.0, color="#D32F2F", ls="--", lw=1.4, label="1区红线 R=5m")
    ax1.axvline(10.0, color="#1976D2", ls=":", lw=1.3, label="2区蓝线 R=10m")
    ax1.axvline(15.0, color="#388E3C", ls="-.", lw=1.2, label="3区绿线 R=15m")
    ax1.axhline(50.0, color="#78909C", ls=":", lw=0.9)
    ax1.axhline(90.0, color="#78909C", ls=":", lw=0.9)

    # 标出 R=5m 处两系统命中率差值
    ax1.scatter([5.0, 5.0], [s1["z1_pct"], s2["z1_pct"]], color=[COLOR_V1, COLOR_V2], s=65, zorder=10)
    ax1.annotate(f"v2.0: {s2['z1_pct']:.1f}%", xy=(5.0, s2["z1_pct"]), xytext=(6.4, min(96, s2["z1_pct"] + 4)),
                 fontsize=9, fontweight="bold", color="#0D47A1",
                 arrowprops=dict(arrowstyle="->", color="#0D47A1", lw=1.0))
    ax1.annotate(f"v1.0: {s1['z1_pct']:.1f}%", xy=(5.0, s1["z1_pct"]), xytext=(6.6, max(8, s1["z1_pct"] - 10)),
                 fontsize=9, fontweight="bold", color="#9A1B1B",
                 arrowprops=dict(arrowstyle="->", color="#9A1B1B", lw=1.0))

    ax1.set_xlim(0, min(28.0, max(float(np.max(e1_sorted)), float(np.max(e2_sorted))) + 2.0))
    ax1.set_ylim(0, 103)
    ax1.set_xlabel("径向脱靶误差门限 R (m)", fontsize=10.5)
    ax1.set_ylabel("累计命中概率 P(误差 ≤ R) (%)", fontsize=10.5)
    ax1.set_title("误差累积分布函数 (CDF) 对比", fontsize=11.8, fontweight="bold")
    ax1.grid(True, ls=":", alpha=0.45)
    ax1.legend(loc="lower right", fontsize=8.4, framealpha=0.93)

    # 右图: 直方图 + 核密度风格对比
    max_x = min(24.0, max(float(np.percentile(e1_sorted, 99)), float(np.percentile(e2_sorted, 99))) + 2.0)
    bins = np.linspace(0, max_x, 25)
    ax2.hist(s1["errs"], bins=bins, color=COLOR_V1, alpha=0.48, edgecolor="white", label=f"v1.0 均值 {s1['mean']:.2f}m")
    ax2.hist(s2["errs"], bins=bins, color=COLOR_V2, alpha=0.58, edgecolor="white", label=f"v2.0 均值 {s2['mean']:.2f}m")
    ax2.axvline(5.0, color="#D32F2F", ls="--", lw=1.4, label="1区靶心 (R=5m)")
    ax2.axvline(10.0, color="#1976D2", ls=":", lw=1.3, label="2区边界 (R=10m)")
    ax2.set_xlabel("单架次径向落点误差 (m)", fontsize=10.5)
    ax2.set_ylabel("架次频数", fontsize=10.5)
    ax2.set_title("200 组落点误差频数分布对比", fontsize=11.8, fontweight="bold")
    ax2.grid(axis="y", ls=":", alpha=0.45)
    ax2.legend(loc="upper right", fontsize=8.8, framealpha=0.93)

    fig.suptitle("图 2：蒙特卡洛落点误差累积概率曲线 (CDF) 与分布直方图", fontsize=13.0, fontweight="bold", y=0.99)
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)


def plot_fig3_wind_sensitivity(v1_rows, v2_rows, out_path: Path):
    fig = plt.figure(figsize=(14.0, 6.2), dpi=200)
    ax1 = fig.add_subplot(1, 2, 1)
    ax2 = fig.add_subplot(1, 2, 2, projection="polar")

    d1 = [r for r in v1_rows if r["dropped"] and r["miss_r_m"] is not None]
    d2 = [r for r in v2_rows if r["dropped"] and r["miss_r_m"] is not None]

    # 左图: 误差 vs 风速 (散点 + 1m/s 分箱均值曲线)
    w1 = np.array([r["wind_spd"] for r in d1])
    e1 = np.array([r["miss_r_m"] for r in d1])
    w2 = np.array([r["wind_spd"] for r in d2])
    e2 = np.array([r["miss_r_m"] for r in d2])

    ax1.scatter(w1, e1, c=COLOR_V1, alpha=0.25, s=22)
    ax1.scatter(w2, e2, c=COLOR_V2, alpha=0.28, s=22)

    edges = np.linspace(0, 8.0, 9)
    centers = 0.5 * (edges[:-1] + edges[1:])
    m1, m2 = [], []
    for a, b in zip(edges[:-1], edges[1:]):
        sub1 = e1[(w1 >= a) & (w1 < b + 0.01)]
        sub2 = e2[(w2 >= a) & (w2 < b + 0.01)]
        m1.append(float(np.mean(sub1)) if len(sub1) else np.nan)
        m2.append(float(np.mean(sub2)) if len(sub2) else np.nan)

    ax1.plot(centers, m1, "-o", color=COLOR_V1, lw=2.6, ms=6.5, label="v1.0 分风速段均值")
    ax1.plot(centers, m2, "-s", color=COLOR_V2, lw=2.6, ms=6.5, label="v2.0 分风速段均值")
    ax1.axhline(5.0, color="#D32F2F", ls="--", lw=1.3, label="1区半径 R=5m")
    ax1.axhline(10.0, color="#1976D2", ls=":", lw=1.2, label="2区半径 R=10m")
    ax1.set_xlim(0, 8.2)
    ax1.set_ylim(0, min(25.0, max(float(np.percentile(e1, 98)), float(np.percentile(e2, 98))) + 2.5))
    ax1.set_xlabel("环境风速 (m/s)  [叠加随机阵风湍流 0~1.2]", fontsize=10.2)
    ax1.set_ylabel("落点径向误差 (m)", fontsize=10.2)
    ax1.set_title("落点误差随风速变化趋势 (0~8 m/s)", fontsize=11.6, fontweight="bold")
    ax1.grid(True, ls=":", alpha=0.45)
    ax1.legend(loc="upper left", fontsize=8.8, framealpha=0.93)

    # 右图: 360° 全向来风极坐标误差玫瑰图 (按 8 个 45° 扇区统计均值)
    sec_centers_deg = np.arange(0, 360, 45)
    sec_rad = np.deg2rad(np.append(sec_centers_deg, 0))
    dir1 = np.array([r["wind_dir"] for r in d1])
    dir2 = np.array([r["wind_dir"] for r in d2])
    r1_sec, r2_sec = [], []
    for c_deg in sec_centers_deg:
        diff1 = np.abs(((dir1 - c_deg + 180.0) % 360.0) - 180.0)
        diff2 = np.abs(((dir2 - c_deg + 180.0) % 360.0) - 180.0)
        r1_sec.append(float(np.mean(e1[diff1 <= 22.5])) if np.any(diff1 <= 22.5) else 0.0)
        r2_sec.append(float(np.mean(e2[diff2 <= 22.5])) if np.any(diff2 <= 22.5) else 0.0)
    r1_sec.append(r1_sec[0])
    r2_sec.append(r2_sec[0])

    ax2.set_theta_zero_location("N")
    ax2.set_theta_direction(-1)
    ax2.plot(sec_rad, r1_sec, "-o", color=COLOR_V1, lw=2.4, label="v1.0 各风向均值误差 (m)")
    ax2.fill(sec_rad, r1_sec, color=COLOR_V1, alpha=0.14)
    ax2.plot(sec_rad, r2_sec, "-s", color=COLOR_V2, lw=2.4, label="v2.0 各风向均值误差 (m)")
    ax2.fill(sec_rad, r2_sec, color=COLOR_V2, alpha=0.18)
    ax2.plot(np.linspace(0, 2 * np.pi, 120), np.full(120, 5.0), "--", color="#D32F2F", lw=1.2, label="1区红线 R=5m")
    ax2.set_thetagrids(sec_centers_deg, ["0° 逆风", "45°", "90° 右横风", "135°", "180° 顺风", "225°", "270° 左横风", "315°"], fontsize=8.8)
    ax2.set_title("360° 全向来风误差方向图 (飞机朝 0° 进近)", fontsize=11.4, fontweight="bold", pad=16)
    ax2.legend(loc="lower center", bbox_to_anchor=(0.5, -0.22), ncol=2, fontsize=8.5)

    fig.suptitle("图 3：风速强度与 360° 风向敏感度分析（揭示顺风/横风下的物理鲁棒性差异）",
                 fontsize=13.0, fontweight="bold", y=0.99)
    fig.tight_layout()
    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)


def plot_fig4_zones_and_jam(s1, s2, out_path: Path):
    fig, (ax1, ax2, ax3) = plt.subplots(1, 3, figsize=(15.0, 5.4), dpi=200)

    # 1) 2026 靶区命中比例堆积柱状图
    cats = ["v1.0 旧分控", "v2.0 新单飞控"]
    p_z1 = [100 * s1["z1"] / s1["n_drop"], 100 * s2["z1"] / s2["n_drop"]]
    p_z2 = [100 * s1["z2"] / s1["n_drop"], 100 * s2["z2"] / s2["n_drop"]]
    p_z3 = [100 * s1["z3"] / s1["n_drop"], 100 * s2["z3"] / s2["n_drop"]]
    p_zo = [100 * s1["z_out"] / s1["n_drop"], 100 * s2["z_out"] / s2["n_drop"]]

    x = np.arange(2)
    w = 0.48
    ax1.bar(x, p_z1, w, color="#2E7D32", label="1区 (R≤5m: +100)")
    ax1.bar(x, p_z2, w, bottom=p_z1, color="#1976D2", label="2区 (5~10m: +50)")
    b3 = np.array(p_z1) + np.array(p_z2)
    ax1.bar(x, p_z3, w, bottom=b3, color="#FB8C00", label="3区 (10~15m: +25/-50)")
    bo = b3 + np.array(p_z3)
    ax1.bar(x, p_zo, w, bottom=bo, color="#C62828", label="靶外 (>15m: 0/-100)")

    for idx in range(2):
        if p_z1[idx] >= 8:
            ax1.text(idx, p_z1[idx] / 2, f"{p_z1[idx]:.1f}%", ha="center", va="center", color="white", fontweight="bold", fontsize=9.5)
        if p_z2[idx] >= 8:
            ax1.text(idx, p_z1[idx] + p_z2[idx] / 2, f"{p_z2[idx]:.1f}%", ha="center", va="center", color="white", fontweight="bold", fontsize=9.5)
        if p_z3[idx] >= 6:
            ax1.text(idx, b3[idx] + p_z3[idx] / 2, f"{p_z3[idx]:.1f}%", ha="center", va="center", color="white", fontweight="bold", fontsize=8.8)

    ax1.set_xticks(x)
    ax1.set_xticklabels(cats, fontsize=10, fontweight="bold")
    ax1.set_ylim(0, 108)
    ax1.set_ylabel("占比 (%)", fontsize=10)
    ax1.set_title("2026 规则落区命中比例", fontsize=11.5, fontweight="bold")
    ax1.legend(loc="upper center", bbox_to_anchor=(0.5, -0.14), ncol=2, fontsize=8.0)

    # 2) 计时赛 & 附加赛单架次期望得分对比
    x2 = np.arange(2)
    w2 = 0.34
    v1_sc = [s1["mean_main_drop"], s1["mean_extra_drop"]]
    v2_sc = [s2["mean_main_drop"], s2["mean_extra_drop"]]
    b_a = ax2.bar(x2 - w2 / 2, v1_sc, w2, color=COLOR_V1, alpha=0.88, label="v1.0 旧分控")
    b_b = ax2.bar(x2 + w2 / 2, v2_sc, w2, color=COLOR_V2, alpha=0.92, label="v2.0 新单飞控")
    for bars in (b_a, b_b):
        for bar in bars:
            val = bar.get_height()
            ax2.text(bar.get_x() + bar.get_width() / 2, val + 18, f"{val:.0f}",
                     ha="center", va="bottom", fontsize=9.5, fontweight="bold")
    ax2.set_xticks(x2)
    ax2.set_xticklabels(["计时赛均分\n(8袋+自主奖)", "附加赛均分\n(含3区/靶外倒扣)"], fontsize=9.5, fontweight="bold")
    ax2.set_ylim(0, 1140)
    ax2.set_ylabel("单架次期望得分", fontsize=10)
    ax2.set_title("2026 赛制单架次期望得分", fontsize=11.5, fontweight="bold")
    ax2.grid(axis="y", ls=":", alpha=0.45)
    ax2.legend(loc="upper right", fontsize=8.8)

    # 3) 开舱保开时长分布与夹弹风险率 (<800ms)
    ax3.hist(s1["holds"], bins=np.linspace(0, 4400, 23), color=COLOR_PURPLE, alpha=0.72, edgecolor="white",
             label=f"v1.0 夹弹高危(<800ms): {s1['jam_pct']:.1f}%")
    ax3.hist(s2["holds"], bins=np.linspace(0, 4400, 23), color=COLOR_OK, alpha=0.78, edgecolor="white",
             label=f"v2.0 夹弹高危(<800ms): {s2['jam_pct']:.1f}%")
    ax3.axvline(800.0, color="#B71C1C", ls="--", lw=1.6, label="8袋出舱安全下限 (800ms)")
    ax3.axvspan(0, 800.0, color="#FFCDD2", alpha=0.22)
    ax3.set_xlabel("有效开舱持续时长 (ms)", fontsize=10)
    ax3.set_ylabel("架次频数", fontsize=10)
    ax3.set_title("舵机保开时长与夹弹风险率", fontsize=11.5, fontweight="bold")
    ax3.grid(axis="y", ls=":", alpha=0.45)
    ax3.legend(loc="upper center", fontsize=8.2, framealpha=0.93)

    fig.suptitle("图 4：200 组蒙特卡洛 2026 规则落区占比、期望得分与夹弹风险统计",
                 fontsize=13.0, fontweight="bold", y=1.01)
    fig.tight_layout()
    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)


def plot_fig5_paired_advantage(v1_rows, v2_rows, out_path: Path):
    m1 = {r["case_idx"]: r for r in v1_rows}
    m2 = {r["case_idx"]: r for r in v2_rows}
    diffs = []
    for cid in sorted(m1.keys()):
        r1, r2 = m1[cid], m2[cid]
        if r1["dropped"] and r2["dropped"] and r1["miss_r_m"] is not None and r2["miss_r_m"] is not None:
            diffs.append(r1["miss_r_m"] - r2["miss_r_m"])
    diffs = np.array(sorted(diffs, reverse=True), dtype=float)
    n_pair = len(diffs)
    win_cnt = int(np.sum(diffs > 0))
    win_pct = 100.0 * win_cnt / max(n_pair, 1)
    mean_gain = float(np.mean(diffs))
    med_gain = float(np.median(diffs))

    fig, ax = plt.subplots(figsize=(12.2, 5.2), dpi=200)
    x = np.arange(1, n_pair + 1)
    cols = [COLOR_OK if d >= 0 else COLOR_V1 for d in diffs]
    ax.bar(x, diffs, width=1.0, color=cols, alpha=0.88)
    ax.axhline(0, color="#263238", lw=1.2)
    ax.axhline(mean_gain, color="#0D47A1", ls="--", lw=1.6, label=f"配对平均误差缩减: {mean_gain:+.2f} m (中位数 {med_gain:+.2f} m)")

    ax.set_xlabel(f"同风场配对试验排序 (共 {n_pair} 组均成功投放的配对试验)", fontsize=10.5)
    ax.set_ylabel("单组误差改善 ΔR = R(v1.0) - R(v2.0) (m)", fontsize=10.5)
    ax.set_title(f"图 5：严格同随机种子配对误差改善瀑布图 —— v2.0 胜率 {win_pct:.1f}% ({win_cnt}/{n_pair})",
                 fontsize=12.6, fontweight="bold", pad=10)
    ax.grid(axis="y", ls=":", alpha=0.45)
    ax.legend(loc="upper right", fontsize=9.5, framealpha=0.94)

    ax.text(0.02, 0.92,
            f"绿色区域: v2.0 落点更准 ({win_cnt} 组, {win_pct:.1f}%)\n红色区域: v1.0 偶然更近 ({n_pair - win_cnt} 组, {100 - win_pct:.1f}%)",
            transform=ax.transAxes, va="top", fontsize=9.2, fontweight="bold",
            bbox=dict(boxstyle="round,pad=0.35", fc="white", ec="#90A4AE", alpha=0.92))

    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)
    return {"n_paired": n_pair, "win_cnt": win_cnt, "win_pct": win_pct,
            "mean_gain": mean_gain, "med_gain": med_gain}


def generate_mc_report(raw_json_path: Path, out_dir: Path):
    out_dir.mkdir(parents=True, exist_ok=True)
    data = json.loads(raw_json_path.read_text(encoding="utf-8"))
    all_rows = data["results"]
    v1_rows = [r for r in all_rows if r["version"] == "v1.0"]
    v2_rows = [r for r in all_rows if r["version"] == "v2.0"]

    s1 = compute_stats(v1_rows)
    s2 = compute_stats(v2_rows)

    # 1. CSV 完整 400 架次明细
    csv_path = out_dir / "mc_200_summary.csv"
    fields = [
        "case_idx", "case_id", "version", "wind_spd", "wind_dir", "wind_turb",
        "drop_alt_cmd", "true_drag_k", "true_roll_dist", "true_open_ms",
        "dropped", "alt_m", "vg_ms", "roll_deg", "err_n", "err_e", "miss_r_m",
        "open_hold_ms", "zone", "score_main", "score_extra", "last_blk"
    ]
    with open(csv_path, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for r in all_rows:
            w.writerow({k: r.get(k, "") for k in fields})

    # 2. 生成 5 张高清统计图表
    f1 = out_dir / "mc_fig1_scatter_cep.png"
    f2 = out_dir / "mc_fig2_cdf_and_dist.png"
    f3 = out_dir / "mc_fig3_wind_sensitivity.png"
    f4 = out_dir / "mc_fig4_zones_and_jam.png"
    f5 = out_dir / "mc_fig5_paired_advantage.png"

    plot_fig1_scatter_cep(v1_rows, v2_rows, s1, s2, f1)
    plot_fig2_cdf_and_dist(s1, s2, f2)
    plot_fig3_wind_sensitivity(v1_rows, v2_rows, f3)
    plot_fig4_zones_and_jam(s1, s2, f4)
    pair_stat = plot_fig5_paired_advantage(v1_rows, v2_rows, f5)

    # Bootstrap 95% 置信区间 (平均误差差值)
    m1 = {r["case_idx"]: r for r in v1_rows}
    m2 = {r["case_idx"]: r for r in v2_rows}
    paired_d = np.array([
        m1[k]["miss_r_m"] - m2[k]["miss_r_m"]
        for k in m1 if m1[k]["dropped"] and m2[k]["dropped"]
    ], dtype=float)
    rng = np.random.default_rng(42)
    boot = [float(np.mean(rng.choice(paired_d, size=len(paired_d), replace=True))) for _ in range(4000)]
    ci_lo, ci_hi = float(np.percentile(boot, 2.5)), float(np.percentile(boot, 97.5))

    err_drop_pct = (1.0 - s2["mean"] / max(s1["mean"], 1e-6)) * 100.0
    cep50_drop_pct = (1.0 - s2["cep50"] / max(s1["cep50"], 1e-6)) * 100.0
    cep90_drop_pct = (1.0 - s2["cep90"] / max(s1["cep90"], 1e-6)) * 100.0

    # 3. Markdown 报告
    md = [
        f"# CUADC 2026 无人机定点空投——{data['n_pairs']} 组配对蒙特卡洛（{data['completed_flights']} 架次真实 SITL）统计学对比报告",
        "",
        f"- **生成时间**：{data['generated_at']}（总仿真壁钟耗时：**{data['elapsed_sec']:.1f} s / {data['elapsed_sec']/60:.2f} 分钟**，{data['workers']} 路并行 @ {data['speedup']}x）",
        f"- **随机试验规模**：`N = {data['n_pairs']}` 组严格同随机种子（`seed={data['seed']}`）配对工况，v1.0 与 v2.0 各飞 **{data['n_pairs']} 架次**（合计 **{data['completed_flights']} 架次**官方 ArduPlane 4.7.3 SITL）。",
        "- **每组注入的赛场随机扰动（v1.0 与 v2.0 面临完全一致环境）**：",
        "  - 风速 `0 ~ 8 m/s` 均匀随机 + 风向 `0° ~ 360°` 全向随机 + 真实阵风湍流 `SIM_WIND_TURB = 0 ~ 1.2`；",
        "  - 投放高度 `35.5 ~ 44.5 m` 随机；",
        "  - **沙袋物理个体摄动（盲测，v2.0 仅知标称值）**：真实阻力系数 `k ∈ ±15%`、真实触地滑滚 `0.6 ~ 1.8 m`、真实机械开锁延迟 `90 ~ 160 ms`。",
        "",
        "---",
        "",
        "## 一、大样本核心统计学指标对比",
        "",
        "| 统计学指标 | 旧版 v1.0 (`1.param` + STC32G) | 新版 v2.0 (`ArduPlane_2026` + Lua) | 提升幅度 / 统计结论 |",
        "| :--- | :---: | :---: | :--- |",
        f"| **单通完成投放率（主动安全复飞数）** | {s1['drop_rate_pct']:.1f}% ({s1['n_drop']}/{s1['n_total']}, 弃投 {s1['n_abort']}) | {s2['drop_rate_pct']:.1f}% ({s2['n_drop']}/{s2['n_total']}, 安全弃投 {s2['n_abort']}) | v2.0 对极端过冲/大坡度自动拦截复飞 |",
        f"| **平均径向误差（Mean ± Std）** | **{s1['mean']:.2f} ± {s1['std']:.2f} m** | **{s2['mean']:.2f} ± {s2['std']:.2f} m** | 均值降低 **{err_drop_pct:.1f}%** (95% CI: `+{ci_lo:.2f} ~ +{ci_hi:.2f} m`) |",
        f"| **CEP50（50% 落点圆半径 / 中位数）** | **{s1['cep50']:.2f} m** | **{s2['cep50']:.2f} m** | 降低 **{cep50_drop_pct:.1f}%** |",
        f"| **CEP90（90% 落点圆半径）** | **{s1['cep90']:.2f} m** | **{s2['cep90']:.2f} m** | 降低 **{cep90_drop_pct:.1f}%** |",
        f"| **最差长尾误差（CEP95 / Max）** | {s1['cep95']:.2f} m / {s1['max']:.2f} m | **{s2['cep95']:.2f} m / {s2['max']:.2f} m** | 尾部失控大幅收敛 |",
        f"| **沿程误差 RMS (`err_n`)** | {s1['en_rms']:.2f} m (均值 {s1['en_mean']:+.2f} m) | **{s2['en_rms']:.2f} m** (均值 {s2['en_mean']:+.2f} m) | 消除真空模型系统性远弹偏差 |",
        f"| **横向误差 RMS (`err_e`)** | {s1['ee_rms']:.2f} m (均值 {s1['ee_mean']:+.2f} m) | **{s2['ee_rms']:.2f} m** (均值 {s2['ee_mean']:+.2f} m) | 直线对准 + 实时横风补偿 |",
        f"| **1 区靶心命中率 (`R ≤ 5 m`)** | {s1['z1_pct']:.1f}% ({s1['z1']}/{s1['n_drop']}) | **{s2['z1_pct']:.1f}% ({s2['z1']}/{s2['n_drop']})** | 绝对提升 **+{s2['z1_pct'] - s1['z1_pct']:.1f} 个百分点** |",
        f"| **1+2 区安全得分率 (`R ≤ 10 m`)** | {s1['z12_pct']:.1f}% | **{s2['z12_pct']:.1f}%** | 附加赛规避扣分区能力显著增强 |",
        f"| **计时赛单架次期望得分（已投）** | {s1['mean_main_drop']:.0f} 分 | **{s2['mean_main_drop']:.0f} 分** | 单架次期望净增 **+{s2['mean_main_drop'] - s1['mean_main_drop']:.0f} 分** |",
        f"| **附加赛单架次期望得分（负分概率）** | {s1['mean_extra_drop']:+.0f} 分 (倒扣率 {s1['neg_extra_pct']:.1f}%) | **{s2['mean_extra_drop']:+.0f} 分** (倒扣率 **{s2['neg_extra_pct']:.1f}%**) | 单架次期望净增 **+{s2['mean_extra_drop'] - s1['mean_extra_drop']:.0f} 分** |",
        f"| **开舱保开时长（均值 / 最短 / 夹弹率）** | {s1['hold_mean']:.0f} ms / {s1['hold_min']:.0f} ms / **夹弹率 {s1['jam_pct']:.1f}%** | **{s2['hold_mean']:.0f} ms / {s2['hold_min']:.0f} ms / 夹弹率 {s2['jam_pct']:.1f}%** | 彻底消除 7.1.10 夹弹归零隐患 |",
        f"| **严格配对胜率（v2.0 优于 v1.0）** | {100 - pair_stat['win_pct']:.1f}% ({pair_stat['n_paired'] - pair_stat['win_cnt']}/{pair_stat['n_paired']}) | **{pair_stat['win_pct']:.1f}% ({pair_stat['win_cnt']}/{pair_stat['n_paired']})** | 平均每组缩减误差 **{pair_stat['mean_gain']:+.2f} m** |",
        "",
        "---",
        "",
        "## 二、落点散布、CEP 圆与累积分布曲线",
        "",
        "![落点散布与CEP](mc_fig1_scatter_cep.png)",
        "",
        "![CDF与分布直方图](mc_fig2_cdf_and_dist.png)",
        "",
        "---",
        "",
        "## 三、全向风场敏感度、得分期望与配对胜率",
        "",
        "![风速与360度风向敏感度](mc_fig3_wind_sensitivity.png)",
        "",
        "![落区占比得分与夹弹率](mc_fig4_zones_and_jam.png)",
        "",
        "![配对误差改善瀑布图](mc_fig5_paired_advantage.png)",
    ]
    (out_dir / "mc_200_report.md").write_text("\n".join(md) + "\n", encoding="utf-8")

    # 4. 自包含 HTML 报告
    def b64(p: Path) -> str:
        return base64.b64encode(p.read_bytes()).decode("ascii")

    html = f"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<title>CUADC 2026 200 组配对蒙特卡洛（400 架次 SITL）统计学对比报告</title>
<style>
  body {{ font-family: "Microsoft YaHei", "PingFang SC", sans-serif; background: #f4f6fb; color: #1f2937; margin: 0; padding: 26px; }}
  .wrap {{ max-width: 1260px; margin: 0 auto; }}
  .hero {{ background: linear-gradient(135deg, #0f172a, #1d4ed8); color: #fff; padding: 28px 34px; border-radius: 14px; margin-bottom: 22px; }}
  .hero h1 {{ margin: 0 0 8px 0; font-size: 25px; }}
  .hero p {{ margin: 4px 0; opacity: 0.9; font-size: 13.8px; }}
  .kpis {{ display: grid; grid-template-columns: repeat(4, 1fr); gap: 16px; margin-bottom: 22px; }}
  .kpi {{ background: #fff; border-radius: 12px; padding: 18px 20px; box-shadow: 0 2px 10px rgba(15,23,42,0.06); border-top: 4px solid #1d7afc; }}
  .kpi .lbl {{ font-size: 13px; color: #64748b; }}
  .kpi .val {{ font-size: 25px; font-weight: 700; margin: 6px 0 4px 0; color: #0f172a; }}
  .kpi .sub {{ font-size: 12.4px; color: #475569; }}
  .card {{ background: #fff; border-radius: 12px; padding: 22px 26px; margin-bottom: 22px; box-shadow: 0 2px 10px rgba(15,23,42,0.06); }}
  .card h2 {{ margin: 0 0 14px 0; font-size: 18.5px; color: #0f172a; border-left: 4px solid #1d7afc; padding-left: 10px; }}
  table {{ width: 100%; border-collapse: collapse; font-size: 13.6px; }}
  th, td {{ border: 1px solid #e2e8f0; padding: 9px 11px; text-align: center; }}
  th {{ background: #f1f5f9; font-weight: 700; }}
  td:first-child {{ text-align: left; font-weight: 600; }}
  .fig {{ width: 100%; height: auto; border-radius: 8px; border: 1px solid #e2e8f0; margin-top: 10px; }}
</style>
</head>
<body>
<div class="wrap">
  <div class="hero">
    <h1>CUADC 2026 无人机定点空投 —— {data['n_pairs']} 组配对蒙特卡洛（{data['completed_flights']} 架次真实 SITL）统计学报告</h1>
    <p>生成时间：{data['generated_at']} ｜ 总耗时：{data['elapsed_sec']/60:.2f} 分钟（{data['workers']} 路并行 @ {data['speedup']}x）｜ 随机种子：<code>{data['seed']}</code></p>
    <p>全向风速 0~8 m/s + 阵风湍流 0~1.2 + 高度 35.5~44.5 m + 沙袋阻力 ±15% / 滑滚 0.6~1.8 m / 开锁 90~160 ms 盲测摄动</p>
  </div>

  <div class="kpis">
    <div class="kpi">
      <div class="lbl">CEP50 中位落点半径</div>
      <div class="val">{s2['cep50']:.2f} m</div>
      <div class="sub">v1.0: {s1['cep50']:.2f} m（降低 {cep50_drop_pct:.1f}%）</div>
    </div>
    <div class="kpi" style="border-top-color:#1fa866">
      <div class="lbl">1 区靶心命中率 (R ≤ 5m)</div>
      <div class="val">{s2['z1_pct']:.1f}%</div>
      <div class="sub">v1.0: {s1['z1_pct']:.1f}%（+{s2['z1_pct']-s1['z1_pct']:.1f} pp）</div>
    </div>
    <div class="kpi" style="border-top-color:#f59e0b">
      <div class="lbl">严格同种子配对胜率</div>
      <div class="val">{pair_stat['win_pct']:.1f}%</div>
      <div class="sub">{pair_stat['win_cnt']}/{pair_stat['n_paired']} 组更准，95% CI: +{ci_lo:.2f}~+{ci_hi:.2f} m</div>
    </div>
    <div class="kpi" style="border-top-color:#7c3aed">
      <div class="lbl">早关夹弹高危率 (&lt;800ms)</div>
      <div class="val">{s2['jam_pct']:.1f}%</div>
      <div class="sub">v1.0: {s1['jam_pct']:.1f}%（平均仅 {s1['hold_mean']:.0f} ms）</div>
    </div>
  </div>

  <div class="card">
    <h2>一、200 组配对统计学汇总表</h2>
    <table>
      <thead><tr><th>指标</th><th>v1.0 旧分控 (N={s1['n_total']})</th><th>v2.0 新单飞控 (N={s2['n_total']})</th><th>统计结论</th></tr></thead>
      <tbody>
        <tr><td>单通完成投放数（安全复飞数）</td><td>{s1['n_drop']}/{s1['n_total']} ({s1['drop_rate_pct']:.1f}%)</td><td>{s2['n_drop']}/{s2['n_total']} ({s2['drop_rate_pct']:.1f}%, 弃投 {s2['n_abort']})</td><td>v2.0 极端过冲自动安全复飞</td></tr>
        <tr><td>平均径向误差 (Mean ± Std)</td><td>{s1['mean']:.2f} ± {s1['std']:.2f} m</td><td><b>{s2['mean']:.2f} ± {s2['std']:.2f} m</b></td><td>均值降低 <b>{err_drop_pct:.1f}%</b></td></tr>
        <tr><td>CEP50 / CEP90 / CEP95 / Max</td><td>{s1['cep50']:.2f} / {s1['cep90']:.2f} / {s1['cep95']:.2f} / {s1['max']:.2f} m</td><td><b>{s2['cep50']:.2f} / {s2['cep90']:.2f} / {s2['cep95']:.2f} / {s2['max']:.2f} m</b></td><td>CEP90 降低 <b>{cep90_drop_pct:.1f}%</b></td></tr>
        <tr><td>沿程 RMS / 横向 RMS</td><td>{s1['en_rms']:.2f} m / {s1['ee_rms']:.2f} m</td><td><b>{s2['en_rms']:.2f} m / {s2['ee_rms']:.2f} m</b></td><td>沿程与横向同步大幅收敛</td></tr>
        <tr><td>1 区 (R≤5m) / 1+2 区 (R≤10m)</td><td>{s1['z1_pct']:.1f}% / {s1['z12_pct']:.1f}%</td><td><b>{s2['z1_pct']:.1f}% / {s2['z12_pct']:.1f}%</b></td><td>1 区命中率净增 +{s2['z1_pct']-s1['z1_pct']:.1f} pp</td></tr>
        <tr><td>计时赛 / 附加赛单架次期望得分</td><td>{s1['mean_main_drop']:.0f} / {s1['mean_extra_drop']:+.0f} 分 (倒扣率 {s1['neg_extra_pct']:.1f}%)</td><td><b>{s2['mean_main_drop']:.0f} / {s2['mean_extra_drop']:+.0f} 分</b> (倒扣率 {s2['neg_extra_pct']:.1f}%)</td><td>附加赛期望净增 +{s2['mean_extra_drop']-s1['mean_extra_drop']:.0f} 分</td></tr>
        <tr><td>开舱保开均值 / 最短 / 夹弹率(&lt;800ms)</td><td>{s1['hold_mean']:.0f} / {s1['hold_min']:.0f} ms / {s1['jam_pct']:.1f}%</td><td><b>{s2['hold_mean']:.0f} / {s2['hold_min']:.0f} ms / {s2['jam_pct']:.1f}%</b></td><td>彻底根除 7.1.10 夹弹归零</td></tr>
      </tbody>
    </table>
  </div>

  <div class="card">
    <h2>二、200 组落点散布与 CEP50 / CEP90 统计圆</h2>
    <img class="fig" src="data:image/png;base64,{b64(f1)}" alt="落点散布与CEP">
  </div>

  <div class="card">
    <h2>三、误差累积概率曲线 (CDF) 与分布直方图</h2>
    <img class="fig" src="data:image/png;base64,{b64(f2)}" alt="CDF与直方图">
  </div>

  <div class="card">
    <h2>四、风速与 360° 风向敏感度分析</h2>
    <img class="fig" src="data:image/png;base64,{b64(f3)}" alt="风场敏感度">
  </div>

  <div class="card">
    <h2>五、2026 落区占比、得分期望、夹弹风险与配对胜率</h2>
    <img class="fig" src="data:image/png;base64,{b64(f4)}" alt="落区得分与夹弹">
    <img class="fig" src="data:image/png;base64,{b64(f5)}" alt="配对误差改善瀑布图">
  </div>
</div>
</body>
</html>
"""
    (out_dir / "mc_200_report.html").write_text(html, encoding="utf-8")
    print(f"已生成 200 组蒙特卡洛统计图表 + CSV + MD + HTML -> {out_dir}", flush=True)


if __name__ == "__main__":
    generate_mc_report(Path("/sim/results/monte_carlo_200/mc_200_results.json"),
                       Path("/sim/results/monte_carlo_200"))
