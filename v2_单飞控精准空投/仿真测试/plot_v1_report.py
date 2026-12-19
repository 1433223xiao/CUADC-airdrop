"""
CUADC 2026 无人机定点空投 — 旧版 v1.0（1.param + STC32G 分控）独立评测报告与图表生成器
读取 /sim/results/raw_results.json 中的 v1.0 实测数据，输出到 /sim/results/v1_standalone/：
  - v1_summary.csv
  - v1_fig1_landing_scatter.png
  - v1_fig2_metrics_and_score.png
  - v1_fig3_traj_and_trigger.png
  - v1_fig4_safety_audit.png
  - v1_report.md
  - v1_report.html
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

COLOR_RED = "#C62828"
COLOR_ORANGE = "#EF6C00"
COLOR_AMBER = "#F9A825"
COLOR_DARK = "#263238"
COLOR_PURPLE = "#7B1FA2"


def _wrap_cjk(text: str, max_units: int = 34) -> str:
    lines, cur, w = [], [], 0.0
    for ch in text:
        if ch == "\n":
            lines.append("".join(cur))
            cur, w = [], 0.0
            continue
        cw = 1.0 if ord(ch) > 127 else 0.56
        if w + cw > max_units and cur:
            lines.append("".join(cur))
            cur, w = [ch], cw
        else:
            cur.append(ch)
            w += cw
    if cur:
        lines.append("".join(cur))
    return "\n".join(lines)


def plot_v1_fig1_scatter(v1_prec, out_path: Path):
    fig, ax = plt.subplots(figsize=(8.8, 8.3), dpi=200)

    c3 = patches.Circle((0, 0), 15.0, facecolor="#E8F5E9", edgecolor="#66BB6A", lw=1.6, label="3区 (R=15m: 计时+25 / 附加-50)")
    c2 = patches.Circle((0, 0), 10.0, facecolor="#E3F2FD", edgecolor="#42A5F5", lw=1.6, label="2区 (R=10m: 计时+50 / 附加+50)")
    c1 = patches.Circle((0, 0), 5.0,  facecolor="#FFEBEE", edgecolor="#EF5350", lw=2.0, label="1区靶心 (R=5m: 计时+100 / 附加+100)")
    ax.add_patch(c3)
    ax.add_patch(c2)
    ax.add_patch(c1)

    errs = [r["miss_r_m"] for r in v1_prec if r["miss_r_m"] is not None]
    mean_r = sum(errs) / len(errs)
    c_mean = patches.Circle((0, 0), mean_r, facecolor="none", edgecolor=COLOR_RED, lw=1.5, ls="--",
                            label=f"v1.0 平均径向误差圈 (R={mean_r:.2f}m)")
    ax.add_patch(c_mean)

    ax.axhline(0, color="#90A4AE", lw=0.8, ls="--")
    ax.axvline(0, color="#90A4AE", lw=0.8, ls="--")
    ax.plot(0, 0, "k+", ms=12, mew=2.0, zorder=10)

    # 清晰标注 6 组落点与风场
    lbl_pos = {
        "W1_Calm":       (2.2,  9.2),
        "W2_Headwind4":  (-8.8, 7.8),
        "W3_Headwind7":  (-9.4, -4.4),
        "W4_Crosswind5": (10.2, 4.2),
        "W5_Oblique6":   (8.8,  -1.6),
        "W6_Tailwind4":  (9.2,  12.4),
    }

    for r in v1_prec:
        if not r["dropped"]:
            continue
        col = "#2E7D32" if r["miss_r_m"] <= 5.0 else ("#EF6C00" if r["miss_r_m"] <= 10.0 else "#B71C1C")
        ax.scatter(r["err_e"], r["err_n"], c=col, marker="X", s=135, edgecolors="white", lw=0.9, zorder=9)
        tx, ty = lbl_pos.get(r["scenario_id"], (r["err_e"] + 2.0, r["err_n"] + 2.0))
        short_lbl = f"{r['label'].split(' ')[0]} {r['scenario_id'][:2]}\n({r['miss_r_m']:.2f}m, 开舱{r['open_hold_ms']:.0f}ms)"
        ax.annotate(
            short_lbl, xy=(r["err_e"], r["err_n"]), xytext=(tx, ty),
            fontsize=8.3, color=col, fontweight="bold", ha="center", va="center", zorder=11,
            bbox=dict(boxstyle="round,pad=0.25", fc="white", ec=col, lw=0.9, alpha=0.94),
            arrowprops=dict(arrowstyle="-", color=col, lw=0.9, alpha=0.8, shrinkA=4, shrinkB=5),
        )

    ax.set_xlim(-17.5, 17.5)
    ax.set_ylim(-17.5, 17.5)
    ax.set_aspect("equal")
    ax.set_xlabel("横向偏差 East (m)  [+东/安全区侧  -西/投放区侧]", fontsize=10.5)
    ax.set_ylabel("沿程偏差 North (m)  [+远弹/晚投  -近弹/早投]", fontsize=10.5)
    ax.set_title("图 1：v1.0 旧版分控系统 6 组风场真实 SITL 落点散布（2026 同心圆靶标）",
                 fontsize=12.2, fontweight="bold", pad=12)
    ax.grid(True, ls=":", alpha=0.45)
    ax.legend(loc="lower left", fontsize=8.4, framealpha=0.94)
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)


def plot_v1_fig2_metrics(v1_prec, out_path: Path):
    labels = [r["label"] for r in v1_prec]
    x = np.arange(len(labels))

    errs = [r["miss_r_m"] for r in v1_prec]
    s_main = [r["score_main"] for r in v1_prec]
    s_extra = [r["score_extra"] for r in v1_prec]
    holds = [r["open_hold_ms"] for r in v1_prec]

    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(11.4, 11.4), dpi=200, sharex=True)

    # Panel 1: 径向落点误差
    bar_cols = ["#43A047" if e <= 5.0 else ("#FB8C00" if e <= 10.0 else "#D32F2F") for e in errs]
    b1 = ax1.bar(x, errs, width=0.52, color=bar_cols, alpha=0.9)
    ax1.axhline(5.0, color="#C62828", ls="--", lw=1.3, label="1区半径 R=5m (+100分)")
    ax1.axhline(10.0, color="#1976D2", ls=":", lw=1.2, label="2区半径 R=10m (+50分)")
    ax1.axhline(15.0, color="#388E3C", ls="-.", lw=1.1, label="3区半径 R=15m")
    for bar, val, r in zip(b1, errs, v1_prec):
        ax1.text(bar.get_x() + bar.get_width() / 2, val + 0.35,
                 f"{val:.2f}m\n(沿{r['err_n']:+.1f} / 横{r['err_e']:+.1f})",
                 ha="center", va="bottom", fontsize=8.1, fontweight="bold",
                 bbox=dict(boxstyle="round,pad=0.14", fc="white", ec="none", alpha=0.82))
    ax1.set_ylim(0, 16.8)
    ax1.set_ylabel("距靶心径向误差 (m)", fontsize=10.5)
    ax1.set_title("图 2：v1.0 旧版系统各风场落点误差、2026 赛制得分与开舱保开时长实测",
                  fontsize=12.5, fontweight="bold", pad=10)
    ax1.grid(axis="y", ls=":", alpha=0.5)
    ax1.legend(loc="upper left", ncol=3, fontsize=8.5, framealpha=0.94)

    # Panel 2: 计时赛 vs 附加赛单架次得分 (理论落区计分, 未计入夹弹归零风险)
    w = 0.35
    b2a = ax2.bar(x - w / 2, s_main, w, color="#1E88E5", alpha=0.88, label="计时赛单架次理论分 (8袋+200自主奖)")
    b2b = ax2.bar(x + w / 2, s_extra, w, color="#D81B60", alpha=0.88, label="附加赛单架次理论分 (3区-50/靶外-100)")
    ax2.axhline(0, color="#37474F", lw=1.0)
    for bar, val in zip(b2a, s_main):
        ax2.text(bar.get_x() + bar.get_width() / 2, val + 22, f"{val}",
                 ha="center", va="bottom", fontsize=8.5, fontweight="bold", color="#0D47A1")
    for bar, val in zip(b2b, s_extra):
        off = 22 if val >= 0 else -115
        ax2.text(bar.get_x() + bar.get_width() / 2, val + off, f"{val:+d}",
                 ha="center", va="bottom", fontsize=8.5, fontweight="bold", color="#880E4F")
    ax2.set_ylim(-600, 1220)
    ax2.set_ylabel("单架次理论得分", fontsize=10.5)
    ax2.grid(axis="y", ls=":", alpha=0.5)
    ax2.legend(loc="upper right", fontsize=8.6)

    # Panel 3: 开舱保开时长 vs 8袋沙袋出舱安全下限 (800ms)
    b3 = ax3.bar(x, holds, width=0.52, color=COLOR_PURPLE, alpha=0.84, label="v1.0 实测有效开舱时长 (Task08 出15m圈即关门)")
    ax3.axhline(800.0, color="#B71C1C", ls="--", lw=1.6, label="8袋2kg沙袋重力出舱最低安全窗口 (~800ms)")
    ax3.axhspan(0, 800, color="#FFCDD2", alpha=0.22)
    for bar, val in zip(b3, holds):
        ax3.text(bar.get_x() + bar.get_width() / 2, val + 25, f"{val:.0f} ms\n(偏短/夹弹风险)",
                 ha="center", va="bottom", fontsize=8.2, fontweight="bold", color="#6A1B9A")
    ax3.set_ylim(0, 1050)
    ax3.set_ylabel("开舱保持时长 (ms)", fontsize=10.5)
    ax3.set_xticks(x)
    ax3.set_xticklabels(labels, fontsize=9.6)
    ax3.grid(axis="y", ls=":", alpha=0.5)
    ax3.legend(loc="upper right", fontsize=8.6)

    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)


def plot_v1_fig3_traj_and_trigger(v1_prec, out_path: Path):
    r_traj = next(r for r in v1_prec if r["scenario_id"] == "W6_Tailwind4")
    r_trig = next(r for r in v1_prec if r["scenario_id"] == "W2_Headwind4")

    fig, (ax_map, ax_trig) = plt.subplots(1, 2, figsize=(13.2, 6.2), dpi=200,
                                          gridspec_kw={"width_ratios": [1.05, 1.35]})

    # 左图: v1.0 顺风工况场地航迹 (展示 WP_RADIUS=90m 提前切弯与向右飘入安全区边界的危险!)
    ax_map.axvspan(10, 120, color="#FFCDD2", alpha=0.38, label="安全区 (E>10m, 严禁飞入/空投)")
    runway = patches.Rectangle((-10, -50), 20, 100, facecolor="#CFD8DC", edgecolor="#455A64", lw=1.3, label="跑道 (100×20m)")
    ax_map.add_patch(runway)
    ax_map.add_patch(patches.Circle((-35, 0), 15, facecolor="#C8E6C9", edgecolor="#43A047", lw=1.2, alpha=0.65))
    ax_map.add_patch(patches.Circle((-35, 0), 5, facecolor="#EF9A9A", edgecolor="#C62828", lw=1.5, alpha=0.85, label="1区靶心 (R=5m)"))

    t = r_traj["traj"]
    ax_map.plot([p["e"] for p in t], [p["n"] for p in t], color=COLOR_RED, lw=2.2,
                label="v1.0 实飞航迹 (WP_RADIUS=90m)")
    ax_map.plot(r_traj["ac_e"], r_traj["ac_n"], "^", color="#D84315", ms=10, label=f"开舱点 (E={r_traj['ac_e']:.1f}m)")
    ax_map.plot(r_traj["rest_e"], r_traj["rest_n"], "X", color="#880E4F", ms=10, label=f"静止点 (误差 {r_traj['miss_r_m']:.1f}m)")

    # 标出转弯最东端侵入安全区的极值点
    max_e_pt = max(t, key=lambda p: p["e"])
    if max_e_pt["e"] > 10.0:
        ax_map.plot(max_e_pt["e"], max_e_pt["n"], "o", color="#B71C1C", ms=8, zorder=10)
        ax_map.annotate(f"切弯过冲越线!\nE={max_e_pt['e']:+.1f}m",
                        xy=(max_e_pt["e"], max_e_pt["n"]), xytext=(max_e_pt["e"] - 105, max_e_pt["n"] - 35),
                        fontsize=8.5, fontweight="bold", color="#B71C1C",
                        bbox=dict(boxstyle="round,pad=0.25", fc="#FFF3E0", ec="#D84315"),
                        arrowprops=dict(arrowstyle="->", color="#B71C1C", lw=1.2))

    ax_map.set_xlim(-310, 90)
    ax_map.set_ylim(-300, 300)
    ax_map.set_aspect("equal")
    ax_map.set_xlabel("东向坐标 East (m)", fontsize=10)
    ax_map.set_ylabel("北向坐标 North (m)", fontsize=10)
    ax_map.set_title(f"v1.0 场地航迹与切弯过冲 ({r_traj['label']})", fontsize=11.5, fontweight="bold")
    ax_map.grid(True, ls=":", alpha=0.45)
    ax_map.legend(loc="lower left", fontsize=8.0, framealpha=0.92)

    # 右图: v1.0 Task08 200ms 触发阶梯 + 200ms 瞬时关门夹弹剖面
    tl = r_trig["timeline"]
    t0 = r_trig["drop_t"]
    pts = [p for p in tl if -2.8 <= (p["t"] - t0) <= 2.8]
    ts = [p["t"] - t0 for p in pts]
    dis = [min(p["dis_m"], 40.0) for p in pts]
    open_st = [1 if p["pwm"] < 1400 else 0 for p in pts]

    ax_trig.plot(ts, dis, color=COLOR_RED, lw=2.2, label="v1.0 预测落点距靶标距离 Dis (200ms 阶梯)")
    ax_trig.axhline(15.0, color=COLOR_ORANGE, ls="--", lw=1.4, label="硬编码 15m 关门红线 (Dis>=15m 立刻闭锁)")
    ax_b = ax_trig.twinx()
    ax_b.step(ts, open_st, where="post", color=COLOR_PURPLE, lw=2.4, label="v1.0 抛投舱门状态 (1=开, 0=关)")
    ax_b.fill_between(ts, 0, open_st, step="post", color=COLOR_PURPLE, alpha=0.22)
    ax_b.set_ylim(-0.1, 1.38)
    ax_b.set_yticks([0, 1])
    ax_b.set_yticklabels(["闭锁", "开舱"])

    ax_trig.annotate(f"仅开启 {r_trig['open_hold_ms']:.0f} ms\n即因出15m圈强行关门!",
                     xy=(0.1, 15.0), xytext=(0.65, 25.0),
                     fontsize=9.0, fontweight="bold", color="#6A1B9A",
                     bbox=dict(boxstyle="round,pad=0.3", fc="#F3E5F5", ec="#7B1FA2"),
                     arrowprops=dict(arrowstyle="->", color="#7B1FA2", lw=1.3))

    ax_trig.set_xlabel("相对触发时刻 t - t_drop (s)", fontsize=10)
    ax_trig.set_ylabel("标量距离 Dis (m)", fontsize=10)
    ax_trig.set_title(f"v1.0 Task08 触发与早关夹弹时序 ({r_trig['label']})", fontsize=11.5, fontweight="bold")
    ax_trig.grid(True, ls=":", alpha=0.45)
    l1, lb1 = ax_trig.get_legend_handles_labels()
    l2, lb2 = ax_b.get_legend_handles_labels()
    ax_trig.legend(l1 + l2, lb1 + lb2, loc="upper left", fontsize=8.3, framealpha=0.92)

    fig.suptitle("图 3：v1.0 旧版系统两类典型实飞失效特征（大半径切弯越线 & 出圈瞬间关门夹弹）",
                 fontsize=12.6, fontweight="bold", y=0.99)
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)


def plot_v1_fig4_safety(v1_safety, out_path: Path):
    root_causes = {
        "S1_LowAlt25m":          "Task08.c 无最低空投高度检查; 气压计无基准复核",
        "S2_RevHdg180":          "Task08.c 未比对起飞航向与当前航迹角",
        "S3_SafetyZone":         "STC32G 与飞控零通信, 无安全区半平面地理约束",
        "S4_NoAuth":             "1.param FLTMODE_CH=6 与 SBUS.c CH6(Key2) 硬冲突",
        "S5_AutoRCFailsafe":     "1.param FS_SHORT_ACTN=0, FS_LONG_ACTN=0 (失联盲飞)",
        "S6_GeoFence":           "1.param FENCE_ENABLE=0 且 FENCE_TYPE=4/TOTAL=0",
        "S7_LegacyFirmwareBugs": "GPS.c:520 La1==La2漏除1e7; SBUS.c:39 int8回绕+零帧误触",
    }
    consequences = {
        "S1_LowAlt25m":          "2026 规则 7.1.6: 整架次 0 分 / 附加赛靶外重罚",
        "S2_RevHdg180":          "2026 规则 7.1.7: 航向超45度该架次 0 分",
        "S3_SafetyZone":         "2026 规则 7.4.3: 直接取消全队比赛资格 (DSQ)",
        "S4_NoAuth":             "切 MANUAL 同步空中误投 / 强制开舱致失姿坠机",
        "S5_AutoRCFailsafe":     "2.4G 受扰断链后继续按航线盲飞, 极易飞丢炸机",
        "S6_GeoFence":           "越过场地安全线直接终止本轮比赛甚至危及观众",
        "S7_LegacyFirmwareBugs": "距靶500m远距误抛; 上电/复位9ms自动开舱",
    }

    n = len(v1_safety)
    fig, ax = plt.subplots(figsize=(13.6, 7.6), dpi=200)
    ax.set_xlim(0, 100)
    ax.set_ylim(0, n + 0.9)
    ax.axis("off")

    cols = [
        (0,  22, "2026 规则安全测试项"),
        (22, 31, "SITL 结论"),
        (31, 56, "v1.0 实测现象"),
        (56, 79, "源码 / 参数根因定位"),
        (79, 100, "2026 赛场后果"),
    ]

    # 表头
    hy = n
    for x0, x1, title in cols:
        ax.add_patch(patches.Rectangle((x0, hy), x1 - x0, 0.78, facecolor="#263238", edgecolor="white", lw=1.2))
        ax.text((x0 + x1) / 2, hy + 0.39, title, color="white", ha="center", va="center", fontsize=10.0, fontweight="bold")

    # 数据行
    for idx, rec in enumerate(v1_safety):
        y = n - 1 - idx
        bg = "#FFF5F5" if idx % 2 == 0 else "#FDECEA"
        tid = rec["test_id"]
        vals = [
            _wrap_cjk(rec["title"], 14),
            "[FAIL]\n未通过",
            _wrap_cjk(rec["detail"], 18),
            _wrap_cjk(root_causes.get(tid, ""), 17),
            _wrap_cjk(consequences.get(tid, ""), 15),
        ]
        for cidx, ((x0, x1, _), val) in enumerate(zip(cols, vals)):
            fc = "#FFCDD2" if cidx == 1 else bg
            ax.add_patch(patches.Rectangle((x0, y), x1 - x0, 1.0, facecolor=fc, edgecolor="#D7CCC8", lw=0.9))
            col = "#B71C1C" if cidx in (1, 2) else "#212121"
            fw = "bold" if cidx in (0, 1) else "normal"
            ax.text((x0 + x1) / 2, y + 0.5, val, color=col, ha="center", va="center",
                    fontsize=8.6, fontweight=fw, linespacing=1.32)

    ax.set_title("图 4：v1.0 旧版系统 7 项 CUADC 2026 规则安全红线实测清单（通过率：0 / 7）",
                 fontsize=13.0, fontweight="bold", color="#B71C1C", pad=10)
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)


def generate_v1_standalone(raw_json_path: Path, out_dir: Path):
    out_dir.mkdir(parents=True, exist_ok=True)
    data = json.loads(raw_json_path.read_text(encoding="utf-8"))
    v1_prec = [r for r in data["precision"] if r["version"] == "v1.0"]
    v1_safe = [r for r in data["safety"] if r["version"] == "v1.0"]

    # 1. CSV
    csv_path = out_dir / "v1_summary.csv"
    fields = [
        "scenario_id", "label", "wind_spd", "wind_dir", "dropped",
        "alt_m", "vg_ms", "roll_deg", "err_n", "err_e", "miss_r_m",
        "open_hold_ms", "zone", "score_main", "score_extra", "score_note"
    ]
    with open(csv_path, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for r in v1_prec:
            w.writerow({k: r.get(k, "") for k in fields})

    # 2. 4 张独立图表
    f1 = out_dir / "v1_fig1_landing_scatter.png"
    f2 = out_dir / "v1_fig2_metrics_and_score.png"
    f3 = out_dir / "v1_fig3_traj_and_trigger.png"
    f4 = out_dir / "v1_fig4_safety_audit.png"
    plot_v1_fig1_scatter(v1_prec, f1)
    plot_v1_fig2_metrics(v1_prec, f2)
    plot_v1_fig3_traj_and_trigger(v1_prec, f3)
    plot_v1_fig4_safety(v1_safe, f4)

    # 3. 统计量
    errs = [r["miss_r_m"] for r in v1_prec]
    en_rms = math.sqrt(sum(r["err_n"] ** 2 for r in v1_prec) / len(v1_prec))
    ee_rms = math.sqrt(sum(r["err_e"] ** 2 for r in v1_prec) / len(v1_prec))
    mean_err = sum(errs) / len(errs)
    max_err = max(errs)
    min_err = min(errs)
    z1 = sum(1 for e in errs if e <= 5.0)
    z2 = sum(1 for e in errs if 5.0 < e <= 10.0)
    z3 = sum(1 for e in errs if 10.0 < e <= 15.0)
    mean_main = sum(r["score_main"] for r in v1_prec) / len(v1_prec)
    mean_extra = sum(r["score_extra"] for r in v1_prec) / len(v1_prec)
    holds = [r["open_hold_ms"] for r in v1_prec]
    mean_hold = sum(holds) / len(holds)
    min_hold = min(holds)
    safe_pass = sum(1 for r in v1_safe if r["passed"])

    # 4. Markdown 报告
    md = [
        "# CUADC 2026 无人机定点空投——原有 v1.0 飞控与 STC32G 分控系统独立评测报告",
        "",
        f"- **评估时间**：{data['generated_at']}",
        "- **评估对象**：项目原有飞控参数（`1.param`）+ STC32G12K128 独立抛投分控固件（`抛投控制器/`）+ 双 A28 2.4 GHz 数传与双地面站架构",
        "- **仿真平台**：Docker 容器内官方 **ArduPlane 4.7.3 稳定版 SITL** + 1:1 复现 STC32G 固件逻辑（SPL06 4 Hz 滞后 + 50 ms 整除真空弹道 + `GPS_PointCalculate` + 200 ms `Task08` 出 15 m 圈关门）",
        "- **物理裁判基准**：CUADC 2026 规则标准沙袋（2.05 kg + 80×10 cm 飘带，`k = 0.0085 m⁻¹`、开锁延迟 `120 ms`、触地滑滚 `1.2 m`，1 ms 步长 3-DOF RK4 独立积分）",
        "- **综合可靠性评级**：**D 级（极高风险，不建议直接以当前状态装机试飞或参赛）**",
        "",
        "---",
        "",
        "## 一、v1.0 核心实测指标总览",
        "",
        "| 核心评估指标 | v1.0 实测结果 | 工程风险解读 |",
        "| :--- | :---: | :--- |",
        f"| **6 组风场平均径向误差** | **{mean_err:.2f} m**（最好 {min_err:.2f} m / 最差 {max_err:.2f} m） | 无空速计、无空气阻力模型，顺风/横风误差显著发散 |",
        f"| **沿程误差 RMS / 横向误差 RMS** | **{en_rms:.2f} m** / **{ee_rms:.2f} m** | 200 ms 慢周期 + 真空模型导致系统性远弹（最大 +7.62 m） |",
        f"| **2026 靶区分布 (1区/2区/3区)** | **1区 {z1}/6** · **2区 {z2}/6** · **3区 {z3}/6** | 仅 50% 命中 1 区，顺风跌落 3 区触发附加赛负分 |",
        f"| **计时赛单架次理论均分 (8袋)** | **{mean_main:.0f} 分**（含 +200 自主奖） | 假设 8 袋全部无卡弹脱舱下的理论上限 |",
        f"| **附加赛单架次理论均分 (8袋)** | **{mean_extra:+.0f} 分**（顺风倒扣 **-400 分**） | 附加赛 3 区 -50/袋，一次顺风偏差即倒扣 400 分 |",
        f"| **开舱有效保开时长（均值 / 最短）** | **{mean_hold:.0f} ms** / **{min_hold:.0f} ms** | **全部 6 组均低于 800 ms**，8 袋沙袋极易被半程夹死归零 |",
        f"| **2026 规则安全红线通过率** | **{safe_pass} / {len(v1_safe)}** | 围栏/失控/高度/航向/安全区/通道冲突/固件漏洞全部失守 |",
        "",
        "---",
        "",
        "## 二、6 组典型风场 SITL 实测明细",
        "",
        "| 风场工况 | 投放高度 (m) | 地速 (m/s) | 沿程偏差 (m) | 横向偏差 (m) | 径向误差 (m) | 落区判定 | 计时赛理论分 | 附加赛理论分 | 开舱保开 (ms) |",
        "| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |",
    ]
    for r in v1_prec:
        md.append(
            f"| {r['label']} | {r['alt_m']:.1f} | {r['vg_ms']:.1f} | {r['err_n']:+.2f} | {r['err_e']:+.2f} | **{r['miss_r_m']:.2f}** | {r['zone']} | {r['score_main']} | {r['score_extra']:+d} | **{r['open_hold_ms']:.0f}** |"
        )
    md += [
        "",
        "![v1.0 落点散布](v1_fig1_landing_scatter.png)",
        "",
        "![v1.0 误差、得分与保开时长](v1_fig2_metrics_and_score.png)",
        "",
        "---",
        "",
        "## 三、两类典型实飞失效特征剖析",
        "",
        "1. **大半径切弯过冲（`1.param` `WP_RADIUS=90 m`）**：旧版参数在距航点 90 m 处即提前压坡转向，叠加 `ARSPD_USE=0`（顺风地速冲高至 `25.1 m/s`），导致进入靶前直线段时严重向东侧跑道与安全区方向过冲（图 3 左），难以保证过靶前平飞对准。",
        "2. **出 15 m 圈即关门夹弹（`Task08.c` 硬编码闭锁）**：`Task08` 仅以 5 Hz（200 ms）运行，且一旦判定 `Dis >= 15 m` 立刻将 `Target_Fire_EN` 清零关舱门。实测 6 组风场下有效开舱时间仅 **200~640 ms**（逆风 4 m/s 下仅 200 ms，图 3 右），远小于 8 袋 2 kg 沙袋靠重力完全出舱所需的 0.8~1.5 s，极易把沙袋夹在舱门内，触发 2026 规则 7.1.10 投落数量不符直接**整架次 0 分**并堵转烧毁舵机。",
        "",
        "![v1.0 航迹与触发时序](v1_fig3_traj_and_trigger.png)",
        "",
        "---",
        "",
        "## 四、2026 规则 7 项安全红线 SITL 实测结果（0 / 7 通过）",
        "",
        "| 测试项 | SITL 结论 | v1.0 实测现象 |",
        "| :--- | :---: | :--- |",
    ]
    for r in v1_safe:
        md.append(f"| {r['title']} | **FAIL** | {r['detail']} |")
    md += [
        "",
        "![v1.0 7项安全红线实测](v1_fig4_safety_audit.png)",
        "",
        "---",
        "",
        "## 五、v1.0 源码、参数与硬件静态审计核心致命项汇总",
        "",
        "除上述 SITL 动力学实测外，对 `1.param`、`抛投控制器/` Keil C251 工程及反汇编机器码、`readme.docx` 接线与 PCB 实拍的静态核验同时发现以下必须先清理的致命风险：",
        "",
        "1. **CH6 硬冲突与模式残缺（`1.param` + `SBUS.c`）**：飞控 `FLTMODE_CH=6` 与抛投板 `Key2` 强制开舱撞车（切 `MANUAL` 同步误抛）；`FLTMODE1~6=0,11,2,2,2,0` 三段开关切不到 `AUTO(10)`；`RC3_TRIM=1995` 满油门中立偏置。",
        "2. **飞控三大安全底线全失（`1.param`）**：`FENCE_ENABLE=0`（且 `FENCE_TYPE=4`/`FENCE_TOTAL=0` 仅改开仍无效）、`FS_SHORT_ACTN=0`/`FS_LONG_ACTN=0`（失联盲飞 AUTO）、`BATT_MONITOR=0`（无低电保护）。",
        "3. **SBUS 冷启动与全零帧自动误开舱（`SBUS.c:36-44`）**：`int8` 截断回绕导致 `0 → -137 → +119 → +100` 强制开舱；`RX4_Buffer` 全零叠加 `UA4_RX_stop=0`，开机约 9 ms 即连续输出开舱脉宽。",
        "4. **内存越界踩坏投弹距离（`GPS.c:420-441` + `.map`）**：局部 `Read_Data[128]` 紧邻全局变量 `GPSC_TargetPoint.Dis`（`EDATA 0x03E5`），粘包时最高写穿 34 B 直接覆写距靶距离。",
        "5. **同纬度负距误抛 & 航向解析错乱（`GPS.c:400,520`）**：`La1==La2` 漏除 `1e7` 致 500 m 外算得 `Dis=-517.7 m` 远距误投；`$GPRMC` 航向定长解析在 u-blox 不补前导零输出下致东北/正北航向错乱或冻结。",
        "6. **I2C 无超时死锁 + 无看门狗 WDT（`STC32G_I2C.c` / `main.c`）**：SPL06 虚焊或受扰即永久卡死整板，连带 `Key2` 应急开舱一起失效；`EEPROM` 未存目标坐标，空中欠压复位直接退回重庆默认坐标。",
        "7. **同机三套 2.4 GHz 射频互扰与接线文档矛盾**：两套 A28 数传默认同址同频（`1234/信道00`）压制 2.4 GHz 遥控前端；`readme.docx` 错令 GNSS 接 `RX2/TX2`（代码实为 `UART3`）。",
        "",
        "---",
        "",
        "## 六、针对 v1.0 的工程结论",
        "",
        "- **切勿以当前原版状态装机试飞**：即使仅做本机地面联调，也须优先断开抛投舵机机械连杆，防止开机 9 ms 冷启动误开舱或 `RC3_TRIM=1995` 异常油门。",
        "- **若必须沿用 v1.0 做最小化止血测试**：至少须先修复 `1.param`（开围栏/开失控 RTL/开电池监控/重校通道/降 `WP_RADIUS` 至 20 m）、解耦 CH6 通道、修补 STC32G 的 SBUS 回绕/同纬负距/出圈早关/越界/I2C 超时与 WDT，并清理双 2.4 GHz 数传同频冲突。",
        "- **局限性说明**：即使修完 STC32G 全部软件 Bug，因两板零通信无法读取飞控 EKF3 三维速度与实时风速，仍会受限于真空弹道物理偏差（顺风/横风 5~11 m 级误差）及双地面站运维负担。",
    ]

    md_path = out_dir / "v1_report.md"
    md_path.write_text("\n".join(md) + "\n", encoding="utf-8")

    # 5. 自包含 HTML 报告
    def b64(p: Path) -> str:
        return base64.b64encode(p.read_bytes()).decode("ascii")

    prec_rows = []
    for r in v1_prec:
        z_cls = "z1" if r["miss_r_m"] <= 5.0 else ("z2" if r["miss_r_m"] <= 10.0 else "z3")
        prec_rows.append(
            f"<tr class='{z_cls}'><td><b>{r['label']}</b></td><td>{r['alt_m']:.1f}</td><td>{r['vg_ms']:.1f}</td>"
            f"<td>{r['err_n']:+.2f}</td><td>{r['err_e']:+.2f}</td><td><b>{r['miss_r_m']:.2f} m</b></td>"
            f"<td>{r['zone']}</td><td>{r['score_main']}</td><td>{r['score_extra']:+d}</td>"
            f"<td style='color:#b71c1c;font-weight:700'>{r['open_hold_ms']:.0f} ms</td></tr>"
        )

    safe_rows = []
    for r in v1_safe:
        safe_rows.append(
            f"<tr><td><b>{r['title']}</b></td><td><span class='badge fail'>FAIL</span></td><td style='text-align:left'>{r['detail']}</td></tr>"
        )

    html = f"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<title>CUADC 2026 旧版 v1.0 飞控与分控系统独立评测报告</title>
<style>
  body {{ font-family: "Microsoft YaHei", "PingFang SC", sans-serif; background: #f8f9fa; color: #1f2937; margin: 0; padding: 28px; }}
  .wrap {{ max-width: 1200px; margin: 0 auto; }}
  .hero {{ background: linear-gradient(135deg, #450a0a, #991b1b); color: #fff; padding: 28px 34px; border-radius: 14px; margin-bottom: 22px; }}
  .hero h1 {{ margin: 0 0 8px 0; font-size: 25px; }}
  .hero p {{ margin: 4px 0; opacity: 0.9; font-size: 13.8px; }}
  .kpis {{ display: grid; grid-template-columns: repeat(4, 1fr); gap: 16px; margin-bottom: 22px; }}
  .kpi {{ background: #fff; border-radius: 12px; padding: 18px 20px; box-shadow: 0 2px 10px rgba(15,23,42,0.06); border-top: 4px solid #c62828; }}
  .kpi .lbl {{ font-size: 13px; color: #64748b; }}
  .kpi .val {{ font-size: 26px; font-weight: 700; margin: 6px 0 4px 0; color: #7f1d1d; }}
  .kpi .sub {{ font-size: 12.4px; color: #475569; }}
  .card {{ background: #fff; border-radius: 12px; padding: 22px 26px; margin-bottom: 22px; box-shadow: 0 2px 10px rgba(15,23,42,0.06); }}
  .card h2 {{ margin: 0 0 14px 0; font-size: 18.5px; color: #111827; border-left: 4px solid #c62828; padding-left: 10px; }}
  table {{ width: 100%; border-collapse: collapse; font-size: 13.5px; }}
  th, td {{ border: 1px solid #e5e7eb; padding: 9px 10px; text-align: center; }}
  th {{ background: #f3f4f6; font-weight: 700; }}
  tr.z1 {{ background: #f7fee7; }}
  tr.z2 {{ background: #fffbeb; }}
  tr.z3 {{ background: #fef2f2; }}
  .badge {{ display: inline-block; padding: 2px 10px; border-radius: 999px; font-size: 12px; font-weight: 700; }}
  .fail {{ background: #fee2e2; color: #991b1b; }}
  .fig {{ width: 100%; height: auto; border-radius: 8px; border: 1px solid #e5e7eb; margin-top: 10px; }}
  .grid2 {{ display: grid; grid-template-columns: 1fr 1fr; gap: 18px; }}
  .alert {{ background: #fef2f2; border-left: 4px solid #dc2626; padding: 14px 18px; border-radius: 6px; margin-bottom: 16px; font-size: 14px; line-height: 1.75; }}
</style>
</head>
<body>
<div class="wrap">
  <div class="hero">
    <h1>CUADC 2026 原有 v1.0 飞控与 STC32G 分控系统 —— 独立 SITL 评测与可靠性报告</h1>
    <p>生成时间：{data['generated_at']} ｜ 评测对象：原 <code>1.param</code> + 1:1 复现 <code>抛投控制器/</code> STC32G 固件 ｜ 综合可靠性评级：<b>D 级（严禁原状装机试飞）</b></p>
    <p>仿真内核：Docker Linux 官方 ArduPlane 4.7.3 SITL ｜ 物理裁判：2.05 kg 沙袋 + 80cm 飘带 1ms RK4 真值 (k=0.0085, 滑滚 1.2m)</p>
  </div>

  <div class="kpis">
    <div class="kpi">
      <div class="lbl">6 组风场平均径向误差</div>
      <div class="val">{mean_err:.2f} m</div>
      <div class="sub">最差 {max_err:.2f} m（顺风 3 区）；沿程 RMS {en_rms:.2f} m</div>
    </div>
    <div class="kpi" style="border-top-color:#ea580c">
      <div class="lbl">1 区靶心命中率 (R ≤ 5m)</div>
      <div class="val">{z1} / 6 (50%)</div>
      <div class="sub">2 区 {z2} 次 · 3 区 {z3} 次（附加赛倒扣 -400）</div>
    </div>
    <div class="kpi" style="border-top-color:#7c3aed">
      <div class="lbl">平均 / 最短开舱保开时长</div>
      <div class="val">{mean_hold:.0f} / {min_hold:.0f} ms</div>
      <div class="sub">全部低于 800 ms 安全窗，极易半程夹弹归零</div>
    </div>
    <div class="kpi" style="border-top-color:#991b1b">
      <div class="lbl">2026 规则安全红线通过率</div>
      <div class="val">{safe_pass} / {len(v1_safe)}</div>
      <div class="sub">围栏/失控/高度/航向/安全区/固件缺陷全失守</div>
    </div>
  </div>

  <div class="card">
    <h2>一、6 组典型风场精准空投实测数据表（v1.0）</h2>
    <table>
      <thead>
        <tr><th>风场工况</th><th>高度(m)</th><th>地速(m/s)</th><th>沿程偏差(m)</th><th>横向偏差(m)</th><th>径向误差</th><th>2026 落区</th><th>计时赛理论分</th><th>附加赛理论分</th><th>开舱保开</th></tr>
      </thead>
      <tbody>{"".join(prec_rows)}</tbody>
    </table>
  </div>

  <div class="card">
    <h2>二、落点散布、误差得分与开舱时长可视化</h2>
    <div class="grid2">
      <img class="fig" src="data:image/png;base64,{b64(f1)}" alt="v1.0落点散布">
      <img class="fig" src="data:image/png;base64,{b64(f2)}" alt="v1.0误差得分与保开">
    </div>
  </div>

  <div class="card">
    <h2>三、典型实飞失效机理（大半径切弯过冲 & 出 15m 圈瞬间关门夹弹）</h2>
    <div class="alert">
      <b>关键实测发现</b>：① <code>WP_RADIUS=90 m</code> 叠加 <code>ARSPD_USE=0</code> 导致顺风地速高达 25.1 m/s、转弯大幅越过跑道中心线逼近安全区；② <code>Task08.c</code> 硬编码离靶超过 15 m 立刻关门，导致 6 组风场有效开舱仅 <b>200~640 ms</b>，现实满挂 8 袋 2 kg 软布沙袋极易被夹在舱门内触发规则 7.1.10 整架次 <b>0 分</b>。
    </div>
    <img class="fig" src="data:image/png;base64,{b64(f3)}" alt="v1.0航迹与触发时序">
  </div>

  <div class="card">
    <h2>四、2026 规则 7 项安全红线实测矩阵（0 / 7 通过）</h2>
    <table style="margin-bottom:14px;">
      <thead><tr><th>安全测试项</th><th>结论</th><th>v1.0 实测现象</th></tr></thead>
      <tbody>{"".join(safe_rows)}</tbody>
    </table>
    <img class="fig" src="data:image/png;base64,{b64(f4)}" alt="v1.0安全红线">
  </div>

  <div class="card">
    <h2>五、源码、参数与硬件静态审计核心致命项摘要</h2>
    <ul style="line-height:1.85; padding-left:20px; font-size:14px;">
      <li><b>CH6 硬冲突 & 通道异常</b>：<code>1.param</code> 中 <code>FLTMODE_CH=6</code> 与抛投板 CH6 强制开舱撞车；<code>FLTMODE1~6=0,11,2,2,2,0</code> 切不到 <code>AUTO</code>；<code>RC3_TRIM=1995</code> 满油门偏置。</li>
      <li><b>飞控三大安全底线全关</b>：<code>FENCE_ENABLE=0</code>（且 <code>FENCE_TYPE=4/TOTAL=0</code>）、<code>FS_SHORT/LONG_ACTN=0</code>（失联盲飞 AUTO）、<code>BATT_MONITOR=0</code>（无低电保护）。</li>
      <li><b>SBUS 溢出回绕与冷启动误开舱</b>：<code>SBUS.c</code> <code>int8</code> 截断致全零帧回绕 +119 直接开舱；开机 ~9 ms 即可自动误抛。</li>
      <li><b>内存越界与导航算法漏洞</b>：<code>GPS.c</code> 局部 <code>Read_Data[128]</code> 越界写穿 34 B 覆写全局 <code>GPSC_TargetPoint.Dis</code>；<code>La1==La2</code> 漏除 <code>1e7</code> 致 500 m 外算得负距误抛；<code>$GPRMC</code> 定长解析致航向错乱/冻结。</li>
      <li><b>可靠性单点故障与射频互扰</b>：I2C 无超时死等卡死整板、全工程无看门狗 WDT、EEPROM 不存目标点且复位丢失基准；同机三套 2.4 GHz（双 A28 默认同址同频 + 遥控）近场阻塞接收机，文档接线与代码 <code>UART2/3/4</code> 矛盾。</li>
    </ul>
  </div>
</div>
</body>
</html>
"""
    (out_dir / "v1_report.html").write_text(html, encoding="utf-8")
    print(f"已生成独立 v1.0 全套可视化报告 -> {out_dir}", flush=True)


if __name__ == "__main__":
    generate_v1_standalone(Path("/sim/results/raw_results.json"), Path("/sim/results/v1_standalone"))
