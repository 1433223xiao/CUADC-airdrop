"""
生成技术论证报告专用两张高清工程原理示意图 (严禁包含任何 v3 内容, 仅对比 v1 与 v2):
  1. arch_v1_vs_v2.png        — 系统架构与硬件拓扑对比图 (v1 双板割裂 vs v2 单飞控闭环)
  2. geo_trigger_v1_vs_v2.png — 投弹触发几何机理对比图 (v1 标量反弹早关 vs v2 点乘过零保开)
"""

from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as patches
import numpy as np

plt.rcParams["font.sans-serif"] = ["WenQuanYi Zen Hei", "SimHei", "Microsoft YaHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

OUT_DIR = Path("/sim/results/report_diagrams")
OUT_DIR.mkdir(parents=True, exist_ok=True)


def draw_box(ax, x, y, w, h, title, sub="", fc="#FFFFFF", ec="#37474F", tc="#111827", lw=1.6, title_fs=9.4, sub_fs=7.8):
    box = patches.FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.012,rounding_size=0.015",
                                 facecolor=fc, edgecolor=ec, linewidth=lw, zorder=4)
    ax.add_patch(box)
    if sub:
        ax.text(x + w / 2, y + h * 0.64, title, ha="center", va="center",
                fontsize=title_fs, fontweight="bold", color=tc, zorder=5)
        ax.text(x + w / 2, y + h * 0.30, sub, ha="center", va="center",
                fontsize=sub_fs, color="#374151", zorder=5, linespacing=1.25)
    else:
        ax.text(x + w / 2, y + h / 2, title, ha="center", va="center",
                fontsize=title_fs, fontweight="bold", color=tc, zorder=5)


def draw_arrow(ax, x1, y1, x2, y2, label="", col="#455A64", ls="-", lw=1.6, lbl_dx=0.0, lbl_dy=0.018, fs=7.6):
    ax.annotate("", xy=(x2, y2), xytext=(x1, y1),
                arrowprops=dict(arrowstyle="-|>", color=col, lw=lw, ls=ls, mutation_scale=13), zorder=3)
    if label:
        mx, my = (x1 + x2) / 2 + lbl_dx, (y1 + y2) / 2 + lbl_dy
        ax.text(mx, my, label, ha="center", va="center", fontsize=fs, fontweight="bold", color=col,
                bbox=dict(boxstyle="round,pad=0.14", fc="white", ec="none", alpha=0.88), zorder=6)


def make_arch_diagram(out_path: Path):
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(13.6, 10.6), dpi=220)

    # ==================== 上半图: v1.0 旧分控架构 ====================
    ax1.set_xlim(0, 1)
    ax1.set_ylim(0, 1)
    ax1.axis("off")
    bg1 = patches.FancyBboxPatch((0.008, 0.02), 0.984, 0.94, boxstyle="round,pad=0.01,rounding_size=0.02",
                                 facecolor="#FFF8F8", edgecolor="#E57373", lw=2.0, zorder=1)
    ax1.add_patch(bg1)
    ax1.text(0.025, 0.915, "v1.0 原有双板分控架构 —— 状态割裂 · 通道撞车 · 三套 2.4G 同频互扰 · 零安全联锁",
             fontsize=12.0, fontweight="bold", color="#B71C1C", va="center")

    # 左侧传感器/遥控
    draw_box(ax1, 0.03, 0.62, 0.19, 0.21, "C-RTK 9Ps GNSS", "降级输出 NMEA (5Hz)\n16条语句撑爆160B缓冲", fc="#FFF3E0", ec="#EF6C00", tc="#BF360C")
    draw_box(ax1, 0.03, 0.34, 0.19, 0.20, "2.4GHz SBUS 接收机", "CH6 同时控模式与开舱!\n无 Failsafe 标志位校验", fc="#FFEBEE", ec="#C62828", tc="#B71C1C")
    draw_box(ax1, 0.03, 0.08, 0.19, 0.19, "SPL06 气压计 (I2C)", "4Hz 滞后 + 线性压高\nI2C 死等无超时卡死整板", fc="#FFEBEE", ec="#C62828", tc="#B71C1C")

    # 中间双板 (零通信!)
    draw_box(ax1, 0.34, 0.59, 0.27, 0.24, "CUAV V5 Nano 飞控", "1.param: 围栏关 / 失控不RTL\n电池监控关 / WP_RADIUS=90m\n无空速计 · 仅管飞行不管空投", fc="#ECEFF1", ec="#546E7A", tc="#263238")
    draw_box(ax1, 0.34, 0.14, 0.27, 0.26, "STC32G12K128 抛投板", "5Hz Task08 · 纯真空无风公式\n无IMU/无姿态/无看门狗 WDT\n开机9ms误开舱 · 出15m圈关门", fc="#FFCDD2", ec="#B71C1C", tc="#7F1D1D", lw=2.0)

    # 双板割裂红叉标注
    ax1.plot([0.475, 0.475], [0.40, 0.59], color="#D32F2F", ls=":", lw=2.2, zorder=3)
    ax1.text(0.475, 0.495, "[X] 两板零数字通信 (状态彻底割裂!)\n抛投板拿不到 EKF3 姿态/速度/风速/模式",
             ha="center", va="center", fontsize=8.3, fontweight="bold", color="#B71C1C",
             bbox=dict(boxstyle="round,pad=0.22", fc="#FFEBEE", ec="#D32F2F", lw=1.2), zorder=7)

    # 右侧双数传 + 执行机构
    draw_box(ax1, 0.72, 0.65, 0.24, 0.18, "A28 数传 #1 (2.4GHz)", "默认址1234/信道00 -> Mission Planner", fc="#FFF3E0", ec="#E65100", tc="#BF360C")
    draw_box(ax1, 0.72, 0.39, 0.24, 0.18, "A28 数传 #2 (2.4GHz)", "同址同频撞包! -> VB6 老旧上位机\n(强近场压制同机 2.4G 遥控前端)", fc="#FFCDD2", ec="#C62828", tc="#7F1D1D")
    draw_box(ax1, 0.72, 0.10, 0.24, 0.20, "抛投释放舵机 (50Hz)", "5V 供电未完全隔离易拉垮复位\n有效开舱仅 200~640ms 易夹弹", fc="#FFEBEE", ec="#C62828", tc="#B71C1C")

    # 连线 v1
    draw_arrow(ax1, 0.22, 0.75, 0.34, 0.73, "NMEA 5Hz", col="#E65100", lbl_dy=0.03)
    draw_arrow(ax1, 0.22, 0.67, 0.34, 0.34, "拆线 NMEA", col="#C62828", lbl_dx=0.015, lbl_dy=-0.04)
    draw_arrow(ax1, 0.22, 0.48, 0.34, 0.65, "CH6=模式", col="#C62828", lbl_dx=-0.018, lbl_dy=0.04)
    draw_arrow(ax1, 0.22, 0.39, 0.34, 0.26, "CH6=强制开舱\n(硬冲突!)", col="#B71C1C", lw=2.0, lbl_dx=-0.012, lbl_dy=-0.045, fs=7.2)
    draw_arrow(ax1, 0.22, 0.17, 0.34, 0.20, "I2C 死锁隐患", col="#B71C1C", lbl_dy=-0.03)
    draw_arrow(ax1, 0.61, 0.74, 0.72, 0.74, "MAVLink1", col="#E65100", lbl_dy=0.03)
    draw_arrow(ax1, 0.61, 0.31, 0.72, 0.47, "无ACK串口", col="#C62828", lbl_dy=0.03)
    draw_arrow(ax1, 0.61, 0.20, 0.72, 0.20, "软件PWM", col="#B71C1C", lbl_dy=-0.03)
    ax1.annotate("", xy=(0.84, 0.57), xytext=(0.84, 0.65),
                 arrowprops=dict(arrowstyle="<->", color="#D32F2F", lw=2.0, ls="--"), zorder=6)
    ax1.text(0.84, 0.61, "同频互扰!", ha="center", va="center", fontsize=7.8, fontweight="bold", color="#B71C1C",
             bbox=dict(boxstyle="round,pad=0.12", fc="#FFFDE7", ec="#D32F2F"), zorder=7)

    # ==================== 下半图: v2.0 新单飞控架构 ====================
    ax2.set_xlim(0, 1)
    ax2.set_ylim(0, 1)
    ax2.axis("off")
    bg2 = patches.FancyBboxPatch((0.008, 0.02), 0.984, 0.94, boxstyle="round,pad=0.01,rounding_size=0.02",
                                 facecolor="#F4F9FF", edgecolor="#1D7AFC", lw=2.0, zorder=1)
    ax2.add_patch(bg2)
    ax2.text(0.025, 0.915, "v2.0 重构单飞控原生架构 —— 砍掉分控板与第二套数传 · EKF3+空速融合 · 50Hz Lua 闭环 · 电源隔离",
             fontsize=12.0, fontweight="bold", color="#0D47A1", va="center")

    # 左侧传感器/遥控/电源 (全部已有硬件!)
    draw_box(ax2, 0.03, 0.67, 0.21, 0.17, "C-RTK 9Ps GNSS (已有)", "升级原生 UBX 二进制 10Hz\n直入 SERIAL3 · 恢复三维速度 Vd", fc="#E8F5E9", ec="#2E7D32", tc="#1B5E20")
    draw_box(ax2, 0.03, 0.46, 0.21, 0.17, "I2C 数字空速计 (已有)", "实时测空速 -> EKF3 估算三维风场\n攻克逆/顺/侧风物理盲区", fc="#E8F5E9", ec="#2E7D32", tc="#1B5E20")
    draw_box(ax2, 0.03, 0.25, 0.21, 0.17, "WFLY ET16 Pro 16CH (已有)", "通道全解耦: CH6模式 / CH7 RTL\nCH8授权 / CH9应急 / CH10录靶", fc="#E3F2FD", ec="#1565C0", tc="#0D47A1")
    draw_box(ax2, 0.03, 0.05, 0.21, 0.16, "CUAV HV_PM 电流计 (已有)", "Power1 独立供飞控+传感\nBATT_MONITOR=4 低电自动RTL", fc="#E3F2FD", ec="#1565C0", tc="#0D47A1")

    # 中间核心: CUAV V5 Nano 单飞控 + 原生 Lua 引擎
    outer_fc = patches.FancyBboxPatch((0.33, 0.10), 0.33, 0.74, boxstyle="round,pad=0.012,rounding_size=0.02",
                                      facecolor="#DBEAFE", edgecolor="#1D4ED8", lw=2.3, zorder=3)
    ax2.add_patch(outer_fc)
    ax2.text(0.495, 0.79, "CUAV V5 Nano 核心飞控 (STM32F765)", ha="center", va="center",
             fontsize=10.5, fontweight="bold", color="#1E3A8A", zorder=5)
    draw_box(ax2, 0.355, 0.54, 0.28, 0.20, "ArduPlane 内核 + EKF3 融合", "400Hz IMU + 10Hz UBX + 气压 + 空速\n三重地理围栏 · RC失联先CIRCLE后RTL\nWP_RADIUS=20m · 黑匣子全记录", fc="#FFFFFF", ec="#2563EB", tc="#1E40AF", title_fs=9.0, sub_fs=7.6)
    draw_box(ax2, 0.355, 0.14, 0.28, 0.31, "原生 Lua 沙箱: airdrop_2026.lua", "50Hz (20ms) 内存直读 EKF3 零延迟\n3-DOF RK2 阻力+风场+滑滚弹道\n速度点乘过零 + 6重2026规则硬联锁\n强制保开 >=3.5s 单次锁存防夹弹\n32项 AIRD_* 原生参数在线可调", fc="#ECFDF5", ec="#059669", tc="#065F46", lw=1.8, title_fs=9.0, sub_fs=7.6)

    draw_arrow(ax2, 0.495, 0.54, 0.495, 0.45, "内部共享内存直读", col="#059669", lw=2.0, lbl_dx=0.0, lbl_dy=0.0)

    # 右侧精简链路 + 电源隔离执行机构
    draw_box(ax2, 0.74, 0.62, 0.22, 0.21, "单套 A28 数传 (TELEM1)", "砍掉第二套数传, 彻底消除同频撞包!\nMAVLink2 单 Mission Planner 统一监控\n(DRP_S / DRP_XT / DRP_BLK 实时回传)", fc="#E8F5E9", ec="#2E7D32", tc="#1B5E20")
    draw_box(ax2, 0.74, 0.34, 0.22, 0.21, "独立 5V/6V UBEC (已有)", "独立为舵面与抛投大扭力舵机供电\n仅与飞控共地GND/信号S\n杜绝舵机堵转拉垮飞控 5V 复位", fc="#E0F2FE", ec="#0284C7", tc="#0369A1")
    draw_box(ax2, 0.74, 0.08, 0.22, 0.20, "主抛投释放舵机 (AUX1)", "V5 Nano SERVO9 硬件 PWM 直出\n保开 >=3500ms 彻底根除卡弹\n(预留 AUX2~4 2027 多仓扩展)", fc="#ECFDF5", ec="#059669", tc="#065F46")

    # 连线 v2
    draw_arrow(ax2, 0.24, 0.75, 0.33, 0.70, "UBX 10Hz", col="#2E7D32", lbl_dy=0.03)
    draw_arrow(ax2, 0.24, 0.54, 0.33, 0.60, "I2C 空速", col="#2E7D32", lbl_dy=0.03)
    draw_arrow(ax2, 0.24, 0.33, 0.33, 0.36, "16CH SBUS", col="#1565C0", lbl_dy=0.03)
    draw_arrow(ax2, 0.24, 0.13, 0.33, 0.18, "航电独立供电", col="#1565C0", lbl_dy=-0.03)
    draw_arrow(ax2, 0.66, 0.71, 0.74, 0.72, "MAVLink2", col="#2E7D32", lbl_dy=0.03)
    draw_arrow(ax2, 0.66, 0.22, 0.74, 0.19, "硬件PWM信号", col="#059669", lbl_dy=-0.03)
    draw_arrow(ax2, 0.85, 0.34, 0.85, 0.28, "独立大电流", col="#0284C7", lbl_dx=0.06, lbl_dy=0.0)

    fig.suptitle("图 2-1：CUADC 2026 空投飞控系统 v1.0（双板分控）与 v2.0（单飞控原生闭环）架构对比",
                 fontsize=13.5, fontweight="bold", y=0.985)
    fig.tight_layout(rect=[0, 0, 1, 0.965])
    fig.savefig(out_path)
    plt.close(fig)


def make_geo_trigger_diagram(out_path: Path):
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.6, 5.8), dpi=220)

    # ==================== 左图: v1 标量 15m 圈反弹触发 + 出圈早关 ====================
    ax1.set_xlim(-22, 22)
    ax1.set_ylim(-22, 24)
    ax1.set_aspect("equal")
    ax1.add_patch(patches.Circle((0, 0), 15.0, facecolor="#FFEBEE", edgecolor="#E53935", lw=1.8, ls="--", label="硬编码 15m 圈门限"))
    ax1.add_patch(patches.Circle((0, 0), 5.0, facecolor="#FFCDD2", edgecolor="#B71C1C", lw=1.4, label="1区靶心 (R=5m)"))
    ax1.plot(0, 0, "k+", ms=11, mew=2.0, zorder=10)
    ax1.text(0.8, -1.8, "靶心", fontsize=9.0, fontweight="bold")

    # 预测落点离散轨迹 (200ms 一拍, 每拍约 4m, 侧偏 6m)
    xs1 = np.full(10, 6.0)
    ys1 = np.array([-18, -14, -10, -6, -2, 2, 6, 10, 14, 18])
    ax1.plot(xs1, ys1, color="#90A4AE", lw=1.4, ls=":", zorder=4)
    for idx, (x, y) in enumerate(zip(xs1, ys1)):
        if idx == 4:
            col, mk, sz = "#FB8C00", "o", 65  # 最近点 (-2)
        elif idx == 5:
            col, mk, sz = "#D32F2F", "X", 110  # 反弹后第1拍 (+2) 才触发!
        elif idx == 8:
            col, mk, sz = "#7B1FA2", "s", 80  # 出15m圈 (+14 -> 下一拍立即关门!)
        else:
            col, mk, sz = "#607D8B", "o", 36
        ax1.scatter(x, y, c=col, marker=mk, s=sz, zorder=8)

    ax1.annotate("最近点 (Dis最小)\n但不触发!", xy=(6, -2), xytext=(-19, -7),
                 fontsize=8.4, fontweight="bold", color="#E65100",
                 bbox=dict(boxstyle="round,pad=0.22", fc="#FFF3E0", ec="#FB8C00"),
                 arrowprops=dict(arrowstyle="->", color="#E65100", lw=1.2))
    ax1.annotate("晚1拍(200ms)反弹变大\n才触发开舱 (打远弹!)", xy=(6, 2), xytext=(-20.5, 6.5),
                 fontsize=8.4, fontweight="bold", color="#B71C1C",
                 bbox=dict(boxstyle="round,pad=0.22", fc="#FFEBEE", ec="#D32F2F"),
                 arrowprops=dict(arrowstyle="->", color="#D32F2F", lw=1.3))
    ax1.annotate("刚出 15m 圈立刻关门!\n有效开舱仅 200~640ms 夹弹", xy=(6, 14), xytext=(-20.5, 16.5),
                 fontsize=8.4, fontweight="bold", color="#6A1B9A",
                 bbox=dict(boxstyle="round,pad=0.22", fc="#F3E5F5", ec="#7B1FA2"),
                 arrowprops=dict(arrowstyle="->", color="#7B1FA2", lw=1.3))

    ax1.set_xlabel("横向坐标 East (m)", fontsize=10)
    ax1.set_ylabel("沿程坐标 North (m) [飞行方向 ↑]", fontsize=10)
    ax1.set_title("v1.0：无符号标量距离反弹触发（5Hz 滞后 + 出圈关门）", fontsize=11.0, fontweight="bold", color="#B71C1C")
    ax1.grid(True, ls=":", alpha=0.4)
    ax1.legend(loc="lower left", fontsize=8.2, framealpha=0.92)

    # ==================== 右图: v2 速度点乘过零 + 横向走廊 + 3.5s 锁存 ====================
    ax2.set_xlim(-22, 22)
    ax2.set_ylim(-22, 24)
    ax2.set_aspect("equal")

    # 横向走廊 |xt| <= 8m
    corridor = patches.Rectangle((-8.0, -22), 16.0, 46.0, facecolor="#E3F2FD", edgecolor="#42A5F5",
                                 lw=1.3, ls="--", alpha=0.55, label="横向走廊 |DRP_XT| ≤ 8m")
    ax2.add_patch(corridor)
    ax2.add_patch(patches.Circle((0, 0), 5.0, facecolor="#E8F5E9", edgecolor="#2E7D32", lw=1.6, label="1区靶心 (R=5m)"))
    ax2.axhline(0, color="#059669", lw=2.0, ls="-.", label="过零触发线 (DRP_S = 0)")
    ax2.plot(0, 0, "k+", ms=11, mew=2.0, zorder=10)
    ax2.text(0.8, -1.9, "靶心", fontsize=9.0, fontweight="bold")

    # 连续平滑进近向量示意
    px, py = -2.2, -13.0
    ax2.scatter([px], [py], c="#1D7AFC", s=85, zorder=9)
    # 速度单位向量 u
    ax2.annotate("", xy=(px, py + 7.5), xytext=(px, py),
                 arrowprops=dict(arrowstyle="-|>", color="#1D7AFC", lw=2.4, mutation_scale=15), zorder=9)
    ax2.text(px - 6.2, py + 3.8, "速度单位向量\nu = Vg/|Vg|", fontsize=8.3, fontweight="bold", color="#0D47A1", ha="center",
             bbox=dict(boxstyle="round,pad=0.14", fc="white", ec="none", alpha=0.85))

    # 预测落点 -> 靶心向量 rem
    ax2.annotate("", xy=(0, 0), xytext=(px, py),
                 arrowprops=dict(arrowstyle="-|>", color="#D97706", lw=2.2, ls="--", mutation_scale=14), zorder=8)
    ax2.text(2.4, -7.2, "剩余矢量 rem\n(预测落点->靶心)", fontsize=8.3, fontweight="bold", color="#B45309", ha="left")

    # 过零触发点 + 保开锁存绿色轨迹
    ax2.plot([-2.2, -2.2], [-13, 0], color="#1D7AFC", lw=1.6, ls=":", zorder=5)
    ax2.scatter([-2.2], [0.0], c="#059669", marker="*", s=200, edgecolors="black", lw=0.8, zorder=11)
    ax2.plot([-2.2, -2.2], [0, 19], color="#059669", lw=3.8, alpha=0.75, zorder=6)

    ax2.annotate("s_rem = rem·u\n从正->0 瞬间开舱!\n(50Hz 延迟 <20ms)", xy=(-2.2, 0.0), xytext=(-20.8, 3.5),
                 fontsize=8.4, fontweight="bold", color="#065F46",
                 bbox=dict(boxstyle="round,pad=0.25", fc="#ECFDF5", ec="#059669"),
                 arrowprops=dict(arrowstyle="->", color="#059669", lw=1.4))
    ax2.annotate("触发后强制保开 >=3.5s\n单次锁存绝不中途关门!", xy=(-2.2, 13.0), xytext=(3.8, 13.5),
                 fontsize=8.4, fontweight="bold", color="#065F46",
                 bbox=dict(boxstyle="round,pad=0.25", fc="#ECFDF5", ec="#059669"),
                 arrowprops=dict(arrowstyle="->", color="#059669", lw=1.3))
    ax2.text(0, -19.5, "1) 先在 1.5~80m 连续3帧递减锁进 APPROACH\n2) 6重2026规则硬联锁全绿(Blk=0)方可触发",
             ha="center", va="center", fontsize=8.1, fontweight="bold", color="#1E3A8A",
             bbox=dict(boxstyle="round,pad=0.25", fc="white", ec="#3B82F6", alpha=0.92), zorder=10)

    ax2.set_xlabel("横向坐标 East (m)", fontsize=10)
    ax2.set_ylabel("沿程坐标 North (m) [飞行方向 ↑]", fontsize=10)
    ax2.set_title("v2.0：速度点乘过零触发（50Hz 零滞后 + 走廊门控 + 3.5s 保开）", fontsize=11.0, fontweight="bold", color="#0D47A1")
    ax2.grid(True, ls=":", alpha=0.4)
    ax2.legend(loc="upper left", fontsize=8.0, framealpha=0.92)

    fig.suptitle("图 3-1：v1.0 与 v2.0 抛投触发几何机理及防夹弹策略对比", fontsize=13.2, fontweight="bold", y=0.99)
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)


if __name__ == "__main__":
    make_arch_diagram(OUT_DIR / "arch_v1_vs_v2.png")
    make_geo_trigger_diagram(OUT_DIR / "geo_trigger_v1_vs_v2.png")
    print("Generated architecture and geometry diagrams ->", OUT_DIR)
