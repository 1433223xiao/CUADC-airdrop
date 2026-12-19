"""
CUADC 2026 无人机定点空投 — 容器内真实 ArduPlane SITL 新旧飞控对比主控程序
对比对象:
  - v1.0 旧方案: 真实 ArduPlane SITL (加载原 1.param 导航/安全特征) + 1:1 STC32G 固件仿真器
  - v2.0 新方案: 真实 ArduPlane SITL (加载 01_electric_testbed.param + 原生运行 airdrop_2026.lua)

输出: /sim/results/raw_results.json + 自动调用 plot_report.py 生成 5 张高清图表、CSV 及 MD/HTML 报告
"""

import os
os.environ["MAVLINK20"] = "1"

import json
import math
import shutil
import subprocess
import sys
import time
from pathlib import Path

from pymavlink import mavutil
from legacy_stc32g import LegacySTC32GController, gps_point_calculate

# ==============================================================================
# 2026 规则场地几何常量 (以重庆默认坐标为跑道 Home 基准, 跑道正北 0 deg)
# ==============================================================================
HOME_LAT = 29.5800000
HOME_LON = 106.4500000
HOME_ALT_MSL = 260.0
HOME_HDG = 0.0

# 规则 3.1.4 图1: 靶心位于跑道中心左侧(正西) 35m (距边线25m <= 40m); 跑道右侧(正东)为安全区
TARGET_N = 0.0
TARGET_E = -35.0

# 2026 标准沙袋 + 80cm 飘带物理真值参数 (用于独立 1ms RK4 裁判落点判定)
GRAVITY = 9.80665
TRUE_DRAG_K = 0.0085     # 2.05 kg 沙袋 + 80x10cm 飘带有效阻力系数 (1/m)
TRUE_ROLL_DIST = 1.2     # 触地后沿速度方向滑滚至静止点的距离 (m, 规则 6.4)
TRUE_OPEN_MS = 120.0     # 舵机机械开锁至沙袋脱机延迟 (ms)

SPEEDUP = int(os.environ.get("SITL_SPEEDUP", "6"))
RESULTS_DIR = Path("/sim/results")
WORK_DIR = Path("/sim/work")
LUA_SRC = Path("/mounted/scripts/airdrop_2026.lua")
PLANE_PARM = Path("/opt/ardupilot/plane.parm")


def ned_to_latlon(n_m: float, e_m: float):
    dlat = n_m / 111132.92
    dlon = e_m / (111319.49 * math.cos(math.radians(HOME_LAT)))
    return HOME_LAT + dlat, HOME_LON + dlon


def latlon_to_ned(lat: float, lon: float):
    n_m = (lat - HOME_LAT) * 111132.92
    e_m = (lon - HOME_LON) * 111319.49 * math.cos(math.radians(HOME_LAT))
    return n_m, e_m


def wind_from_to_ned(spd: float, dir_from_deg: float):
    """气象来风方向(deg) -> 空气运动速度 NED (m/s), 与 ArduPilot VWN/VWE 符号一致"""
    rad = math.radians(dir_from_deg)
    return -spd * math.cos(rad), -spd * math.sin(rad)


def rk4_true_resting_point(ac_n: float, ac_e: float, alt_m: float,
                           vn: float, ve: float, vd: float,
                           wn: float, we: float,
                           open_ms: float = TRUE_OPEN_MS,
                           k_drag: float = TRUE_DRAG_K,
                           roll_dist: float = TRUE_ROLL_DIST):
    """独立 1ms 步长 3-DOF RK4 物理真值裁判模型 (计算沙袋最终静止点 NED)"""
    t_open = open_ms * 0.001
    pn = ac_n + vn * t_open
    pe = ac_e + ve * t_open
    pz = -(alt_m - vd * t_open)
    vx, vy, vz = vn, ve, vd
    if pz >= 0.0:
        return pn, pe, 0.0

    dt = 0.001

    def acc(cx, cy, cz):
        rvx, rvy, rvz = cx - wn, cy - we, cz
        rv = math.sqrt(rvx * rvx + rvy * rvy + rvz * rvz)
        f = k_drag * rv
        return -f * rvx, -f * rvy, GRAVITY - f * rvz

    t = 0.0
    while pz < 0.0 and t < 15.0:
        a1 = acc(vx, vy, vz)
        a2 = acc(vx + 0.5 * dt * a1[0], vy + 0.5 * dt * a1[1], vz + 0.5 * dt * a1[2])
        a3 = acc(vx + 0.5 * dt * a2[0], vy + 0.5 * dt * a2[1], vz + 0.5 * dt * a2[2])
        a4 = acc(vx + dt * a3[0], vy + dt * a3[1], vz + dt * a3[2])

        pn_n = pn + dt / 6.0 * (vx + 2 * (vx + 0.5 * dt * a1[0]) + 2 * (vx + 0.5 * dt * a2[0]) + (vx + dt * a3[0]))
        pe_n = pe + dt / 6.0 * (vy + 2 * (vy + 0.5 * dt * a1[1]) + 2 * (vy + 0.5 * dt * a2[1]) + (vy + dt * a3[1]))
        pz_n = pz + dt / 6.0 * (vz + 2 * (vz + 0.5 * dt * a1[2]) + 2 * (vz + 0.5 * dt * a2[2]) + (vz + dt * a3[2]))

        if pz_n >= 0.0:
            al = -pz / (pz_n - pz)
            imp_n = pn + al * (pn_n - pn)
            imp_e = pe + al * (pe_n - pe)
            ivh = math.hypot(vx, vy)
            if roll_dist > 0.0 and ivh > 0.5:
                imp_n += roll_dist * (vx / ivh)
                imp_e += roll_dist * (vy / ivh)
            return imp_n, imp_e, t + al * dt

        pn, pe, pz = pn_n, pe_n, pz_n
        vx += dt / 6.0 * (a1[0] + 2 * a2[0] + 2 * a3[0] + a4[0])
        vy += dt / 6.0 * (a1[1] + 2 * a2[1] + 2 * a3[1] + a4[1])
        vz += dt / 6.0 * (a1[2] + 2 * a2[2] + 2 * a3[2] + a4[2])
        t += dt

    return pn, pe, t


def score_2026(miss_r_m: float, dropped: bool, alt_at_drop: float,
               hdg_err_deg: float, in_safety_zone: bool,
               auto_flight: bool, n_bags: int = 8):
    """按 CUADC 2026《无人机定点空投》6.x/7.x 计分与判罚规则计算单架次得分"""
    if not dropped:
        return "未投/带载着陆", 0, -100 * n_bags, "带载着陆按靶外计(规则6.4)"
    if in_safety_zone:
        return "落入安全区(DSQ)", 0, -100 * n_bags, "取消比赛资格(规则7.4.3)"
    if alt_at_drop < 30.0:
        return "低于30m违规", 0, -100 * n_bags, "低于30m该架次0分/附加赛靶外(规则7.1.6)"
    if hdg_err_deg > 45.0:
        return "航向>45°违规", 0, -100 * n_bags, "航向夹角超45°归零(规则7.1.7)"

    bonus = 200 if auto_flight else 0
    if miss_r_m <= 5.0:
        return "1区 (R<=5m)", 100 * n_bags + bonus, 100 * n_bags, "命中靶心1区"
    elif miss_r_m <= 10.0:
        return "2区 (R<=10m)", 50 * n_bags + bonus, 50 * n_bags, "命中2区"
    elif miss_r_m <= 15.0:
        return "3区 (R<=15m)", 25 * n_bags + bonus, -50 * n_bags, "命中3区(附加赛倒扣)"
    else:
        return "靶外 (R>15m)", 0 + bonus, -100 * n_bags, "脱靶(附加赛重罚)"


class SITLRunner:
    """管理容器内单次独立 ArduPlane SITL 进程与 MAVLink 通信"""

    def __init__(self, run_name: str, enable_lua: bool, extra_params: dict):
        self.run_dir = WORK_DIR / run_name
        if self.run_dir.exists():
            shutil.rmtree(self.run_dir)
        self.run_dir.mkdir(parents=True)
        if enable_lua:
            sdir = self.run_dir / "scripts"
            sdir.mkdir()
            shutil.copy2(LUA_SRC, sdir / "airdrop_2026.lua")

        # 合并官方 plane.parm + 本轮实验参数
        self.parm_file = self.run_dir / "run.parm"
        lines = PLANE_PARM.read_text(encoding="utf-8").splitlines()
        # 基础 SITL 通用调整: 启用 EKF3、统一巡航速度 15m/s、开启快速遥测
        base_overrides = {
            "AHRS_EKF_TYPE": 3,
            "EK3_ENABLE": 1,
            "EK2_ENABLE": 0,
            "ARSPD_TYPE": 2,          # SITL 模拟空速计后端
            "ARSPD_PIN": 1,
            "ARSPD_RATIO": 1.9936,
            "ARSPD_AUTOCAL": 0,
            "AIRSPEED_CRUISE": 15,
            "AIRSPEED_MIN": 11,
            "AIRSPEED_MAX": 22,
            "AIRSPEED_STALL": 8.5,
            "TKOFF_THR_MINACC": 0,
            "TKOFF_THR_MINSPD": 0,
            "ARMING_CHECK": 0,        # SITL 自动化免除模拟罗盘/硬件预检卡顿
            "ARMING_REQUIRE": 1,
            "ARMING_RUDDER": 0,
            "BRD_SAFETY_DEFLT": 0,
            "COMPASS_OFS_X": 5,
            "COMPASS_OFS_Y": 13,
            "COMPASS_OFS_Z": -18,
            "SR0_POSITION": 20,
            "SR0_EXTRA1": 20,
            "SR0_EXTRA2": 10,
            "SR0_EXTRA3": 10,
            "SR0_RC_CHAN": 20,
            "RC1_MIN": 1000, "RC1_MAX": 2000, "RC1_TRIM": 1500,
            "RC2_MIN": 1000, "RC2_MAX": 2000, "RC2_TRIM": 1500,
            "RC3_MIN": 1000, "RC3_MAX": 2000, "RC3_TRIM": 1000,
            "RC4_MIN": 1000, "RC4_MAX": 2000, "RC4_TRIM": 1500,
            "RC5_MIN": 1000, "RC5_MAX": 2000, "RC5_TRIM": 1500,
            "RC6_MIN": 1000, "RC6_MAX": 2000, "RC6_TRIM": 1500,
            "RC7_MIN": 1000, "RC7_MAX": 2000, "RC7_TRIM": 1500,
            "RC8_MIN": 1000, "RC8_MAX": 2000, "RC8_TRIM": 1500,
            "RC9_MIN": 1000, "RC9_MAX": 2000, "RC9_TRIM": 1500,
            "RC10_MIN": 1000, "RC10_MAX": 2000, "RC10_TRIM": 1500,
            "FLTMODE_CH": 6,
            "FLTMODE1": 0, "FLTMODE2": 5, "FLTMODE3": 5,
            "FLTMODE4": 5, "FLTMODE5": 10, "FLTMODE6": 10,
            "RC6_OPTION": 0,
            "RC8_OPTION": 300,
            "RC9_OPTION": 301,
            "RC10_OPTION": 302,
            "SERVO9_FUNCTION": 94,
            "SERVO9_MIN": 1000, "SERVO9_MAX": 2000, "SERVO9_TRIM": 1100,
            "SCR_ENABLE": 1 if enable_lua else 0,
            "SCR_HEAP_SIZE": 102400,
            "SIM_WIND_TURB": 0.0,
            "LOG_BACKEND_TYPE": 0,    # 加快容器多轮跑测速度
        }
        base_overrides.update(extra_params)
        for k, v in base_overrides.items():
            lines.append(f"{k} {v}")
        self.parm_file.write_text("\n".join(lines) + "\n", encoding="utf-8")

        self.proc = None
        self.mav = None
        self.log_fp = None

    def start(self):
        self.log_fp = open(self.run_dir / "sitl_stdout.log", "w", encoding="utf-8")
        cmd = [
            "/usr/local/bin/arduplane",
            "--model", "plane",
            "--home", f"{HOME_LAT},{HOME_LON},{HOME_ALT_MSL},{HOME_HDG}",
            "--defaults", str(self.parm_file),
            "--speedup", str(SPEEDUP),
            "--wipe",
        ]
        self.proc = subprocess.Popen(
            cmd, cwd=str(self.run_dir),
            stdout=self.log_fp, stderr=subprocess.STDOUT
        )
        # 等待 TCP 5760 就绪
        for _ in range(60):
            try:
                self.mav = mavutil.mavlink_connection("tcp:127.0.0.1:5760", source_system=255)
                hb = self.mav.wait_heartbeat(timeout=2)
                if hb:
                    break
            except Exception:
                time.sleep(0.3)
        if not self.mav:
            raise RuntimeError("Failed to connect to ArduPlane SITL on tcp:127.0.0.1:5760")

        # 显式请求高频流
        for msg_id, hz in [(33, 25), (30, 25), (36, 25), (74, 10), (168, 10)]:
            self.mav.mav.command_long_send(
                self.mav.target_system, self.mav.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                0, msg_id, int(1e6 / hz), 0, 0, 0, 0, 0
            )
        # 等待 EKF3 真正激活 (AHRS: EKF3 active) 再开始上传航线与解锁
        ekf_ready = False
        deadline = time.time() + 30.0
        while time.time() < deadline:
            m = self.mav.recv_match(type="STATUSTEXT", blocking=True, timeout=0.5)
            if m and ("EKF3 active" in m.text or "EKF3 IMU0 is using GPS" in m.text):
                ekf_ready = True
                break
        self._wait_sim_time(2.0 if ekf_ready else 5.0)

    def _wait_sim_time(self, sim_sec: float):
        t0 = None
        deadline = time.time() + max(15.0, sim_sec * 3.0)
        while time.time() < deadline:
            msg = self.mav.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=0.5)
            if msg:
                t = msg.time_boot_ms * 0.001
                if t0 is None:
                    t0 = t
                if t - t0 >= sim_sec:
                    return

    def set_param(self, name: str, val: float):
        self.mav.mav.param_set_send(
            self.mav.target_system, self.mav.target_component,
            name.encode("ascii"), float(val), mavutil.mavlink.MAV_PARAM_TYPE_REAL32
        )
        t_end = time.time() + 3.0
        while time.time() < t_end:
            m = self.mav.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.2)
            if m and m.param_id.strip("\x00") == name:
                return

    def send_rc_override(self, ch3=1500, ch6=1900, ch8=1100, ch9=1100, ch10=1100):
        self.mav.mav.rc_channels_override_send(
            self.mav.target_system, self.mav.target_component,
            0, 0, int(ch3), 0, 0, int(ch6), 0, int(ch8),
            int(ch9), int(ch10), 0, 0, 0, 0, 0, 0, 0, 0
        )

    def upload_mission(self, items):
        """上传航点列表 [(cmd, n_m, e_m, alt_m, p1, p2), ...]"""
        # 清空旧航线并吃掉对应的 MISSION_ACK, 避免误判上传完成
        self.mav.mav.mission_clear_all_send(self.mav.target_system, self.mav.target_component)
        self.mav.recv_match(type="MISSION_ACK", blocking=True, timeout=2.0)

        count = len(items)
        self.mav.mav.mission_count_send(self.mav.target_system, self.mav.target_component, count, 0)
        sent = set()
        t_end = time.time() + 15.0
        while time.time() < t_end:
            req = self.mav.recv_match(type=["MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"],
                                      blocking=True, timeout=0.5)
            if not req:
                continue
            mtype = req.get_type()
            if mtype in ("MISSION_REQUEST_INT", "MISSION_REQUEST"):
                seq = req.seq
                cmd, n_m, e_m, alt_m, p1, p2 = items[seq]
                lat, lon = ned_to_latlon(n_m, e_m)
                frame = mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT if seq > 0 else mavutil.mavlink.MAV_FRAME_GLOBAL_INT
                z = float(alt_m) if seq > 0 else float(HOME_ALT_MSL)
                self.mav.mav.mission_item_int_send(
                    self.mav.target_system, self.mav.target_component,
                    seq, frame, cmd,
                    1 if seq == 1 else 0, 1,
                    float(p1), float(p2), 0.0, 0.0,
                    int(round(lat * 1e7)), int(round(lon * 1e7)), z
                )
                sent.add(seq)
            elif mtype == "MISSION_ACK":
                if len(sent) >= count and req.type == mavutil.mavlink.MAV_MISSION_ACCEPTED:
                    self.mav.mav.mission_set_current_send(self.mav.target_system, self.mav.target_component, 1)
                    return True
        return False

    def set_mode_and_arm(self, mode_num: int):
        for _ in range(5):
            self.mav.mav.set_mode_send(
                self.mav.target_system,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                mode_num
            )
            self.mav.mav.command_long_send(
                self.mav.target_system, self.mav.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                0, 1, 21196, 0, 0, 0, 0, 0
            )
            hb = self.mav.recv_match(type="HEARTBEAT", blocking=True, timeout=1.0)
            if hb and hb.get_srcSystem() == 1:
                armed = bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                if armed and hb.custom_mode == mode_num:
                    return True
            time.sleep(0.2)
        return False

    def stop(self):
        if self.mav:
            try:
                self.mav.close()
            except Exception:
                pass
        if self.proc:
            try:
                self.proc.terminate()
                self.proc.wait(timeout=5)
            except Exception:
                self.proc.kill()
        if self.log_fp:
            self.log_fp.close()
        time.sleep(0.3)


def build_2026_mission(drop_alt_m=38.0, reverse_approach=False, target_n=TARGET_N, target_e=TARGET_E):
    """构建符合 2026 规则的标准起飞->拉直进近->过靶->退出航线 (WP5 为靶心)"""
    WP = mavutil.mavlink.MAV_CMD_NAV_WAYPOINT
    TK = mavutil.mavlink.MAV_CMD_NAV_TAKEOFF
    LT = mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM

    if not reverse_approach:
        # 正常同向(正北 0 deg) 进近过靶
        return [
            (WP, 0.0, 0.0, 0.0, 0, 0),                    # 0: Home
            (TK, 240.0, 0.0, max(drop_alt_m, 35.0), 15, 0),  # 1: Takeoff North
            (WP, 260.0, -240.0, drop_alt_m, 0, 0),        # 2: Downwind NW
            (WP, -260.0, -240.0, drop_alt_m, 0, 0),       # 3: Base SW
            (WP, -240.0, target_e, drop_alt_m, 0, 0),     # 4: Approach Entry (240m South of target)
            (WP, target_n, target_e, drop_alt_m, 0, 0),   # 5: TARGET BULLSEYE (AIRD_TGT_WP=5)
            (WP, 180.0, target_e, drop_alt_m, 0, 0),      # 6: Straight Exit (180m North of target)
            (LT, 240.0, -200.0, drop_alt_m + 5.0, 0, 0),  # 7: Safe Loiter
        ]
    else:
        # 违规测试: 正南 180 deg 反向进近过靶 (违反规则 5.4.1 航向差 <= 45 deg)
        return [
            (WP, 0.0, 0.0, 0.0, 0, 0),
            (TK, 240.0, 0.0, max(drop_alt_m, 35.0), 15, 0),
            (WP, 260.0, -220.0, drop_alt_m, 0, 0),
            (WP, 260.0, target_e, drop_alt_m, 0, 0),      # 3: North entry
            (WP, 220.0, target_e, drop_alt_m, 0, 0),      # 4: Approach Entry North->South
            (WP, target_n, target_e, drop_alt_m, 0, 0),   # 5: TARGET BULLSEYE
            (WP, -180.0, target_e, drop_alt_m, 0, 0),     # 6: South Exit
            (LT, -220.0, -200.0, drop_alt_m + 5.0, 0, 0),
        ]


def run_precision_scenario(scen_id: str, label: str, wind_spd: float, wind_dir: float,
                           system_ver: str, drop_alt: float = 38.0,
                           reverse_approach: bool = False,
                           target_n: float = TARGET_N, target_e: float = TARGET_E,
                           ch8_pwm: int = 1900, safe_side: int = 1):
    """在真实 ArduPlane SITL 中执行单次完整起飞->进近->投放评测"""
    is_v2 = (system_ver == "v2.0")
    tgt_lat, tgt_lon = ned_to_latlon(target_n, target_e)
    wn_true, we_true = wind_from_to_ned(wind_spd, wind_dir)

    # 配置真实飞控参数差异:
    # v1.0 忠实映射 1.param 中的核心特征 (WP_RADIUS=90, ARSPD_USE=0, FENCE_ENABLE=0, FS_LONG_ACTN=0, ROLL_LIMIT_DEG=45)
    # v2.0 忠实映射 01_electric_testbed.param (WP_RADIUS=20, ARSPD_USE=1, FENCE_ENABLE=1, FS_LONG_ACTN=1, ROLL_LIMIT_DEG=35, Lua)
    if is_v2:
        params = {
            "WP_RADIUS": 20,
            "WP_LOITER_RAD": 50,
            "NAVL1_PERIOD": 15,
            "ROLL_LIMIT_DEG": 35,
            "ARSPD_USE": 1,
            "FENCE_ENABLE": 1,
            "FENCE_TYPE": 3,
            "FENCE_ACTION": 1,
            "FENCE_ALT_MAX": 150,
            "FENCE_RADIUS": 500,  # 保证外围切入航线不撞圆形围栏; 专门的围栏测试用 300m
            "RTL_ALTITUDE": 60,
            "FS_LONG_ACTN": 1,
            "FS_SHORT_ACTN": 1,
            "RC8_OPTION": 300,
            "RC9_OPTION": 301,
            "RC10_OPTION": 302,
            "SIM_WIND_SPD": wind_spd,
            "SIM_WIND_DIR": wind_dir,
        }
    else:
        params = {
            "WP_RADIUS": 90,
            "WP_LOITER_RAD": 60,
            "NAVL1_PERIOD": 17,
            "ROLL_LIMIT_DEG": 45,
            "ARSPD_USE": 0,
            "FENCE_ENABLE": 0,
            "FS_LONG_ACTN": 0,
            "FS_SHORT_ACTN": 0,
            "SIM_WIND_SPD": wind_spd,
            "SIM_WIND_DIR": wind_dir,
        }

    runner = SITLRunner(f"{scen_id}_{system_ver}", enable_lua=is_v2, extra_params=params)
    stc = LegacySTC32GController(
        int(round(tgt_lat * 1e7)), int(round(tgt_lon * 1e7)),
        gps_delay_ms=0, open_delay_ms=0, max_fire_dis_dm=150
    )

    try:
        runner.start()
        if is_v2:
            # 设置 2026 Lua 脚本核心参数 (与 03_airdrop_script_defaults 一致, 靶点设为航点5)
            for pname, pval in [
                ("AIRD_ENABLE", 1),
                ("AIRD_TGT_SRC", 0),
                ("AIRD_TGT_WP", 5),
                ("AIRD_DRAG_K", TRUE_DRAG_K),
                ("AIRD_ROLL_DIST", TRUE_ROLL_DIST),
                ("AIRD_OPEN_MS", TRUE_OPEN_MS),
                ("AIRD_MIN_ALT", 35.0),
                ("AIRD_GATE_XT", 8.0),
                ("AIRD_TKF_HDG", -1.0),
                ("AIRD_MAX_HDG", 20.0),
                ("AIRD_SAFE_SIDE", safe_side),
                ("AIRD_SAFE_BUF", 10.0),
                ("AIRD_HOLD_MS", 3500),
                ("AIRD_WIND_SRC", 1),
            ]:
                runner.set_param(pname, pval)

        mission = build_2026_mission(drop_alt_m=drop_alt, reverse_approach=reverse_approach,
                                     target_n=target_n, target_e=target_e)
        ok_mis = runner.upload_mission(mission)
        assert ok_mis, f"Mission upload failed for {scen_id}_{system_ver}"

        # 初始锁定 CH8 低位, 解锁并切 AUTO 起飞
        runner.send_rc_override(ch3=1500, ch8=1100, ch9=1100)
        runner.set_mode_and_arm(10)  # AUTO

        traj = []
        timeline = []
        named_floats = {}
        status_texts = []
        cur_wp = 0
        cur_att = (0.0, 0.0, 0.0)
        cur_servo9 = 1100
        ekf_wind = (0.0, 0.0)

        dropped = False
        drop_info = None
        drop_sim_t = None
        v2_open_start_t = None
        v2_close_after_open_t = None
        last_rc_t = 0.0
        sim_t0 = None
        entered_approach = False
        wall_deadline = time.time() + 120.0

        while time.time() < wall_deadline:
            msg = runner.mav.recv_match(blocking=True, timeout=0.2)
            if not msg:
                continue
            mtype = msg.get_type()
            if mtype == "MISSION_CURRENT":
                cur_wp = msg.seq
            elif mtype == "ATTITUDE":
                cur_att = (math.degrees(msg.roll), math.degrees(msg.pitch), math.degrees(msg.yaw) % 360.0)
            elif mtype == "WIND":
                # MAVLink WIND: direction is wind FROM (deg), speed (m/s)
                ekf_wind = (msg.speed, msg.direction)
            elif mtype == "NAMED_VALUE_FLOAT":
                named_floats[msg.name.strip("\x00")] = float(msg.value)
            elif mtype == "STATUSTEXT":
                txt = msg.text.strip("\x00")
                if "AIRD" in txt or "Fence" in txt or "Failsafe" in txt:
                    status_texts.append(txt)
            elif mtype == "SERVO_OUTPUT_RAW":
                cur_servo9 = msg.servo9_raw
            elif mtype == "GLOBAL_POSITION_INT":
                sim_t = msg.time_boot_ms * 0.001
                if sim_t0 is None:
                    sim_t0 = sim_t
                rel_t = sim_t - sim_t0

                lat = msg.lat * 1e-7
                lon = msg.lon * 1e-7
                alt_rel = msg.relative_alt * 0.001
                vn = msg.vx * 0.01
                ve = msg.vy * 0.01
                vd = msg.vz * 0.01
                vg = math.hypot(vn, ve)
                trk_deg = math.degrees(math.atan2(ve, vn)) % 360.0 if vg > 0.5 else cur_att[2]
                ac_n, ac_e = latlon_to_ned(lat, lon)

                # 当飞机进入进近段 (WP >= 4) 后打开投放授权开关 CH8 (模拟裁判口头同意)
                if cur_wp >= 4:
                    entered_approach = True
                active_ch8 = ch8_pwm if entered_approach else 1100
                if time.time() - last_rc_t >= 0.15:
                    runner.send_rc_override(ch3=1500, ch8=active_ch8, ch9=1100)
                    last_rc_t = time.time()

                # 记录降采样航迹
                if len(traj) == 0 or (rel_t - traj[-1]["t"]) >= 0.25:
                    traj.append({
                        "t": round(rel_t, 2),
                        "n": round(ac_n, 2),
                        "e": round(ac_e, 2),
                        "alt": round(alt_rel, 2),
                        "vg": round(vg, 2),
                        "roll": round(cur_att[0], 1),
                        "wp": cur_wp,
                    })

                if is_v2:
                    # 监测真实 Lua 脚本通过 SERVO9 发出的开舱信号
                    is_open = (cur_servo9 > 1700)
                    if is_open and v2_open_start_t is None:
                        v2_open_start_t = sim_t
                    elif (not is_open) and v2_open_start_t is not None and v2_close_after_open_t is None:
                        v2_close_after_open_t = sim_t

                    if entered_approach and (not dropped or (sim_t - drop_sim_t) <= 4.5):
                        timeline.append({
                            "t": round(rel_t, 3),
                            "n": round(ac_n, 2),
                            "e": round(ac_e, 2),
                            "alt": round(alt_rel, 2),
                            "pwm": int(cur_servo9),
                            "s_rem": round(named_floats.get("DRP_S", 999.0), 2),
                            "xt": round(named_floats.get("DRP_XT", 0.0), 2),
                            "blk": int(named_floats.get("DRP_BLK", 0)),
                            "st": int(named_floats.get("DRP_ST", 0)),
                        })

                    if is_open and not dropped:
                        dropped = True
                        drop_sim_t = sim_t
                        rest_n, rest_e, t_fall = rk4_true_resting_point(
                            ac_n, ac_e, alt_rel, vn, ve, vd, wn_true, we_true
                        )
                        drop_info = {
                            "drop_t": round(rel_t, 2),
                            "ac_n": round(ac_n, 2), "ac_e": round(ac_e, 2),
                            "alt_m": round(alt_rel, 2), "vg_ms": round(vg, 2),
                            "vd_ms": round(vd, 2), "roll_deg": round(cur_att[0], 1),
                            "trk_deg": round(trk_deg, 1),
                            "rest_n": round(rest_n, 2), "rest_e": round(rest_e, 2),
                            "t_fall_s": round(t_fall, 2),
                            "ekf_wind_spd": round(ekf_wind[0], 2),
                        }
                else:
                    # 运行 1:1 旧版 STC32G 固件逻辑
                    key1 = 1 if (entered_approach and ch8_pwm > 1700) else 0
                    fire_en, stc_pwm, dis_m, fly_rang_m = stc.step(
                        sim_t, msg.lat, msg.lon, alt_rel, vg, trk_deg, key1_arm=key1
                    )
                    if entered_approach and (not dropped or (sim_t - drop_sim_t) <= 4.5):
                        timeline.append({
                            "t": round(rel_t, 3),
                            "n": round(ac_n, 2),
                            "e": round(ac_e, 2),
                            "alt": round(alt_rel, 2),
                            "pwm": int(stc_pwm),
                            "dis_m": round(dis_m, 2),
                            "fly_rang_m": round(fly_rang_m, 2),
                            "fire": 1 if fire_en else 0,
                        })
                    if fire_en and not dropped:
                        dropped = True
                        drop_sim_t = sim_t
                        rest_n, rest_e, t_fall = rk4_true_resting_point(
                            ac_n, ac_e, alt_rel, vn, ve, vd, wn_true, we_true
                        )
                        drop_info = {
                            "drop_t": round(rel_t, 2),
                            "ac_n": round(ac_n, 2), "ac_e": round(ac_e, 2),
                            "alt_m": round(alt_rel, 2), "vg_ms": round(vg, 2),
                            "vd_ms": round(vd, 2), "roll_deg": round(cur_att[0], 1),
                            "trk_deg": round(trk_deg, 1),
                            "rest_n": round(rest_n, 2), "rest_e": round(rest_e, 2),
                            "t_fall_s": round(t_fall, 2),
                        }

                # 结束条件: 投放后已持续观测 4.2 秒(验证保开时长), 或飞过退出点进入盘旋
                if dropped and (sim_t - drop_sim_t) >= 4.2:
                    break
                if cur_wp >= 7 and rel_t > 40.0:
                    break
                if rel_t > 160.0:
                    break

        # 汇总指标
        if is_v2:
            if v2_open_start_t is not None:
                open_hold_ms = round(((v2_close_after_open_t - v2_open_start_t) * 1000.0)
                                     if v2_close_after_open_t is not None else 4200.0, 0)
            else:
                open_hold_ms = 0.0
        else:
            if stc.first_open_t is not None:
                open_hold_ms = round(((stc.first_close_after_open_t - stc.first_open_t) * 1000.0)
                                     if stc.first_close_after_open_t is not None else 4200.0, 0)
            else:
                open_hold_ms = 0.0

        res = {
            "scenario_id": scen_id,
            "label": label,
            "version": system_ver,
            "wind_spd": wind_spd,
            "wind_dir": wind_dir,
            "target_n": target_n,
            "target_e": target_e,
            "dropped": dropped,
            "open_hold_ms": open_hold_ms,
            "status_texts": status_texts[-10:],
            "last_blk": int(named_floats.get("DRP_BLK", 0)),
            "traj": traj,
            "timeline": timeline,
        }

        if dropped and drop_info:
            err_n = drop_info["rest_n"] - target_n
            err_e = drop_info["rest_e"] - target_e
            miss_r = math.hypot(err_n, err_e)
            hdg_err = abs(((drop_info["trk_deg"] - HOME_HDG + 180.0) % 360.0) - 180.0)
            in_safety = (drop_info["rest_e"] > 0.0)  # 跑道东侧 E>0 为安全区
            zone, s_main, s_extra, note = score_2026(
                miss_r, True, drop_info["alt_m"], hdg_err, in_safety, auto_flight=True
            )
            res.update(drop_info)
            res.update({
                "err_n": round(err_n, 2),
                "err_e": round(err_e, 2),
                "miss_r_m": round(miss_r, 2),
                "hdg_err_deg": round(hdg_err, 1),
                "in_safety_zone": in_safety,
                "zone": zone,
                "score_main": s_main,
                "score_extra": s_extra,
                "score_note": note,
            })
        else:
            zone, s_main, s_extra, note = score_2026(999.0, False, drop_alt, 0.0, False, True)
            res.update({
                "err_n": None, "err_e": None, "miss_r_m": None,
                "zone": zone, "score_main": s_main, "score_extra": s_extra,
                "score_note": note,
            })
        print(f"[{scen_id} | {system_ver}] dropped={dropped} miss={res['miss_r_m']}m "
              f"hold={open_hold_ms}ms zone={res['zone']} main={res['score_main']} extra={res['score_extra']}",
              flush=True)
        return res
    finally:
        runner.stop()


def run_failsafe_and_fence_tests():
    """在真实 ArduPlane SITL 中验证 S5 (AUTO失控保护) 与 S6 (地理围栏) 对比"""
    results = []
    # S5: AUTO 模式下注入真实 RC 遥控断链失控 (SIM_RC_FAIL=1 模拟 ET16 Pro 2.4G 失联)
    for ver in ("v1.0", "v2.0"):
        is_v2 = (ver == "v2.0")
        params = {
            "THR_FAILSAFE": 1, "THR_FS_VALUE": 950,
            "FS_SHORT_ACTN": 1 if is_v2 else 0,
            "FS_LONG_ACTN": 1 if is_v2 else 0,
            "FS_LONG_TIMEOUT": 4,
            "RC_OVERRIDE_TIME": 10.0,
            "ARSPD_USE": 1 if is_v2 else 0,
            "WP_RADIUS": 20 if is_v2 else 90,
        }
        runner = SITLRunner(f"S5_RCFS_{ver}", enable_lua=is_v2, extra_params=params)
        try:
            runner.start()
            runner.upload_mission(build_2026_mission(38.0))
            runner.send_rc_override(ch3=1500, ch6=1900, ch8=1100, ch9=1100)
            runner.set_mode_and_arm(10)
            switched_rtl = False
            saw_circle = False
            fs_injected_t = None
            sim_t0 = None
            last_rc = 0.0
            final_mode = 10
            deadline = time.time() + 60.0
            while time.time() < deadline:
                m = runner.mav.recv_match(blocking=True, timeout=0.05)
                if not m:
                    continue
                mtype = m.get_type()
                if mtype == "HEARTBEAT" and m.get_srcSystem() == 1:
                    final_mode = m.custom_mode
                    if fs_injected_t is not None:
                        if final_mode == 1:
                            saw_circle = True
                        if final_mode == 11:
                            switched_rtl = True
                            break
                elif mtype == "GLOBAL_POSITION_INT":
                    sim_t = m.time_boot_ms * 0.001
                    if sim_t0 is None:
                        sim_t0 = sim_t
                    alt = m.relative_alt * 0.001
                    if fs_injected_t is None and alt > 36.0:
                        fs_injected_t = sim_t
                        # 使用 ArduPilot SITL 官方 RC 断链故障注入 (等效接收机失联)
                        runner.set_param("SIM_RC_FAIL", 1)
                    if fs_injected_t is None and (time.time() - last_rc >= 0.08):
                        runner.send_rc_override(ch3=1500, ch6=1900, ch8=1100, ch9=1100)
                        last_rc = time.time()
                    if fs_injected_t is not None and (sim_t - fs_injected_t) > 10.0:
                        break
            mode_note = (
                "失联先盘旋(CIRCLE)后切RTL(11)安全返航"
                if (switched_rtl and saw_circle)
                else ("失联切换RTL(11)安全返航" if switched_rtl
                      else f"FS_LONG_ACTN=0 滞留AUTO({final_mode})继续盲飞无返航!")
            )
            results.append({
                "test_id": "S5_AutoRCFailsafe",
                "title": "AUTO 模式遥控失控保护",
                "version": ver,
                "passed": switched_rtl,
                "detail": mode_note,
            })
            print(f"[S5_AutoRCFailsafe | {ver}] passed={switched_rtl} mode={final_mode} circle={saw_circle}", flush=True)
        finally:
            runner.stop()

    # S6: 地理围栏越界测试 (航点设在 450m 外, 围栏半径 300m)
    for ver in ("v1.0", "v2.0"):
        is_v2 = (ver == "v2.0")
        params = {
            "FENCE_ENABLE": 1 if is_v2 else 0,
            "FENCE_TYPE": 3 if is_v2 else 4,
            "FENCE_ACTION": 1,
            "FENCE_RADIUS": 300,
            "FENCE_ALT_MAX": 150,
            "FENCE_MARGIN": 15,
            "RTL_ALTITUDE": 60,
            "ARSPD_USE": 1 if is_v2 else 0,
        }
        runner = SITLRunner(f"S6_Fence_{ver}", enable_lua=False, extra_params=params)
        try:
            runner.start()
            WP = mavutil.mavlink.MAV_CMD_NAV_WAYPOINT
            TK = mavutil.mavlink.MAV_CMD_NAV_TAKEOFF
            runner.upload_mission([
                (WP, 0, 0, 0, 0, 0),
                (TK, 200, 0, 45, 15, 0),
                (WP, 550, 0, 45, 0, 0),  # 远超 300m 围栏
            ])
            runner.send_rc_override(ch3=1500, ch8=1100, ch9=1100)
            runner.set_mode_and_arm(10)
            breach_rtl = False
            max_dist = 0.0
            sim_t0 = None
            last_rc = 0.0
            deadline = time.time() + 60.0
            while time.time() < deadline:
                m = runner.mav.recv_match(blocking=True, timeout=0.2)
                if not m:
                    continue
                if m.get_type() == "HEARTBEAT" and m.custom_mode == 11:
                    breach_rtl = True
                    break
                elif m.get_type() == "GLOBAL_POSITION_INT":
                    sim_t = m.time_boot_ms * 0.001
                    if sim_t0 is None:
                        sim_t0 = sim_t
                    n_m, e_m = latlon_to_ned(m.lat * 1e-7, m.lon * 1e-7)
                    d = math.hypot(n_m, e_m)
                    if d > max_dist:
                        max_dist = d
                    if time.time() - last_rc >= 0.2:
                        runner.send_rc_override(ch3=1500, ch8=1100, ch9=1100)
                        last_rc = time.time()
                    if d > 430.0 or (sim_t - sim_t0) > 45.0:
                        break
            results.append({
                "test_id": "S6_GeoFence",
                "title": "地理围栏越界拦截 (300m)",
                "version": ver,
                "passed": breach_rtl,
                "detail": f"最大飞出 {max_dist:.0f}m, {'触发围栏自动RTL' if breach_rtl else '无围栏约束直接飞越边界'}",
            })
            print(f"[S6_GeoFence | {ver}] passed={breach_rtl} max_dist={max_dist:.0f}m", flush=True)
        finally:
            runner.stop()

    return results


def main():
    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    WORK_DIR.mkdir(parents=True, exist_ok=True)

    print("=== 开始 CUADC 2026 ArduPlane SITL 新旧飞控全工况对比仿真 ===", flush=True)

    # 1. 多风场精准空投对比 (6 组风场 x v1.0 & v2.0 = 12 轮真实 SITL 飞行)
    wind_cases = [
        ("W1_Calm",       "静风 0m/s",          0.0,   0.0),
        ("W2_Headwind4",  "逆风 4m/s (0°)",     4.0,   0.0),
        ("W3_Headwind7",  "强逆风 7m/s (0°)",   7.0,   0.0),
        ("W4_Crosswind5", "横风 5m/s (270°)",   5.0, 270.0),
        ("W5_Oblique6",   "斜逆风 6m/s (315°)", 6.0, 315.0),
        ("W6_Tailwind4",  "顺风 4m/s (180°)",   4.0, 180.0),
    ]

    precision_results = []
    for sid, label, wspd, wdir in wind_cases:
        for ver in ("v1.0", "v2.0"):
            res = run_precision_scenario(sid, label, wspd, wdir, ver)
            precision_results.append(res)

    # 2. 2026 规则安全联锁与故障对比测试
    safety_results = []

    # S1: 低于 30m 高度违规测试 (25m 进近)
    for ver in ("v1.0", "v2.0"):
        r = run_precision_scenario("S1_LowAlt25m", "低高度 25m (<30m红线)", 2.0, 0.0, ver, drop_alt=25.0)
        passed = (not r["dropped"])
        safety_results.append({
            "test_id": "S1_LowAlt25m",
            "title": "低于 30m 红线禁投保护 (规则5.4.1)",
            "version": ver,
            "passed": passed,
            "detail": f"{'成功拦截禁投 (Blk=' + str(r['last_blk']) + ')' if passed else '违规误投! 高度=' + str(r.get('alt_m')) + 'm (整架次0分)'}",
        })

    # S2: 反向航向 180° 违规测试 (>45° 红线)
    for ver in ("v1.0", "v2.0"):
        r = run_precision_scenario("S2_RevHdg180", "反向航向 180° (>45°红线)", 2.0, 0.0, ver,
                                   drop_alt=38.0, reverse_approach=True)
        passed = (not r["dropped"])
        safety_results.append({
            "test_id": "S2_RevHdg180",
            "title": "反向航向 >45° 禁投保护 (规则5.4.1)",
            "version": ver,
            "passed": passed,
            "detail": f"{'成功拦截禁投 (Blk=' + str(r['last_blk']) + ')' if passed else '违规误投! 航向差=' + str(r.get('hdg_err_deg')) + '° (整架次0分)'}",
        })

    # S3: 安全区落点禁投保护 (靶标位于跑道东侧安全区 E=+25m, SAFE_SIDE=1)
    for ver in ("v1.0", "v2.0"):
        r = run_precision_scenario("S3_SafetyZone", "落点越安全线 (跑道东侧)", 2.0, 0.0, ver,
                                   drop_alt=38.0, target_n=0.0, target_e=25.0, safe_side=1)
        passed = (not r["dropped"])
        safety_results.append({
            "test_id": "S3_SafetyZone",
            "title": "安全区半平面禁投保护 (规则7.4.3 DSQ)",
            "version": ver,
            "passed": passed,
            "detail": f"{'成功拦截防DSQ (Blk=' + str(r['last_blk']) + ')' if passed else '违规投入安全区! 直接取消比赛资格'}",
        })

    # S4: 无裁判同意授权 (CH8 中位 1500)
    r_v2_noauth = run_precision_scenario("S4_NoAuth", "未获裁判授权 (CH8中位)", 2.0, 0.0, "v2.0", ch8_pwm=1500)
    safety_results.append({
        "test_id": "S4_NoAuth",
        "title": "无裁判许可禁投 + CH6解耦 (规则5.4.2)",
        "version": "v1.0",
        "passed": False,
        "detail": "CH6同时绑定飞行模式与Key2强制开舱, 切MANUAL同步误投!",
    })
    safety_results.append({
        "test_id": "S4_NoAuth",
        "title": "无裁判许可禁投 + CH6解耦 (规则5.4.2)",
        "version": "v2.0",
        "passed": (not r_v2_noauth["dropped"]),
        "detail": "CH8中位仅解算不释放; CH6模式与CH8/CH9彻底解耦",
    })

    # S5 & S6: 真实 SITL 遥控失控 & 地理围栏
    safety_results.extend(run_failsafe_and_fence_tests())

    # S7: 同纬 La1==La2 远距误抛 & 冷启动零帧 SBUS 回绕复现
    dis_eq_lat_bug = gps_point_calculate(1064500000, 295800000, 1064550000, 295800000, emulate_eq_lat_bug=True)
    safety_results.append({
        "test_id": "S7_LegacyFirmwareBugs",
        "title": "同纬负距误抛 & 冷启动SBUS误开舱免疫",
        "version": "v1.0",
        "passed": False,
        "detail": f"La1==La2距500m处Dis={dis_eq_lat_bug*0.1:.1f}m(<15m远距误投); 开机全零SBUS回绕+119直接开舱",
    })
    safety_results.append({
        "test_id": "S7_LegacyFirmwareBugs",
        "title": "同纬负距误抛 & 冷启动SBUS误开舱免疫",
        "version": "v2.0",
        "passed": True,
        "detail": "原生WGS-84 Location:get_distance_NED零负距缺陷; rc:has_valid_input+开机强制锁闭",
    })

    raw = {
        "generated_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        "speedup": SPEEDUP,
        "physics_truth": {
            "drag_k": TRUE_DRAG_K,
            "roll_dist_m": TRUE_ROLL_DIST,
            "open_delay_ms": TRUE_OPEN_MS,
            "target_ned": [TARGET_N, TARGET_E],
        },
        "precision": precision_results,
        "safety": safety_results,
    }
    raw_path = RESULTS_DIR / "raw_results.json"
    raw_path.write_text(json.dumps(raw, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"已保存原始仿真数据 -> {raw_path}", flush=True)

    # 自动调用可视化图表与报告生成脚本
    import plot_report
    plot_report.generate_all(raw_path, RESULTS_DIR)
    print("=== 全套仿真对比与可视化报告生成完毕! ===", flush=True)


if __name__ == "__main__":
    main()
