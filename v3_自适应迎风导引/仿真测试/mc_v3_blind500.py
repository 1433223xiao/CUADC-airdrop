"""
CUADC 2026 无人机定点空投 — v3.0 全新独立随机种子 500 组盲测并行引擎 (多进程零 GIL)
验证 v3.0 五项物理与架构升级的真实泛化性能 (零魔改凑数常数: AIRD_ARM_OFF=0, AIRD_BIAS_XT=0):
  1. 自动横风迎风侧移导引 (AIRD_XWIND_COMP=1, mission:set_item 动态偏置 WP5/6/7 + 安全区硬限幅)
  2. 软/硬两级联锁 + 进近 80ms 迟滞防抖 (AIRD_SOFT_DEB=4, 根除阵风单帧毛刺误弃投)
  3. EKF3 快速首圈测风收敛 (EK3_WIND_P_NOISE=0.25) + 导航回中调优 (NAVL1_PERIOD=14, DAMPING=0.80)
  4. 45° 缓弯倒梯形切入 + 320m 平直进近段 (治理顺风转弯过冲)
  5. 空速计异常降级保护 (AIRD_ASPD_GUARD=1)

随机种子: seed=20270999 (与 v2 200 组 seed=20260401 完全独立, 100% Out-of-Sample 盲测!)
"""

import os
os.environ["MAVLINK20"] = "1"

import json
import math
import multiprocessing
import random
import shutil
import subprocess
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

from pymavlink import mavutil
from run_comparison import (
    HOME_LAT, HOME_LON, HOME_ALT_MSL, HOME_HDG,
    TARGET_N, TARGET_E,
    TRUE_DRAG_K, TRUE_ROLL_DIST, TRUE_OPEN_MS,
    PLANE_PARM,
    ned_to_latlon, latlon_to_ned, wind_from_to_ned,
    rk4_true_resting_point, score_2026,
)

V3_LUA_SRC = Path("/mounted/v3_scripts/airdrop_v3.lua")
V3_OUT_DIR = Path("/sim/results_v3")
V3_WORK_DIR = Path("/sim/work_v3")


def build_v3_mission(drop_alt_m: float):
    """v3 标准 2026 赛场 45° 缓弯切入 + 320m 直线进近航线 (WP5=入口, WP6=靶心, WP7=退出)"""
    WP = mavutil.mavlink.MAV_CMD_NAV_WAYPOINT
    TK = mavutil.mavlink.MAV_CMD_NAV_TAKEOFF
    LT = mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM
    return [
        (WP, 0.0, 0.0, 0.0, 0, 0),                        # 0: Home
        (TK, 240.0, 0.0, max(drop_alt_m, 36.0), 15, 0),   # 1: Takeoff North
        (WP, 260.0, -250.0, drop_alt_m, 0, 0),            # 2: Downwind NW
        (WP, -240.0, -250.0, drop_alt_m, 0, 0),           # 3: Base SW
        (WP, -390.0, -145.0, drop_alt_m, 0, 0),           # 4: 45° 缓弯切入缓冲点
        (WP, -320.0, TARGET_E, drop_alt_m, 0, 0),         # 5: WP_ENTRY (320m 直线进近入口)
        (WP, TARGET_N, TARGET_E, drop_alt_m, 0, 0),       # 6: WP_TGT (真实靶心原点)
        (WP, 180.0, TARGET_E, drop_alt_m, 0, 0),          # 7: WP_EXIT (直线退出点)
        (LT, 240.0, -200.0, drop_alt_m + 5.0, 0, 0),      # 8: Safe Loiter
    ]


class V3SITLRunner:
    """加载 airdrop_v3.lua 的独立槽位 ArduPlane SITL 管理器"""

    def __init__(self, run_name: str, slot_id: int, extra_params: dict, speedup: int = 10):
        self.slot_id = slot_id
        self.tcp_port = 5760 + 10 * slot_id
        self.speedup = speedup
        self.run_dir = V3_WORK_DIR / f"slot{slot_id}_{run_name}"
        if self.run_dir.exists():
            shutil.rmtree(self.run_dir, ignore_errors=True)
        self.run_dir.mkdir(parents=True, exist_ok=True)
        sdir = self.run_dir / "scripts"
        sdir.mkdir(exist_ok=True)
        shutil.copy2(V3_LUA_SRC, sdir / "airdrop_v3.lua")

        self.parm_file = self.run_dir / "run.parm"
        lines = PLANE_PARM.read_text(encoding="utf-8").splitlines()
        base_overrides = {
            "AHRS_EKF_TYPE": 3,
            "EK3_ENABLE": 1,
            "EK2_ENABLE": 0,
            "EK3_WIND_P_NOISE": 0.25,     # v3 加速首圈 EKF3 测风收敛
            "ARSPD_TYPE": 2,
            "ARSPD_PIN": 1,
            "ARSPD_RATIO": 1.9936,
            "ARSPD_AUTOCAL": 0,
            "ARSPD_USE": 1,
            "AIRSPEED_CRUISE": 15,
            "AIRSPEED_MIN": 11,
            "AIRSPEED_MAX": 22,
            "AIRSPEED_STALL": 8.5,
            "TKOFF_THR_MINACC": 0,
            "TKOFF_THR_MINSPD": 0,
            "ARMING_CHECK": 0,
            "ARMING_REQUIRE": 1,
            "ARMING_RUDDER": 0,
            "BRD_SAFETY_DEFLT": 0,
            "COMPASS_OFS_X": 5,
            "COMPASS_OFS_Y": 13,
            "COMPASS_OFS_Z": -18,
            "SR0_POSITION": 25,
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
            "RC_OVERRIDE_TIME": 10.0,
            "FLTMODE_CH": 6,
            "FLTMODE1": 0, "FLTMODE2": 5, "FLTMODE3": 5,
            "FLTMODE4": 5, "FLTMODE5": 10, "FLTMODE6": 10,
            "RC6_OPTION": 0,
            "RC8_OPTION": 300,
            "RC9_OPTION": 301,
            "RC10_OPTION": 302,
            "SERVO9_FUNCTION": 94,
            "SERVO9_MIN": 1000, "SERVO9_MAX": 2000, "SERVO9_TRIM": 1100,
            "WP_RADIUS": 20,
            "WP_LOITER_RAD": 50,
            "NAVL1_PERIOD": 14,           # v3 加快侧偏回中
            "NAVL1_DAMPING": 0.80,        # v3 高阻尼防画龙
            "ROLL_LIMIT_DEG": 35,
            "FENCE_ENABLE": 1,
            "FENCE_TYPE": 3,
            "FENCE_ACTION": 1,
            "FENCE_ALT_MAX": 150,
            "FENCE_RADIUS": 650,          # 留足外围缓弯切入空间
            "RTL_ALTITUDE": 60,
            "FS_LONG_ACTN": 1,
            "FS_SHORT_ACTN": 1,
            "SCR_ENABLE": 1,
            "SCR_HEAP_SIZE": 131072,
            "SCR_VM_I_COUNT": 15000,
            "LOG_BACKEND_TYPE": 0,
        }
        base_overrides.update(extra_params)
        for k, v in base_overrides.items():
            lines.append(f"{k} {v}")
        self.parm_file.write_text("\n".join(lines) + "\n", encoding="utf-8")

        self.proc = None
        self.mav = None
        self.log_fp = None

    def start(self):
        self.log_fp = open(self.run_dir / "sitl.log", "w", encoding="utf-8")
        cmd = [
            "/usr/local/bin/arduplane",
            "--model", "plane",
            "--instance", str(self.slot_id),
            "--home", f"{HOME_LAT},{HOME_LON},{HOME_ALT_MSL},{HOME_HDG}",
            "--defaults", str(self.parm_file),
            "--speedup", str(self.speedup),
            "--wipe",
        ]
        self.proc = subprocess.Popen(
            cmd, cwd=str(self.run_dir),
            stdout=self.log_fp, stderr=subprocess.STDOUT
        )
        for _ in range(80):
            try:
                self.mav = mavutil.mavlink_connection(f"tcp:127.0.0.1:{self.tcp_port}", source_system=255)
                hb = self.mav.wait_heartbeat(timeout=1.5)
                if hb:
                    break
            except Exception:
                time.sleep(0.2)
        if not self.mav:
            raise RuntimeError(f"SITL connect failed on port {self.tcp_port}")

        for msg_id, hz in [(33, 40), (30, 20), (36, 40), (168, 10)]:
            self.mav.mav.command_long_send(
                self.mav.target_system, self.mav.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                0, msg_id, int(1e6 / hz), 0, 0, 0, 0, 0
            )
        ekf_ready = False
        deadline = time.time() + 25.0
        while time.time() < deadline:
            m = self.mav.recv_match(type="STATUSTEXT", blocking=True, timeout=0.4)
            if m and ("EKF3 active" in m.text or "EKF3 IMU0 is using GPS" in m.text):
                ekf_ready = True
                break
        self._wait_sim_time(1.5 if ekf_ready else 4.0)

    def _wait_sim_time(self, sim_sec: float):
        t0 = None
        deadline = time.time() + 12.0
        while time.time() < deadline:
            msg = self.mav.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=0.3)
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
        t_end = time.time() + 2.5
        while time.time() < t_end:
            m = self.mav.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.15)
            if m and m.param_id.strip("\x00") == name:
                return

    def send_rc_override(self, ch3=1500, ch6=1900, ch8=1100, ch9=1100, ch10=1100):
        self.mav.mav.rc_channels_override_send(
            self.mav.target_system, self.mav.target_component,
            0, 0, int(ch3), 0, 0, int(ch6), 0, int(ch8),
            int(ch9), int(ch10), 0, 0, 0, 0, 0, 0, 0, 0
        )

    def upload_mission(self, items):
        self.mav.mav.mission_clear_all_send(self.mav.target_system, self.mav.target_component)
        self.mav.recv_match(type="MISSION_ACK", blocking=True, timeout=1.5)
        count = len(items)
        self.mav.mav.mission_count_send(self.mav.target_system, self.mav.target_component, count, 0)
        sent = set()
        t_end = time.time() + 12.0
        while time.time() < t_end:
            req = self.mav.recv_match(type=["MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"],
                                      blocking=True, timeout=0.4)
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
            hb = self.mav.recv_match(type="HEARTBEAT", blocking=True, timeout=0.8)
            if hb and hb.get_srcSystem() == 1:
                armed = bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                if armed and hb.custom_mode == mode_num:
                    return True
            time.sleep(0.15)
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
                self.proc.wait(timeout=3)
            except Exception:
                try:
                    self.proc.kill()
                except Exception:
                    pass
        if self.log_fp:
            try:
                self.log_fp.close()
            except Exception:
                pass
        shutil.rmtree(self.run_dir, ignore_errors=True)


def run_one_v3_blind(case: dict, slot_id: int, speedup: int = 10) -> dict:
    wn_true, we_true = wind_from_to_ned(case["wind_spd"], case["wind_dir"])
    params = {
        "SIM_WIND_SPD": case["wind_spd"],
        "SIM_WIND_DIR": case["wind_dir"],
        "SIM_WIND_TURB": case["wind_turb"],
    }

    runner = V3SITLRunner(case["case_id"], slot_id, params, speedup=speedup)
    try:
        runner.start()
        # 严格零魔改凑数常数: AIRD_ARM_OFF=0, AIRD_BIAS_XT=0, 纯依靠 v3 物理与导引升级!
        for pname, pval in [
            ("AIRD_ENABLE", 1),
            ("AIRD_TGT_SRC", 0),        # 从原始航点 WP6 自动快照真实靶心
            ("AIRD_TGT_WP", 6),
            ("AIRD_WP_ENTRY", 5),
            ("AIRD_WP_EXIT", 7),
            ("AIRD_DRAG_K", TRUE_DRAG_K),
            ("AIRD_ROLL_DIST", TRUE_ROLL_DIST),
            ("AIRD_OPEN_MS", TRUE_OPEN_MS),
            ("AIRD_ARM_OFF", 0.0),      # 零沿程凑数常数
            ("AIRD_BIAS_XT", 0.0),      # 零横向凑数常数
            ("AIRD_MIN_ALT", 33.0),
            ("AIRD_GATE_XT", 8.0),
            ("AIRD_TKF_HDG", -1.0),
            ("AIRD_MAX_HDG", 25.0),
            ("AIRD_SAFE_SIDE", 1),
            ("AIRD_SAFE_BUF", 10.0),
            ("AIRD_HOLD_MS", 3500),
            ("AIRD_WIND_SRC", 1),
            ("AIRD_XWIND_COMP", 1),     # 开启 v3 自动横风迎风侧移导引
            ("AIRD_XWIND_MAX", 12.0),
            ("AIRD_WIND_SHEAR", 0.0),
            ("AIRD_SOFT_DEB", 4),       # 开启 v3 80ms 软门限防抖
            ("AIRD_ASPD_GUARD", 1),     # 开启 v3 空速异常降级保护
        ]:
            runner.set_param(pname, pval)

        if not runner.upload_mission(build_v3_mission(case["drop_alt"])):
            raise RuntimeError("Mission upload timeout")

        runner.send_rc_override(ch3=1500, ch6=1900, ch8=1100, ch9=1100)
        runner.set_mode_and_arm(10)

        cur_wp = 0
        cur_att = (0.0, 0.0, 0.0)
        cur_servo9 = 1100
        ekf_wind = (0.0, 0.0)
        named_floats = {}
        lua_errors = []

        dropped = False
        drop_info = None
        drop_sim_t = None
        v3_open_start_t = None
        v3_close_after_open_t = None
        last_rc_t = 0.0
        sim_t0 = None
        entered_approach = False
        wall_deadline = time.time() + 80.0

        while time.time() < wall_deadline:
            msg = runner.mav.recv_match(blocking=True, timeout=0.15)
            if not msg:
                continue
            mtype = msg.get_type()
            if mtype == "MISSION_CURRENT":
                cur_wp = msg.seq
            elif mtype == "ATTITUDE":
                cur_att = (math.degrees(msg.roll), math.degrees(msg.pitch), math.degrees(msg.yaw) % 360.0)
            elif mtype == "WIND":
                ekf_wind = (msg.speed, msg.direction)
            elif mtype == "NAMED_VALUE_FLOAT":
                named_floats[msg.name.strip("\x00")] = float(msg.value)
            elif mtype == "STATUSTEXT":
                txt = msg.text.strip("\x00")
                if "Lua" in txt and ("error" in txt.lower() or "fail" in txt.lower()):
                    lua_errors.append(txt)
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

                # WP5 及以后为投放直线进近段, 模拟裁判口头同意后拨 CH8 高位
                if cur_wp >= 5:
                    entered_approach = True
                active_ch8 = 1900 if entered_approach else 1100
                if time.time() - last_rc_t >= 0.12:
                    runner.send_rc_override(ch3=1500, ch6=1900, ch8=active_ch8, ch9=1100)
                    last_rc_t = time.time()

                is_open = (cur_servo9 > 1700)
                if is_open and v3_open_start_t is None:
                    v3_open_start_t = sim_t
                elif (not is_open) and v3_open_start_t is not None and v3_close_after_open_t is None:
                    v3_close_after_open_t = sim_t

                if is_open and not dropped:
                    dropped = True
                    drop_sim_t = sim_t
                    rest_n, rest_e, t_fall = rk4_true_resting_point(
                        ac_n, ac_e, alt_rel, vn, ve, vd, wn_true, we_true,
                        open_ms=case["true_open_ms"],
                        k_drag=case["true_drag_k"],
                        roll_dist=case["true_roll_dist"],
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
                        "applied_shift_m": round(named_floats.get("DRP_SH", 0.0), 2),
                    }

                if dropped and (sim_t - drop_sim_t) >= 4.0:
                    break
                if cur_wp >= 8 and rel_t > 45.0:
                    break
                if rel_t > 200.0:
                    break

        if v3_open_start_t is not None:
            open_hold_ms = round(((v3_close_after_open_t - v3_open_start_t) * 1000.0)
                                 if v3_close_after_open_t is not None else 4000.0, 0)
        else:
            open_hold_ms = 0.0

        res = {
            "case_id": case["case_id"],
            "case_idx": case["case_idx"],
            "version": "v3.0",
            "wind_spd": case["wind_spd"],
            "wind_dir": case["wind_dir"],
            "wind_turb": case["wind_turb"],
            "drop_alt_cmd": case["drop_alt"],
            "true_drag_k": case["true_drag_k"],
            "true_roll_dist": case["true_roll_dist"],
            "true_open_ms": case["true_open_ms"],
            "dropped": dropped,
            "open_hold_ms": open_hold_ms,
            "last_blk": int(named_floats.get("DRP_BLK", 0)),
            "applied_shift_m": round(named_floats.get("DRP_SH", 0.0), 2),
            "lua_errors": lua_errors,
        }
        if dropped and drop_info:
            err_n = drop_info["rest_n"] - TARGET_N
            err_e = drop_info["rest_e"] - TARGET_E
            miss_r = math.hypot(err_n, err_e)
            hdg_err = abs(((drop_info["trk_deg"] - HOME_HDG + 180.0) % 360.0) - 180.0)
            in_safety = (drop_info["rest_e"] > 0.0)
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
            zone, s_main, s_extra, note = score_2026(999.0, False, case["drop_alt"], 0.0, False, True)
            res.update({
                "err_n": None, "err_e": None, "miss_r_m": None,
                "hdg_err_deg": None, "in_safety_zone": False,
                "zone": zone, "score_main": s_main, "score_extra": s_extra,
                "score_note": note,
            })
        return res
    finally:
        runner.stop()


def generate_blind_cases(n_cases: int = 500, seed: int = 20270999):
    """生成全新独立随机种子盲测工况 (与 v2 200 组完全零重叠!)"""
    rng = random.Random(seed)
    cases = []
    for i in range(1, n_cases + 1):
        cases.append({
            "case_idx": i,
            "case_id": f"B{i:03d}",
            "wind_spd": round(rng.uniform(0.0, 8.0), 2),
            "wind_dir": round(rng.uniform(0.0, 360.0), 1),
            "wind_turb": round(rng.uniform(0.0, 1.2), 2),
            "drop_alt": round(rng.uniform(35.5, 44.5), 1),
            "true_drag_k": round(TRUE_DRAG_K * rng.uniform(0.85, 1.15), 5),
            "true_roll_dist": round(rng.uniform(0.6, 1.8), 2),
            "true_open_ms": round(rng.uniform(90.0, 160.0), 1),
        })
    return cases


_WORKER_SLOT = 0


def _init_worker(slot_q):
    global _WORKER_SLOT
    _WORKER_SLOT = slot_q.get()


def _proc_run(args):
    case, speedup = args
    last_err = None
    for _ in range(3):
        try:
            return run_one_v3_blind(case, _WORKER_SLOT, speedup=speedup)
        except Exception as e:
            last_err = str(e)
            time.sleep(0.5)
    raise RuntimeError(f"{case['case_id']} failed: {last_err}")


def main():
    n_cases = int(os.environ.get("MC_CASES", "500"))
    workers = int(os.environ.get("MC_WORKERS", "18"))
    speedup = int(os.environ.get("MC_SPEEDUP", "10"))
    seed = int(os.environ.get("MC_SEED", "20270999"))

    V3_OUT_DIR.mkdir(parents=True, exist_ok=True)
    V3_WORK_DIR.mkdir(parents=True, exist_ok=True)

    cases = generate_blind_cases(n_cases=n_cases, seed=seed)
    ctx = multiprocessing.get_context("fork")
    slot_q = ctx.Queue()
    for s in range(workers):
        slot_q.put(s)

    print(f"=== 开始 CUADC 2026 v3.0 独立盲测: {n_cases} 架次真实 SITL "
          f"[多进程零GIL, workers={workers}, speedup={speedup}x, seed={seed}] ===", flush=True)
    t0 = time.time()
    rows = []
    done = 0
    raw_p = V3_OUT_DIR / "mc_v3_blind500_results.json"

    with ProcessPoolExecutor(max_workers=workers, mp_context=ctx,
                             initializer=_init_worker, initargs=(slot_q,)) as ex:
        futs = [ex.submit(_proc_run, (c, speedup)) for c in cases]
        for fut in as_completed(futs):
            r = fut.result()
            rows.append(r)
            done += 1
            if done % 25 == 0 or done == n_cases:
                el = time.time() - t0
                rate = done / max(el, 0.1)
                eta = (n_cases - done) / max(rate, 1e-4)
                print(f"[进度 {done:3d}/{n_cases}] 耗时 {el:5.1f}s | 速度 {rate:.2f} 架次/s | "
                      f"剩余 {eta:5.1f}s | {r['case_id']} miss={r['miss_r_m']}m "
                      f"(N={r['err_n']}, E={r['err_e']}, SH={r['applied_shift_m']:+.1f}m)", flush=True)
                if done % 50 == 0 or done == n_cases:
                    rows_sorted = sorted(rows, key=lambda x: x["case_idx"])
                    raw_p.write_text(json.dumps({
                        "generated_at": time.strftime("%Y-%m-%d %H:%M:%S"),
                        "version": "v3.0",
                        "n_cases": n_cases,
                        "seed": seed,
                        "workers": workers,
                        "speedup": speedup,
                        "elapsed_sec": round(el, 1),
                        "completed": done,
                        "results": rows_sorted,
                    }, ensure_ascii=False, indent=2), encoding="utf-8")

    elapsed = time.time() - t0
    print(f"=== v3.0 全部 {n_cases} 组独立盲测完成! 总耗时 {elapsed:.1f}s ({elapsed/60:.2f} min) ===", flush=True)

    if Path("/sim/plot_v3_blind500.py").exists():
        import plot_v3_blind500
        plot_v3_blind500.generate_v3_report(raw_p, V3_OUT_DIR)


if __name__ == "__main__":
    main()
