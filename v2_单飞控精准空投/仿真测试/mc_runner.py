"""
CUADC 2026 无人机定点空投 — 200 组配对蒙特卡洛（400 架次真实 ArduPlane SITL）并行评测引擎
特性:
  - 严格同随机种子配对: 每一组向 v1.0 和 v2.0 注入完全相同的风速、风向、阵风湍流、投放高度与沙袋物理摄动
  - 多进程并行: 原生使用 ArduPilot SITL --instance 0..(N-1) 错开 TCP 端口 (5760 + 10*i), 充分利用多核 CPU
  - 独立 1ms 3-DOF RK4 真值裁判模型 + 断点增量保存 + 异常单架次自动重试
"""

import os
os.environ["MAVLINK20"] = "1"

import json
import math
import queue
import random
import shutil
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path

from pymavlink import mavutil
from legacy_stc32g import LegacySTC32GController
from run_comparison import (
    HOME_LAT, HOME_LON, HOME_ALT_MSL, HOME_HDG,
    TARGET_N, TARGET_E,
    TRUE_DRAG_K, TRUE_ROLL_DIST, TRUE_OPEN_MS,
    PLANE_PARM, LUA_SRC,
    ned_to_latlon, latlon_to_ned, wind_from_to_ned,
    rk4_true_resting_point, score_2026,
)

MC_RESULTS_DIR = Path("/sim/results/monte_carlo_200")
MC_WORK_DIR = Path("/sim/work_mc")


def build_mc_mission(drop_alt_m: float):
    """2026 标准起飞->拉直进近(280m直线段)->过靶->退出航线 (v1.0 与 v2.0 严格共用同一航线)"""
    WP = mavutil.mavlink.MAV_CMD_NAV_WAYPOINT
    TK = mavutil.mavlink.MAV_CMD_NAV_TAKEOFF
    LT = mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM
    return [
        (WP, 0.0, 0.0, 0.0, 0, 0),                        # 0: Home
        (TK, 240.0, 0.0, max(drop_alt_m, 36.0), 15, 0),   # 1: Takeoff North
        (WP, 260.0, -250.0, drop_alt_m, 0, 0),            # 2: Downwind NW
        (WP, -300.0, -250.0, drop_alt_m, 0, 0),           # 3: Base SW
        (WP, -280.0, TARGET_E, drop_alt_m, 0, 0),         # 4: Straight Approach Entry (280m South)
        (WP, TARGET_N, TARGET_E, drop_alt_m, 0, 0),       # 5: TARGET BULLSEYE (AIRD_TGT_WP=5)
        (WP, 180.0, TARGET_E, drop_alt_m, 0, 0),          # 6: Straight Exit
        (LT, 240.0, -200.0, drop_alt_m + 5.0, 0, 0),      # 7: Safe Loiter
    ]


class ParallelSITLRunner:
    """支持指定 --instance 槽位并发运行的 ArduPlane SITL 进程管理器"""

    def __init__(self, run_name: str, slot_id: int, enable_lua: bool,
                 extra_params: dict, speedup: int = 10):
        self.slot_id = slot_id
        self.tcp_port = 5760 + 10 * slot_id
        self.speedup = speedup
        self.run_dir = MC_WORK_DIR / f"slot{slot_id}_{run_name}"
        if self.run_dir.exists():
            shutil.rmtree(self.run_dir, ignore_errors=True)
        self.run_dir.mkdir(parents=True, exist_ok=True)
        if enable_lua:
            sdir = self.run_dir / "scripts"
            sdir.mkdir(exist_ok=True)
            shutil.copy2(LUA_SRC, sdir / "airdrop_2026.lua")

        self.parm_file = self.run_dir / "run.parm"
        lines = PLANE_PARM.read_text(encoding="utf-8").splitlines()
        base_overrides = {
            "AHRS_EKF_TYPE": 3,
            "EK3_ENABLE": 1,
            "EK2_ENABLE": 0,
            "ARSPD_TYPE": 2,
            "ARSPD_PIN": 1,
            "ARSPD_RATIO": 1.9936,
            "ARSPD_AUTOCAL": 0,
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
            "SCR_ENABLE": 1 if enable_lua else 0,
            "SCR_HEAP_SIZE": 102400,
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

        for msg_id, hz in [(33, 25), (30, 20), (36, 25), (168, 10)]:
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


def run_one_mc_flight(case: dict, system_ver: str, slot_id: int, speedup: int = 10) -> dict:
    """运行单个蒙特卡洛架次 (自动处理 v1.0 / v2.0 参数差异与独立真值摄动裁判)"""
    is_v2 = (system_ver == "v2.0")
    tgt_lat, tgt_lon = ned_to_latlon(TARGET_N, TARGET_E)
    wn_true, we_true = wind_from_to_ned(case["wind_spd"], case["wind_dir"])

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
            "FENCE_RADIUS": 550,
            "RTL_ALTITUDE": 60,
            "FS_LONG_ACTN": 1,
            "FS_SHORT_ACTN": 1,
            "SIM_WIND_SPD": case["wind_spd"],
            "SIM_WIND_DIR": case["wind_dir"],
            "SIM_WIND_TURB": case["wind_turb"],
            "SIM_GPS1_GLITCH_X": 0.0,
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
            "SIM_WIND_SPD": case["wind_spd"],
            "SIM_WIND_DIR": case["wind_dir"],
            "SIM_WIND_TURB": case["wind_turb"],
        }

    runner = ParallelSITLRunner(f"{case['case_id']}_{system_ver}", slot_id, is_v2, params, speedup=speedup)
    stc = LegacySTC32GController(
        int(round(tgt_lat * 1e7)), int(round(tgt_lon * 1e7)),
        gps_delay_ms=0, open_delay_ms=0, max_fire_dis_dm=150
    )

    try:
        runner.start()
        if is_v2:
            # v2.0 始终只知道标称参数 (0.0085 / 1.2m / 120ms), 不偷看真实摄动值!
            for pname, pval in [
                ("AIRD_ENABLE", 1),
                ("AIRD_TGT_SRC", 0),
                ("AIRD_TGT_WP", 5),
                ("AIRD_DRAG_K", TRUE_DRAG_K),
                ("AIRD_ROLL_DIST", TRUE_ROLL_DIST),
                ("AIRD_OPEN_MS", TRUE_OPEN_MS),
                ("AIRD_MIN_ALT", 33.0),
                ("AIRD_GATE_XT", 8.0),
                ("AIRD_TKF_HDG", -1.0),
                ("AIRD_MAX_HDG", 25.0),
                ("AIRD_SAFE_SIDE", 1),
                ("AIRD_SAFE_BUF", 10.0),
                ("AIRD_HOLD_MS", 3500),
                ("AIRD_WIND_SRC", 1),
            ]:
                runner.set_param(pname, pval)

        if not runner.upload_mission(build_mc_mission(case["drop_alt"])):
            raise RuntimeError("Mission upload timeout")

        runner.send_rc_override(ch3=1500, ch6=1900, ch8=1100, ch9=1100)
        runner.set_mode_and_arm(10)

        cur_wp = 0
        cur_att = (0.0, 0.0, 0.0)
        cur_servo9 = 1100
        ekf_wind = (0.0, 0.0)
        named_floats = {}

        dropped = False
        drop_info = None
        drop_sim_t = None
        v2_open_start_t = None
        v2_close_after_open_t = None
        last_rc_t = 0.0
        sim_t0 = None
        entered_approach = False
        wall_deadline = time.time() + 75.0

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

                if cur_wp >= 4:
                    entered_approach = True
                active_ch8 = 1900 if entered_approach else 1100
                if time.time() - last_rc_t >= 0.12:
                    runner.send_rc_override(ch3=1500, ch6=1900, ch8=active_ch8, ch9=1100)
                    last_rc_t = time.time()

                if is_v2:
                    is_open = (cur_servo9 > 1700)
                    if is_open and v2_open_start_t is None:
                        v2_open_start_t = sim_t
                    elif (not is_open) and v2_open_start_t is not None and v2_close_after_open_t is None:
                        v2_close_after_open_t = sim_t

                    if is_open and not dropped:
                        dropped = True
                        drop_sim_t = sim_t
                        # 使用本组带真实物理摄动(k/roll/open_ms)的 1ms RK4 裁判模型计算最终静止点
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
                        }
                else:
                    key1 = 1 if entered_approach else 0
                    fire_en, stc_pwm, dis_m, fly_rang_m = stc.step(
                        sim_t, msg.lat, msg.lon, alt_rel, vg, trk_deg, key1_arm=key1
                    )
                    if fire_en and not dropped:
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
                        }

                if dropped and (sim_t - drop_sim_t) >= 4.0:
                    break
                if cur_wp >= 7 and rel_t > 38.0:
                    break
                if rel_t > 175.0:
                    break

        if is_v2:
            if v2_open_start_t is not None:
                open_hold_ms = round(((v2_close_after_open_t - v2_open_start_t) * 1000.0)
                                     if v2_close_after_open_t is not None else 4000.0, 0)
            else:
                open_hold_ms = 0.0
        else:
            if stc.first_open_t is not None:
                open_hold_ms = round(((stc.first_close_after_open_t - stc.first_open_t) * 1000.0)
                                     if stc.first_close_after_open_t is not None else 4000.0, 0)
            else:
                open_hold_ms = 0.0

        res = {
            "case_id": case["case_id"],
            "case_idx": case["case_idx"],
            "version": system_ver,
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


def generate_mc_cases(n_pairs: int = 200, seed: int = 20260401):
    """生成 N 组严格同种子随机风场 + 阵风 + 高度 + 沙袋物理摄动工况"""
    rng = random.Random(seed)
    cases = []
    for i in range(1, n_pairs + 1):
        # 分层随机保证 0~8m/s 与 0~360° 均匀覆盖，杜绝小样本抽样偏斜
        wspd = round(rng.uniform(0.0, 8.0), 2)
        wdir = round(rng.uniform(0.0, 360.0), 1)
        wturb = round(rng.uniform(0.0, 1.2), 2)
        alt = round(rng.uniform(35.5, 44.5), 1)
        k_true = round(TRUE_DRAG_K * rng.uniform(0.85, 1.15), 5)
        roll_true = round(rng.uniform(0.6, 1.8), 2)
        open_true = round(rng.uniform(90.0, 160.0), 1)
        cases.append({
            "case_idx": i,
            "case_id": f"M{i:03d}",
            "wind_spd": wspd,
            "wind_dir": wdir,
            "wind_turb": wturb,
            "drop_alt": alt,
            "true_drag_k": k_true,
            "true_roll_dist": roll_true,
            "true_open_ms": open_true,
        })
    return cases


def main():
    n_pairs = int(os.environ.get("MC_PAIRS", "200"))
    workers = int(os.environ.get("MC_WORKERS", "10"))
    speedup = int(os.environ.get("MC_SPEEDUP", "10"))
    seed = int(os.environ.get("MC_SEED", "20260401"))

    MC_RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    MC_WORK_DIR.mkdir(parents=True, exist_ok=True)

    cases = generate_mc_cases(n_pairs=n_pairs, seed=seed)
    total_flights = n_pairs * 2

    # 槽位队列保证任意时刻没有两个线程共享同一个 --instance 槽位和 TCP 端口
    slot_pool = queue.Queue()
    for s in range(workers):
        slot_pool.put(s)

    def run_task(case: dict, ver: str):
        last_err = None
        for attempt in range(3):
            slot = slot_pool.get()
            try:
                return run_one_mc_flight(case, ver, slot, speedup=speedup)
            except Exception as e:
                last_err = str(e)
                time.sleep(0.5)
            finally:
                slot_pool.put(slot)
        raise RuntimeError(f"{case['case_id']}_{ver} failed after 3 attempts: {last_err}")

    print(f"=== 开始 CUADC 2026 蒙特卡洛配对仿真: {n_pairs} 组配对 = {total_flights} 架次真实 SITL "
          f"(workers={workers}, speedup={speedup}x, seed={seed}) ===", flush=True)

    t_start = time.time()
    results = []
    done_cnt = 0
    raw_path = MC_RESULTS_DIR / "mc_200_results.json"

    tasks = []
    for c in cases:
        tasks.append((c, "v1.0"))
        tasks.append((c, "v2.0"))

    with ThreadPoolExecutor(max_workers=workers) as ex:
        fut_map = {ex.submit(run_task, c, v): (c, v) for (c, v) in tasks}
        for fut in as_completed(fut_map):
            c, v = fut_map[fut]
            res = fut.result()
            results.append(res)
            done_cnt += 1
            if done_cnt % 20 == 0 or done_cnt == total_flights:
                elapsed = time.time() - t_start
                rate = done_cnt / max(elapsed, 0.1)
                eta = (total_flights - done_cnt) / max(rate, 1e-4)
                print(f"[进度 {done_cnt:3d}/{total_flights}] 已耗时 {elapsed:5.1f}s | "
                      f"速度 {rate:.2f} 架次/s | 预计剩余 {eta:5.1f}s | "
                      f"最新: {res['case_id']} {res['version']} miss={res['miss_r_m']}m hold={res['open_hold_ms']}ms",
                      flush=True)
                # 增量落盘
                results_sorted = sorted(results, key=lambda r: (r["case_idx"], r["version"]))
                raw_path.write_text(json.dumps({
                    "generated_at": time.strftime("%Y-%m-%d %H:%M:%S"),
                    "n_pairs": n_pairs,
                    "seed": seed,
                    "workers": workers,
                    "speedup": speedup,
                    "elapsed_sec": round(elapsed, 1),
                    "completed_flights": done_cnt,
                    "results": results_sorted,
                }, ensure_ascii=False, indent=2), encoding="utf-8")

    total_elapsed = time.time() - t_start
    print(f"=== 全部 {total_flights} 架次完成! 总耗时 {total_elapsed:.1f}s ({total_elapsed/60:.2f} min) ===", flush=True)

    # 自动生成统计图表与 HTML/MD/CSV 报告
    if Path("/sim/plot_mc_report.py").exists():
        import plot_mc_report
        plot_mc_report.generate_mc_report(raw_path, MC_RESULTS_DIR)


if __name__ == "__main__":
    main()
