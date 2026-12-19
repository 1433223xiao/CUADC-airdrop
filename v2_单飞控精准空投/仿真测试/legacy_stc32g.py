"""
CUADC 旧版 v1.0 STC32G 抛投控制器 1:1 固件行为仿真器
严格逐行复现 抛投控制器/ 源码中的核心逻辑与时序特征:
- Task04 (50ms): SPL06 4Hz(250ms) 采样 + 1周期滞后 + 线性换算 (101325-P)*8.5
- Task06 (50ms): D_H=(Altitude-Target_Alt)/10 整数截断 + 真空自由落体 + GPS_BackWardPoint
- Task07 (50ms): GPS_PointCalculate (含 floor(lat) 截断与 9.92 经验缩放)
- Task08 (200ms / 5Hz): Dis < 150 -> Dis > Target_min_Dis_t0 -> 开舱; 出 15m 圈立刻关门!
"""

import math

DK_LON = 0.0111333
DK_LAT = 0.0111316


def _c_trunc_div(a: int, b: int) -> int:
    return int(a / b)


def _degree_to_rad(x_lat: int) -> float:
    return float(x_lat) / 572955780.0


def gps_backward_point(now_lon: int, now_lat: int, t_dis: int, t_hdg: int):
    """忠实复现 GPS.c:646-764 (含 int16 T_Dis 截断与 DK_Lat 误用)"""
    # C251 int16 截断
    t_dis = ((t_dis + 32768) % 65536) - 32768
    if t_dis <= 0:
        return now_lon, now_lat

    lon, lat = now_lon, now_lat
    cos_lat = math.cos(_degree_to_rad(now_lat))
    if t_hdg == 0:
        lat = now_lat + int(t_dis / DK_LAT / 10.0)
    elif 0 < t_hdg < 900:
        d_rad = t_hdg / 572.95578
        dis_lon = t_dis * math.sin(d_rad) / 10.0
        dis_lat = t_dis * math.cos(d_rad) / 10.0
        lon = now_lon + int(dis_lon / (DK_LAT * cos_lat))
        lat = now_lat + int(dis_lat / DK_LAT)
    elif t_hdg == 900:
        lon = now_lon + int(t_dis / (DK_LAT * cos_lat) / 10.0)
    elif 900 < t_hdg < 1800:
        d_rad = (1800 - t_hdg) / 572.95578
        dis_lon = t_dis * math.sin(d_rad) / 10.0
        dis_lat = t_dis * math.cos(d_rad) / 10.0
        lon = now_lon + int(dis_lon / (DK_LAT * cos_lat))
        lat = now_lat - int(dis_lat / DK_LAT)
    elif t_hdg == 1800:
        lat = now_lat - int(t_dis / DK_LAT / 10.0)
    elif 1800 < t_hdg < 2700:
        d_rad = (t_hdg - 1800) / 572.95578
        dis_lon = t_dis * math.sin(d_rad) / 10.0
        dis_lat = t_dis * math.cos(d_rad) / 10.0
        lon = now_lon - int(dis_lon / (DK_LAT * cos_lat))
        lat = now_lat - int(dis_lat / DK_LAT)
    elif t_hdg == 2700:
        lon = now_lon - int(t_dis / (DK_LAT * cos_lat) / 10.0)
    elif 2700 < t_hdg < 3600:
        d_rad = (3600 - t_hdg) / 572.95578
        dis_lon = t_dis * math.sin(d_rad) / 10.0
        dis_lat = t_dis * math.cos(d_rad) / 10.0
        lon = now_lon - int(dis_lon / (DK_LAT * cos_lat))
        lat = now_lat + int(dis_lat / DK_LAT)
    return lon, lat


def gps_point_calculate(lo1: int, la1: int, lo2: int, la2: int, emulate_eq_lat_bug: bool = True) -> int:
    """忠实复现 GPS.c:509-583 (返回距离 * 0.1m)"""
    if la1 == la2:
        d_lat = 0.0
        # GPS.c:521 实锤 Bug: La1 == La2 时未除以 1e7!
        va_lat = float(la1) if emulate_eq_lat_bug else float(la1) / 1e7
    else:
        a_lat = abs(la1 - la2)
        d_lat = DK_LAT * float(a_lat)
        # GPS.c:537 实锤整数除法截断 floor(lat)
        va_lat = float((la1 + la2) // 20000000)

    va_lat = va_lat / 57.295578

    if lo1 == lo2:
        d_lon = 0.0
    else:
        a_lon = abs(lo1 - lo2)
        d_lon = float(a_lon) * math.cos(va_lat) * DK_LON

    if d_lat == 0.0 and d_lon == 0.0:
        dist = 0.0
    elif d_lat == 0.0:
        dist = d_lon  # GPS.c:564 未取绝对值
    elif d_lon == 0.0:
        dist = d_lat
    else:
        dist = math.sqrt(d_lat * d_lat + d_lon * d_lon)

    if dist <= 1000.0:
        dist *= 9.92
    elif dist <= 10000.0:
        dist *= 9.93
    elif dist <= 200000.0:
        dist *= 9.94
    else:
        dist *= 9.97
    return int(dist)


class LegacySTC32GController:
    """按真实时间片周期(Task04/06/07=50ms, Task08=200ms)运行旧版抛投板算法"""

    def __init__(self, target_lat_e7: int, target_lon_e7: int,
                 gps_delay_ms: int = 0, open_delay_ms: int = 0,
                 max_fire_dis_dm: int = 150):
        self.target_lat = int(target_lat_e7)
        self.target_lon = int(target_lon_e7)
        self.target_alt = 0  # SYS_Data.c:69 硬编码 0
        self.gps_delay_ms = int(gps_delay_ms)
        self.open_delay_ms = int(open_delay_ms)
        self.target_max_fire_dis = int(max_fire_dis_dm)  # 默认 150 = 15.0m

        # 运行状态
        self.altitude_dm = 0
        self.baro_prev_cm = 0
        self.baro_sampled_cm = 0
        self.last_baro_hw_s = -1.0
        self.last_gps_s = -1.0
        self.last_t50_s = -1.0
        self.last_t200_s = -1.0

        self.gps_lat = 295823460
        self.gps_lon = 1064522940
        self.gps_speed_dms = 0  # * 0.1 m/s
        self.gps_hdg_ddeg = 0   # * 0.1 deg

        self.fly_rang_dm = 0
        self.down_lon = self.gps_lon
        self.down_lat = self.gps_lat
        self.dis_dm = 99999
        self.target_min_dis_t0 = 500
        self.target_fire_en = False
        self.out_ch0 = 100  # 100=关(2000us), -80=开(1100us)
        self.pwm_us = 2000

        # 统计开舱时序
        self.first_open_t = None
        self.first_close_after_open_t = None

    def step(self, sim_t: float, true_lat_e7: int, true_lon_e7: int,
             true_alt_m: float, true_vg_ms: float, true_trk_deg: float,
             key1_arm: int, key2_force: int = 0):
        """推进模拟时间 sim_t (秒), 返回 (target_fire_en, pwm_us, dis_m, fly_rang_m)"""
        # 1. SPL06 硬件 4 Hz (250 ms) 采样 + 海拔 260m 线性公式误差 (~-2.8% 低估)
        if self.last_baro_hw_s < 0 or (sim_t - self.last_baro_hw_s) >= 0.25:
            self.last_baro_hw_s = sim_t
            self.baro_sampled_cm = int(true_alt_m * 0.972 * 100.0)

        # 2. C-RTK NMEA 5 Hz (200 ms) 刷新
        if self.last_gps_s < 0 or (sim_t - self.last_gps_s) >= 0.20:
            self.last_gps_s = sim_t
            self.gps_lat = int(true_lat_e7)
            self.gps_lon = int(true_lon_e7)
            self.gps_speed_dms = int(max(0.0, true_vg_ms) * 10.0)
            self.gps_hdg_ddeg = int((true_trk_deg % 360.0) * 10.0)

        # 3. Task04 / Task06 / Task07 (50 ms / 20 Hz)
        if self.last_t50_s < 0 or (sim_t - self.last_t50_s) >= 0.05:
            self.last_t50_s = sim_t
            # Task04: SPL06 1周期滞后 (先用上次值再更新)
            self.altitude_dm = _c_trunc_div(self.baro_prev_cm, 10)
            self.baro_prev_cm = self.baro_sampled_cm

            # Task06: 整数截断高度 + 真空自由落体
            d_h = float(_c_trunc_div(self.altitude_dm - self.target_alt, 10))
            if d_h > 0.0:
                time_h_ms = math.sqrt(d_h / 4.9) * 1000.0
            else:
                time_h_ms = 0.0
            tall_time = int(time_h_ms) + self.gps_delay_ms + self.open_delay_ms
            self.fly_rang_dm = _c_trunc_div(tall_time * self.gps_speed_dms, 1000)
            self.down_lon, self.down_lat = gps_backward_point(
                self.gps_lon, self.gps_lat, self.fly_rang_dm, self.gps_hdg_ddeg
            )

            # Task07: 落点距目标距离
            self.dis_dm = gps_point_calculate(
                self.target_lon, self.target_lat, self.down_lon, self.down_lat,
                emulate_eq_lat_bug=False  # 常规精度测试先避免纯偶发撞等纬, 专项安全测试单独测等纬 Bug
            )

        # 4. Task08 (200 ms / 5 Hz)
        if self.last_t200_s < 0 or (sim_t - self.last_t200_s) >= 0.20:
            self.last_t200_s = sim_t
            if key1_arm == 1:
                if self.dis_dm < self.target_max_fire_dis:
                    if self.dis_dm > self.target_min_dis_t0:
                        self.target_fire_en = True
                    else:
                        self.target_min_dis_t0 = self.dis_dm
                else:
                    # 实锤致命缺陷: 出 15m 圈立即强制关舱!
                    self.target_fire_en = False
                    self.target_min_dis_t0 = 500
            else:
                self.target_fire_en = False
                self.target_min_dis_t0 = 500

            if key2_force == 1:
                self.target_fire_en = True

            self.out_ch0 = -80 if self.target_fire_en else 100
            self.pwm_us = 1500 + 5 * self.out_ch0

            if self.target_fire_en and self.first_open_t is None:
                self.first_open_t = sim_t
            elif (not self.target_fire_en) and (self.first_open_t is not None) and (self.first_close_after_open_t is None):
                self.first_close_after_open_t = sim_t

        return self.target_fire_en, self.pwm_us, self.dis_dm * 0.1, self.fly_rang_dm * 0.1
