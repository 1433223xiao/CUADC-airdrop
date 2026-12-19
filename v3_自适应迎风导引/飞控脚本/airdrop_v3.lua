--[[
================================================================================
  CUADC 2026 无人机定点空投 — v3.0 自适应迎风导引 + 精准弹道原生 Lua 核心脚本
  文件: v3/scripts/airdrop_v3.lua
  部署: 拷贝至 CUAV V5 Nano SD 卡 /APM/scripts/airdrop_v3.lua
  适配: ArduPlane 4.5.x / 4.6.x / 4.7.x (严格遵守 ArduPilot Lua <=100 局部变量限制)
================================================================================
  相对 v2.0 的 5 项核心升级:
  1. 自动横风迎风侧移导引 (WP_ENTRY 前动态偏置过靶直线航段, 带安全区硬限幅)
  2. 软/硬两级安全联锁 + 进近 80ms 迟滞防抖 (硬红线 1 帧即停, 软门限抗阵风毛刺)
  3. 大气边界层风切变剖面 W(z)=W_H*(z/H)^alpha (AIRD_WIND_SHEAR)
  4. 空速计结堵/失效自动降级为手输常风并告警 (AIRD_ASPD_GUARD)
  5. 原生 2D 零偏标定常数 (沿程 AIRD_ARM_OFF + 横向 AIRD_BIAS_XT)
================================================================================
]]

-- ============================================================================
-- 1. 参数表、常量表与状态表 (集中打包进 P / C / S 三张表, 仅占 3 个顶层局部变量!)
-- ============================================================================
local PARAM_TABLE_KEY    = 76
local PARAM_TABLE_PREFIX = "AIRD_"

assert(param:add_table(PARAM_TABLE_KEY, PARAM_TABLE_PREFIX, 40),
       "AIRD: add_table(40) failed (check SCR_HEAP_SIZE)")

local function bind_add_param(name, idx, default_val)
    assert(param:add_param(PARAM_TABLE_KEY, idx, name, default_val),
           string.format("AIRD: add_param failed %s%s", PARAM_TABLE_PREFIX, name))
    return Parameter(PARAM_TABLE_PREFIX .. name)
end

local P = {
    -- [1~8] 系统与真实靶心源
    ENABLE     = bind_add_param("ENABLE",     1,  1),
    TGT_SRC    = bind_add_param("TGT_SRC",    2,  0),
    TGT_WP     = bind_add_param("TGT_WP",     3,  2),
    LAT_D      = bind_add_param("LAT_D",      4,  0),
    LAT_F      = bind_add_param("LAT_F",      5,  0),
    LON_D      = bind_add_param("LON_D",      6,  0),
    LON_F      = bind_add_param("LON_F",      7,  0),
    TGT_ALT    = bind_add_param("TGT_ALT",    8,  0.0),
    -- [9~12] 弹道物理模型
    DRAG_K     = bind_add_param("DRAG_K",     9,  0.0085),
    ROLL_DIST  = bind_add_param("ROLL_DIST",  10, 1.2),
    OPEN_MS    = bind_add_param("OPEN_MS",    11, 120),
    ARM_OFF    = bind_add_param("ARM_OFF",    12, 0.0),
    -- [13~23] 2026 规则六重两级安全联锁
    MIN_ALT    = bind_add_param("MIN_ALT",    13, 35.0),
    MAX_ALT    = bind_add_param("MAX_ALT",    14, 120.0),
    MIN_SPD    = bind_add_param("MIN_SPD",    15, 7.0),
    MAX_ROLL   = bind_add_param("MAX_ROLL",   16, 12.0),
    MAX_PITCH  = bind_add_param("MAX_PITCH",  17, 15.0),
    GATE_XT    = bind_add_param("GATE_XT",    18, 8.0),
    TKF_HDG    = bind_add_param("TKF_HDG",    19, -1.0),
    MAX_HDG    = bind_add_param("MAX_HDG",    20, 25.0),
    SAFE_SIDE  = bind_add_param("SAFE_SIDE",  21, 0),
    SAFE_BUF   = bind_add_param("SAFE_BUF",   22, 10.0),
    REQ_AUTO   = bind_add_param("REQ_AUTO",   23, 1),
    -- [24~29] 舵机输出控制
    PWM_CLOSE  = bind_add_param("PWM_CLOSE",  24, 1100),
    PWM_OPEN   = bind_add_param("PWM_OPEN",   25, 1900),
    HOLD_MS    = bind_add_param("HOLD_MS",    26, 3500),
    NUM_CH     = bind_add_param("NUM_CH",     27, 1),
    STAG_MS    = bind_add_param("STAG_MS",    28, 0),
    POST_REL   = bind_add_param("POST_REL",   29, 0),
    -- [30~32] 风场数据源
    WIND_SRC   = bind_add_param("WIND_SRC",   30, 1),
    WIND_SPD   = bind_add_param("WIND_SPD",   31, 0.0),
    WIND_DIR   = bind_add_param("WIND_DIR",   32, 0.0),
    -- [33~40] v3.0 新增核心参数
    XWIND_COMP = bind_add_param("XWIND_COMP", 33, 1),
    XWIND_MAX  = bind_add_param("XWIND_MAX",  34, 12.0),
    WP_ENTRY   = bind_add_param("WP_ENTRY",   35, 0),
    WP_EXIT    = bind_add_param("WP_EXIT",    36, 0),
    WIND_SHEAR = bind_add_param("WIND_SHEAR", 37, 0.0),
    BIAS_XT    = bind_add_param("BIAS_XT",    38, 0.0),
    SOFT_DEB   = bind_add_param("SOFT_DEB",   39, 4),
    ASPD_GUARD = bind_add_param("ASPD_GUARD", 40, 1),
    -- 飞控巡航空速只读引用
    FC_ARSPD   = Parameter("AIRSPEED_CRUISE"),
}

local C = {
    LOOP_MS    = 20,        -- 50 Hz (20 ms)
    G          = 9.80665,
    RK2_DT     = 0.12,
    RK2_STEPS  = 80,
    MODE_FBWA  = 5,
    MODE_CRU   = 7,
    MODE_AUTO  = 10,
    AUX_ARM    = 300,       -- CH8
    AUX_MAN    = 301,       -- CH9
    AUX_MARK   = 302,       -- CH10
    SRV_BASE   = 94,        -- AUX1~4
    SEV_CRIT   = 2,
    SEV_WARN   = 4,
    SEV_NOTE   = 5,
    SEV_INFO   = 6,
    ST_LOCKED  = 0,
    ST_STANDBY = 1,
    ST_WAIT    = 2,
    ST_APPR    = 3,
    ST_REL     = 4,
    ST_DROPPED = 5,
    ST_MANOPEN = 6,
}

local S = {
    state         = 0,
    appr_ok_cnt   = 0,
    appr_dec_cnt  = 0,
    soft_bad_cnt  = 0,
    prev_s_rem    = nil,
    rel_start_ms  = nil,
    tkf_hdg       = nil,
    mark_start_ms = nil,
    mark_latch    = false,
    telem_ms      = nil,
    warn_ms       = nil,
    -- 原始航线快照与迎风侧移状态 (永远基于原始坐标计算偏移, 零累加漂移)
    wp_total      = -1,
    tgt_idx       = -1,
    ent_idx       = -1,
    ext_idx       = -1,
    orig_ent      = nil,
    orig_tgt      = nil,
    orig_ext      = nil,
    leg_alt_m     = 38.0,
    shift_r       = 0.0,
    shift_ms      = nil,
    aspd_bad_cnt  = 0,
    aspd_fb       = false,
}

-- ============================================================================
-- 2. 工具与兼容层函数
-- ============================================================================
local function clamp(v, lo, hi)
    if v < lo then return lo end
    if v > hi then return hi end
    return v
end

local function wrap_360(deg)
    local r = deg % 360.0
    if r < 0.0 then r = r + 360.0 end
    return r
end

local function wrap_180(deg)
    local r = (deg + 180.0) % 360.0
    if r < 0.0 then r = r + 360.0 end
    return r - 180.0
end

local function elapsed_ms(now_ms, start_ms)
    if not start_ms then return 0 end
    return (now_ms - start_ms):tofloat()
end

local function clone_loc(loc)
    if not loc then return nil end
    local c = Location()
    c:lat(loc:lat())
    c:lng(loc:lng())
    c:alt(loc:alt())
    return c
end

local function get_roll_deg()
    return math.deg(ahrs.get_roll_rad and ahrs:get_roll_rad() or ahrs:get_roll())
end

local function get_pitch_deg()
    return math.deg(ahrs.get_pitch_rad and ahrs:get_pitch_rad() or ahrs:get_pitch())
end

local function get_yaw_rad()
    return ahrs.get_yaw_rad and ahrs:get_yaw_rad() or ahrs:get_yaw()
end

local function get_curr_loc()
    return ahrs.get_location and ahrs:get_location() or ahrs:get_position()
end

-- v3 增强风场获取: 内置空速计异常/结堵自动降级保护
local function get_wind_ned(vg_now, is_flying)
    local use_ekf  = (P.WIND_SRC:get() >= 0.5)
    local guard_en = (P.ASPD_GUARD:get() >= 0.5)

    if use_ekf and guard_en and is_flying then
        local as_val = ahrs.airspeed_estimate and ahrs:airspeed_estimate() or nil
        local bad = (as_val == nil or as_val < 2.0 or as_val > 55.0 or
                     (vg_now ~= nil and math.abs(as_val - vg_now) > 18.0))
        if bad then
            S.aspd_bad_cnt = math.min(S.aspd_bad_cnt + 1, 100)
            if S.aspd_bad_cnt >= 25 and not S.aspd_fb then
                S.aspd_fb = true
                gcs:send_text(C.SEV_WARN, "AIRD: ARSPD BAD -> FALLBACK WIND")
            end
        else
            S.aspd_bad_cnt = math.max(S.aspd_bad_cnt - 1, 0)
            if S.aspd_bad_cnt == 0 and S.aspd_fb then
                S.aspd_fb = false
                gcs:send_text(C.SEV_INFO, "AIRD: ARSPD OK -> EKF WIND")
            end
        end
    elseif not is_flying then
        S.aspd_bad_cnt = 0
        S.aspd_fb = false
    end

    if use_ekf and not S.aspd_fb then
        local w = ahrs.get_wind and ahrs:get_wind() or (ahrs.wind_estimate and ahrs:wind_estimate() or nil)
        if w then
            local wn, we, wd = w:x(), w:y(), w:z()
            if (wn * wn + we * we) < 625.0 then
                return wn, we, wd, true
            end
        end
    end

    local wspd = math.max(0.0, P.WIND_SPD:get())
    local wrad = math.rad(P.WIND_DIR:get())
    return -wspd * math.cos(wrad), -wspd * math.sin(wrad), 0.0, false
end

local function read_aux_level(aux_fn, fallback_ch)
    if rc.get_aux_cached then
        local lvl = rc:get_aux_cached(aux_fn)
        if lvl ~= nil then return lvl end
    end
    local pwm = rc:get_pwm(fallback_ch)
    if not pwm or pwm < 800 or pwm > 2200 then return 0 end
    if pwm > 1700 then return 2 elseif pwm >= 1300 then return 1 end
    return 0
end

local function set_drop_servos(open_flag, elapsed_rel_ms)
    local num_ch    = math.floor(clamp(P.NUM_CH:get(), 1, 4))
    local pwm_close = math.floor(clamp(P.PWM_CLOSE:get(), 800, 2200))
    local pwm_open  = math.floor(clamp(P.PWM_OPEN:get(),  800, 2200))
    local stag_ms   = math.max(0.0, P.STAG_MS:get())
    for i = 0, num_ch - 1 do
        local pwm = pwm_close
        if open_flag and (elapsed_rel_ms == nil or stag_ms <= 0.0 or elapsed_rel_ms >= (i * stag_ms)) then
            pwm = pwm_open
        end
        SRV_Channels:set_output_pwm(C.SRV_BASE + i, pwm)
    end
end

-- ============================================================================
-- 3. 原始航线快照与真实靶心获取
-- ============================================================================
local function read_wp_loc(wp_idx)
    local total = mission:num_commands()
    if (not total) or wp_idx < 1 or wp_idx >= total then return nil, nil end
    local it = mission:get_item(wp_idx)
    if not it then return nil, nil end
    local lat_e7, lng_e7 = it:x(), it:y()
    if lat_e7 == 0 and lng_e7 == 0 then return nil, nil end
    local loc = Location()
    loc:lat(lat_e7)
    loc:lng(lng_e7)
    return loc, it:z()
end

local function ensure_orig_snapshot()
    local total  = mission:num_commands() or 0
    local tgt_wp = math.floor(P.TGT_WP:get())
    local ent_wp = math.floor(P.WP_ENTRY:get())
    local ext_wp = math.floor(P.WP_EXIT:get())
    if ent_wp <= 0 then ent_wp = tgt_wp - 1 end
    if ext_wp <= 0 then ext_wp = tgt_wp + 1 end

    if total ~= S.wp_total or tgt_wp ~= S.tgt_idx or
       ent_wp ~= S.ent_idx or ext_wp ~= S.ext_idx or
       ((not arming:is_armed()) and math.abs(S.shift_r) < 0.05) then
        S.wp_total = total
        S.tgt_idx  = tgt_wp
        S.ent_idx  = ent_wp
        S.ext_idx  = ext_wp
        S.shift_r  = 0.0

        local le, ze = read_wp_loc(ent_wp)
        local lt, zt = read_wp_loc(tgt_wp)
        local lx, _  = read_wp_loc(ext_wp)
        S.orig_ent = le
        S.orig_tgt = lt
        S.orig_ext = lx
        if zt and zt > 15.0 then S.leg_alt_m = zt
        elseif ze and ze > 15.0 then S.leg_alt_m = ze end
    end
end

local function get_true_target()
    if math.floor(P.TGT_SRC:get()) == 0 then
        return S.orig_tgt
    end
    local lat_d = math.floor(P.LAT_D:get())
    local lat_f = math.floor(P.LAT_F:get() + 0.5)
    local lon_d = math.floor(P.LON_D:get())
    local lon_f = math.floor(P.LON_F:get() + 0.5)
    if lat_d == 0 and lat_f == 0 and lon_d == 0 and lon_f == 0 then return nil end
    local ls = (lat_d < 0) and -1 or 1
    local ns = (lon_d < 0) and -1 or 1
    local loc = Location()
    loc:lat(ls * (math.abs(lat_d) * 10000000 + math.abs(lat_f)))
    loc:lng(ns * (math.abs(lon_d) * 10000000 + math.abs(lon_f)))
    return loc
end

local function handle_ground_mark(now_ms)
    if arming:is_armed() then
        S.mark_start_ms = nil
        S.mark_latch = false
        return
    end
    if read_aux_level(C.AUX_MARK, 10) == 2 then
        if not S.mark_latch then
            if not S.mark_start_ms then
                S.mark_start_ms = now_ms
            elseif elapsed_ms(now_ms, S.mark_start_ms) >= 1000 then
                local loc = get_curr_loc()
                local fix = gps:status(0)
                if loc and fix >= gps.GPS_OK_FIX_3D then
                    local la, lo = loc:lat(), loc:lng()
                    P.LAT_D:set_and_save(((la < 0) and -1 or 1) * math.floor(math.abs(la) / 10000000))
                    P.LAT_F:set_and_save(math.abs(la) % 10000000)
                    P.LON_D:set_and_save(((lo < 0) and -1 or 1) * math.floor(math.abs(lo) / 10000000))
                    P.LON_F:set_and_save(math.abs(lo) % 10000000)
                    P.TGT_SRC:set_and_save(1)
                    gcs:send_text(C.SEV_NOTE, string.format("AIRD: TGT SET %.6f,%.6f F=%d", la * 1e-7, lo * 1e-7, fix))
                else
                    gcs:send_text(C.SEV_WARN, "AIRD: TGT MARK FAIL (NO 3D FIX)")
                end
                S.mark_latch = true
            end
        end
    else
        S.mark_start_ms = nil
        S.mark_latch = false
    end
end

-- ============================================================================
-- 4. 3-DOF 耦合二次阻力 + 边界层风切变 RK2 弹道预测
-- ============================================================================
local function predict_ballistic(h_drop, vn, ve, vd, wn, we, wd, yaw_rad)
    local k_drag    = math.max(0.0, P.DRAG_K:get())
    local roll_dist = math.max(0.0, P.ROLL_DIST:get())
    local open_s    = math.max(0.0, P.OPEN_MS:get()) * 0.001
    local num_ch    = math.floor(clamp(P.NUM_CH:get(), 1, 4))
    local stag_s    = math.max(0.0, P.STAG_MS:get()) * 0.001
    local arm_off   = P.ARM_OFF:get()
    local shear_exp = clamp(P.WIND_SHEAR:get(), 0.0, 0.35)

    local t_lead = open_s + (C.LOOP_MS * 0.0005) + 0.5 * (num_ch - 1) * stag_s
    local pn = arm_off * math.cos(yaw_rad) + vn * t_lead
    local pe = arm_off * math.sin(yaw_rad) + ve * t_lead
    local pz = -(h_drop - vd * t_lead)
    if pz >= 0.0 then return pn, pe, 0.0 end

    local h_ref = math.max(h_drop, 5.0)
    local vx, vy, vz = vn, ve, vd
    local dt = C.RK2_DT
    local t_fall = 0.0

    local function accel(cx, cy, cz, cur_pz)
        local ws = 1.0
        if shear_exp > 0.001 then
            ws = (math.max(-cur_pz, 1.0) / h_ref) ^ shear_exp
        end
        local rvx, rvy, rvz = cx - wn * ws, cy - we * ws, cz - wd
        local f = k_drag * math.sqrt(rvx * rvx + rvy * rvy + rvz * rvz)
        return -f * rvx, -f * rvy, C.G - f * rvz
    end

    for _ = 1, C.RK2_STEPS do
        local ax1, ay1, az1 = accel(vx, vy, vz, pz)
        local vmx, vmy, vmz = vx + 0.5 * dt * ax1, vy + 0.5 * dt * ay1, vz + 0.5 * dt * az1
        local ax2, ay2, az2 = accel(vmx, vmy, vmz, pz + 0.5 * dt * vz)
        local pn2, pe2, pz2 = pn + dt * vmx, pe + dt * vmy, pz + dt * vmz

        if pz2 >= 0.0 then
            local ds = dt
            if math.abs(az2) > 1e-4 then
                local disc = vz * vz - 2.0 * az2 * pz
                if disc >= 0.0 then ds = (-vz + math.sqrt(disc)) / az2 end
            elseif (pz2 - pz) > 1e-5 then
                ds = dt * (-pz / (pz2 - pz))
            end
            ds = clamp(ds, 0.0, dt)
            local in_m = pn + vx * ds + 0.5 * ax2 * ds * ds
            local ie_m = pe + vy * ds + 0.5 * ay2 * ds * ds
            local ivn, ive = vx + ax2 * ds, vy + ay2 * ds
            local ivh = math.sqrt(ivn * ivn + ive * ive)
            if roll_dist > 0.0 and ivh > 0.5 then
                in_m = in_m + roll_dist * (ivn / ivh)
                ie_m = ie_m + roll_dist * (ive / ivh)
            end
            return in_m, ie_m, t_fall + ds
        end

        pn, pe, pz = pn2, pe2, pz2
        vx, vy, vz = vx + dt * ax2, vy + dt * ay2, vz + dt * az2
        t_fall = t_fall + dt
    end
    return pn, pe, t_fall
end

-- ============================================================================
-- 5. v3 核心: 自动横风迎风侧移导引 (WP_ENTRY 前动态计算并偏置, 直线段冻结)
-- ============================================================================
local function apply_shifted_wp(wp_idx, orig_loc, sn, se)
    if (not orig_loc) or wp_idx < 1 then return false end
    local it = mission:get_item(wp_idx)
    if not it then return false end
    local loc = clone_loc(orig_loc)
    loc:offset(sn, se)
    it:x(loc:lat())
    it:y(loc:lng())
    return mission:set_item(wp_idx, it)
end

local function update_xwind_guidance(now_ms, wn, we, tkf_hdg, mode)
    if P.XWIND_COMP:get() < 0.5 then return end
    if (not arming:is_armed()) or mode ~= C.MODE_AUTO then return end
    if (not S.orig_ent) or (not S.orig_tgt) then return end
    if S.shift_ms ~= nil and elapsed_ms(now_ms, S.shift_ms) < 800 then return end

    local cur_nav = mission:get_current_nav_index()
    if (not cur_nav) or cur_nav < 2 or cur_nav >= S.ent_idx then return end
    S.shift_ms = now_ms

    local leg = S.orig_ent:get_distance_NED(S.orig_tgt)
    local len = math.sqrt(leg:x() * leg:x() + leg:y() * leg:y())
    if len < 30.0 then return end
    local dn, de = leg:x() / len, leg:y() / len
    local rn, re = -de, dn
    local leg_rad = math.atan(de, dn)

    local va = (P.FC_ARSPD and P.FC_ARSPD:get() > 8.0) and P.FC_ARSPD:get() or 15.0
    local w_along = wn * dn + we * de
    local w_right = wn * rn + we * re
    local vg_leg  = clamp(math.sqrt(math.max(va * va - w_right * w_right, 25.0)) + w_along, 8.0, 32.0)

    local h_plan = math.max(S.leg_alt_m - P.TGT_ALT:get(), 20.0)
    local imp_n, imp_e, _ = predict_ballistic(h_plan, vg_leg * dn, vg_leg * de, 0.0, wn, we, 0.0, leg_rad)

    local drift_r = imp_n * rn + imp_e * re
    local max_off = math.max(0.0, P.XWIND_MAX:get())
    local want_r  = clamp(-drift_r + P.BIAS_XT:get(), -max_off, max_off)

    -- 2026 规则安全区硬限幅: 严禁把过靶航线推向安全区侧
    local safe_side = math.floor(P.SAFE_SIDE:get())
    local home_loc  = ahrs:get_home()
    if safe_side ~= 0 and tkf_hdg ~= nil and home_loc ~= nil then
        local tr = math.rad(tkf_hdg)
        local ht = home_loc:get_distance_NED(S.orig_tgt)
        local tgt_r  = ht:x() * (-math.sin(tr)) + ht:y() * math.cos(tr)
        local r_proj = rn * (-math.sin(tr)) + re * math.cos(tr)
        local buf = math.max(0.0, P.SAFE_BUF:get()) + 2.0
        if math.abs(r_proj) > 0.5 then
            local new_r = tgt_r + want_r * r_proj
            if safe_side > 0 and new_r > -buf then
                want_r = (-buf - tgt_r) / r_proj
            elseif safe_side < 0 and new_r < buf then
                want_r = (buf - tgt_r) / r_proj
            end
            want_r = clamp(want_r, -max_off, max_off)
        end
    end

    if math.abs(want_r - S.shift_r) >= 0.35 then
        local sn, se = want_r * rn, want_r * re
        local ok1 = apply_shifted_wp(S.ent_idx, S.orig_ent, sn, se)
        local ok2 = apply_shifted_wp(S.tgt_idx, S.orig_tgt, sn, se)
        if S.orig_ext then apply_shifted_wp(S.ext_idx, S.orig_ext, sn, se) end
        if ok1 and ok2 then
            S.shift_r = want_r
            gcs:send_text(C.SEV_INFO, string.format("AIRD: XW SHIFT %+.1fm (Wlat=%+.1f)", want_r, w_right))
        end
    end
end

-- ============================================================================
-- 6. 软/硬两级联锁检查
-- ============================================================================
local function check_interlocks(mode, gps_fix, sats, h_drop, vg, roll_deg, pitch_deg,
                                trk_deg, tkf_hdg, rel_home, imp_n, imp_e, roll_margin)
    local hm, sm = 0, 0

    if not arming:is_armed() then
        hm = hm | 1
    elseif P.REQ_AUTO:get() >= 0.5 then
        if mode ~= C.MODE_AUTO then hm = hm | 1 end
    elseif mode ~= C.MODE_AUTO and mode ~= C.MODE_FBWA and mode ~= C.MODE_CRU then
        hm = hm | 1
    end

    if (not ahrs:healthy()) or (gps_fix < gps.GPS_OK_FIX_3D) or (sats < 6) then hm = hm | 2 end
    if h_drop < P.MIN_ALT:get() or h_drop > P.MAX_ALT:get() then hm = hm | 4 end

    if vg < P.MIN_SPD:get() or
       math.abs(roll_deg) > (P.MAX_ROLL:get() + roll_margin) or
       math.abs(pitch_deg) > (P.MAX_PITCH:get() + roll_margin) then
        sm = sm | 8
    end

    if tkf_hdg ~= nil and math.abs(wrap_180(trk_deg - tkf_hdg)) > P.MAX_HDG:get() then
        hm = hm | 16
    end

    local safe_side = math.floor(P.SAFE_SIDE:get())
    if safe_side ~= 0 and tkf_hdg ~= nil and rel_home ~= nil then
        local tr = math.rad(tkf_hdg)
        local lat_r = (rel_home:x() + imp_n) * (-math.sin(tr)) + (rel_home:y() + imp_e) * math.cos(tr)
        local buf = math.max(0.0, P.SAFE_BUF:get())
        if (safe_side > 0 and lat_r > -buf) or (safe_side < 0 and lat_r < buf) then
            hm = hm | 32
        end
    end

    return (hm == 0), (sm == 0), (hm | sm)
end

-- ============================================================================
-- 7. 主控制循环 (50 Hz / 20 ms)
-- ============================================================================
local function update()
    local now_ms = millis()
    if P.ENABLE:get() < 0.5 then
        S.state = C.ST_LOCKED
        set_drop_servos(false, nil)
        return update, 200
    end

    ensure_orig_snapshot()
    handle_ground_mark(now_ms)

    local rc_valid = (not rc.has_valid_input) or rc:has_valid_input()
    local arm_lvl  = read_aux_level(C.AUX_ARM, 8)
    local man_lvl  = rc_valid and read_aux_level(C.AUX_MAN, 9) or 0

    if man_lvl == 2 then
        if S.state ~= C.ST_MANOPEN then
            gcs:send_text(C.SEV_WARN, "AIRD: MANUAL OVERRIDE OPEN (CH9)")
            logger:write("DROP", "Ev,St,Alt,Vg,Srem,XT,HdgE,Wn,We,Sh", "BBffffffff", 2, C.ST_MANOPEN, 0,0,0,0,0,0,0,0)
        end
        S.state = C.ST_MANOPEN
        set_drop_servos(true, nil)
        return update, C.LOOP_MS
    elseif S.state == C.ST_MANOPEN then
        S.state = C.ST_LOCKED
        set_drop_servos(false, nil)
    end

    if S.state == C.ST_REL then
        local el = elapsed_ms(now_ms, S.rel_start_ms)
        set_drop_servos(true, el)
        if el >= math.max(1000.0, P.HOLD_MS:get()) then
            S.state = C.ST_DROPPED
            if P.POST_REL:get() >= 0.5 then
                set_drop_servos(false, nil)
                gcs:send_text(C.SEV_INFO, "AIRD: HOLD DONE, CLOSED (LATCHED)")
            else
                gcs:send_text(C.SEV_INFO, "AIRD: HOLD DONE, STAY OPEN (CH8=LO RST)")
            end
        end
        return update, C.LOOP_MS
    end

    if S.state == C.ST_DROPPED then
        if arm_lvl == 0 then
            S.state, S.appr_ok_cnt, S.appr_dec_cnt, S.soft_bad_cnt, S.prev_s_rem = C.ST_LOCKED, 0, 0, 0, nil
            set_drop_servos(false, nil)
            gcs:send_text(C.SEV_INFO, "AIRD: RESET -> LOCKED & CLOSED")
        else
            set_drop_servos(P.POST_REL:get() < 0.5, nil)
        end
        return update, C.LOOP_MS
    end

    set_drop_servos(false, nil)

    if arm_lvl == 0 then
        S.state, S.appr_ok_cnt, S.appr_dec_cnt, S.soft_bad_cnt, S.prev_s_rem = C.ST_LOCKED, 0, 0, 0, nil
    elseif arm_lvl == 1 then
        S.state, S.appr_ok_cnt, S.appr_dec_cnt, S.soft_bad_cnt, S.prev_s_rem = C.ST_STANDBY, 0, 0, 0, nil
    elseif S.state < C.ST_WAIT then
        S.state, S.appr_ok_cnt, S.appr_dec_cnt, S.soft_bad_cnt, S.prev_s_rem = C.ST_WAIT, 0, 0, 0, nil
        gcs:send_text(C.SEV_NOTE, "AIRD: ARMED (CH8=HI), WAIT APPROACH")
    end

    local curr_loc = get_curr_loc()
    local vel_ned  = ahrs:get_velocity_NED()
    local rel_home = ahrs:get_relative_position_NED_home()
    local tgt_loc  = get_true_target()

    if not arming:is_armed() then S.tkf_hdg = nil end
    local tkf_hdg = nil
    if P.TKF_HDG:get() >= 0.0 then
        tkf_hdg = wrap_360(P.TKF_HDG:get())
    else
        if vel_ned and arming:is_armed() and S.tkf_hdg == nil then
            if math.sqrt(vel_ned:x()^2 + vel_ned:y()^2) > 6.0 then
                S.tkf_hdg = wrap_360(math.deg(math.atan(vel_ned:y(), vel_ned:x())))
                gcs:send_text(C.SEV_INFO, string.format("AIRD: TKF HDG %.1f deg", S.tkf_hdg))
            end
        end
        tkf_hdg = S.tkf_hdg
    end

    if (not curr_loc) or (not vel_ned) or (not rel_home) or (not tgt_loc) then
        S.appr_ok_cnt, S.appr_dec_cnt, S.soft_bad_cnt, S.prev_s_rem = 0, 0, 0, nil
        return update, C.LOOP_MS
    end

    local vn, ve, vd = vel_ned:x(), vel_ned:y(), vel_ned:z()
    local vg = math.sqrt(vn * vn + ve * ve)
    local h_home = -rel_home:z()
    local h_drop = h_home - P.TGT_ALT:get()
    local roll_deg, pitch_deg, yaw_rad = get_roll_deg(), get_pitch_deg(), get_yaw_rad()
    local wn, we, wd, wind_ekf = get_wind_ned(vg, arming:is_armed() and vg > 7.0 and h_home > 10.0)
    local mode = vehicle:get_mode()

    -- v3 自动横风迎风侧移导引
    update_xwind_guidance(now_ms, wn, we, tkf_hdg, mode)

    local un, ue = math.cos(yaw_rad), math.sin(yaw_rad)
    local trk_deg = wrap_360(math.deg(yaw_rad))
    if vg > 1.0 then
        un, ue = vn / vg, ve / vg
        trk_deg = wrap_360(math.deg(math.atan(ve, vn)))
    end

    local imp_n, imp_e, t_fall = predict_ballistic(h_drop, vn, ve, vd, wn, we, wd, yaw_rad)
    local to_tgt = curr_loc:get_distance_NED(tgt_loc)
    local rem_n, rem_e = to_tgt:x() - imp_n, to_tgt:y() - imp_e
    local s_rem  = rem_n * un + rem_e * ue
    local xt_err = rem_n * (-ue) + rem_e * un
    local hdg_err = tkf_hdg and math.abs(wrap_180(trk_deg - tkf_hdg)) or 0.0

    local roll_hyst = (S.state == C.ST_APPR) and 4.0 or 0.0
    local hard_ok, soft_ok, blk = check_interlocks(
        mode, gps:status(0), gps:num_sats(0), h_drop, vg, roll_deg, pitch_deg,
        trk_deg, tkf_hdg, rel_home, imp_n, imp_e, roll_hyst
    )

    local gate_xt = math.max(1.0, P.GATE_XT:get()) + ((S.state == C.ST_APPR) and 1.5 or 0.0)
    local in_xt   = (math.abs(xt_err) <= gate_xt)
    local deb_lim = math.max(1, math.floor(P.SOFT_DEB:get()))

    if S.state == C.ST_WAIT then
        if hard_ok and soft_ok and in_xt and s_rem > 0.3 and s_rem < 95.0 then
            S.appr_ok_cnt = (S.prev_s_rem ~= nil and s_rem < S.prev_s_rem) and (S.appr_ok_cnt + 1) or 0
            if S.appr_ok_cnt >= 3 then
                S.state, S.appr_dec_cnt, S.soft_bad_cnt = C.ST_APPR, 3, 0
                gcs:send_text(C.SEV_INFO, string.format("AIRD: APPR LOCK S=%.1f XT=%.1f SH=%+.1f", s_rem, xt_err, S.shift_r))
            end
        else
            S.appr_ok_cnt = 0
        end
    elseif S.state == C.ST_APPR then
        if (not hard_ok) or (s_rem < -10.0) or (s_rem > 110.0) then
            S.state, S.appr_ok_cnt, S.appr_dec_cnt, S.soft_bad_cnt = C.ST_WAIT, 0, 0, 0
            gcs:send_text(C.SEV_WARN, string.format("AIRD: HARD ABORT Blk=%d S=%.1f", blk, s_rem))
        else
            S.soft_bad_cnt = ((not soft_ok) or (not in_xt)) and (S.soft_bad_cnt + 1) or 0
            if S.soft_bad_cnt >= deb_lim then
                S.state, S.appr_ok_cnt, S.appr_dec_cnt, S.soft_bad_cnt = C.ST_WAIT, 0, 0, 0
                gcs:send_text(C.SEV_WARN, string.format("AIRD: SOFT ABORT Blk=%d XT=%.1f R=%.1f", blk, xt_err, roll_deg))
            else
                if S.prev_s_rem ~= nil and s_rem < S.prev_s_rem then
                    S.appr_dec_cnt = S.appr_dec_cnt + 1
                end
                if s_rem <= 0.0 and S.appr_dec_cnt >= 2 and soft_ok and in_xt then
                    S.state = C.ST_REL
                    S.rel_start_ms = now_ms
                    set_drop_servos(true, 0.0)
                    logger:write("DROP", "Ev,St,Alt,Vg,Srem,XT,HdgE,Wn,We,Sh", "BBffffffff",
                                 1, C.ST_REL, h_drop, vg, s_rem, xt_err, hdg_err, wn, we, S.shift_r)
                    gcs:send_text(C.SEV_CRIT, string.format("AIRD: DROP! H=%.1f V=%.1f XT=%.1f SH=%+.1f",
                                  h_drop, vg, xt_err, S.shift_r))
                end
            end
        end
    end

    S.prev_s_rem = s_rem

    if S.telem_ms == nil or elapsed_ms(now_ms, S.telem_ms) >= 250 then
        S.telem_ms = now_ms
        gcs:send_named_float("DRP_ST",  S.state)
        gcs:send_named_float("DRP_S",   clamp(s_rem, -999.0, 999.0))
        gcs:send_named_float("DRP_XT",  clamp(xt_err, -999.0, 999.0))
        gcs:send_named_float("DRP_H",   h_drop)
        gcs:send_named_float("DRP_BLK", blk)
        gcs:send_named_float("DRP_SH",  S.shift_r)
        if S.state >= C.ST_STANDBY then
            logger:write("DRPT", "St,Alt,Vg,Vd,Srem,XT,Tf,Wn,We,Sh", "Bfffffffff",
                         S.state, h_drop, vg, vd, s_rem, xt_err, t_fall, wn, we, S.shift_r)
        end
    end

    if S.state == C.ST_WAIT and (not (hard_ok and soft_ok)) then
        if S.warn_ms == nil or elapsed_ms(now_ms, S.warn_ms) >= 2000 then
            S.warn_ms = now_ms
            gcs:send_text(C.SEV_INFO, string.format("AIRD: BLK=%d H=%.1f R=%.1f dH=%.1f EKF=%d",
                          blk, h_drop, roll_deg, hdg_err, wind_ekf and 1 or 0))
        end
    end

    return update, C.LOOP_MS
end

set_drop_servos(false, nil)
gcs:send_text(C.SEV_NOTE, "AIRD: v3.0 Adaptive XWind Lua Loaded (50Hz)")
return update, 500
