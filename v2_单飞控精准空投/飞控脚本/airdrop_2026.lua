--[[
================================================================================
  CUADC 2026 无人机定点空投 — ArduPlane 原生 Lua 自主精准空投核心脚本
  文件: ArduPlane_2026/scripts/airdrop_2026.lua
  部署: 拷贝至 CUAV V5 Nano SD 卡 /APM/scripts/airdrop_2026.lua
  适配: ArduPlane 4.5.x / 4.6.x (兼容 ahrs:get_wind/wind_estimate 等新旧绑定)
================================================================================
  核心能力:
  1. 原生直读 EKF3 位置、三维惯性速度(含升降率 Vd)、姿态、融合高度与实时风速
  2. 3-DOF 耦合二次气动阻力 + 风场中点法 RK2 弹道积分 (步长 0.15s, 误差 <5cm)
     + 2kg沙袋+80cm飘带阻尼参数(AIRD_DRAG_K) + 触地滑滚距补偿(AIRD_ROLL_DIST)
  3. 局部 NED 沿程有符号过零触发 (50 Hz / 20 ms), 消除传统标量距离毛刺与滞后
  4. 2026 规则六重硬联锁:
     - AUTO 自主模式联锁 (规则 6.2.3 +200 分奖励)
     - 裁判许可投放授权开关 CH8 (规则 5.4.2 / 7.1.5)
     - 最低空投高度联锁 >= 35m (规则 5.4.1 / 7.1.6 红线 30m +5m 裕度)
     - 起飞同向航向夹角联锁 <= 20deg (规则 5.4.1 / 7.1.7 红线 45deg)
     - 平飞姿态联锁 (|Roll|<=12deg, |Pitch|<=15deg) 与横偏走廊门控
     - 安全区半平面落点禁投保护 (规则 7.4.3 防取消资格) + RTK/3D Fix 新鲜度
  5. 一次性齐投强制保开 3.5s 单次锁存 (防卡弹 7.1.10), 预留 1~4 路错峰扩展 (2027)
  6. CH9 独立应急手动开舱 + CH10 地面一键 RTK 录靶心 + .bin 黑匣子自定义日志
================================================================================
]]

-- ============================================================================
-- 1. 自定义原生参数注册 (表号 76, 前缀 AIRD_, 32 个参数, Mission Planner 原生可调)
-- ============================================================================
local PARAM_TABLE_KEY    = 76
local PARAM_TABLE_PREFIX = "AIRD_"

assert(param:add_table(PARAM_TABLE_KEY, PARAM_TABLE_PREFIX, 32),
       "AIRD: add_table failed (check SCR_HEAP_SIZE)")

local function bind_add_param(name, idx, default_val)
    assert(param:add_param(PARAM_TABLE_KEY, idx, name, default_val),
           string.format("AIRD: add_param failed %s%s", PARAM_TABLE_PREFIX, name))
    return Parameter(PARAM_TABLE_PREFIX .. name)
end

-- 系统与目标源
local P_ENABLE    = bind_add_param("ENABLE",    1,  1)       -- 0=禁用(强制闭锁), 1=启用
local P_TGT_SRC   = bind_add_param("TGT_SRC",   2,  0)       -- 0=航线航点(AIRD_TGT_WP), 1=拆分参数(LAT_D/F,LON_D/F)
local P_TGT_WP    = bind_add_param("TGT_WP",    3,  2)       -- 靶心航点编号 (Mission Planner Plan 中的 WP 索引)
local P_LAT_D     = bind_add_param("LAT_D",     4,  0)       -- 靶心纬度整数度 (如 29)
local P_LAT_F     = bind_add_param("LAT_F",     5,  0)       -- 靶心纬度小数部分*1e7 (0~9999999, 精度 1.1cm)
local P_LON_D     = bind_add_param("LON_D",     6,  0)       -- 靶心经度整数度 (如 106)
local P_LON_F     = bind_add_param("LON_F",     7,  0)       -- 靶心经度小数部分*1e7 (0~9999999, 精度 1.1cm)
local P_TGT_ALT   = bind_add_param("TGT_ALT",   8,  0.0)     -- 靶心相对起飞点(Home)高程差 (m, 靶高为正)

-- 弹道物理模型参数 (2kg 沙袋 + 80cm 飘带 + 触地滑滚)
local P_DRAG_K    = bind_add_param("DRAG_K",    9,  0.0085)  -- 有效阻力参数 k = rho*Cd*A/(2*m) [1/m], 静风实投标定
local P_ROLL_DIST = bind_add_param("ROLL_DIST", 10, 1.2)     -- 沙袋触地后沿速度方向滑滚修正距离 (m, 规则 6.4 以静止点为准)
local P_OPEN_MS   = bind_add_param("OPEN_MS",   11, 120)     -- 舵机命令到沙袋完全离机的机械延迟 (ms, 240fps 实测标定)
local P_ARM_OFF   = bind_add_param("ARM_OFF",   12, 0.0)     -- 载荷质心相对飞控纵向偏心 (m, 向前为正, 向后为负)

-- 2026 规则六重安全联锁门限
local P_MIN_ALT   = bind_add_param("MIN_ALT",   13, 35.0)    -- 最低投放相对高度 (m; 规则红线 30m, 留 5m 高度计差裕度)
local P_MAX_ALT   = bind_add_param("MAX_ALT",   14, 120.0)   -- 最高投放相对高度 (m)
local P_MIN_SPD   = bind_add_param("MIN_SPD",   15, 7.0)     -- 最低投放地速 (m/s, 防止地面或失速误触)
local P_MAX_ROLL  = bind_add_param("MAX_ROLL",  16, 12.0)    -- 最大允许滚转角 |Roll| (deg, 防止转弯扫掠误投)
local P_MAX_PITCH = bind_add_param("MAX_PITCH", 17, 15.0)    -- 最大允许俯仰角 |Pitch| (deg)
local P_GATE_XT   = bind_add_param("GATE_XT",   18, 8.0)     -- 横向侧偏门限 |e_perp| (m; 超出则不投, 复飞重进)
local P_TKF_HDG   = bind_add_param("TKF_HDG",   19, -1.0)    -- 起飞参考航向 (deg 0~360; <0 表示起飞滑跑自动锁存)
local P_MAX_HDG   = bind_add_param("MAX_HDG",   20, 20.0)    -- 最大允许航向偏差 (deg; 规则红线 45deg)
local P_SAFE_SIDE = bind_add_param("SAFE_SIDE", 21, 0)       -- 安全区所在侧: 0=仅用飞控围栏, 1=起飞航向右侧为安全区, -1=左侧
local P_SAFE_BUF  = bind_add_param("SAFE_BUF",  22, 10.0)    -- 预测落点距安全线的最小安全余量 (m)
local P_REQ_AUTO  = bind_add_param("REQ_AUTO",  23, 1)       -- 1=仅允许 AUTO 模式自动投 (拿 +200 分), 0=测试期放行 FBWA/CRUISE

-- 舵机输出与执行控制 (兼容 2026 一次齐投 + 2027 多路错峰扩展)
local P_PWM_CLOSE = bind_add_param("PWM_CLOSE", 24, 1100)    -- 锁闭 PWM (us)
local P_PWM_OPEN  = bind_add_param("PWM_OPEN",  25, 1900)    -- 开舱/释放 PWM (us)
local P_HOLD_MS   = bind_add_param("HOLD_MS",   26, 3500)    -- 释放后强制保持开锁时长 (ms, 严防早关夹弹!)
local P_NUM_CH    = bind_add_param("NUM_CH",    27, 1)       -- 释放舵机路数 (1=2026单路齐投; 2~4=Scripting1~4)
local P_STAG_MS   = bind_add_param("STAG_MS",   28, 0)       -- 多路错峰间隔 (ms; 0=同步齐投, >0=顺序防缠绕)
local P_POST_REL  = bind_add_param("POST_REL",  29, 0)       -- 保开结束后动作: 0=保持打开直至拨回CH8复位(最安全), 1=自动回闭

-- 风场数据源 (按配空速计设计, 兼容无空速计桌面/初期测试)
local P_WIND_SRC  = bind_add_param("WIND_SRC",  30, 1)       -- 1=实时 EKF3 风速估计(需空速计), 0=手输风速/风向
local P_WIND_SPD  = bind_add_param("WIND_SPD",  31, 0.0)     -- 手输风速 (m/s, WIND_SRC=0 或 EKF3 风速无效时使用)
local P_WIND_DIR  = bind_add_param("WIND_DIR",  32, 0.0)     -- 手输来风方向 (deg 气象角: 0=北风吹向南, 90=东风吹向西)

-- ============================================================================
-- 2. 常量与版本兼容封装
-- ============================================================================
local LOOP_PERIOD_MS     = 20           -- 50 Hz 控制循环 (20 ms)
local GRAVITY            = 9.80665      -- m/s^2
local RK2_DT             = 0.15         -- 弹道积分步长 (s), 实测相对 1ms RK4 误差 < 0.05m
local RK2_MAX_STEPS      = 60           -- 最多积分 9.0 s

-- ArduPlane 飞行模式编号
local MODE_MANUAL        = 0
local MODE_FBWA          = 5
local MODE_CRUISE        = 7
local MODE_AUTO          = 10

-- RC 辅助功能编号 (对应 ET16 Pro CH8/CH9/CH10)
local AUX_FN_ARM_DROP    = 300          -- Scripting1: CH8 投放授权开关 (低=锁/复位, 中=就绪, 高=裁判已同意)
local AUX_FN_MANUAL_OPEN = 301          -- Scripting2: CH9 强制应急开舱
local AUX_FN_MARK_TGT    = 302          -- Scripting3: CH10 地面一键录靶心 (仅未解锁有效)

-- SERVOx_FUNCTION 编号 (对应 V5 Nano AUX1~AUX4 -> SERVO9~SERVO12)
local SRV_FN_BASE        = 94           -- 94=Scripting1, 95=Scripting2, 96=Scripting3, 97=Scripting4

-- MAVLink 文本消息级别
local MAV_SEV_CRITICAL   = 2
local MAV_SEV_WARNING    = 4
local MAV_SEV_NOTICE     = 5
local MAV_SEV_INFO       = 6

-- 状态机枚举
local ST_LOCKED          = 0            -- CH8 低位锁定 / 复位
local ST_STANDBY         = 1            -- CH8 中位就绪 (仅解算播报, 不开舱)
local ST_ARMED_WAIT      = 2            -- CH8 高位已获裁判授权, 等待进入有效进近窗
local ST_APPROACH        = 3            -- 已锁定稳定进近, 跟踪沿程距离 s_rem 过零
local ST_RELEASING       = 4            -- 正在执行释放与保开倒计时
local ST_DROPPED         = 5            -- 本架次已投完锁存 (需将 CH8 拨回低位才复位)
local ST_MANUAL_OPEN     = 6            -- CH9 强制应急开舱

-- 状态变量
local state              = ST_LOCKED
local approach_ok_cnt    = 0            -- 连续满足进近条件帧数
local approach_dec_cnt   = 0            -- 连续 s_rem 递减帧数
local prev_s_rem         = nil          -- 上一帧沿程剩余距离 (m)
local release_start_ms   = nil          -- 触发释放时间戳 (uint32_t)
local captured_tkf_hdg   = nil          -- 起飞滑跑自动捕获的起飞航向 (deg)
local mark_hold_start_ms = nil          -- CH10 地面长按录靶心计时
local mark_done_latch    = false        -- 防止 CH10 持续高位反复写入
local last_telem_ms      = nil          -- 上次地面站遥测刷新时间
local last_warn_ms       = nil          -- 上次阻断原因提示时间
local cached_wp_idx      = -1           -- 已缓存航点号
local cached_wp_loc      = nil          -- 缓存的航点 Location
local cached_wp_ms       = nil          -- 上次刷新航点时间戳

-- ============================================================================
-- 3. 工具与兼容层函数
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

-- 兼容 ArduPlane 4.5 / 4.6 AHRS 绑定
local function get_roll_deg()
    local rad = ahrs.get_roll_rad and ahrs:get_roll_rad() or ahrs:get_roll()
    return math.deg(rad)
end

local function get_pitch_deg()
    local rad = ahrs.get_pitch_rad and ahrs:get_pitch_rad() or ahrs:get_pitch()
    return math.deg(rad)
end

local function get_yaw_rad()
    return ahrs.get_yaw_rad and ahrs:get_yaw_rad() or ahrs:get_yaw()
end

local function get_current_location()
    if ahrs.get_location then
        return ahrs:get_location()
    end
    return ahrs:get_position()
end

local function get_wind_ned()
    local use_ekf = (P_WIND_SRC:get() >= 0.5)
    if use_ekf then
        local w = nil
        if ahrs.get_wind then
            w = ahrs:get_wind()
        elseif ahrs.wind_estimate then
            w = ahrs:wind_estimate()
        end
        if w then
            return w:x(), w:y(), w:z(), true
        end
    end
    -- 回退至手动风速参数 (气象角: 来风方向 -> 空气运动方向相反)
    local wspd = math.max(0.0, P_WIND_SPD:get())
    local wdir_rad = math.rad(P_WIND_DIR:get())
    local wn = -wspd * math.cos(wdir_rad)
    local we = -wspd * math.sin(wdir_rad)
    return wn, we, 0.0, false
end

-- 读取 RC 辅助开关档位: 返回 0(低), 1(中), 2(高); 未映射或无效时安全返回 0
local function read_aux_level(aux_fn, fallback_ch)
    if rc.get_aux_cached then
        local lvl = rc:get_aux_cached(aux_fn)
        if lvl ~= nil then
            return lvl
        end
    end
    -- 若用户未设置 RCx_OPTION, 回退读取约定通道 PWM
    local pwm = rc:get_pwm(fallback_ch)
    if not pwm or pwm < 800 or pwm > 2200 then
        return 0
    end
    if pwm > 1700 then
        return 2
    elseif pwm >= 1300 then
        return 1
    end
    return 0
end

-- 统一驱动 1~4 路释放舵机 (支持同步齐投或错峰顺序释放)
local function set_all_drop_servos(open_flag, elapsed_rel_ms)
    local num_ch = math.floor(clamp(P_NUM_CH:get(), 1, 4))
    local pwm_close = math.floor(clamp(P_PWM_CLOSE:get(), 800, 2200))
    local pwm_open  = math.floor(clamp(P_PWM_OPEN:get(),  800, 2200))
    local stag_ms   = math.max(0.0, P_STAG_MS:get())

    for i = 0, num_ch - 1 do
        local target_pwm = pwm_close
        if open_flag then
            if elapsed_rel_ms == nil or stag_ms <= 0.0 or elapsed_rel_ms >= (i * stag_ms) then
                target_pwm = pwm_open
            end
        end
        SRV_Channels:set_output_pwm(SRV_FN_BASE + i, target_pwm)
    end
end

-- ============================================================================
-- 4. 靶心坐标获取 (零浮点截断误差, 1.1 cm 精度)
-- ============================================================================
local function get_target_location(now_ms)
    local src = math.floor(P_TGT_SRC:get())
    if src == 0 then
        -- 方式 0: 从 Mission Planner 上传的航点读取精确 int32 经纬度
        local wp_idx = math.floor(P_TGT_WP:get())
        if wp_idx < 1 then return nil end

        -- 每 1 秒或航点索引变化时刷新一次缓存, 避免 50Hz 频繁查 EEPROM/Flash
        if cached_wp_loc == nil or cached_wp_idx ~= wp_idx or
           (cached_wp_ms ~= nil and elapsed_ms(now_ms, cached_wp_ms) >= 1000) then
            cached_wp_idx = wp_idx
            cached_wp_ms  = now_ms
            cached_wp_loc = nil
            local total = mission:num_commands()
            if total and wp_idx < total then
                local item = mission:get_item(wp_idx)
                if item then
                    local lat_e7 = item:x()
                    local lng_e7 = item:y()
                    if lat_e7 ~= 0 or lng_e7 ~= 0 then
                        local loc = Location()
                        loc:lat(lat_e7)
                        loc:lng(lng_e7)
                        cached_wp_loc = loc
                    end
                end
            end
        end
        return cached_wp_loc
    else
        -- 方式 1: 从拆分原生参数 AIRD_LAT_D/F & AIRD_LON_D/F 组合精确 int32
        local lat_d = math.floor(P_LAT_D:get())
        local lat_f = math.floor(P_LAT_F:get() + 0.5)
        local lon_d = math.floor(P_LON_D:get())
        local lon_f = math.floor(P_LON_F:get() + 0.5)
        if lat_d == 0 and lat_f == 0 and lon_d == 0 and lon_f == 0 then
            return nil
        end
        local lat_sign = (lat_d < 0) and -1 or 1
        local lon_sign = (lon_d < 0) and -1 or 1
        local lat_e7 = lat_sign * (math.abs(lat_d) * 10000000 + math.abs(lat_f))
        local lon_e7 = lon_sign * (math.abs(lon_d) * 10000000 + math.abs(lon_f))
        local loc = Location()
        loc:lat(lat_e7)
        loc:lng(lon_e7)
        return loc
    end
end

-- CH10 地面一键 RTK 采集靶心坐标 (仅未解锁地面态有效, 空中彻底屏蔽)
local function handle_ground_target_capture(now_ms)
    if arming:is_armed() then
        mark_hold_start_ms = nil
        mark_done_latch = false
        return
    end

    local mark_lvl = read_aux_level(AUX_FN_MARK_TGT, 10)
    if mark_lvl == 2 then
        if not mark_done_latch then
            if not mark_hold_start_ms then
                mark_hold_start_ms = now_ms
            elseif elapsed_ms(now_ms, mark_hold_start_ms) >= 1000 then
                local loc = get_current_location()
                local fix = gps:status(0)
                if loc and fix >= gps.GPS_OK_FIX_3D then
                    local lat_e7 = loc:lat()
                    local lon_e7 = loc:lng()
                    local lat_sign = (lat_e7 < 0) and -1 or 1
                    local lon_sign = (lon_e7 < 0) and -1 or 1
                    local lat_abs = math.abs(lat_e7)
                    local lon_abs = math.abs(lon_e7)
                    local lat_d = lat_sign * math.floor(lat_abs / 10000000)
                    local lat_f = lat_abs % 10000000
                    local lon_d = lon_sign * math.floor(lon_abs / 10000000)
                    local lon_f = lon_abs % 10000000

                    P_LAT_D:set_and_save(lat_d)
                    P_LAT_F:set_and_save(lat_f)
                    P_LON_D:set_and_save(lon_d)
                    P_LON_F:set_and_save(lon_f)
                    P_TGT_SRC:set_and_save(1)

                    gcs:send_text(MAV_SEV_NOTICE,
                        string.format("AIRD: TGT SET %.6f,%.6f F=%d",
                        lat_e7 * 1e-7, lon_e7 * 1e-7, fix))
                else
                    gcs:send_text(MAV_SEV_WARNING, "AIRD: TGT MARK FAIL (NO 3D FIX)")
                end
                mark_done_latch = true
            end
        end
    else
        mark_hold_start_ms = nil
        mark_done_latch = false
    end
end

-- ============================================================================
-- 5. 3-DOF 耦合气动阻力 + 风场 RK2 弹道预测 (含机械延迟与着地滑滚补偿)
--    输入: h_drop(相对靶面高度m), vn/ve/vd(NED速度m/s), wn/we/wd(NED风速m/s), yaw_rad
--    返回: imp_n, imp_e (相对当前飞机位置的预计静止点NED偏移m), t_fall(下落时间s)
-- ============================================================================
local function predict_ballistic_resting_point(h_drop, vn, ve, vd, wn, we, wd, yaw_rad)
    local k_drag    = math.max(0.0, P_DRAG_K:get())
    local roll_dist = math.max(0.0, P_ROLL_DIST:get())
    local open_s    = math.max(0.0, P_OPEN_MS:get()) * 0.001
    local num_ch    = math.floor(clamp(P_NUM_CH:get(), 1, 4))
    local stag_s    = math.max(0.0, P_STAG_MS:get()) * 0.001
    local arm_off   = P_ARM_OFF:get()

    -- 总前置时间: 机械释放延迟 + 半个控制周期(10ms) + 多路错峰中点偏移
    local t_lead = open_s + (LOOP_PERIOD_MS * 0.0005) + 0.5 * (num_ch - 1) * stag_s

    -- 脱机瞬间相对当前飞控位置的初始偏移 (NED)
    local pn = arm_off * math.cos(yaw_rad) + vn * t_lead
    local pe = arm_off * math.sin(yaw_rad) + ve * t_lead
    local pz = -(h_drop - vd * t_lead)  -- Down 为正, 地面为 pz = 0

    if pz >= 0.0 then
        return pn, pe, 0.0
    end

    local vx, vy, vz = vn, ve, vd
    local t_fall = 0.0

    local function accel(cx, cy, cz)
        local rvx = cx - wn
        local rvy = cy - we
        local rvz = cz - wd
        local rv  = math.sqrt(rvx * rvx + rvy * rvy + rvz * rvz)
        local f   = k_drag * rv
        return -f * rvx, -f * rvy, GRAVITY - f * rvz
    end

    for _ = 1, RK2_MAX_STEPS do
        local ax1, ay1, az1 = accel(vx, vy, vz)
        local vmx = vx + 0.5 * RK2_DT * ax1
        local vmy = vy + 0.5 * RK2_DT * ay1
        local vmz = vz + 0.5 * RK2_DT * az1
        local ax2, ay2, az2 = accel(vmx, vmy, vmz)

        local pn_next = pn + RK2_DT * vmx
        local pe_next = pe + RK2_DT * vmy
        local pz_next = pz + RK2_DT * vmz

        if pz_next >= 0.0 then
            -- 末步过零精确插值 (求解 pz + vz*ds + 0.5*az2*ds^2 = 0)
            local ds = RK2_DT
            if math.abs(az2) > 1e-4 then
                local disc = vz * vz - 2.0 * az2 * pz
                if disc >= 0.0 then
                    ds = (-vz + math.sqrt(disc)) / az2
                end
            elseif (pz_next - pz) > 1e-5 then
                ds = RK2_DT * (-pz / (pz_next - pz))
            end
            ds = clamp(ds, 0.0, RK2_DT)

            local imp_n = pn + vx * ds + 0.5 * ax2 * ds * ds
            local imp_e = pe + vy * ds + 0.5 * ay2 * ds * ds
            local ivn   = vx + ax2 * ds
            local ive   = vy + ay2 * ds
            local ivh   = math.sqrt(ivn * ivn + ive * ive)

            -- 规则 6.4 沙袋触地后滑滚至静止点的修正
            if roll_dist > 0.0 and ivh > 0.5 then
                imp_n = imp_n + roll_dist * (ivn / ivh)
                imp_e = imp_e + roll_dist * (ive / ivh)
            end
            return imp_n, imp_e, t_fall + ds
        end

        pn = pn_next
        pe = pe_next
        pz = pz_next
        vx = vx + RK2_DT * ax2
        vy = vy + RK2_DT * ay2
        vz = vz + RK2_DT * az2
        t_fall = t_fall + RK2_DT
    end

    return pn, pe, t_fall
end

-- ============================================================================
-- 6. 2026 规则六重安全联锁检查 (返回 ok, block_mask)
--    bit0(1)=未解锁/模式不符  bit1(2)=GPS/AHRS不健康  bit2(4)=高度超界
--    bit3(8)=速度/姿态超界   bit4(16)=起飞航向夹角超限 bit5(32)=预测落点越安全线
-- ============================================================================
local function check_interlocks(mode, gps_fix, sats, h_drop, vg, roll_deg, pitch_deg,
                                trk_deg, tkf_hdg, rel_home, imp_n, imp_e)
    local mask = 0

    -- 1) 解锁与飞行模式联锁 (规则 6.2.3)
    if not arming:is_armed() then
        mask = mask | 1
    else
        local req_auto = (P_REQ_AUTO:get() >= 0.5)
        if req_auto then
            if mode ~= MODE_AUTO then mask = mask | 1 end
        else
            if mode ~= MODE_AUTO and mode ~= MODE_FBWA and mode ~= MODE_CRUISE then
                mask = mask | 1
            end
        end
    end

    -- 2) AHRS 与 GNSS 定位健康联锁
    if (not ahrs:healthy()) or (gps_fix < gps.GPS_OK_FIX_3D) or (sats < 6) then
        mask = mask | 2
    end

    -- 3) 相对高度门限 (规则 5.4.1 >30m, 默认 >=35m)
    if h_drop < P_MIN_ALT:get() or h_drop > P_MAX_ALT:get() then
        mask = mask | 4
    end

    -- 4) 地速与平飞姿态门限
    if vg < P_MIN_SPD:get() or
       math.abs(roll_deg) > P_MAX_ROLL:get() or
       math.abs(pitch_deg) > P_MAX_PITCH:get() then
        mask = mask | 8
    end

    -- 5) 起飞同向航向夹角门限 (规则 5.4.1 <=45deg, 默认 <=20deg)
    if tkf_hdg ~= nil then
        local hdg_err = math.abs(wrap_180(trk_deg - tkf_hdg))
        if hdg_err > P_MAX_HDG:get() then
            mask = mask | 16
        end
    end

    -- 6) 安全区半平面落点禁投保护 (规则 7.4.3 防取消资格)
    local safe_side = math.floor(P_SAFE_SIDE:get())
    if safe_side ~= 0 and tkf_hdg ~= nil and rel_home ~= nil then
        local tkf_rad = math.rad(tkf_hdg)
        -- 预测静止点相对 Home 的 NED 坐标
        local pred_n = rel_home:x() + imp_n
        local pred_e = rel_home:y() + imp_e
        -- 起飞航向右侧单位矢量 (-sin, cos)
        local lat_right = pred_n * (-math.sin(tkf_rad)) + pred_e * math.cos(tkf_rad)
        local buf = math.max(0.0, P_SAFE_BUF:get())
        if safe_side > 0 and lat_right > -buf then
            -- 右侧是安全区: 要求落点在左侧 >= buf
            mask = mask | 32
        elseif safe_side < 0 and lat_right < buf then
            -- 左侧是安全区: 要求落点在右侧 >= buf
            mask = mask | 32
        end
    end

    return (mask == 0), mask
end

-- ============================================================================
-- 7. 主控制循环 (50 Hz / 20 ms)
-- ============================================================================
local function update()
    local now_ms = millis()

    -- A. 总开关禁用: 强制关舱
    if P_ENABLE:get() < 0.5 then
        state = ST_LOCKED
        set_all_drop_servos(false, nil)
        return update, 200
    end

    -- B. 地面未解锁一键录靶心 (CH10)
    handle_ground_target_capture(now_ms)

    -- C. 读取 CH8 (投放授权) 与 CH9 (应急手动开舱)
    local rc_valid = (not rc.has_valid_input) or rc:has_valid_input()
    local arm_lvl  = read_aux_level(AUX_FN_ARM_DROP, 8)
    local man_lvl  = rc_valid and read_aux_level(AUX_FN_MANUAL_OPEN, 9) or 0

    -- 最高优先级: CH9 应急手动强开 (与飞行模式完全解耦, 仅在 RC 链路有效时响应!)
    if man_lvl == 2 then
        if state ~= ST_MANUAL_OPEN then
            gcs:send_text(MAV_SEV_WARNING, "AIRD: MANUAL OVERRIDE OPEN (CH9)")
            logger:write("DROP", "Ev,St,Alt,Vg,Srem,XT,HdgE,Wn,We,Blk", "BBffffffff",
                         2, ST_MANUAL_OPEN, 0, 0, 0, 0, 0, 0, 0, 0)
        end
        state = ST_MANUAL_OPEN
        set_all_drop_servos(true, nil)
        return update, LOOP_PERIOD_MS
    elseif state == ST_MANUAL_OPEN then
        -- 退出强制开舱后回到锁定态
        state = ST_LOCKED
        set_all_drop_servos(false, nil)
    end

    -- D. 正在释放保开期 (一旦触发, 强制持续开锁 HOLD_MS 防止夹弹, 不受出圈/模式影响)
    if state == ST_RELEASING then
        local el = elapsed_ms(now_ms, release_start_ms)
        local hold_ms = math.max(1000.0, P_HOLD_MS:get())
        set_all_drop_servos(true, el)
        if el >= hold_ms then
            state = ST_DROPPED
            if P_POST_REL:get() >= 0.5 then
                set_all_drop_servos(false, nil)
                gcs:send_text(MAV_SEV_INFO, "AIRD: HOLD DONE, CLOSED (LATCHED)")
            else
                gcs:send_text(MAV_SEV_INFO, "AIRD: HOLD DONE, STAY OPEN (CH8=LO RST)")
            end
        end
        return update, LOOP_PERIOD_MS
    end

    -- E. 本架次已投完锁存态: 直到飞手把 CH8 拨回低位才允许复位关舱
    if state == ST_DROPPED then
        if arm_lvl == 0 then
            state = ST_LOCKED
            approach_ok_cnt = 0
            approach_dec_cnt = 0
            prev_s_rem = nil
            set_all_drop_servos(false, nil)
            gcs:send_text(MAV_SEV_INFO, "AIRD: RESET -> LOCKED & CLOSED")
        else
            if P_POST_REL:get() >= 0.5 then
                set_all_drop_servos(false, nil)
            else
                set_all_drop_servos(true, nil)
            end
        end
        return update, LOOP_PERIOD_MS
    end

    -- 非释放/锁存态: 默认保持舱门锁闭
    set_all_drop_servos(false, nil)

    -- CH8 低位: 安全锁定并清空进近状态
    if arm_lvl == 0 then
        state = ST_LOCKED
        approach_ok_cnt = 0
        approach_dec_cnt = 0
        prev_s_rem = nil
    elseif arm_lvl == 1 then
        state = ST_STANDBY
        approach_ok_cnt = 0
        approach_dec_cnt = 0
        prev_s_rem = nil
    else
        if state < ST_ARMED_WAIT then
            state = ST_ARMED_WAIT
            approach_ok_cnt = 0
            approach_dec_cnt = 0
            prev_s_rem = nil
            gcs:send_text(MAV_SEV_NOTICE, "AIRD: ARMED (CH8=HI), WAIT APPROACH")
        end
    end

    -- F. 获取飞控融合状态
    local curr_loc = get_current_location()
    local vel_ned  = ahrs:get_velocity_NED()
    local rel_home = ahrs:get_relative_position_NED_home()
    local tgt_loc  = get_target_location(now_ms)

    -- 自动锁存起飞航向 (当 AIRD_TKF_HDG < 0 时, 解锁且地速首次 >6m/s 捕获; 落地停机重置)
    if not arming:is_armed() then
        captured_tkf_hdg = nil
    end
    local tkf_hdg = nil
    if P_TKF_HDG:get() >= 0.0 then
        tkf_hdg = wrap_360(P_TKF_HDG:get())
    else
        if vel_ned and arming:is_armed() and captured_tkf_hdg == nil then
            local vg_now = math.sqrt(vel_ned:x() * vel_ned:x() + vel_ned:y() * vel_ned:y())
            if vg_now > 6.0 then
                captured_tkf_hdg = wrap_360(math.deg(math.atan(vel_ned:y(), vel_ned:x())))
                gcs:send_text(MAV_SEV_INFO,
                    string.format("AIRD: TKF HDG %.1f deg", captured_tkf_hdg))
            end
        end
        tkf_hdg = captured_tkf_hdg
    end

    -- 若基础导航状态或目标未就绪, 安全退出本周期
    if (not curr_loc) or (not vel_ned) or (not rel_home) or (not tgt_loc) then
        approach_ok_cnt = 0
        approach_dec_cnt = 0
        prev_s_rem = nil
        if last_telem_ms == nil or elapsed_ms(now_ms, last_telem_ms) >= 1000 then
            last_telem_ms = now_ms
            gcs:send_named_float("DRP_ST", state)
            if not tgt_loc and state >= ST_STANDBY then
                gcs:send_text(MAV_SEV_WARNING, "AIRD: NO TARGET (SET WP OR LAT/LON)")
            end
        end
        return update, LOOP_PERIOD_MS
    end

    -- 提取运动学量
    local vn, ve, vd = vel_ned:x(), vel_ned:y(), vel_ned:z()
    local vg = math.sqrt(vn * vn + ve * ve)
    local h_home = -rel_home:z()
    local h_drop = h_home - P_TGT_ALT:get()
    local roll_deg  = get_roll_deg()
    local pitch_deg = get_pitch_deg()
    local yaw_rad   = get_yaw_rad()
    local wn, we, wd, wind_ekf = get_wind_ned()
    local mode      = vehicle:get_mode()
    local gps_fix   = gps:status(0)
    local sats      = gps:num_sats(0)

    local trk_deg = wrap_360(math.deg(yaw_rad))
    local un, ue  = math.cos(yaw_rad), math.sin(yaw_rad)
    if vg > 1.0 then
        un = vn / vg
        ue = ve / vg
        trk_deg = wrap_360(math.deg(math.atan(ve, vn)))
    end

    -- G. 执行 3-DOF RK2 弹道预测
    local imp_n, imp_e, t_fall = predict_ballistic_resting_point(
        h_drop, vn, ve, vd, wn, we, wd, yaw_rad
    )

    -- 飞机到靶心精确 WGS-84 NED 矢量
    local to_tgt = curr_loc:get_distance_NED(tgt_loc)
    local rem_n = to_tgt:x() - imp_n
    local rem_e = to_tgt:y() - imp_e

    -- 投影至航迹方向: s_rem > 0 表示尚未到投弹点, s_rem <= 0 表示到达/越过投弹点
    local s_rem  = rem_n * un + rem_e * ue
    local xt_err = rem_n * (-ue) + rem_e * un
    local hdg_err = tkf_hdg and math.abs(wrap_180(trk_deg - tkf_hdg)) or 0.0

    -- H. 六重规则联锁检查
    local interlock_ok, blk_mask = check_interlocks(
        mode, gps_fix, sats, h_drop, vg, roll_deg, pitch_deg,
        trk_deg, tkf_hdg, rel_home, imp_n, imp_e
    )

    local gate_xt = math.max(1.0, P_GATE_XT:get())
    local in_xt_gate = (math.abs(xt_err) <= gate_xt)

    -- I. 过零触发状态机 (仅在 CH8 高位授权限下执行)
    if state == ST_ARMED_WAIT then
        if interlock_ok and in_xt_gate and s_rem > 1.5 and s_rem < 80.0 then
            if prev_s_rem ~= nil and s_rem < prev_s_rem then
                approach_ok_cnt = approach_ok_cnt + 1
            else
                approach_ok_cnt = 0
            end
            if approach_ok_cnt >= 3 then
                state = ST_APPROACH
                approach_dec_cnt = 3
                gcs:send_text(MAV_SEV_INFO,
                    string.format("AIRD: APPR LOCK S=%.1f XT=%.1f H=%.1f", s_rem, xt_err, h_drop))
            end
        else
            approach_ok_cnt = 0
        end

    elseif state == ST_APPROACH then
        -- 若联锁破坏或严重偏出走廊或已大幅过靶(>10m), 退出进近等待复飞
        if (not interlock_ok) or (not in_xt_gate) or (s_rem < -10.0) or (s_rem > 100.0) then
            state = ST_ARMED_WAIT
            approach_ok_cnt = 0
            approach_dec_cnt = 0
            gcs:send_text(MAV_SEV_WARNING,
                string.format("AIRD: ABORT Blk=%d XT=%.1f S=%.1f",
                blk_mask, xt_err, s_rem))
        else
            if prev_s_rem ~= nil and s_rem < prev_s_rem then
                approach_dec_cnt = approach_dec_cnt + 1
            end
            -- 过零触发: 当剩余沿程距离 <= 0 (且此前已确认稳定逼近) 立即开舱!
            if s_rem <= 0.0 and approach_dec_cnt >= 2 then
                state = ST_RELEASING
                release_start_ms = now_ms
                set_all_drop_servos(true, 0.0)

                -- 写入高精度 DataFlash 黑匣子事件日志 (Ev=1 表示自动精准投放)
                logger:write("DROP", "Ev,St,Alt,Vg,Srem,XT,HdgE,Wn,We,Blk", "BBffffffff",
                             1, ST_RELEASING, h_drop, vg, s_rem, xt_err, hdg_err, wn, we, 0)

                gcs:send_text(MAV_SEV_CRITICAL,
                    string.format("AIRD: DROP! H=%.1f V=%.1f XT=%.1f W=%.1f",
                    h_drop, vg, xt_err, math.sqrt(wn * wn + we * we)))
            end
        end
    end

    prev_s_rem = s_rem

    -- J. 4 Hz 地面站遥测与周期日志 (Mission Planner Quick Tab 直接可视化)
    if last_telem_ms == nil or elapsed_ms(now_ms, last_telem_ms) >= 250 then
        last_telem_ms = now_ms
        gcs:send_named_float("DRP_ST",  state)
        gcs:send_named_float("DRP_S",   clamp(s_rem, -999.0, 999.0))
        gcs:send_named_float("DRP_XT",  clamp(xt_err, -999.0, 999.0))
        gcs:send_named_float("DRP_H",   h_drop)
        gcs:send_named_float("DRP_BLK", blk_mask)
        gcs:send_named_float("DRP_WND", math.sqrt(wn * wn + we * we))

        -- 在就绪/进近/投放态高频记录黑匣子数据, 供赛后弹道反演与设计报告绘图
        if state >= ST_STANDBY then
            logger:write("DRPT", "St,Alt,Vg,Vd,Srem,XT,Tf,Wn,We,Blk", "BffffffffB",
                         state, h_drop, vg, vd, s_rem, xt_err, t_fall, wn, we, blk_mask)
        end
    end

    -- 处于授权状态但被联锁阻断时, 每 2 秒向地面站播报一次原因码
    if state == ST_ARMED_WAIT and (not interlock_ok) then
        if last_warn_ms == nil or elapsed_ms(now_ms, last_warn_ms) >= 2000 then
            last_warn_ms = now_ms
            gcs:send_text(MAV_SEV_INFO,
                string.format("AIRD: BLK=%d H=%.1f R=%.1f dH=%.1f EKF=%d",
                blk_mask, h_drop, roll_deg, hdg_err, wind_ekf and 1 or 0))
        end
    end

    return update, LOOP_PERIOD_MS
end

-- 启动初始化: 强制锁闭舱门并上报加载状态
set_all_drop_servos(false, nil)
gcs:send_text(MAV_SEV_NOTICE, "AIRD: CUADC2026 Lua Loaded (50Hz RK2)")
return update, 500
