# ==============================================================================
# CUADC 2026 无人机定点空投 — ArduPlane 官方稳定版 SITL 仿真对比容器
# 包含: 官方 ArduPlane 4.7.x Linux SITL + Lua VM + pymavlink + matplotlib + 中文字体
# ==============================================================================
FROM python:3.11-slim

ENV DEBIAN_FRONTEND=noninteractive \
    PYTHONUNBUFFERED=1 \
    MPLCONFIGDIR=/tmp/matplotlib

# 安装基础依赖与中文字体 (避免图表中文乱码)
RUN apt-get update && apt-get install -y --no-install-recommends \
    curl \
    ca-certificates \
    fonts-wqy-zenhei \
    fontconfig \
    && fc-cache -fv \
    && rm -rf /var/lib/apt/lists/*

# 下载 ArduPilot 官方预编译稳定版 ArduPlane Linux SITL 二进制与标准 plane.parm 模型参数
RUN mkdir -p /opt/ardupilot /sim/work /sim/results \
    && curl -fSL --retry 3 "https://firmware.ardupilot.org/Plane/stable/SITL_x86_64_linux_gnu/arduplane" \
       -o /usr/local/bin/arduplane \
    && chmod +x /usr/local/bin/arduplane \
    && curl -fSL --retry 3 "https://raw.githubusercontent.com/ArduPilot/ardupilot/master/Tools/autotest/models/plane.parm" \
       -o /opt/ardupilot/plane.parm \
    && /usr/local/bin/arduplane --help >/dev/null 2>&1 || true

# 安装 Python 仿真控制与可视化库 (优先清华源加速)
RUN pip install --no-cache-dir -i https://pypi.tuna.tsinghua.edu.cn/simple \
    pymavlink numpy matplotlib \
    || pip install --no-cache-dir pymavlink numpy matplotlib

WORKDIR /sim

COPY legacy_stc32g.py /sim/legacy_stc32g.py
COPY run_comparison.py /sim/run_comparison.py
COPY plot_report.py /sim/plot_report.py

CMD ["python", "/sim/run_comparison.py"]
