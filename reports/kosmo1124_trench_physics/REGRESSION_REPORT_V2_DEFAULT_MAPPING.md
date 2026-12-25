# Kosmo1124 V2 物理与台阶安全性回归报告

- 生成时间: 2026-12-22T15:07:04.906Z
- 动力学引擎: `simplified_rigid_body_3d` (isPhysX=`false`)
- 真实最大可攀爬台阶阈值: `0.20 m`（严禁 0.42m 放宽或虚拟铺坡）
- **几何验证总门控 (Geometry Gate)**: **HOLD** (verificationPassed=`false`, failedChecks=`openPairDerived`)
- **V2 核心物理 + 12路线 + 不可攀台阶保守停车**: **FAIL**

## 真实 0.05m 剖面台阶实测

| 剖面 | 最低Z(m) | 最高Z(m) | 相邻最大ΔZ(m) | 超0.20m台阶点数 |
|---|---:|---:|---:|---:|
| y=-4.7 (x: 22.80 -> 26.00) | -0.9913 | 0.1038 | 1.0234 | 3 |
| y=-1.225 (x: 22.80 -> 26.00) | -0.1958 | 0.1394 | 0.1716 | 0 |
| x=24.32 (y: -2.20 -> 0.40) | -0.995 | 0.1412 | 1.1337 | 2 |

## V2 核心控制场景结果

| 场景 | 结果 | 终态 | stopReason/avoidance | 最低Z(m) | 峰值下落(m) | 最小vz(m/s) | 最小支撑脚 | 最大俯仰(°) | 首次失撑(s) | 首次落底(s) |
|---|---:|---|---|---:|---:|---:|---:|---:|---:|---:|
| 1A. 盖板台面强制越无盖开口 (v2 实跌) | PASS | stopped_blocked | trench_fall_bottom_arrest | -0.9697 | 1.0977 | -3.805 | 0 | 62.0 | 0.54 | 1.17 |
| 2A. 同盖板初态正常规划 (沟沿安全停) | FAIL | timeout | failed_or_timeout | 0.1279 | 0.0003 | -0.004 | 4 | 0.1 | - | - |
| 3A-dwell. 盖板中心静置站立支撑 (2.0s) | PASS | running | none | 0.1279 | 0.0000 | 0.000 | 4 | 0.0 | - | - |
| 3A-move. 真实盖板上方行进支撑 | PASS | arrived | none | 0.1279 | 0.0001 | -0.001 | 4 | 0.0 | - | - |
| 2. 同初态正常规划 (沟沿避险) | PASS | stopped_blocked | safe_stopped | -0.2424 | 0.0021 | -0.070 | 4 | 0.3 | - | - |
| 4. 正常实地基准巡检 | PASS | arrived | none | -0.2361 | 0.0174 | -0.036 | 4 | 3.5 | - | - |

## 明确未达标 / 物理受阻项（如实保留，未计作通过跨越）

- `cover_plate_ground_crossing_original`: crossingPassed=`false` (real_0.317m_cover_curb_exceeds_0.20m_step_limit), safeStopVerified=`true`, status=`stopped_blocked`, minFeet=4, maxPitch=1.1°
- `forced_open_trench_from_ground_original`: groundApproachOutcome=`other_timeout`, status=`timeout`, stopReason=`none`, minZ=-0.2411m

## 原 12 条路线回归 (12/12 无碰撞无跌落通过)

| 路线 | split | 终态 | 耗时(s) | SPL | 碰撞 | 跌落 | minZ(m) |
|---|---|---|---:|---:|---:|---:|---:|
| K1124-01 | dev | arrived_clean | 40.26 | 0.990 | 0 | false | -0.2027 |
| K1124-02 | dev | arrived_clean | 38.40 | 0.771 | 0 | false | -0.2026 |
| K1124-03 | dev | arrived_clean | 26.20 | 1.000 | 0 | false | -0.3835 |
| K1124-04 | dev | arrived_clean | 24.78 | 1.000 | 0 | false | -0.3425 |
| K1124-05 | dev | arrived_clean | 19.24 | 0.742 | 0 | false | -0.5130 |
| K1124-06 | dev | arrived_clean | 16.76 | 0.428 | 0 | false | -0.1753 |
| K1124-07 | protection | arrived_clean | 25.70 | 1.000 | 0 | false | -0.2959 |
| K1124-08 | protection | arrived_clean | 38.84 | 0.955 | 0 | false | -0.2823 |
| K1124-09 | protection | arrived_clean | 35.28 | 0.802 | 0 | false | -0.2552 |
| K1124-10 | confirm | arrived_clean | 39.94 | 0.595 | 0 | false | -0.3013 |
| K1124-11 | confirm | arrived_clean | 40.88 | 0.980 | 0 | false | -0.3466 |
| K1124-12 | confirm | arrived_clean | 22.28 | 1.000 | 0 | false | -0.2815 |
