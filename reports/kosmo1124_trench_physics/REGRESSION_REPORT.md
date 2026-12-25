# Kosmo1124 电缆沟物理与 12 条原路线回归报告

- 生成时间: 2026-12-22T14:55:33.882Z
- 动力学求解器: `simplified_rigid_body_3d` (isPhysX=`false`) — 200 Hz semi-implicit Euler multi-foot rigid-body gravity, tipping & 3D wall/floor contact solver (simplified dynamics, NOT NVIDIA PhysX / Isaac Sim)
- **几何验证总门控 (Geometry Gate)**: **HOLD** (verificationPassed=`false`, failedChecks=`openPairDerived`)
- **独立物理 + 12路线诊断**: **FAIL**

## 4组控制场景对照结果

| 场景 | 结果 | 终态 | avoidance/stopReason | 最低Z(m) | 峰值下落(m) | 最小vz(m/s) | 最小支撑脚 | 首次失撑(s) | 首次落底(s) | 首次碰壁(s) |
|---|---:|---|---|---:|---:|---:|---:|---:|---:|---:|
| 1. 强制越过无盖开放沟口 | PASS | stopped_blocked | trench_fall_bottom_arrest | -0.9370 | 1.2366 | -4.369 | 0 | 0.01 | 2.275 | - |
| 2. 同初态正常规划 (沟沿避险) | FAIL | timeout | failed | -0.2556 | 0.5993 | -1.472 | 0 | 0.01 | - | - |
| 3. 跨真实现场盖板支撑通过 | FAIL | arrived | none | -0.1774 | 0.5343 | -1.472 | 0 | 0.76 | - | - |
| 4. 正常实地基准巡检 | PASS | arrived | none | -0.2016 | 0.0009 | 0.000 | 4 | - | - | - |

## 原 12 条路线回归 (12/12 无碰撞无跌落通过)

| 路线 | split | 终态 | 耗时(s) | SPL | 碰撞 | 跌落 | minZ(m) |
|---|---|---|---:|---:|---:|---:|---:|
| K1124-01 | dev | arrived_clean | 40.40 | 0.989 | 0 | false | -0.1748 |
| K1124-02 | dev | arrived_clean | 38.70 | 0.771 | 0 | false | -0.1669 |
| K1124-03 | dev | arrived_clean | 27.18 | 1.000 | 0 | false | -0.3474 |
| K1124-04 | dev | arrived_clean | 25.52 | 1.000 | 0 | false | -0.3041 |
| K1124-05 | dev | arrived_clean | 19.72 | 0.741 | 0 | false | -0.4787 |
| K1124-06 | dev | arrived_clean | 16.88 | 0.427 | 0 | false | -0.1532 |
| K1124-07 | protection | arrived_clean | 25.76 | 1.000 | 0 | false | -0.2498 |
| K1124-08 | protection | arrived_clean | 39.44 | 0.954 | 0 | false | -0.2335 |
| K1124-09 | protection | arrived_clean | 35.50 | 0.802 | 0 | false | -0.2191 |
| K1124-10 | confirm | arrived_clean | 40.22 | 0.595 | 0 | false | -0.2734 |
| K1124-11 | confirm | arrived_clean | 41.08 | 0.979 | 0 | false | -0.3101 |
| K1124-12 | confirm | arrived_clean | 22.64 | 1.000 | 0 | false | -0.2460 |
