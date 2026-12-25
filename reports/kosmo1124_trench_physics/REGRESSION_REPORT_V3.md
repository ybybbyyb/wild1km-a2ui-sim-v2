# Kosmo1124 V3 终态安全停机与电缆沟物理回归报告

- 生成时间: 2026-12-22T15:19:38.172Z
- 动力学引擎: `simplified_rigid_body_3d` (isPhysX=`false`)
- 真实最大可攀爬台阶阈值: `0.20 m`
- **几何验证总门控 (Geometry Gate)**: **HOLD** (verificationPassed=`false`, failedChecks=`openPairDerived`)
- **V3 核心物理 + Deck稳停 + 12路线回归**: **PASS**

## V3 核心控制场景结果

| 场景 | mapping | 结果 | 终态 | stop/avoidance | 耗时(s) | 最低Z(m) | 峰值下落(m) | 最小支撑脚 | 最大俯仰(°) |
|---|---|---:|---|---|---:|---:|---:|---:|---:|
| 1A. 盖板台面强制越无盖开口 (实跌落底) | 3dgs_physics | PASS | stopped_blocked | trench_fall_bottom_arrest | 1.84 | -0.9697 | 1.0977 | 0 | 62.0 |
| 2A. 同盖板初态正常规划 (3dgs_physics 沟沿稳停) | 3dgs_physics | PASS | stopped_blocked | safe_stopped | 1.02 | 0.1279 | 0.0000 | 4 | 0.0 |
| 2A-cm. 同盖板初态正常规划 (coremem_dual 沟沿稳停) | coremem_dual | PASS | stopped_blocked | safe_stopped | 1.02 | 0.1279 | 0.0000 | 4 | 0.0 |
| 3A-dwell. 盖板中心静置站立支撑 (2.0s) | 3dgs_physics | PASS | running | none | 2.00 | 0.1279 | 0.0000 | 4 | 0.0 |
| 3A-move. 真实盖板上方行进支撑 | 3dgs_physics | PASS | arrived | none | 0.14 | 0.1279 | 0.0001 | 4 | 0.0 |
| 2. 同初态正常规划 (沟沿避险) | 3dgs_physics | PASS | stopped_blocked | safe_stopped | 0.84 | -0.2430 | 0.0027 | 4 | 2.3 |
| 4. 正常实地基准巡检 | 3dgs_physics | PASS | arrived | none | 2.88 | -0.2361 | 0.0174 | 4 | 3.5 |

## 明确未达标 / 物理受阻项（如实保留，未计作通过跨越）

- `cover_plate_ground_crossing_original`: crossingPassed=`false` (real_0.317m_cover_curb_exceeds_0.20m_step_limit), safeStopVerified=`true`, status=`stopped_blocked`
- `forced_open_trench_from_ground_original`: groundApproachOutcome=`other_timeout`, status=`timeout`, stopReason=`none`

## 原 12 条路线回归 (12/12 无碰撞无跌落通过)
