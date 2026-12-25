# Kosmo1124 (visual=solid) 电缆沟物理候选集成与本地执行清单

> **严格边界声明**：本候选仅生成在独立工作区 `A2UI-Solid-trench-candidate` 内，不改动正式 `5294` 服务、`solid.glb`、`mesh.glb`、`grid.bin`、`walk.bin`、`trajectory.json`、`obstacles.json`、`serve.py`、`index.html`、`src/App.tsx`、`src/sim/solidWalk.ts`。本轮未在工具内调用 Bash，请按本清单在本地依次执行验证与启动独立预览。

---

## 一、已落盘真实几何与门槛状态（保留 HOLD，不掩盖未通过项）

依据本地已运行的 `reports/kosmo1124_trench_physics/trench_geometry_extract.json` 与 `public/assets/indoor-scans/indoor_kosmo1124/trench_candidate/support_patch.json`：

- **几何提取门控（Geometry Gate）**：`verificationPassed = false`（状态：**HOLD**）
  - 唯一未通过项：`checks.openPairDerived = false`（严格 `0.34 m` BFS 检查在当前派生起终点间未找到安全绕行路径）。
  - 其余几何核查项已通过：
    - `solid.glb` 无盖开放格遮挡：`58` 遮挡格 → 开窗后 `0`（仅对 `68` 个跨越开放区的三角形做了多边形差集开窗，输出至 `public/assets/indoor-scans/indoor_kosmo1124/solid_trench_candidate.glb`；其余 `1,864,179` 个三角形中的周围地面保留原样）。
    - 沟深实测：`wallCopingMedianZ = 0.1041 m`，`trenchBottomMedianZ = -0.9329 m`，实际沟深 `1.0371 m`；`coverTopMedianZ = 0.1394 m`；`groundRefZ = -0.176 m`。
    - 支撑分类统计：`OPEN_TRENCH = 2,684`、`COVER_PLATE = 672`、`TRENCH_WALL = 1,312`、`SOLID_GROUND = 38,917`、`OBSTACLE_HIGH = 482`、`UNKNOWN = 2,637`（缺测始终为 `UNKNOWN`，不作自由空间）。
    - 原 12 条 `indoor_kosmo1124` 路线与无盖沟最小净距：`1.2353 m`（`K1124-02`）。
- **独立物理/回归诊断定位**：`trenchPhysics` 仍可在 `allowGeometryHold: true` 下加载做**独立落体/支撑对照诊断**，但报告与预览均明显区分 **Geometry Gate = HOLD** 与 **独立物理通过与否**，严禁因局部物理诊断通过而改写 `verificationPassed`。

---

## 二、物理求解器范围声明（非 PhysX）

- **动力学引擎标识**：`simplified_rigid_body_3d`（`isPhysX = false`）
- **模型说明**：`200 Hz`（`dt = 0.005 s` 子步）半隐式欧拉多脚（4脚布局：`FL / FR / RL / RR`）刚体垂向重力积分（`g = 9.81 m/s^2`）、支撑凸包质心稳定判据、倾覆力矩（roll/pitch 响应）、3D 沟壁线段碰撞及 0.05 m 阶梯/沟底接触求解。**不是 NVIDIA PhysX 或 Isaac Sim 全关节仿真。**

---

## 三、交付文件清单

### 1. 修改的候选源码文件（均已保留前置回退副本于 `reports/kosmo1124_trench_physics/rollback/`）
- [src/sim/types.ts](file:///Users/macbook/Documents/Codex/2026-12-21/kosmo-solid-blend-520-2-mb/outputs/A2UI-Solid-trench-candidate/src/sim/types.ts) — `TerrainData.trenchSupport`、`SimConfig.trenchPhysicsEnabled / forcedDrive`、`SimSnapshot.physicsEngine / poseAttitude / verticalVelMps / trenchTelemetry`
- [src/sim/trenchPhysics.ts](file:///Users/macbook/Documents/Codex/2026-12-21/kosmo-solid-blend-520-2-mb/outputs/A2UI-Solid-trench-candidate/src/sim/trenchPhysics.ts) — 200Hz 多脚重力与壁面/底面接触求解器（含 `allowGeometryHold`、`peakZ`/`peakDropDepthM`、压顶/盖板与沟腔内部界限区分）
- [src/sim/indoorScan.ts](file:///Users/macbook/Documents/Codex/2026-12-21/kosmo-solid-blend-520-2-mb/outputs/A2UI-Solid-trench-candidate/src/sim/indoorScan.ts) — 按需加载 `trench_candidate/support_patch.*`（保留 `verificationPassed=false` 原值）与 `solid_trench_candidate.glb`
- [src/sim/rsiNavModules.ts](file:///Users/macbook/Documents/Codex/2026-12-21/kosmo-solid-blend-520-2-mb/outputs/A2UI-Solid-trench-candidate/src/sim/rsiNavModules.ts) — `evalUnicycleArc` 在补丁域内优先查询 0.05 m `trenchSupport` 危险度与真实法向坡度
- [src/sim/rsiEngine.ts](file:///Users/macbook/Documents/Codex/2026-12-21/kosmo-solid-blend-520-2-mb/outputs/A2UI-Solid-trench-candidate/src/sim/rsiEngine.ts) — `planSlopeAwarePath`、`computeRayScan`、`stepSingle` 实际消费 `trenchSupport`，实现 `forcedDrive` 旁路、正常沟沿安全护栏、每步重力/姿态同步、且禁止目标到达半径掩盖坠落
- [src/a2ui/components/WildTerrainViewport.tsx](file:///Users/macbook/Documents/Codex/2026-12-21/kosmo-solid-blend-520-2-mb/outputs/A2UI-Solid-trench-candidate/src/a2ui/components/WildTerrainViewport.tsx) — 根据 `snap.poseAttitude` 与 `poseGt` 同步机器狗三维姿态与坠落轨迹
- [vite.config.ts](file:///Users/macbook/Documents/Codex/2026-12-21/kosmo-solid-blend-520-2-mb/outputs/A2UI-Solid-trench-candidate/vite.config.ts) — 多入口打包新增 `trench_candidate.html`

### 2. 新增独立预览与验证/补丁脚本
- [trench_candidate.html](file:///Users/macbook/Documents/Codex/2026-12-21/kosmo-solid-blend-520-2-mb/outputs/A2UI-Solid-trench-candidate/trench_candidate.html) — 独立预览页入口
- [src/trenchPreviewMain.tsx](file:///Users/macbook/Documents/Codex/2026-12-21/kosmo-solid-blend-520-2-mb/outputs/A2UI-Solid-trench-candidate/src/trenchPreviewMain.tsx) — 4 组对照仿真、0.05m 支撑层/3D 沟壁叠加、4 脚实时接触表、GEOMETRY HOLD 与物理诊断分离横幅
- [src/trenchPreview.css](file:///Users/macbook/Documents/Codex/2026-12-21/kosmo-solid-blend-520-2-mb/outputs/A2UI-Solid-trench-candidate/src/trenchPreview.css) — 预览页样式
- [scripts/serveTrenchCandidate.py](file:///Users/macbook/Documents/Codex/2026-12-21/kosmo-solid-blend-520-2-mb/outputs/A2UI-Solid-trench-candidate/scripts/serveTrenchCandidate.py) — 仅监听 `127.0.0.1:5394`（不打开桌面、不干扰 5294）
- [tests/trenchPhysicsRegression.mjs](file:///Users/macbook/Documents/Codex/2026-12-21/kosmo-solid-blend-520-2-mb/outputs/A2UI-Solid-trench-candidate/tests/trenchPhysicsRegression.mjs) — 无头最小测试：4 组对照 + 原 12 条路线（`K1124-01..12`），输出 `regression_summary.json` 与 `REGRESSION_REPORT.md`
- [scripts/generateTrenchPatch.mjs](file:///Users/macbook/Documents/Codex/2026-12-21/kosmo-solid-blend-520-2-mb/outputs/A2UI-Solid-trench-candidate/scripts/generateTrenchPatch.mjs) — 生成统一补丁 `candidate_changes.patch` 与基准保护资产 SHA-256 清单 `checksums.json`
- [scripts/runAllTrenchChecks.mjs](file:///Users/macbook/Documents/Codex/2026-12-21/kosmo-solid-blend-520-2-mb/outputs/A2UI-Solid-trench-candidate/scripts/runAllTrenchChecks.mjs) — 顺序执行构建、补丁、物理回归、原有测试与 Vite 打包（不重跑几何提取）

---

## 四、Dot 本地执行命令清单（按顺序执行）

在候选工作区根目录运行：
```zsh
cd /Users/macbook/Documents/Codex/2026-12-21/kosmo-solid-blend-520-2-mb/outputs/A2UI-Solid-trench-candidate
```

### 方案 A：一键执行全部验证与打包（推荐）
```zsh
node scripts/runAllTrenchChecks.mjs
```
将会顺序运行并输出 `EXECUTION_LOG.json` / `EXECUTION_SUMMARY.md`：
1. `npx tsc -b`
2. `node scripts/generateTrenchPatch.mjs`
3. `node tests/trenchPhysicsRegression.mjs`
4. `node tests/solidWalk.mjs`
5. `node tests/indoorScan.mjs`
6. `npm run build`

### 方案 B：分步执行同等命令
```zsh
npx tsc -b
node scripts/generateTrenchPatch.mjs
node tests/trenchPhysicsRegression.mjs
node tests/solidWalk.mjs
node tests/indoorScan.mjs
npm run build
```

### 启动独立候选预览服务（新端口 5394，不影响正式 5294）
```zsh
python3 scripts/serveTrenchCandidate.py
```
启动后在终端输出地址访问：
- `http://127.0.0.1:5394/trench_candidate.html`

> 快速验证端口内容可另开终端执行：
> `curl -I http://127.0.0.1:5394/trench_candidate.html`

---

## 五、回退方法

如需将候选源码恢复至修改前原始状态：
```zsh
cp reports/kosmo1124_trench_physics/rollback/src/sim/types.ts src/sim/types.ts
cp reports/kosmo1124_trench_physics/rollback/src/sim/indoorScan.ts src/sim/indoorScan.ts
cp reports/kosmo1124_trench_physics/rollback/src/sim/rsiEngine.ts src/sim/rsiEngine.ts
cp reports/kosmo1124_trench_physics/rollback/src/sim/rsiNavModules.ts src/sim/rsiNavModules.ts
cp reports/kosmo1124_trench_physics/rollback/src/a2ui/components/WildTerrainViewport.tsx src/a2ui/components/WildTerrainViewport.tsx
cp reports/kosmo1124_trench_physics/rollback/vite.config.ts vite.config.ts
```

---

## 六、V2 物理与台阶安全性补丁（保护现有 `dist/`、5394 在线预览与 v1 报告）

### V2 核心修正要点
1. **严格 0.20 m 实测台阶可通性约束**：移除 v1 放宽的 `0.42 m` 爬台阈值，`resolveGridStepHeightCollision` 将 `COVER_PLATE` 纳入 `0.20 m` 水平台阶碰撞，`queryTrenchPlanHazard` / `queryTrenchStepSegmentSafe` 在 A* 与弧控制器中直接阻断超过 `0.20 m` 的实测突变（如地面 `-0.177 m` 至盖板 `+0.139 m` 约 `0.317 m` 台阶）及 `UNKNOWN` 缺测区。
2. **多脚柔顺单侧接触约束替换单点 center-snap**：`trenchPhysics.ts` 在 `createTrenchRigidBodyState` 拟合 4 脚初始平面对齐（消除 `t=0.01 s` 假失撑），`stepTrenchRigidBody` 使用 `200 Hz` 4 脚弹簧-阻尼单侧法向力与 `r × F` 倾覆力矩积分（悬空零外力真自由落体，`g = 9.81 m/s^2`，仍属 `simplified_rigid_body_3d`，`isPhysX = false`），并支持连续顶撞不可攀路缘触发 `curb_step_blocked` 明确停机。
3. **正常避险前一安全姿态稳停**：`rsiEngine.ts` 在 `arrivalBlocked` 增设俯仰/横滚角与台阶安全校核，当 A* 确认无安全绕行时在安全姿态保守刹停（`stopped_blocked`），不虚构跨台阶通过、不超时游走。
4. **区分盖板上方站立/行进支撑与地面跨台阶通行**：在 [trenchPhysicsRegressionV2.mjs](file:///Users/macbook/Documents/Codex/2026-12-21/kosmo-solid-blend-520-2-mb/outputs/A2UI-Solid-trench-candidate/tests/trenchPhysicsRegressionV2.mjs) 新增盖板中心静置（`cover_plate_center_dwell`）、盖板台面行进（`cover_plate_on_deck_support`）与盖板台面强越无盖开口对照（`forced_open_trench_from_deck` / `normal_planner_deck_edge_avoid`），保留 `cover_plate_ground_crossing_original`（`crossingPassed = false`、`safeStopVerified = true`）及 `Geometry Gate = HOLD (openPairDerived=false)` 明确未达标记录。

### V2 无损验证命令（不执行 `vite build`、不改 `dist/`、不重做几何）
在 `A2UI-Solid-trench-candidate` 根目录执行：
```zsh
node scripts/runTrenchPhysicsV2Checks.mjs
```
等价于依次运行并生成新报告 `reports/kosmo1124_trench_physics/regression_summary_v2.json`、`REGRESSION_REPORT_V2.md`、`EXECUTION_LOG_V2.json` 与 `EXECUTION_SUMMARY_V2.md`（保留原 v1 `regression_summary.json` / `REGRESSION_REPORT.md`）：
```zsh
npx tsc --noEmit
node tests/trenchPhysicsRegressionV2.mjs
node tests/solidWalk.mjs
node tests/indoorScan.mjs
node scripts/generateTrenchPatch.mjs
```

---

## 七、V3 终态安全停机补丁（保留 v1/v2 报告、`dist/` 及在线 5294/5394）

### V3 根因定位与最小修复
- **v2 `normal_planner_deck_edge_avoid` 超时原因**：目标 `[24.32, 0.80]` 落在 `OPEN_TRENCH` 内导致 `goalIsValid = false`，而 `rsiEngine.ts` 的 A* 边过滤错误依赖 `goalIsValid &&`，使得 A* 仍放出跨沟非法路径（`path.length !== 0`），进而抑制 `noSafeGlobalPath`；局部 `evalUnicycleArc` 连续 `312` 步阻止前进使机器人稳停在盖板上（`minFeet=4`），却因 `path.length !== 0` 一直未判定 `stopped_blocked`。
- **修复内容（仅修改 [rsiEngine.ts](file:///Users/macbook/Documents/Codex/2026-12-21/kosmo-solid-blend-520-2-mb/outputs/A2UI-Solid-trench-candidate/src/sim/rsiEngine.ts) 一处产品源码）**：
  1. 在 `planSlopeAwarePath` 与 Chaikin 平滑中移除 `goalIsValid &&` 旁路，确保目的地位于无盖/缺测/`>0.20 m` 台阶区时全局路径也返回空集；
  2. 在 `stepSingle` 以真实沟沿/台阶阻挡（`(!nextSafe && curSafe) || (noSafeGlobalPath && (navBlockedThisStep || travel < 1e-3))`）配合 `>= 12` 步连续阻塞与物理静止稳态检验（`speed < 0.05`、`|vz| < 0.05`、姿态稳定、`staticallySupported=true`）产出 `stopped_blocked`，不用 `simTimeSec` 捷径。

### V3 本地无损验证命令（不构建 `dist/`，保留 v1/v2 报告）
```zsh
npx tsc --noEmit
node tests/trenchPhysicsRegressionV3.mjs
node tests/solidWalk.mjs
node tests/indoorScan.mjs
node scripts/generateTrenchPatch.mjs
```
输出新报告：`reports/kosmo1124_trench_physics/regression_summary_v3.json` 与 `REGRESSION_REPORT_V3.md`。


