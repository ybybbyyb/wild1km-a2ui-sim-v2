# FieldHarness-RSI × A2UI 持续闭环优化任务启动提示词

以下提示词可直接复制粘贴到新对话（或配合 `/goal`、`/schedule` 使用），每次都能自动在真实闭环仿真中跑出新一轮经 `Dev / Protection / 盲测 Confirm` 严格核验的优化策略，并自动归档进 A2UI 右侧「已验证 RSI 闭环优化成果库」供一键应用。

---

## 一、标准版持续优化提示词（直接复制使用）

```text
请作为 FieldHarness-RSI 闭环优化工程师，在本地 A2UI 仿真工程 `/Users/macbook/.gemini/antigravity/scratch/wild1km-a2ui-sim` 中开启新一轮真实闭环 RSI 优化任务。

### 1. 本轮任务矩阵（可按需修改参数，未修改则由你从尚未覆盖的组合中自动挑选 2~4 组）
- 场景池 (`--scene`): `wild_A`, `wild_B`, `wild_C`, `highlands_1km`, `ashara_miami`, `ashara_drive`, `stump`, `bicycle`, `garden`, `train`, `truck`, `pondicherry_nurec`
- RSI 底层导航模块 (`--module`): `guarded_pursuit`, `guarded_arc`, `regime_cegis_54d`, `symbolic_guard_56`
- 定位后端 (`--slam`): 优先使用实测闭环 `ekf_odom_lidar_2d`（如需对比可加 `fast_livo2` / `kiss_icp` / `orb_slam3_vio`）
- 机器人 (`--robot`): `go2`, `go1_sss`, `anymal_c`, `h1_humanoid`
- 扰动开关: `--latency` (R2 异步延迟+传感器噪声), `--dynamic` (R3 周期动态障碍)
- 演化代数 (`--generations`): 默认 `4`（深度探索可设 `6`）

### 2. 执行步骤
1. 先读取 `public/assets/rsi-campaigns/campaigns_index.json`，查看已完成的优化战役，避免重复运行相同配置；若发现有 `promotedCount == 0` 或盲测碰撞仍 >0 的难例，可作为重点攻坚对象。
2. 使用真实闭环命令行执行优化（禁止公式估算）：
   `npm run rsi:campaign -- --scene <scene> --module <module> --robot <robot> --slam <slam> --generations <N> [--latency] [--dynamic] --label <unique_label>`
3. 若连续 4 代全部被拒绝且原因是候选空间受限（例如速度/弧裕度或新符号规则缺失），允许你先在 `src/sim/rsiNavModules.ts` 或 `scripts/runRsiCampaign.mjs` 中新增**真实可执行的底层物理/符号机制**（严禁作弊、严禁放宽安全门、严禁将 `symbolic_rule` 与参数调优捆绑），再重跑。
4. 全部战役跑完后，必须执行完整验收回归：
   - `npm run build`
   - `node tests/rsiNavModules.mjs`
   - `node tests/rsiRuleAblation.mjs`
   - `node tests/parityCheck.mjs`
   - `node tests/miami.mjs`
   - `node tests/collision.mjs`
   - `node tests/slamBackend.mjs`
5. 如本轮涉及 `wild_A / wild_B / wild_C` 的底层策略或物理资产变更，且我明确要求“跑真机动力学核验”，可通过 SSH (`ssh -o BatchMode=yes -o ControlPath=none hipan-x870`) 在 HiPAN RTX 4090 上运行 Isaac Sim 4.5 Go2 闭环脚本并同步结果至 `public/assets/isaac45/closed_loop_summary.json`。

### 3. 铁律（科研诚信与零退化红线）
- **严格三划分隔离**：搜索仅允许看 `dev` 集，零退化门仅允许看 `protection` 集，`confirm` 集仅在最终策略确定后盲测 1 次，绝对禁止根据 `confirm` 反调参数或筛选候选。
- **反作弊约束**：`symbolic_rule` 候选不得夹带 `speedBonusMps / marginBonusM` 数值改动；未触发任何动作差异 (`actionDiffCount === 0`) 的策略必须拒绝。
- **如实汇报**：若某组实验 0 晋升、或盲测无收益/退化，必须原样写出真实数字并分析原因，严禁虚报或跳过失败项。

### 4. 交付格式
完成后用简洁中文表格汇报：每组战役的 `scene / module / slam / faults / 总闭环步数 / 晋升代数 / Dev ΔSR·ΔSPL / Protection ΔSR·ΔSPL / 盲测 Confirm SR·SPL·碰撞变化`，列出新增归档的 JSON 路径，并给出下一轮最值得继续攻坚的 2 个建议组合。
```

---

## 二、指定目标快速启动版（单轮定向攻坚）

将尖括号替换为你想跑的具体目标即可：

```text
在 `/Users/macbook/.gemini/antigravity/scratch/wild1km-a2ui-sim` 中运行一轮定向 RSI 闭环优化：
- 目标：场景 `<ashara_miami / wild_C / bicycle>`，机器人 `<go2 / go1_sss>`，定位 `<ekf_odom_lidar_2d>`，模块 `<regime_cegis_54d / symbolic_guard_56>`，扰动 `<--latency --dynamic>`，代数 `<6>`。
- 严格遵循 `Dev 搜索 / Protection 零退化门 / Confirm 盲测一次` 规则，自动写入 `public/assets/rsi-campaigns/campaigns_index.json`，跑完 `npm run build` 和全部 `tests/*.mjs`，如实汇报盲测指标和策略差异，并给出下一轮攻坚建议。
```

---

## 三、命令行直接复现示例

```bash
cd /Users/macbook/.gemini/antigravity/scratch/wild1km-a2ui-sim

# 示例 1: Stump 3DGS + GuardedArc + 实测 EKF + R2/R3 复合扰动
npm run rsi:campaign -- --scene stump --module guarded_arc --slam ekf_odom_lidar_2d --latency --dynamic --generations 4 --label stump_3dgs_arc_ekf_R2R3

# 示例 2: Wild_A 针叶苔藓 + Regime-CEGIS 54D + 实测 EKF + R2/R3
npm run rsi:campaign -- --scene wild_A --module regime_cegis_54d --slam ekf_odom_lidar_2d --latency --dynamic --generations 4 --label wildA_cegis54d_ekf_R2R3

# 示例 3: Pondicherry NuRec + Symbolic Guard 56 + 实测 EKF + R2/R3
npm run rsi:campaign -- --scene pondicherry_nurec --module symbolic_guard_56 --slam ekf_odom_lidar_2d --latency --dynamic --generations 4 --label pondicherry_sym56_ekf_R2R3

# 示例 4: 迈阿密 3-Way TSDF + Symbolic Guard 56 + FAST-LIVO2 + R3 动障
npm run rsi:campaign -- --scene ashara_miami --module symbolic_guard_56 --slam fast_livo2 --dynamic --generations 4 --label miami_sym56_livo2_R3
```
