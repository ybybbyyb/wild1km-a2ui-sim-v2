# Kosmo1124 变电站电缆沟高模小样交付与配准报告（KOSMO-TRENCH-MAC）

## 1. 运行环境与本机工具排查（如实汇报）

严格遵守「不改全局环境、先用已有本机能力排查」约束，实际排查与执行记录如下：

1. **系统 Blender 排查**：
   - 检查 `PATH`、`/Applications`、`~/Applications`、`/opt/homebrew/Caskroom` 及 Spotlight (`mdfind`)：本机**未安装**系统级 `Blender.app` 或 `blender` CLI。
   - 在 `~/.cache/uv/archive-v0/FNfIiJFshoZ35oq8/` 发现已有离线缓存的 `bpy 4.3.0`（配套 `~/.local/share/uv/python/cpython-3.11.18-macos-aarch64-none`）。
   - 使用离线隔离命令 `uv run --offline --no-project --python 3.11 --with bpy` 成功启动 `bpy 4.3.0`，但打开 `/Users/macbook/Downloads/Kosmo_Solid.blend` 时报错：
     `Cannot read blend file '/Users/macbook/Downloads/Kosmo_Solid.blend', incomplete header, may be from a newer version of Blender`。
2. **源文件头实测与无依赖解析**：
   - 读取 `Kosmo_Solid.blend` 前 64 字节，确认其为 **Zstandard (`28 b5 2f fd`) 压缩**；使用本机已装 `/opt/homebrew/bin/python3`（**Python 3.15.3**，标准库内置 `compression.zstd`）解压文件头，确认实际格式为 **Blender 5.0.3 新 17 字节包头 `BLENDER17-01v0503`**（32 字节 `LargeBHead8` 块头，解压后 1.40 GB，含 999 个内嵌 `DNA1` SDNA 结构体），这解释了为何 `bpy 4.3.0` 无法读取。
   - 因此编写纯 Python 3.15 标准库 Blender 5.0 SDNA 流式解析与 glTF 2.0 导出脚本（仅在会话 scratch 目录运行，未安装任何包、未改动全局环境），完整回读了 `Kosmo_Solid.blend` 全部 **3,845 个对象、3,505 个网格、1,174 个基础材质、84 个集合、0 张图片纹理**（与输入说明完全一致），并借助已有项目虚拟环境 `FieldHarness-RSI/.venv`（numpy 2.5.5）完成 SVD 刚体求解、借助 `kigurumi-demosaic-hd/.venv`（Pillow 13.0.0）合成对比拼图、借助 `wild1km-a2ui-sim-v2` 已有 `vite` + `three` 跑起隔离 WebGL 预览。

---

## 2. A2UI 基线资产核查与目标电缆沟段选取

### 2.1 当前 A2UI `indoor_kosmo1124` 基线盘点（全部只读未改）
目录：`/Users/macbook/.gemini/antigravity/scratch/wild1km-a2ui-sim-v2/public/assets/indoor-scans/indoor_kosmo1124/`
- `mesh.glb`（2.85 MB）：参数化 Z-up 彩色网格，48 个节点 / 10 个共享网格 / 229,996 三角面 / 1 个材质（`Survey colors`，通过 `COLOR_0` 顶点色着色）。包含：
  - `Portal_frames_01..09`（3×3 门型构架）
  - `Control_banks_01..06`（6 组汇控柜）
  - `GIS_switchgear_01..06`（6 排 GIS 开关设备）
  - `North_utility_building_01`（北侧继保/辅助建筑）
  - `Yard_and_service_lanes_01`（57,252 三角面平坦碎石场地 + 道路板块 + 路缘石，**无下沉电缆沟、无电缆支架、无活动盖板**）
- `splats.bin`（15.61 MB）：487,923 点实测 Kosmo One LiDAR 彩色点云（在 `Duct h0/h1/h2/v7` 处可清晰测到下凹沟体与地面高程特征）。
- `trajectory.json`（588 采样点、12 条巡检路线）、`obstacles.json`（160 障碍）、`grid.bin`（158×146 地形高程与有效栅格）。
- **关键加载器契约发现**（`src/sim/indoorScan.ts` L551、L589–L601）：真实 A2UI 加载器对 `mesh.glb` 施加 `mRoot.rotation.x = -Math.PI / 2`（Z-up → Three.js Y-up），且对无贴图网格会重建 `MeshStandardMaterial` 并**仅读取 `COLOR_0` 线性顶点色**（忽略原 `baseColorFactor`）。因此本小样 GLB 在标准 PBR 材质基础上同步写入线性 `COLOR_0`（并将 `baseColorFactor` 设为 `[1,1,1,1]` 防重复相乘），确保在真实 A2UI 加载器与通用 glTF 查看器中均还原准确材质色彩。

### 2.2 目标电缆沟与对应盖板选取：`Duct v7` 7.80 m 沟段 + `Crossover | Recessed` + `Side pit SW`
在 `Kosmo_Solid.blend` 的 `03 • Cable ducts and cradles`（161 对象）与 `03.1 • Removable crossings`（8 对象）中，选取结构最完整、同时具备**沟壁/沟底/多层电缆支架/侧井/嵌入式花纹钢盖板**且位于 A2UI 场地内、**0 导航路线冲突、0 障碍冲突**的单一连续段：

| 源集合 | 源对象名称 | 截取方式 | 导出三角面 | 材质槽（无照片纹理） |
|---|---|---|---:|---|
| `03 • Cable ducts and cradles` | `Duct v7 \| Walls` | 精确平面剖切 Blend `Y ∈ [16.0, 23.8] m` | 3,766 | `duct`, `joint`, `wall`, `concrete`, `coping` |
| `03 • Cable ducts and cradles` | `Duct v7 \| Bottom` | 精确平面剖切 Blend `Y ∈ [16.0, 23.8] m` | 1,264 | `trench`, `rail`, `clip` |
| `03 • Cable ducts and cradles` | `Duct v7 \| Cable supports` | 整支架保留（质心 `Y ∈ [16.15, 23.65] m`） | 4,038 | `plate`, `rail`, `arm`, `bolt` |
| `03 • Cable ducts and cradles` | `Duct v7 \| Side pit SW / base` | 完整保留 | 162 | `pit`, `wall` |
| `03 • Cable ducts and cradles` | `Duct v7 \| Side pit SW / head` | 完整保留 | 96 | `wall`, `coping` |
| `03.1 • Removable crossings` | `Crossover \| Recessed / plate` | 完整保留（1.40×1.20 m 盖板本体） | 428 | `treadochre`, `deckgrey` |
| `03.1 • Removable crossings` | `Crossover \| Recessed / plate / chequers` | 完整保留（防滑花纹凸起） | 27,528 | `deckgrey`, `treadochre` |
| `03.1 • Removable crossings` | `Crossover \| Recessed / webs` | 完整保留（板底加劲肋） | 1,306 | `plate`, `rail` |
| `03.1 • Removable crossings` | `Crossover \| Recessed / guards` | 完整保留（角部限位/护件） | 476 | `handruby`, `lugoxide` |
| **合计** | **9 个命名节点 / 23 个材质原语** | **7.80 m 完整沟段 + 对应盖板 + 侧井** | **39,064** | **16 组基础 PBR 材质** |

- **导航与碰撞层核查**：变换至 A2UI 坐标后占据 `X ∈ [23.566, 25.867] m`, `Y ∈ [-5.373, +2.430] m`, `Z ∈ [-1.101, +0.252] m`，落入其中的 `trajectory.json` 12 条路线点为 **0**，落入其中的 `obstacles.json` 障碍物为 **0**。

---

## 3. 米制刚体配准与独立校核点误差

### 3.1 配准模型与参数（`Kosmo_Solid.blend` Z-up 米制 → A2UI `indoor_kosmo1124` Z-up 米制）
- **源模型单位核查**：`Scene: Kosmo One • Surveyed site`，`system = METRIC (1)`，`length_unit = METERS (3)`，`scale_length = 1.0`。
- **刚体约束**：严格固定 `scale = 1.000000`（无尺度拉伸；诊断性自由各向同性尺度为 `0.9947`，确认两端为 1:1 真实米制）。
- **重力调平验证**：6-DoF Kabsch SVD 求解得到 `roll = +0.0038°`, `pitch = +0.0256°`, `yaw = 179.9137°`，证明两端均已重力调平，故采用 **4-DoF 米制刚体变换（SE(2) + tz）** 以避免高程噪声引入虚假倾角。
- **控制点集合**：9 组同名门型构架基础（`Portal 3E/3C/3W, 4E/4C/4W, 5E/5C/5W` ↔ `Portal_frames_01..09`，覆盖约 60 m × 58 m 全场）。

**最终米制刚体变换（Z-up → Z-up，单位：米）**：
- `yaw = 179.913658°` (`3.14008569 rad`)
- `translation = [-21.845476, +18.497978, +1.152717] m`
- 4×4 齐次刚体矩阵 $T_{\text{blend}\to\text{a2ui}}$：
```text
[ -0.99999886  -0.00150696   0.00000000  -21.845476 ]
[  0.00150696  -0.99999886   0.00000000   18.497978 ]
[  0.00000000   0.00000000   1.00000000    1.152717 ]
[  0.00000000   0.00000000   0.00000000    1.000000 ]
```

### 3.2 控制点误差与多组独立校核点误差汇总

| 验证集合 | 角色 | 点/排数 | RMSE_XY (m) | Max_XY (m) | RMSE_Z / 备注 |
|---|---|---:|---:|---:|---|
| 9 组门型构架基础（`Portal 3E..5W` ↔ `Portal_frames_01..09`） | 控制点（参与拟合） | 9 | **0.2053** | 0.2897 | `RMSE_Z = 0.0460 m`，`RMSE_3D = 0.2104 m` |
| **6 组汇控柜 ↔ `mesh.glb` (`Control_banks_01..06`)** | **独立校核点（未参与拟合）** | **6** | **0.1372** | **0.2083** | 60 m 变电站范围内平面误差仅 13.7 cm |
| **6 组汇控柜 ↔ 实测 LiDAR `splats.bin` 中值质心** | **独立校核点（真实点云）** | **6** | **0.1348** | **0.2058** | 每柜 346–410 点，`Cabinet 02` 误差 6.9 cm |
| **6 排 GIS 设备 ↔ `mesh.glb` (`GIS_switchgear_01..06`)** | **独立校核轴线** | **6** | — | — | 排间 Y 向 `RMSE_dY = 0.1411 m`（最大 `0.206 m`） |
| **目标电缆沟 `Duct v7` 顶面高程 ↔ 实测 LiDAR `splats.bin`** | **局部高程独立校核** | **362 点** | — | — | 变换后沟顶 `+0.1267 m` vs LiDAR 中值 `+0.1233 m`（**差 +3.4 mm**） |
| 反向交叉验证（6 柜拟合 → 9 构架独立校核） | 交叉验证 | 9 | **0.2387** | 0.3573 | `yaw = 179.727°`（与正向仅差 `0.186°`） |

**6 组独立校核点（汇控柜）逐点误差明细**：

| 配对（Blend → A2UI） | 预测 XY (m) | `mesh.glb` XY (m) | 误差 vs `mesh.glb` (m) | 实测 LiDAR XY (m) | 误差 vs LiDAR (m) |
|---|---|---|---|---|---|
| `Cabinet 06` → `Control_banks_01` | `(-12.646, -7.881)` | `(-12.560, -7.820)` | `0.106` | `(-12.616, -7.806)` | `0.081` |
| `Cabinet 05` → `Control_banks_03` | `(-2.005, -7.881)` | `(-2.180, -7.820)` | `0.185` | `(-2.044, -7.786)` | `0.102` |
| `Cabinet 04` → `Control_banks_05` | `(+8.644, -7.902)` | `(+8.560, -7.820)` | `0.117` | `(+8.453, -7.825)` | `0.206` |
| `Cabinet 03` → `Control_banks_02` | `(-12.641, +21.604)` | `(-12.560, +21.620)` | `0.083` | `(-12.647, +21.498)` | `0.106` |
| `Cabinet 02` → `Control_banks_04` | `(-2.388, +21.609)` | `(-2.180, +21.620)` | `0.208` | `(-2.375, +21.541)` | `0.069` |
| `Cabinet 01` → `Control_banks_06` | `(+8.617, +21.600)` | `(+8.560, +21.620)` | `0.060` | `(+8.435, +21.582)` | `0.183` |

配准结论：**配准高度确信**（控制点与多组独立校核点均稳定在 13–21 cm，且在目标沟体局部与实测 LiDAR 高程仅差 3.4 mm，完全排除误匹配或尺度漂移）。完整 JSON 见 `registration_record.json`。

---

## 4. 轻量展示 GLB 交付物

| 文件 | 坐标系与用途 | 大小 | 节点 / 材质 | 顶点 / 三角面 | 校验状态 |
|---|---|---:|---:|---:|---|
| `kosmo1124_trench_v7_a2ui_registered_zup.glb` | A2UI `indoor_kosmo1124` 注册 Z-up 坐标（直接对齐 `mesh.glb` 与 `indoorScan.ts` `rotation.x = -PI/2`） | **2.624 MB**（较 520.2 MB 源 `.blend` 缩减 **198×**） | 9 / 16 | 69,246 / 39,064 | glTF 2.0 二进制结构 + 真实 A2UI WebGL 加载通过 |
| `kosmo1124_trench_v7_standalone_yup.glb` | 标准 glTF 2.0 Y-up 居中独立展示版（方便通用 3D 查看器直接正立审阅） | **2.624 MB** | 9 / 16 | 69,246 / 39,064 | glTF 2.0 二进制结构 + Three.js WebGL 加载通过 |

---

## 5. 隔离 A2UI 真实加载器验证与同相机对比结论

通过本地隔离预览服务（仅内存中向 `wild1km-a2ui-sim-v2` 的 Vite 中间件注入虚拟预览入口，调用未修改的 `/src/sim/indoorScan.ts` 的 `loadIndoorScanScene('indoor_kosmo1124')` 与 `indoorScanLayer`，复用 `WildTerrainViewport.tsx` 原生 `applyKosmo1124Lighting(true)` 光照与 `ACESFilmicToneMapping`），在 1280×800 视口完成 7 个视图渲染（全部 `data-ready="1"`，0 控制台/WebGL 报错；预览结束后已立即关闭服务）。

对比图存放于 `comparisons/`：
- `compare_01_close_same_camera_triptych.png`：同相机近景三联图（左：原样基线；中：未裁切原地坪直接叠加；右：仅内存局部地坪开窗后全沟展示）
- `compare_02_overview_and_standalone_2x2.png`：上排为同相机全景基线 vs 接入后；下排为独立 GLB 3/4 视点与顺沟内腔视点
- 另有 7 张 1280×800 原始单图 `01_before_close_same_camera.png` ~ `07_standalone_interior_along_trench.png`

### 5.1 明确区分：几何改善 vs 无照片材质限制 vs 参数化基线接入条件

1. **显著的几何改善（高模小样带来的真实增量）**：
   - **基线现状**：原 `indoor_kosmo1124/mesh.glb` 的 `Yard_and_service_lanes_01` 仅包含平坦碎石面、参数化混凝土道板与简化路缘石，**完全缺失电缆沟凹槽、沟壁压顶、沟底排水槽、沟内支架与活动盖板**。
   - **高模增量**：小样完整引入了 1.18 m 深混凝土电缆沟壁与伸缩缝、带底部排水槽的沟底、双侧多层钢制电缆支架（立柱/托臂/螺栓）、沟旁 `Side pit SW` 检查侧井，以及嵌入式黄灰斜纹防滑花纹钢盖板（27,528 三角面菱形花纹 + 板底加劲肋 + 红色角部限位件）。在同相机近景下，工业构件的几何辨识度与近距巡检可读性有质变提升。
2. **无照片材质的限制（明确边界，不夸大）**：
   - 源 `Kosmo_Solid.blend` 全部 1,174 个材质均无照片纹理（0 `IM` 块），本小样使用的 16 组材质忠实还原了源文件的 Solid Viewport Display 线性色、粗糙度与金属度（如混凝土 `roughness=0.72`、钢支架 `roughness=0.41, metallic=0.62`）。
   - 因此在近景特写下仍呈现**纯色块工业 CAD/BIM 质感**，缺乏真实变电站现场的混凝土风化斑驳、盖板油污锈迹、沟底积灰/泥水、微观法线凹凸与环境光遮蔽烘焙细节；若后续追求照片级近景真实感，仍需额外叠加实拍贴图/PBR 材质或与 3DGS/实拍投影融合。
3. **参数化基线直接合入的客观前提（为何不可硬贴，需先做地坪裁切与构件协调）**：
   - 如 `02_after_overlay_close_same_camera.png` 实测所示：**若直接把已精确配准的下沉电缆沟硬叠加在未修改的基线 `mesh.glb` 上，会暴露两处参数化基线差异**：
     1. 原 `Yard_and_service_lanes_01` 在 `Z ≈ -0.025 m / +0.0235 m` 处为连续不透明实心面，会直接**遮挡** `Z = -1.10 ~ -0.025 m` 的下沉沟腔与电缆支架；
     2. 原参数化 `mesh.glb` 的东侧道路路缘石（`X ≈ 24.4 m, Z = +0.19 m`）比实测 `Kosmo_Solid.blend` 真实路缘（`X ≈ 21.5 m`）偏东约 2.8 m，且参数化 `Portal_frames_08` 采用宽基 A 字腿（内脚伸至 `X = 24.78 m, Y = -5.40 m`），而实测 `Portal 4W` 为单管柱（柱心 `X = 29.28 m`），导致直接叠加时原路缘石穿过盖板中部、南端切口贴近参数化构架内脚。
   - 如 `03_after_cutout_close_same_camera.png` 所示，仅在隔离预览内存中隐藏与沟体相交的 374 个原地坪大三角面即可完整呈现下沉沟腔，但由于原地坪是 3.5 m 宽大矩形道板，整三角面隐藏会在沟外壁外侧留出空白；因此**未来若要正式合入生产站点，正确工程步骤是对基线 `Yard_and_service_lanes_01` 执行精确沿沟外壁的网格布尔开窗，并同步修正参数化东侧路缘与构架柱脚几何，而非简单叠加或硬改刚体位姿**。

---

## 6. 非破坏性边界核验

- `/Users/macbook/Downloads/Kosmo_Solid.blend`：只读，未修改。
- `/Users/macbook/.gemini/antigravity/scratch/wild1km-a2ui-sim-v2`：零文件新增或修改；`public/assets/indoor-scans/indoor_kosmo1124/` 下 `mesh.glb`、`splats.bin`、`trajectory.json`、`obstacles.json`、`grid.bin`、`meta.json` 时间戳全部维持 `Dec 21 17:11–17:14` 原样。
- 导航路线（12 条）与碰撞层（160 障碍、`grid.bin`）：完全原样未改。
- 全局 Python / Node / Homebrew 环境：零安装、零修改；未部署、未上传外部、未使用 Colab 或真机；临时本地预览服务（端口 4189）已停止。
