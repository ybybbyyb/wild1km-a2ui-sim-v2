# WildIsaac × TRON1B · A2UI v2

面向自主导航仿真与实机感知联调的 **A2UI v2** 桌面/Web 终端，集成：

- **WildIsaac A2UI 3D 仿真台**：基于 Three.js 与 `@a2ui/react` 的多场景地形与任务闭环仿真。
- **TRON1B / Corridor 感知台**：支持离线预览（`SHADOW ONLY`）与实机只读桥接配置。
- **LLM-RSI 演化代理**：内置 `/api/rsi/*` 代理接口（支持 Gemini Native / Gemini Decisions API / OpenAI 兼容端点 / 本地 Ollama / 离线 Mock 模式）。
- **Windows x64 独立桌面端打包方案**（`win-pkg/`）：基于 Electron 与零依赖 `server.mjs`，免安装 Node.js 双击即用。

---

## 变电站实测 1124 · Solid V4

在仿真台选择「变电站实测 1124」即可加载 Solid V4。其他场景仍使用原有模型。启动开发服务后，在同一站点打开以下路径。

| 模式 | 路径 |
| --- | --- |
| Solid V4 控制台 | `/?scene=indoor_kosmo1124` |
| 步行漫游 | `/?scene=indoor_kosmo1124&walk=1` |
| 原始实测网格 | `/?scene=indoor_kosmo1124&visual=mesh` |
| 原版 Solid 高度场 | `/?scene=indoor_kosmo1124&visual=solid&trench_candidate=0` |
| 电缆沟实验 | `/trench_candidate.html` |

漫游时用 WASD 移动，拖动鼠标环视，按 R 回到主通道。电缆沟采用简化刚体仿真，盖板与地面高差约 0.315 米，几何验收仍待完成。此版本未接入车辆碰撞实验。

仓库以 gzip 保存 V4 模型。`npm run dev` 和 `npm run build` 会自动解压并校验模型。运行 `node tests/solidV4.mjs` 检查场景切换与 12 条巡检路线，运行 `node tests/solidWalk.mjs` 检查漫游地图。

## Windows 直接下载运行（免安装环境）

前往 [**Releases 最新版本**](https://github.com/ybybbyyb/wild1km-a2ui-sim-v2/releases/latest) 下载 **`A2UI-Terminal-v2-win-x64.zip`**（约 222 MB）：

1. **完整解压**到本地文件夹（请勿只拖出 `.exe`，也不要在压缩包内直接双击）。
2. 双击 **`A2UI-Terminal.exe`** 即可启动独立桌面窗口。
   - 若遇到 Windows Defender SmartScreen 提示（未进行商业代码签名），点击「更多信息」→「仍要运行」。
   - 内置零依赖本地 HTTP 服务（默认 `http://127.0.0.1:5174`，端口被占用时自动切换空闲端口），关闭所有窗口后自动退出。
3. **常用快捷键**：`F5` / `Ctrl+R` 刷新，`F12` / `Ctrl+Shift+I` 切换 DevTools。

### 配置大模型 API Key（用于 RSI LLM 演化）

- **方式一（推荐）**：直接在右侧界面面板填入会话级 API Key，或切换为离线 Mock 模式体验。
- **方式二**：在 `A2UI-Terminal.exe` 同级目录新建 `.env` 文件，重启生效：
  ```env
  GEMINI_API_KEY=你的密钥
  OPENAI_API_KEY=你的密钥
  ```

### 可选：局域网共享访问

在解压目录命令行运行：

```bat
start-a2ui.bat --lan
```

或指定端口 `start-a2ui.bat --lan 5174`，放行 Windows 防火墙后同局域网设备可通过 `http://<本机IP>:5174` 访问。

---

## Android 平板/手机直接安装（APK）

前往 [**Releases 最新版本**](https://github.com/ybybbyyb/wild1km-a2ui-sim-v2/releases/latest) 或直接下载 [**`WildIsaac-A2UI-Sim.apk`**](https://github.com/ybybbyyb/wild1km-a2ui-sim-v2/releases/download/v2.0.0/WildIsaac-A2UI-Sim.apk)（约 142 MB）：

- 集成 WildIsaac A2UI 仿真台、TRON1B / Corridor 感知工作台与实机桥接配置（针对平板横屏 16:10 优化）。
- 当前上传的 APK 为现有 12 月 18 日统一构建版（基于 v1 前端，不含 v2 新增的 LLM-RSI 面板）。
- 安装前如系统提示未知来源，请允许「安装未知应用」后继续。

---

## 从源码构建与运行

环境要求：Node.js 18+

```bash
npm install
npm run dev      # 启动开发服务 (默认 http://127.0.0.1:5174)
npm run build    # 构建生产产物到 dist/
npm run preview  # 预览 dist/
```

使用零依赖独立服务运行构建产物：

```bash
node win-pkg/server.mjs --dist=./dist
```

支持环境变量或 CLI 参数：`--host=0.0.0.0`（或 `A2UI_HOST`）、`--port=5174`（或 `A2UI_PORT`）。

---

## 目录说明

- `src/`：前端 React + Three.js + A2UI v2 源码
- `public/`：地形、模型、`tron1b/` 与验收页静态资源（已实体化，无软链接）
- `vite.config.ts`：开发/预览服务与 `/api/rsi/*`、`/api/*` 中间件
- `win-pkg/`：Windows Electron 桌面壳（`main.cjs`）、零依赖服务（`server.mjs`）、`start-a2ui.bat` 与 `README-Windows.txt`
- `scripts/` / `tests/`：RSI 评估脚本与校验测试
