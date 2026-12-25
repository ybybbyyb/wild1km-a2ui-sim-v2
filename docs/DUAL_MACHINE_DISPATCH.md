# Mac → Windows 统一受管分发 (`dispatch_win.sh`)

所有派发至 Windows 副机的 Codex 任务统一经由受管执行仓 `E:\A2UI_Managed_Runner` 运行，禁止直接修改野生副本。

## 一键命令

```bash
bash scripts/dispatch_win.sh <任务分支名> "<允许改动白名单正则>" "<任务提示词>" [验收测试脚本...]
```

示例：
```bash
bash scripts/dispatch_win.sh feat/edt-opt "^src/sim/.*\.ts$" "优化 EDT 局部代价查询并补齐单测" tests/highlandsSlope.mjs
```

## 自动化流水线
1. **切分支推快照**：从 Mac `main` 切 `<任务分支名>`，打包推送至 Windows `E:\A2UI_Managed_Runner`（自动尝试 `r9000p` / `r9000pkr` / `34805@100.110.43.67`）。
2. **受管异步执行**：在 Win 端后台独立进程调用 `codex exec` 执行任务，复用本地 `node_modules` 与 `public/assets` 联接目录。
3. **机器门禁预审**：任务结束后自动提交改动并调用 Git Bash 执行 `scripts/gatekeeper.sh`（校验路径白名单、`npm run build` 与验收测试）。
4. **回传本地待审**：门禁通过后自动将 Git 提交与 `outbox/<分支名>.json` 验收摘要拉回 Mac 对应 `slot` 工作树供人工终审合入 `main`。

可选环境变量：`DISPATCH_SLOT=/Users/macbook/Documents/Codex/A2UI_slot_b` 指定回传槽位；`DISPATCH_ASYNC=1` 仅后台派发不阻塞等待；`DISPATCH_COLLECT_ONLY=1` 拉取已完结任务结果。
