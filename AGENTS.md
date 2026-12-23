# Kosmo 调试约定

默认通过打包后的 Kosmo.app 接口调试，先用应用复现，改动后重新打包再通过同一接口验收。源码单元测试用于补充定位。不要启动正式服务、连接机器人或用网页副本代替桌面验收。

当前交付目录为 `/Users/macbook/Documents/Codex/2026-12-23/kosmo-collision-source-audit/outputs`。在该目录执行以下命令，每个并行对话用独立会话名。

```sh
export KOSMO_SESSION=debug-$$
./kosmoctl info
./kosmoctl status
./kosmoctl list
# 根据任务使用 select、route、step、run、plan、track、probe、sweep、screenshot
./kosmoctl quit
```

完整验收执行 `node check-kosmo.cjs ./kosmoctl`。说明见交付目录 Agent使用说明.md。只在用户明确要求接管现有窗口时使用 current- 会话。调试包路径变化时使用新包旁的 kosmoctl 或设置 KOSMO_APP。
