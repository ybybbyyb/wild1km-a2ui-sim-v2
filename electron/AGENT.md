# Kosmo · Agent v1

这版默认使用打包的 Kosmo.app 调试。进入应用所在的 outputs 目录，运行同目录的 kosmoctl。命令行依赖本机 Node.js，已在本机 Node 26 验证。无需开发服务器、浏览器驱动、远程调试端口或机器人连接。

## 最短复现

```sh
export KOSMO_SESSION=route06
./kosmoctl info
./kosmoctl page mapped
./kosmoctl list
./kosmoctl select K1124-06
./kosmoctl step 10
./kosmoctl status
./kosmoctl plan
./kosmoctl track
./kosmoctl screenshot ./route06.png
./kosmoctl run
./kosmoctl quit
```

- 首条命令自动启动独立的隐藏桌面实例。相同包路径和会话名连接同一进程。名字用 1 到 32 位英文字母、数字、短横线或下划线。省略时使用 default。并行调试请分别设置 KOSMO_SESSION，或每次用 `./kosmoctl --session 名字 命令`。同一会话串行操作，冲突返回 BUSY。连续 10 分钟无命令自动退出。
- 正常双击打开的窗口默认关闭接口。在 Kosmo 菜单勾选「Agent 接口 · current-数字」后，使用菜单里的完整名字，例如 `./kosmoctl --session current-12345 status`。取消勾选即断开。对当前窗口使用 select、reset 或切页会更改当前回合。route、suite、quit 只用于独立实例。
- 只支持变电站有图导航 mapped 和沟区预览 trench。切换页面会重建该页。名称相同且 URL 未变时保留状态。无图页可用 page mapped 返回。独立实例降低空闲绘制频率，隐藏实例的 fps 不用于评估前台流畅度。
- 通过当前用户私有临时目录里的 Unix 域套接字通信。同一系统账号下的本机进程可以控制已开启的会话。接口仅接受预设命令，无 HTTP、远程脚本或硬件控制。截图由客户端写入新文件，已有同名文件会报错。

## 返回结果和控制语义

命令向标准输出写一条 JSON。api 为 1，session 标识会话，ok 表示命令是否成功。失败带 error 且退出码非零。run 成功执行也可能遇到障碍，检查 result.status、message、collisionCount 和 trench.stopReason 判断实际结果。命令超时后先读 status，避免重复推进。

| 命令 | 用途 |
| --- | --- |
| info / status / list | 版本、PID 和能力 / 当前帧、控制器、物理、足端、绘制状态 / 路线或场景 |
| page mapped 或 page trench | 切换至对应页面并等引擎就绪 |
| select ID / reset | 选择并重置 / 重置当前回合。选择预设会清除有图自定起点、目标和直行模式 |
| play / pause | 使用页面原有实时循环运行 / 暂停 |
| step [步数] [毫秒] / run [步数] [毫秒] | 从当前状态同步推进，默认分别为 1 和 6000 步。步数 1–6000，步长 5–100 ms，有图默认 50 ms，沟区 20 ms。达到上限时暂停。终态保留，重跑先 reset |
| plan / track | 当前规划折线 / 引擎记录的采样真值轨迹。坐标为场景米制 XYZ，poseGt 第四项为弧度航向 |
| probe X Y | 地表高程、坡度、有效栅格 valid、内存基础栅格 gridValid、路线补充格 routeCell、地面边沿距离估计 edgeClearanceCm（上限 255 cm）与局部沟区支撑 cell。valid 单独不能证明整机可通过 |
| sweep X0 Y0 X1 Y1 | Go2 半径 0.25 m、高度 0.60 m 的静态连续碰撞首命中或 null。fraction 是线段比例，initialOverlap 表示起点已重叠。hit 是全场首个命中，vehicleParts 单独列出线段穿过的各车辆代理，含中心和尺寸。吊车左前轮由南向北扫入会先遇到路障或墙体 |
| route X0 Y0 X1 Y1 [plan 或 straight] | 独立有图页设定自选起终点，两端必须在有效栅格。默认在线规划，straight 以 0.65 m/s 直行，保留沟沿保护。再用 run 执行 |
| screenshot 新文件.png | 等待绘制并截取 App 内容，返回图片尺寸和文件路径 |
| suite / quit | 重置并运行 12 条 Go2 预设，全部到达且无碰撞接触才通过 / 关闭独立实例 |

## 复现车辆和沟区

```sh
export KOSMO_SESSION=collision
./kosmoctl page mapped
./kosmoctl probe 11.248 -1.748
./kosmoctl sweep 11.248 -0.248 11.248 -8
./kosmoctl route 11.248 -0.248 11.248 -8 plan
./kosmoctl run 600
./kosmoctl route 11.248 -0.248 11.248 -8 straight
./kosmoctl run 600
./kosmoctl page trench
./kosmoctl select low_kerb
./kosmoctl run
./kosmoctl select forced_open_trench_from_deck
./kosmoctl run
./kosmoctl quit
```

预期为吊车附近自动绕行到达、强制直行碰撞停住、低门槛通过、从盖板强制进入开口后触底。沟底触停和安全拦停都可能显示 stopped_blocked，结合 fellIntoTrench、peakDropDepthM 和 bottomContactCount 区分。地面出发的 forced_open_trench 会先被高台阶挡住。

完整接口回归在本目录执行 `node check-kosmo.cjs ./kosmoctl`。脚本创建独立会话并在结束时退出，覆盖两页截图、控制、错误输入、双向车辆测试、十二路线和八个沟区预设。仓库内可用 `KOSMO_APP=/绝对路径/Kosmo.app electron/kosmoctl info` 指定待测包，命令行始终调用该包自带的客户端。
