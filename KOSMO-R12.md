# Kosmo Mac · Go2 十二路线版

本地标签 `kosmo-mac-r12-20261223`，流畅版基线 `8a57ae6`。桌面 Electron 入口为 electron/main.cjs。沿用 Chromium 自动选择的 Metal 渲染。原始 trajectory.json 和 grid.bin 保持不变。

## 资产与复现

使用同一份本地 V4 私有资产。Git 跟踪源码和路径，未跟踪的 GLB、walk.bin、trench_candidate 等资源可以从本次应用 Contents/Resources/app/dist/assets/indoor-scans/indoor_kosmo1124 恢复到 public/assets/indoor-scans/indoor_kosmo1124。请勿把私有数据推到公开仓库。

依赖在本地安装后，在桌面代码目录执行。下列生成命令会更新派生数据。

```sh
node build-kosmo-ground.cjs
node build-kosmo-routes.cjs /tmp/kosmo-r12-mesh.bin
node route-regression.cjs public /tmp/kosmo-r12-mesh.bin
node ground-regression.cjs public
node vehicle-regression.cjs public
npm run build
```

## 路线口径

- 10 cm 搜索网格使用实测地表高差、静态碰撞代理和 V4 非地面三角形的设备高度投影。以原始路线为输入，额外通行单元仅在路径附近有支撑、有余量的区域生效。
- Go2 沿预计算航点闭环控制，加载时检查线段支撑与连续碰撞。自选起终点继续用在线规划。02 的接近点离原目标约 0.34 m，仍以原目标计分。到达半径维持 0.65 m。
- 03、05 的起点在沟渠包围的区域。04 的起点贴近沟沿，目标与可达区被沟和设备隔开。06 起点在开沟。08 终点临沟。10 选择沟北侧起点，避免沿外侧大范围绕行。09 仅绕行。12 从东侧绕过沟网，行程约 120 m。
- 回归使用 fast_livo2、3dgs_physics、regime_cegis_54d，固定种子 20261221，关闭动态障碍及延迟噪声。每条路线测试 50 ms 步长和 60、120 Hz 帧间隔下的 1.5 倍速。设备投影检查用 5 cm 网格和 25 cm 半径机身包络。该检查不等同于整机逐连杆求交。
