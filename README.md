# A2UI · Kosmo 1124 Solid 漫游

本目录是本机 wild1km-a2ui-sim-v2 工作区的独立副本。原工程、原网格、点云、机器人任务与碰撞数据均予以保留。

## 打开

Mac 双击本目录外的「启动漫游.command」，或进入本目录运行 `python3 serve.py --open`。Windows 可在本目录运行 `py -3 serve.py --open`。只需要 Python 3 和支持 WebGL 2 的浏览器，使用已构建的 dist，无需安装 Node。服务仅监听本机，默认端口 5294。如已打开，可在浏览器中直接使用以下入口。

- [步行漫游](http://127.0.0.1:5294/?scene=indoor_kosmo1124&visual=solid&walk=1)
- [Solid 控制台](http://127.0.0.1:5294/?scene=indoor_kosmo1124&visual=solid)
- [原始网格控制台](http://127.0.0.1:5294/?scene=indoor_kosmo1124)

手动使用 WASD 移动，拖动鼠标环视，方向键转向，Shift 加速，R 回主通道。点击「全站」后可拖动旋转、滚轮缩放，点任一机位可落地。自动漫游沿一条 50.16 米的演示路线行走，可暂停、继续或随时手动接管。支持同机位切换现有激光点云，点云只覆盖部分站区。

## 内容与限制

- 视觉网格由本机 Kosmo_Solid.blend 提取，使用已有的九组构架配准变换，按构件减面并将基础材质色与近距离环境遮蔽写入顶点颜色。保留大部分站区结构，省略隐藏变体与部分外围背景。网格采用 A2UI 的 Z 向上约定和 EXT_meshopt_compression，共 244 个网格分组，1,864,223 个三角面，34,259,748 字节。没有实拍纹理。远景与小型附件有简化和近似，配准不能用于工程测量。
- public/assets/indoor-scans/indoor_kosmo1124/ 下新增 solid.glb 与 walk.bin。步行层采用 0.1 米栅格，由原始几何计算地面、沟边、净空和避障余量。它只约束漫游相机，个别细小物体、狭窄区域与悬空构件可能仍有误差。
- 控制台复用原有机器人高度场、160 个障碍和 12 条路线，未重新标定机器人碰撞、传感器或导航成功率。控制台标注的范围是原仿真区。静态预览服务不提供开发服务器的 LLM 代理或硬件后端。
- 本机源码开发沿用原工程的 node_modules 符号链接。构建使用 npm run build，开发可用 npm run dev -- --port 5295。回归检查为 node tests/indoorScan.mjs 和 node tests/solidWalk.mjs。独立拷贝运行只需 dist 与 serve.py。
