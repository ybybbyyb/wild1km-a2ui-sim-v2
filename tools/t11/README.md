# T11 局部实拍材质复现

本次增量只包含处理代码和合成测试。基线仓库的既有资产与历史保持原样。完整复现依赖获准在本机使用的 HD10 分块、去畸变训练帧、匹配的激光深度和标定。现场输入、中间数组、贴图、UV 数据和导出模型均留在本机。请在独立副本运行，并将配置与输出放在仓库外。

## 无现场数据的检查

在仓库根目录使用 Node.js 24 运行以下命令。测试用内存中的单位方形、三角形索引、颜色和虚构清单验证映射、面数守恒及错误处理。

```sh
node --experimental-strip-types --test tools/t11/atlas.test.mjs
npm install
npm run build
```

## 本地烘焙

实测环境为 Python 3.11、NumPy 2.4.6、SciPy 1.17.1、OpenCV 5.0.0。将环境变量 `T11_CONFIG` 指向本机 UTF-8 JSON 文件。按下表填写该对象，所有路径使用绝对路径。

| 字段 | 含义 |
| --- | --- |
| geometry | 原 HD10 manifest.json 及对应分块的目录 |
| dataset | 同一米制坐标系下的 transforms.json、去畸变照片及深度目录 |
| output | 全新输出目录，独立于配置、项目和输入 |
| atlasOffset | 将路面 XY 平移到图集正坐标的两个偏移量，单位为米 |
| panelBounds | 立面和水平面筛选范围，依序为 X、Y 绝对值上限及 Z 下限和上限 |
| intrinsics | 按 fx、fy、cx、cy 排列的去畸变像素内参 |

transforms.json 中的 frames 数组使用原始顺序，每条记录包含互异非负整数 id（小于 65535）、split、file、depth_file、c2w、w2c。仅处理 train 分组。两份变换为互逆的齐次矩阵，相机沿正 Z 观察。照片宽高为 1200 × 1600，深度为同视角 600 × 800 的 NumPy 二维数组，数值为米制光轴深度，零代表无测量。

```sh
python -B tools/t11/run.py
```

入口校验分块摘要，再筛选面片，按深度和遮挡限制局部投影。两帧颜色一致时烘焙增益，其他位置使用白色乘数保留底色。三种贴图与掩码写入输出目录的 maps 子目录，GLB 内嵌贴图。输出目录已存在时会中止。使用同一配置可选执行以下步骤，分别依赖 pxr 和 Blender 5.3。USD 文件需与 maps 目录一同保留。Blender 版本省略了现场取景相机。

```sh
python -B tools/t11/usd.py
blender -b --factory-startup --python-exit-code 1 -P tools/t11/blend.py
```

## 独立预览

保留原有完整 HD10 资源。将刚生成的 atlas.json 摘要与本机验收值核对后，通过环境变量 `VITE_T11_ATLAS_SHA256` 提供小写十六进制摘要，再执行 `npm run build`。仅在该独立副本的构建目录 `dist/kosmo11/maps/` 放入 atlas.json、其引用的 UV 二进制文件和三张增益图。该目录受 dist 忽略规则保护，每次重建后需重新放入文件。

```sh
node win-pkg/server.mjs --host=127.0.0.1 --port=4188 --dist=dist
```

在浏览器打开 `http://127.0.0.1:4188/?visual=hd&t11=1`，点击「实拍细节」对比同一视角。省略 t11 参数可查看基线。候选校验三张图、279 个块、27,612,918 个三角面和 5,144 个 UV 面。缺少清单、摘要错误或计数异常时会显示错误。车辆继续使用原材质。浏览器 TS 平面接触与独立关节级 PhysX 各自计数，本次代码交付不产生新的 PhysX 回执。
