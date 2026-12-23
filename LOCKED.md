# Kosmo R12 原点位复核

从 2b14ba23f9064317d32dd209c473098eb1ea0eac 分离。R12 原工作区和原 App 保持不变。本分支只用于本地仿真。其他路线继续用 R12 的设定。

## 复现条件

在本目录运行，输出位于上一级。保留 R12 同版私有 public 目录、Node 依赖及本地 Python 的 NumPy 和 SciPy。环境变量 u 指向同项目 outputs/Kosmo-Field-Check。其 data/risk-mm.bin 和 plans/vehicles-mm.bin 用于高模交叉核对。先核对 ../proof.json 中的资产哈希。未收到场景变更证据时，不应覆盖碰撞层。

```sh
mkdir -p ../grid ../runs
node extract.cjs ../grid/mesh.bin
python3 masks.py
python3 locked.py
python3 generate.py
node verify.cjs public ../grid/mesh.bin
npm run build
```

locked.py 的 10 cm 和 5 cm 搜索保留 R12 原始规划限制，禁止斜切角点。combined 是两套栅格在 5 cm 格点上的交集，用于交叉诊断。06 的窄口在 5 cm 交集上断开。具体通行按 R12 搜索，再细化中间航点，用 verify.cjs 在实际相邻姿态间按两套栅格分界及不大于 4 mm 间隔复核。该结果只代表离散栅格仿真。06 的拐弯微调基于本场景，依赖固定坐标系和资产，场景变更后须重新选路和回归。

生成的 lockedPaths.ts 固定预检结果和航点。03、04、05 由预检拦停。06、09 通过原 R12 引擎追踪新航点。按原 0.65 m 到达半径判定，独立检验零指令保持。verify.cjs 使用实际模块，每条按三种步长重建引擎，断言锁定点位、受阻零位移或到达停稳，另对 06、09 检查双图最小余量。旧回归仍要求旧预设全部到达，其失败应保留。
