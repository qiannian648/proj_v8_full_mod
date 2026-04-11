论文版仿真工程（四图主线）

当前对比算法：
1. Max-RSS
2. LRST
3. Static-MADM
4. Proposed

当前主图：
- 图中“切换次数”默认采用垂直切换口径（5G ↔ LEO）
图1 不同终端速度下的平均垂直切换次数
图2 不同终端速度下的乒乓切换率
图3 不同终端速度下的切换失败率
图4 不同终端数下的平均切换时延

当前扫描范围：
- 终端速度：10-60 km/h（步长 10 km/h，固定终端数 100）
- 终端数量：20-120（步长 20，固定终端速度 30 km/h）

建议运行顺序：
1) Auto_Run_Speed.m
2) Auto_Run_UserNum.m
3) Auto_Run_Paper4.m


当前场景设置：
- 主场景：corridor_overlap（重叠区走廊穿越）
- 补充场景：sparse_5g_rural（5G 稀疏/卫星兜底）
- 速度扫描与用户数扫描默认采用固定穿越距离 800 m，使不同速度下 UE 穿越同一段区域

补充实验脚本：
- Auto_Run_Speed_SparseSupplement.m
