# APAPostProcessor

APA 路径规划后处理器，输入上游几何路径、车辆参数与静态栅格地图。

开发多段换挡优化器时，先读 [MINCO_XY 设计](docs/MINCO_XY.md)、[空间路线图](docs/milestones/minco-xy-spatial-plan.md)和[场景回归](scenarios/minco_xy/README.md)。当前任务见[开发总表](docs/milestones.md)。当前时间域方案的局限见[第 5 节](#5-minco_xy)。

## 1. 构建与运行

### 1.1. 环境要求

- **编译器**：支持 C++17 的 GCC（≥8）或 Clang（≥10）
- **CMake**：≥ 3.15
- **Ninja**（可选，推荐）：构建加速

### 1.2. 第三方依赖

| 依赖 | 安装方式 | 备注 |
| --- | --- | --- |
| **Protobuf** | `apt install libprotobuf-dev protobuf-compiler` | 必须：版本需 ≥ 3.15（proto3 `optional` 关键字支持）；系统源内版本不足时（如 Ubuntu 22.04 及更早）需从 GitHub Releases 源码编译 |
| **OpenCV** | `apt install libopencv-dev` | 必须 |
| **Eigen3** | `apt install libeigen3-dev` | 必须 |
| **nlohmann\_json** | `apt install nlohmann-json3-dev` | 必须 |
| **OpenMP** | 随编译器安装（GCC/Clang 自带） | 必须 |
| **CasADi (Python)** | `pip3 install casadi`（用于 StcSQP 动力学 / 走廊 C 代码生成） | 必须 |
| **Python** | ≥ 3.8（CasADi 脚本需 `python3`） | 必须 |
| **GTest** | `apt install libgtest-dev` | 可选（无则跳过单元测试） |
| **Google Benchmark** | `apt install libbenchmark-dev` | 可选（无则跳过性能测试） |
| **ccache** | `apt install ccache` | 可选（编译缓存加速） |

以下库已内置在 `third_party/` 中，无需手动下载：

| 库 | 位置 | 用途 |
| --- | --- | --- |
| **BLASFEO** | `third_party/blasfeo/` | 高性能线性代数（HPIPM 依赖） |
| **HPIPM** | `third_party/hpipm/` | 结构 QP 求解器（StcSQP 底层后端） |
| **StcSQP** | `third_party/StcSQP/` | SQP 数值优化框架 |
| **OSQP** | `third_party/osqp/` | 二次规划求解器 |
| **LBFGSpp** | `third_party/LBFGSpp/` | 无约束/箱式约束优化 |
| **Quill** | `third_party/quill/` | 异步日志库 |

### 1.3. 项目结构

```
.
├── src/            # 核心源码
│   ├── core/       # 四条优化路径及后处理器
│   ├── preprocessing/  # 预处理管线（B样条/速度规划/走廊）
│   ├── spatial/    # ESDF 地图、网格
│   ├── util/       # 数据加载、日志、路径工具
│   └── vehicle/    # 车辆参数与覆盖模型
├── test/           # 单元测试（GTest）
├── scenarios/      # 独立场景生成、回放与交付复验
├── bench/          # 性能基准（Google Benchmark）
├── tool/           # 辅助脚本
├── data/           # 测试数据集
├── docs/           # 设计文档
├── proto/          # Protobuf 协议定义
└── third_party/    # 第三方源码
```

### 1.4. 主程序运行方法

```bash
# Debug 版
./build/Debug/apa_post_processor

# Release 版
./build/Release/apa_post_processor
```

无参数运行时，主程序读取 `data/config.json`。可用 `--config` 指定独立场景文件。所有路由都需要以下两个字段。空间候选还支持可选的 `spatial_constraints`。

```json
{
  "data_file_path": "data/rub_park/data1.json",
  "config_details_path": "data/minco_xy_config.json"
}
```

| 字段 | 含义 | 可选值 |
| --- | --- | --- |
| `data_file_path` | 输入数据集（车辆参数/栅格地图/初始路径的 protobuf JSON） | `data/rub_park/data1.json`、`data/rub_park/data7.json`、`data/mid_park/data3.json`、`data/long_park/data6.json`（`data/test.json` 为轻量调试数据仅用于单元测试） |
| `config_details_path` | 算法配置详情 JSON | `data/minco_theta_s_config.json`（MINCO_THETA_S 路径）、`data/ilqr_config.json`（iLQR 路径）、`data/nmpc_config.json`（NMPC 路径）、`data/minco_xy_config.json`（空间算法，默认并行停车打轮） |

工厂按详情文件中的 algorithm 字段选择 nmpc、ilqr、minco_theta_s、minco_xy 或 minco_xy_spatial。替换场景的 config_details_path 即可切换算法。MINCO_XY 只需编辑 `data/minco_xy_config.json`。旧时间域路由仅供实验对照。

> **构建口径约定**：本文档数字与对比图均为 **Release 构建**（`build/Release`，`OMP_NUM_THREADS=4`）实测；其中 §2（MINCO_THETA_S）为 2026-09-22 重刷，§3（iLQR）为 2026-12-19 实测，§4（NMPC）为 2026-09-21 实测。端到端验证、调参与性能数据一律以 Release 为准（Debug 仅用于单元测试与调试，存在 Debug/Release 数值差异的已知边界，见 [.agents/instructions/build-conventions.md](.agents/instructions/build-conventions.md) 第 6 节）。

运行后产物：

- **优化摘要日志**：控制台与 `log/` 日志文件输出优化前后路径长度、机动段数变化与耗时（优化失败时输出失败原因）；
- **对比图**：`fig/` 下生成"原始路径（红）vs 优化轨迹（绿，标签带算法名）"的轨迹对比图（空间几何 + κ/heading/v/a/δ/δ̇/安全余量信号带）；原始路径的时间信息由最快走完前提的梯形加减速时间参数化补全。优化失败时只绘制初始轨迹。其中 **κ 信号带为统一口径的几何曲率**（沿弧长加宽窗的 Δθ/Δs，只依赖交付的 x/y/θ，与算法无关，详见 [docs/known-limitations.md](docs/known-limitations.md) 的 κ 口径条目），并叠加车辆物理上限 ±κ_max 参考线——等于上限表示达到边界。加窗曲率可用于定位异常，可能平滑掉局部峰值。验收还须检查实际转角与转角速率。

### 1.5. 单元测试和性能基准测试运行方法

编译后运行

```bash
test_apa_post_processor
bench_apa_post_processor
```

---

## 2. MINCO_THETA_S

详细设计文档见 [docs/MINCO_THETA_S.md](docs/MINCO_THETA_S.md)。基于 MINCO 框架在 θ-s 空间优化混合 A* 初始轨迹，输出平滑无碰撞路径。当前标称段长 0.75 m（标称段时长 1.5 s @ 0.5 m/s，经四数据集 0.4~2.0 s 段时长扫描后选定）。不同数据集上的优化效果如下表所示：

| 数据集 | 优化前后长度变化 | maneuver变化 | 耗时 | 收敛状态 |
| --- | --- | --- | --- | --- |
| `data/long_park/data6.json` | 36.862→32.298m（−12.4%） | 6→4 | 255ms | 收敛 |
| `data/mid_park/data3.json` | 24.582→22.887m（−6.9%） | 9→7 | 413ms | 收敛 |
| `data/rub_park/data1.json` | 12.988→10.759m（−17.2%） | 10→4 | 134ms | 收敛 |
| `data/rub_park/data7.json` | 18.744→16.830m（−10.2%） | 6→4 | 308ms | 收敛 |

各场景优化前后对比（红色为经"最快走完"梯形时间参数化补全的原始路径，绿色为 MINCO_THETA_S 优化后轨迹，顺序与上表一致）：

**long_park（`data/long_park/data6.json`）**：maneuver段数 6→4，长度缩短 12.4%：

![minco_theta_s_data6](fig/minco_theta_s_data6.png)

**mid_park（`data/mid_park/data3.json`）**：maneuver段数 9→7，长度缩短 6.9%：

![minco_theta_s_data3](fig/minco_theta_s_data3.png)

**rub_park data1（`data/rub_park/data1.json`）**：maneuver段数 10→4，长度缩短 17.2%：

![minco_theta_s_data1](fig/minco_theta_s_data1.png)

**rub_park data7（`data/rub_park/data7.json`）**：maneuver段数 6→4，长度缩短 10.2%：

![minco_theta_s_data7](fig/minco_theta_s_data7.png)

---

## 3. iLQR

详细设计见 [docs/iLQR.md](docs/iLQR.md)。[默认配置](data/ilqr_config.json)关闭虚拟控制（`use_virtual_control=false`）和额外精修（`dual_candidate_select=false`）。四组数据均优化成功，耗时取每例 20 次 Release 求解的中位数。

| 数据集 | 优化前后长度变化 | maneuver 变化 | 耗时 | 收敛状态 |
| --- | --- | --- | --- | --- |
| `data/long_park/data6.json` | 36.862→14.123 m（−61.7%） | 6→4 | 14.03 ms | 阶段二精化输出 |
| `data/mid_park/data3.json` | 24.582→21.586 m（−12.2%） | 9→5 | 17.06 ms | 阶段一降级输出 |
| `data/rub_park/data1.json` | 12.988→12.042 m（−7.3%） | 10→4 | 16.27 ms | 阶段一降级输出 |
| `data/rub_park/data7.json` | 18.744→17.240 m（−8.0%） | 6→4 | 11.17 ms | 阶段一降级输出 |

下图中红色为原始 A\* 路径，绿色为 iLQR 优化轨迹，灰色轮廓为沿优化轨迹采样的车身位置。

**long_park（data6）** 的方向段从 6 段减至 4 段，路径缩短 61.7%。其中 Reeds–Shepp 短接先将参考路径缩短至 16.932 m，iLQR 再将其优化至 14.123 m。

![data6 默认 iLQR 优化前后对比](fig/ilqr_data6.png)

**mid_park（data3）** 的方向段从 9 段减至 5 段，路径缩短 12.2%。

![data3 默认 iLQR 优化前后对比](fig/ilqr_data3.png)

**rub_park（data1）** 的方向段从 10 段减至 4 段，路径缩短 7.3%。

![data1 默认 iLQR 优化前后对比](fig/ilqr_data1.png)

**rub_park（data7）** 的方向段从 6 段减至 4 段，路径缩短 8.0%。

![data7 默认 iLQR 优化前后对比](fig/ilqr_data7.png)

### 可选的额外精修

设置 `dual_candidate_select=true` 可在首遍结果上进行一轮额外的 iLQR 精修。四例路径总长从 64.992 m 缩短至 60.347 m（−7.15%），方向段数和输出级别不变。四例求解耗时中位数之和从 58.53 ms 增至 65.55 ms（+12.0%），因此默认关闭。

| 数据集 | 初始路径 | 默认（相对初始） | 开启精修（相对初始） | 默认 maneuver | 开启 maneuver | 默认耗时 | 开启耗时 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| data6 | 36.862 m | 14.123 m（−61.7%） | 13.478 m（−63.4%） | 6→4 | 6→4 | 14.03 ms | 16.22 ms |
| data3 | 24.582 m | 21.586 m（−12.2%） | 18.274 m（−25.7%） | 9→5 | 9→5 | 17.06 ms | 19.28 ms |
| data1 | 12.988 m | 12.042 m（−7.3%） | 11.953 m（−8.0%） | 10→4 | 10→4 | 16.27 ms | 17.79 ms |
| data7 | 18.744 m | 17.240 m（−8.0%） | 16.643 m（−11.2%） | 6→4 | 6→4 | 11.17 ms | 12.25 ms |

精修后的六项物理限值复验均通过。data3 缩短最多，但最小车身矩形采样间隙从 11.24 cm 降至 3.19 cm。以下按表中顺序展示精修结果。

![data6 开启额外精修](fig/ilqr_data6_dual.png)

![data3 开启额外精修](fig/ilqr_data3_dual.png)

![data1 开启额外精修](fig/ilqr_data1_dual.png)

![data7 开启额外精修](fig/ilqr_data7_dual.png)

---

## 4. NMPC

详细设计文档见 [docs/NMPC.md](docs/NMPC.md)。基于NMPC的方法优化HybridA*等方法生成的初始轨迹，这里同样提供了三个场景四个用例，在每个用例中的表现如下：

| 数据集 | 优化前后长度变化 | maneuver变化 | 耗时 | 收敛状态 |
| --- | --- | --- | --- | --- |
| `data/long_park/data6.json` | 36.862→36.836m | 6→6 | 4249ms | 求解失败，回退到预处理轨迹 |
| `data/mid_park/data3.json` | 24.582→20.882m（−15.1%） | 9→7 | 6573ms | 收敛 |
| `data/rub_park/data1.json` | 12.988→10.594m（−18.4%） | 10→8 | 2292ms | 收敛 |
| `data/rub_park/data7.json` | 18.744→18.099m（−3.4%） | 6→5 | 8375ms | 未完全收敛，使用末迭代解 |

> 注：data1 虽收敛但交付几何在换挡/分段边界附近存在超物理上限的曲率尖峰（几何-运动学不自洽），已登记 [docs/known-limitations.md](docs/known-limitations.md) 待立项排查。

**long_park**：长距离泊车场景，数据集为 `data/long_park/data6.json`。若仅以 ESDF 距离场的距离合法性作为约束把碰撞安全以软惩罚形式计入优化目标，优化器在几何上允许跨越障碍物，即不局限于初始路径所在的同伦类，局部求解器仍无全局最优保证。下图中红色轨迹为初始路径，蓝色轨迹为该设置下的优化结果：

![long_park_alter](fig/dat6_alter.png)

> 注：该图是上述"仅软惩罚"实验设置下的历史产物——迭代走廊约束（`IterativeCorridorConstraint`）在 NMPC 求解器内恒为常开、没有配置开关，当前代码无法从配置复现该设置，因此本次 κ 口径统一未重绘该图（其 κ 信号带仍是旧口径，仅供观察空间几何）。

然而，这一自由度是有代价的：有限权重的碰撞软罚在收敛后仍可能有残余侵入，迭代轨迹也可能穿过障碍物，必须独立复验交付结果。出于"未收敛情形下也必须保证安全"的工程考虑，我们主动舍弃了这一自由度，改为引入迭代走廊硬约束，将优化空间尽可能限制在初始路径的同伦类内。其代价在本场景中同样直观：优化器无法再从障碍物右侧绕行，优化失败：

![long_park](fig/nmpc_data6.png)

**mid_park**：中等距离泊车场景，数据集为 `data/mid_park/data3.json`，同样的这里的红色轨迹为初始轨迹，绿色轨迹为优化后的轨迹，这里的灰色轮廓为车辆沿着优化后轨迹移动形成的采样轮廓，可以看到在这个场景中成功实现了maneuver段数的削减：

![mid_park](fig/nmpc_data3.png)

**rub_park**：这里有两个数据集，分别为 `data/rub_park/data1.json` 和 `data/rub_park/data7.json`。可以看到在下面的data1场景中虽然maneuver段数也有削减但是最后两段不够平滑，主要是因为这里的优化目标设置中尽快到达终点的权重较大：

![rub_park_data1](fig/nmpc_data1.png)

data7中的效果如下图所示，maneuver段数由原来的6段削减为5段：

![rub_park_data7](fig/nmpc_data7.png)

---

## 5. MINCO_XY

[默认配置](data/minco_xy_config.json)使用 `minco_xy_spatial`。车辆在换挡点停稳，可在换挡期间调整前轮角。两个开关可直接在此文件修改，无需重新编译。

| allow_resteer | parallel | 行为 |
|---|---|---|
| true | true | 默认。换挡和打轮可同时进行，停驻时间取两者较长值 |
| true | false | 先换挡，再打轮 |
| false | false | 换挡前后保持转角 |
| false | true | 配置冲突，拒绝加载 |

切换停车打轮策略只需修改上表两个开关。实际车辆能否同时执行两项动作需按具体底盘确认。

从仓库根目录执行。以下独立运行不会写入 `data/config.json`。批量复验需要 Python 3.11+ 和 NumPy。

```bash
cmake -S . -B build/Release -DCMAKE_BUILD_TYPE=Release
cmake --build build/Release --target apa_post_processor apa_scenario_export -j 6
export OMP_NUM_THREADS=4
build/Release/apa_post_processor --config data/config.json --report build/Release/spatial-example.json
python3 scenarios/minco_xy/run.py replay --out build/Release/spatial-replay
```

去掉 `--report` 可按原方式绘图。无图模式的退出码为 0 表示原生交付成功，1 表示加载或求解失败，2 表示参数用法错误。独立复验仍需检查样本和连续区间证据。历史对照由[验收脚本](scenarios/minco_xy/README.md)在实验输出目录中生成，定稿候选、性能与回退证据见[开发记录](docs/milestones/milestone-011/review-log.md)。
