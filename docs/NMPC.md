# 基于 NMPC 的 APA 路径后处理

给定 Hybrid A* 等前端提供的分段路径、车辆参数和静态占据栅格，求一条从当前位姿到停车目标的时间轨迹。仓库沿用非线性模型预测控制（NMPC）这一名称。这里对整条泊车轨迹分轮求解有限时域最优控制问题。滚动更新量测和闭环执行由下游负责。

[场景入口](../src/scene/nmpc_planning_scene.cpp)调用 [PostProcessor::optimize](../src/core/post_processor.cpp)。预处理提供全部初始方向段和参考时间，求解器联合调整七维状态、纵向跃度和前轮转角加速度。求解后先复验候选，再用唯一选中的时间轨迹生成几何路径。**求解收敛、候选复验与最终交付分开记录。** [第 6.2 节](#long-step)用旧网格上的实际样本展示了只约束节点时的步内转角越界。

下文只讨论这条七维状态路径。直接调用 [NmpcSolver::optimize(Path, …)](../src/core/NMPC/nmpc_solver.cpp) 会走[五维转换器](../src/core/NMPC/path_to_ocp_converter.cpp)，以 $a,\dot\delta$ 为控制，不能混用两条路径的初值和代价。

| 问题 | 从哪里读 |
|---|---|
| 倒车时转角、曲率和加速度如何定号？ | [运动学](#bicycle)、[空间速度规划](#speed)、[转角恢复](#steering) |
| 前端几何如何变成非均匀时间网格？ | [样条](#spline)、[自适应采样](#grid)、[停车打轮](#padding) |
| 哪些量参与优化，怎样消除无效换向？ | [多重打靶](#ocp)、[目标函数](#cost)、[分段行驶量](#phases)、[边界](#bounds) |
| 障碍距离怎样进入 QP，如何判断收敛？ | [多圆避障](#obstacles)、[SQP 迭代](#sqp) |
| 减少了多少次换挡，轨迹能否执行？ | [输出语义](#delivery)、[可复算的反例](#checks) |

本文的默认数值对应选择 [nmpc_config.json](../data/nmpc_config.json) 后的配置。该文件指定两排外圆。其余参数主要来自[基础配置](../src/util/config.h)、[NMPC 配置](../src/core/NMPC/nmpc_config.h)和 [PathToOcpConfig](../src/core/NMPC/path_to_ocp_converter.h)。车辆限值另由 [VehicleParams](../src/vehicle/vehicle_params.h) 提供。

<a id="bicycle"></a>

## 1. 自行车运动学与方向约定

令 $p=(x,y)^\top$ 为后轴中心，$\theta$ 为车头航向，$L$ 为轴距，$\delta$ 为等效前轮转角，$v$ 为有符号纵向速度。角度一律用弧度，位置用米，时间用秒。记 $e(\theta)=(\cos\theta,\sin\theta)^\top$，$\operatorname{wrap}$ 取模 $2\pi$ 的最短角差，$[r]_+=\max(0,r)$。

无侧滑条件 $(-\sin\theta,\cos\theta)\dot p=0$ 限制瞬时速度方向。前轮与车身夹角为 $\delta$，前轴中心速度在车身坐标系下为 $(v,L\dot\theta)$，故

$$
\dot p=v e(\theta),\qquad L\dot\theta=v\tan\delta .
$$

这类非完整约束并不把所有可达位姿限制在某个低维曲面上。搜索分辨率、运动基元和代价会影响前端换挡次数，狭窄空间也可能确实需要换向。连续优化只能在给定模型和初值附近寻找改进，不能据此断定某次换挡多余。

在方向固定的行驶段中，记 $\sigma=+1$ 为前进，$\sigma=-1$ 为倒车。用 $\ell$ 表示按行驶次序累积的弧长，用 $s$ 表示带符号纵向位移。预处理代码的字段 `s` 存的是前者。

$$
q=\dot\ell=|v|,\qquad \dot s=v=\sigma q,\qquad
\kappa_g=\frac{d\theta}{d\ell},\qquad
\kappa_b=\frac{d\theta}{ds}=\sigma\kappa_g=\frac{\tan\delta}{L}.
$$

$\kappa_g$ 以非负弧长计，符号来自航向的变化。$\kappa_b$ 以车头朝向为正向。倒车时两者符号相反。若 $v=0$ 且转角有限，必有 $\dot p=0,\dot\theta=0$。停车时可以给模型输入转向动作，单靠静止位姿无法辨识 $\delta$，也无法由 $\dot\theta/v$ 恢复曲率。

## 2. 从几何路径构造初值

[PreprocessingPipeline](../src/preprocessing/preprocessing_pipeline.cpp) 对每个行驶段独立做几何平滑、速度规划和状态补全，再对全路径分配采样点、插入打轮过渡，按需构造静态走廊。遇到 `PIVOT` 或 `UNKNOWN` 时报告所在段并停止。最终交给优化器的是一组**候选状态和固定时间步长**，相邻候选状态可以违反离散运动学。

<a id="spline"></a>

### 2.1 四次 B 样条与边界条件

[BSplineSmoother](../src/preprocessing/bspline_smoother.cpp) 用 $n+1$ 个控制点拟合一个方向段。令 $S_0$ 为输入折线长度，$u\in[0,1]$ 沿行驶次序递增。常规分支采用两端各重复五次、内部均匀单结点的四次 B 样条

$$
C(u)=\sum_{i=0}^{n} B_{i,4}(u)P_i,\qquad
n+1=4+\max\!\left(2,\left\lceil S_0/d_c\right\rceil\right),
\qquad d_c=0.15\,\mathrm m .
$$

在 $C'(u)\ne0$ 处，车头航向为 $\operatorname{atan2}(C'_y,C'_x)$，倒车时再加 $\pi$ 并归一化。首尾位置固定为 $P_0=p_{\rm in},P_n=p_{\rm out}$。端点导数分别平行于 $P_1-P_0$ 和 $P_n-P_{n-1}$，因此匹配车头航向要带方向符号

$$
\begin{aligned}
d&=\max\!\left(10^{-3},\min\!\left(d_{\rm anchor},S_0/(2n)\right)\right),\\
P_1&=P_0+\sigma d\,e(\theta_{\rm in}),\\
P_{n-1}&=P_n-\sigma d\,e(\theta_{\rm out}).
\end{aligned}
$$

默认 $d_{\rm anchor}=0.3\,\mathrm m$。按[默认参数](../src/preprocessing/bspline_smoother.h)，七维管线开启 `fix_short_tangents`。长度至少 0.1 m 的段固定位置和切向，优化 $P_2,\ldots,P_{n-2}$。单独调用平滑器仍允许长度小于 0.72 m 的段释放切向。

短于 0.1 m 的段用五个共线控制点表示首尾弦，跳过 L-BFGS。管线检查采样侵入深度，并对所有段比较两端位置和车头航向。位置误差超过 $10^{-8}$ m 或最短角差超过 $10^{-8}$ rad 时拒绝，容差内写回原始位姿。换向两侧必须共位、同航向。

**连续性的范围。** 四次样条在内部单结点处为 $C^3$。若切向不退化，段内的曲率及其一阶弧长导数连续。相邻段独立拟合，夹持端点没有指定曲率或曲率导数。停车时的零横摆角速度来自 $v=0$。设平滑后的实际弧长为 $S>0$，$\Delta\theta$ 为沿段解缠后的航向变化。若全段满足 $|\delta|\le\delta_{\max}<\pi/2$，必有

$$
\lvert\Delta\theta\rvert
=\left|\int_0^S \kappa_g(\ell)\,d\ell\right|
\le S\max_\ell|\kappa_g(\ell)|
\le S\,\frac{\tan\delta_{\max}}{L}.
$$

前一个不等式给出峰值曲率的必要下界。等号要求曲率为常数，给定的两端位姿未必能由这样的圆弧或直线连接。段内 $C^3$ 本身推不出更大的严格下界。

**样条目标。** 记 $\mathcal I$ 为自由点集合。内部参考点 $\bar P_i$ 沿输入折线取在 $iS_0/n$ 处。记 $n_i$ 为参考法向，$\bar d$ 为初始控制多边形的平均弦长。$\Delta$ 表示前向差分，$u_r$ 是从初始弧长表反查的配点，$c_{rm}$ 是[第 3.4 节](#obstacles)定义的外圆圆心，$D$ 为欧氏符号距离场（ESDF）的距离值，$r_c$ 为外圆半径。优化目标为

$$
\begin{aligned}
F={}&w_d\sum_{i\in\mathcal I}\big[n_i^\top(P_i-\bar P_i)\big]^2
 +\sum_{j=1}^3 w_j\sum_{i=0}^{n-j}\|\Delta^j P_i\|^2\\
 &+w_r\sum_{i=0}^{n-1}(\|\Delta P_i\|-\bar d)^2
 +w_c\sum_{r,m}[r_c+\varepsilon-D(c_{rm})]_+^3\\
 &+w_\kappa\sum_r[|\kappa_g(u_r)|-\kappa_{\rm lim}]_+^2 .
\end{aligned}
$$

默认 $(w_d,w_1,w_2,w_3,w_r,w_c,w_\kappa)=(1,5,50,200,0.1,500,0)$，$\varepsilon=10^{-6}$ m。曲率罚默认关闭。差分罚抑制控制多边形的振荡，法向罚允许切向移动。两者都无法保证切向非零、曲率限幅或同伦类不变。实现跳过长度小于 $10^{-12}$ m 的正则项。

配点处的圆心同时受曲线位置与切向影响。令 $B_i=B_{i,4}(u_r)$，$T=C'(u_r)$，$T^\perp=(-T_y,T_x)^\top$，$l_m$ 为圆心局部偏移，$\mathcal R$ 为平面旋转矩阵。固定 $u_r$ 时

$$
\frac{\partial c_{rm}}{\partial P_i}
=B_i I_2+\mathcal R'(\theta)l_m
\frac{B_i'(T^\perp)^\top}{T^\top T}.
$$

令 $E=[r_c+\varepsilon-D(c_{rm})]_+$，单项梯度为 $-3w_c E^2(\partial c_{rm}/\partial P_i)^\top\nabla D$。倒车附加的 $\pi$ 是常数，求导时保留实际车头角对应的 $\mathcal R'$。当 $T^\top T\le10^{-12}$ 时实现将朝向导数贡献置零。

常规分支先用梯度步减小侵入，再用 L-BFGS 联合优化。优化中固定配点参数，完成后重建弧长表，按约 0.05 m 间隔复查。精修抛出异常时保留预推结果。若最大 $E$ 超过 $10^{-4}$ m 且碰撞权重为正，从原初值以双倍碰撞权重重试一次。复查只覆盖新配点。

<a id="speed"></a>

### 2.2 沿弧长优化速度平方

[SpeedProfilePlanner](../src/preprocessing/speed_profile_planner.cpp) 在单段密集网格 $\ell_0,\ldots,\ell_M$ 上求解凸二次规划。令 $b_i=q_i^2$，$\alpha_i$ 表示沿行驶方向的加速度，$d_i=\ell_{i+1}-\ell_i$。在 $q>0$ 处有 $db/d\ell=2q\dot q/q=2\alpha$。沿弧长对加速度作梯形积分。停车处改用时间域常跃度起停，系数记为 $c_i$。常规段 QP 为

$$
\begin{aligned}
\min_{b,\alpha}\quad
&\sum_{i=0}^{M}\left[w_v(b_i-V_\sigma^2)^2+w_a\alpha_i^2\right]
 +w_\Delta\sum_{i=0}^{M-1}(\alpha_{i+1}-\alpha_i)^2\\
\text{s.t.}\quad
&b_{i+1}-b_i=c_i(\alpha_i+\alpha_{i+1}) d_i,\qquad 0\le i<M,\\
&b_0=v_{\rm in}^2,\quad b_M=0,\quad \alpha_0=\alpha_M=0,\\
&0\le b_i\le B_i,\qquad a_{\rm dec}\le\alpha_i\le a_{\rm acc},\\
&|\alpha_{i+1}-\alpha_i|\le J_s d_i,\qquad 0\le i<M .
\end{aligned}
$$

最后一行在 `max_jerk_proxy` 为正时启用。它限制空间变化率，$J_s$ 量纲为 $\mathrm{s}^{-2}$。时间跃度为 $j=\dot a=\sigma q\,d\alpha/d\ell$，还依赖速率。按 $(b,\alpha)$ 排列时，目标 Hessian 的两块分别为对角阵和三对角阵。普通区间 $c_i=1$。首末停车和内部换向点取 $q=\alpha=0$，与停车点相连的区间取 $c_i=3/2$。QP 和时间恢复共用这组停车标记。限速上界降为零只约束速度平方，不会增加停车等式或切换时间律。

[默认参数](../src/preprocessing/speed_profile_planner.h)为 $(w_v,w_a,w_\Delta)=(10,2,80)$、$J_s=3$、$V_+=1.389$ m/s、$V_-=1.0$ m/s。令 $D_i=\min_m D(c_{im})$，$\operatorname{clip}(r,0,1)=\min(1,\max(0,r))$，上界取

$$
B_i=\min\left\{
V_\sigma^2,\quad
\frac{a_{\rm lat,max}}{|\kappa_{g,i}|},\quad
V_\sigma^2\operatorname{clip}\!\left(\frac{D_i}{D_{\rm danger}},0,1\right)
\right\}.
$$

默认 $a_{\rm lat,max}=1$ m/s²，$D_{\rm danger}=0.5$ m。$|\kappa_{g,i}|\le10^{-3}$ 时忽略曲率限速。这里用的是**圆心距离**，未减外圆半径。横向加速度限制只参与速度初值。管线逐段调用 OSQP，内部尖点索引列表为空，换向停车靠各段首末条件表达。场景入口的初速度默认为零。

**还原符号和时间。** 求解后将停车等式投影到精确的零，防止速度平方的小残差开方后改变挡位判断。令 $q_i=\sqrt{b_i}$、$v_i=\sigma q_i$、$a_i=\sigma\alpha_i$。例如倒车加速时 $v<0,a<0,\alpha>0$。时间按以下规则计算。

- **停车相邻步。** 从静止出发，沿行驶方向施加常跃度 $J$，经时间 $h$ 后 $q=Jh^2/2$、$d=Jh^3/6$、$\alpha=Jh$。故 $h=3d/q$，$q^2=3d\alpha/2$。制动步按时间反演，行驶方向加速度取负。非零速一端的加速度按相同时间律复算。若从停车起点直接按弧长线性增加加速度，则 $q\propto\ell$，积分 $\int d\ell/q$ 在零点发散。
- **内部步。** 用 $h_i=2d_i/(q_i+q_{i+1})$ 近似时间。它对应在两个已定速度之间按时间线性插值，与 QP 的空间梯形离散存在差异。后续由打靶缺陷度量这种差异。正距离无法恢复正速率时报告失败，不使用分母下限。
- **仅两三个配点的静止到静止段。** [三段常跃度曲线](../src/preprocessing/rest_motion.h)按 $+J,-J,+J$ 各持续 $h,2h,h$。全长 $S=2Jh^3$，峰值速率 $Jh^2$。令 $V$ 为配点速率上限的最小值，$A=\min(a_{\rm acc},-a_{\rm dec})$，取 $h=\max\{S/(2V),\sqrt{S/(2A)},\sqrt[3]{S/(2J_{\max})}\}$。按原弧长反查密集状态，在打靶网格上显式保留 $S/12$ 和 $11S/12$ 两处跃度切换点。

<a id="steering"></a>

### 2.3 从样条导数恢复转角与转角速度

令 $T=C'$、$A=C''$、$B=C'''$，撇号表示对样条参数 $u$ 求导。记 $G=T^\top T$、$H=T_x A_y-T_y A_x$，二维叉积取标量。由 $d\ell/du=\sqrt G$ 和 $H'=T\times B$，当 $G>0$ 时

$$
\kappa_g=\frac{H}{G^{3/2}},\qquad
\frac{d\kappa_g}{d\ell}=\frac{1}{\sqrt G}\frac{d\kappa_g}{du}
=\frac{(T\times B)G-3H(T^\top A)}{G^3}.
$$

对固定方向段，$\tan\delta=L\sigma\kappa_g$。取前轮转角的主值并对时间求导，得到物理一致的恢复式

$$
\boxed{\displaystyle
\delta=\arctan(L\sigma\kappa_g),\qquad
\omega=\dot\delta
=\frac{L\sigma q}{1+(L\kappa_g)^2}\frac{d\kappa_g}{d\ell}
=\frac{Lv}{1+(L\kappa_g)^2}\frac{d\kappa_g}{d\ell}.}
$$

[管线](../src/preprocessing/preprocessing_pipeline.cpp)为每段显式传入 $\sigma$，零速端点同样使用所属段的方向。[转角恢复](../src/preprocessing/differential_flatness_solver.cpp)以同一组导数计算上式。当 $\sqrt G\le10^{-6}$ 时，几何切向不可靠，拒绝反演。车辆停车时只要切向正则且曲率变化率有界，就有 $\omega=0$。停车过程中打轮另用时间律。见[圆弧检查](#checks)。

<a id="grid"></a>

### 2.4 自适应重采样

[AdaptiveResampler](../src/preprocessing/adaptive_resampler.cpp) 在速度规划后分配**状态点数**。设共有 $J$ 个行驶段，长度为 $S_j$，$S=\sum_j S_j>0$。每段至少四个状态，拼接时共享边界。先为起停和停车转向各相位保留必要区间，点数超过 [预算](../src/preprocessing/adaptive_resampler.h) 时报告最少所需点数。常规段点数目标为 $\max(4J,\min(\operatorname{round}(S/0.15),444-40))$，受剩余预算约束。四点以外的配额按累计弧长比例舍入分摊。444 限制最终状态点数，对上游速度 QP 规模没有约束。

段内取密度 $\rho_i$，按实际弧长间隔做梯形积分

$$
\begin{aligned}
\rho_i&=1+3\,|\tan\delta_i/L|+10\sum_m[0.05-D(c_{im})]_+^2,\\
F_0&=0,\qquad F_{i+1}=F_i+\tfrac12(\rho_i+\rho_{i+1})d_i .
\end{aligned}
$$

障碍项也用圆心距离。仅当某个圆心距离小于 0.05 m 时该项才会加密，圆周接近障碍物时可能仍为零。累积量一般非递减，$\rho_i+\rho_{i+1}>0$ 且 $d_i>0$ 才能保证该步严格增加。

保留停车相邻的常跃度步，其余部分在首末内部配点间按累计密度等分，密度全零时按弧长等分。位置和状态按密集配点间的弧长比例插值，航向取最短角差，速度由插值后的速度平方恢复。时间沿用密集序列的时钟，在区间内按平均速率公式恢复局部时间。每个行驶段的首末时刻差保持不变。若带时钟的常规行驶段内部出现未声明的零速点，重采样会报告失败。

几何反演可能要求超过机械限位的转角。原始值保留在调试输出，打靶参考将转角投影到车辆限位，投影截断处取零转速，其余转速受车辆和 OCP 限值共同限制。这会产生运动学缺陷。仅凭投影后的参考不能判断路径可执行。

<a id="padding"></a>

### 2.5 停车打轮与接缝时间

首态保留输入转角和有符号速度，默认均为零。行驶中不插入起始停车动作。停车时用 $\Delta=\delta_R-\delta_L$ 表示目标角差，小于等于 $10^{-10}$ rad 的舍入差按保持左侧角处理。转角是受机械限位约束的量。若禁用停车打轮却需要改变停车转角，则返回失败。

两端 $\omega=0$，默认转速上限 $\Omega$ 为车辆和 OCP 转速上限较小值的 80%，角加速度上限 $B_\omega$ 来自控制盒。最短打轮时间由对称加减速和可选匀速段给出

$$
T_{\min}=
\begin{cases}
2\sqrt{|\Delta|/B_\omega}, & |\Delta|\le\Omega^2/B_\omega,\\
\lvert\Delta\rvert/\Omega+\Omega/B_\omega, & |\Delta|>\Omega^2/B_\omega .
\end{cases}
$$

[场景配置](../data/nmpc_config.json)显式假设允许停车打轮、换挡至少 0.5 s、两者可并行。这些是实验参数，须按具体车辆能力确认。并行时取两者用时的较大值，串行时先换挡再打轮。停驻保持位姿不动、$v=a=0$，匀速打轮阶段在预算允许时按最多 0.5 s 一步细分。无动作时仅共享节点。每个区间追加一个右端状态和一个正步长，累计时间必须严格递增。

进入 OCP 后，停车区间的两端固定 $v=a=0$，并约束 $j=0$。由运动方程可知整个区间的位姿保持不动，停车位置可随行驶段一起优化。驻留窗首末的转速为零，纯换挡的保持角区间同时固定 $\omega=\beta=0$。见[逐节点边界](#bounds)。

<a id="ocp"></a>

## 3. 每轮固定时间网格的最优控制问题

### 3.1 决策变量与多重打靶

[PreprocessingToOcpConverter](../src/core/NMPC/preprocessing_to_ocp_converter.cpp) 将参考序列 $\bar z_0,\ldots,\bar z_N$ 转为 $N$ 个区间。每个区间取常值控制，$h_k$ 从 `delta_t` 写入 `dt_array`，须有限且严格为正。决策量为 $N+1$ 个状态和 $N$ 个控制

$$
z_k=(x_k,y_k,\theta_k,v_k,\delta_k,a_k,\omega_k)^\top,\qquad
u_k=(j_k,\beta_k)^\top,\qquad j=\dot a,\quad\beta=\dot\omega .
$$

[BicycleModelJerk](../src/core/NMPC/bicycle_model_jerk.cpp) 直接用带符号的 $v$，运动方程中不再乘挡位符号。连续动力学为

$$
f(z,u)=
\begin{bmatrix}
v\cos\theta & v\sin\theta & v\tan\delta/L & a & \omega & j & \beta
\end{bmatrix}^{\!\top}.
$$

以 $F_h$ 表示保持同一控制、用多个 [RK4 子步](#sqp)传播整个区间。多重打靶把各节点状态也作为独立变量，通过相邻等式连接。下面把每条可松弛的一般约束写成 $g_{ki}\le0$，$\xi_{ki}$ 为对应的上界松弛。用显式松弛表达的离散问题为

$$
\begin{aligned}
\min_{z,u,\xi}\quad & J(z,u)+J_{\rm phase}(z,u)
 +\sum_{k=0}^{N}\sum_i
 \left(\lambda_i\xi_{ki}+\tfrac12 Z_i\xi_{ki}^2\right)\\
\text{s.t.}\quad
&z_0=z_0^{(0)},\qquad z_{k+1}=F_{h_k}(z_k,u_k),\quad 0\le k<N,\\
&z_k\in\mathcal X_k\quad (1\le k\le N),\qquad
 u_k\in\mathcal U_k\quad (0\le k<N),\\
&g^{\rm hard}_k(z_k)\le0\quad(k<N),\qquad g_{ki}(z_k)\le \xi_{ki},\quad \xi_{ki}\ge0\quad(k\le N).
\end{aligned}
$$

每轮求解内时间网格固定。启用分段优化时，轮间根据上一轮的行驶量重新分配时间和控制节点。末点只有状态软行。过程松弛罚权在绑定时乘以时长。关闭分段优化时 $J_{\rm phase}=0$，仅使用预处理网格。

**初值。** 固定首态越界时转换失败，其余参考点按逐节点有效盒投影得到 $z_k^{(0)}$。初始控制由已装配的状态计算前向差分，再按控制盒限幅

$$
u_k^{(0)}=\operatorname{clip}_{\mathcal U_k}
\left(\frac{1}{h_k}
\begin{bmatrix}a_{k+1}^{(0)}-a_k^{(0)}\\
\omega_{k+1}^{(0)}-\omega_k^{(0)}\end{bmatrix}\right).
$$

控制限幅与行驶段插值都可能产生打靶缺陷。多重打靶允许从这样的序列开始，在 QP 中显式修正缺陷。

<a id="cost"></a>

### 3.2 时间求积与单次停车目标

[七维转换器](../src/core/NMPC/preprocessing_to_ocp_converter.cpp)从输入路径末点读取停车目标 $p_\star,\theta_\star$，末端前轮角参考 $\bar\delta_N$ 来自预处理。定义过程误差与末点误差

$$
\begin{aligned}
e(z)&=(x-x_\star,y-y_\star,\operatorname{wrap}(\theta-\theta_\star),
 v,\delta,a,\omega)^\top,\\
e_f(z)&=e(z)-(0,0,0,0,\bar\delta_N,0,0)^\top .
\end{aligned}
$$

[二次跟踪](../third_party/StcSQP/src/costs/quadratic_tracking.cpp)和 [ESDF 直接罚](../third_party/StcSQP/src/costs/circle_footprint_esdf_penalty_cost.cpp)组成光滑分段上的代价。写 $[x]_+=\max(0,x)$，松弛罚另计。

$$
\begin{aligned}
P_D(z)&=\tfrac12 w_D\sum_m[r_c+m_D-D(c_m(z))]_+^2,\\
J&=\sum_{k=0}^{N-1}h_k\left[\tfrac12 e(z_k)^\top Q e(z_k)
 +\tfrac12 u_k^\top R_u u_k +P_D(z_k)\right]\\
&\quad+\tfrac12 e_f(z_N)^\top Q_f e_f(z_N)+P_D(z_N),\\
R_u&=\operatorname{diag}(w_j,0.1),\quad w_D=3,\quad m_D=0.1\,\mathrm m .
\end{aligned}
$$

原网格 $w_j=0.1$。启用分段优化的试算和终轮均采用 $w_j=1$，防止时域缩短后纵向跃度代价过低。

| 状态 | 全部过程节点 $Q$ 的对角元素 | 单次末点 $Q_f$ 的对角元素 |
|---|---|---|
| $x,y$ 各自 | $10^{-3}$ | $10^5$ |
| $\theta$ | $10^{-3}$ | $10^5$ |
| $v$ | $10^{-2}$ | $5$ |
| $\delta$ | $10^{-3}$ | $1$ |
| $a,\omega$ 各自 | $10^{-2}$ | $0$ |

[过程求积](../src/core/NMPC/running_cost.h)采用左端矩形法，数值、梯度和 Hessian 同乘 $h_k$。以无量纲目标为例，过程位置权重单位为 $\mathrm{m}^{-2}\mathrm{s}^{-1}$，末点位置权重为 $\mathrm{m}^{-2}$。ESDF 过程与末点共用一个数值权重，相当于给末点额外一秒的权重。对常值控制，跃度项为 $\tfrac12 w_j\sum_k h_k j_k^2$，等时细分不改变总量。状态随时间变化，细分仍会改变求积误差。

交界点归后段，停驻步也计入时间。强位置与航向权重只在末点使用一次，末点控制为空，停车由 $v_N=a_N=\omega_N=0$ 的节点盒约束。若在末段每个节点都施加强牵引，提前停到目标附近会反复获益，末段行驶距离可能被压缩。

<a id="bounds"></a>

### 3.3 方向段、边界和区间内极值

转换器使用逐区间的方向标记，$+1,-1,0$ 依次代表前进、倒车和停驻。起始停驻归首个行驶段，其余停驻归前段。首个反向运动区间的左端点为两段共享状态。仅手工构造的无标签旧输入沿用速度符号推断。输入的 `Maneuver` 数、OCP 的 `StageSegment` 数和区间数 $N$ 是不同的量。

| 变量 | 当前节点或区间边界 | 来源 |
|---|---|---|
| $x,y,\theta$ | 各分量 $\pm10^4$ | `pose_bound` |
| $v$ | 前进 $[0,2]$，倒车 $[-2,0]$ m/s | `max_speed` 与段方向 |
| $\delta$ | $\pm\delta_{\max}$ rad | 车辆 `max_steer_angle` |
| $a$ | 前进 $[-2,1.5]$，倒车 $[-1.5,2]$ m/s² | 车辆加减速与 `accel_limit` 的交集 |
| $\omega$ | $\pm0.4$ rad/s | 车辆 `max_steer_rate` 与 `steer_rate_limit` 的较小值 |
| $j$ | $\pm10$ m/s³ | `max_jerk` |
| $\beta$ | $\pm5$ rad/s² | `max_steer_angular_accel` |

表中采用四个样本的车辆限值和默认算法参数。[有效限值](../src/core/NMPC/motion_check.cpp)按 $\sigma a$ 区分加速与制动。车辆加速上限为 1.5 m/s²、制动下限为 −3 m/s²，算法再限制绝对加速度不超过 2 m/s²。更严格的配置继续生效。五维入口保留自己的速度松弛规则。

[求解器](../third_party/StcSQP/src/sqp/sqp_algorithm.cpp)先对段盒、逐节点盒及相邻段在共享节点的边界求交。空交集和越界首态直接失败，再固定首节点增量为零。换向接缝和末点均要求 $v=a=\omega=0$，驻留内部的转速可随打轮过程变化。

**节点之间。** 在一步 $0\le\tau\le h_k$ 内，常值 $j_k,\beta_k$ 给出精确关系

$$
\begin{aligned}
a(\tau)&=a_k+j_k\tau,& v(\tau)&=v_k+a_k\tau+\tfrac12 j_k\tau^2,\\
\omega(\tau)&=\omega_k+\beta_k\tau,&
\delta(\tau)&=\delta_k+\omega_k\tau+\tfrac12\beta_k\tau^2 .
\end{aligned}
$$

$a,\omega$ 的峰值可查端点，$v,\delta$ 还须分别检查落在开区间内的 $-a_k/j_k$ 和 $-\omega_k/\beta_k$，分母为零时跳过对应候选。只有节点盒时，区间内部仍可能反向或超转角。第 6 节给出一个实际区间。

**区间约束。** 令 $y$ 为速度或转角。对归一化时间 $r=\tau/h_k$，二次曲线满足

$$
y(r)=(1-r)^2 y_k + 2r(1-r)\left(y_k+\tfrac12 h_k\dot y_k\right)+r^2 y(1).
$$

权重非负且和为 1。在动力学等式成立时，两端由节点盒限制。[中间控制点](../src/core/NMPC/interval_constraint.h)增加速度和转角各两条硬行。停车时纵向运动由等式约束，速度两行取恒负值。该充分条件具有保守性，控制点超界不等于曲线超界。不能假定末迭代一定满足动力学等式，须从实际控制独立复演。

[一般行声明](../third_party/StcSQP/src/ocp/multi_stage_ocp.h)按追加顺序确定相对行号。四个样本的终轮每个运行步依次含四条区间硬行、四条位置跟踪软行和十二条走廊软行，末点有十二条走廊软行。[QP 数据](../third_party/StcSQP/src/qp/qp_data.h)按节点记录有效行数、软行索引和权重。Dense 和 HPIPM 都忽略无效填充，末点没有控制列。

<a id="obstacles"></a>

### 3.4 多圆避障、走廊和松弛

由[外圆模型](../src/core/NMPC/vehicle_circle_geometry.cpp)取圆心相对后轴的二维偏移 $l_m=(l_x,l_y)^\top$。多排圆的 $l_y$ 通常非零。世界坐标和对七维状态的雅可比为

$$
\begin{aligned}
c_m(z)&=p+\mathcal R(\theta)l_m,\\
J_m&=\frac{\partial c_m}{\partial z}
=\begin{bmatrix}I_2&\mathcal R'(\theta)l_m&0_{2\times4}\end{bmatrix},\\
\mathcal R'(\theta)l_m&=
\begin{bmatrix}-l_x\sin\theta-l_y\cos\theta\\
 l_x\cos\theta-l_y\sin\theta\end{bmatrix}.
\end{aligned}
$$

记距离查询返回 $(D,G_D)$，$a_m=J_m^\top G_D$ 为距离对状态的梯度估计。定义 $g_m(z;\mu)=r_c+\mu-D(c_m(z))$，则实现使用的残差梯度为 $-a_m$。同一个圆的距离进入不同环节时，阈值和处理方法不同。

| 环节 | 默认余量或阈值 | 作用范围 |
|---|---|---|
| 样条预推与精修 | $10^{-6}$ m | 配点三次罚，常规分支另做采样检查 |
| 迭代走廊 | 分段优化 0.15 m，原网格 0.05 m | 每轮在 $0\le k\le N$ 重建可松弛的不等式 |
| ESDF 直接代价 | $m_D=0.10$ m | 所有状态节点含 $N$，正部平方罚 |
| 可选静态走廊 | $m_s=0.18$ m | 固定参考点展开，默认关闭 |
| 输出前侵入检查 | 外圆侵入容差最多 0.02 m | 覆盖节点与区间，另查真实车身和原始占据格 |

**迭代走廊。** [NmpcSolver](../src/core/NMPC/nmpc_solver.cpp) 始终注入 [IterativeCorridorConstraint](../src/core/NMPC/iterative_corridor_constraint.cpp)。每条有效行在当前节点 $z_k$ 展开

$$
g_m(z_k;m_h)-a_m^\top\Delta z_k\le\xi_{km},\qquad
\xi_{km}\ge0,\qquad
J_{\xi,km}=\tau_k(10^8\xi_{km}+\tfrac12\,10^8\xi_{km}^2) .
$$

过程 $\tau_k=h_k$，末点 $\tau_N=1$。符号可用一个近障点检查。若余量差 0.03 m，零松弛时要求预测距离增加至少 0.03 m。字段 `corridor_hard_margin` 规定期望余量，有限的罚权重允许违反。即使 $\xi=0$，一阶模型可行也无法保证更新后的非线性距离、两节点之间的扫掠或同伦类不变。

**直接代价。** 使用适配器给出的 $D_{\rm cost}$ 和梯度计算 $g=r_c+m_D-D_{\rm cost}(c_m(z))$ 及对应的 $a_m$。当 $g>0$ 时，对 $\tfrac12 w_Dg^2$ 采用

$$
\nabla_z J_D = -w_Dg\,a_m,\qquad
H_D^{\rm GN}=w_Da_ma_m^\top .
$$

非激活时两项取零。Gauss–Newton 近似省去 $w_Dg\nabla^2g$，保留半正定外积。直接代价与走廊可以同时生效，`esdf_penalty_weight` 置零只关闭前者。

**地图的一致性。** [ESDFMap](../src/spatial/esdf_map.cpp) 的 getDistAndDerivative 直接对插值距离求导。对于边长 $h_g$、局部坐标 $(s_x,s_y)\in[0,1]^2$ 的非退化栅格，若 $D_{ij}$ 为四角距离，则插值距离的解析偏导为

$$
\begin{aligned}
D_x&=\frac{(1-s_y)(D_{10}-D_{00})+s_y(D_{11}-D_{01})}{h_g},\\
D_y&=\frac{(1-s_x)(D_{01}-D_{00})+s_x(D_{11}-D_{10})}{h_g}.
\end{aligned}
$$

样条、迭代走廊、[直接代价适配器](../src/core/NMPC/apa_esdf_map_adapter.cpp)和可选静态走廊共用该查询。单元切换点取较大索引侧导数，末格被钳制的轴导数为零。其它算法使用的预存梯度接口保留原有行为。

- 图外取边界投影 $p$ 处的距离减去越界距离 $\|q-p\|$。越界轴取 $(p_i-q_i)/\|q-p\|$，投影不变的坐标轴保留边界场的切向导数。
- 迭代走廊保留零梯度处的侵入值，即使没有可用的局部恢复方向。静态构造遇到图外或梯度范数小于 $10^{-12}$ 的圆心则报告失败。
- 优化只在节点建行。节点的优化余量、线性 QP 上界松弛、非线性走廊违反和输出侵入限值分别检查。

**可选约束。** 开启 `use_static_corridor` 后，[静态走廊构造器](../src/preprocessing/static_corridor_builder.cpp) 在 $\bar z_k$ 上计算 $\bar D,\bar a_m$。只有提供有效矩阵并开启 `use_static_corridor_soft_constraint` 时，[静态行](../src/core/NMPC/static_corridor_linear_constraint.cpp)才进入 QP。其等价形式为

$$
-\bar a_m^\top(z_k-\bar z_k)
\le \bar D-r_c-m_s+[r_c+m_s-\bar D]_+ + \xi .
$$

右侧可简化为 $[\bar D-r_c-m_s]_+ + \xi$。参考点余量不足时，零松弛只要求线性预测距离不再变差。矩阵由五列补零至七列，丢弃末点行，默认 `skip_last_step_corridor` 还会停用 $k=N-1$ 的静态行。该开关不影响迭代走廊。

[位置](../src/core/NMPC/position_trust_region_constraint.cpp)和[航向](../src/core/NMPC/theta_trust_region_constraint.cpp)参考跟踪在启用后对每个分量 $y$ 增加两行 $\pm(y-\bar y)-d_y\le\xi^\pm$。原网格按坐标轴设置 0.2 m 的位置死区，分段终轮收紧至 0.18 m，位置松弛的一次及二次权重均为 10，航向跟踪关闭。静态行与跟踪行的航向取相对参考值的最短角差，过程松弛罚同乘 $h_k$。

<a id="phases"></a>

### 3.5 由控制量决定哪些换向仍有必要

[分段优化](../src/core/NMPC/phase_optimizer.cpp)以全部原始方向段启动七维多重打靶。每一轮都由 [StcSQP](../third_party/StcSQP/src/sqp/sqp_algorithm.cpp) 和 HPIPM 联合调整全部打靶点及控制。没有前置短接器，也不从其它规划算法导入路线。方向段总数只允许在轮间减少。

**分段行驶量。** 每个行驶区间的挡位符号 $\sigma_k$ 已知，停驻时取零。把第 $i$ 段的区间集合记为 $\mathcal I_i$。常跃度下按速度解析积分，满足方向约束时有

$$
s_k=h_kv_k+\frac{h_k^2}{2}a_k+\frac{h_k^3}{6}j_k,\qquad
D_i=\sum_{k\in\mathcal I_i}\sigma_k s_k\ge 0 .
$$

相同的短位移在不同段之间重新分配时，单独惩罚总长度几乎没有偏好。加入凹函数 $\lambda\log(1+D_i/\varepsilon)$ 后，短段多走一米的边际代价更大。给定上轮估计 $\bar D_i$，取对数项的切线上界并略去常数，当前问题加入

$$
J_{\rm phase}=
\sum_i\left(w_\ell+\frac{\lambda}{\varepsilon+\bar D_i}\right)D_i
+\frac{w_p}{2}\sum_{k=0}^{N-1}h_k\|p_k-\bar p_k\|^2 .
$$

首轮估计来自各段原始参考的弦长和。后续使用控制积分。位移对速度、加速度和跃度的导数分别为 $h_k,h_k^2/2,h_k^3/6$，仿射部分不增加 Hessian。参考点近端项限制一轮内的移动。默认搜索两轮，$w_\ell=0.1,\lambda=22,\varepsilon=0.3$ m，$w_p=0.02$。切线近似与网格相互交替，每轮设置有限迭代预算，不能由此声称全局最优或获得最少换挡次数。

**活跃集。** 为避免正负位移抵消，使用二次速度的三个 Bernstein 系数计算单步上界

$$
U_k=\frac{h_k}{3}\left(|v_k|+
 \left|v_k+\frac{h_k a_k}{2}\right|+
 \left|v_k+h_k a_k+\frac{h_k^2j_k}{2}\right|\right).
$$

三个非负基函数在区间上的积分都是 $h_k/3$。分别以打靶状态和连续复演速度、加速度计算，逐步取两个上界中较大者再按段求和。只有整段上界不超过 $10^{-5}$ m 才尝试将其行驶量固定为零。该阈值只用于识别数值零，配置不得超过 1 mm。下一轮消去对应行驶段和多余换挡窗口，同向相邻段共享新控制网格。重新求解全部状态、转向和停驻，禁止把去掉这些点后的几何直接交付。

**时间与初值。** 每段搜索网格按 0.72 m 分配，至少 5 步。终轮按 0.48 m 分配，至少 8 步。令归一化时间为 $r$，用 $10r^3-15r^4+6r^5$ 初始化进度、速度和加速度。以米和秒为单位，段时长启发式取 $1.32\max(T_0,\sqrt{5.77\bar D_i},1.15\bar D_i)$，搜索取 $T_0=4.5$，终轮取 $T_0=2$。每段前分配四步停车对齐，保留换挡时长下限。搜索预留 3.3 s，终轮依据上轮角差取 $|\Delta\delta|/0.29+0.35$ s 并裁到 0.7 至 3.4 s。初始停车对齐不增加换挡计数。这些时长只决定网格，车辆约束始终独立生效。

默认情况下，若输入参考累计航向变化绝对值超过 $\pi$，首轮将打靶位置和航向按原弧长进度初始化为首末位姿的线性插值，航向走最短角差，首轮里程估计乘 0.5。该初值可有动力学和碰撞缺陷，保留原始全部方向段和各段转角初猜，必须重新求解。关闭 short_angle_seed 可隔离这项初值选择的影响。

**搜索和终轮。** 搜索阶段以二次近端项替代死区跟踪，采用全步、0.005 增量正则，每轮最多 7 步。只取正常收敛或到达该预算时的最后接受点决定下一轮，允许存在打靶缺陷。任何中间结果均不可交付。终轮取消对数切线与近端项，保留总里程代价，恢复回溯和 0.18 m 逐轴位置死区。新网格的动态走廊余量下限为 0.15 m，末点始终使用原请求。

只有终轮收敛、原控制通过完整独立验收、方向段严格减少且交付弦长不超过输入时才选用。若终轮线搜索拒绝所有步且预算充足，可从全部原始方向段和原始航向再启动一次。重启把对数项系数限制到 10，做一轮行驶量优化再精修。配置 recovery_weight 为零时关闭重启。两次试算共用 100 步预算，失败方向不进入新初值。若仍无有效解，则以未修改的原始网格和配置恢复求解。单段、非静止起步、禁止停车打轮、串行换挡或静态走廊模式沿用原网格。nmpc_report.phases.rounds 记录各轮方向、行驶量、上界和终止原因，搜索轮另附每步时长、标签、速度、加速度和跃度，便于独立复算。重启前的证据保留在 previous 中，restored 表示是否恢复原网格。

<a id="sqp"></a>

## 4. 用序列二次规划（SQP）求解

### 4.1 RK4 与离散雅可比

七维模型将 $h_k$ 分为 $m=\lceil h_k/0.05\rceil$ 个等长子步。每个区间最多 4096 个子步，超出时转换器报告区间编号。子步数由给定时长确定，线性化和传播使用同一划分。令 $h=h_k/m$，$u=u_k$，单个子步的四阶 Runge–Kutta 计算为

$$
\begin{aligned}
K_1&=f(z,u),& K_2&=f(z+hK_1/2,u),\\
K_3&=f(z+hK_2/2,u),& K_4&=f(z+hK_3,u),\\
F_h(z,u)&=z+\tfrac h6(K_1+2K_2+2K_3+K_4).
\end{aligned}
$$

归一化输出航向。令 $A_c=f_z,B_c=f_u$。按第 3.1 节的状态顺序，连续雅可比的非零项为

$$
\begin{aligned}
\partial_\theta \dot p&=v(-\sin\theta,\cos\theta)^\top,&
\partial_v\dot p&=e(\theta),\\
\partial_v\dot\theta&=\tan\delta/L,&
\partial_\delta\dot\theta&=v\sec^2\delta/L,\\
\partial_a\dot v&=\partial_\omega\dot\delta=1,&
\partial_j\dot a&=\partial_\beta\dot\omega=1 .
\end{aligned}
$$

对初始状态和区间控制分别求导得变分方程

$$
\dot\Phi=A_c\Phi,\quad\Phi(0)=I_7,\qquad
\dot\Psi=A_c\Psi+B_c,\quad\Psi(0)=0_{7\times2}.
$$

在相同四个子阶段同步积分 $(z,\Phi,\Psi)$。第 $i$ 个子步的局部雅可比记作 $P_i,Q_i$，全区间导数从 $A=I,B=0$ 逐步更新为

$$
A\gets P_i A,\qquad B\gets P_i B+Q_i.
$$

$Q_i$ 的累加来自所有子步共享同一控制。增加打靶点则引入新的状态、控制变量与连接等式。细分可以降低积分误差，不能消除给定控制本身造成的步内越界。

### 4.2 线性化、增量和更新

[Full SQP](../third_party/StcSQP/src/sqp/sqp_algorithm.cpp) 每轮先评估当前轨迹。定义 $b_k=F_{h_k}(z_k,u_k)\ominus z_{k+1}$。将 $F_{h_k}(z_k+\Delta z_k,u_k+\Delta u_k)$ 展开并移项，得

$$
\Delta z_{k+1}=A_k\Delta z_k+B_k\Delta u_k+b_k,\qquad
\Delta z_0=0 .
$$

缺陷的符号由定义决定。若初段当前预测比后节点多走了 0.1 m，保持当前输入和首状态，下一节点应前移 0.1 m。忽略 $b_k$ 就失去了修复初值不连续的驱动力。

记 $d$ 堆叠全部 $\Delta z,\Delta u$，$H$ 为二次跟踪 Hessian 与激活 ESDF 外积之和，$c$ 为装配的节点代价梯度。省略常数项，交给 [HPIPM](../third_party/StcSQP/src/qp/hpipm_solver.cpp) 的 QP 为

$$
\begin{aligned}
\min_{d,\xi}\quad&
\tfrac12 d^\top(H+\rho I)d+c^\top d
+\sum_{k,i}\left(\lambda_i\xi_{ki}+\tfrac12 Z_i\xi_{ki}^2\right)\\
\text{s.t.}\quad&
\Delta z_{k+1}=A_k\Delta z_k+B_k\Delta u_k+b_k,\qquad \Delta z_0=0,\\
&z_k^- -z_k\le\Delta z_k\le z_k^+ -z_k,\quad 1\le k\le N,\\
&u_k^- -u_k\le\Delta u_k\le u_k^+ -u_k,\quad 0\le k<N,\\
&C_k\Delta z_k+D_k\Delta u_k\le-g_k+\xi_k,\quad \xi_k\ge0,\quad 0\le k\le N .
\end{aligned}
$$

末点省略控制项。软行的系数已含求积权重。$C_k,D_k$ 为一般约束的状态和控制雅可比，区间硬行的松弛恒为零。当前走廊与跟踪行均有 $D_k=0$。$H$ 未含动力学和约束的二阶导数。$\rho$ 默认为零。相邻打靶等式使各时刻耦合，不能把每个节点独立求最优后拼接。

仅在 QP 成功且增量有限时试步。更新 $u\gets u+\gamma\Delta u$，状态用模型回缩，航向按 $\operatorname{wrap}(\theta+\gamma\Delta\theta)$ 更新。终轮与原网格开启[回溯](../third_party/StcSQP/src/sqp/step_acceptance.cpp)。独立上界松弛具有非负罚权，给定位姿时最小可行值 $\xi_i=[g_i]_+$ 就能最小化罚项。记 $V$ 为打靶等式绝对值、双侧盒超限与硬行正部之和，试步目标为

$$
\Phi=J+J_{\rm phase}+\sum_i(\lambda_i[g_i]_++\tfrac12 Z_i[g_i]_+^2)+10^4 V.
$$

用 QP 二次模型、仿射缺陷和一般行预测全步目标 $\widehat\Phi(d)$，软行按 $[g_i+C_i\Delta z+D_i\Delta u]_+$ 重算，盒按预测状态与控制计算。设 $\Delta=\Phi(0)-\widehat\Phi(d)$。若 $\Delta>0$，从全步起逐次折半，要求 $\Phi(0)-\Phi(\gamma)\ge10^{-4}\gamma\Delta$，最小步长 $10^{-4}$。比较允许浮点舍入误差。方向已低于步长阈值时，预测和实际下降均在舍入误差内非负也可接受。试步只写临时轨迹，拒绝全部试步时保留已有接受点。关闭回溯时对有限全步仍执行非线性复算。

**角度分支。** [局部差](../third_party/StcSQP/src/models/dynamical_system.h)与回缩配对。欧氏系统逐分量相减，自行车模型将航向差归一化。若预测角为 $-\pi+0.01$，后节点为 $\pi-0.01$，装配、试步和判停使用相同的 $+0.02$ rad 局部差。

### 4.3 判停和返回值

分段搜索和终轮共用默认 100 次 SQP 预算。若分段试算失败，原网格另有独立预算，报告的求解时间包含两次开销。每次更新后，[checkConvergence](../third_party/StcSQP/src/sqp/step_acceptance.cpp) 要求以下最大绝对分量或最大违反量均严格小于对应阈值。

| 配置项 | 默认值 | 实际检验 |
|---|---|---|
| `sqp_stationarity_tol` | $10^{-3}$ | QP 给出的状态和控制增量，未乘回溯步长 |
| `sqp_kkt_tol` | $10^{-3}$ | 更新后重新积分的打靶缺陷 |
| `sqp_constr_viol_tol` | $10^{-3}$ | 硬行正部和状态、控制盒越界量，各自取最大值 |

判停检验原始变量的步长和松弛后的可行性，未检验完整 KKT 条件。软行正部作为原始违反量和所需松弛报告，数值收敛仍可能有物理侵入。

- HPIPM 默认冷启动，显式初值只影响下一次调用。未凝聚时直接设置工作区实参，凝聚时先压缩初值。失败增量不应用。内层保留原码、迭代数和平稳性、等式、不等式、互补四类残差。
- [SQP](../third_party/StcSQP/src/sqp/sqp_algorithm.cpp) 分开记录外层到限、内层失败、无可接受步、数值异常和正常收敛。RTI 单步完成单列。没有本次接受点则清空输出，已有接受点则保留其迭代号和轨迹。
- [停车检查](../src/core/NMPC/nmpc_solver.cpp) 比较原始目标。位置误差超过 0.05 m 或最短航向误差超过 1.5° 时，业务收敛标志为假。数值停止原因和候选来源保存在 nmpc_report.sqp。

<a id="delivery"></a>

## 5. 时间轨迹、碰撞复验与交付

[PostProcessor](../src/core/post_processor.cpp)执行一次预处理，在内部组织多轮求解。原有外层重试接口未启用。[候选选择](../src/core/NMPC/delivery.cpp)使用原始路径首末点、车辆参数、占据格和不可改写的时间轴。在任何发布之前，分别检验求解候选和必要时的预处理参考。预处理参考没有直接提供跃度和前轮角加速度，由相邻加速度、前轮角速度之差除以实际时长得到，全程仍须按该控制复演。只有位姿的几何回退无法满足此条件。

### 5.1 运动与停车

每个控制区间对应一个右端状态，全局 $N$ 步仅有 $N+1$ 个时间样本。首时刻为零，随后严格递增。首态取输入的实际位姿与可用动态量，缺省动态量为零。首末、共享点和停驻状态都必须保留，缺失、非有限或同刻样本被拒绝。

[独立运动检查](../src/core/NMPC/motion_check.cpp)对区间内速度和转角解析求极值，对位姿用最大步长 0.005 s 的 RK4 复演，再加倍子步对比。逐步模式每步从打靶点开始，累计模式从原始首态开始。位置误差为欧氏距离，角度误差采用最短角差。位置与航向逐步容差分别为 0.1 mm 与 $10^{-4}$ rad，累计为 1 mm 与 $10^{-3}$ rad。四个动态量按各自单位逐步容差为 $10^{-5}$，累计为 $10^{-4}$。两种积分细度的位姿和动态量偏差均须不超过 $10^{-7}$。物理边界、停车和接缝容差为 $10^{-6}$。

- 方向标签区分行驶和停车。行驶段按解析位移核对正负，换挡时按配置要求满足停驻下限。允许并行时，换挡从停车窗起点计时，打轮可以稍后开始，整窗都计入可用换挡时间。串行时只计首次打轮前连续持角的时长，打轮结束后的静置不补计。禁用停车打轮时，整个停车窗都须保持转角。停车窗相对同一锚点验证位姿，防止逐步微差累计成原地转头。
- 原始节点与累计复演在停车边界均须满足 $v=a=\omega=0$。打靶末点和累计复演末点都对照原始停车目标。位置和航向误差上限分别为 0.05 m 与 $1.5^\circ$，更严格的正配置值优先。

### 5.2 车身与外圆的区间覆盖

[扫掠检查](../src/core/NMPC/sweep.cpp)同时覆盖从每个打靶点出发的局部曲线和从原始首态出发的累计曲线。首次扫掠时按行收集原始占据格心。同一次选解的原候选、短段重接和参考回退复用这份格心列表，每条曲线均独立检查。两条曲线都按原始常控制细分至最多 0.0025 s，最末状态另查。对每个细分左端点，令 $h$ 为子步时长，$V$ 与 $D$ 分别为整个控制区间的速度、转角绝对值上界，$R$ 为后轴到最远车角距离。车身任意点和外圆圆心到子步内任意时刻的位移上界为

$$
B=h V(1+R\tan(D)/L)+E_p+R E_\theta+10^{-7}\,\mathrm m.
$$

其中 $E_p,E_\theta$ 是累计中点求积误差上界，最后一项为浮点余量。速度和转角按二次式更新。记 $A,J,W,U$ 为加速度、跃度、前轮角速度和角加速度绝对值上界，$K=\tan(D)/L$，$S=(1+\tan^2 D)/L$。航向前三阶导数及位置三阶导数可依次界为

$$
\begin{aligned}
H_1&=VK,\quad H_2=AK+VSW,\\
H_3&=JK+2ASW+VS(U+2\tan(D)W^2),\\
P_3&=J+2AH_1+V(H_2+H_1^2).
\end{aligned}
$$

每步先将 $H_3 h^3/24$ 累加到 $E_\theta$。位置积分采用首末航向均值估计中点角，加上角度插值误差，故位置误差增量上界为 $P_3h^3/24+Vh(E_\theta+H_2h^2/8)$。

- **外圆**。相邻有符号距离样本最多相差两个格宽，双线性插值的梯度模长至多 $2\sqrt 2$。每个子步以左端净空减 $2\sqrt 2 B$ 为下界。允许的外圆侵入为配置与 20 mm 中较小者。另报 2.5 ms 复演采样最小值，二者分列。
- **车身**。使用构建距离场前保留的原始占据位，每个格心代表完整闭方格。将车身矩形和方格分别投影至两个世界坐标轴和两个车身轴。每格取四个投影间隙的最大值，再对全部可能接近的格和地图边界取最小值，远处下界截至 0.5 m。扣除 $B$ 后仍须严格为正。外圆侵入容差不适用于矩形车身。图外、接触、覆盖不足或超出预算均拒绝。
- **适用边界**。上述判据基于静态地图、矩形车辆和恒控制运动学模型，未计动态障碍、定位误差或实际跟踪偏差。固定细分可能保守拒绝极近但未相交的路径。例如 data7 在原网格的最小外圆采样净空为 46.24 mm，新网格为 89.71 mm。

### 5.3 拓扑与分级返回

分段优化开启时完全禁用交付后重接，方向段减少只能来自前述全时域求解。关闭该功能的兼容路径可对已经通过验收的求解结果尝试一次短段重接。若两个同向段间有短于 0.05 m 的反向段，将其改为等时停车窗，纵向跃度归零，保留原转向控制，从该窗起完整传播后缀，并对全部节点、控制、时间和碰撞重新验收。失败保留原有效解。重接通过后标为降级，避免把重建的曲线误记为原始收敛解。未调用只修改几何的清理流程。

| 来源 | success / output_level | 交付依据 |
|---|---|---|
| nmpc | true / kFullSuccess | 数值收敛且原候选全部复验通过 |
| degraded | true / kDegraded | 外层到限的最后接受点或已重接的轨迹，全部复验通过 |
| preprocessing | true / kFallback | 求解候选未获准，原始参考独立通过相同验收 |
| none | false / kFallback | 清空轨迹与路径，方向段数和长度归零 |

内层失败、拒步或数值异常的末次迭代只用于诊断。[场景报告](../src/scene/scene_report.cpp)保留原始 SQP 退出原因。选中结果的 nmpc_report.passed、source、controls 和 directions 对应同一份 samples。初始停驻归首段，后续停驻归前段。路径的相邻机动段共享端点，按 Path::forEach 展平后与时间样本逐点一致。弦长和来自时间轨迹，方向段由行驶区间标签统计，换挡与停驻窗另列。

几何曲率用 0.1 m 半窗的航向差分计算。窗口不足时该派生量可以留空，运动学曲率取 $\tan\delta/L$。物理检查使用原始转角和转速。[独立重放](../scenarios/nmpc/README.md)给出导出字段和核验命令。

<a id="checks"></a>

## 6. 可复算的检查

### 6.1 倒车转角与首点锚定

**相同的空间遍历方向。** 取 $L=3$ m，沿半径 10 m 的左弯圆弧按同一个方向遍历。前进时车头沿切向，倒车时车头反向。两次 $\kappa_g=0.1\,\mathrm m^{-1}$，速率均为 0.5 m/s，几何要求 $\dot\theta=+0.05$ rad/s。

| 情形 | 模型要求的前轮转角 | 当前初值代回 $v\tan\delta/L$ |
|---|---|---|
| 前进 | $+\arctan(0.3)$ | $+0.05$ rad/s |
| 倒车 | $-\arctan(0.3)$ | $+0.05$ rad/s |

若车辆倒车**沿原路反向遍历**，$\kappa_g$ 也随之反号，所需前轮转角与原先前进时同号。仅把 $v$ 改成负数、保留原切向和车头航向，无法检验实际倒车几何。[转角恢复测试](../test/differential_flatness_solver.t.cpp)另用抛物线的时间中心差分核验转角速度。

**起始打轮。** 取 $\delta_L=0$，$\delta_R=0.16$ rad，$\Omega=0.32$ rad/s，$B_\omega=5$ rad/s²。两侧加减速各用 0.064 s，匀速段 0.436 s，合计 0.564 s。[测试](../test/adaptive_resampler.t.cpp)逐步核对转角增量与转速积分，并检查第一个点仍为零转角、零转速。

<a id="long-step"></a>

### 6.2 一个节点转角合规、步内转角越界的区间

以 [data1](../data/rub_park/data1.json) 的历史回放为例，使用 [NMPC 路由](../data/nmpc_config.json)和 [Release 导出程序](../tool/scenario_export.cpp)，设 `OMP_NUM_THREADS=4`。下表取自原时间网格的第 116、117 项（从零计数，保留接缝重复项），新网格序号已改变。[独立测试](../test/preprocessing_to_ocp_converter.t.cpp)固定这对输入，无需旧构建。该次求解报告收敛，$L=3$ m，$\delta_{\max}=0.47728$ rad。下表给出复算所需的初末值。

| 分量 | 样本 116 | 样本 117 |
|---|---|---|
| $t$ (s) | 30.273618384 | 32.966820481 |
| $x$ (m) | −961.097852612 | −960.836503090 |
| $y$ (m) | −43.580019193 | −42.249995624 |
| $\theta$ (rad) | −2.009441834 | −1.393403572 |
| $v$ (m/s) | −0.069553524 | −0.768825767 |
| $a$ (m/s²) | −0.498293412 | −0.020993457 |
| $\delta$ (rad) | −0.477267156 | −0.477272780 |
| $\omega$ (rad/s) | −0.494534976 | +0.494530799 |

**检查一，区间内的角度。** 由 $h=2.6932021$ s 和两端角速度得 $\beta=(\omega_{117}-\omega_{116})/h\approx0.3672453$ rad/s²。代入第 3.3 节的二次式

$$
\tau_*=-\omega_{116}/\beta\approx1.346607\,\mathrm s,\qquad
\delta(\tau_*)=\delta_{116}-\frac{\omega_{116}^2}{2\beta}
\approx-0.810239\,\mathrm{rad}.
$$

两个转角端值都在盒内，内部极值超限约 0.333 rad。两端角速度也都超过车辆的 0.4 rad/s，但在 OCP 的 1 rad/s 以内。只用端点转角差除以 $h$ 得到的平均角速度几乎为零，正负角速度在区间内相互抵消。

**检查二，单步积分误差。** 取 $j=(a_{117}-a_{116})/h$ 和上述 $\beta$，从同一个初态保持这两项控制不变，分别用一步和等长子步复演。

| RK4 子步数 | 航向增量 (rad) | 相对导出末点的航向误差绝对值 (rad) |
|---|---|---|
| 1 | 0.61603826 | 小于 $10^{-7}$ |
| 4 | 0.41120274 | 0.20483553 |
| 256 | 0.41073902 | 0.20529925 |
| 512 | 0.41073902 | 0.20529925 |

单步 RK4 的第二个试算转角为 $\delta_{116}+h\omega_{116}/2\approx-1.14321$ rad，与真实二次式在中点的取值差异很大。$\tan\delta$ 放大了这一差异。导出的航向变化为 0.616038 rad，两点弦长为 1.355458 m，商为 $0.45449\,\mathrm m^{-1}$。这个值反映了该步的几何变化，不能由两端的 $\tan\delta/L$ 代表。

这两个检查分别揭示了**节点盒遗漏的区间极值**与**离散动力学的积分误差**。减小打靶缺陷只提高解与当前单步 RK4 的一致性。即使同一控制的细分积分已经稳定，仍需独立检查区间内的转角和转角速度。
