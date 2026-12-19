# 基于 iLQR 的 APA 路径后处理

给定一条带前进、倒车标记的几何路径，怎样得到平滑、避障、能在目标位姿停车的时间轨迹？本项目用迭代线性二次调节器（iLQR）调整有符号车速和前轮转角随时间的变化。第一阶段允许换向位置和次数改变，第二阶段可按保留的换向点精化，最后对重定时后的输出做检查。

本文对照重构后的 [iLQR 源码](../src/core/iLQR/) 和 [iLQR 路由配置](../data/ilqr_config.json)。文中的数值指选择该路由后，JSON 覆盖 [C++ 默认值](../src/core/iLQR/ilqr_config.h) 的结果。车辆参数可能进一步收紧限制。旧实现 `65948d2` 的反例见[核查记录](iLQR_review.md)，参数筛选与交付验证见[帕累托对照](milestones/milestone-012/pareto.md)。

| 想回答的问题 | 阅读位置 |
|---|---|
| 局部二次模型从何而来，哪些行能反馈？ | [Bellman 递推和 Box-QP](#riccati) |
| 如何注入一条不满足动力学的初始路径？ | [多重打靶、两种前推和线搜索](#shooting) |
| 车辆到底按什么方程积分，如何求导？ | [参考构建和离散动力学](#vehicle) |
| 哪些量进代价，哪些量参与收敛判定？ | [代价和避障](#cost)、[增广拉格朗日外层](#outer) |
| 换向时怎样留出打轮时间，哪些情况会回退？ | [阶段二和驻留](#seams)、[交付检查](#delivery) |
| 如何用小问题独立检验实现？ | [可复算的检查](#checks) |

<a id="riccati"></a>

## 1. 从局部二次模型到受限 MS-iLQR

一次内层迭代的主线如下。外层负责更新约束乘子与罚系数，和这里的轨迹回溯分开进行。

| 顺序 | 计算 | 传给下一步的量 |
|---|---|---|
| 1. 建立名义轨迹 | 段内积分，在打靶点计算缺陷，求动力学与代价导数 | 名义状态、控制、缺陷和局部导数 |
| 2. 从末点回推 | 把下一时刻价值函数代入本步，求解控制受限二次规划 | 各步前馈增量和反馈增益 |
| 3. 沿时间线性前推一次 | 传播全步方向，计算代价变化模型 | 两个预测系数 |
| 4. 沿时间非线性前推 | 每个候选步长重算闭环轨迹、实际代价和缺陷 | 接受新轨迹，或增大阻尼回到第 2 步 |

### 1.1 有限时域问题与 Bellman 递推

令 $i=0,\ldots,N-1$ 表示区间，状态 $x_i\in\mathbb R^n$，控制 $u_i\in\mathbb R^m$。共有 $N+1$ 个状态和 $N$ 个控制。固定初态，一次内层求解的目标是

$$
\begin{aligned}
\min_{x,u}\quad J &= \phi(x_N)+\sum_{i=0}^{N-1}\ell_i(x_i,u_i),\\
x_0 &= x_{\mathrm{init}},\qquad x_{i+1}=f_i(x_i,u_i),\\
u_i^- &\le u_i\le u_i^+ .
\end{aligned}
$$

一般状态约束和终端等式通过增广拉格朗日法（AL）计入 $\ell_i,\phi$。一次内层求解中乘子、罚系数和参考权重固定。多重打靶允许中间迭代暂时违反动力学等式。

先从满足动力学的名义轨迹 $(\bar x_i,\bar u_i)$ 出发。Bellman 方程为

$$
V_N(x)=\phi(x),\qquad
V_i(x)=\min_{u_i^-\le u\le u_i^+}
\big\{\ell_i(x,u)+V_{i+1}(f_i(x,u))\big\}.
$$

记 $\xi=x-\bar x_i,\ \nu=u-\bar u_i$。省略当前下标，令 $A=f_x,\ B=f_u$，$s'=V_{x,i+1},\ S'=V_{xx,i+1}$。撇号表示下一节点，其展开点此时为 $\bar x_{i+1}=f_i(\bar x_i,\bar u_i)$。设梯度为列向量。将括号中的函数展开到二阶，得到

$$
Q(\xi,\nu)\simeq Q_0+Q_x^\top\xi+Q_u^\top\nu
+\tfrac12\xi^\top Q_{xx}\xi+\nu^\top Q_{ux}\xi
+\tfrac12\nu^\top Q_{uu}\nu .
$$

在光滑邻域内对复合函数求导，完整微分动态规划（DDP）的局部系数为

$$
\begin{aligned}
Q_x&=\ell_x+A^\top s',\qquad Q_u=\ell_u+B^\top s',\\
Q_{xx}&=\ell_{xx}+A^\top S'A+s'\cdot f_{xx},\\
Q_{ux}&=\ell_{ux}+B^\top S'A+s'\cdot f_{ux},\\
Q_{uu}&=\ell_{uu}+B^\top S'B+s'\cdot f_{uu}.
\end{aligned}
$$

其中 $s'\cdot f_{ux}=\sum_{a=1}^n s'_a\nabla^2_{ux}f_a$，形状为 $m\times n$。**iLQR 将动力学线性化**，删去这三项张量收缩。即使运行代价使用精确 Hessian，这一步也已经构成近似。本项目还对非线性罚项采用半正定的曲率近似，见第 2 章。

完整 DDP 在光滑、局部二阶充分条件成立、初值足够接近解等假设下可具有局部二次收敛性，见 [Murray 与 Yakowitz 的局部分析，§4](https://www.snn.ru.nl/~bertk/control/murray_yakowitz1984.pdf#page=7)。活动集切换、阻尼、非光滑残差和外层权重更新都会改变分析条件，不能据此预言本项目的迭代次数。

**无约束局部控制律。** 记 $q=Q_u,\ G=Q_{ux}$。控制块取 $H=Q_{uu}+\rho I_m$，其中 $\rho\ge0$ 是 Levenberg–Marquardt 正则化参数。若 $H\succ0$ 且最优解位于盒的内部，令局部控制梯度为零可得唯一极小值

$$
\nu^*(\xi)=k+K\xi,\qquad Hk=-q,\qquad HK=-G.
$$

$k\in\mathbb R^m$ 是前馈增量，$K\in\mathbb R^{m\times n}$ 是反馈增益。实现通过分解求解方程。$\rho$ 抑制病态方向，它没有改变原问题的执行器限值。

### 1.2 Box-QP、活动集与受限回代

**从绝对限值到增量限值。** 以 $l=u^{-}-\bar u,\ b=u^{+}-\bar u$ 表示本步的增量盒。在 $\xi=0$ 解

$$
k=\arg\min_{l\le y\le b} \varphi(y),\qquad \varphi(y)=\tfrac12 y^\top Hy+q^\top y .
$$

只在前推时截断无约束解会改变回推预期的方向。用饱和函数重参数化则可能在边界附近丢失梯度。将盒放进局部极小化，可以同时得到受限前馈和相应的局部反馈。推导参见 [Tassa、Mansard 与 Todorov，Control-Limited DDP，§III 和附录 I](https://www.roboti.us/lab/papers/TassaICRA14.pdf#page=3)。

**投影牛顿法。** 对可行的 $y$，令 $g=Hy+q$。对非固定维，KKT 条件为

$$
g_j=0\ \ (l_j<y_j<b_j),\qquad
g_j\ge0\ \ (y_j=l_j),\qquad g_j\le0\ \ (y_j=b_j).
$$

下界处 $g_j>0$ 或上界处 $g_j<0$ 时，**负梯度**指向盒外，将该维放入钳制集 $C$。固定维 $l_j=b_j$ 始终钳制。其余维组成自由集 $F$，求解时用下标 $F$ 表示抽取这些维。触边且 $g_j=0$ 的弱活跃维可能切换集合，解映射在此未必有唯一导数。

固定当前钳制分量，解自由子问题

$$
\Delta y_C=0,\qquad
H_{FF}\Delta y_F=-g_F=-(H_{FF}y_F+H_{FC}y_C+q_F).
$$

令 $p=\Pi_{[l,b]}(y+\beta\Delta y)-y$，投影逐元素执行。局部步长 $\beta$ 从 1 开始折半。非零步要求 $g^\top p<0$，再检查 Armijo 条件

$$
\varphi(y+p)\le \varphi(y)+\gamma_{\rm qp}g^\top p,\qquad \gamma_{\rm qp}=0.1 .
$$

[BoxQpSolver](../src/core/iLQR/box_qp.h) 对非零步使用严格下降不等式，全步后用新梯度重判，部分步先把投影触边的维度加入钳制集。零投影步走单独分支，不能在下降比里除以零。独立检验一个候选解时可使用投影梯度残差

$$
r_\tau(y)=\frac{y-\Pi_{[l,b]}(y-\tau g)}{\tau},\qquad \tau>0 .
$$

对凸二次型，$r_\tau=0$ 等价于满足该盒问题的最优性条件。若已知正确钳制集及上下界侧、钳制值已就位且 $H_{FF}\succ0$，一次自由牛顿全步即可到解。同一个 QP 内 $H_{FF}$ 不变时可复用 Cholesky 分解。相邻时刻可热启动活动集，矩阵一般会变。论文中的低平均分解次数是实验统计。

**反馈的自由行。** 设 $H_{FF}\succ0$，上下界不随状态改变。在最优活动集及上下界侧稳定的邻域，$\nu_C=k_C$。把状态扰动加入自由维一阶条件

$$
H_{FF}\nu_F+H_{FC}k_C+q_F+G_{F,:}\xi=0 .
$$

分别比较常数项和一次项，得到

$$
\boxed{
H_{FF}k_F=-(q_F+H_{FC}k_C),\quad
H_{FF}K_F=-G_{F,:},\quad K_C=0 .
}
$$

全钳制时 $K=0$，全自由时退化为 §1.1。若 $F=\{1\}$（从 0 编号），右端就是 $G$ 的第 1 行。需**先按自由索引抽行，再解紧凑系统，最后按原索引写回**。

[回推调用点](../src/core/iLQR/ms_ilqr.cpp#L600)将二维或三维混合块交给 `FeedbackGain`。全自由时直接求解，否则按 `free_indices` 压紧右端，再由 [SolveFreeExpanded](../src/core/iLQR/box_qp.h#L156) 散布回原行。第 3 章给出旧版反例。

**受限回代。** 将 $\nu=k+K\xi$ 代入实际评价的二次型。以下 $H$ 是该二次型的控制块，$\Delta V$ 相对 $Q_0$ 计算。整理同次幂得到

$$
\begin{aligned}
\Delta V&=q^\top k+\tfrac12 k^\top Hk,\\
s_i&=Q_x+G^\top k+K^\top(q+Hk),\\
S_i&=Q_{xx}+G^\top K+K^\top G+K^\top HK .
\end{aligned}
$$

这里 $s_i=V_{x,i},\ S_i=V_{xx,i}$。这组公式对任意给定仿射策略均可用。代码用加过 $\rho I$ 的控制块回代，对 $S_i$ 作对称化。若另用未正则化模型评价策略，须换回该模型的系数。

若策略来自同一模型的无约束最小化，利用 $q+Hk=0$ 和 $G+HK=0$ 可将整组结果化简为

$$
\Delta V=-\tfrac12k^\top Hk,\quad
s_i=Q_x-K^\top Hk,\quad S_i=Q_{xx}-K^\top HK.
$$

固定活动集下只保证自由行驻点条件。$K_C=0$ 时仍可得到 $s_i=Q_x+G^\top k$ 和 $S_i=Q_{xx}-K^\top HK$，但边界处的 $q_C+(Hk)_C$ 可以非零。**钳制行没有反馈，钳制值依然影响价值梯度。**

### 1.3 增广拉格朗日如何进入局部模型

每个标量等式 $c(x,u)=0$ 配一个自由乘子 $\lambda$，每个不等式 $g(x,u)\le0$ 配一个非负乘子。各自的罚系数为 $\mu>0$。用 $[a]_+=\max(0,a)$。本项目采用 [Howell、Jackson 与 Manchester，ALTRO，§II](https://www.ri.cmu.edu/app/uploads/2020/06/altro-iros.pdf#page=2) 中 AL-iLQR 的思路。具体激活条件以[代价求值代码](../src/core/iLQR/ilqr_cost.cpp#L296)为准。

$$
\begin{aligned}
\mathcal A_{=}(c)&=\lambda c+\tfrac12\mu c^2,\\
\mathcal A_{\le}(g)&=
\begin{cases}
\lambda g+\tfrac12\mu g^2,&g>0\ \text{or}\ \lambda>0,\\
0,&g\le0\ \text{and}\ \lambda=0 .
\end{cases}
\end{aligned}
$$

把相应项加在残差所在的节点。尤其当 $\lambda>0$ 时，即使 $g<0$，代码仍计入整项。这与按 $\lambda+\mu g>0$ 激活的分段公式存在差别。外层更新为

$$
\lambda^+_{=}=\lambda_{=}+\mu c,\qquad
\lambda^+_{\le}=[\lambda_{\le}+\mu g]_+ .
$$

对激活的光滑标量残差 $r$，记 $a_r=\nabla r$。直接求导得

$$
\nabla\mathcal A=(\lambda+\mu r)a_r,\qquad
\nabla^2\mathcal A=\mu a_ra_r^\top+(\lambda+\mu r)\nabla^2r .
$$

求解器的 Gauss–Newton（GN）近似只保留 $\mu a_ra_r^\top$。例如 $r=v^2-v_{\max}^2$ 时，速度方向保留 $4\mu v^2$，省去 $2(\lambda+\mu r)$。线性残差在固定激活区内没有这项误差。分段点、角度分支切口和绝对值尖点要单独处理。

<a id="shooting"></a>

### 1.4 多重打靶、线性前推与非线性前推

**为什么允许缺陷。** 参考路径只有几何信息。若从初态按零控制一直积分，结果通常偏离后半段路径。多重打靶（multiple shooting，MS）保留部分节点的独立状态，从每个节点向下一个节点积分。每段内部遵循动力学，在接头记录偏差。这里的打靶节点是数值分段点，换挡接缝是行驶方向改变的位置，两者没有一一对应关系。

#### 1.4.1 右端缺陷与后向传递

令 $\mathcal I$ 是打靶节点集合。建立名义轨迹时固定 $\bar x_0$，若 $i+1\notin\mathcal I$ 就用积分值覆盖该点，否则保留注入状态。按**右端节点**存储

$$
d_0=0,\qquad d_{i+1}=f_i(\bar x_i,\bar u_i)-\bar x_{i+1}.
$$

非打靶点 $d_{i+1}=0$。航向有多个等价表示。[建立名义轨迹](../src/core/iLQR/ms_ilqr.cpp#L348)时将航向缺陷归一化到 $[-\pi,\pi]$，并用积分航向减去此缺陷，得到同一分支上的打靶航向。这样既避免接近 $2\pi$ 的假缺陷，也能在零步长复现名义轨迹。反解虚拟控制时同样取短角差。

要求线性化后的新轨迹满足动力学，有

$$
\xi_{i+1}=d_{i+1}+A_i\xi_i+B_i\nu_i .
$$

把上式代入下一点价值模型 $V_{i+1}(\bar x_{i+1})+(s')^\top\xi_{i+1}+\frac12\xi_{i+1}^\top S'\xi_{i+1}$。缺陷产生常数 $(s')^\top d+\frac12d^\top S'd$，也通过交叉项改变梯度。于是

$$
\begin{aligned}
z_{i+1}&=s'+S'd_{i+1},\\
Q_x&=\ell_x+A^\top z_{i+1},\qquad q=\ell_u+B^\top z_{i+1},\\
Q_{xx}&=\ell_{xx}+A^\top S'A,\qquad G=\ell_{ux}+B^\top S'A,\\
H&=\ell_{uu}+B^\top S'B+\rho I_m .
\end{aligned}
$$

从 $s_N=\phi_x,\ S_N=\phi_{xx}$ 开始，沿 $i=N-1,\ldots,0$ 计算这些块，解 §1.2 的 Box-QP，回代得到 $s_i,S_i$。这解释了[回推中缺陷的正号](../src/core/iLQR/ms_ilqr.cpp#L545)。换用相反的缺陷定义时，前后两次传播的符号都要改。

#### 1.4.2 闭环试探轨迹

给定回推的 $k_i,K_i$，从 $\hat x_0=\bar x_0$ 开始，对每个全轨迹步长 $\alpha\in[0,1]$ 做一次[非线性前推](../src/core/iLQR/ms_ilqr.cpp#L686)

$$
\begin{aligned}
\hat u_i&=\Pi_{[u_i^-,u_i^+]}\!\left(\bar u_i+\alpha k_i+K_i(\hat x_i-\bar x_i)\right),\\
\hat x_{i+1}&=f_i(\hat x_i,\hat u_i)-(1-\alpha)d_{i+1}.
\end{aligned}
$$

由定义立刻得到 $\hat d_{i+1}=(1-\alpha)d_{i+1}$。$\alpha=0$ 时逐步复现名义轨迹，$\alpha=1$ 时消除全部打靶缺陷。若起初 $d=0$，任意步长都按真实离散方程积分，这也是单打靶的前推形式。中间步长通常仍有缺陷。

**两处控制限值的作用不同。** Box-QP 决定局部受限最优解及反馈。即使 $\bar u_i$ 和 $\bar u_i+k_i$ 可行，叠加反馈后仍可能越界。实际前推先对整项投影，再用同一个 $\hat u_i$ 积分、计价和保存。常规回溯与增益复用共用此路径。初始控制非有限或位于盒外时拒绝输入，避免零步长改变名义点。

#### 1.4.3 从全步方向预测变化量

在 $\alpha=0$ 对上式求右导数。令 $\chi_i=\partial_\alpha\hat x_i(0),\ \psi_i=\partial_\alpha\hat u_i(0)$，则

$$
\chi_0=0,\qquad \psi_i=\Pi_{T_i}(k_i+K_i\chi_i),\qquad
\chi_{i+1}=A_i\chi_i+B_i\psi_i+d_{i+1}.
$$

$T_i$ 是控制盒在 $\bar u_i$ 处的切锥。上界处取 $\min(0,\psi_{\rm raw})$，下界处取 $\max(0,\psi_{\rm raw})$，内部保留原方向。对已经饱和且试图继续外推的分量，方向导数为零。投影随步长改变活动集时，二次预测只描述初始邻域。

这就是[线性前推](../src/core/iLQR/ms_ilqr.cpp#L623)。令 $t_i=(\chi_i^\top,\psi_i^\top)^\top$，按 $(x,u)$ 堆叠阶段导数，$L_i$ 为运行代价的二阶模型。一次成功回推后计算并缓存

$$
\begin{aligned}
EC_1&=\sum_{i=0}^{N-1}\nabla\ell_i^\top t_i+\phi_x^\top\chi_N,\\
EC_2&=\sum_{i=0}^{N-1}t_i^\top L_i t_i+\chi_N^\top\phi_{xx}\chi_N,\\
L_i&=\begin{bmatrix}\ell_{xx}&\ell_{ux}^\top\\ \ell_{ux}&\ell_{uu}\end{bmatrix}_i .
\end{aligned}
$$

这里评价的是增广代价，**不额外加入回推阻尼**。$EC_2$ 使用线性化状态方向，略去非线性轨迹关于步长的二阶变化。在线性动力学和二次代价下，若投影未引起策略分段变化，该模型对固定仿射策略精确。一般情形仍须用非线性前推检查。相关推导见 [Li 等，A Unified Perspective on Multiple Shooting in Differential Dynamic Programming，§IV](https://arxiv.org/pdf/2309.07872#page=4)。

#### 1.4.4 线搜索、阻尼与内层退出

以 $d$ 表示所有缺陷的堆叠向量，定义评价函数（merit function）和**带符号**的预测变化量

$$
\begin{aligned}
M&=J_{\rm aug}+\mu_m\lVert d\rVert_2,\\
\Delta M_{\rm pred}(\alpha)
&=\alpha EC_1+\tfrac12\alpha^2 EC_2-\alpha\mu_m\lVert d\rVert_2 .
\end{aligned}
$$

最后一项由缺陷精确缩放得到。$\mu_m$ 惩罚动力学缺陷，$\mu$ 惩罚一般约束，$\rho$ 正则化局部控制块。三者用途不同。当前 $\mu_m$ 初始为 100，在同一内层实例上按终端与幅值罚系数最大值的 0.001 倍抬高下限，封顶 1000。

[常规搜索](../src/core/iLQR/ms_ilqr.cpp#L775)从 $\alpha=1$ 开始折半，检查候选值有限且

$$
M(\hat x,\hat u)\le M(\bar x,\bar u)+0.1\min(0,\Delta M_{\rm pred}(\alpha)).
$$

预测为负时要求充分下降。预测为正时另外要求实际值严格下降，预测为零时允许持平。[增益复用](../src/core/iLQR/ms_ilqr.cpp#L808)用上一次缓存的方向和预测量试一次全步，另要求预测为负，失败后重新回推。这里的 $\alpha$ 与 Box-QP 内部的 $\beta$ 作用于不同问题。

- 回推失败或整轮回溯失败时，增大 $\rho$ 并重做整个回推。接受后减小 $\rho$。普通模式初值 $10^{-4}$，失败乘 10，成功乘 0.5，范围 $[10^{-9},10^9]$。正则化溢出时编排层冷重启内层重试一次。
- [内层收敛出口](../src/core/iLQR/ms_ilqr.cpp#L248)均要求 $\lVert d\rVert_\infty\le10^{-3}$。其余条件二选一，分别为增广代价相对变化小于 $10^{-4}$，或本轮执行过回推且回推中 $\max_i\lVert\Pi_{[l_i,b_i]}(-q_i)\rVert_\infty<10^{-5}$。相对变化的分母为 $\max(10^{-12},\lvert J_{\rm old}\rvert)$。
- 后者在名义增量零处计算单位步长投影梯度，联合模式还要求剩余缺陷为零。原始 $q_i$ 在受限最优点可以非零。局部 QP 的投影梯度、内层停机信号、全轨迹 KKT 条件和最终交付检查应分别理解。内层用完 10 次预算后，外层仍可量测当前轨迹。

### 1.5 虚拟控制与多重打靶的统一建模

<a id="virtual-seed"></a>

当前 `use_virtual_control=false` 时使用 §1.4 的稀疏打靶。开启时，同一状态网格的每个节点都可以注入，**虚拟控制就是物理缺陷的反号**。求解器从首次建立名义轨迹开始就使用传入的代价、导数和地图。原有 AL 外层及换向门控逻辑保留。旧版的[无地图 VC 预求解](milestones/milestone-012/virtual-control.md)只作历史对照。

#### 1.5.1 由缺陷构造有界的虚拟控制

固定初态，令 $d=f_i(\bar x_i,\bar u_i)-\bar x_{i+1}$，航向分支按 §1.4 对齐。记 $g=\lVert d\rVert_2$，$p=-d/g$。当 $g>0$ 时，当前虚拟控制 $w=gp$ 恰好补偿打靶缺陷。用一个标量 $s$ 表示**全步后保留的长度**，允许保留的方向限于已有偏差。令

$$
0\le s\le b,\qquad b=
\begin{cases}
\gamma g,&g>\varepsilon_d,\\
0,&g\le\varepsilon_d,
\end{cases}
\qquad 0\le\gamma<1.
$$

$g=0$ 时无需计算 $p$。$b=0$ 时使用普通二维 Box-QP。这样既无法凭空创造新方向的虚拟运动，也能使小缺陷在全步消失。若一步就要求 $s=0$，得到强制闭合的逐点打靶。

线性化后的全步方向与代价为

$$
\xi_{i+1}=A_i\xi_i+B_i\nu_i+d+ps,\qquad
J_{\rm joint}=J_{\rm aug}+\tfrac12\sum_i R h_i g_i^2 .
$$

$R$ 固定。当前点用 $g_i$，全步试探后用剩余长度 $s_i$，部分步按实际剩余缺陷计算。没有第二套独立的虚拟控制动力学或第二份缺陷。$J_{\rm aug}$ 内所有当前问题的业务项始终参与。评价函数仍加 $\mu_m\lVert D\rVert_2$，其中 $D$ 为全时域缺陷堆叠向量，用于线搜索。

#### 1.5.2 同一 Riccati 回推中的局部问题

对 $b>0$ 的步，令 $y=(\nu^\top,s)^\top$，$z=s'+S'd$ 沿用 §1.4 中的价值导数记号。$s'$ 表示下一时刻价值梯度，与标量 $s$ 区分。用 $B$ 和 $p$ 共同传播扰动，得到

$$
\begin{aligned}
q_y&=\begin{bmatrix} Q_u \\ p^\top z\end{bmatrix},&
G_y&=\begin{bmatrix} Q_{ux}\\ p^\top S'A\end{bmatrix},\\
H_y&=\begin{bmatrix}
H & B^\top S'p\\ p^\top S'B & p^\top S'p+R h_i
\end{bmatrix}.
\end{aligned}
$$

前两维仍采用 §1.2 的增量盒，最后一维用 $[0,b]$。在三维盒内求解，按自由行获得反馈，按**完整三维策略**回代。三维只增加一个方向，和允许 $w\in\mathbb R^n$ 任意变化的稠密 VC 问题有不同的可行域。旧版在每一步对七维虚拟控制块进行 Schur 消元。当前通过 $w=-d$ 统一表示物理偏差，同时约束允许的残差方向。两种局部问题的可行域不同。见 [solveJointStep](../src/core/iLQR/ms_ilqr.cpp)。

#### 1.5.3 前推、收缩与退出

用 $(a,L)$ 记策略最后一行的前馈和反馈。设 $e_i=\hat x_i-\bar x_i$，物理控制仍先投影到真实控制盒。试探时取

$$
r_i(\alpha)=(1-\alpha)g_i+
\Pi_{[0,\alpha b_i]}(\alpha a_i+L_i e_i),\qquad
\hat x_{i+1}=f_i(\hat x_i,\hat u_i)+p_i r_i(\alpha).
$$

于是 $\lVert\hat d_{i+1}\rVert_2\le[1-\alpha(1-\gamma)]g_i$。零步复现名义轨迹，全步至多保留 $\gamma$ 比例。缺陷改变会使反馈的最后一维失去原坐标基，只有在已闭合轨迹上才允许复用旧增益。

沿 §1.4 的线性方向，令 $\Delta g_i=\Pi_{[0,b_i]}(a_i+L_i\chi_i)-g_i$。线性前推的缺陷校正改为 $-p_i\Delta g_i$。$EC_1,EC_2$ 分别加入 $\sum_i R h_i g_i\Delta g_i$ 和 $\sum_i R h_i(\Delta g_i)^2$。评价函数预测中的缺陷变化为

$$
\mu_m\left(\sqrt{\sum_i(g_i+\alpha\Delta g_i)^2}
-\sqrt{\sum_i g_i^2}\right).
$$

平方和的三个系数只需一次线性前推，实际接受仍用非线性试探值。联合模式要求剩余缺陷全部闭合才能报告收敛。两阶段均从固定首态独立重放真实控制，途中不重置，在求解网格上要求最大分量偏差不超过 $10^{-8}$，重定时后另做 §2.7 的累计航向检查。

初始阻尼使用首次运行代价的曲率标度。对每步取 $c_i=\max_j(\ell_{xx,i})_{jj}$。若 $c_i>Rh_i$，用它参与取最大值 $c_*$，空集取零。阻尼取 $\operatorname{clip}(\tau c_*,\rho_{\rm init},\rho_{\max})$。只在联合模式的首次非零缺陷建模时计算，后续按相同的 LM 规则升降。它改变局部步长的尺度，既不改变代价权重，也不屏蔽任何业务项。本次使用的系数为 4，固定缺陷罚权 $R=1000$，保留比例 $\gamma=0.075$，小缺陷阈值 $\varepsilon_d=10^{-3}$。这些量依赖单位与坐标，迁移到其他模型需要重新标定。见[受控实验](milestones/milestone-012/unified.md)。

### 1.6 复杂度

相邻时刻通过 $s',S'$ 耦合。按稠密矩阵算，一次无约束 Riccati 回推的典型代价为

$$
O\!\left(N(n^3+n^2m+nm^2+m^3)\right).
$$

各项分别涉及 $A^\top S'A$、混合块、控制块和控制分解。Box-QP 还要计入活动集迭代与分解次数。固定 $n,m$ 及每步迭代预算时，每次扫描对 $N$ 线性，缓存每步导数和增益需要 $O(N(n^2+nm+m^2))$ 空间。总成本还取决于回溯、外层轮数和外圆查询数。将全部控制凝聚成一个稠密系统后做通用分解的 $O((Nm)^3)$ 估计只适用于该种处理方式，不能概括利用时序稀疏性的算法。

<a id="vehicle"></a>

## 2. APA 的离散最优控制问题

### 2.1 参考路径、状态与初始猜测

以后轴中心 $p=(p_x,p_y)^\top$ 为位置，$\theta$ 为车身朝向，$\delta$ 为等效前轮转角，$L$ 为轴距。正车速沿车头方向。按[实际分量顺序](../src/core/iLQR/ilqr_reference_builder.h#L19)排列

$$
x=(p_x,p_y,\theta,v,a,\delta,\omega)^\top,\qquad
u=(j,\eta)^\top,\qquad j=\dot a,\quad \omega=\dot\delta,\quad \eta=\dot\omega .
$$

| 量 | 单位 | 当前建模方式 |
|---|---|---|
| $p_x,p_y,\theta$ | m、m、rad | 参考跟踪、终点约束、车身外圆避障 |
| $v,a$ | m/s、m/s² | 状态幅值 AL，配置上限 1.5、1.0，终点目标为零 |
| $\delta,\omega$ | rad、rad/s | 状态幅值 AL，配置上限 0.47728、0.4 |
| $j,\eta$ | m/s³、rad/s² | 回推控制盒，配置上限 1.5、1.0 |

幅值限制均按绝对值理解。[求解入口](../src/core/iLQR/ilqr_solver.cpp)将 $\delta_{\max},\omega_{\max}$ 收紧至不超过车辆转角、转角速率限制，$a_{\max}$ 同时受加速上限和减速能力绝对值限制。$\eta$ 是前轮角的二阶时间导数。方向盘角与前轮角之间的传动关系不在这个模型中。

**从路径到时间网格。** 当前启用 [Reeds–Shepp 短接](../src/core/iLQR/ilqr_reference_builder.cpp#L265)，在机动段起点及全局终点之间尝试替换子路径。短接半径为 $L/(0.84\tan\delta_{\max})$，受出发方向、长度、地图范围和采样碰撞条件限制。短接改变的是参考路径。后续两阶段各自按输入几何重建网格。

令 $S_{\rm ref}$ 为输入折线累计的**无符号**弧长，标称采样间距 $d_s=0.06$ m，当前时间步长 $h=0.1$ s。短于一个标称间距的输入被拒绝。[参考构建器](../src/core/iLQR/ilqr_reference_builder.cpp#L449)采用

$$
N=\max\!\left(1,\operatorname{round}(S_{\rm ref}/d_s)\right),\qquad
\Delta s=S_{\rm ref}/N,\qquad T=\sum_{i=0}^{N-1}h_i=Nh .
$$

位置按弧长线性插值，朝向沿归一化角差插值。$\operatorname{wrap}(\theta)$ 使用 `std::remainder` 对 $2\pi$ 取余，落入 $[-\pi,\pi]$。相邻非零行驶方向反号的分段边界映射为换向点（cusp）。打靶集合为 $\{0,35,70,\ldots\}\cap[0,N]$ 与全部 cusp、末点 $N$ 的并集。每次求解期间网格固定，优化后的相邻位置间距可以变化。驻留重定时另行改变交付时长。

**初值与边界条件。** 记 $\sigma_i\in\{-1,0,1\}$ 为参考机动段方向，$\operatorname{clip}_b$ 表示截断到 $[-b,b]$。在 cusp 上取后段方向。当前[初值提取](../src/core/iLQR/ilqr_reference_builder.cpp#L522)为

$$
\begin{aligned}
v_i^0&=\operatorname{clip}_{v_{\max}}(\sigma_i\Delta s/h),\\
\Delta\theta_i^{\rm ref}&=\operatorname{wrap}(\theta_{i+1}^{\rm ref}-\theta_i^{\rm ref}),\\
\delta_i^0&=\operatorname{clip}_{\delta_{\max}}\!\left(
\arctan\frac{L\sigma_i\Delta\theta_i^{\rm ref}}{\Delta s}\right),\quad i<N .
\end{aligned}
$$

末点沿用前一点转角。$a^0,\omega^0$ 分别由 $v^0,\delta^0$ 的中心差分得到，端点用单侧差分，再裁剪到状态幅值范围。内部换向点的 $a^0,\omega^0$ 置零，避免把跨方向的差分尖峰作为下一段的恒加速度和恒角速率。换向点保留出段速度符号，这一步不锁定优化后的换向。阶段一初始控制全零。内层用传入状态的首点固定 $x_0$，所以冷启动的初速和初始转角也来自这套估计，不能额外假设起步静止。其余独立状态仅在打靶点注入。

**倒车符号需要区分。** 纯滚动条件下 $\dot\theta=v\tan\delta/L$，沿无符号弧长 $s$ 有 $d\theta/ds=\operatorname{sign}(v)\tan\delta/L$。在方向固定且非零的区间，若要由几何估算物理转角，应在反解中使用带符号距离 $\sigma_i\Delta s$。因 $\sigma_i=\pm1$ 时其倒数等于自身，公式使用方向乘子。未知方向以零转角初始化。跨换向点的区间不能简单套用单一方向。

### 2.2 半隐式自行车模型及完整一阶雅可比

令 $e(\theta)=(\cos\theta,\sin\theta)^\top,\ e_\perp(\theta)=(-\sin\theta,\cos\theta)^\top$。连续运动学为

$$
\dot p=ve(\theta),\qquad \dot\theta=\frac{v}{L}\tan\delta,\qquad
\dot v=a,\quad\dot a=j,\quad\dot\delta=\omega,\quad\dot\omega=\eta.
$$

因此 $v=0$ 时车身瞬时位置和朝向不变，前轮仍可按 $\omega$ 改变转角。模型能表达静止打轮。一个低速窗是否真的停车，还取决于该窗的速度约束及输出，见 §2.6。

以下 $h=h_i$，上标 $+$ 表示下一采样点。[BicycleDynamics::step](../src/core/iLQR/bicycle_dynamics.cpp#L14) 先更新加速度和转角速率，再使用更新后的数值逐级积分

$$
\begin{aligned}
a^+&=a+hj,&\omega^+&=\omega+h\eta,\\
v^+&=v+ha^+,&\delta^+&=\delta+h\omega^+,\\
\Delta\theta&=\frac{h}{L}v^+\tan\delta^+,&
\theta_m&=\theta+\tfrac12\Delta\theta,\\
\theta^+&=\theta+\Delta\theta,& p^+&=p+h v^+e(\theta_m).
\end{aligned}
$$

更新航向时不作 wrap。中点朝向改善弯道位移方向的近似。以常跃度为例，连续积分给出 $v^+=v+ha+\frac12 h^2j$，代码给出 $v+ha+h^2j$。因此整条半隐式链一般只有一阶全局精度。

**怎样复现 $A_i,B_i$ 的每一列。** 对任意输入扰动 $(dx,du)$ 保持 $h,L$ 不变，按更新顺序求微分

$$
\begin{aligned}
da^+&=da+h\,dj,& d\omega^+&=d\omega+h\,d\eta,\\
dv^+&=dv+h\,da^+,&d\delta^+&=d\delta+h\,d\omega^+,\\
d(\Delta\theta)&=\frac hL\left(\tan\delta^+\,dv^+
+v^+\sec^2\delta^+\,d\delta^+\right),\\
d\theta^+&=d\theta+d(\Delta\theta),&
d\theta_m&=d\theta+\tfrac12d(\Delta\theta),\\
dp^+&=dp+h\,e(\theta_m)\,dv^+
+h v^+ e_\perp(\theta_m)\,d\theta_m .
\end{aligned}
$$

将输出按 §2.1 的状态顺序堆叠，得到 $dx^+=A_i dx+B_i du$。依次代入九个基向量即可构造 $A_i\in\mathbb R^{7\times7}$ 和 $B_i\in\mathbb R^{7\times2}$。例如 $\partial v^+/\partial j=h^2$，$\partial\theta^+/\partial\eta=h^3v^+\sec^2\delta^+/L$。靠近 $\lvert\delta^+\rvert=\pi/2$ 时雅可比会病态，状态幅值软罚本身不能排除这样的试探点。

<a id="cost"></a>

### 2.3 目标函数、状态幅值与终端约束

令 $r$ 为从零开始的外层轮数，$\mathcal S$ 为 ESDF 采样节点集合，$\zeta_r$ 为避障权重倍率。两种模式共用的[代价求值器](../src/core/iLQR/ilqr_cost.cpp#L125)计算

$$
\begin{aligned}
\ell_{i,\rm smooth}&=\tfrac12 h_i(w_jj_i^2+w_\eta\eta_i^2),\\
\ell_{i,\rm track}&=\tfrac12 h_i\left(
 w_{p,i}^{(r)}\lVert p_i-p_i^{\rm ref}\rVert^2+
 w_\theta\operatorname{wrap}(\theta_i-\theta_i^{\rm ref})^2\right),\\
J_{\rm base}
 &=\sum_{i=0}^{N-1}(\ell_{i,\rm smooth}+\ell_{i,\rm track})
 +\zeta_r\sum_{i\in\mathcal S}\Phi(x_i),\\
J_{\rm aug}
 &=J_{\rm base}
 +\sum_{i=0}^{N}\sum_{a=1}^5\mathcal A_{\le}(g_{i,a})
 +\sum_{i=0}^{N-1}\mathcal G_i
 +\sum_{a=1}^5 \mathcal A_{=}(c_{N,a}).
\end{aligned}
$$

$\mathcal G_i$ 在阶段一为零，阶段二包含符号、接缝与驻留约束。时间权重 $h_i$ **只乘平滑和跟踪项**。AL 与 ESDF 按节点累加。改变采样间隔或抽样步幅会改变这些代价的相对尺度。目标中没有显式最短时间项或整数换挡次数项。

- 平滑权重 $w_j=w_\eta=1$，航向权重 $w_\theta=10$。控制二次项贡献 $\ell_u=h_i R u_i,\ \ell_{uu}=h_iR$，其中 $R=\operatorname{diag}(w_j,w_\eta)$。远离角度切口时，位姿跟踪 Hessian 为 $h_i\operatorname{diag}(w_{p,i}^{(r)},w_{p,i}^{(r)},w_\theta)$。当前运行代价没有直接的状态与控制交叉项，$G$ 仍会从动力学回推产生。
- 阶段一普通节点取 $w_{p,i}^{(r)}=20(0.3)^r$，首、末机动段含共享边界保持 20。只有位置跟踪退火。若整条路径都被这两个区间覆盖，就没有普通节点可以退火。
- 全部状态节点 $0\le i\le N$ 各有五个不等式。速度、加速度和转角速率用平方形式，前轮角用双侧线性形式

$$
g_i=\begin{bmatrix}
v_i^2-v_{\max}^2\\ a_i^2-a_{\max}^2\\
\omega_i^2-\omega_{\max}^2\\
\delta_i-\delta_{\max}\\ -\delta_i-\delta_{\max}
\end{bmatrix}\le0,\qquad
c_N=\begin{bmatrix}
p_{x,N}-p_{x,g}\\ p_{y,N}-p_{y,g}\\
\operatorname{wrap}(\theta_N-\theta_g)\\ v_N\\ a_N
\end{bmatrix}=0 .
$$

终端目标位姿取参考末点。[终端求值](../src/core/iLQR/ilqr_cost.cpp#L242)同时累计五维位姿与停车等式、五维状态幅值不等式及终点 ESDF 罚。设 $\mathcal B_N=\sum_a\mathcal A_{\le}(g_{N,a})$。终端没有运行跟踪项或令 $\delta_N,\omega_N$ 回零的等式。令 $C=\partial c_N/\partial x_N$，远离角度切口时它选取前五个状态分量，故终端回推种子为

$$
\begin{aligned}
D_N&=\operatorname{diag}(\mu_N),\\
s_N&=C^\top(\lambda_N+D_N c_N)+\nabla\mathcal B_N+\zeta_r\widetilde\Phi_x(x_N),\\
S_N&=C^\top D_N C+\widetilde{\nabla^2\mathcal B_N}+\zeta_r\widetilde\Phi_{xx}(x_N).
\end{aligned}
$$

**规划限值与物理限值分开。** 求解器中幅值残差的 $\delta_{\max}$ 使用 $\delta_{\rm phys}/(1+\varepsilon_g)$，$\varepsilon_g=0.021$ 是归一化不等式容差。即使 AL 留下该容差范围内的转角残差，上界也不超过物理值。前端短接仍按物理上限计算，初值构建与两阶段求解使用预留后的上限，最终按实际车辆和配置上限复验。幅值乘子和残差长度为 $5(N+1)$。

### 2.4 ESDF 外圆避障

对车体坐标中的外圆圆心 $b_a$ 和半径 $R_c$，世界坐标圆心为 $y_a=p+R(\theta)b_a$，$R(\theta)$ 为二维旋转矩阵。令 $D(y)$ 为欧氏有符号距离场（ESDF）在该点的值。安全和舒适两档分别取 $(m_b,W_b)=(0.02\ \mathrm m,100),(0.20\ \mathrm m,10)$。定义

$$
C_{ab}=R_c+m_b-D(y_a),\qquad
\Phi(x)=\sum_{a,b}W_b[C_{ab}]_+^3 .
$$

当 $C_{ab}>0$ 时，设 $J_a=\partial y_a/\partial x=[I_2,\ R'(\theta)b_a,\ 0_{2\times4}]$，$\tilde g=-J_a^\top\widetilde{\nabla D}(y_a)$。每项贡献为

$$
\widetilde{\nabla\Phi}_{ab}=3W_b C_{ab}^2\tilde g,\qquad
\widetilde{\Phi}_{xx,ab}=6W_b C_{ab}\tilde g\tilde g^\top .
$$

对精确光滑距离求二阶导还会出现 $3W_b C_{ab}^2\nabla^2 C_{ab}$。代码略去该项，保留半正定外积。标量函数 $[C]_+^3$ 是 $C^2$ 的，栅格复合函数的光滑性另受插值限制。[地图查询](../src/spatial/esdf_map.cpp#L100)分别插值距离和预计算梯度，后者通常不等于前者的解析梯度。

- [外圆求值](../src/core/iLQR/esdf_constraint.cpp#L88)按 `stride` 选运行节点，终点单独加入一次。当前步幅为 1，$\zeta_r=\min(50,1^r)=1$。远圆可通过缓存距离与圆心位移上界筛除。该罚项没有 AL 乘子。
- 图外点 $y$ 投影到地图矩形得 $p_b$，恢复场取 $D(p_b)-\lVert y-p_b\rVert$，沿指回地图的方向给近似梯度，忽略边界基值的切向变化。非有限距离按距离零计罚且不给梯度。另有前推位置守卫，当前拒绝后轴中心超出地图向外扩展 2 m 的候选。
- $D-R_c=0.01$ m 时，安全余量罚已激活，圆仍未侵入。交付检查量是 $[R_c-D]_+$。**正安全余量与允许的侵入深度方向相反**，即使阈值都写作 0.02 m 也不能混用。

<a id="outer"></a>

### 2.5 AL 外层调度与收敛口径

每一轮先固定权重，按 §1.4 解内层，再[量测约束](../src/core/iLQR/al_outer_loop.cpp#L138)。若满足终止条件，直接返回。否则在预算内更新乘子、罚系数和下一轮代价。下一轮以本轮状态、控制热启动，先将状态中的 $\delta$ 投影到幅值范围，再重新建立名义轨迹和缺陷。这次投影只作用于热启动。

**残差的单位。** 乘子更新使用 §2.3 的原始残差。幅值诊断与罚系数调度使用[归一化尺度](../src/core/iLQR/al_outer_loop.h#L92)

$$
s_g=(2v_{\max}^2,2a_{\max}^2,2\omega_{\max}^2,
\delta_{\max},\delta_{\max})^\top,\qquad
e_{i,a}=[g_{i,a}/s_{g,a}]_+ .
$$

例如速度为上限的 $1+\epsilon$ 倍时，该分量为 $\epsilon+\epsilon^2/2$（$\epsilon\ge0$）。它与相对超限量在一阶近似下相等。终端罚系数增长使用原始五维 $\lVert c_N\rVert_2$。缺陷范数也直接混合不同物理量的数值，容差依赖当前单位。

**罚系数如何增长。** 阶段一首轮乘子为零，终端与幅值 $\mu$ 均为 1。若还需迭代，[第一次更新](../src/core/iLQR/al_outer_loop.cpp#L230)先标定终端罚系数

$$
\mu_{\rm term}^{0}=\operatorname{clip}_{[10^2,10^6]}
\left(\frac{J_{\rm base}}{\max(\lVert c_N\rVert_2^2,10^{-4})}\right).
$$

随后按 §1.3 更新乘子。首次只记录违反度，之后若当前违反度大于上轮的 0.9 倍，相关罚系数乘 5，封顶 $10^6$。当前两个阶段都按幅值分量分别调度。阶段二另外对方向、接缝和驻留的联合违反度使用一组罚系数，初值为 10。普通轮次的更新顺序是先用本轮系数更新乘子，再确定下一轮系数。

**外层何时报告收敛。** [编排层](../src/core/iLQR/apa_ilqr_solver.cpp#L233)要求下表适用的各行同时成立。

| 检查 | 当前阈值 |
|---|---|
| 终点后轴位置误差、归一化航向误差绝对值 | 0.05 m、1.5° |
| 全节点最大归一化幅值违反度 $\max_{i,a} e_{i,a}$ | 0.021 |
| 所有打靶缺陷的最大分量绝对值 $\lVert d\rVert_\infty$ | $10^{-3}$ |
| 阶段二的最大方向违反度、驻留超速量、接缝速度绝对值 | 各 0.01 m/s |

$v_N,a_N$ 参与终端 AL 代价和乘子更新，表中的终点判据只检查位姿。ESDF 代价和控制超限由后续交付门复验。开启 VC 后，外层还要求 §1.5.3 的缺陷清零与连续重放通过。阶段一最多 30 轮，阶段二最多 16 轮。阶段二还可能因连续两轮内层已停稳且未达标组请求增长但罚系数已到顶而提前退出。此状态不计为收敛。

<a id="seams"></a>

### 2.6 方向恢复、阶段二精化与驻留重定时

#### 2.6.1 从速度序列得到机动段

阶段一不强制原始 cusp 处 $v=0$，也不逐段锁定速度符号。优化后某次反号可以消失。能否减少换向，取决于平滑项、跟踪、避障和边界条件的共同作用。

[符号游程分析](../src/core/iLQR/ilqr_post_stage.cpp#L53)在 $v\ge0.02$ m/s 时确认前进，在 $v\le-0.02$ m/s 时确认倒车，中间区域保持原先判断，首次确认相反方向时划段。首末段保留。对长度小于 0.05 m 的内部短段，若归一化**车身航向变化**的绝对值大于 0.1 rad 则判为 `PIVOT` 并拒绝，否则标记为 `UNKNOWN` 供修剪。这里不能用前轮转角变化代替车身朝向变化。

阶段二按修剪后几何重新采样。开启 VC 时，若有效修剪路径变短，优先保留阶段一的网格步数与时间预算，以免过度缩短制动和换向时间。该规则独立于虚拟控制罚权。随后插值阶段一的 $v,a,\delta,\omega$，用 $a,\omega$ 的一阶差分重建 $j,\eta$ 并裁入盒内。终端对偶量可续接，幅值对偶量按维度匹配续接。位置跟踪统一固定为 $\max(w_{\rm last},0.015)$，其中 $w_{\rm last}$ 是阶段一末轮普通节点的跟踪权重。ESDF 倍率重新按外层轮数调度。

#### 2.6.2 接缝与驻留窗约束

[门控计划](../src/core/iLQR/ilqr_post_stage.cpp#L159)在每个适用节点写入以下残差，再按 §1.3 组成 $\mathcal G_i$。

| 位置 | 残差 | 意义 |
|---|---|---|
| 已知方向的段内节点 | $-\sigma_i v_i\le0$ | 允许同向或零速 |
| 保留的换向接缝 $i=c$ | $v_c=0$ | 清除该点的方向约束，单独要求零速 |
| 驻留窗内 | $\lvert v_i\rvert-v_{\rm dwell}\le0$ | 当前 $v_{\rm dwell}=0.05$ m/s |

在 $v=0$ 处，代码取绝对值的次梯度为 0。门控计划与外层量测覆盖 $N+1$ 个节点，代价求值只在 $i<N$ 的运行节点累加门控项。末点若配置了方向或窗口条件，仍由外层量测，但直接的终端控速项来自 $c_N$。

**静止打轮的时间下界。** 从接缝两侧向外寻找速度绝对值超过 $v_{\rm dwell}$ 的邻近点，用其转角差绝对值估计 $D_\delta$。假设转向起止角速度均为零，允许 $\lvert\omega\rvert\le\Omega,\ \lvert\eta\rvert\le E$。理想最短时间控制先以角加速度 $E$ 加速，再减速至零。若峰值 $\sqrt{E D_\delta}$ 超过 $\Omega$，中间补匀速段。按角速度曲线面积得到

$$
T_{\rm steer}(D_\delta)=
\begin{cases}
2\sqrt{D_\delta/E},&D_\delta\le\Omega^2/E,\\
D_\delta/\Omega+\Omega/E,&D_\delta>\Omega^2/E .
\end{cases}
$$

[窗口规划](../src/core/iLQR/ilqr_post_stage.cpp#L192)按转向与换挡可以并行计时。令 $T_*=\max(T_{\rm steer},T_{\rm shift})$，当前 $T_{\rm shift}=0.4$ s。以接缝为中心取半宽 $\lceil T_*/(2h)\rceil$ 个区间，再按端点和相邻窗口裁剪。优化结束后在候选状态上重测转角差，按新的 $T_*$ 取目标驻留时长 $T_{\rm dwell}=1.2T_*$。

这是给驻留窗分配时间的模型。窗内允许低速，端点角速度也没有被强制为零。仅凭 $T_{\rm dwell}$ 无法证明输出包含一段位置严格固定、执行器全程可行的原地打轮轨迹。

#### 2.6.3 实际交付如何改变时间轴

对原时长 $W>0$ 的窗口，[重定时实现](../src/core/iLQR/ilqr_post_stage.cpp#L505)取 $W'=\max(W,h\lceil T_{\rm dwell}/h\rceil)$，保持窗口外的采样间隔，后续时间戳平移 $W'-W$。零宽窗口不拉伸。设原局部时间为 $\tau$，新时间为 $t$，伸缩率 $b(\tau)=dt/d\tau$。两端伸缩率取 1。若线性斜坡宽度为 $r\le W/2$，由面积约束 $\int_0^W b(\tau)d\tau=W'$ 可得斜率绝对值为 $(W'-W)/(r(W-r))$。在这族对称分段线性函数中，取 $r=W/2$ 使峰值斜率最小。此时平台退化为中点。

$$
q=\frac{4(W'-W)}{W^2},\qquad b(\tau)=1+q\min(\tau,W-\tau).
$$

按新时间等间隔采样。设 $e=\min(t,W'-t)$，积分并反解得 $b=\sqrt{1+2qe}$，原时间到最近端点的距离为 $2e/(1+b)$。据此恢复 $\tau$ 并线性插值原状态，航向沿归一化角差插值。若 $a=dv/d\tau$，链式法则给出

$$
v_{\rm new}=\frac v b,\qquad \omega_{\rm new}=\frac\omega b,\qquad
a_{\rm new}=\frac{1}{b}\frac{d}{d\tau}\left(\frac v b\right)
=\frac{a}{b^2}-\frac{v b'(\tau)}{b^3}.
$$

代码在前后半窗分别取 $b'=q$ 和 $-q$。中点的经典导数不存在，恰好采到时取两侧平均值零。两端保留原状态，无拉伸时所有样本原样保留。折点及离散插值仍可能使交付时钟上的加速度、转角速率差分超过原控制盒，须另行量测。

#### 2.6.4 交付时间轴的约束重建

§2.6.3 给出一个插值候选。两个阶段的候选还须经过 [FitDeliveryClock](../src/core/iLQR/ilqr_delivery.cpp)。它比较两类时间变换，并在选中后重新检查所有输出样本。

**统一伸缩。** 对非均匀时间戳 $t_i$，用 $D z_i=(z_{i+1}-z_i)/(t_{i+1}-t_i)$ 表示区间斜率，$D^2z_i$ 为相邻斜率之差除以两个区间中点的时间差。以 $\|\cdot\|_\infty$ 表示对全部样本或区间取绝对峰值。设

$$
\begin{aligned}
V&=\|v\|_\infty,&
A&=\max(\|a\|_\infty,\|Dv\|_\infty),\\
R&=\max(\|\omega\|_\infty,\|D\delta\|_\infty),&
J&=\max(\|Da\|_\infty,\|D^2v\|_\infty),\\
E&=\max(\|D\omega\|_\infty,\|D^2\delta\|_\infty).
\end{aligned}
$$

把所有时间戳乘以 $s\ge1$，同时令 $v,\omega$ 除以 $s$，$a$ 除以 $s^2$，位姿和转角不变。由各导数阶次可得**这一类匀伸缩内**的最小可行倍率

$$
s_*=\max\left(1,\frac{V}{v_{\max}},\frac{R}{\omega_{\max}},
\sqrt{\frac{A}{a_{\max}}},\sqrt{\frac{E}{\eta_{\max}}},
\sqrt[3]{\frac{J}{j_{\max}}}\right).
$$

接近边界时倍率向上预留 $10^{-9}$ 相对舍入余量。转角越界不能靠时间伸缩修复，直接判为不可行。首次状态的速度和加速度也随时间尺度改变。本路径输入是几何参考，若将来输入为不可改变的实测初态，需要额外设计时间边界条件。

**局部伸缩。** 打开 `adaptive_clock` 后，另外在原求解节点上构造五种时间分布，保留每个节点的位姿与前轮角。令 $W_j$ 为第 $j$ 个窗口原长，$T_j$ 为驻留时间需求。为避免时间戳相减抵消末位，对局部时钟的窗口目标向上预留 1 ns。下式用 $T_j$ 表示预留后的时长。窗口内的倍率下限是 $\max(1,T_j/W_j)$，窗口外以三次函数平滑衰减。若 $z$ 是距窗口的原时间除以过渡带宽度后截断到 $[0,1]$ 的值，则

$$
b_i=1+\max_{j:W_j>0}\left[\frac{T_j}{W_j}-1\right]_+
(1-z_{ij})^2(1+2z_{ij}),\qquad
t_{i+1}-t_i=\tfrac12 h(b_i+b_{i+1}).
$$

没有有效窗口时取 $b_i=1$。过渡宽度分别为 0.25、0.5、1、2、4 秒。以原时间的中心差分估计 $b'$，端点取单侧差分，按 §2.6.3 的链式法则更新导数。每个方案再计算 $s_*$。只比较满足转角和时间间隔要求的方案，保留时长较短者，更新窗口时长。只有通过 §2.7 的复核才能交付。

双重检查只针对离散交付及其差分。时间调整不保证连续时间导数有界，也不会把仍在行驶的换向窗口变成严格静止。下游必须消费实际时间戳。

<a id="delivery"></a>

### 2.7 从求解器状态到交付判定

[后处理](../src/core/iLQR/ilqr_post_stage.cpp#L783)先要求阶段一外层收敛且未检出 `PIVOT`，再按以下顺序构造候选。

1. 当前配置允许在 $w_{\rm last}\le0.015$ 时先试阶段一候选。该候选保留阶段一状态序列，用修剪后保留的接缝安排驻留。通过交付检查就返回 `SUCCESS_STAGE_ONE_ONLY`，未通过时继续尝试阶段二。
2. 若未提前返回，尝试阶段二重解。阶段二收敛、重定时并通过检查才返回 `SUCCESS`。参考退化、精化未收敛或交付检查失败时，再评估阶段一候选。
3. 没有合格候选时，后处理内部用原路径构造回退轨迹。[求解入口](../src/core/iLQR/ilqr_solver.cpp#L95)对失败返回 `success=false`，只在成功时写入优化轨迹。启用了短接且求解失败时，[PostProcessor](../src/core/post_processor.cpp#L1070)会关闭短接，用原参考再试一次。当前 `dual_candidate_select=false`。

**哪些检查会拒绝候选。** [validateOutput](../src/core/iLQR/ilqr_post_stage.cpp#L579)同时接收重定时轨迹和原求解状态、控制，两套数据的采样数可能不同。

| 被检查的数据 | 拒绝条件，超过任一限值即拒绝 |
|---|---|
| 重定时轨迹的各采样点 | 外圆最大侵入深度 0.02 m，末点位置误差 0.05 m，末点航向误差 1.5° |
| 重定时轨迹的有效相邻点对 | 梯形残差上限依次为位置 0.02 m、航向 3°、速度 0.05 m/s、前轮角 0.05 rad |
| 原求解状态，含末点 | 速度、加速度的绝对超限分别为 0.05 m/s、0.05 m/s²，转角速率相对超限 2.1% |
| 原求解全部状态及控制 | 前轮角、纵向跃度、转角加速度均使用名义上限，包括末点状态 |
| 交付全部状态与相邻差分 | 按 §2.6.4 核对六项严格上限。时间戳严格递增，间隔至多 0.5 s，必需字段齐全且有限 |

[梯形残差](../src/util/trajectory.cpp#L505)按下式计算。定义 $z=(p^\top,\theta,v,\delta)^\top$，$F_z=(v e(\theta)^\top,v\tan\delta/L,a,\omega)^\top$，其中航向差须 wrap。

$$
r_i=\Delta z_i-\tfrac12(t_{i+1}-t_i)\big(F_z(x_i)+F_z(x_{i+1})\big).
$$

只评估数据齐备且 $0<\Delta t\le0.5$ s 的相应分量。若两端速度绝对值都小于 0.05 m/s，还会跳过前轮角残差。全部点对被跳过时该项不能发现异常。梯形残差和内层缺陷使用不同离散格式。采样点碰撞检查也无法直接证明采样间的整车扫掠安全。

**VC 路径与额外精修候选的累计航向检查。** 在最终交付序列上令 $\nu_i=v_i\tan(\delta_i)/L$。每一个时间前缀都需满足

$$
\max_{1\le k\le N_{\rm out}}\left|
\sum_{i=0}^{k-1}\left(\operatorname{wrap}(\theta_{i+1}-\theta_i)
-\frac{\Delta t_i}{2}(\nu_i+\nu_{i+1})\right)\right|
\le\epsilon_{\theta,\rm goal}.
$$

右端复用终点航向容差（转成弧度，当前为 1.5°）。这是独立于终点朝向误差的运动学检查，可以发现同向累积及中途偏离后又抵消的异常。梯形积分和离散步进的截断误差不同，该指标不是直接测量 $w$。

**首遍仅用于诊断的指标**包括接缝速度、驻留时长、窗内速度、窗端角速度、机动段数和长度比。速度窗口诊断取自重建前的求解网格。原控制盒（`control_amplitude`）和交付六项幅值已进入硬门，前轮角不再有低速豁免。

<a id="refinement"></a>

### 2.8 可选的同级热启动精修

顶层 `dual_candidate_select` 默认关闭。阶段二是阶段一之后的换向门控求解，额外精修在首遍已选出可交付解之后执行。启用额外精修与启用 VC 相互独立。[当前实测](milestones/milestone-012/refinement.md)全程关闭 VC。

**局部弦线参考。** 记所选级别重定时前的解为 $(x_i^*,u_i^*)$，位置分量为 $p_i^*$。在原等时网格上取单侧半径 $m=\operatorname{clip}(\operatorname{round}(T_w/h),1,N)$。对每个内点 $i$ 令 $l=\max(0,i-m),r=\min(N,i+m)$，替换位置参考

$$
\bar p_i=\frac{(r-i)p_l^*+(i-l)p_r^*}{r-l}.
$$

当前 $T_w=3.6$ s，$h=0.1$ s，对应单侧 36 步。直线匀速段的内点保持不动，弯道和折返段的参考向弦线移动。窗口可以跨换向点。弦线给出软目标，不保证可行或缩短。保持原参考航向、两端、步长、打靶节点和阶段二门控不变，将 $(x^*,u^*)$ 作为热启动输入，乘子按新目标重新初始化。最终仍相对原始泊车终点验收。

**求解与选择。** [配置副本](../src/core/iLQR/ilqr_refinement.cpp)沿用车辆限值和物理模型。位置初始权重 1.5、航向权重 1，纵向跃度和前轮转角加速度权重分别乘 4 和 10。安全距离增加一格，安全和舒适权重分别乘 20 和 2。终端初始罚权 5000，幅值及换挡门控初始罚权 10000。全部适用代价从首轮参加计算，外层最多 2 轮，每轮内层上限 8 次，内层仍有原有失败重试机制。

两级均从新解重建驻留及交付时钟。阶段一重新分析变号和修剪，阶段二保留原门控计划。对通过原有交付检查与累计航向检查的候选，按交付样本计算

$$
 E_j=\sum_i\frac{(a_{i+1}-a_i)^2}{\Delta t_i},\qquad
 E_\eta=\sum_i\frac{(\omega_{i+1}-\omega_i)^2}{\Delta t_i}.
$$

这两项衡量交付时钟上分段常值控制的平方积分，峰值仍由 §2.7 单独检查。设 $e$ 为原始目标的位置误差，$L$ 为交付轨迹的折线总长。下标 0 表示首遍，1 表示精修。替换要求 $L_0-L_1\ge 0.01\,\mathrm{m}+\max(0,e_1-e_0)$，物理方向段数、总时长、最大侵入深度、$E_j$ 和 $E_\eta$ 均不增加。另复核近障间隙和占据格覆盖。预算为零、求解未收敛、检查失败或候选不占优时，保留首遍轨迹及输出级别。首遍整体失败时另有旧的慢退火冷启动救援，救援配置不再触发精修。

**整格检查。** [交付层](../src/core/iLQR/ilqr_delivery.cpp)使用外圆中心到 ESDF 的距离减半径作为有符号余量。设格边长 $s$，半对角线 $b=s/\sqrt 2$，精修最小余量不得低于首遍最小余量与 $b$ 的较小值。另对每个交付位姿检查车身矩形覆盖的分块。设分块外接圆半径为 $R$，圆心位置 $q$ 的双线性插值距离为 $D(q)$。下面的充分条件可排除分块与整格相交

$$
D(q)>\sqrt{(R+b)^2+b^2}.
$$

取最近占据格心 $o$，令随机变量 $Q$ 以双线性权重取网格四个格心，则 $\mathbb E Q=q$。有 $D(q)\le\mathbb E\|Q-o\|\le\sqrt{\|q-o\|^2+s^2/2}$，其中两轴插值方差分别至多 $s^2/4$。充分条件不成立时将矩形四等分，最多递归四层。无法确认分离就保留首遍。此检查仅覆盖精修后的离散位姿，连续扫掠和实车跟踪误差需要另外验证。

<a id="checks"></a>

## 3. 可复算的检查与反例

### 3.1 三个控制受限的例子

**约束下的价值梯度。** 令 $Q(\xi,\nu)=\frac12\nu^2-2\nu+\xi\nu$，$\lvert\nu\rvert\le1$。在 $\xi=0$ 附近最优 $\nu=1$，所以 $k=1,K=0$，代回原式得到 $V(\xi)=-1.5+\xi$。若误用无约束简式，会算出 $\Delta V=-0.5,\ s_i=0$，两项都错。

**只有第二个控制自由。** 取 $H=\operatorname{diag}(2,4)$，$q=(-4,0)^\top$，$G_{:,0}=(2,8)^\top$，其余列为零，增量盒为 $[-1,1]^2$。在小扰动 $\xi_0=\epsilon$ 下，精确解为 $(1,-2\epsilon)^\top$。因此 $k=(1,0)^\top$，$K_{:,0}=(0,-2)^\top$。只验证钳制行等于零会漏掉自由行错误，应同时检查 $4K_{1,0}+8=0$。旧版探针测到 $K_{1,0}=-0.5$，残差为 6。重构后得到 $-2$，残差为 0。

**反馈后越界。** 标量盒 $[-1,1]$ 内取 $\bar u=0.8,k=0.1,K=2,\hat x-\bar x=0.1,\alpha=1$。前馈更新为 0.9，闭环更新为 1.1。这个代数例子说明局部仿射反馈有适用范围。[独立 Release 探针](iLQR_review.md)曾在旧版内层复现被接受的越限步。重构后同一组 192 例在首次接受时均未超出控制盒。探针只运行内层一次迭代，不能用来估算最终交付违规率。

### 3.2 车辆与时间轴的量纲检查

- **倒车圆弧。** 取 $L=2.7$ m，$\Delta s=0.05$ m，$\sigma=-1$，$\Delta\theta=-0.005$ rad。按带符号弧长，$\tan\delta/L=+0.1$ m⁻¹，$\delta\simeq+0.264$ rad。按旧版无符号分母则为 $-0.264$ rad。

  旧版独立 Release 探针用 $p(\theta)=(10\sin\theta,10(1-\cos\theta))^\top$、$\theta_i=-0.0005i$、$i=0,\ldots,200$ 构造倒车路径。调用参考构建器后，首点 $v^0\simeq-0.5$ m/s、$\delta^0\simeq-0.263712$ rad。用初始零控制积分一步，得到 $+0.005$ rad，与参考的 $-0.005$ rad 方向相反。将角度序列取反做前进对照，两者均为 $+0.005$ rad。重构后的倒车初值为正转角，首步预测与参考同向。此例只检查初值与单步积分。

- **打靶符号。** 标量 $f(\bar x,\bar u)=3$，下一注入状态为 2，则 $d=1$。若 $\alpha=0.25$ 且候选积分值为 4，应写入 $4-0.75=3.25$，新缺陷为 0.75。
- **打轮时长。** 取 $\Omega=0.4$ rad/s，$E=1$ rad/s²。两分支在 $D_\delta=0.16$ rad 处均为 0.8 s。若 $D_\delta=0.24$ rad，则 $T_{\rm steer}=1$ s。换挡延迟 0.4 s、倍率 1.2、步长 0.1 s 且前后转角差估计不变时，未裁剪的窗口原长 10 个区间，目标为 12 个区间。

### 3.3 源码与验证入口

| 检验对象 | 可独立核对的量 | 已有测试 |
|---|---|---|
| 七维离散动力学 | 逐列中心差分与 §2.2 的方向导数 | [bicycle_dynamics.t.cpp](../test/bicycle_dynamics.t.cpp#L103) |
| 活动集与反馈 | 盒内可行、投影梯度、$K_C=0$、$H_{FF}K_F+G_{F,:}=0$ | [紧凑右端测试](../test/box_qp.t.cpp#L322)、[全部活动集](../test/ms_ilqr.t.cpp#L531)、[192 例限幅回归](../test/ms_ilqr.t.cpp#L572) |
| 多重打靶 | 单缺陷回推、预测量缓存、非线性缺陷缩放 | [ms_ilqr.t.cpp](../test/ms_ilqr.t.cpp#L394) |
| 代价与 AL | 分段激活、导数、归一化、退火与罚系数变化 | [ilqr_cost.t.cpp](../test/ilqr_cost.t.cpp)、[al_outer_loop.t.cpp](../test/al_outer_loop.t.cpp) |
| 驻留与交付 | 转向时间分支、接缝窗口、门控残差、指标能否否决 | [ilqr_post_stage.t.cpp](../test/ilqr_post_stage.t.cpp#L152) |

解读实验时至少分别记录内层退出原因、外层违反度、候选来自哪个阶段、最终拒绝项和仅记录的超限项。历史版本中的调参和数据集结果随配置变化，不能作为以上数学性质的证明。
