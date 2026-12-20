# MINCO_THETA_S 自动泊车轨迹优化原理

给定起终位姿、行驶方向序列和静态障碍物，求一条满足自行车运动学的泊车轨迹。用车身航向 $\theta(t)$ 和有符号纵向位移 $s(t)$ 描述运动，由两者积分恢复后轴位置。

以换向停车点为界，将轨迹划分为若干方向固定的行驶块。块内用同一组基函数构造 $\dot s$ 和 $\dot\theta$，使行驶方向和曲率上界直接由参数保证。各块共享换向位姿，联合优化路程和转向，再按速度、加速度与转角速率确定行驶和停驻时间。

<a id="bicycle"></a>

## 1. 自行车运动学

设后轴中心的位置为 $p=(x,y)^\top$，轴距为 $L$，前轮转角为 $\delta$。定义车头方向及其左法向

$$
e(\theta)=\begin{bmatrix}\cos\theta\\ \sin\theta\end{bmatrix},
\qquad
n(\theta)=e'(\theta)=\begin{bmatrix}-\sin\theta\\ \cos\theta\end{bmatrix}.
$$

无侧滑时，后轴速度沿车身纵轴。记纵向速度为 $v$，偏航角速度为 $r$，则

$$
v=\dot s,\qquad
\dot p=v\,e(\theta),\qquad
r=\dot\theta=\frac{v}{L}\tan\delta .
$$

前进时 $v>0$，倒车时 $v<0$。有符号位移与实际路程分别为

$$
s(t)-s(0)=\int_0^t v(\tau)\,d\tau,\qquad
\ell(t)=\int_0^t |v(\tau)|\,d\tau .
$$

例如前进 3 m 再倒车 2 m，$s$ 净增 1 m，路程为 5 m。换向后同一个 $s$ 值可能对应不同的位姿，因此全程以时间为自变量。

在 $v\ne 0$ 且 $|\delta|<\pi/2$ 时，令 $a=\dot v$、$\alpha=\dot r$，由链式法则得到

$$
\kappa=\frac{d\theta}{ds}=\frac{r}{v},\qquad
\delta=\arctan(L\kappa),\qquad
\omega=\dot\delta=\frac{L(\alpha v-ra)}{v^2+L^2r^2}.
$$

倒车时仍用带符号的 $v$。若改用实际路程求导，则 $d\theta/d\ell=r/|v|$，倒车时与转向曲率 $\kappa$ 异号。

<a id="minco"></a>

## 2. MINCO 最小跃度插值

### 2.1 为什么是五次多项式

考虑一个行驶块，将它划分为 $M$ 片，节点时刻为 $t_0<\cdots<t_M$。对 $q\in\{\theta,s\}$，给定各节点的函数值及块首、块末的一阶和二阶导数，在二阶连续可导的曲线中最小化

$$
J_q=\sum_{i=1}^{M}\int_{t_{i-1}}^{t_i}\bigl(q^{(3)}(t)\bigr)^2\,dt .
$$

将 $q$ 替换为 $q+\varepsilon\eta$，其中 $\eta$ 在各节点为零，在块的两端还满足 $\eta'=\eta''=0$。对一阶变分中的积分分部积分三次，

$$
\int_{t_{i-1}}^{t_i} q^{(3)}\eta^{(3)}\,dt
=\left[q^{(3)}\eta''-q^{(4)}\eta'+q^{(5)}\eta\right]_{t_{i-1}}^{t_i}
-\int_{t_{i-1}}^{t_i}q^{(6)}\eta\,dt .
$$

片内变分任意，故 $q^{(6)}=0$，每片至多五次。内部节点的函数值固定，故 $\eta=0$。两侧共享的 $\eta'$ 和 $\eta''$ 可独立变化，要使相邻片的边界项相消，$q^{(4)}$ 和 $q^{(3)}$ 必须连续。加上原有的连续性，得到块内 $C^4$ 插值，五阶导数允许跳变。

### 2.2 如何消去多项式系数

令 $T_i=t_i-t_{i-1}$，片内归一化时间为 $\xi=(t-t_{i-1})/T_i$。将两个分量写成同一组幂基

$$
\begin{aligned}
\beta(\xi)&=(1,\xi,\xi^2,\xi^3,\xi^4,\xi^5)^\top,\\
\mathbf q_i(t)&=\begin{bmatrix}\theta_i(t)\\s_i(t)\end{bmatrix}
=C_i^\top\beta(\xi),\qquad C_i\in\mathbb R^{6\times 2},\\
\frac{d^k \mathbf q_i}{dt^k}&=T_i^{-k} C_i^\top\beta^{(k)}(\xi).
\end{aligned}
$$

节点处匹配的是对真实时间的一至四阶导数，因此各片的导数必须带上相应的时长因子。每个分量在块的两端共有 6 个边界条件，每个内部节点有左右两侧的 2 个插值条件和 4 个导数连续条件。共 $6+6(M-1)=6M$ 个方程，恰好确定 $6M$ 个系数。

将 $C_i$ 纵向堆叠，得到块三对角系统

$$
\mathcal K(\mathbf T)C=B,\qquad
\mathcal K(\mathbf T)\in\mathbb R^{6M\times6M},\quad
C,B\in\mathbb R^{6M\times2}.
$$

其中 $\mathbf T=(T_1,\ldots,T_M)^\top$，$B$ 的两列分别给出航向和纵向位移的边界及插值数据，共用同一矩阵分解。给定时长和节点条件后，系数由线性系统唯一确定。**最小跃度的最优性只针对这些固定条件下的插值**，节点本身还要由泊车目标决定。

<a id="timed"></a>
<a id="initialization"></a>

## 3. 固定方向的运动参数化

### 3.1 用同一组基函数构造位移和航向

设行驶块起点为 $(p_0,\theta_0,s_0)$，方向为 $\sigma\in\{+1,-1\}$，路程为 $D>0$。令块内各片时长均为 $h$，引入块内坐标 $u=(t-t_0)/h\in[0,M]$，每片对应一个单位区间。对 $s,\theta,\delta$，撇号表示对 $u$ 求导，点表示对真实时间求导。

在 $[0,M]$ 上取四次 B 样条基。内部整数节点的重数为 1，两端节点的重数为 5，共有 $M+4$ 个基函数。将首尾各两个基函数的系数置零，使速度及其一阶导数在两端为零。记其余 $M$ 个基函数为 $B_i(u)$，给定正权重 $w_i$，定义归一化原函数

$$
A_i(u)=\frac{w_i\int_0^u B_i(\zeta)\,d\zeta}
{\sum_{j=1}^M w_j\int_0^M B_j(\zeta)\,d\zeta},
\qquad P(u)=\sum_{i=1}^M A_i(u).
$$

由基函数的非负性和支撑区间可知，$P(0)=0$、$P(M)=1$，且开区间内 $P'(u)>0$。取 $\kappa_{\max}=\tan(\delta_{\max})/L$，用无量纲系数 $z_i\in[-1,1]$ 控制转向，

$$
\begin{aligned}
s(u)&=s_0+\sigma D P(u),\\
\theta(u)&=\theta_0+\sigma D\kappa_{\max}\sum_{i=1}^M z_i A_i(u).
\end{aligned}
$$

四次基函数在块内为 $C^3$，积分后得到 $C^4$ 的分片五次曲线，两端满足 $\dot s=\ddot s=\dot\theta=\ddot\theta=0$。以整数节点处的 $(\theta,s)$ 为插值数据，这条曲线就满足第 2 节的全部条件。由解的唯一性，MINCO 重建得到的正是这条曲线。

### 3.2 行驶方向与曲率上界

对上式求导，得

$$
v=\frac{\sigma D}{h}P'(u),\qquad
\kappa(u)=\frac{\theta'(u)}{s'(u)}
=\kappa_{\max}\sum_{i=1}^M \lambda_i(u)z_i,\qquad
\lambda_i(u)=\frac{A_i'(u)}{P'(u)} .
$$

开区间内，$v$ 的符号恒为 $\sigma$。又因为 $\lambda_i\ge0$ 且 $\sum_i\lambda_i=1$，曲率是各 $\kappa_{\max}z_i$ 的凸组合，故

$$
|\kappa(u)|\le\kappa_{\max},\qquad |\delta(u)|\le\delta_{\max}.
$$

若所有 $z_i$ 都等于常数 $z$，则 $\theta-\theta_0=\kappa_{\max}z(s-s_0)$。取 $z=0$ 得直线，取非零值则得到定曲率圆弧。此时改变 $\sigma$，车速和偏航角速度同时变号，前轮转角保持不变。

<a id="obstacles"></a>

## 4. 多块联合优化

### 4.1 世界坐标与换向边界

后轴位置由纵向位移沿车头方向积分得到

$$
p(u)=p_0+\int_0^u e\bigl(\theta(\zeta)\bigr)s'(\zeta)\,d\zeta .
$$

相邻块共享换向处的 $p,\theta,s$。前一块的末值直接作为后一块的初值，因此改变前段转向会影响后续所有位置。若有 $N$ 个行驶块，第 $b$ 块有 $M_b$ 片，优化变量为各块的 $D_b$ 和 $z_{bi}$，共 $\sum_b(1+M_b)$ 个。若停车时必须保持转角，相邻块还要共享一个端点转向系数，变量数减去 $N-1$。

在块内，令 $A=(A_1,\ldots,A_M)^\top$、$z=(z_1,\ldots,z_M)^\top$。固定基函数后，对路程与转向系数求微分，

$$
\begin{aligned}
ds(u)&=ds_0+\sigma P(u)\,dD,\\
d\theta(u)&=d\theta_0+\sigma\kappa_{\max}
\left[(A^\top z)\,dD+D A^\top dz\right].
\end{aligned}
$$

在离散积分中，令 $\Delta s_j=s_{j+1}-s_j$，以连续展开的航向计算 $\bar\theta_j=(\theta_j+\theta_{j+1})/2$。记离散位置为 $\hat p_j$，则

$$
\begin{aligned}
\hat p_{j+1}&=\hat p_j+e(\bar\theta_j)\Delta s_j,\\
d\hat p_{j+1}&=d\hat p_j+e(\bar\theta_j)\,d(\Delta s_j)
+n(\bar\theta_j)\Delta s_j\,d\bar\theta_j .
\end{aligned}
$$

微分式的第一项传递此前累积的位置变化，后两项分别描述行程和航向变化对当前位移的影响。

### 4.2 车身避障

设 $b_k$ 为第 $k$ 个车身外圆相对后轴的局部圆心，$R_o$ 为半径，$R(\theta)$ 为平面旋转矩阵，$\phi$ 为地图的欧氏符号距离场。圆心及其净空为

$$
c_{jk}=\hat p_j+R(\theta_j)b_k,\qquad g_{jk}=\phi(c_{jk})-R_o .
$$

对净空求微分，

$$
dg_{jk}=\nabla\phi(c_{jk})^\top
\left(d\hat p_j+R'(\theta_j)b_k\,d\theta_j\right).
$$

第一项反映后轴位置变化对净空的影响，第二项反映车身绕后轴旋转时圆心的移动。

<a id="solve"></a>

### 4.3 目标函数与高斯牛顿步

设 $e_p=\hat p_f-p_{\rm goal}$，$e_\theta$ 为末航向与目标航向的最短角差。将同一块内相邻系数之差记为 $\Delta z$，换向两侧系数之差记为 $\Delta z_{\rm shift}$。令 $m$ 为期望净空，$K$ 为每片避障配点数，$[x]_+=\max(0,x)$。固定方向序列下的目标为

$$
\begin{aligned}
J={}&\sum_b D_b
+w_s\sum_{\rm within}(\Delta z)^2
+w_c\sum_{\rm shifts}(\Delta z_{\rm shift})^2\\
&+\rho\left(\|e_p\|^2+w_\theta e_\theta^2
+\frac{1}{K}\sum_{j,k}[m-g_{jk}]_+^2\right).
\end{aligned}
$$

第一项是实际路程。权重 $w_s,w_c$ 分别控制块内转向变化和换向两侧转向差的惩罚强度。系数 $\rho$ 控制终点与避障惩罚的整体强度，$w_\theta$ 为航向误差的相对权重。终点与净空以加权残差进入目标，仍须单独验证其可行性。

把所有变量组成向量 $x$，令 $c^\top x=\sum_b D_b$。将每个残差乘以对应权重的平方根，组成 $F(x)$，则 $J=c^\top x+\|F(x)\|^2$。记雅可比矩阵为 $H=\partial F/\partial x$，代入一阶近似 $F(x+\Delta x)\approx F(x)+H\Delta x$，得到阻尼高斯牛顿方程

$$
(H^\top H+\mu I)\Delta x=-H^\top F-\tfrac12 c,\qquad \mu>0 .
$$

对达到路程或转向系数边界的分量固定其增量，再求解其余自由分量。每次更新都保持 $D_b>0$、$|z_{bi}|\le1$。

<a id="delivery"></a>

## 5. 行驶时间与换挡停驻

### 5.1 停车端的单侧转角

停车时 $v=r=0$，瞬时运动学方程无法确定前轮角。沿行驶块趋近停车点 $t_*$，若 $v$ 在此处有 $m$ 阶零点，且 $r$ 含有相同的因子，则可写成

$$
v=(t-t_*)^m V(t),\qquad r=(t-t_*)^m Y(t),\qquad V(t_*)\ne0.
$$

约去公共因子后，转角和角速率的单侧极限为

$$
\delta_*=\arctan\frac{LY_*}{V_*},\qquad
\omega_*=\frac{L(\dot Y_*V_*-Y_*\dot V_*)}{V_*^2+L^2Y_*^2}.
$$

第 3 节的构造使 $v$ 在两端有二阶零点，$r$ 至少含同阶因子。靠近起点和终点时，凸组合中分别只有首项和末项的权重趋于 1。因此两端的转角极限分别为 $\arctan(L\kappa_{\max}z_1)$ 和 $\arctan(L\kappa_{\max}z_M)$。这就是保持角时可以直接共享端点系数的原因。

### 5.2 时间缩放

块内 $t=t_0+hu$。改变 $h$ 保持空间曲线和前轮转角不变，且

$$
v=\frac{s'}h,\qquad a=\frac{s''}{h^2},\qquad
\omega=\frac{\delta'}h .
$$

以 $\|\cdot\|_\infty$ 表示整个行驶块上的绝对峰值，包含停车端单侧极限。由速度、加速度和转角速率限制可得片时长下界

$$
h\ge\max\left\{
\frac{\|s'\|_\infty}{v_{\max}},
\sqrt{\frac{\|s''\|_\infty}{a_{\max}}},
\frac{\|\delta'\|_\infty}{\omega_{\max}}
\right\}.
$$

### 5.3 换挡时间

停驻期间 $p,\theta,s$ 保持不变，$v=a=r=0$。设停车前后的前轮转角极限分别为 $\delta_-$、$\delta_+$。允许停车打轮且只限制角速率时，匀速打轮可达到最短转向时间

$$
T_\delta=\frac{|\delta_+-\delta_-|}{\omega_{\max}} .
$$

设换挡耗时为 $T_g$。并行换挡的停驻时间为 $\max(T_g,T_\delta)$，串行时为 $T_g+T_\delta$。若必须保持角，则要求 $\delta_-=\delta_+$。全程时间为

$$
T=\sum_{b=1}^N M_b h_b+\sum_{b=1}^{N-1}T_{{\rm stop},b}.
$$

<a id="physics"></a>
<a id="verification"></a>

## 6. 连续区间上的可行性

**运动学约束。** 每片的 $v,r$ 均为至多四次多项式。对非零速区间，转角和角速率上限等价于

$$
L^2r^2\le v^2\tan^2\delta_{\max},\qquad
L|\alpha v-ra|\le\omega_{\max}(v^2+L^2r^2).
$$

当 $v=r=0$ 时，这两个不等式两侧都为零，需先按第 5 节约去公共因子。约分后的 $\tan\delta$ 和 $\omega$ 都是有理函数。把分子和分母展开到同次数的 Bernstein 基 $\mathcal B_i$ 上，若分母系数 $b_i$ 全为正，则

$$
f=\frac{\sum_i a_i\mathcal B_i}{\sum_i b_i\mathcal B_i}
=\sum_i\frac{b_i\mathcal B_i}{\sum_j b_j\mathcal B_j}\frac{a_i}{b_i},
\qquad
|f|\le\max_i\left|\frac{a_i}{b_i}\right|.
$$

这与第 3 节的曲率界使用同一个凸组合性质。分母系数全负时可将分子分母同时变号，无法确定同号或上界不够紧时可细分区间。

**车身扫掠。** 设后轴到最远车角的距离为 $R_{\max}$。车辆行驶路程 $d$ 时，航向总变化量至多为 $\kappa_{\max}d$，任一车身点的移动距离满足

$$
d_{\rm body}\le (1+R_{\max}\kappa_{\max})d .
$$

用车身矩形与占据格的分离轴间隙作为距离下界。区间内任一点到较近一端的路程至多为 $d/2$。若两端的间隙下界均大于 $(1+R_{\max}\kappa_{\max})d/2$ 加上位置积分误差界，则整段扫掠与占据格分离。否则可继续细分区间。

## 参考文献

- Zhang 等，[Universal Trajectory Optimization Framework for Differential Drive Robot Class](https://arxiv.org/pdf/2409.07924)，航向与纵向位移的运动状态表示。
- Wang 等，[MINCO 最优性条件与构造](https://zhepeiwang.github.io/pubs/tro_2022_gcopter.pdf)，最小控制量插值的变分推导。
