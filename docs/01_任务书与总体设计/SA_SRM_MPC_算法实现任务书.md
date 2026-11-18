# State-Aware Spectral Risk MPC 算法实现任务书

## 一、研究背景与任务目标

### 1.1 研究背景

本任务研究二维动态环境下的移动机器人自主导航与避障问题。

假设机器人需要从给定起点运动至目标位置，环境中存在一个或多个动态障碍物，例如行人或其他移动机器人。

与静态障碍物不同，动态障碍物的未来运动具有不确定性。即使机器人能够观测到障碍物当前的位置和速度，也无法准确知道其未来的位置。

例如，一个行人正在横穿机器人的运动路线。根据当前运动状态，可以预测该行人两秒后可能出现的位置，但预测结果存在误差。

因此，机器人规划未来运动轨迹时，不仅需要考虑障碍物的预测位置，还应当考虑其运动不确定性。

本任务采用 **Spectral Risk Measure（SRM）** 对不确定环境下的潜在运动风险进行评价，并根据预测不确定性自适应调整对高风险事件的关注程度。

### 1.2 研究方法

本任务需要实现的方法为：

**State-Aware Spectral Risk Model Predictive Control（SA-SRM-MPC）**

其核心思想是：

首先预测动态障碍物未来可能出现的位置和速度，再评价机器人不同候选轨迹可能产生的损失，随后根据预测不确定性调整风险评价方式，最终利用 MPC 优化机器人的运动轨迹。

方法由三个模块组成：

**Module 1：Dynamic Obstacle Prediction**

预测动态障碍物的未来运动状态及不确定性。

**Module 2：State-Aware Spectral Risk Evaluation**

根据机器人和障碍物之间的距离及相对接近速度计算随机损失，并根据预测不确定性自适应调整 Spectral Risk Weight。

**Module 3：State-Aware Spectral Risk MPC**

将目标位置代价、控制代价和 Spectral Risk 结合，优化机器人的未来运动轨迹。

### 1.3 任务目标

学生需要完成：

1. 三个核心模块的 Python 实现。
2. 各模块的独立数值测试。
3. 完整 SA-SRM-MPC 闭环仿真。
4. 算法运行稳定性及计算正确性验证。

本阶段主要保证提出的方法能够正确、稳定地运行。

**暂不要求实现其他规划算法进行对比，也不需要开展正式的消融实验。**

---

## 二、算法整体原理

在正式编程前，需要理解本方法中三个不同概念的区别。

### 2.1 Random Loss：未来某种情况有多危险？

假设机器人正在靠近一个动态障碍物。

如果两者距离较远，潜在损失较小；如果距离很近，潜在损失较大。

此外，即使两种情况的距离相同，机器人与障碍物高速相向接近通常也比低速接近更加危险。

因此，我们设计的 Random Loss 同时考虑：

- **Proximity：** 机器人与障碍物的接近程度。
- **Relative Closing Speed：** 机器人与障碍物的相对接近速度。

由于障碍物未来运动状态是不确定的，同一条机器人候选轨迹可能对应多个不同的 Loss。

例如，某条候选轨迹可能对应以下损失分布：

| 未来情况 | 发生概率 | Loss |
|---|---:|---:|
| 障碍物按预测路线运动 | 70% | 0.1 |
| 障碍物稍微偏离预测路线 | 20% | 0.4 |
| 障碍物明显接近机器人 | 10% | 1.0 |

因此，Random Loss 不是一个固定数值，而是具有概率分布的随机变量。

### 2.2 Spectral Risk：如何评价不同的未来损失？

如果只计算 Expected Loss：

$$
\mathbb E[L]
$$

那么所有未来结果按照各自发生的概率参与平均。

但是，在机器人避障问题中，我们可能希望更加重视损失较大的情况。

Spectral Risk Measure 可以为不同损失分位数分配不同权重。

其基本思想是：

**损失越大，其对应的分位数越高。通过 Spectral Weight，可以让高损失分位数在风险评价中具有更大的影响。**

需要注意，Spectral Weight 不是障碍物状态样本真实发生的概率，而是用于评价损失分布的风险偏好权重。

### 2.3 Adaptive Spectral Weight：为什么需要自适应？

固定 Spectral Risk 使用固定的风险厌恶参数，不会根据预测环境的变化调整尾部损失权重。

我们的方法则根据动态障碍物的预测不确定性调整该参数。

例如：

- 预测不确定性较小：使用较温和的尾部风险权重。
- 预测不确定性较大：给予高损失分位数更大的权重。

需要特别理解，预测不确定性在本方法中发挥两个不同的作用。

**第一，Uncertainty Propagation。**

预测不确定性影响障碍物未来状态分布，因此改变 Random Loss 的分布。

**第二，Risk Preference Adaptation。**

预测不确定性用于调整 Spectral Weight，使 MPC 在不同不确定性条件下具有不同的尾部风险偏好。

这两个作用不同，不应混淆。

### 2.4 MPC：如何利用风险评价规划轨迹？

MPC 在每个控制周期预测机器人未来一段时间的运动，并优化一组控制输入。

对于不同候选机器人轨迹，MPC 需要考虑：

1. 机器人是否逐渐接近目标位置；
2. 控制输入是否过大或变化过快；
3. 未来运动是否具有较大的 Spectral Risk；
4. 是否满足运动约束和避障约束。

优化完成后，机器人只执行第一个控制输入。

随后重新观测障碍物、更新预测、计算风险并再次优化。

这就是 Receding-Horizon Control。

**本任务使用 Goal-Oriented MPC，不要求机器人跟踪预先给定的完整参考轨迹。**

这样机器人可以在动态避障过程中自主选择减速、等待或者绕行，而不是始终试图回到某条固定路径。

---

## 三、Module 1：Dynamic Obstacle Prediction

### 3.1 本模块的目的

MPC 需要预测未来一段时间的机器人运动风险。

但是动态障碍物未来的位置和速度未知，因此首先需要建立预测模型。

本任务采用 **Kalman Filter + Constant Velocity Model**。

该模块不是主要创新，使用成熟方法即可。

### 3.2 状态定义

对于第 $j$ 个动态障碍物，定义：

$$
\mathbf z_k^j=
\begin{bmatrix}
x_k^j&y_k^j&v_{x,k}^j&v_{y,k}^j
\end{bmatrix}^{\top}.
$$

其中前两项表示位置，后两项表示速度。

采用 Constant Velocity Model：

$$
\mathbf z_{k+1}^j
=
A\mathbf z_k^j+\mathbf w_k^j
$$

状态转移矩阵为：

$$
A=
\begin{bmatrix}
1&0&\Delta t&0\\
0&1&0&\Delta t\\
0&0&1&0\\
0&0&0&1
\end{bmatrix}.
$$

其中 $\mathbf w_k^j$ 为过程噪声，其协方差为 $Q$。

初版仿真假设可以获得带噪声的障碍物二维位置观测，不需要实现视觉检测。

测量模型：

$$
\mathbf y_k^j=H\mathbf z_k^j+\mathbf n_k^j
$$

其中：

$$
H=
\begin{bmatrix}
1&0&0&0\\
0&1&0&0
\end{bmatrix}.
$$

测量噪声协方差为 $R$。

### 3.3 Kalman Filter

需要实现标准 Kalman Filter 的预测和更新步骤。

状态预测：

$$
\hat{\mathbf z}_{k|k-1}
=
A\hat{\mathbf z}_{k-1|k-1}
$$

协方差预测：

$$
P_{k|k-1}
=
AP_{k-1|k-1}A^\top+Q.
$$

随后，根据新观测更新状态估计及协方差。

要求学生正确实现 Kalman Gain 和状态更新过程。

协方差更新建议采用数值稳定的 Joseph Form。

### 3.4 未来状态预测

完成当前状态估计后，从时刻 $k$ 继续向前预测 $N$ 个时间步。

得到：

$$
\mathbf Z_{k+\tau|k}^j
\sim
\mathcal N
\left(
\hat{\mathbf z}_{k+\tau|k}^j,
P_{k+\tau|k}^j
\right).
$$

其中：

$$
\tau=1,2,\ldots,N.
$$

需要保存未来每个时间步的：

- 四维状态均值；
- 四维状态协方差；
- 二维预测位置均值；
- 二维预测速度均值；
- 二维预测位置协方差。

**特别注意：后续随机采样应从四维联合状态分布进行，而不是把位置和速度独立采样。**

这样才能保留位置和速度之间的相关性。

### 3.5 编程要求

建议实现：

```python
class ObstaclePredictor:

    def update(self, measurement):
        # 根据当前观测更新 Kalman Filter
        pass

    def predict_horizon(self, horizon):
        # 预测未来 N 步状态均值和协方差
        pass
```

单个障碍物的输出建议为：

```python
prediction = {
    "mean_states": ...,       # (N, 4)
    "cov_states": ...,        # (N, 4, 4)
    "mean_positions": ...,    # (N, 2)
    "mean_velocities": ...,   # (N, 2)
    "cov_positions": ...      # (N, 2, 2)
}
```

### 3.6 测试与验证

首先设置一个匀速运动的动态障碍物。

仿真程序生成其真实运动轨迹，并添加位置测量噪声。

需要验证：

1. Kalman Filter 是否能够合理估计障碍物位置和速度。
2. 未来位置与速度预测是否符合 Constant Velocity Model。
3. 协方差传播公式是否正确。
4. 协方差矩阵是否保持对称、半正定。
5. 预测时间增加时，预测不确定性是否按照模型合理变化。

在模型合理、噪声参数匹配的情况下，状态估计应逐渐接近真实运动状态。

在没有新观测的未来预测过程中，位置协方差通常会随预测时间增长。

**本模块验收标准：** 状态估计、协方差计算及未来预测正确，能够输出后续 SRM 模块需要的数据。

---

## 四、Module 2：State-Aware Spectral Risk Evaluation

本模块是整个方法的核心。

实现时建议拆分成以下四部分：

1. Random Loss Function；
2. Prediction Uncertainty Indicator；
3. Adaptive Spectral Weight；
4. Monte Carlo Spectral Risk。

### 4.1 Proximity–Velocity-Aware Random Loss

#### （1）为什么需要这个函数？

我们希望评价机器人某个未来运动状态可能产生的危险程度。

如果只考虑距离，那么两个距离相同但运动方向完全不同的情况可能得到相同损失。

例如：

- 情况 A：机器人和行人正在相互接近。
- 情况 B：机器人和行人正在相互远离。

即使当前距离相同，两种情况的潜在危险也有所不同。

因此，我们在距离损失的基础上加入 Relative Closing Speed。

#### （2）Proximity Loss

设机器人未来位置为 $\mathbf p_R$，障碍物随机位置为 $\mathbf p_O$。

定义机器人与障碍物表面之间的间距：

$$
d=
\|\mathbf p_R-\mathbf p_O\|-r_R-r_O.
$$

其中：

- $r_R$：机器人半径；
- $r_O$：障碍物半径。

当 $d=0$ 时，两个圆形物体刚好接触；当 $d<0$ 时，圆形碰撞模型发生重叠。

定义：

$$
\boxed{
L_p(d)
=
\frac{1}{
1+\exp\left(\frac{d-d_s}{h}\right)
}
}
$$

其中：

- $d_s$：损失函数中的安全间距参数；
- $h>0$：控制函数变化平滑程度。

这个函数具有以下特点：

- 距离越近，Loss 越大；
- 距离越远，Loss 越小；
- Loss 位于 0 和 1 之间。

这里的 Loss 是人为设计的规划损失，并不是直接由物理碰撞能量推导出的量。

#### （3）Relative Closing Speed

定义从障碍物位置指向机器人位置的单位方向：

$$
\mathbf n
=
\frac{
\mathbf p_R-\mathbf p_O
}{
\|\mathbf p_R-\mathbf p_O\|
}.
$$

设机器人速度和障碍物速度分别为 $\mathbf v_R$ 和 $\mathbf v_O$。

定义：

$$
\boxed{
c=
\max\left(
0,
-\mathbf n^\top(\mathbf v_R-\mathbf v_O)
\right)
}
$$

其中 $c$ 表示 Relative Closing Speed。

如果两者正在靠近，那么二者间距正在减小，此时 $c>0$。

如果两者正在远离，则 $c=0$。

需要注意，$c$ 只描述当前相对状态下的径向接近速度，并不直接表示未来是否一定碰撞。

#### （4）最终 Random Loss

最终定义：

$$
\boxed{
L=
L_p(d)
\left[
1+
\kappa
\frac{c^2}{c^2+v_{\mathrm{ref}}^2}
\right]
}
$$

其中：

- $\kappa\geq0$：速度因素的损失放大系数；
- $v_{\mathrm{ref}}>0$：参考速度。

由此得到：

$$
0\leq L\leq1+\kappa.
$$

**为什么使用乘法形式？**

因为 Relative Closing Speed 主要用于放大近距离接近时的危险程度。

当机器人与障碍物距离很远时，即使相对接近速度较大，Proximity Loss 仍然较小。

因此，整个损失函数不会仅仅因为远处障碍物运动较快就产生过大的损失。

#### （5）编程实现

建议定义：

```python
def random_loss(
    robot_position,
    robot_velocity,
    obstacle_positions,
    obstacle_velocities,
    robot_radius,
    obstacle_radius,
    d_safe,
    h,
    kappa,
    v_ref
):
    """
    输入:
        robot_position: (2,)
        robot_velocity: (2,)
        obstacle_positions: (M, 2)
        obstacle_velocities: (M, 2)

    输出:
        losses: (M,)
    """
    pass
```

一次性输入 $M$ 个障碍物随机状态样本，输出对应的 $M$ 个 Loss。

应使用 NumPy 向量化实现。

当相对位置向量长度接近零时，需要进行数值保护，避免除零。可以对方向向量采用带小正数的正则化分母。

计算 Sigmoid 时也应避免指数溢出，可以使用稳定的 Sigmoid 实现。

#### （6）数值验证

至少完成以下测试。

**Test A：距离影响**

保持相对速度条件不变，逐渐增大机器人与障碍物距离。

预期：Loss 逐渐减小。

**Test B：接近速度影响**

保持距离不变，逐渐增大 Relative Closing Speed。

预期：Loss 逐渐增大。

**Test C：远离运动**

机器人与障碍物相互远离。

预期：Closing Speed 为 0，Loss 等于 Proximity Loss。

**Test D：损失范围**

随机生成大量位置和速度状态。

预期：所有 Loss 均满足规定的有界性。

### 4.2 Prediction Uncertainty Indicator

#### （1）为什么需要预测不确定性？

Kalman Filter 给出的未来预测并不是单个确定位置，而是一个概率分布。

例如，障碍物未来位置预测均值相同，但协方差不同，表示我们对其未来位置的把握程度不同。

本任务使用位置协方差最大特征值表示预测不确定性。

设未来预测位置协方差为：

$$
\Sigma_{k+\tau|k}^j.
$$

定义：

$$
\boxed{
\sigma_k^{j,\tau}
=
\sqrt{
\lambda_{\max}
\left(
\Sigma_{k+\tau|k}^j
\right)
}
}
$$

这个指标的物理意义是：障碍物预测位置在最大不确定性方向上的标准差。

例如：

$$
\Sigma=
\begin{bmatrix}
0.04&0\\
0&0.01
\end{bmatrix}.
$$

则：

$$
\sigma=\sqrt{0.04}=0.2\ \mathrm m.
$$

#### （2）编程要求

对所有障碍物和所有预测时间步分别计算 $\sigma$。

建议接口：

```python
def compute_prediction_uncertainty(
    position_covariances
):
    """
    输入:
        position_covariances: (N, 2, 2)

    输出:
        sigma: (N,)
    """
    pass
```

实现时需要考虑浮点误差，确保协方差矩阵对称，并避免对微小负数开平方。

### 4.3 Uncertainty-Aware Adaptive Spectral Weight

#### （1）为什么需要自适应？

在 Monte Carlo Sampling 中，一条机器人候选轨迹会产生多个不同的未来损失。

如果采用 Expected Loss，实际上是在计算这些损失的平均值。

但在某些不确定性较大的情况下，我们希望规划器更加关注高损失结果，而不仅仅关注平均结果。

因此，我们根据预测不确定性调整 Spectral Risk 的风险厌恶参数。

**需要特别注意：这里自适应的是对不同损失分位数的权重，而不是直接放大所有损失。**

#### （2）Adaptive Parameter

定义：

$$
\boxed{
\theta_k^{j,\tau}
=
\theta_{\min}
+
(\theta_{\max}-\theta_{\min})
\min\left(
\frac{\sigma_k^{j,\tau}}
{\sigma_{\mathrm{ref}}},
1
\right)
}
$$

其中：

- $\theta_{\min}\geq0$：最低风险厌恶参数；
- $\theta_{\max}>\theta_{\min}$：最高风险厌恶参数；
- $\sigma_{\mathrm{ref}}>0$：参考不确定性。

第一版可采用：

| 参数 | 初始值 |
|---|---:|
| θ_min | 0 |
| θ_max | 5 |
| σ_ref | 0.5 m |

例如，当 $\sigma=0.2\,\mathrm m$ 时：

$$
\theta=5\times\frac{0.2}{0.5}=2.
$$

当 $\sigma\geq0.5\,\mathrm m$ 时，$\theta=5$。

**本版本规定：θ 只由预测不确定性决定，不再加入距离、相对速度或其他状态因素。**

#### （3）Spectral Function

采用 Exponential Spectral Function：

$$
\boxed{
\phi_\theta(u)
=
\frac{\theta e^{\theta u}}
{e^\theta-1}
}
$$

其中 $u\in[0,1]$，并在 $\theta=0$ 时定义：

$$
\phi_0(u)=1.
$$

这里的 $u$ 表示损失分位数。

当 $\theta=0$ 时，各分位数权重均匀。

$\theta$ 增大时，谱函数对较高损失分位数赋予更大权重。

#### （4）为什么使用 Exponential Spectral Function？

因为它具有以下特点：

1. 只需要一个参数 $\theta$，便于控制风险厌恶程度。
2. 谱函数非负、归一化，并且随分位数非递减。
3. 当 $\theta=0$ 时，对应 Expected Loss。
4. $\theta$ 可以连续调整，便于根据预测不确定性实现自适应。

需要理解，$\theta$ 越大并不意味着机器人一定会选择更长的绕行路线。最终决策还取决于候选轨迹的损失分布以及 MPC 中其他代价和约束。

### 4.4 Monte Carlo Spectral Risk

#### （1）为什么需要 Monte Carlo Sampling？

我们已经得到了障碍物未来状态的 Gaussian Prediction：

$$
\mathbf Z_{k+\tau|k}^j
\sim
\mathcal N(\hat{\mathbf z},P).
$$

但由于 Random Loss 包含距离、Sigmoid 和 Relative Closing Speed，直接计算其概率分布通常比较困难。

因此采用 Monte Carlo 方法近似。

对于一个障碍物、一个预测时间步，生成 $M$ 个随机状态：

$$
\mathbf Z^{(1)},\ldots,\mathbf Z^{(M)}.
$$

每个状态样本都包含位置和速度。

对于某条候选机器人轨迹在这一时刻的状态，分别计算：

$$
L^{(1)},L^{(2)},\ldots,L^{(M)}.
$$

这些损失值可以近似描述随机损失分布。

#### （2）损失排序

对样本损失升序排列：

$$
L_{(1)}
\leq L_{(2)}
\leq\cdots
\leq L_{(M)}.
$$

最右侧是损失最大的样本。

#### （3）离散谱权重

采用：

$$
\boxed{
w_m(\theta)
=
\frac{
e^{\theta m/M}
-
e^{\theta(m-1)/M}
}{
e^\theta-1
}
}
$$

其中 $m=1,\ldots,M$。

当 $\theta=0$ 时：

$$
w_m=\frac1M.
$$

使用稳定的指数差计算，避免 $\theta$ 很小时的数值精度问题。

#### （4）Spectral Risk

最终：

$$
\boxed{
\rho_\theta(L)
\approx
\sum_{m=1}^{M}
w_m(\theta)L_{(m)}
}
$$

可以理解为：

**先将所有未来损失从小到大排列，再根据当前预测不确定性确定的谱权重，计算加权损失。**

这里和普通的 Expected Loss 不同：

- Expected Loss 对经验分位数使用均匀权重。
- Spectral Risk 可以对高损失样本赋予更大的权重。

#### （5）编程要求

建议接口：

```python
def spectral_weights(theta, sample_count):
    """
    返回长度为 M 的非负谱权重
    """
    pass


def spectral_risk(losses, weights):
    """
    losses: (M,)
    weights: (M,)

    先排序损失，再加权求和
    """
    pass
```

对于多个障碍物和多个预测时间步，需要分别计算对应的 $\theta$、谱权重和 SRM。

#### （6）重要的计算要求

每次 MPC 开始时：

1. 生成障碍物未来随机状态样本。
2. 计算当前周期所有 $\theta$。
3. 根据 $\theta$ 计算谱权重。
4. 在当前 MPC 优化过程中固定这些随机样本和谱权重。
5. 候选机器人轨迹变化时，重新计算 Loss 和 Spectral Risk。

不要每次评价候选控制序列时重新随机采样，否则相同控制序列可能因为新的随机样本而得到不同目标函数值，影响优化器稳定性。

#### （7）数值验证

构造四个损失样本：

$$
L=[0,\ 0.1,\ 0.3,\ 1.0].
$$

当 $\theta=0$ 时：

$$
\rho_0(L)=0.35.
$$

逐渐增大 $\theta$，检查 SRM 是否非递减。

同时完成：

- 谱权重非负性测试；
- 谱权重求和为 1；
- 固定损失的 SRM 单调性；
- 常数损失测试；
- SRM 上下界测试；
- 不同 $\theta$ 对应的谱函数曲线。

**本模块验收标准：** Random Loss、Adaptive $\theta$、谱权重和 SRM 计算均正确，所有数值测试通过。

---

## 五、Module 3：State-Aware Spectral Risk MPC

### 5.1 本模块的目的

前面的模块只能评价给定机器人状态或轨迹的风险。

但机器人真正需要解决的是：

**未来应该如何运动，才能在避让动态障碍物的同时到达目标？**

因此，需要将 Spectral Risk 引入 MPC。

MPC 通过优化未来一段时间内的控制输入，得到机器人未来的预测轨迹。

每条候选轨迹具有不同的：

- Goal Cost；
- Control Cost；
- Spectral Risk；
- 约束满足情况。

优化器需要综合考虑这些因素。

### 5.2 机器人运动模型

本任务使用二维 Unicycle Model。

定义机器人状态：

$$
\boldsymbol\xi_k=
[x_k,y_k,\psi_k,v_k]^\top.
$$

控制输入：

$$
\mathbf u_k=[a_k,\omega_k]^\top.
$$

其中：

- $x,y$：机器人位置；
- $\psi$：航向角；
- $v$：线速度；
- $a$：线加速度；
- $\omega$：角速度。

运动模型：

$$
\begin{aligned}
x_{k+1}&=x_k+v_k\cos\psi_k\Delta t,\\
y_{k+1}&=y_k+v_k\sin\psi_k\Delta t,\\
\psi_{k+1}&=\psi_k+\omega_k\Delta t,\\
v_{k+1}&=v_k+a_k\Delta t.
\end{aligned}
$$

机器人速度向量：

$$
\mathbf v_R=
\begin{bmatrix}
v\cos\psi\\
v\sin\psi
\end{bmatrix}.
$$

第一版可采用：

| 参数 | 初始值 |
|---|---:|
| Δt | 0.1 s |
| MPC Prediction Horizon | 20 steps |
| 线速度范围 | 0–1.0 m/s |
| 加速度范围 | −1.0 至 1.0 m/s² |
| 角速度范围 | −1.5 至 1.5 rad/s |
| Monte Carlo Samples | 64 |

这些参数只作为初始调试设置，不是最终实验参数。

### 5.3 为什么使用 Goal Cost 而不是 Tracking Cost？

本任务中机器人只需要从起点到达给定目标，不要求跟踪一条事先指定的完整轨迹。

例如，机器人与目标之间存在一个正在横穿道路的行人。

机器人可以：

- 提前减速；
- 暂时等待；
- 从左侧绕行；
- 从右侧绕行。

如果强制跟踪起点到终点的直线，机器人偏离直线就会受到额外惩罚，可能不利于合理避障。

因此，本任务使用 **Goal-Oriented MPC**。

这样 MPC 可以自主选择局部运动轨迹，而不是必须贴近一条固定参考路径。

### 5.4 Goal Cost

设目标位置为：

$$
\mathbf p_g=
[x_g,y_g]^\top.
$$

定义：

$$
\boxed{
J_{\mathrm{goal}}
=
q_g
\sum_{\tau=1}^{N}
\|\mathbf p_{k+\tau}^R-\mathbf p_g\|^2
}
$$

其中 $q_g>0$。

这一项鼓励机器人在整个预测时域内逐渐接近目标。

例如，如果机器人面对两条候选轨迹：

- 轨迹 A：在预测时域内持续向目标接近；
- 轨迹 B：在预测时域内偏离目标较远；

在其他代价相近的情况下，Goal Cost 会更倾向于轨迹 A。

需要注意的是，**Goal Cost 只是鼓励机器人接近目标，并不会强制机器人沿直线运动。**

如果直接向目标运动存在较高风险，MPC 仍可以选择减速、等待或绕行。

本任务只保留 Goal Cost，不再单独设置 Terminal Cost，减少目标函数中的冗余设计和参数调节。

### 5.5 Control Cost

为了避免机器人频繁急加速、急减速及快速转向，定义：

$$
\boxed{
J_{\mathrm{control}}
=
\sum_{\tau=0}^{N-1}
\left(
\|\mathbf u_{k+\tau}\|_R^2
+
\|\Delta\mathbf u_{k+\tau}\|_D^2
\right)
}
$$

其中：

- 第一项限制过大的控制输入；
- 第二项限制控制输入的突然变化。

对于当前控制周期的第一步，控制变化应当相对于上一周期实际执行的控制输入计算。

需要注意，Control Cost 不应设置过大，否则机器人可能不愿意加速或转向，影响导航和避障。

### 5.6 State-Aware Spectral Risk Cost

对于每个动态障碍物 $j$ 和未来时间步 $\tau$，Module 2 输出：

$$
\rho_{\theta_k^{j,\tau}}(L_k^j(\tau)).
$$

定义：

$$
\boxed{
J_{\mathrm{risk}}
=
\sum_{\tau=1}^{N}
\sum_{j=1}^{N_o}
\rho_{\theta_k^{j,\tau}}
(L_k^j(\tau))
}
$$

其中 $N_o$ 为动态障碍物数量。

需要理解：

这不是简单地计算障碍物与机器人之间的距离。

对于 MPC 的每条候选轨迹，在每个未来时间步，都需要利用多个障碍物状态样本计算 Random Loss，再通过 Spectral Weight 得到风险值。

因此，不同控制输入会产生不同机器人轨迹，进而产生不同的 Spectral Risk。

### 5.7 MPC 总目标函数

最终确定：

$$
\boxed{
J_{\mathrm{MPC}}
=
J_{\mathrm{goal}}
+
J_{\mathrm{control}}
+
\lambda_RJ_{\mathrm{risk}}
+
J_{\mathrm{slack}}
}
$$

其中：

- $J_{\mathrm{goal}}$：推动机器人接近目标；
- $J_{\mathrm{control}}$：保证控制平稳；
- $J_{\mathrm{risk}}$：评价不确定动态环境中的潜在风险；
- $J_{\mathrm{slack}}$：惩罚动态安全约束的松弛。

这里必须区分两个参数。

**θ：** 决定不同损失分位数在 SRM 中的权重。

**λ_R：** 决定 Spectral Risk Cost 在 MPC 总目标中的重要程度。

它们不是同一个参数，不能混淆。

### 5.8 Collision Avoidance Constraints

#### （1）静态障碍物

初版可以使用圆形静态障碍物。

约束机器人预测位置不得与障碍物发生几何重叠，并保持指定安全间距。

初期建议先使用无静态障碍物的开放环境，确认动态避障功能正常后再添加简单静态障碍物。

#### （2）动态障碍物

动态障碍物的预测位置具有不确定性。

因此，动态安全约束不仅考虑预测均值，也考虑预测协方差。

定义：

$$
\boxed{
\|\mathbf p_R-\boldsymbol\mu_O\|
\geq
r_R+r_O+d_{\min}+b-s
}
$$

其中：

- $\boldsymbol\mu_O$：障碍物未来位置预测均值；
- $d_{\min}$：几何安全裕量；
- $b$：预测不确定性补偿；
- $s\geq0$：松弛变量。

采用：

$$
\boxed{
b=
\sqrt{
\chi^2_{2,1-\delta}
\lambda_{\max}(\Sigma)
}
}
$$

其中 $\chi^2_{2,1-\delta}$ 为二维卡方分布的相应分位数。

此约束对于每个障碍物、每个预测时间步分别建立。

动态约束松弛代价可采用：

$$
J_{\mathrm{slack}}
=
\lambda_s\sum_{\tau,j}s_{j,\tau}^2.
$$

**需要注意：**

动态安全约束与 Spectral Risk Cost 的作用不同。

安全约束用于限制预测轨迹进入不合适的区域，而 SRM 用于评价候选轨迹的风险偏好。

即使使用 SRM，也不能认为机器人自动具有严格安全保证。

Gaussian 安全裕量的概率解释依赖预测模型准确，并且当约束使用非零 slack 时，原来的概率解释不再直接成立。

如果优化失败或者预计存在严重碰撞危险，需要触发预先定义的减速或停止策略，同时记录失败原因。

### 5.9 MPC 求解方法

第一版采用 Python 实现 Nonlinear MPC。

建议首先使用：

`scipy.optimize.minimize(method="SLSQP")`

由于 MPC 是非线性、非凸优化问题，SLSQP 只能提供局部数值解，不能保证找到全局最优。

实现要求：

1. 使用控制输入序列作为主要优化变量；若引入 Slack，还需要同时优化相应松弛变量。
2. 通过 Unicycle Model 正向模拟得到未来机器人状态。
3. 根据预测状态计算各项 Cost。
4. 添加状态、控制和避障约束。
5. 使用上一轮 MPC 解进行 Warm Start。
6. 记录求解器状态、目标值、求解时间以及约束违反情况。

特别需要注意，SRM 涉及排序，Random Loss 涉及 `max`，目标函数可能存在非光滑点。

可以先使用有限差分进行调试。若优化不稳定，再检查梯度及数值平滑处理。

不要为了让算法运行而随意修改已经确定的风险公式。

---

## 六、完整闭环算法流程

每个 MPC 控制周期按照以下顺序执行。

**Step 1：获取当前状态**

获得机器人当前状态，以及动态障碍物最新的位置观测。

**Step 2：更新 Kalman Filter**

利用最新观测更新动态障碍物状态均值和协方差。

**Step 3：预测未来 N 步障碍物运动**

得到未来位置、速度及协方差。

**Step 4：计算 Adaptive Spectral Weight**

利用未来位置协方差计算 $\sigma$ 和 $\theta$，并计算谱权重。

**Step 5：Monte Carlo Sampling**

针对每个障碍物和预测时间步，生成固定数量的位置—速度随机样本。

**Step 6：MPC Optimization**

对于不同候选控制序列：

- 预测机器人未来运动；
- 计算 Goal Cost；
- 计算 Control Cost；
- 计算 Random Loss 和 Spectral Risk；
- 检查避障约束；
- 求解最优控制序列。

**Step 7：执行控制**

如果优化结果通过可行性检查，执行最优控制序列中的第一个控制输入。

若求解失败或触发安全异常，采用预设回退策略并记录。

**Step 8：重新规划**

获得新的观测，重复上述过程，直到到达目标或者仿真结束。

### 建议主程序结构

```python
initialize_environment()
initialize_robot()
initialize_obstacles()
initialize_kalman_filters()
initialize_mpc()

while not finished:

    # 1. 当前状态与障碍物测量
    robot_state = get_robot_state()
    measurements = get_obstacle_measurements()

    # 2. 更新动态障碍物状态
    update_kalman_filters(measurements)

    # 3. 未来运动预测
    predictions = predict_obstacles(horizon=N)

    # 4. 根据预测协方差计算 theta
    theta = compute_adaptive_theta(predictions)

    # 5. 计算离散谱权重
    weights = compute_spectral_weights(theta, M)

    # 6. 固定当前 MPC 周期的随机样本
    obstacle_samples = sample_obstacle_states(
        predictions, M
    )

    # 7. 求解 MPC
    result = solve_mpc(
        robot_state=robot_state,
        goal=goal,
        predictions=predictions,
        samples=obstacle_samples,
        spectral_weights=weights
    )

    # 8. 执行控制
    if solution_is_acceptable(result):
        execute_first_control(result)
    else:
        execute_fallback_control()

    # 9. 推进仿真
    advance_simulation()
```

程序中必须明确区分：

- Ground Truth：仿真环境中的真实状态；
- Measurement：传感器模拟观测；
- Prediction：控制器根据观测计算的未来估计。

**MPC 不允许直接使用仿真环境提供的真实未来障碍物轨迹。**

---

## 七、编程实施计划

要求按照以下顺序推进，不要一开始就实现全部模块。

### Stage 1：普通 Goal-Oriented MPC

首先不考虑动态障碍物。

完成：

- Unicycle Model；
- Goal Cost；
- Control Cost；
- MPC 滚动优化。

测试机器人从起点向目标运动。

设置不同初始航向角，检查机器人是否能够转向目标并逐渐接近目标。

应设置明确的目标到达判定，包括位置误差阈值和接近目标时的速度要求。

**验收：** 机器人能够稳定向目标运动，速度和控制输入满足约束。

### Stage 2：Kalman Filter Prediction

添加一个匀速运动障碍物，但暂时不加入 MPC 避障。

实现 Module 1，并独立检查预测结果。

**验收：** 预测位置、速度及协方差计算正确。

### Stage 3：独立实现 Spectral Risk

不接入 MPC。

实现：

- Random Loss；
- Prediction Uncertainty；
- Adaptive θ；
- Spectral Weights；
- Monte Carlo SRM。

**验收：** 通过第四节列出的数值测试，确认谱权重及风险评价结果正确。

### Stage 4：集成 SA-SRM-MPC

将 Module 1、Module 2 和 Module 3 连接起来。

初期可以从单个动态障碍物开始调试。

重点检查：

- MPC 是否能够正确调用 SRM；
- 不同候选轨迹是否具有不同 SRM；
- 机器人是否能够根据风险调整运动；
- 是否出现控制振荡；
- 求解器是否频繁失败；
- 是否能够在避障后继续接近目标。

**验收：** 实现完整的闭环风险感知运动规划，并通过基本功能检查。

### Stage 5：程序完善与稳定性测试

完成基本集成后，对整个程序进行检查和完善。

重点包括：

- 各模块接口是否统一；
- 参数是否正确传递；
- Monte Carlo 样本是否正确复用；
- 优化约束是否正确；
- Warm Start 是否正常工作；
- 计算效率是否满足初步运行要求；
- 优化失败时是否具有明确的处理机制。

具体的复杂仿真场景及后续实验安排暂不规定。

---

## 八、代码结构建议

```text
SA_SRM_MPC/
│
├── main.py
├── config.yaml
├── requirements.txt
├── README.md
│
├── environment/
│   ├── robot.py
│   ├── dynamic_obstacle.py
│   └── simulation.py
│
├── prediction/
│   ├── kalman_filter.py
│   └── obstacle_predictor.py
│
├── risk/
│   ├── random_loss.py
│   ├── adaptive_theta.py
│   ├── spectral_risk.py
│   └── monte_carlo.py
│
├── mpc/
│   ├── robot_dynamics.py
│   ├── mpc_objective.py
│   ├── constraints.py
│   └── mpc_solver.py
│
├── tests/
│   ├── test_prediction.py
│   ├── test_random_loss.py
│   ├── test_spectral_weights.py
│   └── test_mpc.py
│
└── results/
```

所有主要参数需要统一管理，避免散落在不同文件中。

---

## 九、任务验收标准

### Level 1：基础功能

完成机器人运动模型、Kalman Filter、Random Loss 和 Spectral Risk 的独立实现，各项单元测试通过。

### Level 2：完整算法

完成 SA-SRM-MPC 闭环仿真，机器人能够在动态障碍物环境中自主运动，并正确调用风险评价模块。

### Level 3：程序稳定性

完成完整算法的运行检查，确认：

- 动态障碍物预测结果正确；
- Random Loss 计算正确；
- Adaptive Spectral Weight 计算正确；
- MPC 能够根据风险优化机器人运动；
- 控制输入满足规定约束；
- 优化失败及异常情况能够被正确检测和处理。

本阶段不要求完成其他方法的对比实验。

---

## 十、实现过程中需要特别注意的几个问题

**问题 1：是不是预测不确定性越大，机器人一定会绕得更远？**

不是。

预测不确定性会影响随机损失分布，也会调整 θ，但最终轨迹由 MPC 的多个代价和约束共同决定。

**问题 2：为什么不能直接将预测不确定性加到 Random Loss 中？**

本方法刻意将两个概念分开：Random Loss 表示某个未来运动情形下的潜在损失；Spectral Weight 表示如何评价不同损失分位数。

预测不确定性已经通过随机状态采样影响 Loss 分布，同时用于调整风险偏好。

**问题 3：是否只要 SRM 较小，机器人就一定安全？**

不是。SRM 是风险评价指标，不能替代避障约束，也不能直接保证真实环境下的零碰撞概率。

**问题 4：为什么每次 MPC 优化要固定 Monte Carlo 样本？**

因为优化器需要比较不同控制序列的目标函数值。如果每次目标函数评价都重新随机采样，额外采样噪声可能干扰优化，造成收敛不稳定。

**问题 5：为什么使用 Goal Cost，而不是 Tracking Cost？**

因为当前研究希望机器人自主决定如何绕开动态障碍物到达目标，而不要求严格跟踪固定参考路径。

**问题 6：为什么不再单独使用 Terminal Cost？**

因为当前 Goal Cost 已经对预测时域内每个时间步的目标距离进行惩罚，可以持续引导机器人向目标运动。

初版无需额外设置 Terminal Cost，以减少参数和实现复杂度。

**问题 7：如果机器人一直停着不走怎么办？**

首先检查 Goal Cost、Risk Cost 和 Control Cost 的相对尺度，其次检查动态安全约束、Slack 和优化状态。

不能通过直接删除风险代价或安全约束掩盖问题。

**问题 8：如果预测不确定性很大，但 θ 已经达到上限怎么办？**

这是当前自适应函数的设计结果。

θ 被限制在指定范围内，避免风险偏好参数无限增大。

现阶段不需要设计新的自适应函数。

**问题 9：如果 MPC 优化失败怎么办？**

首先检查优化变量、初始解、运动约束、动态安全距离约束和目标函数数值是否正确。

然后检查求解器是否陷入局部最优或无法满足约束。

需要明确区分算法设计问题、数值求解问题和安全约束不可行问题。

**问题 10：如果复杂环境下机器人绕不过障碍物怎么办？**

先检查预测时域、初始控制序列、目标代价和局部优化问题。

Goal-Oriented MPC 可能存在局部最优，不要求学生在此阶段解决所有复杂地图的全局导航问题。

---

**本任务的核心要求是准确实现三个已经确定的模块，理解各模块的数学原理及相互关系，并形成正确、稳定、可扩展的 SA-SRM-MPC 程序。**

在基础算法实现完成后，再进一步安排复杂场景设计和论文实验。
