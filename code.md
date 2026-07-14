# 汽车压缩机转速 PID 控制算法逻辑文档

## 1. 系统参数与定义

### 1.1 符号定义
| 符号 | 含义 | 代码变量 | 值/范围 |
| :--- | :--- | :--- | :--- |
| $\Delta t$ | 采样周期 | `DT` | $0.1\text{s}$ |
| $K_p$ | 比例增益 | `KP` | $600.0$ |
| $K_i$ | 积分增益 | `KI` | $40.0$ |
| $K_d$ | 微分增益 | `KD` | $100.0$ |
| $n_{max}$ | 最大转速 | `RPM_MAX` | $6000\text{ RPM}$ |
| $n_{min}$ | 最小运行转速 | `RPM_MIN` | $1000\text{ RPM}$ |
| $n_{off}$ | 停机转速 | `RPM_OFF` | $0\text{ RPM}$ |
| $T_{freeze}$ | 结冰保护阈值 | `FREEZE_THRESHOLD` | $1.0^\circ\text{C}$ |
| $T_{recover}$ | 恢复运行阈值 | `RECOVER_THRESHOLD` | $4.0^\circ\text{C}$ |
| $\alpha$ | 微分滤波系数 | `DERIV_FILTER_ALPHA` | $0.15$ |
| $K_{aw}$ | 反算修正增益 | `anti_windup_gain` | $\frac{1}{K_i} \times 0.8$ |

### 1.2 状态变量
*   $I_{term}$: 积分累加项
*   $e_{prev}$: 上一次误差
*   $D_{filter}$: 微分低通滤波器状态
*   $F_{active}$: 结冰保护激活标志 (0=关闭, 1=激活)

---

## 2. 控制逻辑流程

整个算法遵循 **“安全优先 -> PID计算 -> 抗积分饱和 -> 输出映射”** 的顺序执行。

### 第一步：安全保护检查 (滞回逻辑)
在执行 PID 计算之前，优先检查蒸发器温度是否过低，防止结冰。

*   **触发条件**: 若当前蒸发器温度 $T_{evap} \le T_{freeze} (1.0^\circ\text{C})$
    *   设置 $F_{active} = 1$。
    *   **动作**: 强制返回 $n_{off}$ (0 RPM)，并重置积分项和微分滤波状态。
*   **恢复条件**: 若当前蒸发器温度 $T_{evap} \ge T_{recover} (4.0^\circ\text{C})$
    *   设置 $F_{active} = 0$。
    *   **动作**: 退出保护模式，允许重新计算 PID。

### 第二步：误差计算
计算当前温度与目标温度的偏差。
$$ e(t) = T_{evap} - T_{target} $$

*   **物理含义**:
    *   若 $e(t) > 0$ (蒸发器温度高于目标)，需要增加制冷量。
    *   若 $e(t) < 0$ (蒸发器温度低于目标)，需要减少制冷量。

### 第三步：比例项 (P) 计算
$$ P_{term} = K_p \cdot e(t) $$

### 第四步：微分项 (D) 计算与滤波
为抑制传感器噪声，对微分项进行一阶低通滤波处理。

1.  **计算原始微分**:
    $$ D_{raw} = \frac{e(t) - e_{prev}}{\Delta t} $$
2.  **低通滤波 (LPF)**:
    $$ D_{filter}[n] = \alpha \cdot D_{raw} + (1 - \alpha) \cdot D_{filter}[n-1] $$
3.  **最终微分项**:
    $$ D_{term} = K_d \cdot D_{filter}[n] $$

### 第五步：积分项 (I) 计算与抗积分饱和
采用 **条件积分** 与 **反算修正** 双重抗饱和策略。

1.  **预测未限幅输出**:
    $$ u_{unclamped} = P_{term} + I_{term} + D_{term} $$
2.  **计算限幅输出**:
    $$ u_{clamped} = \text{clip}(u_{unclamped}, 0, n_{max}) $$
3.  **计算饱和量**:
    $$ s = u_{clamped} - u_{unclamped} $$
4.  **Clamping (条件积分)**:
    如果系统已饱和且误差仍在加剧饱和方向，则停止累加积分：
    *   若 $u_{unclamped} > n_{max}$ 且 $e(t) > 0$ (已达上限且需更冷) $\rightarrow$ 停止积分。
    *   若 $u_{unclamped} < 0$ 且 $e(t) < 0$ (已达下限且需更热) $\rightarrow$ 停止积分。
    *   否则，正常累加积分：
        $$ I_{term} \leftarrow I_{term} + K_i \cdot e(t) \cdot \Delta t $$
5.  **Back-calculation (反算修正)**:
    利用饱和量反向修正积分项，加速退出饱和区：
    $$ I_{term} \leftarrow I_{term} + K_{aw} \cdot s \cdot \Delta t $$
6.  **积分硬限幅** (防溢出):
    $$ I_{term} = \text{clip}(I_{term}, -2 \cdot n_{max}, 2 \cdot n_{max}) $$

### 第六步：总输出计算与限制
1.  **求和**:
    $$ u_{sum} = P_{term} + I_{term} + D_{term} $$
2.  **限幅**:
    $$ u_{out} = \text{clip}(u_{sum}, 0, n_{max}) $$

### 第七步：最小转速保护
只要未触发结冰保护，强制压缩机至少以最低转速运行，保证压缩机油路润滑。

*   **逻辑**: 若 $u_{out} < n_{min} (1000 \text{ RPM})$
    *   则设定 $u_{final} = n_{min}$。
*   **否则**:
    *   $u_{final} = u_{out}$。

### 第八步：状态更新
更新上一时刻的误差，为下一次计算做准备。
$$ e_{prev} \leftarrow e(t) $$

---

## 3. 代码核心逻辑伪代码总结

