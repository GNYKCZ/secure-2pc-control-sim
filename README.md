# Secure 2PC Dynamic Control — MATLAB/Simulink Closed-Loop Simulation Suite

硕士毕业论文《面向资源受限微控制器的安全两方动态控制实时实现与优化》扩展 MATLAB/Simulink 高保真闭环联合仿真工程（**Exp 1–12 全满贯佐证套件**，含程序化 Simulink/Stateflow 模型、43 项自动断言、12 组论文级 `.png/.pdf` 图与 5 张 `booktabs` LaTeX 表格）。

## 工程目录结构

- `config/`
  - `amb_config.m`：非线性 2-DOF 主动磁轴承（MIMO $6\times 6$）物理参数、零延迟名义 LQG 控制器、Q25/伪梅森素域与 STM32F103 单算子参数化基元配置
  - `servo_config.m`：非线性双惯量柔性精密伺服（SISO $5\times 5$）物理参数（含 Stribeck/库仑摩擦与 $\pm 2.0\,\mathrm{N\cdot m}$ 限幅）与控制器配置
- `src/`
  - `secure_2pc_core.m`：基于 `java.math.BigInteger` 的真实伪梅森素域 $\mathbb{F}_p$（$p=2^{191}-19$ 等）分阶段两方秘密共享协议核（列块状态前缀 + 测量后缀 + 协议 2 统计掩码定点截断 + 反馈校正份额叠加）
  - `protocol_analytics.m`：确定性帧字节、前缀流量占比、域乘/归约次数、串行传输下界与基于 STM32F103 实测单算子基元的参数化实时边界计算
  - `phasic_discretization.m`：定相施加精确离散化矩阵 $\Psi(T_s,\Delta)$、$\ell_1$ 扰动放大增益、未饱和判据、全运行期状态包络 $B_\xi(T_s,\Delta)$ 与位宽/字数反向校核
  - `build_models.m` / `build_servo_model.m`：纯文本程序化构建 Simulink + Stateflow 离散事件闭环模型（生成 `models/amb_secure_2pc_closedloop.slx` 与 `models/servo_secure_2pc_closedloop.slx`）
  - `run_amb_simulink.m` / `run_servo_simulink.m`：`Simulink.SimulationInput` 封装与指标提取
  - `export_latex_tables.m`：直接从已验收结果自动生成 5 张论文级 `booktabs` `.tex` 表格（`outputs/tables/tab1..tab5.tex`）
- `experiments/`
  - `exp1_protocol_equivalence.m`：Exp 1 — $\mathbb{F}_{2^{191}-19}$ 分阶段 2PC 与未切分/明文定点 `0 LSB` 等价性核验
  - `exp2_closedloop_ablation.m`：Exp 2 — 四类执行配置 Simulink/Stateflow 非线性闭环联合对照与四槽材料池库存跟踪
  - `exp3_feedback_and_mc.m`：Exp 3 — 大初值饱和与单轴偏置故障反馈校正开/关对比 + 40 轮非理想因素蒙特卡洛与定相抖动隔离核验
  - `exp4_phase_bitwidth_coupling.m`：Exp 4 — 施加相位 $\Delta \to$ 扰动放大 $\to$ 模数字数 $n_w$ 由 6 字跳变至 7 字反向耦合闭环
  - `exp5_feasibility_atlas.m`：Exp 5 — $(T_s,\Delta/T_s)$ 三边界跨层联合可行域与跨端侧平台参数化评估图谱
  - `exp6_twomass_servo.m`：Exp 6（辅助对象）— 非线性双惯量柔性精密伺服（SISO $5\times 5$）$\mathbb{F}_p$ 2PC 等价性与 Simulink 闭环谐振抑制验证
  - `exp7_feedback_sweep_prop1.m`：Exp 7 — 命题 1 跨周期反馈释放上界完整两段折线扫描（平台段 $b_i \to$ 拐点 $h^* \to$ 单位斜率爬坡 $\to$ 超期撞壁）
  - `exp8_roa_and_fault_envelope.m`：Exp 8 — 二维饱和吸引域（ROA，$25\times 25$ 网格）与二维 X 轴故障容忍包络相图（反馈校正开/关全局对比）
  - `exp9_full_ablation_gantt.m`：Exp 9 — 六级跨层单点消融阶梯（Config A–F，含无定相锁存抖动对照）与四板跨周期微秒级时序甘特图
  - `exp10_hidden_L_tradeoff.m`：Exp 10 — 客户端持 $L$（$6\times 6$）vs 回执吸收型全隐藏 $L$（$6\times 8$）隐私—实时成本定量权衡
  - `exp11_precision_security_pool.m`：Exp 11 — 定点精度 $\ell_f \times$ 统计安全参数 $\kappa$ 帕累托权衡与式（9）库存紧致下界压测（$K_j=1..4$）
  - `exp12_robustness_sensitivity.m`：Exp 12 — 陀螺耦合转速 $\Omega_g$ / 负刚度摄动稳定性与通道采样偏斜（0–3 ms）Simulink 鲁棒性扫描
- `tests/verify_all.m`：静态 `checkcode` 语法/警告检查 + 43 项定量自动断言（导出 `outputs/metrics.json`）
- `run_all.m`：一键全流程编译模型、执行 Exp 1–12、导出 12 组图像与 5 张 LaTeX 表格并跑通全部断言

## 一键运行与自动验收（MATLAB R2024b）

```powershell
& "D:\Matalab\bin\matlab.exe" -batch "run_all"
```

## 核心验收结果摘要（43/43 PASS，26 个 `.m` 文件 0 `checkcode` 警告）

| 模块 | 关键定量验证结果 |
| :--- | :--- |
| **Exp 1 (2PC 等价性)** | $\mathbb{F}_{2^{191}-19}$ (Q25) 分阶段 vs 未切分/明文参考误差严格 `0 LSB`；协议 2 单步截断误差 `0.9669 LSB < 1 LSB`；前缀占对等逻辑流量 `88.72%`（1942 B / 2189 B） |
| **Exp 2 (Simulink 四配置对照)** | 同步等待与前缀后置（下界 `14.35 ms >= 11 ms`）`0%` 按期中止并于 `0.185 s` 撞壁；整拍延迟极限环 `0.8698 mm`（恶化 `128.6x`）；本文方案 `100%` 按期（最大 `8.08 ms < 11 ms`），稳态 `0.0068 mm`，四槽 $K_j^{\min}=[3,1,2]\le 4$ |
| **Exp 3 (反馈校正与 MC)** | 大初值 `(1.8, 0.9) mm` 饱和与 X 轴 4 拍 `-2.5 A` 故障下：开反馈收敛，关反馈分别 `68.1 ms` 与故障后 `134.7 ms` 撞壁；40 轮非理想蒙特卡洛 `100%` 存活/按期，定相锁存抖动隔离残差 `0.00e+00 mm` |
| **Exp 4 (位宽反向耦合)** | 半周期 `Delta/Ts=0.50` 仅需 `190 bit`（6 字 $2^{191}-19$）；推迟至 `0.90` 时 $\ell_1$ 增益增至 `92.4`，在 `0.82` 处跃迁至 7 字 $2^{223}-235$，前缀字节 `+16.5%`、$O(n_w^2)$ 域乘 `+36.1%` |
| **Exp 5 (联合可行域)** | `(24 ms, 0.50)` 严格位于三边界联合可行多边形内部；T1 级平台上前缀前移将半周期最小可行周期由 `30.71 ms` 压至 `18.10 ms`，字数跳变 `6->7` 回升至 `19.50 ms` |
| **Exp 6 (双惯量柔性伺服)** | SISO $5\times 5$（$\omega_r=36.74\,\mathrm{rad/s}$，前缀 `87.66%`）2PC `0 LSB`；前缀后置 `0%` 按期停机，整拍延迟扭振极限环 `0.5403 rad`（恶化 `948.1x`），本文方案 `100%` 按期（最大 `6.51 ms < 9 ms`） |
| **Exp 7 (命题 1 完整两段折线)** | 扫描 $\delta\in[0,12]\,\mathrm{ms}$ 完整复现平台段（波动 `0.0000 ms`）$\to$ 拐点 $\delta^*=7.19\,\mathrm{ms} \to$ 单位斜率爬坡（斜率 `0.979`）$\to$ 越过 $\delta_{\max}=10.14\,\mathrm{ms}$ 超期撞壁，解析与 Simulink 偏差仅 `0.032 ms` |
| **Exp 8 (2D ROA 与故障包络)** | 二维饱和吸引域（$[-2.4,2.4]^2\,\mathrm{mm}$）由关反馈 `41.8%` 扩至开反馈 `84.6%`（**`2.03x`**）；二维 X 轴故障恢复覆盖率由 `70.8%` 升至 `100.0%`（**`1.41x`**） |
| **Exp 9 (六级消融与甘特图)** | Config A（`128.7 ms`）$\to$ B（`14.35 ms` 撞壁）$\to$ C（极限环）$\to$ D（无锁存 $\pm1.2\,\mathrm{ms}$ 抖动偏移 `21.7 um`）$\to$ E（关反馈撞壁）$\to$ F（零抖动偏移 `0.0 um`，前缀 `20.14 ms < 24 ms`） |
| **Exp 10 (全隐藏 $L$ 权衡)** | 回执吸收型全隐藏 $L$（$6\times 8$）在 $\mathbb{F}_{2^{191}-19}$ 上 `0 LSB` 等价，与变体 1 闭环偏差 `2.96e-7 mm`；代价完全隔离在采样前前缀（`+34.6%` 字节，完成时刻 `21.73 ms <= 24 ms`），在线后缀延迟 **`+0.0%`** |
| **Exp 11 (精度安全帕累托与库存紧界)** | $\kappa=128$（4096 拍累计 TVD $\le 2^{-114}$）下 Q25 恰处 6 字帕累托拐点（精度较同 6 字 Q16 提升 **`261x`**，Q28 跳至 7 字）；Simulink 压测证实 $K_j=1,2$ 溢出撞壁、$K_j=3,4$ `100%` 按期 |
| **Exp 12 (摄动与偏斜鲁棒性)** | 陀螺耦合 $\Omega_g\in[0,32]\,\mathrm{rad/s}\times\delta k_x\in[-20\%,+20\%]$ 摄动盒中，半周期稳定域达 **`83.9%`**（迟滞 18 ms 仅 `56.6%`，整拍仅 `26.8%`）；Y 轴偏斜扫至 `3.0 ms` 半周期零撞壁（RMS `<= 0.0080 mm`），整拍在 `>= 2.0 ms` 即撞壁 |

## 学术严谨性声明

- 全部帧字节数、前缀流量占比、纯串行链路传输下界、多字域乘/归约次数、单槽材料载荷与模数字数 $n_w$ 均按与原论文完全一致的**确定性协议解析公式**计算；
- 跨维度与跨端侧平台计算耗时均在代码、图表与 LaTeX 表注中显式标明为**“基于 STM32F103C8T6 实测单算子基元的参数化模型评估（非新平台板级实测）”**。
