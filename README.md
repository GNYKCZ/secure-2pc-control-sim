# Secure 2PC Dynamic Control — MATLAB/Simulink Closed-Loop Simulation Suite

硕士毕业论文《面向资源受限微控制器的安全两方动态控制实时实现与优化》扩展 MATLAB/Simulink 高保真闭环联合仿真工程。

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
  - `amb_nonlinear_step.m` / `plot_style.m`：非线性 RK4 步进核与统一论文级出图样式
- `experiments/`
  - `exp1_protocol_equivalence.m`：Exp 1 — $\mathbb{F}_{2^{191}-19}$ 分阶段 2PC 与未切分/明文定点 `0 LSB` 等价性核验
  - `exp2_closedloop_ablation.m`：Exp 2 — 四类执行配置 Simulink/Stateflow 非线性闭环联合对照与四槽材料池库存跟踪
  - `exp3_feedback_and_mc.m`：Exp 3 — 大初值饱和与单轴偏置故障反馈校正开/关对比 + 40 轮非理想因素蒙特卡洛与定相抖动隔离核验
  - `exp4_phase_bitwidth_coupling.m`：Exp 4 — 施加相位 $\Delta \to$ 扰动放大 $\to$ 模数字数 $n_w$ 由 6 字跳变至 7 字反向耦合闭环
  - `exp5_feasibility_atlas.m`：Exp 5 — $(T_s,\Delta/T_s)$ 三边界跨层联合可行域与跨端侧平台参数化评估图谱
  - `exp6_twomass_servo.m`：辅助对象 — 非线性双惯量柔性精密伺服（SISO $5\times 5$）$\mathbb{F}_p$ 2PC 等价性与 Simulink 闭环谐振抑制验证
- `tests/verify_all.m`：静态 `checkcode` 语法/警告检查 + 31 项定量自动断言（导出 `outputs/metrics.json`）
- `run_all.m`：一键全流程编译模型、执行全部实验、跑通断言并导出论文级 `.png`/`.pdf` 图

## 一键运行与自动验收（MATLAB R2024b）

```powershell
& "D:\Matalab\bin\matlab.exe" -batch "run_all"
```

## 核心验收结果摘要（31/31 PASS，0 `checkcode` 警告）

| 模块 | 关键定量验证结果 |
| :--- | :--- |
| **Exp 1 (2PC 等价性)** | $\mathbb{F}_{2^{191}-19}$ (Q25) 分阶段 vs 未切分/明文参考误差严格 `0 LSB`；协议 2 单步截断误差 `0.9669 LSB < 1 LSB`；相对双精度请求偏差 `8.14e-7 A`；状态前缀占对等逻辑流量 `88.72%`（1942 B / 2189 B） |
| **Exp 2 (Simulink 四配置对照)** | 同步等待与前缀后置（后置下界 `14.35 ms >= 11 ms`）均 `0%` 按期并触发超时中止，在 `0.185 s` 撞击 `2.5 mm` 保护轴承；整拍延迟陷入剧烈极限环（尾段 RMS `0.8698 mm`，恶化 `128.6x`）；本文方案 `100%` 按期（最大延迟 `8.08 ms < 11 ms`），稳态 RMS `0.0068 mm`，四槽库存 $K_j^{\min}=[3,1,2]\le 4$ 无欠载 |
| **Exp 3 (反馈校正与 MC)** | 大初值 `(1.8, 0.9) mm` 饱和与 X 轴 4 拍 `-2.5 A` 偏置故障下：开启反馈校正双轴平稳收敛，关闭反馈校正分别在 `68.1 ms` 与故障后 `134.7 ms` 撞壁崩溃；叠加噪声 + `0.65 ms` Y 轴偏斜 + `±65 us` 抖动 40 轮蒙特卡洛 `100%` 收敛与按期，定相锁存抖动隔离残差 `0.00e+00 mm` |
| **Exp 4 (位宽反向耦合)** | 半周期 `Delta/Ts=0.50`（$\rho=0.837$）仅需 `190 bit`（6 字 $2^{191}-19$）；推迟至 `Delta/Ts=0.90`（$\rho=0.987$）$\ell_1$ 增益由 `17.5` 增至 `92.4`，位宽越过 `190 bit` 跃迁至 7 字 $2^{223}-235$（`Delta/Ts=0.82` 处跳变），前缀字节 `+16.5%`、$O(n_w^2)$ 域乘 `+36.1%` |
| **Exp 5 (联合可行域)** | 工作点 `(24 ms, 0.50)` 严格位于三边界联合可行域内部；T1 级平台上前缀前移将半周期最小可行周期由后置 `30.71 ms` 压至 `18.10 ms`，字数跳变 `6->7` 使最小可行周期回升至 `19.50 ms` |
| **辅助对象 (双惯量柔性伺服)** | SISO $5\times 5$（$\omega_r=36.74\,\mathrm{rad/s}$，前缀占比 `87.66%`）2PC 误差 `0 LSB`；前缀后置 `0%` 按期中止停机，整拍延迟引发剧烈扭转极限环（尾段负载 RMS `0.5403 rad`，较半周期 `0.00057 rad` 恶化 `948.1x`），本文方案 `100%` 按期（最大 `6.51 ms < 9 ms`） |

## 学术严谨性声明

- 本工程中全部帧字节数、前缀流量占比、纯串行链路传输下界、多字域乘/归约次数、单槽材料载荷与模数字数 $n_w$ 均按与原论文完全一致的**确定性协议解析公式**计算；
- 跨维度与跨端侧平台计算耗时均显式标注为**“基于 STM32F103C8T6 实测单算子基元的参数化模型评估（非新平台板级实测）”**，绝不编造未上板硬件实测耗时或静态内存占用。
