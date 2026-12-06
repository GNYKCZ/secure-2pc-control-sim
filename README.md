# Secure 2PC Dynamic Control — MATLAB/Simulink Closed-Loop Simulation Suite

硕士毕业论文《面向资源受限微控制器的安全两方动态控制实时实现与优化》扩展 MATLAB/Simulink 高保真闭环联合仿真工程。

## 目录结构

- `config/`：仿真对象、名义控制器、定相离散化、有限域协议及受限端侧平台参数定义
- `src/`：非线性物理模型、伪梅森素域 $\mathbb{F}_p$ 两方秘密共享协议核、离散事件调度/库存模型与程序化生成 Simulink `.slx` 的 `build_models.m`
- `models/`：由 `src/build_models.m` 程序化生成的 Simulink 模型（`.slx`）
- `experiments/`：五组递进闭环仿真实验脚本（Exp 1–5）及辅助对象扩展实验
- `tests/`：自动静态检查与数值/闭环断言核验脚本（`verify_all.m`）
- `outputs/`：自动导出的汇总断言结果（`metrics.json`）与论文级图像（`figures/*.png`、`figures/*.pdf`）
- `run_all.m`：一键全流程编译模型、执行全部实验、跑通自动断言并导出图表

## 研究对象

1. **核心主打对象**：非线性二自由度主动磁轴承（2-DOF Coupled AMB，MIMO $6\times 6$，$n_x=4, n_m=2, n_u=2$）
2. **辅助验证对象**：非线性双惯量柔性精密伺服（Two-Mass Flexible-Shaft Servo，SISO $5\times 5$，$n_x=4, n_m=1, n_u=1$）

## 自动化运行方式（MATLAB R2024b）

```powershell
& "D:\Matalab\bin\matlab.exe" -batch "run_all"
```

## 学术严谨性说明

- 本仓库中的所有帧字节数、前缀流量占比、串行传输下界 $T_{\mathrm{comm}}^{\mathrm{post}}$、多字域乘/归约次数、单槽材料载荷与模数字数 $n_w$ 均按确定性协议解析公式计算；
- 若在跨平台/跨维度可行域分析中引用论文前章 STM32F103 实测单算子基元进行参数化外推，均在代码、结果文件与图题中显式标注为“基于实测单算子基元的参数化模型评估（非新平台板级实测）”。
