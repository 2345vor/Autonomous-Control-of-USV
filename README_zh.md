# 无人潜航器自主航行

**面向单桨、单舵细长体中型无人艇（ULV）的速率受限舵机 + 一阶 Nomoto 艏摇模型海试辨识，
以及在辨识模型上的闭环制导仿真（直接追点 / LOS / FR-LOS）。**

[English](README.md) | [中文说明](README_zh.md)

---

本仓库是论文

> P. Liu, Y. Fan, X. Zhang, X. Sun, W. Jiao, and X. Zhou, "Autonomous Control of a Slender-Body Unmanned Latent Vehicle in the Sea-Air Critical State: Theory and Experiment," *IEEE Transactions on Industrial Electronics*, 投稿中, 2026.

的配套开源代码。仓库**仅开源辨识与仿真所必需的最小海试数据子集**，以及完整的辨识与仿真代码，
使论文中的每一项定量结果均可独立复现。

## 模型

辨识模型仅包含少量具有物理意义的参数：

* 舵机（速率饱和环节）：

  ```
  delta_dot = sat_{v_bar}( (delta_c - delta) / tau_c ),   v_bar = 4.3 (°)/s
  ```

  舵角硬限幅 `|delta| <= 29°`（满舵 ±29° 换向约需 14 s）；

* 一阶 Nomoto 艏摇动力学：

  ```
  T * r_dot + r = K(U) * (delta + delta_d),     psi_dot = r
  K(U) = 0.0264 U + 0.034  (1/s, U 单位 m/s),      T = 10 s
  ```

  由 U = 1.7–5.0 m/s 范围内 79 段稳态回转段（±25° 舵阶跃及其它）辨识得到；

* 制导：直接追点（Pure Pursuit，始终瞄准当前航点，前瞻为零）、逐段 LOS
  （当前航段上固定前瞻点，接纳圆切换），以及 **FR-LOS**（可行参考 LOS）——
  通过速率可行界限定前瞻距离的容许窗口，并将近直角转角替换为过渡圆弧，
  圆弧半径随转角、相邻航段长度和辨识得到的最小回转半径自适应调整，
  前瞻点沿整条路径行走。航向回路为条件积分 PI 自动驾驶仪
  （`Kp = 0.6`，`Ki = 0.0035`，积分由误差、艏摇角速度、舵机滞后三重滞回门控）。

## 关键复现结果

| 量 | 本代码 | 论文 |
|---|---:|---:|
| 舵机速率上限 | 4.33 (°)/s（满换向 ≈ 13.4 s） | 4.3 (°)/s，≈ 14 s |
| 有效稳态回转段数 | 79 | 79 |
| K(U) 拟合 | `K = 0.0264 U + 0.0340` | `K = 0.0264 U + 0.034` |
| U₀ = 2.3 m/s 处的 K | 0.095 s⁻¹ | ≈ 0.10 s⁻¹ |
| +25° 阶跃：艏摇角速度 / 航向 RMSE | 0.77 (°)/s / 4.3° | 0.77 / 4.3 |
| −25° 阶跃：艏摇角速度 / 航向 RMSE | 1.13 (°)/s / 7.4° | 1.13 / 7.4 |
| 直接追点走廊 RMS（5 个航次） | 18.3 / 19.3 / 26.9 / 25.6 / 34.8 m | 18.5 / 19.4 / 27.2 / 25.8 / 35.3 m |
| LOS 走廊 RMS（5 个航次） | 15.4 / 16.8 / 16.3 / 17.6 / 26.2 m | 15.5 / 17.0 / 16.6 / 17.9 / 27.0 m |
| FR-LOS 走廊 RMS（LOS 入口航次） | 9.2 / 12.2 / 14.0 / 20.7 m | 9.4 / 12.4 / 14.3 / 21.3 m |

末位小数的微小差异来源于走廊入口状态（用作仿真初值）的测量舍入。

### K–航速辨识

![K 与航速关系](figures/fig_K_vs_speed.png)

*由 79 段稳态回转段得到的回转指数 K 随航速散布及线性拟合。
斜率 0.0264 s⁻²、截距 0.034 s⁻¹ 被航向回路与 FR-LOS 速率可行界共同使用。*

### 独立 ±25° 阶跃上的模型验证

![阶跃验证](figures/fig_step_validation.png)

*两个未参与辨识的独立阶跃响应上，实测（蓝）与模型（橙）的艏摇角速度和航向对比。
模型对中低速右舵工况准确；左舵非对称性界定了模型的不确定范围。*

### FR-LOS 与 LOS 闭环对比

![FR-LOS 对比](figures/fig_frlos_comparison.png)

*四种转速下 LOS（上）与 FR-LOS（下）的仿真走廊横向跟踪误差。
航向回路不变时，FR-LOS 将走廊 RMS 降低 20–45 %，转后峰值由 37–53 m 降至 19–42 m。*

## 仓库结构

```
Autonomous-Control-of-ULV/
├── data/sea_trials/             # 精简、匿名化的海试数据（CSV）
│   ├── rudder_steps_20260629.csv
│   ├── rudder_steps_20260727.csv
│   └── rudder_slew_20260904.csv
├── src/ulv_nomoto/              # 库代码
│   ├── preprocess.py            # 读取、解卷绕、SG 平滑、重采样
│   ├── model.py                 # K(U)、速率限制器、Nomoto 模型
│   ├── identify.py              # 段提取、K(U) 拟合、验证
│   ├── guidance.py              # 航点几何、PP/LOS/FR-LOS、航向 PI
│   └── simulation.py            # 闭环航点跟踪仿真
├── examples/                    # 复现论文图表 / 表格数值
│   ├── 01_rudder_slew_rate.py
│   ├── 02_identify_K_vs_speed.py
│   ├── 03_step_response_validation.py
│   ├── 04_guidance_closed_loop_sim.py
│   └── 05_fr_los_comparison.py
├── figures/                     # 关键复现图（已提交）
├── outputs/                     # 运行生成的图（运行时创建，已忽略）
├── pyproject.toml
├── requirements.txt
└── LICENSE
```

## 数据声明

仅发布辨识所需的通道；**辨识数据中不含任何位置、GNSS 坐标、航点坐标或航迹信息**。

| 文件 | 行数 | 列 | 内容 |
|---|---:|---|---|
| `rudder_steps_20260629.csv` | 60,927 | `t_s, course_deg, speed_mps, rudder_deg` | 长舵阶跃试验，2026-06-29 |
| `rudder_steps_20260727.csv` | 179,513 | 同上 | 长舵阶跃试验，2026-07-27（含两个独立验证窗口） |
| `rudder_slew_20260904.csv` | 3,442 | `t_s, rudder_cmd_deg, rudder_actual_deg` | 一次完整 ±29° 舵换向窗口 |

说明：

* 时间戳为发布记录起始的相对秒数（原始记录器为 1 s 分辨率、约 9 行/秒；
  此结构有意保留，详见 `resample_trial`）。
* `course_deg` 为 GNSS 对地航向；`speed_mps` 为对地航速。
* 示例 4、5 使用的航点折线仅以**局部相对米制坐标 (E, N)** 给出，
  不来源于任何大地坐标。

## 安装

```bash
# 推荐：可编辑安装
pip install -e .

# 或不安装，仅安装依赖后直接运行示例
pip install -r requirements.txt
```

需要 Python 3.9+。

## 快速开始

```bash
cd examples
python 01_rudder_slew_rate.py
python 02_identify_K_vs_speed.py
python 03_step_response_validation.py
python 04_guidance_closed_loop_sim.py
python 05_fr_los_comparison.py
```

脚本以无头模式运行（matplotlib `Agg` 后端），图像写入 `outputs/`。

## 最小 API 示例

```python
from ulv_nomoto import (load_trial, resample_trial,
                        estimate_K_segments, fit_K_U)

tu, psi, r, U, d = resample_trial(load_trial(
    "data/sea_trials/rudder_steps_20260727.csv"))
segments = estimate_K_segments(tu, r, U, d)
slope, intercept = fit_K_U(segments)
print(slope, intercept)     # 0.0264..., 0.0340...
```

## 引用

若在学术工作中使用本代码或数据，请引用配套论文：

```bibtex
@ARTICLE{Liu2026single,
  author  = {Liu, Peng and Fan, Yunsheng and Zhang, Xiaoning and Sun, Xiaojie and Jiao, Weijia and Zhou, Xinyu},
  journal = {IEEE Transactions on Industrial Electronics},
  title   = {Autonomous Control of a Slender-Body Unmanned Latent Vehicle in the Sea-Air Critical State: Theory and Experiment},
  year    = {2026},
  note    = {under review},
}
```

同课题组关于多 ULV 编队控制的相关研究：

```bibtex
@ARTICLE{Fan2026muti,
  author  = {Fan, Yunsheng and Liu, Peng and Duan, Fugao and Sun, Xiaojie and Zhang, Xiaoning and An, Quan},
  journal = {Control Engineering Practice},
  title   = {A Practical Data-Driven Framework for Multi-ULV Formation Switching Control: Design and Experimental Validation},
  year    = {2026},
}
```

## 许可协议

基于 [MIT 许可证](LICENSE) 发布。
