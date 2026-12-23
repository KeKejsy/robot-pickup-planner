# 《数据结构》课程大作业方案：机器人抓物训练的最优路径规划（题目 6）

> 依据：`数据结构大作业_2026修订版.pdf`（2026 年 11 月修订版）总体要求、题目 6 及界面要求。
> 目标范围：**全部 3 项基本要求 + 全部 3 项提高要求 + SFML 3 / Dear ImGui 图形界面 + 可复现实验分析 + 文件夹内独立环境**。
> 状态：**阶段 1–5 已全部完成**（含基本 1–3、提高 1–3、GUI、Issue #1 修复、批量实验与高清图表分析报告）。

---

## 一、题目概述与数学模型

### 1.1 问题描述

训练场中有 $N$ 个物品点，编号 $1 \sim N$，第 $i$ 个点坐标为 $(x_i, y_i)$，物品重量为 $w_i = \text{weight}(i)$（单位：`kg`）。机器人自重为 $W_{\text{base}}$（固定值，单位：`kg`），从原点 $O(0, 0)$ 出发，依次访问每个点并拾取物品（每个点仅访问一次），最后返回原点。

机器人从点 $i$ 移动至点 $j$ 时的单段能耗为：

$$\text{energy}(i, j) = d(i, j) \times \left(W_{\text{base}} + \sum_{\text{已拾取}} w\right)$$

其中 $d(i, j) = \sqrt{(x_i - x_j)^2 + (y_i - y_j)^2}$ 为二维欧氏距离。设访问排列为 $\pi = (v_1, v_2, \dots, v_N)$，约定 $v_0 = v_{N+1} = (0, 0)$，则总能耗为：

$$E(\pi) = \sum_{k=0}^{N} d(v_k, v_{k+1}) \times \left(W_{\text{base}} + \sum_{t=1}^{k} w(v_t)\right)$$

- 当所有物品重量 $w_i = 0$ 时，该问题退化为经典的欧氏旅行商问题（TSP），属于 **NP 难**问题。
- **关键特性（路径方向不对称性）**：虽然欧氏距离是对称的（$d(i,j)=d(j,i)$），但已拾取重量随行程单调累加，因此正序路径 $(v_1, \dots, v_N)$ 与逆序路径 $(v_N, \dots, v_1)$ 的总能耗通常**不相等**。设计局部搜索（如 2-opt）时必须考虑段内载重变化。

### 1.2 总体约束（源自 PDF）

| 要求项 | 说明 |
| --- | --- |
| 组队与选题 | 4 人小组（除最后一组外），每题不超过 2 组 |
| 编程语言 | **统一使用 C++**（核心算法与图形界面程序必须为 C++） |
| 团队环境 | 默认 4 位组员均为同一配置（Windows + MSYS2 `ucrt64` + `Python 3.14`/`uv`） |
| 提交物 | 每组：完整程序、演示视频、项目结题报告；每人：个人小结 |

---

## 二、功能与算法规划（全覆盖清单）

| 类别 | 需求 | 计划实现方案 | 复杂度 / 规模目标 |
| --- | --- | --- | --- |
| 基本 (1) | 精确算法（$N \le 10$） | 提供 **全排列穷举** 与 **带上界剪枝的回溯法**（可统计展开节点数，直观验证剪枝效果） | 穷举 $O(N! \cdot N)$；剪枝回溯显著更快 |
| 基本 (2) | 启发式算法（$N = 50 \sim 100$） | 多种贪心构造（最近邻 NN、最重最后 HL、最小单步增量、距原点×重量排序）+ **载重感知 2-opt** 改进，并可在小规模实例上与精确解对比误差 | 构造 $O(N^2)$；单轮 2-opt 优化后 $O(N^2)$ |
| 基本 (3) | 优先点约束 | 支持**按位置/编号手动指定**与**按重量阈值 $w_i \ge w_0$ 自动指定**。启发式采用“先全访问优先点、再访问其余点”的约束空间构造 + 衔接边联合优化 + 不越界段内 2-opt；精确求解采用带约束状压 DP | 启发式支持任意规模；精确求解受限于 $2^P + 2^{N-P} - 2$ |
| 提高 (1) | 状态压缩 DP（$N \le 20$） | 二进制掩码表示已拾取集合，预处理子集总重表 `sumW[mask]`，无后效性递推并记录前驱还原最优路径；同时支持优先点约束剪枝 | 时间 $O(2^N \cdot N^2)$；空间 $O(2^N \cdot N)$ |
| 提高 (2) | 大规模元启发式（$N \ge 200$） | 实现 **模拟退火（SA）** 与 **遗传算法（GA / Memetic GA+2opt）**（固定 `std::mt19937` 随机种子），与 **贪心 + 2-opt** 三方对比在 $N=200 \sim 500$ 等规模下的解质量、收敛曲线与耗时 | 支持 $N = 200 \sim 500$ |
| 提高 (3) | 理论思考与实验验证 | 探究“重物早拾取 vs 晚拾取”的权衡机制，以及“优先点恰为重物时的额外能耗代价（Price of Priority）”。由 C++ CLI 批量运行受控实验导出 CSV，用项目局部 Python `.venv` 生成统计图表 | 多因素受控实验 + 统计检验 + 可视化报告 |
| 界面 | C++ 窗口程序 | 鼠标点选/编辑节点、随机生成、文件读写、路径可视化、拾取顺序标注、载重/能耗热力显示、多算法同场对比、机器人移动动画演示 | 桌面 GUI 程序（详见第四节） |

### 2.1 核心算法技术亮点

1. **状压 DP 内存与速度设计（提高 1）**
   - 状态定义：`dp[mask][i]` 表示已拾取集合为 `mask` 且当前位于节点 `i`（$i \in \text{mask}$）时的最小累计能耗。
   - 初始状态：`dp[1 << i][i] = d(0, i) * W_base`。
   - 转移方程（`j ∉ mask`，令 `next = mask | (1 << j)`）：
     $$\text{dp}[\text{next}][j] = \min\Big(\text{dp}[\text{next}][j],\; \text{dp}[\text{mask}][i] + d(i, j) \cdot (W_{\text{base}} + \text{sumW}[\text{mask}])\Big)$$
   - 收尾返回原点：$\min_i \big(\text{dp}[\text{full}][i] + d(i, 0) \cdot (W_{\text{base}} + W_{\text{total}})\big)$。
   - $N = 20$ 内存估算：状态总数 $2^{20} \times 20 = 20{,}971{,}520$。采用连续一维数组 `double dp`（约 `160 MiB`）+ `uint8_t parent`（约 `20 MiB`），总内存约 **`180 MiB`**，可直接在常规笔记本运行；若开启优先点约束且优先点数为 $P$，合法 `mask` 仅限“$P_{\text{mask}}$ 的子集”与“含完整 $P_{\text{mask}}$ 的超集”，状态数可骤降至 $2^P + 2^{N-P} - 2$（非空合法集合）。
   - 工程优化：使用 `-O2`/`-O3` 编译、位操作遍历置位比特（`std::countr_zero` / `mask & (mask - 1)`）、将距离矩阵扁平化提高缓存命中率，并在 $N \le 10$ 上与全排列/回溯结果逐例对拍验证正确性。

2. **载重感知 2-opt 的 $O(1)$ 精确增量评估（基本 2 & 提高 2）**
   - 翻转子段 $[l, r]$（$1 \le l < r \le N$）后，段前载重 $W_{l-1}$ 与段内总重 $S_w$、段后载重 $W_r = W_{l-1} + S_w$ 均不变。
   - 段内原边 $(v_k, v_{k+1})$（$l \le k < r$）的载重为 $W_k$；翻转后对应边 $(v_{k+1}, v_k)$ 的新载重恰为 $(2W_{l-1} + S_w) - W_k$。
   - 配合前缀距离数组 `prefDist[k]` 与前缀能耗数组 `prefED[k]`，任意候选翻转 $[l, r]$ 的新段内能耗为：
     $$(2W_{l-1} + S_w) \cdot (\text{prefDist}[r] - \text{prefDist}[l]) - (\text{prefED}[r] - \text{prefED}[l])$$
     再加上两条边界边即可在 **$O(1)$** 内完成精确评估，使单轮 2-opt 全扫描复杂度从 $O(N^3)$ 降至 **$O(N^2)$**；每次接受改进后再 $O(N)$ 刷新前缀数组，同时避免浮点误差累积。
   - 除 2-opt 外，在 SA 与 Memetic GA 中叠加 `Swap`、`Relocate`（单点前移/后移，适合把误放早的重物精准挪后）和 `Or-opt`（短段迁移）邻域算子。

3. **优先点约束统一建模（基本 3 & 提高 1/2）**
   - 将所有节点划分为优先集合 $P$ 与普通集合 $Q$（$P \cup Q = \{1 \dots N\}$，支持 UI 手动勾选或阈值 $w_i \ge w_0$ 筛选）。
   - 启发式算法在“$P$ 全部位于 $Q$ 之前”的可行域内运行：分段构造并联合优化衔接边（$P$ 的末点与 $Q$ 的起点），2-opt/Swap/Relocate 仅在段内执行，确保绝不越界。
   - 特别注意：若采用“分别对 $P$、$Q$ 求解再拼接”，务必在评价 $P$ 段时计入其终点到 $Q$ 段起点的衔接边，且在评价 $Q$ 段时计入初始已携带总重 $W_{\text{base}} + \sum_{i \in P} w_i$。

4. **实验验证矩阵（提高 3）**
   - **子实验 A（重物早取 vs 晚取）**：比较多种构造策略与最优解中“物品重量 $w_i$ 与拾取位次 $k$”的 Spearman 秩相关系数 $\rho$，并构造“重物紧邻原点 vs 重物远离原点”的对照实例，揭示“倾向晚取，但受绕路距离与自重比 $W_{\text{base}} / \sum w$ 共同制约”的临界规律。
   - **子实验 B（重物作为优先点的额外能耗）**：在 $N \in \{12, 16, 18\}$（可由状压 DP 求得全局精确解与约束精确解）及 $N \in \{50, 100, 200\}$（启发式/元启发式）上，扫描：
     - 优先点类型：最重 Top-$k$ vs 最轻 Bottom-$k$ vs 随机 $k$ 个；
     - 优先点占比：$10\%, 20\%, 30\%, 50\%$；
     - 重量分布偏度：均匀 $[1, 10]$、轻重两极分化（80% 轻 + 20% 重）、重尾分布；
     - 机器人自重比：$W_{\text{base}} / \sum w \in \{0.05, 0.2, 0.5, 1.0, 2.0\}$。
     统计相对额外能耗 $\Delta E\% = \frac{E_{\text{prio}} - E_{\text{free}}}{E_{\text{free}}} \times 100\%$（均值、标准差、中位数、最坏值）。
   - **子实验 C（算法横向与规模对比）**：
     - $N \le 10$：穷举 vs 剪枝回溯 vs 状压 DP vs 贪心 + 2opt vs SA vs GA（验证精确算法一致性与启发式误差率）；
     - $N \in \{12, 16, 18, 20\}$：状压 DP 耗时/内存曲线 vs 启发式/元启发式误差率；
     - $N \in \{50, 100, 200, 300, 500\}$：Greedy+2opt vs SA vs GA（能耗、耗时、对数间隔迭代收敛曲线）。

---

## 三、文件夹内独立环境方案（已定稿）

### 3.1 团队统一工具链基准

| 组件 | 基准配置 | 备注 |
| --- | --- | --- |
| 操作系统 | Windows | 4 位组员默认一致 |
| C++ 编译器 | `g++ 16.1.0`（`C:\msys64\ucrt64\bin\g++.exe`） | 支持 C++20/23 |
| 构建工具 | `cmake`、`ninja`、`mingw32-make`、`pkg-config` | 均为 MSYS2 `ucrt64` 环境 |
| 系统已备图形库 | **SFML 3.0.2**（位于 `C:\msys64\ucrt64`） | 含动态与静态库，本项目直接复用 |
| Python 与包管理 | `Python 3.14.5`、`uv` | 用于创建项目局部 `.venv` |
| 版本控制 | Git | 已在当前目录初始化仓库并配置 `.gitignore` |

### 3.2 双层项目级独立环境（不污染系统全局）

本项目采用 **C++ 核心 + Python 辅助分析** 的双层隔离策略：

1. **C++ 依赖与构建隔离（CMake + `third_party/` 或 `build/_deps/` + `dist/`）**
   - 所有该项目特定需要的轻量 C++ 第三方库（锁定版本）统一收敛在本目录的 `third_party/`（或通过 CMake `FetchContent` 下载缓存至 `build/_deps/`），不修改系统环境变量和全局目录。
   - **已锁定最小依赖清单**：
     - 窗口与绘图：**SFML 3.0.2**（复用本机 `C:\msys64\ucrt64` 已安装版本）；
     - 交互面板：**Dear ImGui**（`>= 1.91.1`）+ **ImGui-SFML**（`v3.0+`，官方支持 SFML 3）；
     - 单元测试：**`doctest`**（单头文件，自动验证能耗公式、DP 与穷举一致性、优先点合法性）；
     - 数据格式：**原生 CSV 读写模块**（零额外第三方解析库依赖）。
   - **可独立分发打包**：构建脚本将 `.exe`、必需的运行期 `.dll` 与开源中文字体文件一并复制到 `dist/`，确保任意同环境或无开发环境 Windows 机器拿到 `dist/` 即可直接运行。

2. **Python 辅助分析独立环境（`.venv/`）**
   - 仅用于提高要求 (3) 的统计分析、CSV 汇总与结题报告高清图表绘制（**不承担核心算法与题目要求的 C++ 界面**）。
   - 在本目录内通过 `uv venv .venv`（或 `python -m venv .venv`）创建完全独立的虚拟环境，仅安装以下库并用 `scripts/requirements.txt` 锁定版本：
     - `numpy`、`pandas`、`scipy`、`matplotlib`

---

## 四、C++ 图形界面（GUI）设计（已选定 SFML 3 + Dear ImGui）

选用 **SFML 3.0.2 + Dear ImGui（经 ImGui-SFML v3.0+ 集成）**：
- 复用本机已有 SFML 3.0.2，免去大型 IDE/框架安装；
- SFML 负责高性能二维画布绘制（点、有向路径、箭头、热力边、抓物动画），Dear ImGui 负责专业交互控制面板（参数输入、算法勾选、结果对比表、滚动数据视图）；
- 加载本地开源中文字体（置于 `assets/`），确保界面中文清晰无乱码。

### 界面功能模块

- **左/中主画布**：坐标网格、原点标记、节点圆（半径/颜色映射重量）、优先点星标/双环高亮、有向路径箭头、拾取序号标签、可选边能耗/载重热力着色、多算法路径叠显（虚线/实线区分）与**机器人抓物动画回放**（显示当前位置、已携带重量、累计能耗）。
- **右侧控制与结果面板**：
  - 点集输入：鼠标点取（左键加点/拖动、右键切换优先点/删除）、编辑 `W_base` 与单点重量、随机生成（分布与种子）、**CSV 导入/导出**；
  - 约束设置：无约束 / 手动优先点 / 重量阈值 $w_0$ 自动标记；
  - 算法选择与对比：一键勾选多个算法运行，表格实时对比总能耗、相对最优误差 `%`、耗时 `ms`、权重-次序相关系数 $\rho$；
  - 实验模式入口：导出收敛曲线 CSV、批量运行基准测试并保存结果。

---

## 五、统一 CSV 数据格式约定

所有输入测试用例统一使用 UTF-8 编码的 **CSV** 文件（零额外依赖）：

- 可选元信息注释行（以 `#` 开头）：用于记录机器人自重 `W_base`、随机种子、场景说明等；
- 表头与字段：`id,x,y,weight,priority`（其中 `priority` 为 `0` 或 `1`，表示是否手动标记为优先点）。

示例：

```csv
# W_base=10.0, seed=42, desc=small_demo
id,x,y,weight,priority
1,2.5,3.0,4.2,0
2,-1.0,4.5,8.0,1
3,5.0,-2.0,1.5,0
```

- 导入时若缺少 `# W_base=...` 注释行，则采用界面或命令行当前设置的 `W_base`；若同时启用了重量阈值 $w_0$，则最终优先点为 `priority == 1 || weight >= w0`（或由用户切换为“仅按阈值 / 仅按手动”）。
- 输入合法性校验：CSV 导入与 CLI `--w-base` 均严格拒绝负数或非有限值（`NaN`/`Inf`），CSV 还会拒绝重复的 `id` 并提示冲突行号；`--threshold` 也须为有限数值。
- 批量实验与收敛日志同样输出标准 CSV 至 `results/`，并在文件顶部以 `#` 注释行记录实际运行参数与随机种子（Python 中使用 `pandas.read_csv(..., comment='#')` 读取）。

### CLI 与 GUI 默认元启发式参数差异说明

收敛日志记录求解时的有效参数。可用 `--ga-ls-budget` 调整子代局部搜索轮数。详见[修改说明、验证命令与界面对比](docs/experiment_reproducibility.md)。

为兼顾交互响应速度与基准实验精度，GUI 默认采用较轻量的演示参数，而 CLI 默认采用更充分的搜索预算；两者均可在界面或命令行显式调整，且导出的收敛日志会写入实际参数与种子以确保复现：

| 参数 | CLI 默认值 | GUI 默认值 | 说明 |
| --- | :---: | :---: | --- |
| `SA` 迭代总数 (`iterations`) | `120000` | `80000` | GUI 降低迭代以保持点击即时反馈 |
| `SA` 重启次数 (`restarts`) | `3` | `3` | 两者一致 |
| `SA` / `GA` 随机种子 (`seed`) | `42` | `42` | 固定 `std::mt19937` 种子 |
| `GA` 种群规模 (`population_size`) | `64` | `48` | GUI 缩小种群加速演示 |
| `GA` 迭代代数 (`generations`) | `150` | `80` | GUI 减少代数加速演示 |
| `GA` 局部搜索预算 (`local_search_budget`) | `12` | `8` | 每次 Memetic 教育的轮数上限 |

---

## 六、推荐目录结构

```text
结构数据大作业/
├── 数据结构大作业_2026修订版.pdf   # 课程题目文档
├── README.md                        # 本方案文档
├── .gitignore                       # Git 忽略规则（已创建）
├── CMakeLists.txt                   # CMake 主构建配置
├── CMakePresets.json                # 统一编译预设（Debug / Release）
├── third_party/                     # 项目本地 C++ 依赖（Dear ImGui / ImGui-SFML / doctest）
├── assets/                          # 开源中文字体文件、图标
├── data/                            # 内置 CSV 测试用例与示例输入
│   ├── small_n10/
│   ├── medium_n20/
│   ├── large_n200_500/
│   └── priority_cases/
├── src/
│   ├── core/                        # 核心算法静态库（robot_core，零 GUI 依赖）
│   │   ├── problem.hpp/.cpp         # 数据结构、距离矩阵、能耗计算、CSV 读写
│   │   ├── exact_solver.hpp/.cpp    # 全排列、剪枝回溯
│   │   ├── bitmask_dp.hpp/.cpp      # 状压 DP（含优先点约束剪枝）
│   │   ├── heuristic.hpp/.cpp       # 多种贪心构造 + O(1) 增量 2-opt
│   │   ├── metaheuristic.hpp/.cpp   # 模拟退火 (SA)、遗传算法 (GA/Memetic)
│   │   └── benchmark.hpp/.cpp       # 批量受控实验与指标统计
│   ├── cli/                         # 命令行批处理程序（robot_cli，输出 CSV）
│   │   └── main.cpp
│   └── gui/                         # C++ 图形界面程序（robot_gui）
│       ├── main.cpp
│       ├── app.hpp/.cpp
│       └── renderer.hpp/.cpp
├── tests/                           # 单元测试（doctest，算法正确性对拍）
├── scripts/                         # Python 实验分析与绘图脚本
│   ├── requirements.txt             # Python 隔离环境依赖清单
│   └── plot_experiments.py
├── results/                         # 实验 CSV 与生成的高清图表
├── docs/                            # 结题报告素材、演示视频脚本、架构图
├── build/                           # 构建产物（Git 忽略）
├── dist/                            # 可独立分发的可执行文件 + DLL + 资源（Git 忽略）
└── .venv/                           # 项目独立 Python 虚拟环境（Git 忽略）
```

---

## 七、分阶段开发路线与 4 人小组分工

### 7.1 按依赖推进的开发阶段

1. **阶段 1：环境搭建与骨架打通** — 配置 CMake + `CMakePresets.json`、接入 `SFML 3.0.2` + `Dear ImGui` + `ImGui-SFML v3.0+` + `doctest`、创建 `.venv/` 并锁定 `scripts/requirements.txt`，跑通最小窗口、`robot_cli` 与测试框架。
2. **阶段 2：核心算法库 `robot_core` 与单元测试** — 完成数据模型、CSV 读写、精确算法（全排列/回溯）、状压 DP（含优先点约束剪枝）、贪心 + $O(1)$ 增量载重感知 2-opt，并在 $N \le 10$ 上全量交叉对拍验证。
3. **阶段 3：大规模元启发式（提高 2）** — 完成 SA 与 GA（Memetic GA+2opt，均支持优先点约束与收敛日志），压测 $N = 200 \sim 500$ 并与贪心 + 2-opt 对比。
4. **阶段 4：C++ 图形界面与交互完善** — 实现画布鼠标编辑、CSV 导入导出、优先点高亮、多算法叠显对比、机器人抓物动画回放与中文显示，完善 `dist/` 打包。
5. **阶段 5：受控实验与交付材料（提高 3）** — 批量运行实验矩阵并导出 CSV，用 `.venv` 绘制统计图表，整理结题报告、演示视频与 4 份个人小结。

### 7.2 4 人分工参考

- **成员 A（核心精确算法与理论分析）**：全排列/回溯、状压 DP（含约束剪枝）、单元测试对拍、复杂性分析与“重物早/晚拾取”理论推导。
- **成员 B（启发式与元启发式算法）**：贪心构造、$O(1)$ 增量 2-opt、SA、GA（Memetic）、优先点约束适配、大规模性能调优。
- **成员 C（C++ GUI 与交互演示）**：SFML 3 + Dear ImGui 框架、画布交互、多算法可视化对比、机器人动画回放、打包分发与演示视频录制。
- **成员 D（工程集成、实验脚本与报告）**：CMake/环境配置、CSV 测试用例设计、CLI 批跑与 Python 绘图分析、结题报告汇总与一致性校对。

### 7.3 Git 协作约定（仓库已初始化）

- 仓库已在项目根目录执行 `git init` 并创建 `.gitignore`（忽略 `build/`、`dist/`、`.venv/` 等生成物）。
- 建议分支策略：`main` 保留可编译通过的稳定版本，日常开发按模块切分功能分支（如 `feat/core-dp`、`feat/metaheuristic`、`feat/gui`、`feat/experiments`），通过合并请求/代码评审合入 `main`。

---

## 八、已确认决策记录

| 决策项 | 已确认选择 |
| --- | --- |
| 独立环境方案 | C++ 局部依赖（`third_party/` 或 `build/_deps/` + `dist/` 打包）+ Python `.venv/`（仅用于提高 3 数据分析绘图） |
| GUI 图形库 | **SFML 3.0.2 + Dear ImGui**（经 **ImGui-SFML v3.0+** 集成） |
| 提高 (2) 对比范围 | **SA + GA（Memetic GA+2opt）vs 贪心 + 2-opt**，规模 **$N = 200 \sim 500$** |
| 数据文件格式 | **CSV**（支持 `# W_base=...` 注释元信息与 `id,x,y,weight,priority`） |
| 优先点指定方式 | 同时支持 **手动勾选/编号指定** 与 **重量阈值 $w_i \ge w_0$ 自动标记** |
| 团队环境与 Git | 默认 4 位组员配置一致；**已初始化 Git 仓库与 `.gitignore`** |
| 进度约束 | 不设时间/截止日期排期，按依赖阶段稳步推进 |

---

## 九、常用构建、测试与运行命令（阶段 1 已验证）

### C++ 构建、测试与独立打包

```powershell
# 1. 配置 Release（可选 debug）
cmake --preset release

# 2. 编译全部目标（robot_core / robot_cli / robot_gui / robot_tests）
cmake --build --preset release

# 3. 运行 doctest 单元测试
ctest --preset release

# 4. 打包独立分发目录 dist/（自动复制可执行文件、DLL、data/、assets/）
cmake --build --preset release --target package_dist

# 5. 运行示例
.\dist\robot_cli.exe --input .\dist\data\small_n10\sample_demo.csv
.\dist\robot_gui.exe --input .\dist\data\small_n10\sample_demo.csv
```

> 另支持无阻塞自检参数：`.\dist\robot_gui.exe --smoke-frames 5`（渲染 5 帧后自动退出）。

### Python 独立环境（`.venv/`）

```powershell
# 首次拉取仓库后重建隔离环境
uv venv .venv
uv pip install --python .venv\Scripts\python.exe -r scripts/requirements.txt

# 验证环境
.venv\Scripts\python.exe scripts/check_env.py

# 一键运行阶段 5 全部受控实验并生成 5 张 300 DPI 图表
.\dist\robot_cli.exe --run-experiments results
.venv\Scripts\python.exe scripts/plot_experiments.py
```

完整实验报告与高清图表索引见 [docs/stage5_experiment_report.md](docs/stage5_experiment_report.md)。

### 已锁定 `third_party/` 版本

- `Dear ImGui v1.91.9b`（满足 `ImGui-SFML v3.0` 的 `>= 1.91.1, < 1.92.0` 约束）
- `ImGui-SFML v3.0`（官方支持 `SFML >= 3.0.0`）
- `doctest v2.5.3`
