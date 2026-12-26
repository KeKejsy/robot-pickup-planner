# 实验复现与界面改动说明

本次修改基于 `aa83b12`，主要解决实验记录和实际运行参数不一致的问题。原有能耗公式、优先点规则和默认搜索预算保持不变。

## 实验数据

- [实验 A1](stage5_experiment_report.md) 使用 3 种重量分布、2 档自重比、每组 15 个实例，共 **90 个实例**。每例运行 9 种算法，得到 810 条记录。原报告误写为 150 个实例。
- [16 点优先样例](../data/priority_cases/heavy_priority_n16_seed562.csv) 的实例种子为 **562**。实验 B 在基础种子 42 上加上偏态分布偏移 500 和自重比偏移 20。生成器现在用实际种子生成文件名和描述。原来引用 `heavy_priority_n16_seed42.csv` 的命令需要改用 `heavy_priority_n16_seed562.csv`。坐标、重量、优先点和自重均未改动。
- 实验 C1 的 `seed` 列记录求解器种子。复现随机点集时，使用 `seed + 10 × N` 作为实例种子。单次运行时间会随机器负载变化。

## 收敛日志

CLI 与 GUI 使用[同一份 CSV 导出代码](../src/core/convergence.cpp)。前三行以 `#` 开头，分别记录输入与约束、SA 参数、GA 参数。后续五列数据的顺序不变。

| 设置 | 执行和记录的规则 |
| --- | --- |
| SA 总迭代数 | 最少 1 次 |
| SA 重启次数 | 最少 1 次，最多等于总迭代数，避免超出预算 |
| GA 种群和代数 | 种群至少 8 个个体，至少 1 代 |
| GA 局部搜索 | `ga_ls=0` 表示未启用。新增 `--ga-ls-budget` 和 GUI「GA 局部搜索轮数」，控制每次对子代进行局部搜索的轮数上限，最小为 0。末尾的独立优化仍由 Memetic 模式控制。 |

GUI 在点击「运行所选算法」时保存参数。运行后只修改种子或搜索预算，再导出日志，文件仍记录上一次求解的配置。要采用新配置，请重新运行。修改点集、自重、约束模式或阈值会清空旧结果，防止把旧路径当作新场景的最优解。

修改路径输入框不会改变已加载的数据来源。随机生成的场景会记录生成种子和分布参数。手动编辑后的场景标为 `<unsaved>`。需要完整复现手工点集时，请先保存场景 CSV，再求解并导出日志。

## 密集点显示

不超过 40 个物品时，画布按相邻点的屏幕距离限制圆点半径。圆心和路线坐标保持不变。徽章放不下且标签已开启时，拾取序号显示在标签末尾的方括号内。完全同坐标的点仍会重合。

同一 10 点样例中，观察画布右上方编号 8 和 10 的物品。它们在路径中的拾取序号分别为 8 和 9。

| 修改前 | 修改后 |
| --- | --- |
| ![相邻点的序号互相遮挡](../results/issue1_gui_check.png) | ![两点的拾取序号均可见](../results/gui_marker_spacing.png) |

## 验证方法

在仓库根目录使用 Release 构建。以下命令验证求解器、命令行导出、参数下限和密集点显示。

```powershell
cmake --preset release
cmake --build --preset release
ctest --preset release -V
.\build\release\robot_cli.exe -s ga_plain --seed 17 --ga-pop 1 --ga-gens 1 --ga-ls-budget 0 --export-convergence build/check/ga.csv
Get-Content build/check/ga.csv -TotalCount 4
.\build\release\robot_gui.exe --input data/small_n10/random_n10_seed42.csv --auto-solve --tab 2 --anim 0.45
```

新版 CLI 会拒绝非正代数和负局部搜索预算。种群大小为 1 时，求解器仍使用 8 个个体。预期文件第三行包含 `ga_seed=17, ga_pop=8, ga_gens=1, ga_ls=0, ga_ls_budget=0`。

前一版（28435d4）在 Windows UCRT64、GCC 15.2、SFML 3.0.2 下完成验证。20 个 doctest 用例和 CLI 导出集成测试通过。独立检查了 26 组场景的 322 条路径。重新运行第五阶段实验后，5 份 CSV 共 4,000 条记录，除 `elapsed_ms` 外各列与基线相同。

新版的校验规则、收敛图和独立实验命令见 [A、C 类修改与实验记录](planner_v2.md)。
