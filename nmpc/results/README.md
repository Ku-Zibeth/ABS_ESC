# NMPC 实验结果索引

本目录收录 MATLAB 7DoF 仿真、CarSim 联合仿真和 MLP 闭环验证结果。索引以本机完整结果目录为准。Git 仅收录部分汇总，原始时序和模型权重可在本机结果目录打开。

## 快速检索

| 想查什么 | 建议先打开 |
| --- | --- |
| 50 km/h 专家策略的停车距离、横向误差与矩形车身净余量 | [81 组性能图](carsim_mu_grid_v50_expert/eclassExpertPerformance.png) · [原始汇总 CSV](carsim_mu_grid_v50_expert/eclassMuGridSummary.csv) |
| 原策略在哪些附着组合失效，改动是否有效 | [原始网格诊断图](carsim_mu_grid_v50/eclassMuGridDiagnosis.png) · [五个代表工况对比](carsim_mu_grid_v50_followup/eclassCorridorExperiments.csv) |
| MLP 模仿精度和闭环通过率 | [V1 离线误差](carsim_mlp_v50/eclassMlpOfflineMetrics.csv) · [V1 闭环](carsim_mlp_v50/eclassMlpClosedLoop.csv) · [V2 与 NMPC 接管对照](carsim_mlp_v50_dagger/eclassMlpDaggerClosedLoop.csv) |
| 60 / 70 km/h 下专家策略在哪些工况能完成 | [高速试跑汇总](carsim_nmpc_speed_pilot/eclassSpeedPilotSummary.csv) · [70 km/h 失效工况复验](carsim_nmpc_speed_pilot/eclassSpeedPilotAblation.csv) |
| 轮速预测、后轮转向或走廊约束的开发记录 | [CarSim 基线与专项对比](#carsim-基线与专项对比) |

## 50 km/h 网格、专家数据与高速试跑

50 km/h 全网格采用 150 m 半径弯道，左、右附着系数各从 0.20 到 1.00，每 0.10 取一点，共 81 个工况。

| 结果目录 | 实验内容与读数 | 入口 |
| --- | --- | --- |
| [carsim_mu_grid_v50](carsim_mu_grid_v50/) | 原始网格。采用预测净余量触发的走廊控制版本。68/81 有效停车，13 组判为越界。用于追溯最初的失效分布。 | [汇总](carsim_mu_grid_v50/eclassMuGridSummary.csv) · [网格图](carsim_mu_grid_v50/eclassMuGridMaps.png) · [诊断图](carsim_mu_grid_v50/eclassMuGridDiagnosis.png) |
| [carsim_mu_grid_v50_followup](carsim_mu_grid_v50_followup/) | 选择 `(μL, μR)` 为 `(0.20, 0.20)`、`(0.40, 0.30)`、`(0.60, 0.60)`、`(0.90, 0.40)`、`(1.00, 0.20)` 的五个代表工况。比较原始触发策略、常开走廊约束、触发后修正、加入反馈和预估低速接管的版本。 | [策略对比表](carsim_mu_grid_v50_followup/eclassCorridorExperiments.csv) · [图](carsim_mu_grid_v50_followup/eclassCorridorExperiments.png) |
| [carsim_mu_grid_v50_expert](carsim_mu_grid_v50_expert/) | 用 `NMPC_wheel_corridor_triggered_repair_feedback_handover` 复扫 81 组，其中五组沿用代表工况复验。性能图按矩形车身净余量复核为 **81/81**，原始 CSV 用近似几何判定为 **80/81**。最小矩形净余量约 5.7 mm，出现在 `(0.60, 0.20)`。该网格提供 MLP 的 50 km/h 专家数据。 | [原始汇总](carsim_mu_grid_v50_expert/eclassMuGridSummary.csv) · [性能图](carsim_mu_grid_v50_expert/eclassExpertPerformance.png) · [复用工况](carsim_mu_grid_v50_expert/reusedCases.json) |
| [carsim_mlp_v50](carsim_mlp_v50/) | 第一版专家模仿模型，结构为 `17 → 64 → 64 → 5`。按完整工况划分 57 组训练、12 组验证、12 组测试。验证集和测试集的纯 MLP 闭环各有 10/12 组有效停车。 | [工况划分](carsim_mlp_v50/eclassMlpCases.csv) · [训练数据](carsim_mlp_v50/eclassMlpDataset.mat) · [离线误差](carsim_mlp_v50/eclassMlpOfflineMetrics.csv) · [闭环结果](carsim_mlp_v50/eclassMlpClosedLoop.csv) · [V1 权重](carsim_mlp_v50/eclassMlpModel.mat) |
| [carsim_mlp_v50_dagger](carsim_mlp_v50_dagger/) | 第 2 版在 30 个网格外工况采集 MLP 访问过的状态并补充 NMPC 标签。统一的 32 组闭环对照中，纯 V1 为 23/32，纯 V2 为 23/32，V1 加预测越界时 NMPC 接管为 31/32。该目录保存 V2 权重，接管方案使用 `carsim_mlp_v50` 里的 V1 权重。 | [工况计划](carsim_mlp_v50_dagger/eclassMlpDaggerPlan.csv) · [闭环对照](carsim_mlp_v50_dagger/eclassMlpDaggerClosedLoop.csv) · [净余量图](carsim_mlp_v50_dagger/eclassMlpDaggerClearance.png) · [V2 权重](carsim_mlp_v50_dagger/eclassMlpModel.mat) |
| [carsim_nmpc_speed_pilot](carsim_nmpc_speed_pilot/) | 沿用 50 km/h 专家策略，选同一组 8 个附着组合分别在 60 和 70 km/h 试跑。60 km/h 为 8/8，70 km/h 为 5/8。70 km/h 下 `(0.20, 0.20)` 未通过制动前入弯检查，`(1.00, 0.20)` 和 `(0.90, 0.40)` 在制动段越界。 | [计划](carsim_nmpc_speed_pilot/eclassSpeedPilotPlan.csv) · [汇总](carsim_nmpc_speed_pilot/eclassSpeedPilotSummary.csv) · [两组越界的常开约束复验](carsim_nmpc_speed_pilot/eclassSpeedPilotAblation.csv) |

DAgger 子目录可按用途打开。

| 子目录 | 保存内容 |
| --- | --- |
| [collection](carsim_mlp_v50_dagger/collection/) | 30 个网格外采集工况的 MLP 轨迹和 NMPC 专家标签。数据合并结果见 [eclassMlpDataset.mat](carsim_mlp_v50_dagger/eclassMlpDataset.mat)。 |
| [guarded_baseline](carsim_mlp_v50_dagger/guarded_baseline/) | 32 个 V1 加 NMPC 接管的闭环对照。 |
| [independent_baseline](carsim_mlp_v50_dagger/independent_baseline/) | 8 个额外独立测试工况的纯 V1 闭环结果。 |
| [residual_diagnostic](carsim_mlp_v50_dagger/residual_diagnostic/) | 针对接管方案唯一失败工况 `(0.35, 0.22)` 的两次 NMPC 起始接管诊断。 |

## CarSim 基线与专项对比

| 结果目录 | 实验内容 | 入口 |
| --- | --- | --- |
| [carsim_validation](carsim_validation/) | CarSim 早期基线，覆盖均匀高附着、均匀低附着、近均匀左右侧偏差、强分离及其反向。按工况比较 ABS、ABS+DYC、NMPC 和部分 3 km/h 接管对照。常用起始车速为 60 km/h，`uniform_low_020` 为 50 km/h。 | [基线汇总](carsim_validation/eclassCarSimSummary.mat) · [基线图](carsim_validation/eclassCarSimComparison.png) · [近均匀对比](carsim_validation/eclassNearUniformSummary.mat) · [路面敏感性](carsim_validation/eclassRoadSensitivitySummary.mat) |
| [carsim_p0](carsim_p0/) | 60 km/h 的 `uniform_high` 和 `near_uniform_right_low`。对比四轮转向 NMPC 与固定后轮转角的 `NMPC_2WS`，检查执行量、滑移率和一步预测误差。 | [P0 汇总](carsim_p0/eclassP0Summary.mat) |
| [carsim_p1](carsim_p1/) | 沿用 P0 的两个工况，比较基线 3 子步与 12、24 子步的轮速积分，包含轮速一步预测的离线回放。 | [P1 汇总与回放](carsim_p1/eclassP1Summary.mat) |
| [carsim_p1_refined](carsim_p1_refined/) | 加入 `NMPC_wheel` 轮速预测修正，再比较低速 ABS+DYC 接管预估及预留量。包含均匀高附着、右侧略低、反向强分离和 50 km/h 的均匀低附着。 | [预测修正汇总](carsim_p1_refined/eclassRefinedPredictionSummary.mat) |
| [carsim_p2](carsim_p2/) | 在正反向强分离和均匀低附着上测试常开软走廊约束 `NMPC_wheel_corridor`，并在反向强分离上检查预留量。 | [常开约束汇总](carsim_p2/eclassCorridorSummary.mat) |
| [carsim_p2_triggered](carsim_p2_triggered/) | 在 P2 的三个工况上测试预测净余量低于 0.08 m 时触发并保持走廊约束。汇总包含触发时刻、松弛量和触发前指令。 | [触发式约束汇总](carsim_p2_triggered/eclassTriggeredCorridorSummary.mat) |

## MATLAB 7DoF 实验

| 文件或目录 | 实验内容 | 入口 |
| --- | --- | --- |
| 根目录 `eclassSplitMuResults.mat` 和 `eclassSplitMuComparison.png` | 标准分离路面基线，起始车速 60 km/h，`(μL, μR) = (0.25, 0.85)`，比较 ABS、ABS+DYC、NMPC。 | [原始数据](eclassSplitMuResults.mat) · [对比图](eclassSplitMuComparison.png) |
| [fixed_rear](fixed_rear/) | 与根目录同一工况，固定后轮转向，保存 `NMPC 2WS` 的结果。 | [原始数据](fixed_rear/eclassSplitMuResults.mat) · [对比图](fixed_rear/eclassSplitMuComparison.png) |
| [validation](validation/) | 早期敏感性验证。包含 50 和 70 km/h、强分离、左右附着交换及均匀高附着，60 km/h 名义工况引用根目录基线。 | [汇总数据](validation/eclassValidationSummary.mat) · [对比图](validation/eclassValidationComparison.png) |
| [validation_low_speed](validation_low_speed/) | NMPC 低速交接设为 12 km/h 后复跑敏感性矩阵，另存 `nominal_60`。该目录和 `validation` 的 70 km/h 子目录均为 MATLAB 7DoF 结果，CarSim 的 70 km/h 对照见 [高速试跑](carsim_nmpc_speed_pilot/)。 | [汇总数据](validation_low_speed/eclassValidationSummary.mat) · [对比图](validation_low_speed/eclassValidationComparison.png) |

## 定位单次结果与读数

- **工况名** `muL_090_muR_040_v_070` 对应左侧附着 0.90、右侧附着 0.40、名义起始车速 70 km/h。早期目录使用 `strong_split`（左低右高）、`strong_split_reversed`（左高右低）、`near_uniform_right_low`（右略低于左）等工况名。
- **原始时序** CarSim 单次试验在工况目录下按控制器分组，入口为 `eclassCarSimResult.mat`。MATLAB 中可用 `S = load('eclassCarSimResult.mat')` 读取。`S.result.summary` 是单次汇总，`S.result.run` 保存时间、车辆状态、信号和指令。MATLAB 7DoF 的 `eclassSplitMuResults.mat` 用 `result.runs` 保存各控制器时序。
- **停车与越界** 网格和试跑汇总看 `Status`，MLP 闭环汇总看 `Outcome`。`ValidStop` 表示有效停车，`CorridorExit` 表示越界，`InvalidPreBrake` 表示制动开始前的入弯检查未通过。有效停车可比较 `StopDistance_m` 或汇总提供的 `ComparableDistance_m`。越界时可看 `FirstExitDistance_m`，`RawDistance_m` 可能包含越界后的行驶距离。
- **轨迹与车身余量** 对照横向跟踪误差、最大横向偏差和车身净余量。`MinRectClearance_m` 按矩形车身计算，正值表示有净余量，负值表示越界。旧汇总中的 `MinBodyClearance_m` 用近似车身几何，临界工况应注明所用字段。离线 MLP 误差衡量控制量与专家的差异，闭环停车、轨迹和越界情况可在闭环汇总中查看。
- **缺少 MAT 时** 先查工况日志或目录下的 `logs/`、`*Runner.stderr.log`。全网格批次可查 `gridProgress.json`，高速试跑计划可查 `eclassSpeedPilotPlan.csv`。
