# NMPC 实验结果索引

本目录收录 MATLAB 7DoF 仿真、CarSim 联合仿真和 MLP 闭环验证结果。索引以本机完整结果目录为准。Git 仅收录部分汇总，原始时序和模型权重可在本机结果目录打开。

## 快速检索

| 想查什么 | 建议先打开 |
| --- | --- |
| 50 km/h 专家策略的停车距离、横向误差与矩形车身净余量 | [81 组性能图](carsim_mu_grid_v50_expert/eclassExpertPerformance.png) · [原始汇总 CSV](carsim_mu_grid_v50_expert/eclassMuGridSummary.csv) |
| 原策略在哪些附着组合失效，改动是否有效 | [原始网格诊断图](carsim_mu_grid_v50/eclassMuGridDiagnosis.png) · [五个代表工况对比](carsim_mu_grid_v50_followup/eclassCorridorExperiments.csv) |
| MLP 模仿精度和闭环通过率 | [V1 离线误差](carsim_mlp_v50/eclassMlpOfflineMetrics.csv) · [V1 闭环](carsim_mlp_v50/eclassMlpClosedLoop.csv) · [V2 与 NMPC 接管对照](carsim_mlp_v50_dagger/eclassMlpDaggerClosedLoop.csv) |
| DAgger 是否存在左右附着方向的性能迁移 | [S0–S3 分组结果](carsim_mlp_v50_dagger_ablation/eclassMlpAblationGroups.csv) · [逐工况净余量对照](carsim_mlp_v50_dagger_ablation/eclassMlpAblationClearance.png) |
| S3 两个越界工况的原因 | [时序对照](carsim_mlp_v50_dagger_ablation/s3_failure_diagnostic/s3FailureTraces.png) · [关键时刻](carsim_mlp_v50_dagger_ablation/s3_failure_diagnostic/events.csv) · [输出通道对照](carsim_mlp_v50_dagger_ablation/s3_failure_diagnostic/channel_ablation/channelSwap.csv) |
| 60 / 70 km/h 下专家策略在哪些工况能完成 | [高速试跑汇总](carsim_nmpc_speed_pilot/eclassSpeedPilotSummary.csv) · [70 km/h 失效工况复验](carsim_nmpc_speed_pilot/eclassSpeedPilotAblation.csv) |
| 60 / 70 km/h 的全程 NMPC 网格 | [60 km/h 入弯筛查](carsim_mu_grid_v60_v70_full_speed/eclassEntryFeasibility_060.csv) · [70 km/h 入弯筛查](carsim_mu_grid_v60_v70_full_speed/eclassEntryFeasibility_070.csv) · [60 km/h 汇总](carsim_mu_grid_v60_v70_full_speed/v060/eclassMuGridSummary.csv) · [70 km/h 汇总](carsim_mu_grid_v60_v70_full_speed/v070/eclassMuGridSummary.csv) |
| 60 / 70 km/h 的自适应制动横摆限幅网格 | [60 km/h 汇总](carsim_mu_grid_v60_v70_yaw_adaptive/v060/eclassMuGridSummary.csv) · [70 km/h 汇总](carsim_mu_grid_v60_v70_yaw_adaptive/v070/eclassMuGridSummary.csv) · [通过率对比](carsim_mu_grid_v60_v70_yaw_adaptive/eclassAdaptiveMuGridPassRates.csv) · [逐工况配对](carsim_mu_grid_v60_v70_yaw_adaptive/eclassAdaptiveMuGridComparison.csv) |
| 50 km/h 的自适应制动横摆限幅网格 | [81 工况汇总](carsim_mu_grid_v50_yaw_adaptive/eclassMuGridSummary.csv) · [网格图](carsim_mu_grid_v50_yaw_adaptive/eclassMuGridMaps.png) · [通过率对比](carsim_mu_grid_v50_yaw_adaptive/eclassAdaptiveMuGridPassRates.csv) · [逐工况配对](carsim_mu_grid_v50_yaw_adaptive/eclassAdaptiveMuGridComparison.csv) |
| 全程 NMPC 与 12 km/h 交接的差别 | [全程 NMPC 试跑汇总](carsim_nmpc_full_speed_pilot/eclassFullSpeedPilotSummary.csv) · [早期尾段状态回放](carsim_nmpc_full_speed_pilot/eclassLegacyLowSpeedReplay.csv) |
| 全程 NMPC 的滑移、停车距离与车身净余量如何取舍 | [走廊预留及滑移保护消融](carsim_nmpc_full_speed_low_speed/eclassFullSpeedLowSpeedSummary.csv) · [按附着调阈值的对照](carsim_nmpc_full_speed_low_speed/eclassGripScaledGuardComparison.csv) · [50 ms 同状态滑移回放](carsim_nmpc_full_speed_low_speed/eclassFullSpeedWheelStepReplay.csv) |
| 只降低全程 NMPC 的滑移软惩罚有什么影响 | [配对消融](carsim_nmpc_full_speed_slip_cost/eclassSlipCostPaired.csv) · [分车轮、分速度段滑移](carsim_nmpc_full_speed_slip_cost/eclassSlipCostWheels.csv) · [相邻附着组合验证](carsim_nmpc_full_speed_slip_cost_neighbors/eclassSlipCostPaired.csv) |
| 全程 NMPC 的双初值能否改善闭环制动 | [相同状态的求解回放](carsim_nmpc_full_speed_dual_start/eclassDualStartReplay.csv) · [闭环配对结果](carsim_nmpc_full_speed_dual_start/eclassDualStartPaired.csv) |
| 60 / 70 km/h 下如何改善制动段越界 | [走廊恢复配对](carsim_nmpc_corridor_recovery/eclassCorridorRecoveryPaired.csv) · [固定制动横摆限制配对](carsim_nmpc_corridor_recovery/eclassBrakeYawBalancePaired.csv) · [自适应限幅配对](carsim_nmpc_corridor_recovery/eclassBrakeYawAdaptivePaired.csv) |
| 50 km/h 的全程 NMPC 网格 | [81 工况汇总](carsim_mu_grid_v50_full_speed/eclassMuGridSummary.csv) · [网格图](carsim_mu_grid_v50_full_speed/eclassMuGridMaps.png) |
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
| [carsim_mlp_v50_dagger_ablation](carsim_mlp_v50_dagger_ablation/) | 同一批 32 个 50 km/h 工况中，S0（V1）和 S1（V2）均为 23/32，S2（原标签分层采样）为 26/32，S3（无 NMPC 风险接管地采集，沿用 S2 采样配额）为 30/32。S3 在 11 个右侧低附着工况上均通过，仍有两个左侧低附着工况越界。闭环评价沿用 12 km/h 的 ABS+DYC 低速交接。 | [逐工况闭环](carsim_mlp_v50_dagger_ablation/eclassMlpAblationClosedLoop.csv) · [分组](carsim_mlp_v50_dagger_ablation/eclassMlpAblationGroups.csv) · [配对变化](carsim_mlp_v50_dagger_ablation/eclassMlpAblationPaired.csv) |
| [carsim_nmpc_speed_pilot](carsim_nmpc_speed_pilot/) | 沿用 50 km/h 专家策略，选同一组 8 个附着组合分别在 60 和 70 km/h 试跑。60 km/h 为 8/8，70 km/h 为 5/8。70 km/h 下 `(0.20, 0.20)` 未通过制动前入弯检查，`(1.00, 0.20)` 和 `(0.90, 0.40)` 在制动段越界。 | [计划](carsim_nmpc_speed_pilot/eclassSpeedPilotPlan.csv) · [汇总](carsim_nmpc_speed_pilot/eclassSpeedPilotSummary.csv) · [两组越界的常开约束复验](carsim_nmpc_speed_pilot/eclassSpeedPilotAblation.csv) |
| [carsim_nmpc_full_speed_pilot](carsim_nmpc_full_speed_pilot/) | 50 km/h、150 m 左弯，选择均匀低附着、均匀高附着和两种强对开。沿用轮速修正与走廊策略，NMPC 每 50 ms 求解至 1 km/h 停车判定。4/4 有效停车，对照 12 km/h 交接缩短 0.60–1.29 m。两组在 12 km/h 以下的车轮滑移率峰值超过 0.40。 | [停车、净余量和低速指标](carsim_nmpc_full_speed_pilot/eclassFullSpeedPilotSummary.csv) · [轨迹对照](carsim_nmpc_full_speed_pilot/eclassFullSpeedPilot.png) |
| [carsim_nmpc_full_speed_low_speed](carsim_nmpc_full_speed_low_speed/) | 全程 NMPC 的配对消融，覆盖低速预测子步数、随轮速及路面附着调节的防抱死保护、固定与动态走廊预留量。预测与执行共用滑移保护判据。 | [工况汇总](carsim_nmpc_full_speed_low_speed/eclassFullSpeedLowSpeedSummary.csv) · [滑移、净余量和制动扭矩图](carsim_nmpc_full_speed_low_speed/eclassFullSpeedLowSpeed.png) |
| [carsim_mu_grid_v50_full_speed](carsim_mu_grid_v50_full_speed/) | 50 km/h、150 m 左弯复扫左右附着系数 0.20–1.00 的 81 个组合。采用全程 NMPC、7.5 cm 预测走廊预留，并在车轮纵向速度 34 km/h 开始平滑降低滑移保护阈值。78 组有效停车，3 组越界。 | [汇总](carsim_mu_grid_v50_full_speed/eclassMuGridSummary.csv) · [网格图](carsim_mu_grid_v50_full_speed/eclassMuGridMaps.png) · [工况日志](carsim_mu_grid_v50_full_speed/logs/) |
| [carsim_nmpc_full_speed_refinement](carsim_nmpc_full_speed_refinement/) | 对上轮三个越界工况回退滑移保护渐变起点至车轮纵向速度 12 km/h，继续由 NMPC 控制至停车判定。保留 7.5 cm 预留可恢复其中两组。`(0.40, 0.20)` 用 5 cm 预留时有效停车，最小净余量 3.44 mm。 | [配对结果与诊断指标](carsim_nmpc_full_speed_refinement/eclassFullSpeedRefinement.csv) |
| [carsim_nmpc_full_speed_rect_rise](carsim_nmpc_full_speed_rect_rise/) | 全程 NMPC 的 10 工况验证，包含原先 3 个越界工况和从其余 78 个工况中事先选定的 7 组。预测、触发与停车判定统一采用圆弯矩形车身几何。每轮纵向速度从 8 降至 3 km/h 时，制动扭矩上升速率平滑降至额定值的 35%。走廊预留为 5 cm，滑移保护渐变起点为 12 km/h。9/10 有效停车，7 个抽检工况均有效停车。 | [验证工况](carsim_nmpc_full_speed_rect_rise/eclassFullSpeedValidationPlan.csv) · [三策略配对汇总](carsim_nmpc_full_speed_rect_rise/eclassFullSpeedValidation.csv) · [工况日志](carsim_nmpc_full_speed_rect_rise/logs/) |

固定 0.34 的低速阈值在均匀高附着工况将 12 km/h 以下的峰值滑移率从 0.479 降至 0.231，在均匀低附着工况将停车距离从 54.65 m 拉长到 60.98 m。按附着调节的版本取左右较大的附着系数，在 0.20 与 0.80 之间把低速阈值下限从 0.40 线性过渡到 0.34。车轮纵向速度从 12 降到 6 km/h 时，实际保护阈值逐渐过渡至这个下限。工况对照表的 `Evidence` 记录了直接复跑或按等效阈值复用轨迹。复现入口为 `Run-EclassFullSpeedAblation.ps1` 的 `-ScaleGuardWithGrip` 参数和 `summarizeEclassFullSpeedAblation`。

按附着调节的候选在 6 个 50 km/h 工况中均有效停车，其中 4 个复用等效配置，另 2 个直接配对复跑。`(0.60, 0.20)` 的初版全程策略最小净余量为 −2.11 mm，调整阈值后为 +0.43 mm。该工况另将预测走廊预留量从 0.05 m 增到 0.10 m，实测最小净余量提高至 5.36 cm，停车距离由 36.04 m 增到 40.81 m。汇总中以 `Guard340_Grip_Reserve100` 标记这一对照。

`(0.60, 0.20)` 在 50 km/h、150 m 左弯的走廊消融中，固定 6.5 cm 预留在 8.79 km/h 越界。固定 7.5 cm 预留在 37.71 m 停车，净余量为 2.37 cm，12 km/h 以下无滑移率超过 0.40 的样本，但约 24–27 km/h 曾超限 0.19 s。固定 8.5 cm 预留的停车距离、净余量及峰值滑移均逊于 7.5 cm。`Guard340_Grip_Risk100_c220_080` 随实测净余量从 22 cm 降至 8 cm，把预测预留量从 5 cm 增至 10 cm，在 40.52 m 停车，最小净余量 4.23 cm，整段峰值滑移率为 0.397。固定预留用 `Run-EclassFullSpeedAblation.ps1` 的 `-CorridorReserves_m` 参数复现，动态预留用 `runEclassCarSim` 的 `CorridorReserveRiskCap_m` 和 `CorridorReserveRiskBand_m` 参数复现。

`Guard340_Grip_GuardStart34_Reserve075` 在这个工况固定 7.5 cm 预留，并把滑移保护阈值的渐变起点从车轮纵向速度 12 km/h 提前至 34 km/h。停车距离为 36.44 m，最小净余量 1.34 cm，横向误差 RMSE 为 0.616 m，全程峰值滑移率为 0.359，无超过 0.40 的样本。提前阈值改变了 NMPC 预测中的滑移保护，实测轨迹上执行端的保护触发时间从 0.19 s 降到零。使用 `runEclassCarSim`，将走廊预留设为 `0.075`，并指定 `LowSpeedGuardSlip=0.34`、`ScaleGuardWithGrip=true` 和 `LowSpeedGuardStart_kmh=34` 可复现。两种走廊判定在这条轨迹上存在差异，原始 CarSim 汇总的 `CorridorOver_m` 按道路切线方向的近似投影记录越界 2.16 mm，消融汇总按圆弯边界与矩形车身计算净余量和有效停车距离。

全程复扫入口为 `Run-EclassMuGrid.ps1 -Experiment full_speed`。任务按可用内存选取最多 4 个单计算线程的 MATLAB 进程，可用 `-MaxWorkers` 指定并发数。进度文件的 `completed` 统计已写出仿真结果的工况，有效停车数以汇总表 `Status` 为准。汇总按圆弯矩形车身几何判定越界，另记录旧判据的 `ProjectedCorridorOver_m`。

60 和 70 km/h 的全程网格沿用上述 50 km/h 全程网格的控制器配置，制动阶段每 50 ms 求解至 1 km/h。先用 `screenEclassHighSpeedMuGrid(speed_kmh)` 检查平路 150 m 弯道的稳态横向力需求和 CarSim 的原有制动前入弯条件。轮胎力上界来自 `EclassTireSweep.csv` 中每种附着下的最大合力与法向载荷之比。弯外侧承载至少一半，用该条件计算两侧合力的上界，载荷转移近似值单列。60 km/h 有 81 个组合入选，70 km/h 有 79 个组合入选，`(0.20, 0.20)` 和 `(0.30, 0.20)` 被标记为 `LateralForceLimit`。随后用 `Run-EclassMuGrid.ps1 -Experiment full_speed -Speed_kmh 60` 或 `-Speed_kmh 70` 启动对应网格。各速度目录在结束后分别生成 `eclassMuGridSummary.csv` 和网格图，并把入口筛除、入弯后的越界和未停车分开统计。

10 工况验证使用 `Run-EclassFullSpeedAblation.ps1` 的 `-ExactCorridorGeometry` 和 `-LowSpeedBrakeRiseScale 0.35` 参数，另设 `-Substeps 0 -GuardSlipLimits 0.34 -ScaleGuardWithGrip`。`-Cases` 读取验证计划的 `Case` 列，汇总入口为 `summarizeEclassFullSpeedValidation`。相对上一轮同一批工况，12 km/h 以下滑移率越过 0.40 的工况从 3 个降至 0 个，7 个抽检工况平均多用 0.22 m 停车。`(0.40, 0.20)` 在 12.95 km/h 越界，早于闭环扭矩上升限幅首次生效的 6.21 km/h。

[触发阈值补充对照](carsim_nmpc_full_speed_rect_rise_trigger/eclassCorridorTriggerControl.csv) 在 `(0.40, 0.20)` 单独把走廊触发阈值从 8 cm 提至 10 cm，使约束提前一个 50 ms 控制周期触发。按圆弯车身几何判定有效停车，距离 42.71 m，最小净余量 5.87 mm，峰值滑移率 0.4004。统一使用 8 cm 触发阈值的 10 工况结果仍为 9/10，10 cm 阈值只在这个工况复验。

滑移软惩罚消融沿用圆弯矩形走廊、5 cm 预测预留和低速制动扭矩上升限幅。六个工况复用相同设置的权重 12 存档，并分别复跑权重 6 和 3。五个工况用 8 cm 触发，`(0.40, 0.20)` 用已复验的 10 cm 触发。所有运行均使用全程 NMPC，停车判定为 1 km/h。复现使用 `Run-EclassFullSpeedAblation.ps1` 的 `-Substeps 0 -GuardSlipLimits 0.34 -ScaleGuardWithGrip -ExactCorridorGeometry -LowSpeedBrakeRiseScale 0.35 -SlipCostWeights 6,3` 参数。10 cm 工况另加 `-CorridorTrigger_m 0.10` 并把输出根目录指向该消融目录下的 `trigger10/`。`summarizeEclassFullSpeedSlipCost` 核对每对工况的配置、制动初态和全程控制步，并输出 [逐次运行指标](carsim_nmpc_full_speed_slip_cost/eclassSlipCostRuns.csv)。

权重 12 在这六个工况均有效停车，权重 6 和 3 各有四个有效停车。权重 6 在 `(0.20, 1.00)` 和 `(1.00, 1.00)` 分别缩短 0.95 m 和 1.84 m，两组的全程峰值滑移率均下降，最小净余量均增加。在 `(0.40, 0.20)`，权重 6 缩短 4.56 m，但最小净余量为 4.71 mm，滑移率超过 0.40 的累计时间为 0.245 s。在 `(1.00, 0.20)`，权重 6 额外用 16.10 m 停车，其中 15.83 m 出现在 12 km/h 以上。`(0.60, 0.20)` 的两个低权重均在 20 km/h 以上越界。这组六工况结果支持保留权重 12 作为统一基线，按工况验证较低权重。

相邻附着组合验证以 `(0.20, 1.00)` 和 `(1.00, 1.00)` 为中心，按 0.10 的网格间隔补齐每个角点周围的三个组合。新仿真的权重 12 和 6 各有 6/6 有效停车，均由 NMPC 控制至 1 km/h。合并前一轮的两个角点后，高附着的四组全部缩短，三组缩短 1.23–1.84 m，`(1.00, 0.90)` 只缩短 0.02 m，峰值由 0.371 升至 0.463。左低右高的四组中三组缩短 0.60–0.95 m，`(0.20, 0.90)` 增加 0.07 m，最小净余量由 61.31 cm 降至 52.79 cm。全部新工况沿用 8 cm 触发阈值。复用上一轮脚本参数并将 `-SlipCostWeights` 设为 `([double]::NaN),6` 可生成两组结果，`NaN` 使用默认权重 12。汇总调用 `summarizeEclassFullSpeedSlipCost(outputRoot,6,true)`。 [工况计划](carsim_nmpc_full_speed_slip_cost_neighbors/eclassSlipCostPlan.csv) · [逐次运行指标](carsim_nmpc_full_speed_slip_cost_neighbors/eclassSlipCostRuns.csv) · [分车轮滑移](carsim_nmpc_full_speed_slip_cost_neighbors/eclassSlipCostWheels.csv)

双初值消融沿用权重 12 的全程 NMPC 矩形走廊版本。额外的 SQP 初值使用参考滑移处的轮胎力生成四轮扭矩、按横摆需求分配制动，并使用稳态后轮转角参考。两路解按现有走廊松弛和代价规则择优。`replayEclassFullSpeedDualStart` 对四个工况各回放两个存档状态，先核对单初值复现，再比较双初值。闭环命令使用 `Run-EclassFullSpeedAblation.ps1` 的 `-Substeps 0 -GuardSlipLimits 0.34 -ScaleGuardWithGrip -ExactCorridorGeometry -LowSpeedBrakeRiseScale 0.35 -DualStart` 参数，工况来自 [工况计划](carsim_nmpc_full_speed_dual_start/eclassDualStartPlan.csv)，输出根目录为 `carsim_nmpc_full_speed_dual_start`，汇总入口为 `summarizeEclassFullSpeedDualStart`。

相同状态回放中双初值在 8 个状态里有 3 次选中第二路，其他 5 次复现单初值的选择。闭环两种配置均有 4/4 有效停车。双初值在 `(1.00, 0.20)` 缩短 0.24 m，峰值滑移由 0.355 降至 0.309，最小净余量增加 1.80 cm。在 `(0.60, 0.20)` 缩短 6.22 m，但最小净余量从 29.48 mm 降至 4.46 mm。均匀高附着 `(1.00, 1.00)` 缩短 1.40 m。均匀低附着 `(0.20, 0.20)` 多用 1.94 m，其中 1.49 m 出现在 12 km/h 以下。双初值中位单步求解耗时为单初值存档的约 1.7–2.2 倍。 [闭环配对结果](carsim_nmpc_full_speed_dual_start/eclassDualStartPaired.csv)

走廊恢复试验比较 60 / 70 km/h 原网格的五个越界工况和一个反向对开通过工况。`-CorridorRecovery` 采用圆弯矩形车身几何、1 s 实测净余量趋势预览、横摆恢复初值和 0.4 s 终点净余量延伸。六组闭环仍只有反向对开有效停车。`(0.90, 0.20)` 在 60 km/h 提前 0.70 s 触发走廊，但首次越界仍从 1.61 s 提早到 1.50 s。汇总由 `summarizeEclassCorridorRecovery` 从原始轨迹重建。 [试验计划](carsim_nmpc_corridor_recovery/eclassCorridorRecoveryPlan.csv) · [配对结果](carsim_nmpc_corridor_recovery/eclassCorridorRecoveryPaired.csv)

制动横摆限制试验从同一份全程网格基线出发，单独加入 `-BrakeYawBalance`。弯内侧更高附着时，预测和执行端共用扭矩分配，在现有扭矩下降速率内释放弯内侧，把按轮端扭矩除以轮胎半径估算的向弯内横摆力矩限制到零附近。复现时向 `Run-EclassFullSpeedAblation.ps1` 传入制动横摆限制计划中的工况并指定 `-Substeps 0 -GuardSlipLimits 0.34 -ScaleGuardWithGrip -LowSpeedGuardStart_kmh 34 -CorridorReserves_m 0.075 -BrakeYawBalance`，输出根目录为 `carsim_nmpc_corridor_recovery`。汇总入口为 `summarizeEclassBrakeYawBalance`。 [试验计划](carsim_nmpc_corridor_recovery/eclassBrakeYawBalancePlan.csv)

四组配对的有效停车从 1/4 增至 3/4，均由 NMPC 控制至 1 km/h。`(0.90, 0.20)` 在 60 / 70 km/h 均转为有效停车，距离 65.67 / 94.32 m，最小净余量 0.033 / 0.117 m。70 km/h 下该工况的首秒向弯内横摆力矩峰值按 CarSim 轮胎力计算从 3.11 降至 1.18 kN·m，同一时段平均纵向制动力下降约 26%。`(0.60, 0.20)` 在 70 km/h 仍于约 13.8 km/h 从弯内侧越界，最小余量 −0.039 m。70 km/h 的反向对开对照未启用限制，复现原轨迹和 35.73 m 停车距离。 [配对结果](carsim_nmpc_corridor_recovery/eclassBrakeYawBalancePaired.csv)

自适应限幅复用同一四工况计划，以固定制动横摆限制为对照。按圆弯矩形车身净余量从 0.15 m 到 0.50 m 平滑开启放宽，最高允许 900 N·m 的向弯内制动横摆力矩估计值。当前向弯内的航向误差加上用超额横摆角速度前推 0.35 s 的偏角增量，合计达 3° 时回到固定限幅。预测和执行共用此规则，并沿用各轮原有扭矩变化率和滑移保护。复现时把固定限幅命令的 `-BrakeYawBalance` 换成 `-SlipCostWeights 12 -BrakeYawAdaptive`，调用 `summarizeEclassBrakeYawBalance(Comparison='Adaptive')` 生成配对结果。

有效停车从 3/4 增至 4/4。`(0.90, 0.20)` 在 60 / 70 km/h 分别缩短 9.22 / 20.75 m，最小车身净余量从 0.033 / 0.117 m 增至 0.405 / 0.395 m。两组的距离改善主要发生在 12 km/h 以上，激活滑移峰值分别从 0.523 / 0.433 增至 0.578 / 0.541。`(0.60, 0.20)` 在 70 km/h 转为有效停车，停车距离 75.23 m，最小净余量 0.126 m。反向对开对照复现固定版轨迹。汇总核对了四组的权重 12、全程 NMPC 控制步和自适应执行扭矩。 [配对结果](carsim_nmpc_corridor_recovery/eclassBrakeYawAdaptivePaired.csv)

自适应全网格复用这四条同配置轨迹，以原 60 / 70 km/h 全程 NMPC 网格为基线。`Run-EclassMuGrid.ps1 -Experiment full_speed -BrakeYawAdaptive -Speed_kmh 60` 运行全部 81 组，将车速改为 70 后使用原入弯筛查的 79 组。两批完成后调用 `summarizeEclassAdaptiveMuGrid` 汇总各速度的通过率，并用 `RegressedToExit` 标出基线有效停车、采用自适应限幅后越界的工况。

将同一启动命令的车速设为 50 可复扫全部 81 组。结果存于 `carsim_mu_grid_v50_yaw_adaptive`，在 `summarizeEclassAdaptiveMuGrid` 中依次传入该结果目录、原 `carsim_mu_grid_v50_full_speed` 目录和车速 `50`，即可生成 50 km/h 的通过率和逐工况配对。有效停车从 78/81 增至 80/81，两个基线越界工况恢复有效停车，原先通过的工况全部继续通过。 [通过率对比](carsim_mu_grid_v50_yaw_adaptive/eclassAdaptiveMuGridPassRates.csv)

自适应限幅使 60 km/h 的有效停车从 79/81 增至 80/81，70 km/h 从 70/79 增至 78/79。两个速度各有 1 个基线通过工况在加入自适应限幅后越界。 [通过率对比](carsim_mu_grid_v60_v70_yaw_adaptive/eclassAdaptiveMuGridPassRates.csv)

DAgger 子目录可按用途打开。

| 子目录 | 保存内容 |
| --- | --- |
| [collection](carsim_mlp_v50_dagger/collection/) | 30 个网格外采集工况的 MLP 轨迹和 NMPC 专家标签。数据合并结果见 [eclassMlpDataset.mat](carsim_mlp_v50_dagger/eclassMlpDataset.mat)。 |
| [guarded_baseline](carsim_mlp_v50_dagger/guarded_baseline/) | 32 个 V1 加 NMPC 接管的闭环对照。 |
| [independent_baseline](carsim_mlp_v50_dagger/independent_baseline/) | 8 个额外独立测试工况的纯 V1 闭环结果。 |
| [residual_diagnostic](carsim_mlp_v50_dagger/residual_diagnostic/) | 针对接管方案唯一失败工况 `(0.35, 0.22)` 的两次 NMPC 起始接管诊断。 |

消融目录中，`S2/` 和 `S3/` 分别保存模型、闭环轨迹、`eclassMlpSampling.csv` 和 `eclassMlpLabelAudit.csv`。`collection_unassisted/` 保存 23 条无接管复跑轨迹，S3 另复用 7 条经核验全程未触发接管且未越界的历史轨迹。复现可在仓库根目录依次运行 `nmpc/Run-EclassMlpDaggerAblation.ps1` 的 `-Phase Collect`、`-Phase S2`、`-Phase S3`，再于 MATLAB 中将 `nmpc` 加入路径并运行 `summarizeEclassMlpDaggerAblation`。

`s3_failure_diagnostic/` 对齐 S2 和 S3 在 `(0.20, 0.90)`、`(0.21, 0.93)` 的原始记录。5 cm 净余量差分别出现在制动开始后 1.54 s 和 1.47 s，早于低速交接。单独换回 S2 后轮转向或 S2 四轮制动输出，两组均恢复有效停车，其中换回制动后的最小净余量更大。[时序数据](carsim_mlp_v50_dagger_ablation/s3_failure_diagnostic/traces.csv) · [CPU 批处理实测](carsim_mlp_v50_dagger_ablation/s3_failure_diagnostic/cpuBenchmark.csv)

DAgger 批处理根据可用内存和逻辑处理器数启用最多 4 个 CarSim 进程，每进程使用一个 MATLAB 计算线程。可用 `-MaxWorkers` 指定并发数。MLP 训练默认单计算线程，用于复现已归档结果。可用 `-TrainingThreads` 指定单次训练的线程数。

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

早期 7DoF 记录里的 NMPC 决策持续到约 3 km/h。均匀高附着 `(0.85, 0.85)`、60 km/h 工况在两版 12 km/h 前的状态逐点一致。早期版在低速阶段出现长时间的低制动扭矩，约 9.7 km/h 时越界。原 12 km/h 交接专家及 MLP 结果保留作对照。全程试跑可向 `runEclassCarSim` 传入 `handoverSpeed_kmh=0`。`replayEclassLegacyLowSpeed` 和 `summarizeEclassFullSpeedPilot` 分别生成状态回放和试跑汇总。[早期均匀高附着记录](validation/uniform_high/eclassSplitMuResults.mat) · [12 km/h 交接记录](validation_low_speed/uniform_high/eclassSplitMuResults.mat)

## 定位单次结果与读数

- **工况名** `muL_090_muR_040_v_070` 对应左侧附着 0.90、右侧附着 0.40、名义起始车速 70 km/h。早期目录使用 `strong_split`（左低右高）、`strong_split_reversed`（左高右低）、`near_uniform_right_low`（右略低于左）等工况名。
- **原始时序** CarSim 单次试验在工况目录下按控制器分组，入口为 `eclassCarSimResult.mat`。MATLAB 中可用 `S = load('eclassCarSimResult.mat')` 读取。`S.result.summary` 是单次汇总，`S.result.run` 保存时间、车辆状态、信号和指令。MATLAB 7DoF 的 `eclassSplitMuResults.mat` 用 `result.runs` 保存各控制器时序。
- **停车与越界** 网格和试跑汇总看 `Status`，MLP 闭环汇总看 `Outcome`。`ValidStop` 表示有效停车，`CorridorExit` 表示越界，`InvalidPreBrake` 表示制动开始前的入弯检查未通过。有效停车可比较 `StopDistance_m` 或汇总提供的 `ComparableDistance_m`。越界时可看 `FirstExitDistance_m`，`RawDistance_m` 可能包含越界后的行驶距离。
- **轨迹与车身余量** 对照横向跟踪误差、最大横向偏差和车身净余量。`MinRectClearance_m` 按矩形车身计算，正值表示有净余量，负值表示越界。旧汇总中的 `MinBodyClearance_m` 用近似车身几何，临界工况应注明所用字段。离线 MLP 误差衡量控制量与专家的差异，闭环停车、轨迹和越界情况可在闭环汇总中查看。
- **缺少 MAT 时** 先查工况日志或目录下的 `logs/`、`*Runner.stderr.log`。全网格批次可查 `gridProgress.json`，高速试跑计划可查 `eclassSpeedPilotPlan.csv`。
