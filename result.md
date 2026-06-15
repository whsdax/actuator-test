# ft_step 力阶跃测试问题排查与修复总结

**项目**：kai-testing_release_HP17HP25  
**执行器型号**：HP25（关节 ID=2，CAN SDO 0x602 / PDO 0x482）  
**测试用例**：`ft_step`（力/力矩阶跃）  
**对比用例**：`high_p_low_d_traj_1hz`（正常）、关节调试工具轮廓扭矩阶跃（正常）  
**文档日期**：2026-06-13  

---

## 一、问题现象（初始）

### 1.1 用户报告

执行 `ft_step` 时，PlotJuggler 中：

| 信号 | 现象 |
|------|------|
| `resultant_ft`（主机计算） | **有阶跃**，能跟随测试波形变化 |
| `ftt`（PDO 反馈实测力矩） | **几乎不变**，维持在 ~0.5 Nm 附近 |
| `err` | 出现 **0x8802**（CANFD PDO 中断） |

日志片段：

```
please input the testcase: ft_step
call _init
[Actuator] Actuator disabled!
[Actuator] Actuator enabled!
[Actuator] EnablePVT: True
Sending tau: 0.0
```

### 1.2 用户疑问

1. `resultant_ft` 能变，是否说明执行器没问题，只是 `ftt` 没收对？
2. 为何 `high_p_low_d_traj_1hz` 中 `ftt` 和 `resultant_ft` 都正常？
3. 上位机调试工具里 `g_torq_sensor.torq` 阶跃正常，是否说明硬件无问题？
4. 能否参照 `high_p_low_d_traj_1hz` 的设计改造 `ft_step`？
5. 两个脚本是否实现方向不同（直接力矩脉冲 vs 位置驱动产生力）？

### 1.3 关键概念澄清

| 信号 | 来源 | 能否证明关节实际出力 |
|------|------|----------------------|
| `resultant_ft` | 主机计算：`target_ft - kp×(pos-target_pos) - kd×(vel-target_vel)` | **不能**。只要调用 `SetPVTControlCmd` 更新了 `target_ft`，该值就会跳变，与执行器是否执行无关 |
| `ftt` | 执行器 PDO 反馈字段 `ft`（`DriveResp_TorqReal`，经 `coef_ft` 缩放） | **能**。这是力矩传感器实测值 |
| `ft_ref` | 执行器 PDO 反馈字段 `ft_ref`（`InstantFeedback_TorqRef` / `loopCtrlCommand.Torq`） | **能**。这是固件内部力矩环实际参考值 |

**核心判据**：`resultant_ft` 有阶跃而 `ftt` 不变 → 指令已从主机发出，但执行器未进入有效力控或未产生可测力矩。

---

## 二、两个测试用例的流程对比

### 2.1 共同点

- 入口均 `motor.Enable(1)`
- 控制模式：**PVT（0x4100）** + 推力环 `SetControlLoop(2)`（`0x2020=1`）
- 底层发送：`SetFTLoopControlCmd` → `SetPVTControlCmd` → CANFD PDO **0x500+NodeID**
- 可视化：`OnRecvPDO` 解析 PDO **0x480+NodeID**，UDP 发 PlotJuggler（端口 9870）

### 2.2 关键差异（修复前）

| 维度 | `ft_step` | `high_p_low_d_traj_1hz` |
|------|-----------|-------------------------|
| 测试目的 | **直接力矩阶跃**（开环前馈 `tau`） | **位置轨迹 + 上层 PD 产生力** |
| 力指令 | `_send_tau_and_wait(tau)` 直接写 `target_ft=tau` | `tau = -kp_high×(pos-target_pos)` 闭环计算 |
| PDO 发送频率（修复前） | 每阶段 **只发 1 帧**，然后 `Wait(3s/10s)` | `_run_traj_loop` **每 2ms 持续发送** |
| 典型参数（HP25） | max=30 Nm，5 阶，3s on / 10s off | cos ±0.1 rad，kp_high=400，kd_low=30，1Hz×5 圈 |

### 2.3 上位机工具 vs 脚本

| | 关节调试工具 | `ft_step` 脚本 |
|--|-------------|----------------|
| 模式 | CiA402 **轮廓扭矩模式**（Profile Torque） | **PVT 模式**（0x4100）+ 推力环 |
| 指令 | Target Torque（如 0x6071）等 | PDO `Drivecommand_TorqTarget` |
| 反馈 | `g_torq_sensor.torq` / Torque LD | PDO `ftt` |

两者测的是同类物理量，但**控制栈完全不同**。上位机工具成功不能证明 PVT 纯力矩前馈路径可用；`high_p_low_d_traj_1hz` 成功才能证明 PVT 通信链路可用。

---

## 三、排查与修复过程（按轮次）

### 第 1 轮：PDO 发送频率不足 → 故障 0x8802

#### 问题

`_send_tau_and_wait` 原始实现每个阶跃阶段只发 **一帧** PDO，然后静默等待 3～10 秒：

```python
# 修复前
def _send_tau_and_wait(self, tau, dt=0):
    t0 = time.perf_counter()
    self.SetFTLoopControlCmd(0, 0.0, 0, 0.0, tau)  # 仅 1 帧
    self.Wait(t0, dt)                                 # 静默数秒
```

协议要求 PDO 周期 **2ms（500Hz）**（`0x1803` 配置 2ms 上报）。长时间不发 PDO → 固件报 **0x8802 CANFD PDO 中断** → 力控失效 → `ftt` 不变。

CAN 抓包（`ft_step报故障码8802.trc`）中每条反馈 PDO 的 `err` 字段均为 `0x8802`，`ft` 在 0.29～0.44 Nm 微小抖动，无阶跃。

#### 修改（[actuator.py](actuator.py)）

1. **`_send_tau_and_wait`**：hold 期间按 `period=2ms` 循环重发 `SetFTLoopControlCmd`
2. **`OnRecvPDO`**：新增 `err!=0` 时打印告警（避免 500Hz 刷屏）
3. 使用 `default_kd`（HP25 配置为 50）替代 `kd=0`

#### 结果

- 部分改善，但用户反馈 `ftt` 仍不变，8802 仍可能出现

---

### 第 2 轮：控制语义优化（位置参考、力矩斜坡、ft_ref 输出）

#### 问题

对比正常用例发现 `ft_step` 发送 `pos=0`，而 `RunDampingHigh`、`RunCosPosHybrid` 等均使用 **当前位置/速度** 作为参考。另怀疑力矩阶跃过快触发固件斜率限制（协议错误码 `0x4024`）。

#### 修改

1. **`_send_tau_and_wait`**：使用 `GetCurrent('pos')`、`GetCurrent('vel')`；阶跃时 200ms 线性斜坡
2. **`RunStepFT`**：开头 `SetControlLoop(2)` + 复位 `_last_tau`
3. **`OnRecvPDO`**：新增输出 `ft_ref` 到 PlotJuggler

#### 结果

- 用户仍报 8802，`ft_ref` 仍为 0 或出现异常超调尖峰（为第 3 轮埋下线索）

---

### 第 3 轮：EnablePVT 频率 + SetControlLoop 间隙 → 8802 复发

#### 问题

1. **`EnablePVT`** 使用 `sleep(0.01)` → 仅 **100Hz**，不满足 500Hz 要求
2. **`RunStepFT`** 开头 `SetControlLoop(2)` 含 `time.sleep(0.1)` → **100ms 无 PDO**
3. **`ClearFault()`** 通过 SDO 清故障，中断 PDO 流 → 再次触发 8802

日志出现两次 `err=0x8802`，对应两次 SDO 清故障。

#### 修改

1. **`EnablePVT`**：改为 500Hz（`Wait(t, self.period)`），使用当前 pos/vel，时长 1s
2. 新增 **`ClearFault()`**、**`PrimePVTStream()`**
3. **`RunStepFT`**：去掉 `SetControlLoop(2)`，改为 `ClearFault()` + `PrimePVTStream(0.5s)`
4. **`Enable`**：`sleep(1)` 缩短为 `sleep(0.2)`

#### 结果

- 8802 有时消失，但 `ft_ref` 仍为 0；出现 **-60 Nm 级超调尖峰**（指向字节序问题）

---

### 第 4 轮：PDO 字节序错误 + SDO 清故障中断流

#### 问题

协议规定 PDO 字段顺序为：

```
Ctrl + Pos + Vel + Torq + Kp + Kd + Index
```

代码中曾改为错误顺序：

```
Ctrl + Kp + Pos + Kd + Vel + Torq + Index  （错误）
```

在 `ft_step` 发送 `kp=0, kd=50, tau=阶跃` 时，固件将 **`kd=50` 误解析为力矩字段** → 恒定 ~50 Nm 指令 → 大幅超调 → 随后故障，`ft_ref`/`ftt` 归零。

同时 SDO 方式 `ClearFault()` 会打断 500Hz PDO 流，导致 8802 复发。

#### 修改

1. **恢复协议字节序**：`b_ctl + b_pos + b_vel + b_tau + b_kp + b_kd + b_idx`
2. 新增 **`ClearFaultPdo()`**：通过 PDO 控制字 `0x3500` 清故障，保持 500Hz 不间断
3. 去掉 `EnablePVT` 末尾的 SDO 清故障；`RunStepFT` 改用 `ClearFaultPdo()`

#### 结果

- **`err=0`**，无 8802，无超调尖峰
- **`resultant_ft`** 阶跃正常
- **`ft_ref=0`**，`ftt` 仍 ~0.3～0.5 不变 → **问题转入固件层**

---

### 第 5 轮：用户尝试「参数全置 0」验证（actuator(1).py）

#### 用户操作

参考 [actuator(1).py](file:///c:/Users/Administrator/Downloads/actuator(1).py)，将 `_send_tau_and_wait` 改为：

```python
self.SetFTLoopControlCmd(0, 0.0, 0, 0.0, tau)  # kp/pos/kd/vel 全为 0
```

#### 结果（PlotJuggler）

| 信号 | 现象 |
|------|------|
| `err` | **0** |
| `resultant_ft` | 有阶跃（+7/-7/+12/-12/+18/-18/+25…） |
| `ft_ref` | **始终为 0** |
| `ftt` | **~0.44 不变** |
| `kp` / `kd` | 0 |

#### 结论

排除「kp/kd/pos 填错」导致的问题。即便纯 `tau` 阶跃、其余参数全 0，固件内部力矩参考 `ft_ref` 仍为 0。**脚本通信层已正常，固件未执行 TorqTarget。**

---

## 四、修改文件清单

| 文件 | 主要改动 |
|------|----------|
| [actuator.py](actuator.py) | `_send_tau_and_wait` 500Hz 流式发送；`EnablePVT` 500Hz；`ClearFaultPdo`/`PrimePVTStream`；PDO 字节序恢复；`ft_ref` 输出；`RunStepFT` 启动流程优化 |
| [actuator_config.yaml](actuator_config.yaml) | 未改（HP25：`ft_step_max=30 Nm`，`default_kd=50` 等） |
| [kcan.py](kcan.py) | 未改 |
| [ktest.py](ktest.py) | 未改 |

---

## 五、证据链与最终结论

### 5.1 已排除的问题

| 怀疑项 | 排除依据 |
|--------|----------|
| 执行器硬件损坏 | 上位机轮廓扭矩阶跃正常；`high_p_low_d_traj_1hz` 中 `ftt` 正常 |
| PlotJuggler / 网络链路 | `high_p_low_d` 同链路正常；`resultant_ft` 能实时更新 |
| PDO 通信中断（8802） | 第 4 轮修复后 `err=0` 稳定 |
| PDO 字节序错误 | 恢复协议序后无超调尖峰 |
| 参数 kp/kd/pos 填错 | 全置 0 后现象相同 |
| 脚本「没发出力矩指令」 | `resultant_ft` / `target_ft` 阶跃正确 |

### 5.2 关键证据（固件未执行力矩）

1. **`ft_ref = 0`（全程）**  
   该字段来自固件 PDO 反馈，表示内部 `loopCtrlCommand.Torq`。主机 `target_ft` 在阶跃，`ft_ref` 不动 → 固件未采纳 `Drivecommand_TorqTarget`。

2. **`ftt` 不跟随**  
   与 `ft_ref=0` 一致：无力矩环输出 → 传感器读数只有静态偏置（~0.3～0.5 Nm）。

3. **`high_p_low_d_traj_1hz` 正常的原因**  
   力矩来自 `tau = -kp_high×(pos-target_pos)`，关节随 cos 轨迹运动，阻抗环参与；**不是**「kp=0 + 纯 tau 前馈」。

4. **上位机工具正常的原因**  
   走 **CiA402 轮廓扭矩模式**，与 PVT `TorqTarget` 是不同控制路径。

### 5.3 最终结论

> **本次 `ft_step` 失败的主因，是重构版固件对 PVT 模式下「kp=0 + 纯 TorqTarget 开环力矩前馈」的支持缺失或行为变更，而非测试脚本通信层缺陷。**

脚本侧问题（PDO 频率、字节序、清故障方式）已修复完毕；在当前新固件上，`ft_step` 的测试语义（直接力矩阶跃）需要：

- 向固件团队确认 PVT `TorqTarget` 在 `kp=0` 时是否仍生效；或
- 改用与固件匹配的实现方式（阻抗式力台阶、轮廓扭矩模式、位置阶跃间接测力等）。

---

## 六、建议的后续验证（可选）

| 步骤 | 命令/操作 | 目的 |
|------|-----------|------|
| 1 | `demo_test`（`kp=40, ft=20` 持续发送） | 判断是否需要非零 kp 才执行力矩 |
| 2 | `high_p_low_d_traj_1hz` 同时观察 `ft_ref` | 对比轨迹力控 vs 纯前馈 |
| 3 | CAN 抓包 0x502 Tx | 确认 `TorqTarget` 字节随阶跃变化 |
| 4 | 询问固件 | PVT + 推力环下纯 `tau` 前馈是否仍支持 |

---

## 七、时间线简表

| 阶段 | 现象 | 根因 | 处理 |
|------|------|------|------|
| 初始 | `ftt` 不变，8802 | PDO 只发一帧 | `_send_tau_and_wait` 500Hz 流式发送 |
| 中期 | 8802 复发，超调尖峰 | EnablePVT 100Hz；错误字节序；SDO 清故障断流 | 500Hz EnablePVT；恢复字节序；`ClearFaultPdo` |
| 后期 | `err=0`，`ft_ref=0`，`ftt` 不变 | 固件不执行 PVT 纯力矩前馈 | **需固件确认或改测试实现** |
| 验证 | 参数全 0 仍无效 | 排除参数问题 | 巩固固件结论 |

---

## 八、附录：相关协议摘要

- **PDO 下发映射**（0x500+NodeID）：`Ctrl, Pos, Vel, Torq, Kp, Kd, Index`
- **PDO 上报**（0x480+NodeID）：含 `TorqReal`（`ftt`）、`TorqRef`（`ft_ref`）、`Errorcode`（`err`）
- **PVT 模式**：控制字 `0x4100`
- **推力环**：`0x2020:00 = 1`
- **故障 0x8802**：`STATUS_ERRCODE_FDCAN_PDO_LOST`（CANFD PDO 中断）
- **HP25 缩放**：`coef_ft=0.01`（0.01 Nm/LSB）

---

*文档由排查过程整理生成，供测试与固件联调参考。*
