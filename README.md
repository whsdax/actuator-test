# actuator-test

KAI 执行器 CANFD 测试框架，支持多种测试用例（力阶跃、轨迹跟随、电流环等），通过 UDP 将实时数据发送至 PlotJuggler。

## 环境要求

- Linux + SocketCAN（CAN FD，1Mbps / 5Mbps）
- Python 3 + 依赖见 `requirements.txt`
- 启动：`bash run.sh`（需 sudo 配置 can0）

## 主要文件

| 文件 | 说明 |
|------|------|
| `actuator.py` | 测试用例与控制逻辑 |
| `actuator_config.yaml` | 各型号（HP17/HP20/HP25/LA500 等）参数 |
| `kcan.py` | CANFD 收发 |
| `ktest.py` | 测试框架 CLI |
| `run.sh` | 启动脚本 |

## 使用

```bash
sudo bash run.sh
# 交互输入测试用例，例如：
# ft_step
# high_p_low_d_traj_1hz 400 30
```

PlotJuggler 订阅 UDP `127.0.0.1:9870`。

## ft_step 修复说明（2026-06）

### 现象

- 运行 `ft_step` 时 PlotJuggler 中 `resultant_ft` 有阶跃，但 `ftt`（实测力/力矩）不变
- CAN 反馈持续报故障 **8802**（CANFD PDO 中断）

### 根因

`ft_step` 通过 `_send_tau_and_wait` 在每个阶跃阶段**只发送一帧 PDO**，然后静默等待 3~10 秒。执行器 PVT 模式要求主机以约 500Hz 持续发送 PDO；长时间不发帧会触发 8802，力控失效。

注意：`resultant_ft` 是主机根据 `target_ft` 计算的指令值，**不能**代表执行器实际出力；`ftt` 才是 PDO 反馈的实测值。

### 修复

1. **`_send_tau_and_wait`**：hold 期间按 `period=2ms` 持续重发 `SetFTLoopControlCmd`，并使用配置中的 `default_kd`
2. **`OnRecvPDO`**：`err != 0` 时在控制台打印一次故障码，便于排查
3. **PDO 字节序**：`SetPVTControlCmd` 使用 `ctl + kp + pos + kd + vel + tau + idx` 顺序（与正常工作的轨迹测试一致）

### 验证

运行 `ft_step` 后检查 PlotJuggler：

- `joint_X/err` 不应持续为 8802
- `ftt` 应与 `resultant_ft` 同步阶跃

若仍有 8802，先执行 `enable 0` 再 `enable 1` 清故障后重试。
