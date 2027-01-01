# 电梯手动与编码器软限位往复（2026 WPILib / Phoenix 6）

自动往复使用两台 Talon FX 的转子位置。软限位依赖可重复的下限基准和可靠的传动。保持机械止挡、防坠和急停可用。Neutral 请求停止输出，机构仍可能受重力移动。

## 使用

1. 使用 `dianti2` 工程和队号 8214，保持 Driver Station 为 Disable 后部署。Xbox 手柄在端口 0。
2. 把电梯置于实测的**下限位置**。停稳后松开 Y、A、X、B、RB，点按 **Start** 更新下限基准。**Disable 和 Teleop Enable** 下都可标定。标定成功会清除堵转锁定，状态显示 `Lower reference set`，两台 `UpFromLowerRotations` 接近 0。运转中按 Start 会发出停止请求，待停稳后重新点按。程序重启、Talon FX 复位，或位置反馈持续 **200 ms** 无法验证时，需要在同一点标定。
3. `Elevator/Soft limits referenced` 为 `true` 时，松开手柄按键，进入或重新进入 Teleop Enable 后可直接点按 **X** 开始往复。默认向上。按 **B** 停止。按住 **Y** 上升或 **A** 下降会接管手动，归零后手动接近软限位时也会减速和停机。松开手柄按键后可选择下一次动作。
4. 点按 **RB** 升到上端并保持，松开 RB 后继续保持。**A** 接管手动下降，**X** 切回往复，**B** 退出保持并请求停止输出。`Elevator/RB setup` 应显示 `OK`，到位时 `Elevator/Status` 显示 `RB holding upper position`。

## 位置与换向

| Talon FX | 从标定下限到实测上限的转子位移 |
|---|---:|
| ID 0 主电机 | −27.799805 圈 |
| ID 11 从电机 | +27.793945 圈 |

- X 上端换向点为 ID 0 / ID 11 距 Start 零点 **28.3 / 28.2 圈**，下端换向点为 **3.0 圈**（`AUTO_LOWER_MARGIN_ROTATIONS`）。距换向点 **5 圈**内，占空比从 **50%** 逐步降向 **35%**。任一电机到达换向点时，两台都请求 Neutral。
- X 到端点先等待至少 **100 ms**。两台电流绝对值须分别低于 **15/20 A**。从下端转回上升时，两台转速绝对值须不超过 **5 圈/秒**。从上端转为下降时，两台也可在已同向下行且各自不超过 **15 圈/秒**时接管。到 **200 ms** 仍未满足条件则退出自动。RB 起动前，主电机保持零输出，等待从电机的跟随模式和位置反馈对齐。
- 位置反馈异常时请求 Neutral。正在等待换向时，短暂缺帧恢复后可以在原换向时限内继续。运动中因反馈异常停机后，若标定仍有效，等反馈恢复后松开按键再按 X。
- 堵转保护使用 **30/40 A** 电流门槛和新 CAN 样本确认。手动堵转的转速判据为 **21 圈/秒**，X 和 RB 为 **5 圈/秒**。确认堵转时停止输出。X 运行 **400 ms** 内两台未同步前进至少 **0.5 圈**时也会停机。
- Dashboard 的 `Elevator/Status` 显示自动方向或停机原因。`ID0UpFromLowerRotations` 和 `ID11UpFromLowerRotations` 显示从下限向上的位移，两值均应在上升时增大。`ID11 control mode` 显示从电机报告的控制模式。
- `Robot.java` 中的 `TOP_HOLD_EXTRA_MARGIN_ROTATIONS` 是 RB 在上软限位以内额外留出的转子圈数。当前为 **0.45 圈**，对应距实测上端约 **1.45 圈**的目标。调小此值可提高 RB 目标，上软限位约在实测上端以下 **1 圈**。RB 初始巡航限制是 **10 圈/秒**，重力补偿使用 `TOP_HOLD_KG_VOLTS`，初值为 **−1.0 V**。距上软限位的最后 **1 个转子圈**内，程序将重力补偿逐步减到零，避免保持输出在限位附近反复切断。闭环参数须按实机负载验证。

## 自动退出诊断

- `Elevator/Last auto exit` 保留最近一次自动退出原因。`Elevator/Last auto fault` 和 `Elevator/Last auto fault CAN` 保留最近一次异常退出及当时的总线计数／roboRIO 电压；之后出现 `Ready`、正常按 B 或 Disable 都不会覆盖故障记录，程序重启会清空。
- 出现 `TxFailed` 或反馈过期时，程序请求两台电机停止并退出自动，不自动重试运动。若连 Neutral 也返回 `TxFailed`，不能认为停止指令已送达。先 Disable，检查两台 Talon FX 的供电、CAN 插头和总线终端；排除通信故障后再试，不要改堵转阈值来绕过。

## 停在行程中

- 显示 `Auto stopped. Elevator made no encoder progress` 时，检查实际下限基准和机构是否到止挡或卡住。
- 显示 `Rotor positions disagree or are outside calibrated travel` 时，检查两台传动与位置读数。位置标定已清除，确认机构后在同一下限重新标定。
