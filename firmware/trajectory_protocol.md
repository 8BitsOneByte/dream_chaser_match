# STM32 连续走线串口协议 TRAJ1

树莓派通过 USART3（115200、8N1）发送 ASCII 命令，每行以 LF 结尾。先查询 `CAPS`，本版答 `CAPS,TRAJ1,8`。已发布的 `4ca7c7fb` 不提供此能力。让操作手在手动模式下把 7、8 号舵机置于起点并保持输出，然后沿用现有 `MODE,MAZE`、本次会话心跳确认流程。收到新会话的有效心跳且两轴已启用、旧目标已写入后，才可登记第一段。

| 命令 | 响应 | 含义 |
| --- | --- | --- |
| `SEG,id,n,c17,c18,c27,c28,e7,e8,last[,rise,fall,entry,exit]` | `OK SEG,id` | 接收一个完整段。 |
| `GO` | `OK GO` | 从本机时钟起算，20 ms 后向 TIM12 预装首对脉宽。 |
| `OFFS,d7,d8` | `OK OFFS` | 更新运行中的绝对修正量，两轴各 −32 至 +32 µs。 |
| `STOP` | `OK STOP` | 保持已生效的双轴输出，清队列和修正量并锁停自动运动。 |
| 异步 `PASS,id` | | 上一段终点已锁存。同一个调度周期预装下一段第一对脉宽。 |
| 异步 `DONE,id` | | 最后一段终点已经锁存，保持最终脉宽（包含已施加修正）。实际进红需相机确认。 |

每个会话从 `id=1` 连续编号，最大 65535。队列容量 8，含正在走的段。第一段起点取当前持有脉宽，后续取上一段的标称终点。控制点 `c1`、`c2`、终点 `e` 均按 7、8 号顺序填写整数微秒，范围为 0–20000（20 ms PWM 周期）。树莓派从实际安装标定把板面几何转换成这些脉宽。STM32 对两轴用相同的进度参数计算三次贝塞尔曲线。直线的两个控制点沿线位于三分之一和三分之二处。`last=1` 结束整条程序。

`n` 为段长，1–6000 个 20 ms 周期。可选 `rise`、`fall` 指定加速和减速周期数，余下的周期以峰值进度速度执行。`entry`、`exit` 是首尾进度速度占峰值的千分比，0–1000。加减速周期和不能大于 n；对应周期数为零时，端速填 1000。省略四项则进度匀速。控制点速度上界每轴每周期 8 µs，视觉偏置独立渐变，每周期最多再加减 2 µs，合计最多 10 µs。若标称脉宽加修正会超出一个 PWM 周期的表示范围，返回 `FAULT TRAJ RANGE` 并保持上一对脉宽；若单次实际变化超限，返回 `FAULT TRAJ SLEW`。两轴共用一次提交。

建议开始前预送多个段，运行中按 `PASS` 释放的槽位继续发送。每个 `SEG` 收到确认再发下一个，确认等待期间 STM32 按时钟推进当前段。序号错误、队满、电气范围或速度上界不合规会拒收整条段；树莓派遇到意外回复或超时应停止并重新建立会话。非末段耗尽回 `FAULT TRAJ UNDERRUN`，错过一个完整调度周期回 `FAULT TRAJ TIMING`。急停、回手动、心跳超时都会撤销已有流程。一个会话只允许一条连续轨迹，已经登记的段不能被旧 `G` 点命令覆盖。

## 离线复核

运行比赛仓中的 `python3 firmware/build.py` 可编译 STM32 候选镜像。开发工作区还可以在比赛仓的 `firmware` 目录运行下列主机测试。它替换 HAL 外设，使用比赛固件本身的 USART3、TIM12 和中断入口。

```sh
cc -std=c11 -O1 -g -fsanitize=undefined -fno-sanitize-recover=all \
  -ffunction-sections -fdata-sections -Wl,--gc-sections \
  -Wno-int-to-pointer-cast -Wno-pointer-to-int-cast -DUSE_HAL_DRIVER -DSTM32F407xx \
  -ICore/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy \
  -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include \
  ../../../dream_chaser_match_support/tests/test_start_check_firmware.c \
  Core/Src/chassis.c Core/Src/link_watchdog.c Core/Src/speed_control.c Core/Src/trajectory.c \
  -o /tmp/dream-chaser-trajectory-test
/tmp/dream-chaser-trajectory-test
```
