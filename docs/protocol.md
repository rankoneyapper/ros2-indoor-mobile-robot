# 串口协议快照

115200 baud，ASCII，每条消息以换行符结束；顺序始终是 **左、右**。固件上电默认 disarmed。

## 主机发送

```text
DISARM
ARM
STOP
V <sequence> <left_rpm> <right_rpm>
```

例：`V 1 30 30` 前进；`V 2 -15 15` 原地左转；`V 3 0 0` 零目标。目标必须是有限数值，范围 ±30 rpm。ARM 重启序列会话，之后序列号必须严格递增。ARM 会先停止，若轮速绝对值超过 5 rpm 则拒绝。

STOP 停止但保持 armed；DISARM 停止并解除使能。不可用旧版单字符 A/B/F 指令直接控制此固件。

## 固件发送

```text
READY WASD_V1 disarmed
ACK DISARM
ACK ARM
ACK STOP
ACK V <sequence>
ERR <reason>
FAULT <reason>
STATE <device_ms> armed=<0|1> | Left: target=<rpm> rpm=<rpm> pwm=<duty> count=<ticks> | Right: target=<rpm> rpm=<rpm> pwm=<duty> count=<ticks>
```

STATE 约每 200 ms 发布。count 是当前上电期间累积的有符号计数；正方向已按前进校验。target 字段是请求目标，内部控制还会进行速度斜坡。

## 超时与限制

- 主机目标发送周期 100 ms；固件在 350 ms 没有合法速度帧时停止、解除使能。
- 快照固件另对 USB 未就绪持续 20 ms 做故障处理；故障消息包括 `usb_ready`、`age_ms`、`last_seq` 和 `usb_low_ms`。
- 主机 ACK 超时 300 ms、STATE 超时 650 ms；输出与日志使用独立的有界队列。
- 固件限制 PWM 为 80/255，控制周期 100 ms，斜坡为 60 rpm/s；有无编码器脉冲、反向和控制周期异常检查。
- 没有 CRC、实体急停或掉电/复位期间的硬件使能保证。该协议仍需故障注入与长期测试，不能称为已完成可靠性验收。

当前 `invalid command` 问题见 [已知问题](known-issues.md)。这里记录的是导出源代码的设计行为，不证明设备中烧录的是相同二进制。
