# 代码快照来源

整理日期：2026-12-06。

固件和键盘程序来自用户从当前树莓派打包导出的两份源文件。为便于复现，这次仅改变仓库中的存放目录，首次整理没有修改源文件内容；后续修改见下方记录。原始运行日志、账号配置、USB 序列号及设备压缩包未包含在仓库中。

| 仓库文件 | SHA-256 |
|---|---|
| `pi/teleop/wasd.py` | `87ae2b80d4ee9bb5fe9fdbc26c446dba21fb199d99a53e2fc4fed4a0556abfdd` |
| `firmware/wasd_control/wasd_control.ino` | `2f52dc47f8a635da2ed1cd1a09f717eacdf4b660fd6fbdda9d03cd9cef881ec8` |

同名源码不证明设备运行相同版本固件。现存 invalid command 故障、固件身份验证和回归测试尚未完成。本次仓库整理不解决该故障，也不声称已完成硬件再测试。

## 2026-12-08 修订

固件不变。Python 在设备导出版本上新增启动同步；不修改 PI 参数、GPIO、指令映射、350 ms 固件 watchdog 或 300 ms 主机 ACK 超时。添加 `pi/tests/test_startup_sync.py`。

当前 `pi/teleop/wasd.py` SHA-256：`994f80195837fbd2c0b8170ed6e8f8e0b8e7e9c65f8a1c5271b6639673411ebe`。上表 Python 哈希保留为原始快照对照，不再代表当前修订文件。
