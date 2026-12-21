# USB CDC ACM 串口回显

用 USB 数据线连接电脑和板载 MCU 的 USB 数据口。MC02 的 overlay 使用 PA11（D−）和 PA12（D+），rm_typec 使用板级 CDC 节点。请确认板卡版本的接口接线。仅供电口或独立 USB 转 UART 芯片不适用。

## 编译与烧录

在父工作区执行。使用 rm_typec 时将第一行改成 `board=rm_typec`。

```bash
board=damiao_mc02
source .venv/bin/activate
west build -b "$board" -d "breeze-modules/build/usb-$board" breeze-modules/samples/serial_usb
west flash -d "breeze-modules/build/usb-$board"
```

## 电脑端校验

烧录后重新连接 USB，先列出串口，再用实际设备路径测试。脚本依赖 pyserial，当前工作区的虚拟环境已安装。

```bash
python breeze-modules/samples/serial_usb/echo.py
python breeze-modules/samples/serial_usb/echo.py /dev/ttyACM0
python breeze-modules/samples/serial_usb/echo.py /dev/ttyACM0 "你好 USB"
```

设备名为 Breeze Serial Echo。默认逐次发送 15、256、65 字节并比对回包，三次 PASS 表示通过。也可用串口助手打开虚拟串口，关闭本地回显，发送任意短文本。不要同时打开两个串口程序。

固件使用 Serial 的 Interrupt 模式，共用一个收发 Worker。它只回传收到的字节，不主动打印日志。单次测试建议不超过 512 字节并等待回包，持续灌入过多数据可能溢出。示例使用 Zephyr 默认测试 VID/PID，仅供开发验证。
