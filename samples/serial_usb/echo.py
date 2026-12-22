# SPDX-License-Identifier: Apache-2.0
"""Check the Breeze USB CDC ACM echo sample."""

import argparse
import sys
import time

import serial
from serial.tools import list_ports


def main():
    parser = argparse.ArgumentParser(description="USB CDC 回显测试，省略端口时列出设备")
    parser.add_argument("port", nargs="?", help="/dev/ttyACM0 或 COM5")
    parser.add_argument("message", nargs="?", help="可选 UTF-8 文本，默认测试文本与二进制")
    args = parser.parse_args()
    if not args.port:
        for port in sorted(list_ports.comports()):
            print(port.device, port.description)
        return 0

    if args.message is not None:
        if not 1 <= len(args.message.encode()) <= 512:
            parser.error("消息长度须为 1～512 字节")
        packets = [args.message.encode()]
    else:
        packets = [b"Hello Breeze!\r\n", bytes(range(256)), bytes(range(65))]

    with serial.Serial(args.port, 115200, timeout=2, write_timeout=2) as stream:
        time.sleep(0.2)
        stream.reset_input_buffer()
        for data in packets:
            stream.write(data)
            reply = stream.read(len(data))
            if reply != data:
                print(f"FAIL TX={data!r} RX={reply!r}", file=sys.stderr)
                return 1
            print(f"PASS {len(data)} bytes", args.message or "")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except serial.SerialException as error:
        sys.exit(str(error))
