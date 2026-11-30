#!/usr/bin/env python3
"""ロボットの設定 (robot_config/config/robots/<名前>.yaml) の robot.usb_devices から USB 機器の固定名を扱う.
setup-raspi.sh と install-autostart.sh が使う (ROS なしで動く. 必要なのは python3-yaml だけ).

  robot_usb.py rules    [--robot 名前]   udev の規則 (/dev/<名前> のシンボリックリンクを作る) を出力する
  robot_usb.py required [--robot 名前]   起動に必要なデバイス (/dev/...) を 1 行に 1 つ出力する
  robot_usb.py check    [--robot 名前]   各機器が今どの tty につながっているかを表示する

usb_devices の書き方 (値は `udevadm info -a -n /dev/ttyACM0` の ATTRS{...} を写す)
  usb_devices:
    lidar:   {vendor: "303a", product: "1001"}                 # -> /dev/lidar
    arduino: {vendor: "2341", product: "0042", serial: "..."}  # serial は同じ機種を 2 台挿すときだけ
"""
import argparse
import os
import re
import sys

import yaml

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ROBOTS = os.path.join(REPO, 'src', 'common', 'robot_config', 'config', 'robots')
_HEX4 = re.compile(r'^[0-9a-fA-F]{4}$')
_NAME = re.compile(r'^[A-Za-z0-9_.-]+$')


def load(robot):
    path = os.path.join(ROBOTS, f'{robot}.yaml')
    if not os.path.isfile(path):
        sys.exit(f'ロボットの設定 {path} が無い')
    with open(path) as f:
        return (yaml.safe_load(f) or {}).get('robot') or {}


def devices(robot_cfg):
    """{名前: {vendor, product, serial}} (値を確かめたもの)."""
    out = {}
    for name, d in (robot_cfg.get('usb_devices') or {}).items():
        d = d or {}
        vendor, product = str(d.get('vendor', '')), str(d.get('product', ''))
        if not _NAME.match(str(name)):
            sys.exit(f'usb_devices の名前 {name!r} に使えない文字がある')
        if not (_HEX4.match(vendor) and _HEX4.match(product)):
            sys.exit(f'usb_devices.{name}: vendor / product は 16 進 4 桁 (例 "2341"). 今は {vendor!r} / {product!r}')
        serial = d.get('serial')
        if serial is not None and '"' in str(serial):
            sys.exit(f'usb_devices.{name}.serial に " は使えない')
        out[str(name)] = {'vendor': vendor.lower(), 'product': product.lower(),
                          'serial': None if serial is None else str(serial)}
    return out


def rules(robot, robot_cfg):
    lines = [f'# scripts/setup-raspi.sh が robots/{robot}.yaml の robot.usb_devices から作成. 手で直さない',
             '# (直すときは yaml を書き換えて ./scripts/setup-raspi.sh を再実行するか, robot_usb.py rules で作り直す)']
    for name, d in devices(robot_cfg).items():
        match = f'SUBSYSTEM=="tty", ATTRS{{idVendor}}=="{d["vendor"]}", ATTRS{{idProduct}}=="{d["product"]}"'
        if d['serial'] is not None:
            match += f', ATTRS{{serial}}=="{d["serial"]}"'
        # ModemManager がモデムかどうか調べるために勝手に開いて文字を送るのを止める
        lines.append(f'{match}, SYMLINK+="{name}", MODE="0666", ENV{{ID_MM_DEVICE_IGNORE}}="1"')
    return '\n'.join(lines) + '\n'


def required(robot_cfg):
    """自動起動で, そろうまで待つデバイス. Arduino と, シリアルでつなぐ LiDAR."""
    lidar = robot_cfg.get('lidar') or {}
    out = [robot_cfg.get('arduino_port', '/dev/ttyACM0')]
    if lidar.get('model') == 'l1' or lidar.get('l2_connection') == 'serial':
        out.append(lidar.get('port', '/dev/ttyUSB0'))
    return out


def check(robot_cfg):
    ok = True
    for name in devices(robot_cfg):
        path = f'/dev/{name}'
        if os.path.exists(path):
            print(f'  {path} -> {os.path.realpath(path)}')
        else:
            print(f'  {path} は見つからない (挿していないか, vendor / product が違う)')
            ok = False
    return ok


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('command', choices=['rules', 'required', 'check'])
    ap.add_argument('--robot', default=os.environ.get('ROBOT_NAME') or 'rc_car')
    a = ap.parse_args()
    cfg = load(a.robot)
    if a.command == 'rules':
        sys.stdout.write(rules(a.robot, cfg))
    elif a.command == 'required':
        print('\n'.join(required(cfg)))
    else:
        check(cfg)


if __name__ == '__main__':
    main()
