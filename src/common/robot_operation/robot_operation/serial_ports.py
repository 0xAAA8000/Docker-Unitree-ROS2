"""USB シリアル機器を, 挿した順番で変わる /dev/ttyACM* ではなく機器の名前で見つける.

ポートの指定 (launch 引数 lidar_port / arduino_port, パラメータ port など) は次のどちらか:
  * / で始まる値      : そのまま使う (/dev/ttyACM0, /dev/serial/by-id/... など. 従来どおり)
  * それ以外 (名前)   : /dev/serial/by-id/ の名前に, 空白で区切った語がすべて含まれる機器を探す
                        (大文字・小文字は区別しない). 例: "Espressif", "Arduino", "Arduino 0043"

by-id の名前は USB 機器の製造元・製品名・シリアル番号から作られる. 例:
  usb-Arduino__www.arduino.cc__0043_95735353036351E0C1C1-if00
  usb-Espressif_USB_JTAG_serial_debug_unit_F4:12:FA:00:11:22-if00
今つながっている機器の名前は `ros2 run robot_operation serial_ports` で確認できる.
"""
import os
import sys

BY_ID = '/dev/serial/by-id'

# 既定の名前. 機器を替えて名前が変わったら, launch 引数で上書きするかここを書き換える
LIDAR_L1 = 'Espressif'      # L1 の UART 変換を ESP32 (USB CDC) で作ったもの
ARDUINO = 'Arduino'         # 車体を動かす Arduino (operator.ino)


class SerialPortError(RuntimeError):
    pass


def list_ports():
    """[(by-id の名前, 実体の /dev/tty*)] を名前順に返す."""
    try:
        names = sorted(os.listdir(BY_ID))
    except FileNotFoundError:
        return []
    return [(n, os.path.realpath(os.path.join(BY_ID, n))) for n in names]


def describe_ports():
    ports = list_ports()
    if not ports:
        return f'  ({BY_ID} に何も無い: USB シリアル機器がつながっていない)'
    return '\n'.join(f'  {name}  ->  {dev}' for name, dev in ports)


def resolve_port(spec):
    """ポートの指定 -> 開くパス. 名前に合う機器が 1 つでなければ SerialPortError."""
    spec = (spec or '').strip()
    if not spec:
        raise SerialPortError('ポートが指定されていない')
    if spec.startswith('/'):
        return spec
    words = spec.lower().split()
    hits = [(n, d) for n, d in list_ports() if all(w in n.lower() for w in words)]
    if len(hits) == 1:
        return os.path.join(BY_ID, hits[0][0])
    reason = 'が見つからない' if not hits else f'が {len(hits)} 個ある (語を足して 1 つに絞ること)'
    raise SerialPortError(
        f'名前に "{spec}" を含む USB シリアル機器{reason}. つながっている機器:\n'
        f'{describe_ports()}')


def main():
    """つながっている USB シリアル機器の名前を表示する (ポートの名前を決めるとき用)."""
    print(f'{BY_ID} の機器 (名前  ->  実体):')
    print(describe_ports())
    for spec in sys.argv[1:]:
        try:
            print(f'"{spec}" -> {resolve_port(spec)}')
        except SerialPortError as e:
            print(e)


if __name__ == '__main__':
    main()
