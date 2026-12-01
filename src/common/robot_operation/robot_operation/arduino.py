"""firmware/operator/operator.ino とのシリアル通信.

プロトコル: "<サーボ角> <スロットル>\\n" または "<サーボ角> B<強さ>\\n" (ブレーキ)
  サーボ角   : 40-130 [deg] (中央 85)
  スロットル : -100..100 (負は後退)
  強さ       : 0..100 (0 は惰性). 起動時の READY に "brake" があるファームウェアだけが分かる.
               古いファームウェアにはブレーキの代わりにスロットル 0 を送る
"""
import threading
import time

SERVO_MIN = 40      # operator.ino の ANGLE_MIN / ANGLE_MAX
SERVO_MAX = 130
THROTTLE_LIMIT = 100


class Arduino:

    def __init__(self, port, baud, center, log=print, ready_timeout=5.0):
        import serial  # python3-serial
        self.ser = serial.Serial(port, baud, timeout=0.05)
        self.center = center
        self.last = None
        self.log = log
        self._lock = threading.Lock()
        self.can_brake = False
        # ポートを開くと Uno がリセットされるので READY を待つ
        deadline = time.time() + ready_timeout
        while time.time() < deadline:
            line = self.ser.readline()
            if line.startswith(b'[ READY ]'):
                self.can_brake = b'brake' in line.split()
                if not self.can_brake:
                    self.log('[WARN] Arduino のファームウェアがブレーキに対応していない. '
                             'ブレーキの代わりにスロットル 0 を送る (firmware/operator を書き込み直す)')
                break
        else:
            self.log('[WARN] Arduino の READY を受信できませんでした (続行します. ブレーキは使わない)')

    def send(self, servo, throttle, brake=0):
        """brake (0-100) が 0 より大きければ, スロットルの代わりにブレーキをかける."""
        servo = int(max(SERVO_MIN, min(SERVO_MAX, round(servo))))
        throttle = int(max(-THROTTLE_LIMIT, min(THROTTLE_LIMIT, round(throttle))))
        brake = int(max(0, min(100, round(brake))))
        if brake > 0:
            cmd = f'{servo} B{brake}' if self.can_brake else f'{servo} 0'
        else:
            cmd = f'{servo} {throttle}'
        with self._lock:
            self.ser.write(f'{cmd}\n'.encode())
            self.last = (servo, 0 if brake > 0 else throttle, brake)
            # 応答を読み捨てる. 正常な応答 ([ INFO ] ...) 以外は表示する:
            #   [ ERR ] ...  : コマンドの誤り (直後の行は Arduino が受け取ったコマンドの中身)
            #   [ READY ] ... : 起動後にもう一度届いたら Arduino がリセットされた
            #                   (別のプロセスがポートを開いた, 電源の電圧低下など)
            while self.ser.in_waiting:
                line = self.ser.readline().decode(errors='replace').strip()
                if not line or line.startswith('[ INFO ]'):
                    continue
                if line.startswith('[ READY ]'):
                    self.log(f'[ARDUINO] リセットされた: {line}')
                else:
                    self.log(f'[ARDUINO] {line!r}')

    def stop(self):
        self.send(self.center, 0)

    def close(self):
        try:
            self.stop()
            time.sleep(0.05)
            self.stop()
        finally:
            self.ser.close()
