#!/bin/bash
# Arduino が刺さったら robot_bringup を自動で起動するように設定する.
# Arduino は /dev/ttyACM0 の番号ではなく USB の機器の名前で見分ける (ESP32 で作った L1 の変換も
# ttyACM になり, 挿す順で番号が入れ替わるため). 設定するときは Arduino を挿しておくこと.
#
#   ./scripts/install-autostart.sh l2          # 設定する (L1 なら l1)
#   ./scripts/install-autostart.sh uninstall   # 元に戻す
#
# 作るもの
#   /etc/udev/rules.d/99-robot-bringup.rules     その Arduino が現れたら robot-bringup.service を起動
#   /etc/systemd/system/robot-bringup.service    その Arduino が抜けたら止まる. 実行ユーザーはこのスクリプトを実行した人
#   /etc/default/robot-bringup                   ワークスペースや launch 引数の設定 (既にあれば上書きしない)
#
# 環境変数: WS=~/ros2_ws (setup-raspi.sh と同じビルド先)
#           PORT=Arduino   /dev/serial/by-id の名前に含まれる語 (空白区切りで AND), または /dev/...
set -euo pipefail

REPO=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
SERVICE=robot-bringup.service
RULE=/etc/udev/rules.d/99-robot-bringup.rules
UNIT=/etc/systemd/system/$SERVICE
CONF=/etc/default/robot-bringup

if [[ "${1:-}" == "uninstall" ]]; then
    sudo systemctl stop "$SERVICE" 2>/dev/null || true
    sudo rm -f "$RULE" "$UNIT"
    sudo systemctl daemon-reload
    sudo udevadm control --reload-rules
    echo "削除した ($CONF は残している. 不要なら sudo rm $CONF)"
    exit 0
fi

TARGET=${1:-}
if [[ "$TARGET" != "l1" && "$TARGET" != "l2" ]]; then
    echo "usage: ${BASH_SOURCE[0]} l1|l2|uninstall" >&2
    exit 1
fi
if [[ $EUID -eq 0 ]]; then
    echo "sudo を付けずに, ロボットを動かすユーザーで実行する (必要なところだけ sudo する)" >&2
    exit 1
fi
WS=${WS:-$HOME/ros2_ws}
PORT_SPEC=${PORT:-Arduino}

# 名前 -> /dev/serial/by-id/... (robot_operation/serial_ports.py と同じ探し方)
resolve_port() {
    local spec=$1 hits=() path name ok w
    if [[ "$spec" == /* ]]; then
        echo "$spec"
        return 0
    fi
    for path in /dev/serial/by-id/*; do
        [[ -e "$path" ]] || continue
        name=${path##*/}
        ok=1
        for w in $spec; do
            [[ "${name,,}" == *"${w,,}"* ]] || { ok=0; break; }
        done
        [[ $ok == 1 ]] && hits+=("$path")
    done
    if [[ ${#hits[@]} -ne 1 ]]; then
        echo "名前に \"$spec\" を含む USB シリアル機器が ${#hits[@]} 個 (1 個にすること). つながっている機器:" >&2
        ls -l /dev/serial/by-id/ >&2 2>/dev/null || echo "  (無し)" >&2
        return 1
    fi
    echo "${hits[0]}"
}
PORT=$(resolve_port "$PORT_SPEC") || { echo "Arduino を挿してからもう一度実行する" >&2; exit 1; }
# USB の機器ごとに決まる ID_SERIAL (製造元_製品_シリアル番号) で udev のルールを書く.
# 取れなければ従来どおりカーネルの名前 (ttyACM0 など) で書く
ID_SERIAL=$(udevadm info -q property -n "$PORT" 2>/dev/null | sed -n 's/^ID_SERIAL=//p')
if [[ -n "$ID_SERIAL" ]]; then
    MATCH="ENV{ID_SERIAL}==\"$ID_SERIAL\""
else
    echo "警告: $PORT の ID_SERIAL が取れない. ${PORT##*/} の番号で判定する (入れ替わるおそれあり)" >&2
    MATCH="KERNEL==\"$(basename "$(readlink -f "$PORT")")\""
fi
echo "Arduino: $PORT ($MATCH)"
DEV_UNIT=$(systemd-escape --path --suffix=device "$PORT")
if [[ ! -f "$WS/install/setup.bash" ]]; then
    echo "警告: $WS/install/setup.bash が無い. 先に ./scripts/setup-raspi.sh $TARGET でビルドする" >&2
fi
if ! id -nG "$USER" | grep -qw dialout; then
    echo "警告: $USER が dialout グループに入っていない. シリアルを開けない (setup-raspi.sh が追加する)" >&2
fi

# ---------- 設定ファイル (既にあれば残す) ----------
if [[ ! -f "$CONF" ]]; then
    sudo tee "$CONF" >/dev/null <<CONFEOF
# robot-bringup.service の設定 (scripts/autostart/robot-bringup.sh が読む). 変更後は
#   sudo systemctl restart robot-bringup   (または Arduino を挿し直す)
ROS_WS=$WS
ROS2_TARGET=$TARGET
ROS_DOMAIN_ID=0
ARDUINO_PORT=$PORT
# robot.launch.py に渡す引数 (空白区切り). 例:
#   ROBOT_LAUNCH_ARGS="calibration_file:=$HOME/drive_calib/<日時>/summary.yaml web_token:=abcd"
ROBOT_LAUNCH_ARGS=""
# スマホの画面の key (空なら誰でも操作できる)
ROBOT_WEB_TOKEN=""
# 起動時に自動で始めるモード (goal / calibration. 空ならスマホで選ぶのを待つ)
ROBOT_START_MODE=""
CONFEOF
    echo "作成: $CONF"
else
    echo "既存の $CONF をそのまま使う"
fi

# ---------- systemd ----------
sudo tee "$UNIT" >/dev/null <<UNITEOF
# scripts/install-autostart.sh が作成. $PORT が現れると udev から起動され, 抜けると止まる
[Unit]
Description=robot_bringup ($PORT の Arduino が刺さったら起動)
BindsTo=$DEV_UNIT
After=$DEV_UNIT network-online.target
Wants=network-online.target

[Service]
Type=simple
User=$USER
SupplementaryGroups=dialout
WorkingDirectory=$HOME
ExecStart=$REPO/scripts/autostart/robot-bringup.sh
# 止めるときは launcher にだけ Ctrl-C (SIGINT) を送り, launcher が動いているモードを順に止める.
# 全プロセスに同時に送ると, 走行中のゴールの取り消しや地図の保存の途中で割り込まれる
KillMode=mixed
KillSignal=SIGINT
TimeoutStopSec=60
# 起動直後に失敗したら (LiDAR やネットワークがまだ準備できていない等) 少し待ってやり直す
Restart=on-failure
RestartSec=10
UNITEOF
echo "作成: $UNIT"

# ---------- udev ----------
sudo tee "$RULE" >/dev/null <<RULEEOF
# scripts/install-autostart.sh が作成. $PORT が現れたら $SERVICE を起動する
SUBSYSTEM=="tty", $MATCH, TAG+="systemd", ENV{SYSTEMD_WANTS}+="$SERVICE"
RULEEOF
echo "作成: $RULE"

sudo systemctl daemon-reload
sudo udevadm control --reload-rules
if [[ -e "$PORT" ]]; then
    # 既に刺さっているときは, 今の分にもルールを当てて起動する
    sudo udevadm trigger --action=add "$PORT"
    echo "$PORT は刺さっているので起動した"
fi
cat <<MSG

設定した. ログ:   journalctl -u $SERVICE -f
          状態:   systemctl status $SERVICE
          止める: sudo systemctl stop $SERVICE  (Arduino を抜いても止まる)
MSG
