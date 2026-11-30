#!/bin/bash
# Arduino と LiDAR が両方つながったら, モード選択の画面 (robot_launcher) を自動で起動するように設定する.
#
#   ./scripts/install-autostart.sh l2          # 設定する (L1 なら l1)
#   ./scripts/install-autostart.sh uninstall   # 元に戻す
#
# 待つデバイスは robot_config の robots/<ROBOT_NAME>.yaml の robot.arduino_port と robot.lidar.port
# (L2 を ethernet でつなぐなら Arduino だけ). 名前 (/dev/arduino, /dev/lidar) は setup-raspi.sh が付ける.
# 設定ファイルのポートを変えたら, このスクリプトを再実行する.
#
# 作るもの
#   /etc/udev/rules.d/99-robot-bringup.rules         どれかが現れたら robot-bringup-check.service を起動
#   /etc/systemd/system/robot-bringup-check.service  全部そろっていれば robot-bringup.service を起動 (起動時にも確かめる)
#   /etc/systemd/system/robot-bringup.service        どれかが抜けたら止まる. 実行ユーザーはこのスクリプトを実行した人
#   /etc/default/robot-bringup                       ワークスペースや launch 引数の設定 (既にあれば上書きしない)
#
# 環境変数: WS=~/ros2_ws (setup-raspi.sh と同じビルド先), ROBOT_NAME (既定は /etc/default/robot-bringup の値か rc_car),
#           DEVICES="/dev/arduino /dev/lidar" (待つデバイスを設定ファイルではなくこれにする)
set -euo pipefail

REPO=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
SERVICE=robot-bringup.service
CHECK=robot-bringup-check.service
CHECK_UNIT=/etc/systemd/system/$CHECK
RULE=/etc/udev/rules.d/99-robot-bringup.rules
UNIT=/etc/systemd/system/$SERVICE
CONF=/etc/default/robot-bringup

if [[ "${1:-}" == "uninstall" ]]; then
    sudo systemctl stop "$SERVICE" 2>/dev/null || true
    sudo systemctl disable "$CHECK" 2>/dev/null || true
    sudo rm -f "$RULE" "$UNIT" "$CHECK_UNIT"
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
if [[ -z "${ROBOT_NAME:-}" && -f "$CONF" ]]; then
    ROBOT_NAME=$(sed -n 's/^ROBOT_NAME=//p' "$CONF" | tail -n 1)
fi
ROBOT_NAME=${ROBOT_NAME:-rc_car}
if [[ -n "${DEVICES:-}" ]]; then
    read -r -a devs <<< "$DEVICES"
else
    mapfile -t devs < <(python3 "$REPO/scripts/robot_usb.py" required --robot "$ROBOT_NAME")
fi
if [[ ${#devs[@]} -eq 0 ]]; then
    echo "待つデバイスが無い" >&2
    exit 1
fi
dev_units=()
udev_lines=()
for d in "${devs[@]}"; do
    dev_units+=("$(systemd-escape --path --suffix=device "$d")")
    rel=${d#/dev/}
    if [[ "$rel" == tty* && "$rel" != */* ]]; then
        key="KERNEL==\"$rel\""          # /dev/ttyACM0 のような元の名前
    else
        key="SYMLINK==\"$rel\""         # /dev/arduino や /dev/serial/by-id/... のような別名
    fi
    udev_lines+=("SUBSYSTEM==\"tty\", $key, TAG+=\"systemd\", ENV{SYSTEMD_WANTS}+=\"$CHECK\"")
done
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
#   sudo systemctl restart robot-bringup   (または Arduino か LiDAR を挿し直す)
ROS_WS=$WS
ROS2_TARGET=$TARGET
ROS_DOMAIN_ID=0
# 設定を使うロボット (src/common/robot_config/config/robots/<名前>.yaml). ポートなどはそのファイルに書く.
# 変えたら install-autostart.sh を再実行する (そろうまで待つデバイスがそのファイルのポートで決まるため)
ROBOT_NAME=$ROBOT_NAME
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
# scripts/install-autostart.sh が作成. ${devs[*]} がそろうと $CHECK から起動され, どれかが抜けると止まる
[Unit]
Description=robot_bringup (${devs[*]} がそろったら起動)
BindsTo=${dev_units[*]}
After=${dev_units[*]} network-online.target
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

# デバイスが 1 つ現れるたびと起動時に呼ばれ, 全部そろっていれば本体を起動する.
# udevadm settle で, 同時に挿したときや起動直後に, もう一方の名前ができるのを待つ
test_all=""
for d in "${devs[@]}"; do test_all+="[ -e $d ] && "; done
sudo tee "$CHECK_UNIT" >/dev/null <<UNITEOF
# scripts/install-autostart.sh が作成. ${devs[*]} が全部あれば $SERVICE を起動する
[Unit]
Description=${devs[*]} がそろっていれば $SERVICE を起動

[Service]
Type=oneshot
ExecStart=/bin/sh -c 'udevadm settle --timeout=10; if ${test_all}true; then systemctl --no-block start $SERVICE; else echo "${devs[*]} がそろっていないので待つ"; fi'

[Install]
WantedBy=multi-user.target
UNITEOF
echo "作成: $CHECK_UNIT"

# ---------- udev ----------
{
    echo "# scripts/install-autostart.sh が作成. ${devs[*]} のどれかが現れたら $CHECK で全部そろったか確かめる"
    printf '%s\n' "${udev_lines[@]}"
} | sudo tee "$RULE" >/dev/null
echo "作成: $RULE"

sudo systemctl daemon-reload
sudo systemctl enable "$CHECK" >/dev/null
sudo udevadm control --reload-rules
# 既に挿さっているときは今すぐ確かめる
sudo systemctl start "$CHECK"
state=$(systemctl is-active "$SERVICE" || true)
if [[ "$state" == active || "$state" == activating ]]; then
    echo "${devs[*]} がそろっているので起動した"
else
    echo "${devs[*]} がそろっていないので, そろったら起動する"
fi
cat <<MSG

設定した. 待つデバイス: ${devs[*]} (robots/$ROBOT_NAME.yaml)
          ログ:   journalctl -u $SERVICE -f   (そろったかどうかは journalctl -u $CHECK)
          状態:   systemctl status $SERVICE
          止める: sudo systemctl stop $SERVICE  (どれかを抜いても止まる)
MSG
