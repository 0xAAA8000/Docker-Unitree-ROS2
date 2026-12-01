#include <Servo.h>

// === Steering settings ===
const uint8_t SERVO_PIN = 13;
const int PULSE_MIN_US = 500;   // FS5103B: 500us = 0deg
const int PULSE_MAX_US = 2500;  //          2500us = 180deg
const int INIT_ANGLE = 85;

const int ANGLE_MIN = 40;
const int ANGLE_MAX = 130;
// 40° → 944us, 130° → 1944us
const int LIMIT_MIN_US = PULSE_MIN_US + (long)(PULSE_MAX_US - PULSE_MIN_US) * ANGLE_MIN / 180;
const int LIMIT_MAX_US = PULSE_MIN_US + (long)(PULSE_MAX_US - PULSE_MIN_US) * ANGLE_MAX / 180;

// === Throttle Settings ===
// モータードライバの使い方 (PSB = H のとき):
//   INA / INB : 回す向き. どちらか一方を H にするとその向きに回る (両方 L で停止)
//   PWM       : 速さ. H で 100 %. analogWrite で PWM を出して速さを決める
//   BRK, FULL, MODE は L のまま (setup で設定)
// Mega のピン 7 はタイマー 4 の PWM (約 490 Hz). Servo ライブラリ (Mega ではタイマー 5) とぶつからない
const uint8_t CTRL_FULL_PIN = 11;
const uint8_t CTRL_INA_PIN = 10;   // H で後退
const uint8_t CTRL_INB_PIN = 9;    // H で前進
const uint8_t CTRL_BRK_PIN = 8;
const uint8_t CTRL_PWM_PIN = 7;    // 速さ (PWM)
const uint8_t CTRL_PSB_PIN = 6;
const uint8_t CTRL_MODE_PIN = 5;

const int THROTTLE_LIMIT_MIN = -100;
const int THROTTLE_LIMIT_MAX = 100;

// === Brake settings ===
// コマンド "<サーボ角> B<強さ 0-100>" でモーターにブレーキをかける (例 "85 B100").
// 次に前進・後退のスロットルを受けたら外す. 強さは 0 で惰性 (今までの停止と同じ).
// ブレーキのかけ方はモータードライバによって違うので, どちらかを選ぶ:
//   true : BRK ピンを H にする (INA / INB は L, PWM は 0)
//   false: INA / INB を両方 L にして PWM を出す (モーターの両端を GND につなぐドライバ用. PWM が強さ)
// 試し方: operator_cmd.py で "85 30" で走らせ, "85 B100" と "85 0" で止まり方を比べる
const bool BRAKE_WITH_BRK_PIN = true;


Servo servo;
String line;

void writePulse(int us) {
  us = constrain(us, LIMIT_MIN_US, LIMIT_MAX_US);
  servo.writeMicroseconds(us);
  Serial.print("[ INFO ][ STEERING ] OK ");
  Serial.println(us);
}

void handle(int v) {
    if (v < ANGLE_MIN || v > ANGLE_MAX) {
        Serial.println("[ ERR ][ STEERING ] angle out of range (40-130).");
    } else {
        writePulse(map(v, 0, 180, PULSE_MIN_US, PULSE_MAX_US));
    }
}

// 向き: 1 = 前進, -1 = 後退, 0 = 停止. 向きを変えるときだけ, 先に速さを 0 にしてから切り替える
int direction = 0;
bool braking = false;

void releaseBrake(){
    if (braking) {
        analogWrite(CTRL_PWM_PIN, 0);
        digitalWrite(CTRL_BRK_PIN, LOW);
        braking = false;
    }
}

void brake(int strength){   // 0-100
    analogWrite(CTRL_PWM_PIN, 0);
    digitalWrite(CTRL_INA_PIN, LOW);
    digitalWrite(CTRL_INB_PIN, LOW);
    direction = 0;
    if (strength <= 0) {
        releaseBrake();
        return;
    }
    if (BRAKE_WITH_BRK_PIN) {
        digitalWrite(CTRL_BRK_PIN, HIGH);
    } else {
        analogWrite(CTRL_PWM_PIN, map(strength, 0, 100, 0, 255));
    }
    braking = true;
}

void drive(int dir, int duty){
    releaseBrake();
    if (dir != direction) {
        analogWrite(CTRL_PWM_PIN, 0);
        digitalWrite(CTRL_INA_PIN, dir < 0 ? HIGH : LOW);
        digitalWrite(CTRL_INB_PIN, dir > 0 ? HIGH : LOW);
        direction = dir;
    }
    analogWrite(CTRL_PWM_PIN, dir == 0 ? 0 : duty);
}

void forward(int v){
    drive(v > 0 ? 1 : 0, v);
}

void backward(int v){
    drive(v > 0 ? -1 : 0, v);
}

void stop(int v){ // feature
    drive(0, 0);
}

void accel(int v){
    if (v < THROTTLE_LIMIT_MIN || v > THROTTLE_LIMIT_MAX){
        Serial.println("[ ERR ][ THROTTLE ] throttle out of range (-100-100).");
    } else {
        if (v >= 0){
            forward(map(v, 0, 100, 0, 255));
        } else {
            backward(map(-v, 0, 100, 0, 255));
        }
        Serial.print("[ INFO ][ THROTTLE ] OK ");
        Serial.println(v);
    }
}

void controller(String cmd){
    cmd.trim();
    if (cmd.length() == 0) return;

    for (unsigned int i = 0; i < cmd.length(); i++){
        // '-' は後退, 'B' はブレーキ
        if (!isDigit(cmd[i]) and (cmd[i] != ' ') and (cmd[i] != '-') and (cmd[i] != 'B')){
            Serial.println("[ ERR ][ CONTROLLER ] Command must integer.");
            Serial.println(cmd);
            return;
        }
    }
    
    unsigned int split_idx;
    bool has_split = false;
    for (unsigned int i = 0; i < cmd.length(); i++){
        if (cmd[i] == ' '){ // ""は文字列 ''は文字
            split_idx = i;
            has_split = true;
        }
    }
    if (has_split){
        long steering_cmd = cmd.substring(0, split_idx).toInt();
        String second = cmd.substring(split_idx + 1);

        handle(steering_cmd);
        if (second.startsWith("B")) {
            long strength = second.substring(1).toInt();
            if (strength < 0 || strength > 100) {
                Serial.println("[ ERR ][ BRAKE ] strength out of range (0-100).");
                brake(100);
            } else {
                brake(strength);
                Serial.print("[ INFO ][ BRAKE ] OK ");
                Serial.println(strength);
            }
        } else {
            accel(second.toInt());
        }
    } else {
        Serial.println("[ ERR ][ CONTROLLER ] Invalid Command.");
    }
}

void setup() {
  Serial.begin(115200);
  
  servo.attach(SERVO_PIN, PULSE_MIN_US, PULSE_MAX_US);
  servo.writeMicroseconds(map(INIT_ANGLE, 0, 180, PULSE_MIN_US, PULSE_MAX_US));

  pinMode(CTRL_FULL_PIN, OUTPUT);
  pinMode(CTRL_INA_PIN, OUTPUT);
  pinMode(CTRL_INB_PIN, OUTPUT);
  pinMode(CTRL_BRK_PIN, OUTPUT);
  pinMode(CTRL_PWM_PIN, OUTPUT);
  pinMode(CTRL_PSB_PIN, OUTPUT);
  pinMode(CTRL_MODE_PIN, OUTPUT);

  digitalWrite(CTRL_FULL_PIN, LOW);
  digitalWrite(CTRL_INA_PIN, LOW);
  digitalWrite(CTRL_INB_PIN, LOW);
  digitalWrite(CTRL_BRK_PIN, LOW);
  digitalWrite(CTRL_PWM_PIN, LOW);   // 速さ 0 から始める
  digitalWrite(CTRL_PSB_PIN, HIGH);
  digitalWrite(CTRL_MODE_PIN, LOW);
  
  // "brake" は B コマンドが使える印 (robot_operation の arduino.py がこれを見て使うか決める)
  Serial.println("[ READY ] Operator start. brake");
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read(); // read one character
    if (c == '\n' || c == '\r') {
      controller(line);
      line = "";
    } else if (line.length() < 16) {
      line += c;
    }
  }
}
