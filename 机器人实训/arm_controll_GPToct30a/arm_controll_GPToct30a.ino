// =====================================================
// 0. 说明：
//chatGPT寻找最近点替代不可到达点
//机械实验教学中心
//成栋楼610
//赵老师zhaohv@163.com
//2026-10-30
// =====================================================
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>

Adafruit_PWMServoDriver pwm(0x40);

// =====================================================
// 1. 硬件配置
// =====================================================

// PCA9685 通道
const uint8_t BASE_CH     = 0;  // 底座旋转
const uint8_t SHOULDER_CH = 1;  // 大臂
const uint8_t ELBOW_CH    = 2;  // 小臂
const uint8_t AUX_CH      = 3;  // 保留手动控制，自动逆解不控制
const uint8_t GRIPPER_CH  = 4;  // 夹头

const uint8_t VACUUM_PIN = 7;   // MOSFET 控制真空泵

// 舵机脉宽，使用前根据具体型号校准
const int SERVO_MIN_US = 500;
const int SERVO_MAX_US = 2500;

const int SERVO_MIN_DEG = 10;
const int SERVO_MAX_DEG = 170;

// 夹头角度，需要根据实物校准
const int GRIP_OPEN_DEG  = 35;
const int GRIP_CLOSE_DEG = 110;

// =====================================================
// 2. 机械参数
// =====================================================

const float L1 = 80.0f;
const float L2 = 80.0f;

const float SHOULDER_HEIGHT_MM = 10.0f;

// 工具水平偏移长度：从小臂末端参考铰点到实际抓取点。
// 25mm 只是示例，必须用实物测量结果替换。
const float TOOL_LENGTH_MM = 25.0f;

// 末端抓取点的高度，桌面为 z=0
const float Z_PICK  = 0.0f;
const float Z_PLACE = 0.0f;

// 吸取后先抬升至这一高度，再水平搬运
const float Z_SAFE = 25.0f;

// 最多允许将不可达点调整多远
const float MAX_ADJUST_MM = 60.0f;

// 搜索精度：半径每次增加 1mm，角度间隔 10 度
const float SEARCH_STEP_MM = 1.0f;
const int SEARCH_ANGLE_COUNT = 36;

// =====================================================
// 3. 数学角度 -> 舵机角度
// =====================================================
//
// servoAngle = offset + direction * mathAngle
//
// 以下是初始假设，不一定适合你的实物安装。
// 肩关节：数学零度为大臂水平。
// 肘关节：q3=0 表示大臂、小臂伸直；肘上分支 q3<0。
// 如果实测方向相反，请校准 DIR 和 OFFSET。
//
const float BASE_OFFSET     = 90.0f;
const float SHOULDER_OFFSET = 90.0f;
const float ELBOW_OFFSET    = 90.0f;

const float BASE_DIR     =  1.0f;
const float SHOULDER_DIR =  1.0f;
const float ELBOW_DIR    =  1.0f;

// =====================================================
// 4. 运动速度
// =====================================================

int moveDelayMs = 8;

// 当前舵机角度
int currentAngle[4] = {90, 90, 90, 90};

// =====================================================
// 5. B 字形放置点
// =====================================================
//
// 坐标是实际夹持点/吸附点的桌面 XY 坐标。
// 不需要在这里提前扣除 TOOL_LENGTH_MM。
// Arduino 会在逆运动学中统一补偿。
//
const float B_POINTS[5][2] = {
  {105.0f, 20.0f},
  {105.0f, 45.0f},
  {105.0f, 20.0f},
  {105.0f, 45.0f},
  {105.0f, 20.0f}
};

// =====================================================
// 6. 数据结构
// =====================================================

struct PointXY {
  float x;
  float y;
};

struct TargetRecord {
  float requestedX;
  float requestedY;

  float actualX;
  float actualY;
};

TargetRecord targets[5];

PointXY actualBPoints[5];

int targetCount = 0;

String inputLine;

// 逆运动学结果
struct IKResult {
  float baseRad;
  float shoulderRad;
  float elbowRad;

  float targetRadius;
  float linkRadius;

  float relativeZ;
  float distance3D;
};

// =====================================================
// 7. 通用函数
// =====================================================

bool inServoRange(float angle) {
  return angle >= SERVO_MIN_DEG &&
         angle <= SERVO_MAX_DEG;
}

uint16_t angleToTicks(float angle) {
  angle = constrain(angle, 0.0f, 180.0f);

  float pulseUs =
      SERVO_MIN_US
      + (SERVO_MAX_US - SERVO_MIN_US)
      * angle / 180.0f;

  return (uint16_t)(
      pulseUs * 4096.0f * 50.0f / 1000000.0f
  );
}

void writeServo(uint8_t channel, float angle) {
  angle = constrain(angle, 0.0f, 180.0f);

  pwm.setPWM(channel, 0, angleToTicks(angle));
}

void printXY(float x, float y) {
  Serial.print('(');
  Serial.print(x, 2);
  Serial.print(',');
  Serial.print(y, 2);
  Serial.print(')');
}

float pointDistance(
    float x1, float y1,
    float x2, float y2) {

  float dx = x1 - x2;
  float dy = y1 - y2;

  return sqrtf(dx * dx + dy * dy);
}

// =====================================================
// 8. 夹头与真空泵
// =====================================================

void openGripper() {
  writeServo(GRIPPER_CH, GRIP_OPEN_DEG);
  Serial.println(F("GRIPPER OPEN"));
}

void closeGripper() {
  writeServo(GRIPPER_CH, GRIP_CLOSE_DEG);
  Serial.println(F("GRIPPER CLOSE"));
}

void vacuumOn() {
  digitalWrite(VACUUM_PIN, HIGH);
  Serial.println(F("VACUUM ON"));
}

void vacuumOff() {
  digitalWrite(VACUUM_PIN, LOW);
  Serial.println(F("VACUUM OFF"));
}

// 夹头闭合与真空泵启动尽量同步
void grab() {
  writeServo(GRIPPER_CH, GRIP_CLOSE_DEG);
  digitalWrite(VACUUM_PIN, HIGH);

  Serial.println(F("GRAB: GRIPPER CLOSE + VACUUM ON"));

  // 等待夹持/吸附稳定
  delay(500);
}

// 真空关闭与夹头打开尽量同步
void releaseObject() {
  digitalWrite(VACUUM_PIN, LOW);
  writeServo(GRIPPER_CH, GRIP_OPEN_DEG);

  Serial.println(F("RELEASE: VACUUM OFF + GRIPPER OPEN"));

  delay(300);
}

// =====================================================
// 9. 肘上逆运动学
// =====================================================
//
// 输入 x、y、tableZ 表示真正的抓取点/吸附点。
// 工具始终沿水平方向向外伸出 TOOL_LENGTH_MM。
// 因此先把实际接触点还原为小臂末端参考点。
//
// q2：大臂与水平面的数学夹角。
// q3：小臂相对大臂的数学角度。
// 肘上分支采用 q3 < 0。
//
bool solveIKElbowAbove(
    float x,
    float y,
    float tableZ,
    IKResult &out) {

  const float PI_F = 3.14159265f;

  // 实际工具接触点的水平距离
  float R = sqrtf(x * x + y * y);

  // 补偿水平工具长度 L
  float r = R - TOOL_LENGTH_MM;

  // 相对于肩关节的高度
  float z = tableZ - SHOULDER_HEIGHT_MM;

  // 工具参考点必须位于底座径向外侧
  if (r <= 5.0f) {
    return false;
  }

  // 两连杆肩部到目标参考点的距离
  float d = sqrtf(r * r + z * z);

  // 两连杆长度约束
  if (d > L1 + L2 || d < 8.0f) {
    return false;
  }

  // 余弦定理
  float D = (
      r * r + z * z
      - L1 * L1
      - L2 * L2
  ) / (2.0f * L1 * L2);

  if (D < -1.0001f || D > 1.0001f) {
    return false;
  }

  D = constrain(D, -1.0f, 1.0f);

  // 肘上分支
  float q3 = -acosf(D);

  // 大臂与水平面的夹角
  float q2 =
      atan2f(z, r)
      - atan2f(
          L2 * sinf(q3),
          L1 + L2 * cosf(q3)
        );

  // 肘关节相对于肩关节的坐标
  float elbowX = L1 * cosf(q2);
  float elbowZ = L1 * sinf(q2);

  // 以肩关节到参考点的连线作为基准。
  // 正值表示肘关节位于连线的上方。
  float aboveCheck = r * elbowZ - z * elbowX;

  if (aboveCheck < -0.001f) {
    return false;
  }

  out.baseRad = atan2f(y, x);
  out.shoulderRad = q2;
  out.elbowRad = q3;

  out.targetRadius = R;
  out.linkRadius = r;

  out.relativeZ = z;
  out.distance3D = d;

  return true;
}

// =====================================================
// 10. 数学角度换算为实际舵机角度
// =====================================================
//
// 当前假设：
// CH0 = 底座
// CH1 = 肩关节
// CH2 = 肘关节
// CH3 = 保留，不作为自动腕部轴
//
// 平行四边形保持夹具水平，所以这里不再计算腕部角度。
//
bool getServoTargets(
    float x,
    float y,
    float z,
    int outAngles[4]) {

  const float RAD_TO_DEG_F = 57.2957795f;

  IKResult ik;

  if (!solveIKElbowAbove(x, y, z, ik)) {
    return false;
  }

  float baseDeg =
      ik.baseRad * RAD_TO_DEG_F;

  float shoulderDeg =
      ik.shoulderRad * RAD_TO_DEG_F;

  float elbowDeg =
      ik.elbowRad * RAD_TO_DEG_F;

  float servoBase =
      BASE_OFFSET + BASE_DIR * baseDeg;

  float servoShoulder =
      SHOULDER_OFFSET
      + SHOULDER_DIR * shoulderDeg;

  float servoElbow =
      ELBOW_OFFSET + ELBOW_DIR * elbowDeg;

  float s[3] = {
    servoBase,
    servoShoulder,
    servoElbow
  };

  // 任何定位关节超出限位，都判定该点当前不可用
  for (int i = 0; i < 3; i++) {
    if (!inServoRange(s[i])) {
      return false;
    }

    outAngles[i] = (int)roundf(s[i]);
  }

  // 保持 CH3 当前角度，不用它进行腕部姿态计算
  outAngles[3] = currentAngle[3];

  if (!inServoRange(outAngles[3])) {
    return false;
  }

  return true;
}

// =====================================================
// 11. 可达性检查
// =====================================================

bool isXYZReachable(float x, float y, float z) {
  int a[4];

  return getServoTargets(x, y, z, a);
}

// 同一 XY 必须同时满足抓取高度、放置高度和安全高度
bool isXYReachableAtHeights(
    float x,
    float y,
    float z1,
    float z2) {

  if (!isXYZReachable(x, y, z1)) return false;
  if (!isXYZReachable(x, y, z2)) return false;

  return true;
}

// =====================================================
// 12. 搜索最近可达点
// =====================================================
//
// 搜索顺序：
// 先检查原点；如果不可达，从 1mm 开始向外搜索。
// 每一圈按 10 度取一个候选点。
// 第一次找到满足抓取高度与安全高度的点，就采用该点。
//
// 这种方法是近似最近点搜索；距离上限为 MAX_ADJUST_MM。
// 找不到时拒绝执行，而不是随意大幅改变目标。
//
bool findNearestReachableXY(
    float requestedX,
    float requestedY,
    float z1,
    float z2,
    PointXY &actual) {

  if (isXYReachableAtHeights(
        requestedX, requestedY, z1, z2)) {

    actual.x = requestedX;
    actual.y = requestedY;

    return true;
  }

  const float PI_F = 3.14159265f;

  for (float radius = SEARCH_STEP_MM;
       radius <= MAX_ADJUST_MM;
       radius += SEARCH_STEP_MM) {

    for (int i = 0; i < SEARCH_ANGLE_COUNT; i++) {
      float angle =
          2.0f * PI_F * i / SEARCH_ANGLE_COUNT;

      float x =
          requestedX + radius * cosf(angle);

      float y =
          requestedY + radius * sinf(angle);

      if (isXYReachableAtHeights(x, y, z1, z2)) {
        actual.x = x;
        actual.y = y;

        return true;
      }
    }
  }

  return false;
}

// 打印目标替代情况
void printResolution(
    const char *label,
    int index,
    float requestedX,
    float requestedY,
    float actualX,
    float actualY) {

  float offset = pointDistance(
      requestedX, requestedY,
      actualX, actualY
  );

  Serial.print(label);
  Serial.print(F(" #"));
  Serial.print(index);

  Serial.print(F(" requested="));
  printXY(requestedX, requestedY);

  Serial.print(F(" actual="));
  printXY(actualX, actualY);

  Serial.print(F(" offset_mm="));
  Serial.print(offset, 2);

  if (offset > 0.01f) {
    Serial.println(F(" ADJUSTED"));
  } else {
    Serial.println(F(" OK"));
  }
}

// =====================================================
// 13. 平滑关节运动
// =====================================================

bool moveJointsSmooth(const int goal[4]) {
  int start[4];
  int maxDelta = 0;

  for (int i = 0; i < 4; i++) {
    if (!inServoRange(goal[i])) {
      Serial.print(F("ERR SERVO LIMIT J"));
      Serial.println(i + 1);

      return false;
    }

    start[i] = currentAngle[i];

    int delta = abs(goal[i] - start[i]);

    if (delta > maxDelta) {
      maxDelta = delta;
    }
  }

  if (maxDelta == 0) {
    return true;
  }

  for (int step = 1; step <= maxDelta; step++) {
    for (int j = 0; j < 4; j++) {
      float angle =
          start[j]
          + (float)(goal[j] - start[j])
          * step / maxDelta;

      writeServo(
          j == 0 ? BASE_CH :
          j == 1 ? SHOULDER_CH :
          j == 2 ? ELBOW_CH :
                   AUX_CH,
          angle
      );
    }

    delay(moveDelayMs);
  }

  for (int i = 0; i < 4; i++) {
    currentAngle[i] = goal[i];
  }

  return true;
}

void homePosition() {
  const int a[4] = {90, 90, 90, 90};

  if (moveJointsSmooth(a)) {
    Serial.println(F("HOME OK"));
  }
}

// =====================================================
// 14. 末端 XYZ 移动
// =====================================================

bool moveXYZ(float x, float y, float z) {
  int a[4];

  if (!getServoTargets(x, y, z, a)) {
    Serial.print(F("ERR UNREACHABLE XYZ "));
    Serial.print(x, 2);
    Serial.print(',');
    Serial.print(y, 2);
    Serial.print(',');
    Serial.println(z, 2);

    return false;
  }

  Serial.print(F("MOVE XYZ "));
  Serial.print(x, 2);
  Serial.print(',');
  Serial.print(y, 2);
  Serial.print(',');
  Serial.print(z, 2);

  Serial.print(F(" SERVO "));
  for (int i = 0; i < 4; i++) {
    Serial.print(a[i]);
    Serial.print(i == 3 ? '\n' : ',');
  }

  return moveJointsSmooth(a);
}

// =====================================================
// 15. 吸取后先抬升，再水平搬运
// =====================================================
//
// 核心顺序：
// 1. 源点上方安全平面
// 2. 垂直下降到抓取高度
// 3. 夹头闭合 + 真空泵 ON
// 4. 在同一 XY 垂直抬升到安全平面
// 5. 保持安全高度，水平移动到放置点上方
// 6. 垂直下降
// 7. 真空泵 OFF + 夹头打开
// 8. 垂直抬升离开放置区域
//
bool pickAndPlace(
    float sx,
    float sy,
    float dx,
    float dy) {

  Serial.println(F("STEP 1: SOURCE SAFE HEIGHT"));

  if (!moveXYZ(sx, sy, Z_SAFE)) {
    Serial.println(F("STOP: SOURCE SAFE MOVE FAILED"));
    return false;
  }

  Serial.println(F("STEP 2: DESCEND TO PICK"));

  if (!moveXYZ(sx, sy, Z_PICK)) {
    Serial.println(F("STOP: PICK DESCENT FAILED"));
    return false;
  }

  Serial.println(F("STEP 3: GRAB"));

  grab();

  Serial.println(F("STEP 4: VERTICAL LIFT"));
  Serial.println(F("Lift at same XY before horizontal travel"));

  // 关键安全步骤：抬升不成功就禁止继续水平搬运
  if (!moveXYZ(sx, sy, Z_SAFE)) {
    Serial.println(F("STOP: LIFT FAILED, DO NOT TRAVEL"));
    return false;
  }

  Serial.println(F("STEP 5: HORIZONTAL TRAVEL AT SAFE Z"));

  if (!moveXYZ(dx, dy, Z_SAFE)) {
    Serial.println(F("STOP: PLACE SAFE MOVE FAILED"));
    return false;
  }

  Serial.println(F("STEP 6: DESCEND TO PLACE"));

  if (!moveXYZ(dx, dy, Z_PLACE)) {
    Serial.println(F("STOP: PLACE DESCENT FAILED"));
    return false;
  }

  Serial.println(F("STEP 7: RELEASE"));

  releaseObject();

  Serial.println(F("STEP 8: RETRACT VERTICALLY"));

  if (!moveXYZ(dx, dy, Z_SAFE)) {
    Serial.println(F("STOP: RETRACT FAILED"));
    return false;
  }

  Serial.println(F("PICK_PLACE COMPLETE"));

  return true;
}

// =====================================================
// 16. 执行 B 字形排列
// =====================================================

void runB() {
  if (targetCount <= 0) {
    Serial.println(F("ERR NO TARGETS"));
    return;
  }

  Serial.println(F("RUNB PREFLIGHT"));

  // 先检查并解析所有放置点，避免运行中途才发现不可达。
  for (int i = 0; i < targetCount; i++) {
    PointXY actual;

    bool ok = findNearestReachableXY(
        B_POINTS[i][0],
        B_POINTS[i][1],
        Z_PLACE,
        Z_SAFE,
        actual
    );

    if (!ok) {
      Serial.print(F("ERR NO NEARBY REACHABLE B POINT #"));
      Serial.println(i + 1);

      Serial.println(F("RUNB ABORTED BEFORE MOTION"));
      return;
    }

    actualBPoints[i] = actual;

    printResolution(
        "B_POINT",
        i + 1,
        B_POINTS[i][0],
        B_POINTS[i][1],
        actual.x,
        actual.y
    );
  }

  // 再检查所有源点；TARGET 命令录入时也已检查过。
  for (int i = 0; i < targetCount; i++) {
    if (!isXYReachableAtHeights(
          targets[i].actualX,
          targets[i].actualY,
          Z_PICK,
          Z_SAFE)) {

      Serial.print(F("ERR SOURCE LOST REACHABILITY #"));
      Serial.println(i + 1);

      Serial.println(F("RUNB ABORTED BEFORE MOTION"));
      return;
    }
  }

  Serial.println(F("RUNB START"));

  for (int i = 0; i < targetCount; i++) {
    Serial.print(F("OBJECT #"));
    Serial.println(i + 1);

    // 串口再次输出本次使用的源坐标与放置坐标
    Serial.print(F("PICK_ACTUAL="));
    printXY(
        targets[i].actualX,
        targets[i].actualY
    );
    Serial.println();

    Serial.print(F("PLACE_ACTUAL="));
    printXY(
        actualBPoints[i].x,
        actualBPoints[i].y
    );
    Serial.println();

    bool ok = pickAndPlace(
        targets[i].actualX,
        targets[i].actualY,
        actualBPoints[i].x,
        actualBPoints[i].y
    );

    if (!ok) {
      Serial.println(F("RUNB STOPPED: MOTION ERROR"));

      // 运动失败时不继续下一个物体
      return;
    }
  }

  Serial.println(F("RUNB COMPLETE"));
}

// =====================================================
// 17. 串口命令
// =====================================================

void printHelp() {
  Serial.println(F("Commands:"));

  Serial.println(F("HELP"));
  Serial.println(F("STATUS"));
  Serial.println(F("HOME"));

  Serial.println(F("A1 90 / A2 90 / A3 90 / A4 90"));
  Serial.println(F("ALL 90 90 90 90"));

  Serial.println(F("OPEN"));
  Serial.println(F("CLOSE"));
  Serial.println(F("GRAB"));
  Serial.println(F("RELEASE"));

  Serial.println(F("VAC ON"));
  Serial.println(F("VAC OFF"));

  Serial.println(F("TARGET x y"));
  Serial.println(F("CLEAR"));
  Serial.println(F("RUNB"));

  Serial.println(F("SPEED 8"));
}

void printStatus() {
  Serial.print(F("TARGET_COUNT="));
  Serial.println(targetCount);

  Serial.print(F("CURRENT_SERVO="));

  for (int i = 0; i < 4; i++) {
    Serial.print(currentAngle[i]);
    Serial.print(i == 3 ? '\n' : ',');
  }

  Serial.print(F("TOOL_LENGTH_MM="));
  Serial.println(TOOL_LENGTH_MM, 2);

  Serial.print(F("SAFE_Z_MM="));
  Serial.println(Z_SAFE, 2);
}

void handleCommand(String line) {
  line.trim();

  if (line.length() == 0) {
    return;
  }

  char buf[160];

  line.toCharArray(buf, sizeof(buf));

  char *argv[8];
  int argc = 0;

  char *tok = strtok(buf, " \t,");

  while (tok != NULL && argc < 8) {
    argv[argc++] = tok;
    tok = strtok(NULL, " \t,");
  }

  if (argc == 0) {
    return;
  }

  String cmd = String(argv[0]);
  cmd.toUpperCase();

  // ---------------- HELP ----------------
  if (cmd == "HELP") {
    printHelp();
  }

  // ---------------- STATUS ----------------
  else if (cmd == "STATUS") {
    printStatus();
  }

  // ---------------- HOME ----------------
  else if (cmd == "HOME") {
    homePosition();
  }

  // ---------------- OPEN ----------------
  else if (cmd == "OPEN") {
    openGripper();
  }

  // ---------------- CLOSE ----------------
  else if (cmd == "CLOSE") {
    closeGripper();
  }

  // ---------------- GRAB ----------------
  else if (cmd == "GRAB") {
    grab();
  }

  // ---------------- RELEASE ----------------
  else if (cmd == "RELEASE") {
    releaseObject();
  }

  // ---------------- VAC ----------------
  else if (cmd == "VAC" && argc >= 2) {
    String v = String(argv[1]);
    v.toUpperCase();

    if (v == "ON") {
      vacuumOn();
    }
    else if (v == "OFF") {
      vacuumOff();
    }
    else {
      Serial.println(F("ERR USE VAC ON/OFF"));
    }
  }

  // ---------------- SPEED ----------------
  else if (cmd == "SPEED" && argc >= 2) {
    moveDelayMs = constrain(atoi(argv[1]), 2, 30);

    Serial.print(F("MOVE_DELAY_MS="));
    Serial.println(moveDelayMs);
  }

  // ---------------- ALL ----------------
  else if (cmd == "ALL" && argc >= 5) {
    int a[4];

    for (int i = 0; i < 4; i++) {
      a[i] = atoi(argv[i + 1]);
    }

    if (moveJointsSmooth(a)) {
      Serial.println(F("ALL OK"));
    }
  }

  // ---------------- A1/A2/A3/A4 ----------------
  else if (cmd.length() == 2 &&
           cmd.charAt(0) == 'A' &&
           argc >= 2) {

    int j = cmd.substring(1).toInt();

    if (j >= 1 && j <= 4) {
      int a[4];

      for (int i = 0; i < 4; i++) {
        a[i] = currentAngle[i];
      }

      a[j - 1] = atoi(argv[1]);

      if (moveJointsSmooth(a)) {
        Serial.print(F("JOINT "));
        Serial.print(j);
        Serial.println(F(" OK"));
      }
    }
  }

  // ---------------- TARGET ----------------
  else if (cmd == "TARGET" && argc >= 3) {
    if (targetCount >= 5) {
      Serial.println(F("ERR MAX 5 TARGETS"));
      return;
    }

    float requestedX = atof(argv[1]);
    float requestedY = atof(argv[2]);

    PointXY actual;

    bool ok = findNearestReachableXY(
        requestedX,
        requestedY,
        Z_PICK,
        Z_SAFE,
        actual
    );

    if (!ok) {
      Serial.print(F("ERR NO NEARBY REACHABLE TARGET "));
      printXY(requestedX, requestedY);
      Serial.println();

      Serial.println(F("TARGET REJECTED"));
      return;
    }

    targets[targetCount].requestedX = requestedX;
    targets[targetCount].requestedY = requestedY;

    targets[targetCount].actualX = actual.x;
    targets[targetCount].actualY = actual.y;

    targetCount++;

    // 原坐标、替代坐标和偏移距离都通过串口输出
    printResolution(
        "TARGET",
        targetCount,
        requestedX,
        requestedY,
        actual.x,
        actual.y
    );
  }

  // ---------------- CLEAR ----------------
  else if (cmd == "CLEAR") {
    targetCount = 0;

    Serial.println(F("TARGETS CLEARED"));
  }

  // ---------------- RUNB ----------------
  else if (cmd == "RUNB") {
    runB();
  }

  else {
    Serial.println(F("ERR UNKNOWN COMMAND"));
    printHelp();
  }
}

// =====================================================
// 18. 初始化
// =====================================================

void setup() {
  Serial.begin(115200);

  inputLine.reserve(160);

  pinMode(VACUUM_PIN, OUTPUT);
  digitalWrite(VACUUM_PIN, LOW);

  Wire.begin();

  pwm.begin();
  pwm.setPWMFreq(50);

  delay(300);

  // 初始位置只是假定值，实际机械臂上电后要低速校准
  writeServo(BASE_CH, 90);
  writeServo(SHOULDER_CH, 90);
  writeServo(ELBOW_CH, 90);
  writeServo(AUX_CH, 90);

  writeServo(GRIPPER_CH, GRIP_OPEN_DEG);

  Serial.println(F("ARM READY"));
  Serial.println(F("WARNING: CALIBRATE SERVO OFFSETS BEFORE AUTO RUN"));
  Serial.println(F("WARNING: VERIFY TOOL LENGTH L"));
  printHelp();
}

// =====================================================
// 19. 主循环：兼容 LF / CRLF / CR
// =====================================================

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    if (c == '\r' || c == '\n') {
      if (inputLine.length() > 0) {
        handleCommand(inputLine);
        inputLine = "";
      }
    }
    else {
      if (inputLine.length() < 150) {
        inputLine += c;
      }
      else {
        inputLine = "";

        Serial.println(F("ERR COMMAND TOO LONG"));
      }
    }
  }
}