// 최대 입력 문자 수
const unsigned int MAX_INPUT = 15;

// 핀 번호 변수
const int STEERING_1 = 3;
const int STEERING_2 = 2;
const int FORWARD_RIGHT_1 = 4;
const int FORWARD_RIGHT_2 = 5;
const int FORWARD_LEFT_1 = 6;
const int FORWARD_LEFT_2 = 7;
const int POT = A0;

// ==========================================================
// 조향 설정
// ==========================================================

// 목표값에서 멀 때 사용하는 조향 속도
const int STEERING_SPEED_FAST = 80;

// 목표값 근처에서 사용하는 조향 속도
const int STEERING_SPEED_SLOW = 45;

// 목표값과의 오차가 이 값 이내이면 저속 조향
const int STEERING_SLOW_RANGE = 30;

// 목표값 주변에서 조향 모터 정지
const int STEERING_POT_TOLERANCE = 10;

// 정지 후 오차가 이 값보다 커질 때만 다시 조향
const int STEERING_RESTART_TOLERANCE = 16;

// 가변저항 보정값
const int resistance_most_left = 648;
const int resistance_center = 453;
const int resistance_most_right = 265;

// 조향 최대 단계 수
const int MAX_STEERING_STEP = 7;

// 제어 상태 변수
int angle = 0;
int resistance = 0;
int mapped_resistance = 0;
int target_resistance = resistance_center;

int left_speed = 0;
int right_speed = 0;

bool steeringHolding = false;

// 명령 주기 제한 변수
unsigned long lastCommandTime = 0;
const unsigned int COMMAND_INTERVAL = 20;

// 함수 선언
void steerRight(int speed);
void steerLeft(int speed);
void maintainSteering();
int readPotentiometerAverage();
int getTargetResistance(int steeringStep);
void setLeftMotorSpeed(int speed);
void setRightMotorSpeed(int speed);
void processIncomingByte(const byte inByte);
void processData(const char *data);

void setup() {
    Serial.begin(115200);

    pinMode(POT, INPUT);
    pinMode(STEERING_1, OUTPUT);
    pinMode(STEERING_2, OUTPUT);
    pinMode(FORWARD_RIGHT_1, OUTPUT);
    pinMode(FORWARD_RIGHT_2, OUTPUT);
    pinMode(FORWARD_LEFT_1, OUTPUT);
    pinMode(FORWARD_LEFT_2, OUTPUT);

    maintainSteering();
    setLeftMotorSpeed(0);
    setRightMotorSpeed(0);
}

void loop() {
    unsigned long currentTime = millis();

    while (Serial.available() > 0) {
        processIncomingByte(Serial.read());
    }

    if (currentTime - lastCommandTime >= COMMAND_INTERVAL) {
        resistance = readPotentiometerAverage();
        target_resistance = getTargetResistance(angle);

        if (resistance >= resistance_center) {
            mapped_resistance = map(
                resistance,
                resistance_center,
                resistance_most_left,
                0,
                -MAX_STEERING_STEP
            );
        } else {
            mapped_resistance = map(
                resistance,
                resistance_center,
                resistance_most_right,
                0,
                MAX_STEERING_STEP
            );
        }

        mapped_resistance = constrain(
            mapped_resistance,
            -MAX_STEERING_STEP,
            MAX_STEERING_STEP
        );

        int steeringError = target_resistance - resistance;
        int absoluteError = abs(steeringError);

        if (steeringHolding) {
            if (absoluteError <= STEERING_RESTART_TOLERANCE) {
                maintainSteering();
            } else {
                steeringHolding = false;
            }
        }

        if (!steeringHolding) {
            if (absoluteError <= STEERING_POT_TOLERANCE) {
                maintainSteering();
                steeringHolding = true;
            } else {
                int steeringSpeed;

                if (absoluteError <= STEERING_SLOW_RANGE) {
                    steeringSpeed = STEERING_SPEED_SLOW;
                } else {
                    steeringSpeed = STEERING_SPEED_FAST;
                }

                bool adcIncreasesTowardLeft =
                    resistance_most_left > resistance_most_right;

                if (adcIncreasesTowardLeft) {
                    if (resistance < target_resistance) {
                        steerLeft(steeringSpeed);
                    } else {
                        steerRight(steeringSpeed);
                    }
                } else {
                    if (resistance > target_resistance) {
                        steerLeft(steeringSpeed);
                    } else {
                        steerRight(steeringSpeed);
                    }
                }
            }
        }

        setLeftMotorSpeed(left_speed);
        setRightMotorSpeed(right_speed);

        lastCommandTime = currentTime;
    }
}

int readPotentiometerAverage() {
    long total = 0;

    for (int i = 0; i < 10; i++) {
        total += analogRead(POT);
        delayMicroseconds(500);
    }

    return total / 10;
}

int getTargetResistance(int steeringStep) {
    steeringStep = constrain(
        steeringStep,
        -MAX_STEERING_STEP,
        MAX_STEERING_STEP
    );

    if (steeringStep == 0) {
        return resistance_center;
    }

    if (steeringStep < 0) {
        return map(
            steeringStep,
            -MAX_STEERING_STEP,
            0,
            resistance_most_left,
            resistance_center
        );
    }

    return map(
        steeringStep,
        0,
        MAX_STEERING_STEP,
        resistance_center,
        resistance_most_right
    );
}

void steerRight(int speed) {
    analogWrite(STEERING_1, speed);
    analogWrite(STEERING_2, 0);
}

void steerLeft(int speed) {
    analogWrite(STEERING_1, 0);
    analogWrite(STEERING_2, speed);
}

void maintainSteering() {
    analogWrite(STEERING_1, 0);
    analogWrite(STEERING_2, 0);
}

void setLeftMotorSpeed(int speed) {
    if (speed > 0) {
        analogWrite(FORWARD_LEFT_1, speed);
        analogWrite(FORWARD_LEFT_2, 0);
    } else {
        analogWrite(FORWARD_LEFT_1, 0);
        analogWrite(FORWARD_LEFT_2, (-1) * speed);
    }
}

void setRightMotorSpeed(int speed) {
    if (speed > 0) {
        analogWrite(FORWARD_RIGHT_1, speed);
        analogWrite(FORWARD_RIGHT_2, 0);
    } else {
        analogWrite(FORWARD_RIGHT_1, 0);
        analogWrite(FORWARD_RIGHT_2, (-1) * speed);
    }
}

void processIncomingByte(const byte inByte) {
    static char input_line[MAX_INPUT];
    static unsigned int input_pos = 0;

    switch (inByte) {
        case '\n':
            input_line[input_pos] = '\0';
            processData(input_line);
            input_pos = 0;
            break;

        case '\r':
            break;

        default:
            if (input_pos < (MAX_INPUT - 1)) {
                input_line[input_pos++] = inByte;
            }
            break;
    }
}

void processData(const char *data) {
    int sIndex = -1;
    int lIndex = -1;
    int rIndex = -1;

    for (int i = 0; data[i] != '\0'; i++) {
        if (data[i] == 's') {
            sIndex = i;
        } else if (data[i] == 'l') {
            lIndex = i;
        } else if (data[i] == 'r') {
            rIndex = i;
        }
    }

    if (
        sIndex != -1
        && lIndex != -1
        && rIndex != -1
    ) {
        int newAngle = atoi(data + sIndex + 1);
        int newLeftSpeed = atoi(data + lIndex + 1);
        int newRightSpeed = atoi(data + rIndex + 1);

        if (
            newAngle != angle
            || newLeftSpeed != left_speed
            || newRightSpeed != right_speed
        ) {
            angle = newAngle;
            left_speed = newLeftSpeed;
            right_speed = newRightSpeed;

            angle = constrain(
                angle,
                -MAX_STEERING_STEP,
                MAX_STEERING_STEP
            );
        }
    }
}
