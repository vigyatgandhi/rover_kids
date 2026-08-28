// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Vigyat Gandhi
// This file is part of Rover.
// Rover is free software: you can redistribute it and/or modify it under
// the terms of the GNU General Public License as published by the Free
// Software Foundation, either version 3 of the License, or (at your
// option) any later version. See LICENSE in this repository for details.

// ============================================================
//  ROVER — a robot car you drive with a game controller or a TV remote.
//  Full guide: ROVER_KIDS.md
//
//  Arduino IDE: Tools > Board = Raspberry Pi Pico 2 W, and
//               Tools > IP/Bluetooth Stack = any "Bluetooth" choice.
//
//  GP8, GP9   left motor    GP20 left button (connect)   GP22 buzzer
//  GP10, GP11 right motor   GP21 right button (test)     GP18 lights
//  GP2, GP3   distance sensor (Grove 1)   GP0, GP1 screen (Grove 2)
//
//  How a push on a stick reaches the wheels:
//    the Bluetooth library hands us a message from the controller
//      -> readGamepad() or readRemoteKeys() turns it into two numbers,
//         wantedSpeed and wantedTurn
//      -> driveTheRover() runs the safety checks, then splits those two
//         numbers into a speed for the left wheel and one for the right
//      -> updateMotors() eases the real motor power towards those speeds
//         and writes it to the pins.
//  wantedSpeed and wantedTurn are the ONLY things that move the wheels, which
//  is why the driving code never asks which controller you are holding.
// ============================================================
#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_GFX.h>
#include <Adafruit_NeoPixel.h>
#include <BluetoothHIDMaster.h>

// ============ CHANGE THESE TO CHANGE HOW IT DRIVES ============
const int TOP_SPEED        = 255;  // 255 is flat out. Try 150 for a calmer rover.
const int SLOWEST_SPEED    = 50;   // any lower and the motors hum without turning
const int SMOOTH_START     = 10;   // power change allowed every 10 ms. Bigger = jerkier.
const int STICK_WOBBLE     = 5;   // ignore this much wobble near a stick's middle
const int ARROW_KEY_SPEED  = 600;  // out of 1000, for the arrow keys and the d-pad
const int LIGHT_BRIGHTNESS = 53;   // 0 is off, 255 is dazzling
const int START_SLOWING_MM = 900;  // start easing off when a wall is this close
const int STOP_MM          = 100;  // be fully stopped by the time it is this close
const bool FLIP_STICK_DIRECTION = true;  // a stick's numbers get SMALLER as you push it
                                         // forward, so we flip them. If forward drives
                                         // you backwards, make this false.
// ============ LOGGING — numbers you can put in a spreadsheet ============
// The rover can print a line of numbers separated by commas. Save those lines to a file
// ending in .csv, open it in a spreadsheet, and you can draw a graph of your driving.
const bool LOG_TO_SERIAL = true;                // make this false for a quiet rover
const unsigned long LOG_WHILE_BUSY_MS = 1000;   // a line a second while something happens
const unsigned long LOG_WHEN_IDLE_MS  = 10000;  // a slow "still here" line when parked
const int LOG_DISTANCE_STEP_MM = 20;   // the sensor's reading wobbles by a few millimetres
                                       // every time it looks. Anything smaller than this
                                       // is that wobble, not something really moving.
const int LOG_HEADER_EVERY = 25;       // print the column names again after this many lines

// ============ SAFETY NUMBERS — ask a grown-up first ============
// Each of these decides how quickly the rover gives up and stops when nobody is in
// control of it any more. Making one bigger means more driving with nobody steering.
const unsigned long STOP_IF_QUIET_MS = 700;  // heard nothing from the controller for this
                                             // long? Stop. A quiet controller must never
                                             // leave the wheels running.
const unsigned long KEY_HOLD_MS = 10000;       // longest a held arrow key drives for: a net
                                             // for a lost "let go" message, not the normal
                                             // stop. Keep it under STOP_IF_QUIET_MS.
const int EMERGENCY_STOP_BUTTON = 2;   // gamepad button numbers, counting from 0. Stop is
const int HORN_BUTTON           = 4;   // on 2: the only one never pressed by accident.

// ============ WHICH PIN IS WHAT — only if you rewire ============
const int LEFT_MOTOR_FORWARD = 8,   LEFT_MOTOR_BACKWARD = 9;
const int RIGHT_MOTOR_FORWARD = 10, RIGHT_MOTOR_BACKWARD = 11;
const int CONNECT_BUTTON_PIN = 20,  TEST_BUTTON_PIN = 21;
const int BUZZER_PIN = 22,          LIGHTS_PIN = 18;

// ============ NAMES FOR THINGS ============
// These sit up here because the Arduino IDE copies every function's first line to the
// top of the file, so anything a function mentions has to exist by now.
const int LEFT = 0, RIGHT = 1;
const int NOTHING_IN_THE_WAY = 9999;         // millimetres, meaning "I can see nothing"
const int DO_NOTHING = 0, GO_FORWARD = 1, GO_BACKWARD = 2, TURN_LEFT = 3,   // jobs a
          TURN_RIGHT = 4, STOP_EVERYTHING = 5, HONK = 6;    // button can be given
const int KEYBOARD_PAGE = 0, MEDIA_PAGE = 1; // remotes use two "pages" of buttons
struct RemoteButton { int page; int code; int action; const char *name; };
const int RADIO_STARTING = 0, LOOKING_FOR_CONTROLLER = 1,  // how far the search has got
          CONTROLLER_CONNECTED = 2;
const int NO_CONTROLLER_YET = 0, GAMEPAD = 1, TV_REMOTE = 2;   // and what answered it

// ============ WHAT THE ROVER KEEPS TRACK OF ============
int wantedSpeed = 0;                      // -1000 full reverse .. +1000 full forward
int wantedTurn  = 0;                      // -1000 hard left    .. +1000 hard right
unsigned long lastCommandAt = 0;          // when the controller last told us anything
int  distanceAhead  = NOTHING_IN_THE_WAY; // millimetres
int  bluetoothState = RADIO_STARTING;
int  searchAttempts = 0;                  // only used to keep the search quiet-ish
int  controllerKind = NO_CONTROLLER_YET;
bool distanceSensorWorks = false, screenWorks = false;
bool emergencyStopIsOn = false, motorTestRunning = false;
unsigned long lastLogAt = 0;              // when the last line of numbers was printed
int  lastLoggedDistance = 0;              // the distance in that line, to spot real change
int  logLinesSinceHeader = 9999;          // starts huge so the header prints before line 1
// When each job last ran. loop() spaces its jobs out with these instead of using delay(),
// which would freeze the whole rover, safety checks included.
unsigned long lastMotorStepAt = 0, lastDistanceReadAt = 0, lastLightsAt = 0;
unsigned long lastScreenAt = 0, lastTestStepAt = 0, radioWaitAt = 0;

Adafruit_SSD1306   screen(128, 64, &Wire, -1);
Adafruit_VL53L0X   distanceSensor;
Adafruit_NeoPixel  lights(2, LIGHTS_PIN, NEO_GRB + NEO_KHZ800);
BluetoothHIDMaster bluetooth;

// What the controller has told us. "volatile" means another part of the program can change
// this behind our back, so the compiler must not keep a stale copy of it.
volatile int rawLeftX = 128, rawLeftY = 128, rawRightX = 128, rawRightY = 128;
volatile int rawDpad = 15, unknownKeyCode = 0;        // dpad 15 means "not pressed"
volatile unsigned long rawButtons = 0, forwardHeldUntil = 0, backHeldUntil = 0;
volatile unsigned long leftHeldUntil = 0, rightHeldUntil = 0;
volatile bool gamepadSentSomethingNew = false, sawGamepad = false, sawKeyPress = false;
volatile bool emergencyStopPressed = false, hornPressed = false;
volatile bool unknownKeyWasMedia = false, unknownKeyIsNew = false;

// ============ THE BUZZER ============
// beep() starts a note and remembers when to stop it, so beeping never holds the rover
// up. A new beep simply replaces whatever was playing.
unsigned long beepEndsAt = 0;
void beep(int pitch, int howLongMs) {
    tone(BUZZER_PIN, pitch);
    beepEndsAt = millis() + howLongMs;
}

void stopBeepWhenDone(unsigned long now) {
    if (beepEndsAt == 0) return;              // nothing is playing
    // The (long) turns the subtraction into a signed number, so this still works
    // when the clock rolls over. Comparing the two times directly would not.
    bool timeIsUp = (long)(now - beepEndsAt) >= 0;
    if (timeIsUp) {
        noTone(BUZZER_PIN);
        beepEndsAt = 0;
    }
}
void beepHello()   { beep(1500, 150); }   // different pitches, so you can tell what
void beepGoodbye() { beep(500, 250); }    // happened without having to look
void beepAlarm()   { beep(1800, 300); }

// ============ THE TWO COLOUR LIGHTS ============
// They show the room ahead: red means touching, blue means metres away. Each row is one
// 125 mm step, holding how much red, green and blue to mix, 0 to 255. Change a row and
// that distance changes colour — the easiest thing in the file to play with.
const int DISTANCE_COLOURS[16][3] = {
    {255,0,0},   {255,40,0},  {255,80,0},  {255,120,0},   // red to orange
    {255,165,0}, {255,200,0}, {255,235,0}, {200,255,0},    // amber to yellow
    {140,255,0}, {70,255,0},  {0,255,0},   {0,255,90},     // yellow to green
    {0,255,180}, {0,190,255}, {0,110,255}, {0,0,255}       // cyan to blue
};
int lastRed = 0, lastGreen = 0, lastBlue = 0;
void setLights(int red, int green, int blue) {
    lights.setPixelColor(0, lights.Color(red, green, blue));
    lights.setPixelColor(1, lights.Color(red, green, blue));
    lights.show();
    lastRed   = red;
    lastGreen = green;
    lastBlue  = blue;
}
void updateLights(unsigned long now) {
    if (now - lastLightsAt < 100) return;
    lastLightsAt = now;
    int row = distanceAhead / 125;
    if (row > 15) row = 15;                // anything past 2 m gets the last row
    int red = 0, green = 0, blue = 0;      // no sensor means lights off, so "I cannot see"
    if (distanceSensorWorks) {             // looks different from "all clear"
        red   = DISTANCE_COLOURS[row][0];
        green = DISTANCE_COLOURS[row][1];
        blue  = DISTANCE_COLOURS[row][2];
    }
    // Only redraw on a real change: talking to the lights briefly holds up everything else.
    if (red != lastRed || green != lastGreen || blue != lastBlue) setLights(red, green, blue);
}

// ============ THE MOTORS ============
// Each motor has two pins: power one to go forwards, the other to go backwards, neither
// to stop.  IMPORTANT RULE: only ever analogWrite() these pins, never digitalWrite().
// Mixing the two can leave a pin stuck in the wrong mode, and then a "stop" might not
// really stop the wheels.
int wantedMotorPower[2] = { 0, 0 };    // -1000..+1000, what we are asking for
int motorPower[2]       = { 0, 0 };    // -255..+255, what we are really giving

void driveOneMotor(int forwardPin, int backwardPin, int power) {
    if (power > 0) {
        analogWrite(forwardPin, power);       // forwards
        analogWrite(backwardPin, 0);
    } else if (power < 0) {
        analogWrite(forwardPin, 0);
        analogWrite(backwardPin, -power);     // backwards, so flip the sign
    } else {
        analogWrite(forwardPin, 0);           // stop: neither pin powered
        analogWrite(backwardPin, 0);
    }
}
void sendPowerToMotors() {
    driveOneMotor(LEFT_MOTOR_FORWARD, LEFT_MOTOR_BACKWARD, motorPower[LEFT]);
    driveOneMotor(RIGHT_MOTOR_FORWARD, RIGHT_MOTOR_BACKWARD, motorPower[RIGHT]);
}
// Every safety stop calls THIS one, because it cuts the power to the pins immediately.
// Setting wantedMotorPower to zero would only ask the smooth-start ramp to wind down:
// a fifth of a second of coasting, at exactly the moments when nobody is holding the rover.
void stopMotorsNow() {
    wantedMotorPower[LEFT]  = 0;
    wantedMotorPower[RIGHT] = 0;
    motorPower[LEFT]  = 0;
    motorPower[RIGHT] = 0;
    sendPowerToMotors();
}
// Speeds run -1000..+1000 because that is easy to think about; the chip wants 0..255.
// Anything above zero is lifted to SLOWEST_SPEED, or the motor would only hum.
int speedToMotorPower(int speed) {
    if (speed == 0) return 0;
    int power = min(TOP_SPEED, (int)map(abs(speed), 1, 1000, SLOWEST_SPEED, TOP_SPEED));
    if (speed > 0) return power;
    return -power;
}
// Creep towards the power we want instead of jumping: kinder to the gearboxes, and to a
// battery the radio is sharing.
void updateMotors(unsigned long now) {
    if (now - lastMotorStepAt < 10) return;
    lastMotorStepAt = now;
    for (int side = LEFT; side <= RIGHT; side++) {
        int target = speedToMotorPower(wantedMotorPower[side]);
        if (motorPower[side] < target) motorPower[side] = min(target, motorPower[side] + SMOOTH_START);
        else                           motorPower[side] = max(target, motorPower[side] - SMOOTH_START);
    }
    sendPowerToMotors();
}

// ============ THE DISTANCE SENSOR ============
void readDistanceSensor(unsigned long now) {
    if (!distanceSensorWorks || now - lastDistanceReadAt < 100) return;
    lastDistanceReadAt = now;
    if (!distanceSensor.isRangeComplete()) return;
    int millimetres = distanceSensor.readRange();
    // 0, and anything past 8190, mean "I saw nothing at all" — the opposite of "something
    // is touching me". So we have to call it far, not near.
    if (millimetres == 0 || millimetres >= 8190) millimetres = NOTHING_IN_THE_WAY;
    distanceAhead = millimetres;
}
int distanceAheadInCentimetres() { return distanceAhead / 10; }

// How much of your forward speed you are allowed, as a percentage: 100 means go for it,
// 0 means a wall is right there. In between, forward speed fades out smoothly, so one
// number decides both the slowing down and the stopping. With no sensor, distanceAhead
// stays at NOTHING_IN_THE_WAY and this answers 100, so no special case has to be written.
int howMuchRoomAhead() {
    if (distanceAhead >= START_SLOWING_MM) return 100;
    if (distanceAhead <= STOP_MM) return 0;
    return (distanceAhead - STOP_MM) * 100 / (START_SLOWING_MM - STOP_MM);
}

// ============ WHICH REMOTE BUTTON DOES WHAT ============
// 0x means the number is written in hex (base 16) — just how these codes are always
// written down: 0x52 is 82 in ordinary counting.  To add a button of your own, plug the
// rover into a computer, open the Serial Monitor and press it: the rover prints any code
// it does not know, and you add a row here.
const RemoteButton REMOTE_BUTTONS[] = {
    // The keyboard page. These buttons DO tell us when you let go, which is the only
    // reason driving jobs are allowed here.
    { KEYBOARD_PAGE, 0x52,   GO_FORWARD,      "Up"     },
    { KEYBOARD_PAGE, 0x51,   GO_BACKWARD,     "Down"   },
    { KEYBOARD_PAGE, 0x50,   TURN_LEFT,       "Left"   },
    { KEYBOARD_PAGE, 0x4F,   TURN_RIGHT,      "Right"  },
    { KEYBOARD_PAGE, 0x58,   STOP_EVERYTHING, "Select" },
    { KEYBOARD_PAGE, 0x2C,   STOP_EVERYTHING, "Space"  },
    // The media page. WARNING: these tell us when they are pressed and NEVER when they are
    // released. So they may only be given a job that happens once and finishes. A driving
    // job here would start the rover and never let go of it, so never put GO_FORWARD,
    // GO_BACKWARD, TURN_LEFT or TURN_RIGHT below this line.
    { MEDIA_PAGE,    0x0223, STOP_EVERYTHING, "Home"   },
    { MEDIA_PAGE,    0x00E2, HONK,            "Mute"   },
};
const int HOW_MANY_REMOTE_BUTTONS = sizeof(REMOTE_BUTTONS) / sizeof(REMOTE_BUTTONS[0]);

int whatDoesThisButtonDo(int page, int code) {
    for (int i = 0; i < HOW_MANY_REMOTE_BUTTONS; i++)
        if (REMOTE_BUTTONS[i].page == page && REMOTE_BUTTONS[i].code == code)
            return REMOTE_BUTTONS[i].action;
    return DO_NOTHING;
}

// ============ MESSAGES ARRIVING FROM THE CONTROLLER ============
// The Bluetooth library calls these itself the moment a packet lands, so they have to be
// quick: they write down what happened and loop() does the thinking. The nameless "void *"
// is a spare slot the library insists on; the odd type names are the library's too.
void gamepadReport(void *, int x, int y, int z, int rz, uint8_t dpadDirection, uint32_t buttons) {
    rawLeftX = x;
    rawLeftY = y;
    rawRightX = z;
    rawRightY = rz;
    rawDpad = dpadDirection;
    rawButtons = buttons;
    gamepadSentSomethingNew = true;
    sawGamepad = true;
}
void remoteKeyChanged(int page, int code, bool pressedDown) {
    sawKeyPress = true;
    unsigned long holdUntil = 0;
    if (pressedDown) holdUntil = millis() + KEY_HOLD_MS;
    switch (whatDoesThisButtonDo(page, code)) {
        case GO_FORWARD:      forwardHeldUntil = holdUntil; break;
        case GO_BACKWARD:     backHeldUntil    = holdUntil; break;
        case TURN_LEFT:       leftHeldUntil    = holdUntil; break;
        case TURN_RIGHT:      rightHeldUntil   = holdUntil; break;
        case STOP_EVERYTHING: if (pressedDown) emergencyStopPressed = true; break;
        case HONK:            if (pressedDown) hornPressed = true; break;
        default:   // A button we have never met. Remember it so loop() can print it — that
                   // is how you find a new one's code. Printing in here is not safe,
                   // because this runs deep inside the Bluetooth library.
            if (pressedDown) { unknownKeyCode = code; unknownKeyWasMedia = (page == MEDIA_PAGE);
                               unknownKeyIsNew = true; }
            break;
    }
}
void arrowKeyPressed (void *, int code) { remoteKeyChanged(KEYBOARD_PAGE, code, true); }
void arrowKeyReleased(void *, int code) { remoteKeyChanged(KEYBOARD_PAGE, code, false); }
void mediaKeyPressed (void *, int code) { remoteKeyChanged(MEDIA_PAGE, code, true); }
void mediaKeyReleased(void *, int code) { remoteKeyChanged(MEDIA_PAGE, code, false); }

// ============ TWO ADVANCED HELPERS — ignore how these work ============
int leftX = 128, leftY = 128, rightX = 128, rightY = 128, dpad = 15;
unsigned long gamepadButtons = 0, buttonsLastTime = 0;
bool haveButtonStartingPoint = false;

// Bluetooth packets land in the middle of whatever the rover is doing, so we copy a whole
// gamepad report in one go, never half of one mixed up with half of the next.
void copyGamepadNumbers() {
    noInterrupts();
    leftX = rawLeftX;
    leftY = rawLeftY;
    rightX = rawRightX;
    rightY = rawRightY;
    dpad = rawDpad;
    gamepadButtons = rawButtons;
    gamepadSentSomethingNew = false;
    interrupts();
}
// "Is gamepad button 3 held down?" The pad squashes every button into one number: button 0
// counts 1, button 1 counts 2, button 2 counts 4, button 3 counts 8, doubling each time.
// "1UL << number" builds the value to look for.
bool buttonIsPressed(int buttonNumber)  { return (gamepadButtons  & (1UL << buttonNumber)) != 0; }
bool buttonWasPressed(int buttonNumber) { return (buttonsLastTime & (1UL << buttonNumber)) != 0; }

// ============ READING THE GAMEPAD ============
int dpadSpeed = 0, dpadTurn = 0;        // readDpad() fills these two in

// A stick reads 0..255 with 128 in the middle. Turn that into -1000..+1000, ignoring a
// little wobble near the middle so a resting stick really means stop.
int readStick(int raw) {
    int fromMiddle = raw - 128;
    if (abs(fromMiddle) <= STICK_WOBBLE) return 0;
    int travel = 127 - STICK_WOBBLE;
    if (fromMiddle > 0) return (fromMiddle - STICK_WOBBLE) * 1000 / travel;
    return (fromMiddle + STICK_WOBBLE) * 1000 / travel;
}
// The d-pad arrives as a direction: 0 is north, then clockwise in eighths. Anything above
// 7 (it sends 15) means nothing is being pressed.
void readDpad(int direction) {
    const int FORWARD_PART[8] = { +1, +1,  0, -1, -1, -1,  0, +1 };
    const int RIGHT_PART[8]   = {  0, +1, +1, +1,  0, -1, -1, -1 };
    dpadSpeed = 0;
    dpadTurn = 0;
    if (direction < 0 || direction > 7) return;
    dpadSpeed = FORWARD_PART[direction] * ARROW_KEY_SPEED;
    dpadTurn  = RIGHT_PART[direction] * ARROW_KEY_SPEED;
}
void readGamepad(unsigned long now) {
    copyGamepadNumbers();
    // Use whichever control you are moving: left stick, then right stick, then the d-pad.
    // Both sticks drive, so listening to only one would make the other feel broken.
    int speed = readStick(leftY), turn = readStick(leftX);
    if (speed == 0 && turn == 0) {
        speed = readStick(rightY);
        turn = readStick(rightX);
    }
    if (FLIP_STICK_DIRECTION) speed = -speed;
    if (speed == 0 && turn == 0) {
        readDpad(dpad);
        speed = dpadSpeed;
        turn = dpadTurn;
    }
    wantedSpeed = speed;
    wantedTurn = turn;
    lastCommandAt = now;
    // Buttons: notice the moment one goes down, not that it is being held. A pad's very
    // first report can already show some buttons pressed, so we take that report as our
    // starting point instead of assuming nothing is pressed. Assuming would make the rover
    // emergency-stop itself the instant you connect, and it would then look completely dead.
    if (!haveButtonStartingPoint) {
        buttonsLastTime = gamepadButtons;
        haveButtonStartingPoint = true;
    }
    if (buttonIsPressed(EMERGENCY_STOP_BUTTON) && !buttonWasPressed(EMERGENCY_STOP_BUTTON))
        emergencyStopPressed = true;
    if (buttonIsPressed(HORN_BUTTON) && !buttonWasPressed(HORN_BUTTON)) hornPressed = true;
    buttonsLastTime = gamepadButtons;
}

// ============ READING THE ARROW KEYS ============
// Press to start driving, let go to stop. KEY_HOLD_MS is only there in case the "let go"
// message goes missing on the way.
bool remoteWasDrivingLastTime = false;

// millis() counts up from switch-on and wraps back round to 0 after about 50 days.
// Subtracting first, instead of comparing two times, makes that harmless.
bool keyStillHeld(unsigned long heldUntil, unsigned long now) {
    if (heldUntil == 0) return false;
    return (long)(heldUntil - now) > 0;
}
void readRemoteKeys(unsigned long now) {
    int speed = 0, turn = 0;
    bool aKeyIsDown = false;
    if (keyStillHeld(forwardHeldUntil, now)) {
        speed += ARROW_KEY_SPEED;
        aKeyIsDown = true;
    }
    if (keyStillHeld(backHeldUntil, now)) {
        speed -= ARROW_KEY_SPEED;
        aKeyIsDown = true;
    }
    if (keyStillHeld(leftHeldUntil, now)) {
        turn  -= ARROW_KEY_SPEED;
        aKeyIsDown = true;
    }
    if (keyStillHeld(rightHeldUntil, now)) {
        turn  += ARROW_KEY_SPEED;
        aKeyIsDown = true;
    }
    // This reader and readGamepad() write the same two numbers, so each one only writes
    // when it really has something to say. A reader that wrote every time round the loop
    // would keep setting them back to zero and wipe out what the other one just asked for.
    // The single write on release still has to happen — that is how letting go of a key
    // reaches the wheels.
    if (aKeyIsDown) {
        wantedSpeed = speed;
        wantedTurn = turn;
        lastCommandAt = now;
        remoteWasDrivingLastTime = true;
    } else if (remoteWasDrivingLastTime) {
        wantedSpeed = 0;
        wantedTurn = 0;
        remoteWasDrivingLastTime = false;
    }
}

// ============ THE BUTTONS THAT DO ONE THING AND FINISH ============
void handleOneShotPresses() {
    bool stopWasPressed, hornWasPressed;
    noInterrupts();     // read them and wipe them in one breath, so no press is lost
    stopWasPressed = emergencyStopPressed;
    emergencyStopPressed = false;
    hornWasPressed = hornPressed;
    hornPressed = false;
    interrupts();
    if (hornWasPressed) beep(1500, 250);
    if (!stopWasPressed) return;
    emergencyStopIsOn = !emergencyStopIsOn;      // it is a switch, not a nudge
    if (emergencyStopIsOn) {
        stopMotorsNow();
        motorTestRunning = false;
    }
    beepAlarm();
    if (emergencyStopIsOn) Serial.println("EMERGENCY STOP. Press stop again, or hold the left button.");
    else Serial.println("Emergency stop is off.");
}

// ============ DRIVING ============
// The most important function in the file. Read it from the top: the safety checks come
// first, and only what survives all of them reaches the wheels.
void driveTheRover(unsigned long now) {
    // 1. No controller connected, or somebody hit emergency stop. Stop.
    if (bluetoothState != CONTROLLER_CONNECTED || emergencyStopIsOn) {
        stopMotorsNow();
        return;
    }

    // 2. The controller has gone quiet: flat battery, out of range, who knows. Either way
    //    we must not keep running the last thing it said. A link can look perfectly fine
    //    while the controller has stopped talking, so check 1 does not cover this at all.
    if (now - lastCommandAt > STOP_IF_QUIET_MS) {
        stopMotorsNow();
        return;
    }

    int speed = wantedSpeed, turn = wantedTurn;

    // 3. Ease off as a wall gets closer, stopping by the time we reach it. FORWARDS ONLY —
    //    reversing and turning keep full power, so you can always escape. Once forward is
    //    scaled to nothing, "forward and left" becomes a handy spin on the spot.
    if (speed > 0) speed = speed * howMuchRoomAhead() / 100;

    // 4. One joystick position becomes two wheel speeds: to turn right, the left wheel goes
    //    faster. If that asks for more than full power, shrink both by the same amount, so
    //    the turn keeps its shape instead of being chopped off.
    int left = speed + turn, right = speed - turn;
    int biggest = max(abs(left), abs(right));
    if (biggest > 1000) {
        left = left * 1000 / biggest;
        right = right * 1000 / biggest;
    }
    wantedMotorPower[LEFT] = left;
    wantedMotorPower[RIGHT] = right;
}

// ============ THE MOTOR TEST ============
// Nobody is steering during this, so it is deliberately slow and short, and always
// stoppable: tap the right button again, or hit emergency stop. It obeys the wall check
// too. The numbers are out of 1000.
const int TEST_LEFT[4]    = { 400, -400, -400, 400 };
const int TEST_RIGHT[4]   = { 400, -400, 400, -400 };
const char *TEST_NAMES[4] = { "forwards", "backwards", "spin left", "spin right" };
int motorTestStep = 0;

void runMotorTest(unsigned long now) {
    if (emergencyStopIsOn) {
        motorTestRunning = false;
        stopMotorsNow();
        return;
    }
    if (now - lastTestStepAt < 1000) return;
    lastTestStepAt = now;
    if (motorTestStep >= 4) {
        stopMotorsNow(); motorTestRunning = false; motorTestStep = 0;
        beep(1200, 200); Serial.println("Motor test finished.");
        return;
    }
    int left = TEST_LEFT[motorTestStep], right = TEST_RIGHT[motorTestStep];
    if (left > 0 && right > 0) {         // only the forwards step: obey the wall check
        left = left * howMuchRoomAhead() / 100;
        right = right * howMuchRoomAhead() / 100;
    }
    wantedMotorPower[LEFT] = left;
    wantedMotorPower[RIGHT] = right;
    Serial.print("Motor test: "); Serial.println(TEST_NAMES[motorTestStep]);
    motorTestStep++;
}

// ============ FINDING A CONTROLLER ============
// One search, about five seconds long. If nothing answers, the rover waits and tells you
// to press the left button. The search freezes everything else while it runs — no safety
// checks, no emergency stop — so the wheels are stopped before it starts. A rover moving
// during those five seconds would be a rover with no brakes.
void blinkStatusLight(void *) {          // the only sign of life during the search
    // Flash the little light while we are searching, so you can see it is trying.
    bool lightOn = (millis() / 250) % 2 == 0;
    if (lightOn) digitalWrite(LED_BUILTIN, HIGH);
    else         digitalWrite(LED_BUILTIN, LOW);
}
// Throw away everything the controller had told us. A key can go down, the link can die,
// and the "let go" never arrive — without this the rover drives off again the moment it
// reconnects. Emergency stop is deliberately NOT cleared: a stop must survive a reconnect.
void clearPendingControllerInput() {
    noInterrupts();
    forwardHeldUntil = 0; backHeldUntil = 0; leftHeldUntil = 0; rightHeldUntil = 0;
    emergencyStopPressed = false;
    hornPressed = false;
    sawGamepad = false;
    sawKeyPress = false;
    interrupts();
    wantedSpeed = 0;
    wantedTurn = 0;
    haveButtonStartingPoint = false;
    remoteWasDrivingLastTime = false;
    controllerKind = NO_CONTROLLER_YET;
}
void startLookingForController() {
    stopMotorsNow();
    clearPendingControllerInput();
    bluetoothState = LOOKING_FOR_CONTROLLER;
    searchAttempts = 0;
    beep(700, 90);
    Serial.println("Looking for a controller (about 5 seconds)...");
}
void updateBluetooth(unsigned long now) {
    if (bluetoothState == RADIO_STARTING) {
        if (bluetooth.hciRunning()) startLookingForController();
        else if (now - radioWaitAt > 8000) {
            // Beep as well as print: a fault you can only see on a computer is invisible
            // to somebody who has not got one with them.
            radioWaitAt = now;
            Serial.println("The radio has not started. Switch the rover off and on again.");
            beep(300, 400);
        }
    } else if (bluetoothState == LOOKING_FOR_CONTROLLER) {
        stopMotorsNow();                                       // belt and braces
        if (bluetooth.connectBLE(blinkStatusLight) && bluetooth.connected()) {
            bluetoothState = CONTROLLER_CONNECTED;
            lastCommandAt = millis();      // NOT now: the search ate five seconds
            digitalWrite(LED_BUILTIN, HIGH);
            beepHello(); Serial.println("Controller connected. Ready to drive!");
        } else {
            // Nothing answered, so look again straight away. The rover searches from the
            // moment it is switched on until a controller replies, which means there is
            // nothing to press to get going: switch the rover on, switch the controller
            // on, drive. Each search takes about five seconds, so the rover only notices
            // its own buttons in the gap between searches.
            stopMotorsNow();
            digitalWrite(LED_BUILTIN, LOW);
            searchAttempts++;
            if (searchAttempts % 6 == 1) {
                Serial.println("Still looking for a controller. Is it switched on?");
            }
        }
    } else if (bluetoothState == CONTROLLER_CONNECTED && !bluetooth.connected()) {
        stopMotorsNow(); clearPendingControllerInput();
        digitalWrite(LED_BUILTIN, LOW);
        beepGoodbye(); Serial.println("The controller disconnected.");
        startLookingForController();
    }
}
// Work out what answered, so only that one reader gets a say. Both readers write the same
// two numbers, so letting both run at once lets them undo each other's commands.
void learnWhatTheControllerIs() {
    if (controllerKind != NO_CONTROLLER_YET || bluetoothState != CONTROLLER_CONNECTED) return;
    if (sawGamepad) {
        controllerKind = GAMEPAD;
        Serial.println("That is a gamepad.");
    }
    else if (sawKeyPress) {
        controllerKind = TV_REMOTE;
        Serial.println("That is a remote.");
    }
}

// ============ THE TWO BUTTONS ON THE ROVER ITSELF ============
// Both are wired the upside-down way round: the pin reads HIGH normally and LOW while you
// press, because INPUT_PULLUP holds it high for us.
bool connectButtonWasDown = false, testButtonWasDown = false;    // both are set from the
unsigned long connectButtonPressedAt = 0, lastTestPressAt = 0;    // real pins in setup()
bool alreadyHandledThisHold = false;

void readConnectButton(unsigned long now) {
    if (bluetoothState == RADIO_STARTING) return;   // the radio is not awake yet
    bool isDown = (digitalRead(CONNECT_BUTTON_PIN) == LOW);
    if (isDown && !connectButtonWasDown) {
        connectButtonPressedAt = now;
        alreadyHandledThisHold = false;
    }
    // Held for a second and a half: start over. This is also the only way to clear an
    // emergency stop from the rover itself, so a rover that is stopped when the
    // controller's battery dies can still be freed without switching it off and on again.
    if (isDown && !alreadyHandledThisHold && now - connectButtonPressedAt >= 1500) {
        alreadyHandledThisHold = true;
        beep(600, 150);
        if (emergencyStopIsOn) {
            emergencyStopIsOn = false;
            Serial.println("Emergency stop cleared.");
        }
        if (bluetoothState == CONTROLLER_CONNECTED) bluetooth.disconnect();
        startLookingForController();
    }
    // A quick tap just answers back with a beep, so you can check the button works. The
    // search runs by itself, so there is nothing for a tap to start. The 30 ms is
    // "debouncing" — a switch's metal chatters for a millisecond as it closes, and one
    // press must not count as several.
    if (!isDown && connectButtonWasDown && !alreadyHandledThisHold
            && now - connectButtonPressedAt > 30) {
        beep(900, 60);
    }
    connectButtonWasDown = isDown;
}
void readTestButton(unsigned long now) {
    bool isDown = (digitalRead(TEST_BUTTON_PIN) == LOW);
    if (isDown && !testButtonWasDown && now - lastTestPressAt > 30) {
        lastTestPressAt = now;
        if (motorTestRunning) {
            motorTestRunning = false; stopMotorsNow(); beep(500, 150);
            Serial.println("Motor test stopped.");
        } else if (!emergencyStopIsOn) {
            motorTestRunning = true;
            motorTestStep = 0;
            lastTestStepAt = now - 1000;         // begin the first step straight away
            beep(1000, 80);
            Serial.println("Motor test starting. Tap the right button again to stop it.");
        }
    }
    testButtonWasDown = isDown;
}

// ============ TELLING YOU WHAT IS GOING ON ============
// ============ WRITING THE NUMBERS OUT ============
// One line looks like this:
//   time_ms,distance_mm,speed_allowed_pct,wanted_speed,wanted_turn,left_power,right_power,
//   stopped,connected
// The interesting pair is wanted_speed against left_power and right_power: the difference
// between them is the rover deciding it is not safe to go as fast as you asked.

void logNumber(int value) {
    Serial.print(value);
    Serial.print(",");
}

void printLogHeader() {
    Serial.println("time_ms,distance_mm,speed_allowed_pct,wanted_speed,wanted_turn,"
                   "left_power,right_power,stopped,connected");
    logLinesSinceHeader = 0;
}

void printLogLine(unsigned long now) {
    if (!LOG_TO_SERIAL) return;

    // Print often while there is something to see, and rarely when there is not, so the
    // ordinary messages further up the screen stay readable.
    bool wheelsTurning = (motorPower[LEFT] != 0) || (motorPower[RIGHT] != 0);
    bool distanceMoved = abs(distanceAhead - lastLoggedDistance) >= LOG_DISTANCE_STEP_MM;
    unsigned long waitFor = LOG_WHEN_IDLE_MS;
    if (wheelsTurning || distanceMoved) waitFor = LOG_WHILE_BUSY_MS;
    if (now - lastLogAt < waitFor) return;

    lastLogAt = now;
    lastLoggedDistance = distanceAhead;
    if (logLinesSinceHeader >= LOG_HEADER_EVERY) printLogHeader();
    logLinesSinceHeader++;

    // The clock counts higher than logNumber() can hold, so print it on its own.
    Serial.print(now);
    Serial.print(",");
    logNumber(distanceAhead);
    logNumber(howMuchRoomAhead());
    logNumber(wantedSpeed);
    logNumber(wantedTurn);
    logNumber(motorPower[LEFT]);
    logNumber(motorPower[RIGHT]);
    logNumber(emergencyStopIsOn);
    bool haveController = (bluetoothState == CONTROLLER_CONNECTED);
    Serial.println(haveController);      // last one, so no comma after it
}

void printUnknownKeys() {
    if (!unknownKeyIsNew) return;
    unknownKeyIsNew = false;
    Serial.print("I do not know that button. Its code is 0x"); Serial.print(unknownKeyCode, HEX);
    if (unknownKeyWasMedia) Serial.println(" on the media page.");
    else Serial.println(" on the keyboard page.");
    Serial.println("  Add a row to REMOTE_BUTTONS to give it a job.");
}
void updateScreen(unsigned long now) {
    if (!screenWorks || now - lastScreenAt < 200) return;
    lastScreenAt = now;
    screen.clearDisplay();
    screen.setTextSize(1); screen.setTextColor(SSD1306_WHITE);
    screen.setCursor(0, 0);
    if (emergencyStopIsOn) screen.print("EMERGENCY STOP");
    else if (motorTestRunning) screen.print("Testing motors");
    else if (bluetoothState == CONTROLLER_CONNECTED) screen.print("Ready to drive");
    else if (bluetoothState == LOOKING_FOR_CONTROLLER) screen.print("Looking for pad...");
    else screen.print("Starting up");
    screen.setCursor(0, 20);
    if (!distanceSensorWorks) screen.print("No distance sensor");
    else if (distanceAhead == NOTHING_IN_THE_WAY) screen.print("Ahead: clear");
    else {
        screen.print("Ahead: ");
        screen.print(distanceAheadInCentimetres());
        screen.print(" cm");
    }
    screen.setCursor(0, 40);        // only worth saying while it is holding you back
    if (howMuchRoomAhead() < 100) {
        screen.print("Max forward "); screen.print(howMuchRoomAhead()); screen.print("%");
    }
    screen.display();
}

// ============ THE START-UP CHECK ============
// Asks each part "are you there?" and says what it found. It deliberately does NOT spin
// the motors: a robot that lurches as you switch it on is dangerous and nobody is holding
// it yet. The motor test button is for that, when you are watching.
bool somethingIsAtAddress(TwoWire &bus, int address) {
    bus.beginTransmission(address);
    return bus.endTransmission() == 0;
}
void checkOurParts() {
    // Two separate two-wire buses; the pin numbers decide which bus a Grove socket is on,
    // it is not our choice. 0x29 and 0x3C are the addresses printed in each part's
    // instructions, in hex again: 41 and 60 in ordinary counting.
    Wire.setSDA(0);            // Grove 2 socket: the screen
    Wire.setSCL(1);
    Wire.begin();

    Wire1.setSDA(2);           // Grove 1 socket: the distance sensor
    Wire1.setSCL(3);
    Wire1.begin();
    distanceSensorWorks = somethingIsAtAddress(Wire1, 0x29);
    screenWorks = somethingIsAtAddress(Wire, 0x3C);
    if (screenWorks) screen.begin(SSD1306_SWITCHCAPVCC, 0x3C);
    if (distanceSensorWorks && !distanceSensor.begin(0x29, false, &Wire1)) {
        distanceSensorWorks = false;
        Serial.println("The distance sensor answered but would not start.");
    }
    if (distanceSensorWorks) {
        // Answering is not the same as working: a sensor that says hello but never measures
        // would let the rover drive flat out into walls and never mention it. So wait for
        // one real measurement before believing in it.
        distanceSensor.startRangeContinuous(100);
        unsigned long waitedFrom = millis();
        while (!distanceSensor.isRangeComplete()) {
            if (millis() - waitedFrom > 300) break;      // give up after 0.3 s
            delay(5);
        }
        if (!distanceSensor.isRangeComplete()) {
            distanceSensorWorks = false;
            Serial.println("The sensor is not measuring. There is NO wall protection.");
        }
    }
    Serial.print("Distance sensor: ");
    if (distanceSensorWorks) Serial.println("found");
    else                     Serial.println("MISSING");

    Serial.print("Screen: ");
    if (screenWorks) Serial.println("found");
    else             Serial.println("missing");

    // Green if both parts are here, red if anything is missing, with a beep to match,
    // so you can tell how start-up went without a screen or a computer.
    bool everythingIsHere = distanceSensorWorks && screenWorks;
    if (everythingIsHere) {
        setLights(0, 255, 0);
        beep(1200, 120);
    } else {
        setLights(255, 0, 0);
        beep(400, 400);
    }
    delay(600);
    setLights(0, 0, 0);
}

// ============ YOUR CODE GOES HERE ============
// Runs thousands of times a second, so never use delay() in it — that would freeze the
// whole rover, safety checks included. Things you can use:
//    distanceAheadInCentimetres()   how far away the nearest thing is
//    setLights(red, green, blue)    each one 0 to 255
//    beep(pitch, howLongMs)         pitch about 200 to 3000
//    emergencyStopIsOn              true when somebody has hit stop
//    buttonIsPressed(3)             is gamepad button 3 held down?
// To make the rover move, set wantedSpeed and wantedTurn: those go through every safety
// check. Writing to motorPower would skip all of them.
void myOwnIdea() {
    // Try deleting the two slashes at the start of the next line:
    // if (distanceAheadInCentimetres() < 20) beep(2000, 30);
}

// ============ SETUP — runs once, at switch-on ============
void setup() {
    Serial.begin(115200);
    delay(300);
    Serial.println("\n=== Rover starting up ===");
    pinMode(LED_BUILTIN, OUTPUT);
    pinMode(LEFT_MOTOR_FORWARD,   OUTPUT);
    pinMode(LEFT_MOTOR_BACKWARD,  OUTPUT);
    pinMode(RIGHT_MOTOR_FORWARD,  OUTPUT);
    pinMode(RIGHT_MOTOR_BACKWARD, OUTPUT);
    pinMode(BUZZER_PIN, OUTPUT);

    // INPUT_PULLUP holds the pin HIGH by itself, so a button reads LOW when pressed.
    pinMode(CONNECT_BUTTON_PIN, INPUT_PULLUP);
    pinMode(TEST_BUTTON_PIN,    INPUT_PULLUP);

    stopMotorsNow();                      // leave nothing half switched on

    lights.begin();
    lights.setBrightness(LIGHT_BRIGHTNESS);
    setLights(0, 0, 0);

    checkOurParts();

    // Ask the pins what the buttons are ACTUALLY doing, instead of assuming nobody is
    // pressing anything. A button already held as the rover switches on must not count as
    // a fresh press, or the rover would start the motor test — and drive off — by itself.
    connectButtonWasDown = (digitalRead(CONNECT_BUTTON_PIN) == LOW);
    testButtonWasDown = (digitalRead(TEST_BUTTON_PIN) == LOW);

    // Tell the Bluetooth library which of our functions to call when something arrives.
    bluetooth.onJoystick(gamepadReport);
    bluetooth.onKeyDown(arrowKeyPressed);
    bluetooth.onKeyUp(arrowKeyReleased);
    bluetooth.onConsumerKeyDown(mediaKeyPressed);
    bluetooth.onConsumerKeyUp(mediaKeyReleased);
    bluetooth.begin(true);                // true means Bluetooth Low Energy
    Serial.println("Bluetooth radio starting...");
    // Start every timer from now, so nothing thinks it is already overdue.
    unsigned long now = millis();
    radioWaitAt        = now;
    lastCommandAt      = now;
    lastMotorStepAt    = now;
    lastDistanceReadAt = now;
    lastScreenAt       = now;
    connectButtonPressedAt = now;   // a button held at boot still needs a real 1.5 s hold
}

// ============ LOOP — runs over and over, very fast ============
// Lots of small jobs, and not one of them is allowed to be slow. Anything slow in here
// delays every other job, safety checks included, so nothing waits and nothing sleeps:
// each job asks "has it been long enough since I last ran?" and returns if not.
void loop() {
    unsigned long now = millis();
    stopBeepWhenDone(now);
    updateBluetooth(now);
    readConnectButton(now);
    readTestButton(now);
    handleOneShotPresses();
    printUnknownKeys();
    learnWhatTheControllerIs();

    if (motorTestRunning) {
        runMotorTest(now);
    } else {
        // Only the controller we have actually got gets a say, so the two readers can
        // never argue about what the rover should be doing.
        if (controllerKind != TV_REMOTE && gamepadSentSomethingNew) readGamepad(now);
        if (controllerKind != GAMEPAD) readRemoteKeys(now);
        driveTheRover(now);
    }

    updateMotors(now);
    readDistanceSensor(now);
    printLogLine(now);
    updateLights(now);
    myOwnIdea();
    updateScreen(now);
}
