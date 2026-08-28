# ROVER_KIDS.md — your guide to `rover_kids.ino`

This is the guide to `rover_kids/rover_kids.ino`, the program that runs the rover.

You do not need to have written much code before. If you have made an LED blink, you already know
the two most important things: `setup()` runs once when you switch the rover on, and `loop()` runs
over and over, thousands of times a second, for as long as the power is on.

---

## 1. What the rover does, and what it is made of

The rover is a little four-wheeled car. You drive it from a game controller or a TV remote over
Bluetooth. It watches the space in front of itself and slows down as it gets close to a wall, shows
you what it can see as a colour, and stops itself if anything goes wrong with the controller.

The parts:

| Part | Where it plugs in | What it is for |
|---|---|---|
| **Raspberry Pi Pico 2 W** | — | the computer. Runs the program, and has the Bluetooth radio. |
| **two motors**, left and right | GP8/GP9 and GP10/GP11 | driving and steering. There is no steering wheel — it turns by running one side faster than the other. |
| **a distance sensor** (VL53L0X) | Grove 1 socket, GP2/GP3 | measures how far away the nearest thing straight ahead is, in millimetres, ten times a second. |
| **two colour lights** (NeoPixels) | GP18 | show that distance as a colour, so you can tell what the rover can see from across the room. |
| **a small screen** (SSD1306, 128×64) | Grove 2 socket, GP0/GP1 | says what is going on, in words. |
| **a buzzer** | GP22 | beeps, at different pitches for different events. |
| **left button** | GP20 | tap to check it works; held down, start over. |
| **right button** | GP21 | run the motor test. |
| **the Pico's own green LED** | built in | flashing = searching, solid on = connected, off = not connected. |

The most important idea in the whole program is this: **whatever you press turns into two numbers.**

```
wantedSpeed     -1000 = full reverse    0 = stop         +1000 = full forward
wantedTurn      -1000 = hard left       0 = straight     +1000 = hard right
```

A stick, a d-pad and an arrow key all end up writing those same two numbers, and those two numbers
are the only thing that moves the wheels. So the part of the code that actually drives never has to
ask *what kind of controller is this?* If you remember one thing about this program, remember that.

The whole chain, from your thumb to the wheels:

```
Bluetooth message from the controller
   -> readGamepad()  or  readRemoteKeys()      turn it into wantedSpeed and wantedTurn
   -> driveTheRover()                          safety checks, then one number per wheel
   -> updateMotors()                           ease the real power towards it
   -> the motor pins
```

---

## 2. How it works, part by part

### 2.1 The two motors, and how one stick becomes two wheel speeds

Each motor has **two pins**. Power the first one and it turns forwards; power the second one and it
turns backwards; power neither and it stops. `driveOneMotor()` is exactly those three cases.

To get two wheel speeds out of one stick position, `driveTheRover()` does this:

```c
int left  = speed + turn;
int right = speed - turn;
```

Push straight forward and `turn` is 0, so both wheels get the same thing and the rover goes straight.
Push to the right and `turn` is positive, so the left wheel gets more and the right wheel gets less —
and the rover swings right. Push only sideways and `speed` is 0, so one wheel goes forwards while the
other goes backwards, and the rover spins on the spot.

That addition can ask for more than full power (500 + 700 = 1200, and the most a wheel can take is
1000). Rather than chop the big one off at 1000 — which would quietly change the shape of your turn —
both wheels are shrunk by the **same** fraction, so the turn stays the turn you asked for, just
slower.

Two more things happen before the numbers reach the pins:

- **`speedToMotorPower()`** converts the −1000…+1000 scale into the −255…+255 the chip actually
  wants, and lifts anything above zero up to at least `SLOWEST_SPEED`. Below that the motors buzz
  but do not turn, which feels broken.
- **`updateMotors()`** does not jump to the new power. Every 10 milliseconds it moves the real power
  `SMOOTH_START` steps closer to the power you asked for. Starts are gentler, which is kinder to the
  plastic gearboxes and to a battery that the Bluetooth radio is sharing.

### 2.2 The distance sensor, and the speed it allows

The sensor sends out a pulse of invisible infrared light and times how long it takes to bounce back.
`readDistanceSensor()` collects a reading ten times a second and puts it in `distanceAhead`, in
millimetres. When the sensor reports 0, or anything past 8190, it means *"nothing came back at all"* —
which is the opposite of *"something is touching me"* — so the code stores `NOTHING_IN_THE_WAY`
instead.

`howMuchRoomAhead()` turns that distance into **a percentage of forward speed you are allowed**:

| Distance ahead | Forward speed allowed |
|---|---|
| 90 cm or more (`START_SLOWING_MM`) | 100% |
| 70 cm | 75% |
| 50 cm | 50% |
| 30 cm | 25% |
| 10 cm or less (`STOP_MM`) | 0% — stopped |

Forward speed fades smoothly to nothing as the wall gets nearer, so there is one number in the code
that decides both the slowing down and the stopping.

**Reverse and turning are never limited.** Only `speed > 0` is scaled. That is on purpose: if
everything were blocked, a rover that had nudged a wall would be stuck against it for ever. This way
you can always back away or spin out of trouble. It also means that when forward has been scaled to
nothing, asking for "forward and left" gives you a neat spin on the spot.

If there is no sensor plugged in, `distanceAhead` stays at `NOTHING_IN_THE_WAY`, so
`howMuchRoomAhead()` answers 100 and the rover drives normally — with no wall protection at all. The
lights and the screen both tell you when that is the case.

### 2.3 The two colour lights

`DISTANCE_COLOURS` is a table of 16 rows, one for each 125 mm step. Each row is three numbers: how
much **red**, how much **green** and how much **blue** to mix, each 0 to 255. So `{255, 165, 0}` is a
lot of red, some green and no blue, which comes out orange.

| Colour | How far ahead |
|---|---|
| **dark / off** | there is no working distance sensor, so there is **no wall protection** |
| **red** | under 12 cm — it will not drive forwards at all |
| **orange** | 12–50 cm |
| **amber, then yellow** | 50–87 cm |
| **yellow-green** | 87–125 cm — around here is where it starts easing off |
| **green** | 125–137 cm |
| **green fading to cyan** | 137–162 cm |
| **cyan, then sky blue** | 162–187 cm |
| **blue** | 187 cm or further, or nothing in sight |

`updateLights()` only actually redraws when the colour has genuinely changed, because talking to the
lights briefly holds up everything else in `loop()`.

**Change any row of that table and that distance changes colour.** Nothing else in the program cares,
which makes it the safest and most fun thing in the whole file to fiddle with.

### 2.4 The screen

Three lines, redrawn five times a second:

- **line 1** — what the rover is doing: `Starting up`, `Looking for pad...`,
  `Ready to drive`, `Testing motors`, or `EMERGENCY STOP`.
- **line 2** — `Ahead: 43 cm`, or `Ahead: clear` when nothing is in range, or `No distance sensor`.
- **line 3** — `Max forward 62%`, and only when that is under 100%. There is no point saying "100%"
  over and over; the line is there to tell you when the wall check is the reason you are slow.

If the screen is not plugged in, `screenWorks` stays false and every screen job returns straight
away. The rover drives perfectly well without it.

### 2.5 The buzzer

Pitches, so you can tell what happened without looking at anything:

| Sound | What it means |
|---|---|
| high, short (1500 Hz) | controller connected, or the horn |
| low (500 Hz) | controller disconnected |
| very high (1800 Hz) | emergency stop pressed or released |
| short (1200 Hz) | start-up check passed, or the motor test finished |
| long and low (400 Hz / 300 Hz) | a part is missing, or the radio did not start |

`beep()` starts a note and writes down the time to stop it. `stopBeepWhenDone()`, called from
`loop()`, is what actually silences it. Nothing ever waits for a beep to finish, so beeping never
holds the rover up. A new beep just replaces whatever was playing.

### 2.6 The two buttons on the rover

Both are wired the upside-down way round: `INPUT_PULLUP` holds the pin HIGH by itself, so the pin
reads **LOW while you are pressing**.

Both readers only act on the *moment* the button goes down, not on it being held, and both ignore
anything faster than 30 milliseconds. That 30 ms is **debouncing**: a real switch's metal chatters
for about a millisecond as it closes, and one press must not be counted as five.

### 2.7 The Bluetooth controller

The Bluetooth library calls our functions the moment a message lands — `gamepadReport()` for a
gamepad, `arrowKeyPressed()` and friends for a remote. These run in the middle of whatever the rover
was doing, so they are deliberately tiny: they write down what happened and let `loop()` do the
thinking. That is also why the variables they write are marked `volatile`, and why `loop()` copies a
whole gamepad report in one go with interrupts off — so it never gets half of one report mixed up
with half of the next.

A **gamepad** sends stick positions (0–255 each, with 128 meaning centred), a d-pad direction, and
all its buttons squashed into one number. A **remote** sends button codes on two "pages": a keyboard
page for the arrows and Select, and a media page for Home, Mute and the volume keys.

`learnWhatTheControllerIs()` notices which kind answered, and from then on only that one reader runs.

---

## 3. How the program is arranged

`setup()` runs once. It sets every pin's direction, stops the motors, starts the lights, runs the
start-up check, reads the real state of the two buttons, tells the Bluetooth library which functions
to call, and starts every timer from *now* so nothing thinks it is already overdue.

`loop()` then runs for ever. It is a list of small jobs, and it reads almost like English:

```c
void loop() {
    unsigned long now = millis();
    stopBeepWhenDone(now);          // turn the buzzer off when its note is over
    updateBluetooth(now);           // connect, notice a disconnect, look again
    readConnectButton(now);         // the left button on the rover
    readTestButton(now);            // the right button on the rover
    handleOneShotPresses();         // emergency stop, horn
    printUnknownKeys();             // "I do not know that button..."
    learnWhatTheControllerIs();     // gamepad, or remote?

    if (motorTestRunning) {
        runMotorTest(now);
    } else {
        // sticks and d-pad, then arrow keys -> wantedSpeed and wantedTurn
        if (controllerKind != TV_REMOTE && gamepadSentSomethingNew) readGamepad(now);
        if (controllerKind != GAMEPAD) readRemoteKeys(now);
        driveTheRover(now);         // safety checks, then work out each wheel's speed
    }

    updateMotors(now);              // creep towards that speed, and send it to the pins
    readDistanceSensor(now);        // how far ahead is the nearest thing?
    updateLights(now);              // show that as a colour
    myOwnIdea();                    // <-- your code goes here
    updateScreen(now);              // write words on the little screen
}
```

Everything else in the file is one of those jobs, written out.

### Why nothing is allowed to take a long time

**Nothing in `loop()` ever calls `delay()`.** This is the single most important rule about the shape
of the program, and it is a safety rule as much as a speed one.

The rover has exactly one train of thought. If any job stops to wait, *every other job waits with
it* — including "has the controller gone quiet?" and "is there a wall?" A one-second `delay()` is a
whole second in which a rover already driving forwards cannot be stopped by anything.

So instead of waiting, jobs check the clock. `now` (milliseconds since switch-on, from `millis()`)
gets passed to every job, and each one begins with a question like:

```c
if (now - lastScreenAt < 200) return;    // not my turn yet
```

The screen redraws five times a second, the sensor and lights ten times a second, the motors a
hundred times a second — and in between, `loop()` goes round again in microseconds, ready to react.

There is one place that breaks this rule, and it is why the code is careful about it: the Bluetooth
search inside `connectBLE()` does not return for about five seconds. Nothing at all runs during
those five seconds. That is exactly why the wheels are stopped before it starts.

### The three functions worth reading properly

1. **`driveTheRover()`** — the heart of it. Four numbered steps, in this order: is anything stopping
   us, has the controller gone quiet, is there a wall, and finally turn one joystick position into
   two wheel speeds. The safety checks come first, and only what survives all of them reaches the
   wheels.
2. **`readGamepad()`** — how a stick reading of 0–255 becomes a number from −1000 to +1000.
3. **`updateLights()`** — how a distance becomes a colour.

---

## 4. Using it

### Connecting a controller

1. Switch the rover on. The lights flash **green** if both the sensor and the screen answered, or
   **red** if something is missing, and it beeps to match.
2. The rover starts looking for a controller straight away. The Pico's green LED flashes while it
   looks, and the screen says `Looking...`.
3. Put your controller into pairing mode:
   - **gamepad**: usually hold Home until its lights flash quickly.
   - **Fire TV remote**: hold the Home button for about 10 seconds.
4. If it works you get a **high beep**, the LED goes solid on, and the screen says `Ready to drive`.
5. If nothing answers, the rover just looks again, and keeps looking until something replies. You
   do not have to press anything to start it: switch the rover on, switch the controller on, and
   wait. While it is searching the screen says `Looking for pad...` and the little LED blinks.

To swap to a different controller, **hold** the left button for 1½ seconds. That drops the one it
has and looks again.

### What every button does

**On the rover itself:**

| Button | What you do | What happens |
|---|---|---|
| **left button** (GP20) | tap | Beeps back, so you can check the button works |
| **left button** | hold 1½ seconds | Start over: drop the controller, look again, **and clear an emergency stop** |
| **right button** (GP21) | tap | Run the motor test |
| **right button** | tap again | Stop the motor test straight away |

**On a game controller:**

| Control | What it does |
|---|---|
| left stick | drive — forward to go forward, sideways to turn |
| right stick | the same (whichever stick you are moving is the one it listens to) |
| d-pad | drive at the fixed speed `ARROW_KEY_SPEED` |
| button 3 (the third one, counting 1, 2, 3) | **emergency stop** — press again to release it |
| button 5 | horn |

Button numbers in the code count from **0**, so `EMERGENCY_STOP_BUTTON = 2` means the third button.
That one is the emergency stop because it is the only one that never gets pressed by accident while
you are playing; your thumbs squash all the others.

**On a Fire TV remote:**

| Button | What it does |
|---|---|
| Up / Down / Left / Right | drive (hold to keep going, let go to stop) |
| Select (the middle of the ring) | **emergency stop** |
| Home | emergency stop |
| Mute | horn |

Every other button on the remote does nothing yet — section 6 shows how to give one a job.

### The motor test

Tap the right button and the rover runs four one-second steps: forwards, backwards, spin left, spin
right, all at 40% power. It is for checking that all four wheels turn the way you think they do.

Nobody is steering during it, so it is deliberately slow and short. You can stop it at any moment by
tapping the right button again or hitting emergency stop, and its forwards step still obeys the wall
check.

### What the light colours mean

See the table in section 2.3. The short version: **red means it will not go forwards, dark means
there is no sensor and therefore no protection at all,** and everything from orange to blue is "you
have this much room".

---

## 5. Putting the sketch on the rover

Board settings in the Arduino IDE:

- **Tools > Board** → Raspberry Pi Pico 2 W
- **Tools > IP/Bluetooth Stack** → any option with "Bluetooth" in the name
- **Tools > Upload Method** → Picotool

The folder must be called `rover_kids` and the file inside it must be called `rover_kids.ino`, or the
IDE will not open it. Only one `.ino` file is allowed in the folder.

You will usually have to hold the **BOOTSEL** button on the Pico while plugging in the USB cable,
because the usual automatic reset does not work while the rover is busy searching for a controller.

---

## 6. Changing it

### The numbers you can change

They all live in one block at the top of the file, under **CHANGE THESE TO CHANGE HOW IT DRIVES**.
Change one, upload, drive, see what happened. That is the whole point of them.

| Number | What it is | Try making it bigger | Try making it smaller |
|---|---|---|---|
| `TOP_SPEED` (255) | the fastest the motors are allowed to go | can't — 255 is the maximum | 150 makes the whole rover calmer and easier to steer indoors |
| `SLOWEST_SPEED` (60) | below this, motors buzz but do not turn | the rover creeps faster at its slowest | it will hum and go nowhere when you nudge the stick |
| `SMOOTH_START` (14) | how much the power may change every 10 ms | jerkier starts; 255 means no smoothing at all | slower, gentler, floatier starts |
| `STICK_WOBBLE` (18) | how much stick wobble to ignore | less twitchy, but you must push further before anything happens | it may creep along on its own when you let go |
| `ARROW_KEY_SPEED` (600) | speed used by arrow keys and the d-pad, out of 1000 | faster button driving | slower, easier to control |
| `LIGHT_BRIGHTNESS` (53) | how bright the two colour lights are | dazzling | 10 is a gentle glow |
| `START_SLOWING_MM` (900) | how far away it starts easing off | it gets cautious a long way from the wall | it stays fast for longer, then slows more suddenly |
| `STOP_MM` (100) | how close it will let itself get | it stops further away, which is safer | **be careful** — below about 50 the sensor cannot see reliably |
| `FLIP_STICK_DIRECTION` (true) | fixes sticks that read backwards | — | set it `false` if pushing forward drives you backwards |

There is a second block called **SAFETY NUMBERS**. Those are different — read section 7 before you
touch them, and ask a grown-up.

### One wheel spins the wrong way?

There is no number for that on purpose — the fix belongs in the real world, not in the code. Swap
over that motor's two wires in the screw terminal. (Or, if you would rather do it in code, put a
minus sign in front of `motorPower[LEFT]` in `sendPowerToMotors()`.)

### How to add a button from your remote

Every remote sends a different number for every button. The rover already knows a few. For any
button it does not know, **it tells you the number**, which is how you find it.

1. Plug the rover into a computer with a USB cable.
2. In the Arduino IDE, open **Tools > Serial Monitor** and set it to **115200 baud**.
3. Connect your remote, then press the button you are curious about.
4. You will see something like:

   ```
   I do not know that button. Its code is 0xE9 on the media page.
     Add a row to REMOTE_BUTTONS to give it a job.
   ```

5. Add a row to the `REMOTE_BUTTONS` table in the sketch. To make **Volume Up** honk:

   ```c
   { MEDIA_PAGE, 0x00E9, HONK, "Volume Up" },
   ```

   The bit in quotes is just a note to yourself — the program does not use it.

The jobs you can give a button are `GO_FORWARD`, `GO_BACKWARD`, `TURN_LEFT`, `TURN_RIGHT`,
`STOP_EVERYTHING` and `HONK`.

#### The one rule you must not break

The table is in two halves, and they behave differently:

- **Keyboard page** (the arrows, Select, Space) — these buttons tell the rover both *"I am pressed"*
  **and** *"I have been let go"*.
- **Media page** (Home, Mute, volume, play, rewind) — these only ever say *"I am pressed"*. They
  **never** say when you let go. That is simply how remotes are built.

So a **driving** job on the media page would start the rover moving and never stop it. Put
`GO_FORWARD`, `GO_BACKWARD`, `TURN_LEFT` and `TURN_RIGHT` only in the keyboard half.
`STOP_EVERYTHING` and `HONK` are fine anywhere, because they happen once and finish.

### Where to put your own code

There is an empty function called `myOwnIdea()` near the bottom of the file, and `loop()` calls it
once every time round. Put your ideas in there. It already has a commented-out example: delete the
two slashes and the rover will chirp when it gets close to something.

Things you can safely use inside it:

| Write this | And you get |
|---|---|
| `distanceAheadInCentimetres()` | how far away the nearest thing is |
| `setLights(255, 0, 0)` | both lights go red (each number 0–255) |
| `beep(2000, 50)` | a 2000 Hz beep for 50 milliseconds |
| `emergencyStopIsOn` | `true` when somebody has hit stop |
| `buttonIsPressed(3)` | `true` while gamepad button 3 is held down |
| `millis()` | milliseconds since switch-on |

Three things to know:

- **Never use `delay()` in there.** It would freeze the whole rover — every safety check included —
  for as long as the delay lasted. See section 3.
- If you call `setLights()`, your colour will flicker, because `updateLights()` redraws the distance
  colour ten times a second. If you want the lights all to yourself, comment out the
  `updateLights(now);` line in `loop()`.
- If you want your code to **drive**, set `wantedSpeed` and `wantedTurn`. Those go through every one
  of the safety checks in `driveTheRover()`, exactly like a real controller's input does. Do **not**
  write to `motorPower` — that skips all of them.

---

## 7. Keeping a record of your driving

The rover can print its numbers as it goes, in a form a spreadsheet understands. Each line is
a set of numbers with commas between them, which is what a `.csv` file is.

### The columns

| Column | What it means |
|---|---|
`time_ms` | milliseconds since the rover switched on |
`distance_mm` | how far away the nearest thing in front is. 9999 means "I can see nothing" |
`speed_allowed_pct` | how much forward speed the rover is willing to give you: 100 when the way is clear, 0 when a wall is too close |
`wanted_speed` | what you asked for with the stick or the arrow keys, from -1000 to +1000 |
`wanted_turn` | how hard you asked it to turn, from -1000 to +1000 |
`left_power` | what the left wheel really got, from -255 to +255 |
`right_power` | the same for the right wheel |
`stopped` | 1 if the emergency stop is on |
`connected` | 1 if a controller is connected |

**The interesting comparison is `wanted_speed` against `left_power` and `right_power`.** When
those are different, it is the rover deciding it is not safe to go as fast as you asked. Drive
slowly at a wall and graph both, and you can watch it overrule you.

### When it prints

It does not print constantly, because that would bury the ordinary messages.

- **A line a second** while the wheels are turning, or while the distance is really changing
- **A line every 10 seconds** when nothing is happening, just to show it is still alive
- **The column names again every 25 lines**, so you can always see what the numbers mean

"Really changing" means by 20 millimetres or more. The sensor's reading wobbles by a few
millimetres every single time it looks, so without that rule the rover would think something
was moving all the time and never stop printing.

### Saving it to a file

Close the Arduino serial monitor first — only one program can read from the rover at a time.
Then in a Terminal:

```
stty -f /dev/cu.usbmodem101 115200 raw
cat /dev/cu.usbmodem101 > my_drive.csv
```

Press Ctrl-C when you have finished driving, then open `my_drive.csv` in a spreadsheet. The
port name may be slightly different on your computer; the Arduino IDE shows it in the
**Tools → Port** menu.

### Turning it off

Near the top of the sketch:

```cpp
const bool LOG_TO_SERIAL = true;    // make this false for a quiet rover
```

Set it to `false` and the number lines stop. The ordinary messages carry on.

You can also change how often it prints, in the same block: `LOG_WHILE_BUSY_MS` is the
one-second gap while driving, `LOG_WHEN_IDLE_MS` is the ten-second one when parked.

## 8. The safety features

A rover is a heavy thing that moves on its own, sometimes with nobody's hand on it. Each of these
protects you from one specific way that can go wrong. Please do not remove any of them.

**1. If the controller goes quiet, the motors stop.** (`STOP_IF_QUIET_MS` = 700 ms, check 2 in
`driveTheRover()`.) A controller can stop talking while Bluetooth still *thinks* the link is fine —
flat battery, or you walked out of range. Without this check the last thing you said keeps running
for ever, which means a rover driving away from you at full speed.

**2. `KEY_HOLD_MS` (500 ms) is a net for a lost "let go".** When you hold an arrow key, the rover
drives; when you let go, it stops. This number is the longest it will keep driving if that "I let go"
message never arrives. A held key also keeps telling safety feature 1 that the controller is alive,
so the worst case is these two numbers **added together** — about 1.2 seconds as they stand. That is
why `KEY_HOLD_MS` is kept under `STOP_IF_QUIET_MS`: making it bigger means more seconds of driving
from one lost message.

**3. Emergency stop latches.** Pressing stop switches it *on*, and it stays on until you press stop
again or hold the left button on the rover. It deliberately survives a disconnect and a reconnect —
`clearPendingControllerInput()` clears everything else and pointedly leaves this alone. A panic stop
that you have to keep holding down is not a panic stop.

**4. You can clear the emergency stop from the rover itself.** Hold the left button for 1½ seconds.
Without this, a rover that got stopped and *then* lost its controller could only be freed by
switching the whole thing off and on again.

**5. No Bluetooth link means no driving** — and that includes while it is searching. The search
freezes the entire program for about five seconds, so **no safety check runs at all during it**, not
even emergency stop. The wheels are stopped before it begins and again as it starts. A rover moving
during those five seconds would be a rover with no brakes.

**6. Forwards is blocked near a wall; reverse and turning are not.** If everything were blocked, a
rover that nudged a wall would be stuck there for ever. This way you can always escape.

**7. The buttons are read from the real pins in `setup()`.** If you happen to be holding a button as
the rover switches on, that must not count as a *fresh* press — otherwise the rover could start the
motor test, and drive off, entirely by itself. A button held at switch-on also still has to be held
for a full 1½ seconds before the "start over" hold counts.

**8. Pending controller input is thrown away when the link drops.**
(`clearPendingControllerInput()`.) You can press an arrow key, the link can die, and the "I let go"
can never arrive. Without this the rover would carry straight on driving the moment it reconnected —
usually just as somebody was walking over to pick it up.

**9. The two readers never overwrite each other.** `readGamepad()` and `readRemoteKeys()` both write
`wantedSpeed` and `wantedTurn`, so each one only writes when it genuinely has something to say. On
top of that, once `learnWhatTheControllerIs()` knows which kind of controller answered, only that one
reader runs at all. Otherwise the two could cancel each other's commands out and the rover would sit
still no matter what you did.

**10. `stopMotorsNow()` cuts the power at the pins.** Every safety stop calls this one function.
Setting `wantedMotorPower` to zero instead would only ask the smooth-start ramp to wind down — about
a fifth of a second of coasting, at exactly the moments when nobody is holding the rover.

**11. The motor pins are only ever driven with `analogWrite()`, never `digitalWrite()`.** Mixing the
two can leave a pin stuck in the wrong mode, and then a "stop" might not actually stop the wheels.

**12. Media-page buttons only ever get one-shot jobs.** They say when they are pressed and never when
they are released, so a driving job there would stick on with no way to release it. See section 6.

**13. The motor test can always be stopped**, obeys the emergency stop, obeys the wall check, is
capped at 40% power, and each of its four steps lasts only one second. Nobody is steering during it.

**14. The start-up check never spins the motors.** A robot that lurches the instant you switch it on
is dangerous, because nobody is holding it yet. The right button is there for when you *do* want the
wheels to turn and you are watching.

**15. A sensor that answers but does not measure counts as missing.** The start-up check waits for
one real measurement before it believes in the distance sensor. A sensor that says hello and then
never reports anything would leave the rover driving flat out into walls without ever mentioning it.

---

## 9. Caveats and limits

Honest list of what this rover cannot do. None of these is a bug; they are the edges of what the
parts can manage.

**It only looks straight ahead.** One sensor, pointing forwards, seeing a narrow cone. It cannot see
a chair leg off to the side, it cannot see the edge of a table, and it cannot see anything behind it.
Driving it on a table is how rovers end up on the floor. Drive it on the floor.

**The sensor cannot measure things closer than about 3 cm.** Very close up, the reflection comes back
before the sensor is ready and you get nonsense. This is why `STOP_MM` is 100 (10 cm) and why taking
it below about 50 is a bad idea.

**Reverse and turning have no protection at all.** That is deliberate (safety feature 6), but it does
mean nothing stops you reversing straight into something. You are the sensor for that direction.

**Some surfaces are hard for it to see.** Glass, mirrors, shiny metal at an angle, black cloth and
bright sunlight can all give short, long or missing readings. If a reading looks wrong, it probably
is.

**One controller at a time.** The Bluetooth library connects to a single device, so there is no
two-player mode and no spare controller standing by.

**The search grabs whichever device answers first.** If somebody else's remote is in pairing mode
nearby, the rover may pair with that instead. Hold the left button and try again.

**Nothing runs during the five-second search.** No safety checks, no emergency stop, no screen
updates. The rover is stopped for the whole of it, but the controls really are dead until it
finishes.

**If the controller's battery dies mid-drive, the rover stops itself — but expect it.** It takes up
to `STOP_IF_QUIET_MS`, 700 milliseconds, which at full speed is a fair bit of floor. And once it has
stopped that way you cannot un-stop it from the controller, because the controller is what died.
Use the left button on the rover.

**Emergency stop only reaches the rover over Bluetooth.** If the link is gone, so is that button.
The left button on the rover is the one that always works.

**With no distance sensor, there is no wall protection whatsoever.** The rover still drives, at full
speed, into things. The lights stay dark and the screen says `No distance sensor`, which is why "off"
and "all clear" are shown as different things.

**The screen can look scrambled the very first time it powers on.** The screen and the Pico wake at
the same instant and the screen sometimes misses its first instructions. Press RESET and it will be
fine. It does not affect driving.

**The motors are not clever.** There is no encoder and nothing measures the wheels, so the rover
does not know how fast it is really going or whether a wheel is stuck. Carpet, a slope or a flat
battery will all make the same command do something different.

**`millis()` wraps back to zero after about 50 days of continuous power.** The code subtracts times
rather than comparing them, which makes the wrap harmless, but it is the reason those comparisons
look the way they do.

---

## 10. Troubleshooting

| What you see | What is probably wrong |
|---|---|
| Lights flash **red** at switch-on | The distance sensor or the screen did not answer. Check the Grove cables. The Serial Monitor says which one. |
| Lights are **dark** all the time | No working distance sensor, so no wall protection. Check the Grove 1 cable (GP2/GP3). |
| Screen says `No distance sensor` | Same thing. |
| Screen is blank | Screen not plugged into Grove 2 (GP0/GP1), or not plugged in at all. The rover still drives fine. |
| Screen is garbled the very first time you power it on | Not a fault. Press RESET. The screen and the chip wake up at the same instant. |
| Nothing happens when you push the stick | Is the screen showing `Ready to drive`? If it says `EMERGENCY STOP`, press stop again, or hold the left button. |
| It goes backwards when you push forward | Set `FLIP_STICK_DIRECTION` to `false`. |
| It spins instead of going straight | One motor's wires are the wrong way round. Swap them over. |
| It buzzes but does not move | `SLOWEST_SPEED` is too low, or the battery is flat. |
| It will not go forwards but reverse works | There is something in front of it. Look at the light colour: red means "too close". |
| It stops every half second while driving | Weak Bluetooth signal — the controller has gone quiet and safety feature 1 has done its job. Move closer, or change the battery. |
| The rover found somebody else's remote | The search takes whichever Bluetooth device answers first. Hold the left button and try again with your controller in pairing mode. |
| Serial Monitor says "The radio has not started" | Switch the rover off and on again. |
| Uploading fails with "No drive to deploy" | Set **Tools > Upload Method** to **Picotool**, and hold BOOTSEL while you plug in. |
| A remote button does nothing | The rover does not know its code yet. Section 6 shows how to look it up and add it. |
