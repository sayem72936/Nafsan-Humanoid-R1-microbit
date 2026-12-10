// ============================================================================
//  NAFSAN micro:bit robots - shared core (same in every robot)
//  * DFRobot micro:Driver (DFR0548) driver: PCA9685 PWM chip at I2C 0x40
//      servo S1..S8  -> PCA9685 channel 15..8      (50 Hz, pulse in microseconds)
//      motor M1..M4  -> channels (7,6) (5,4) (3,2) (1,0) into the HR8833 drivers
//  * Bluetooth LE UART: the phone app sends text commands ending in a newline
//  * HC-SR04P ultrasonic sensor (3.3 V version) on the P1 / P2 headers
//  No extensions needed except "bluetooth" (already in pxt.json).
// ============================================================================

namespace drv {
    const ADDR = 0x40
    let ready = false

    function w8(reg: number, v: number) {
        const b = pins.createBuffer(2)
        b[0] = reg
        b[1] = v
        pins.i2cWriteBuffer(ADDR, b)
    }

    function r8(reg: number): number {
        pins.i2cWriteNumber(ADDR, reg, NumberFormat.UInt8BE, true)
        return pins.i2cReadNumber(ADDR, NumberFormat.UInt8BE)
    }

    /** Wake the PCA9685, 50 Hz, auto-increment on. */
    export function init() {
        w8(0x00, 0x00)
        const old = r8(0x00)
        w8(0x00, (old & 0x7F) | 0x10)          // sleep
        w8(0xFE, 121)                          // prescale: 25 MHz / 4096 / 50 Hz - 1
        w8(0x00, old)
        control.waitMicros(5000)
        w8(0x00, old | 0xA1)                   // restart + auto-increment + all-call
        ready = true
    }

    /** One PWM channel: on at 0, off at `off` (0..4095). */
    export function pwm(ch: number, off: number) {
        if (!ready) init()
        off = Math.max(0, Math.min(4095, Math.round(off)))
        const b = pins.createBuffer(5)
        b[0] = 0x06 + 4 * ch
        b[1] = 0
        b[2] = 0
        b[3] = off & 0xFF
        b[4] = (off >> 8) & 0x0F
        pins.i2cWriteBuffer(ADDR, b)
    }

    /** Servo S1..S8, pulse in microseconds (0 = signal off, the servo goes limp). */
    export function servoUs(s: number, us: number) {
        pwm(16 - s, us <= 0 ? 0 : us * 4096 / 20000)
    }

    /** All 8 servo headers in one I2C write. us[0] = S1 ... us[7] = S8. */
    export function servosUs(us: number[]) {
        if (!ready) init()
        const b = pins.createBuffer(33)
        b[0] = 0x06 + 4 * 8                    // channel 8 = S8 first
        for (let ch = 8; ch < 16; ch++) {
            const s = 16 - ch
            const v = s <= us.length && us[s - 1] > 0 ? Math.round(us[s - 1] * 4096 / 20000) : 0
            const i = 1 + 4 * (ch - 8)
            b[i] = 0
            b[i + 1] = 0
            b[i + 2] = v & 0xFF
            b[i + 3] = (v >> 8) & 0x0F
        }
        pins.i2cWriteBuffer(ADDR, b)
    }

    /** Servo angle 0..180 deg -> pulse 544..2400 us (the same scale as the Arduino Servo library,
     *  so every angle tested in the CAD fit checks means the same thing here). */
    export function angleUs(deg: number): number {
        deg = Math.max(0, Math.min(180, deg))
        return 544 + deg * 1856 / 180
    }

    /** DC motor M1..M4, speed -255..255 (+ = "forward" as wired: motor red wire on +). */
    export function motor(m: number, speed: number) {
        speed = Math.max(-255, Math.min(255, speed))
        const pp = (4 - m) * 2 + 1
        const pn = (4 - m) * 2
        const v = Math.abs(speed) * 16
        if (speed >= 0) {
            pwm(pn, 0)
            pwm(pp, v)
        } else {
            pwm(pp, 0)
            pwm(pn, v)
        }
    }

    export function motorsOff() {
        for (let m = 1; m <= 4; m++) motor(m, 0)
    }
}

namespace sonar {
    let trig = DigitalPin.P1
    let echo = DigitalPin.P2

    export function setPins(t: DigitalPin, e: DigitalPin) {
        trig = t
        echo = e
    }

    /** Distance in cm (400 = nothing in range). */
    export function cm(): number {
        pins.setPull(echo, PinPullMode.PullDown)
        pins.digitalWritePin(trig, 0)
        control.waitMicros(2)
        pins.digitalWritePin(trig, 1)
        control.waitMicros(10)
        pins.digitalWritePin(trig, 0)
        const us = pins.pulseIn(echo, PulseValue.High, 23000)
        if (us <= 0) return 400
        return Math.min(400, Math.idiv(us, 58))
    }
}

namespace link {
    export let connected = false
    export let lastCmd = 0
    let handler: (c: string) => void = null

    /** Start the Bluetooth UART; every character received is passed to `h`. */
    export function start(h: (c: string) => void) {
        handler = h
        bluetooth.startUartService()
        bluetooth.onBluetoothConnected(function () {
            connected = true
            lastCmd = control.millis()
        })
        bluetooth.onBluetoothDisconnected(function () {
            connected = false
            if (handler) handler("D")          // link lost: stop everything
        })
        bluetooth.onUartDataReceived(serial.delimiters(Delimiters.NewLine), function () {
            const s = bluetooth.uartReadUntil(serial.delimiters(Delimiters.NewLine))
            lastCmd = control.millis()
            for (let i = 0; i < s.length; i++) {
                const c = s.charAt(i)
                if (c != "\r" && c != " " && handler) handler(c)
            }
        })
    }

    export function send(s: string) {
        if (connected) bluetooth.uartWriteString(s + "\n")
    }
}

function clamp(v: number, lo: number, hi: number): number {
    return v < lo ? lo : (v > hi ? hi : v)
}

/** 0..1 eased (cosine) */
function smooth(s: number): number {
    return 0.5 - 0.5 * Math.cos(Math.PI * s)
}

/** Short tone on the micro:bit V2 speaker, without stopping the program. */
function beep(ms: number, hz: number) {
    control.inBackground(function () {
        music.playTone(hz, ms)
    })
}

// ============================================================================
//  NAFSAN HUMANOID R1 - micro:bit edition: Otto-style 2-legged walking robot
// ============================================================================
//  Hardware : BBC micro:bit V2 on a DFRobot micro:Driver (DFR0548)
//             6 x SG90 servos:  S1 hip L   S2 hip R   S3 ankle L   S4 ankle R
//                               S5 arm L   S6 arm R
//             HC-SR04P eyes: TRIG -> P1, ECHO -> P2 (3V3 / GND from the same headers)
//             2 x 18650 -> switch -> 5 V 3 A buck -> micro:Driver power terminal
//             the micro:bit's own speaker is the horn, its display is the forehead screen
//  Phone app: PhoneApp/NafsanHumanoid_Controller.html (Web Bluetooth), or any
//             Bluetooth UART app that sends the characters below + newline.
//
//  Commands:  F forward   B back   L turn left   R turn right   S stop
//             Y moonwalk left      T moonwalk right
//             0..9 speed (slow..fast)   q fastest
//             W wave   U hands up   E dance   Z swing   J bounce
//             P home pose (stop everything)    C calibrate: every servo to 90 deg
//             X servo test: moves each joint in turn (checks the DIR table)
//             A auto obstacle-avoid mode        M manual mode
//             V / v horn on / off               D stop everything + horn off
//             #  app hello: connection-lost failsafe + distance telemetry
//  micro:bit buttons:  A = calibrate pose   B = wave   A+B = auto avoid on / off
//
//  The motion code is copied line by line in CAD/firmware_sim.py, which
//  CAD/check_fit.py uses to test every pose for collisions and balance
//  (it also reads the tables below and checks they still match).
// ============================================================================

// joint order everywhere:  hip L, hip R, ankle L, ankle R, arm L, arm R  (= S1..S6)

// ---------------- calibration ----------------
// fine trim in degrees, after the horns are fitted in calibrate pose (see the guide)
const TRIM = [0, 0, 0, 0, 0, 0]
// servo direction. Run the X test: if a joint moves the wrong way, flip its sign.
//   hips  : the X test turns the toes to the LEFT
//   ankles: the X test lifts the LEFT edge of the foot
//   arms  : the X test raises the arm forward
const DIR = [-1, -1, 1, 1, -1, 1]

// ---------------- geometry (matches the 3D model, do not change) ----------------
// joint angles in degrees: hips/ankles 0 = straight, arms = angle from straight down
const NEUTRAL = [0, 0, 0, 0, 90, 90]          // all servos at 90 deg
const LIM_LO = [-30, -30, -30, -30, 5, 5]     // tested collision-free range (CAD/check_fit.py)
const LIM_HI = [30, 30, 30, 30, 175, 175]
const ARM_REST = 10
const HOME = [0, 0, 0, 0, ARM_REST, ARM_REST]

// ---------------- tuning ----------------
const MAX_STEP = 4.0       // fastest joint movement outside the moves: deg per 20 ms tick
const TICK_MS = 20         // 50 Hz control loop
const FAILSAFE_MS = 700
const AVOID_CM = 20        // auto mode: obstacle closer than this -> back off and turn

// ---------------- oscillator moves ----------------
// joint = O + A * sin(360 deg * phase + P)   (one phase = one step cycle)
const WALK_F = 0, WALK_B = 1, TURN_L = 2, TURN_R = 3, MOON_L = 4, MOON_R = 5, SWING = 6, BOUNCE = 7, TWIST = 8
const NO_MOVE = -1
const MOVES = [
    //  A (amplitude)             O (offset)                P (phase, deg)
    [[25, 25, 20, 20, 18, 18], [0, 0, 0, 0, 30, 30], [90, 90, 0, 0, 0, 180]],      // WALK_F
    [[25, 25, 20, 20, 18, 18], [0, 0, 0, 0, 30, 30], [-90, -90, 0, 0, 180, 0]],    // WALK_B
    [[20, 20, 20, 20, 15, 15], [0, 0, 0, 0, 25, 25], [-90, 90, 0, 0, 0, 180]],     // TURN_L
    [[20, 20, 20, 20, 15, 15], [0, 0, 0, 0, 25, 25], [90, -90, 0, 0, 0, 180]],     // TURN_R
    [[0, 0, 22, 22, 25, 25], [0, 0, 12, -12, 45, 45], [0, 0, 0, -120, 0, 180]],    // MOON_L
    [[0, 0, 22, 22, 25, 25], [0, 0, 12, -12, 45, 45], [0, 0, 0, 120, 180, 0]],     // MOON_R
    [[0, 0, 18, 18, 35, 35], [0, 0, 8, -8, 70, 70], [0, 0, 0, 0, 0, 180]],         // SWING
    [[0, 0, 14, 14, 45, 45], [0, 0, 14, -14, 110, 110], [0, 0, 90, 270, 90, 90]],  // BOUNCE
    [[22, 22, 0, 0, 50, 50], [0, 0, 0, 0, 90, 90], [0, 0, 0, 0, 0, 180]],          // TWIST
]

// ---------------- actions ----------------
// a list of steps:  [move, cycles, 0, 0, 0, 0, 0, 0]       run an oscillator move for some step cycles
//                   [-1, time x10 ms, 6 joint angles]      glide to a pose
const WAVE_STEPS = [
    [-1, 50, 0, 0, -8, -8, 10, 170],
    [-1, 25, 0, 0, -8, -8, 10, 135],
    [-1, 25, 0, 0, -8, -8, 10, 172],
    [-1, 25, 0, 0, -8, -8, 10, 135],
    [-1, 25, 0, 0, -8, -8, 10, 172],
    [-1, 25, 0, 0, -8, -8, 10, 135],
    [-1, 25, 0, 0, -8, -8, 10, 172],
    [-1, 50, 0, 0, 0, 0, 10, 10],
]
const HANDSUP_STEPS = [
    [-1, 45, 0, 0, 0, 0, 172, 172],
    [-1, 25, 0, 0, 10, -10, 150, 150],
    [-1, 25, 0, 0, 0, 0, 172, 172],
    [-1, 25, 0, 0, 10, -10, 150, 150],
    [-1, 25, 0, 0, 0, 0, 172, 172],
    [-1, 50, 0, 0, 0, 0, 10, 10],
]
const DANCE_STEPS = [
    [8, 2, 0, 0, 0, 0, 0, 0],
    [6, 2, 0, 0, 0, 0, 0, 0],
    [7, 2, 0, 0, 0, 0, 0, 0],
    [-1, 30, 15, 15, 0, 0, 172, 10],
    [-1, 30, -15, -15, 0, 0, 10, 172],
    [-1, 30, 15, 15, 0, 0, 172, 10],
    [-1, 30, -15, -15, 0, 0, 10, 172],
    [-1, 35, 0, 0, 0, 0, 172, 172],
    [-1, 50, 0, 0, 0, 0, 10, 10],
]
const SWING_X4_STEPS = [
    [6, 4, 0, 0, 0, 0, 0, 0],
]
const BOUNCE_X4_STEPS = [
    [7, 4, 0, 0, 0, 0, 0, 0],
]
const TEST_STEPS = [
    [-1, 60, 20, 0, 0, 0, 10, 10],
    [-1, 40, 0, 0, 0, 0, 10, 10],
    [-1, 60, 0, 20, 0, 0, 10, 10],
    [-1, 40, 0, 0, 0, 0, 10, 10],
    [-1, 60, 0, 0, 15, 0, 10, 10],
    [-1, 40, 0, 0, 0, 0, 10, 10],
    [-1, 60, 0, 0, 0, 15, 10, 10],
    [-1, 40, 0, 0, 0, 0, 10, 10],
    [-1, 60, 0, 0, 0, 0, 90, 10],
    [-1, 40, 0, 0, 0, 0, 10, 10],
    [-1, 60, 0, 0, 0, 0, 10, 90],
    [-1, 40, 0, 0, 0, 0, 10, 10],
]

// ---------------- state ----------------
let cur = [0, 0, 0, 0, 0, 0]          // joint angles (deg)
let tgt = [0, 0, 0, 0, 0, 0]          // where the joints are heading when nothing runs
let speedLevel = 7                    // 1..10
let move = NO_MOVE                    // running oscillator move
let cycles = -1                       // -1 = until stopped
let phase = 0                         // step cycles done
let blend = 1
let bfrom = [0, 0, 0, 0, 0, 0]        // crossfade from the pose a move started from
let action: number[][] = null
let actionIdx = 0
let frameStart = 0
let frameFrom = [0, 0, 0, 0, 0, 0]
let autoMode = false
let smartApp = false
let calibrating = false
let now = 0
let avoidUntil = 0
let avoidStep = 0
let distCm = 400

// ============================================================================
function periodMs(): number { return 2200 - 130 * speedLevel }     // ms per step cycle: 2070 .. 900

function jointOut(i: number): number { return clamp(cur[i], LIM_LO[i], LIM_HI[i]) }

function writeServos() {
    const us: number[] = []
    for (let i = 0; i < 6; i++) us.push(drv.angleUs(90 + DIR[i] * (jointOut(i) - NEUTRAL[i]) + TRIM[i]))
    drv.servosUs(us)
}

function oscPose(m: number, ph: number, out: number[]) {
    const mv = MOVES[m]
    for (let i = 0; i < 6; i++)
        out[i] = mv[1][i] + mv[0][i] * Math.sin(2 * Math.PI * ph + mv[2][i] * (Math.PI / 180))
}

function setHome(p: number[]) { for (let i = 0; i < 6; i++) p[i] = HOME[i] }

function startMove(m: number, n: number) {
    if (move != m) {
        for (let i = 0; i < 6; i++) bfrom[i] = cur[i]
        blend = 0
        if (move == NO_MOVE) phase = 0
    }
    move = m
    cycles = n
}

function stopMove() { move = NO_MOVE; setHome(tgt) }

function stopAll() { action = null; calibrating = false; stopMove() }

function nextStep() {
    actionIdx++
    if (actionIdx >= action.length) { action = null; stopMove(); return }
    const st = action[actionIdx]
    move = NO_MOVE
    if (st[0] >= 0) {
        startMove(st[0], st[1])
        phase = 0
    } else {
        frameStart = now
        for (let i = 0; i < 6; i++) frameFrom[i] = cur[i]
    }
}

function startAction(a: number[][]) {
    move = NO_MOVE
    calibrating = false
    action = a
    actionIdx = -1
    nextStep()
}

function drive(m: number) { action = null; calibrating = false; startMove(m, -1) }

// ---------------- commands ----------------
function handle(c: string) {
    if (c >= "0" && c <= "9") { speedLevel = c.charCodeAt(0) - 48 + 1; return }
    if (c == "F") drive(WALK_F)
    else if (c == "B") drive(WALK_B)
    else if (c == "L") drive(TURN_L)
    else if (c == "R") drive(TURN_R)
    else if (c == "Y") drive(MOON_L)
    else if (c == "T") drive(MOON_R)
    else if (c == "S") { if (!autoMode && !action) stopMove() }
    else if (c == "q") speedLevel = 10
    else if (c == "P") stopAll()
    else if (c == "W") startAction(WAVE_STEPS)
    else if (c == "U") startAction(HANDSUP_STEPS)
    else if (c == "E") startAction(DANCE_STEPS)
    else if (c == "Z") startAction(SWING_X4_STEPS)
    else if (c == "J") startAction(BOUNCE_X4_STEPS)
    else if (c == "X") startAction(TEST_STEPS)
    else if (c == "C") { stopAll(); for (let i = 0; i < 6; i++) tgt[i] = NEUTRAL[i]; calibrating = true }
    else if (c == "A") { autoMode = true; avoidStep = 0; beep(80, 2200) }
    else if (c == "M") { autoMode = false; stopAll() }
    else if (c == "V") music.ringTone(1800)
    else if (c == "v") music.stopAllSounds()
    else if (c == "D") { autoMode = false; stopAll(); music.stopAllSounds() }
    else if (c == "#") { smartApp = true; beep(60, 2600) }
}

// ---------------- auto obstacle avoid ----------------
function autoAvoid() {
    if (avoidStep == 0) {                                    // walk forward until something is close
        if (distCm > 0 && distCm < AVOID_CM) {
            beep(120, 1500)
            drive(WALK_B)
            avoidStep = 1
            avoidUntil = now + 3 * periodMs()
        } else if (move != WALK_F) drive(WALK_F)
    } else if (avoidStep == 1) {                             // back off for 3 steps
        if (now > avoidUntil) {
            drive(Math.randomBoolean() ? TURN_L : TURN_R)
            avoidStep = 2
            avoidUntil = now + 4 * periodMs()
        }
    } else if (now > avoidUntil) avoidStep = 0               // turn away for 4 steps
}

// ---------------- one 20 ms tick (same as Firmware.tick in firmware_sim.py) ----------------
const osc = [0, 0, 0, 0, 0, 0]
function tick() {
    if (autoMode && !action) autoAvoid()
    if (move != NO_MOVE) {
        const T = periodMs()
        phase += TICK_MS / T
        if (cycles >= 0 && phase >= cycles) {
            phase = cycles
            oscPose(move, phase, osc)
            for (let i = 0; i < 6; i++) cur[i] = bfrom[i] + (osc[i] - bfrom[i]) * smooth(blend)
            if (action) nextStep(); else stopMove()
        } else {
            blend = Math.min(1, blend + TICK_MS / (0.25 * T))
            oscPose(move, phase, osc)
            for (let i = 0; i < 6; i++) cur[i] = bfrom[i] + (osc[i] - bfrom[i]) * smooth(blend)
        }
    } else if (action) {
        const st = action[actionIdx]
        let s = (now - frameStart) / (st[1] * 10)
        if (s > 1) s = 1
        for (let i = 0; i < 6; i++) cur[i] = frameFrom[i] + (st[2 + i] - frameFrom[i]) * smooth(s)
        if (s >= 1) nextStep()
    } else {
        for (let i = 0; i < 6; i++) cur[i] += clamp(tgt[i] - cur[i], -MAX_STEP, MAX_STEP)
    }
}

// ---------------- display: the forehead screen ----------------
let shown = -1
function face() {
    let f = 0
    if (calibrating) f = 1
    else if (autoMode) f = 2
    else if (action) f = 3
    else if (move != NO_MOVE) f = 4
    else if (link.connected) f = 5
    if (f == shown) return
    shown = f
    if (f == 0) basic.showIcon(IconNames.Asleep)
    else if (f == 1) basic.showIcon(IconNames.Target)
    else if (f == 2) basic.showIcon(IconNames.Surprised)
    else if (f == 3) basic.showIcon(IconNames.Happy)
    else if (f == 4) basic.showIcon(IconNames.Duck)
    else basic.showIcon(IconNames.Yes)
}

input.onButtonPressed(Button.A, function () { handle("C") })
input.onButtonPressed(Button.B, function () { handle("W") })
input.onButtonPressed(Button.AB, function () { handle(autoMode ? "M" : "A") })

// ---------------- start ----------------
sonar.setPins(DigitalPin.P1, DigitalPin.P2)
drv.init()
setHome(cur)
setHome(tgt)
for (let i = 0; i < 6; i++) { bfrom[i] = cur[i]; frameFrom[i] = cur[i] }
for (let i = 0; i < 6; i++) {                 // one servo at a time: gentle on the battery
    drv.servoUs(i + 1, drv.angleUs(90 + DIR[i] * (cur[i] - NEUTRAL[i]) + TRIM[i]))
    basic.pause(150)
}
link.start(handle)
beep(70, 2200)
basic.pause(120)
beep(70, 2800)

// ultrasonic + telemetry, 10 x per second
control.inBackground(function () {
    let n = 0
    while (true) {
        distCm = sonar.cm()
        if (smartApp && ++n % 5 == 0)
            link.send("Eyes " + (distCm >= 400 ? "--" : "" + distCm) + " cm" + (autoMode ? "   AUTO" : ""))
        basic.pause(100)
    }
})

// 50 Hz motion loop
let lastTick = control.millis()
basic.forever(function () {
    now = control.millis()
    if (now - lastTick < TICK_MS) {
        basic.pause(TICK_MS - (now - lastTick))
        return
    }
    lastTick += TICK_MS
    if (now - lastTick > 100) lastTick = now            // fell far behind: do not race to catch up
    // connection-lost failsafe (only with the app, which repeats held buttons)
    if (smartApp && !autoMode && !action && move != NO_MOVE && now - link.lastCmd > FAILSAFE_MS) stopMove()
    tick()
    writeServos()
    face()
})
