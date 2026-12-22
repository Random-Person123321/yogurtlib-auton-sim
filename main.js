// YogurtLib Auton Sim
//
// Units: inches. Field center is (0, 0), field spans -72..72 on x and y.
// Heading: math convention, degrees (east = 0, north = 90, CCW positive).


// ---------------------------------------------------------------------------
// Constants
// ---------------------------------------------------------------------------

const FIELD_SIZE = 144;   // in
const TILE_SIZE = 24;     // in
const CANVAS_SIZE = 720;  // px

const ROBOT_WIDTH = 15;   // in
const ROBOT_LENGTH = 15;  // in

const canvas = document.getElementById("field");
const ctx = canvas.getContext("2d");
canvas.width = CANVAS_SIZE;
canvas.height = CANVAS_SIZE;


// ---------------------------------------------------------------------------
// Math
// ---------------------------------------------------------------------------

function deg2rad(deg) {
    return deg * Math.PI / 180;
}

//Same as YogurtLib's helpers
function rad2deg(r) {
    return r * 180.0 / Math.PI;
}

function wrapDeg(deg) {
    deg = (deg % 360 + 360) % 360; // Make sure it is positive remainder
    if (deg > 180) deg -= 360; // Wrap to -180 to +180
    return deg;
}

// Shortest signed angle from current to target, in [-180, 180].
function angleDiffDeg(target, current) {
    return wrapDeg(target - current);
}


// ---------------------------------------------------------------------------
// Drawing
// ---------------------------------------------------------------------------

// Field point (in) -> canvas point (px).
function fieldToCanvas(x, y) {
    let px = canvas.width / 2 + inchesToPixels(x);
    let py = canvas.height / 2 - inchesToPixels(y); // y is flipped for canvas
    return { px: px, py: py };
}

// Length (in) -> length (px).
function inchesToPixels(inches) {
    return inches * CANVAS_SIZE / FIELD_SIZE;
}

function drawDot(x, y, color) {
    const { px, py } = fieldToCanvas(x, y);
    ctx.fillStyle = color;
    ctx.beginPath(); // Begin path to not let js redraw everything
    ctx.arc(px, py, 5, 0, Math.PI * 2);
    ctx.fill();
}

function drawField() { // Draws the grids onto the fields
    ctx.fillStyle = "#3a3d45";
    ctx.fillRect(0, 0, CANVAS_SIZE, CANVAS_SIZE);

    const half = FIELD_SIZE / 2;
    ctx.strokeStyle = "#5a5e68";
    ctx.lineWidth = 1;

    for (let i = 0; i <= FIELD_SIZE / TILE_SIZE; i++) {
        const v = i * TILE_SIZE - half; // tile line position in inches

        // Draws vertical line connecting top to bottom
        const top = fieldToCanvas(v, half);
        const bottom = fieldToCanvas(v, -half);
        ctx.beginPath(); // Begin path to not let js redraw everything
        ctx.moveTo(top.px, top.py);
        ctx.lineTo(bottom.px, bottom.py);
        ctx.stroke();

        // Draws horizontal line at positions v
        const left = fieldToCanvas(-half, v);
        const right = fieldToCanvas(half, v);
        ctx.beginPath();
        ctx.moveTo(left.px, left.py);
        ctx.lineTo(right.px, right.py);
        ctx.stroke();
    }
}

// style: "solid" (true pose) or "ghost" (believed pose)
function drawRobot(pose, style) {
    // Converting robot coordinates to field coordinates, then to canvas coordinates
    const theta = deg2rad(pose.theta);
    const cos = Math.cos(theta), sin = Math.sin(theta); // forward * cos = x, forward * sin = y

    function toCanvas(forward, left) { // Converts to field coordinates by adding on to center pose, then to canvas
        let fieldX = pose.x + forward * cos - left * sin; // + (-left) * sin(theta)
        let fieldY = pose.y + forward * sin + left * cos; // + (left) * cos(theta)
        return fieldToCanvas(fieldX, fieldY);
    }


    const halfL = ROBOT_LENGTH / 2, halfW = ROBOT_WIDTH / 2;
    const corners = [ toCanvas(halfL, -halfW), 
                      toCanvas(halfL, halfW), 
                      toCanvas(-halfL, halfW), 
                      toCanvas(-halfL, -halfW) ];
                
    ctx.beginPath(); // Begin path to not let js redraw everything
    ctx.moveTo(corners[0].px, corners[0].py); // Move to the first corner

    for (let i = 1; i < corners.length; i++) ctx.lineTo(corners[i].px, corners[i].py); // Joins
    ctx.closePath(); // Closes

    if (style === "solid") { // Finally decide colour
        ctx.fillStyle = "#f5c542";
        ctx.fill(); // Fill
    } else {
        ctx.strokeStyle = "#8ab4f8";
        ctx.lineWidth = 2;
        ctx.stroke(); // Outline
    }

    // heading line from center of the robot to the front
    const center = toCanvas(0, 0), front = toCanvas(halfL, 0);
    ctx.strokeStyle = style === "solid" ? "#1a1a1a" : "#8ab4f8";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(center.px, center.py);
    ctx.lineTo(front.px, front.py);
    ctx.stroke();
}


// ---------------------------------------------------------------------------
// Poses
// ---------------------------------------------------------------------------

const truePose = { x: 0, y: 0, theta: 90 };      // actual position
const believedPose = { x: 0, y: 0, theta: 90 };  // what odometry/MCL thinks


// ---------------------------------------------------------------------------
// Route: mirrors yogurt::Drivetrain calls (dt.hpp), same argument names
// ---------------------------------------------------------------------------

const START_POSE = { x: -48, y: -48, theta: 90 };

const route = [
    { fn: "driveStraight", args: { distanceInches: 48, timeoutMs: 2000 }, params: {}, async: false },
    { fn: "turnToHeading", args: { targetDeg: 0, timeoutMs: 1000 },       params: {}, async: false },
    { fn: "driveStraight", args: { distanceInches: 48, timeoutMs: 2000 }, params: {}, async: false },
    { fn: "turnToHeading", args: { targetDeg: -90, timeoutMs: 1000 },     params: {}, async: false },
    { fn: "turnToPoint",  args: { x: 48, y: 48, timeoutMs: 1000 }, params: {}, async: false },
    { fn: "driveToPoint", args: { x: 48, y: -48, turnTimeout: 1000, driveTimeout: 2000 }, params: { usePurePursuit: false }, async: false },
    { fn: "driveToPose",  args: { x: 0, y: 0, headingDeg: 90, turnTimeout: 1000, driveTimeout: 2000 }, params: { usePurePursuit: false, reversed: true }, async: false },
];

// -------------------------------------------------------------------------------------------
// Drive model: tank drive with simple voltage control(comments to keep consistent :sob:)
// -------------------------------------------------------------------------------------------

const TRACK_WIDTH = 12; // in
const MAX_WHEEL_SPEED = 60; // in/s at full speed
const MOTOR_LAG = 0.1; // s, motor lag

const MAX_VOLT = 12000; // mV, max voltage for VEX

const voltage = { left: 0, right: 0 }; // commands sent to the motors (setVoltage())
const wheels = { left: 0, right: 0 }; // "actual" wheel speeds (in/s)

function clamp(v, lo, hi) {
    return Math.max(lo, Math.min(hi, v));
}

function setVoltage(left, right) { // Like function in YL
    voltage.left = clamp(left, -MAX_VOLT, MAX_VOLT);
    voltage.right = clamp(right, -MAX_VOLT, MAX_VOLT);
}

function updatePose(dt) {
    const alpha = 1 - Math.exp(-dt / MOTOR_LAG); // Exponential factor, mimics motor acceleration from motor lag

    for (const side of ["left", "right"]) { // auto side : ["left", "right"]
        let targetSpeed = voltage[side] / MAX_VOLT * MAX_WHEEL_SPEED;
        wheels[side] += (targetSpeed - wheels[side]) * alpha; // Slowly speed up motors to target speed
    }

    const v = (wheels.left + wheels.right) / 2; //in/s
    const turn = (wheels.right - wheels.left) / TRACK_WIDTH; // Turn rate, rad/s

    // Same update math as YogurtLib's odomLoop
    const dTheta = turn * dt;
    const mid = deg2rad(truePose.theta) + dTheta / 2;
    truePose.x += v * dt * Math.cos(mid); // Update to field convention using heading
    truePose.y += v * dt * Math.sin(mid);
    truePose.theta += rad2deg(dTheta); // internally unwrapped
}

// ---------------------------------------------------------------------------
// Motions (kinematic, no physics yet)
// ---------------------------------------------------------------------------

const DRIVE_SPEED = 40;  // in/s
const TURN_SPEED  = 180;  // deg/s

const driveSettings = { kp: 600, kd: 25, ks: 900, errTol: 0.5, velTol: 1.0, headingKp: 150};
const turnSettings  = { kp: 120, kd: 10, ks: 1100, errTol: 1.0, velTol: 5 };

let commandIndex = 0;
let activeMotion = null;

// A motion is { update(dt) -> true when finished }.
function startMotion(cmd) {
    switch (cmd.fn) {
        case "driveStraight": return makeDriveStraight(cmd);
        case "turnToHeading": return makeTurnToHeading(cmd);
        case "turnToPoint":   return makeTurnToPoint(cmd);
        case "driveToPoint":  return makeDriveToPoint(cmd);
        case "driveToPose":   return makeDriveToPose(cmd);
        default:
        console.warn("Unsupported command: " + cmd.fn);
        return null;
    }
}

function makeDriveStraight(cmd) {
    const distance = cmd.args.distanceInches; // Distance, loaded from the start motion commands which is
                                              // taken from the path configs(route)
    const startHeading = truePose.theta; // Current robot heading in degrees, recorded for driveStraight
    const theta = deg2rad(startHeading); // Current robot heading in radians
    
    const targetX = truePose.x + distance * Math.cos(theta); // Same code that converts robot pose to field convention
    const targetY = truePose.y + distance * Math.sin(theta);
    const timeOutMs = cmd.args.timeoutMs;
    let elapsedMs = 0;
    let prevErr = null;

    function update(dt) {
        let dx = targetX - truePose.x, dy = targetY - truePose.y;
        elapsedMs += dt * 1000;

        const distErr = dx * Math.cos(theta) + dy * Math.sin(theta); // Signed error along the heading
        const speed = (wheels.left + wheels.right) / 2; // current speed
        if (Math.abs(distErr) < driveSettings.errTol && Math.abs(speed) < driveSettings.velTol) {
            setVoltage(0, 0);
            console.log("drivesStraight settled.");
            return true; // If we are within the error and speed tolerance, we are done
        }
        if (elapsedMs > timeOutMs) {
            setVoltage(0, 0);
            console.warn("driveStraight timeout.");
            return true; // Exit
        }

        const dErr = prevErr === null ? 0 : (prevErr - distErr) / dt;
        prevErr = distErr;

        let drive = driveSettings.kp * distErr - driveSettings.kd * dErr;
        if (Math.abs(distErr) > driveSettings.errTol) drive += Math.sign(distErr) * driveSettings.ks; // Ks constant feedforward
        drive = clamp(drive, -MAX_VOLT, MAX_VOLT);

        const headingErr = angleDiffDeg(startHeading, truePose.theta);
        let turn = driveSettings.headingKp * headingErr;

        // Compute left vs right voltage
        let left = drive - turn, right = drive + turn; 

        // Desaturation so turn takes priority to ensure correct heading
        let m = Math.max(Math.abs(left), Math.abs(right));
        if (m > MAX_VOLT) { // If one is greater than maxmum allowed, desaturate
            left *= MAX_VOLT / m;
            right *= MAX_VOLT / m;
        }
        
        setVoltage(left, right); // Set both sides to move
        return false;
    }
    return { update: update }; // Pass the function itself back without calling it
}

function makeTurnToHeading(cmd) {
    const timeoutMs = cmd.args.timeoutMs;
    let elapsedMs = 0;
    let prevErr = null;

    function update(dt) {
        elapsedMs += dt * 1000;

        const error = angleDiffDeg(cmd.args.targetDeg, truePose.theta); // angleDiffDeg returns the wrapped short way around
        const turnRate = rad2deg((wheels.right - wheels.left) / TRACK_WIDTH); // deg/s

        if (Math.abs(error) < turnSettings.errTol && Math.abs(turnRate) < turnSettings.velTol) { // exit tolerances
            setVoltage(0, 0);
            console.log("turnToHeading settled.");
            return true;
        }
        if (elapsedMs > timeoutMs) { //timeout
            setVoltage(0, 0);
            console.warn("turnToHeading timeout.");
            return true;
        }

        const dErr = prevErr === null ? 0 : (prevErr - error) / dt; // calculate the change in error for d term over time period ()
        prevErr = error;

        let out = turnSettings.kp * error - turnSettings.kd * dErr;
        if (Math.abs(error) > turnSettings.errTol) out += Math.sign(error) * turnSettings.ks; // like turnKs, feedforward against "friction"
        
        out = clamp(out, -MAX_VOLT, MAX_VOLT);
        setVoltage(-out, out);
        return false;
    }
    return { update: update };
}

function makeTurnToPoint(cmd) {
    const timeOutMs = cmd.args.timeoutMs;
    const p = cmd.params || {}; // Javascript, fallback to empty if no params so there is no undefined behaviour
    const dx = cmd.args.x - truePose.x, dy = cmd.args.y - truePose.y;
    
    let heading = rad2deg(Math.atan2(dy, dx));
    if (p.reversed) heading += 180.0; // if reversed, face backwards

    return makeTurnToHeading({ args: { targetDeg: heading, timeoutMs: timeOutMs } });
}

function makeDriveToPoint(cmd) {
    const {x, y, turnTimeout, driveTimeout} = cmd.args; // Like the C++ constuction things: [x, y] = pair
    const p = cmd.params || {}; // Params or empty
    if (p.usePurePursuit !== false) {
        console.warn("No pure pursuit"); // At least for now, way too complicated to transfer over
    }
    const sign = p.reversed ? -1 : 1;

    return sequenceRunner([ // Passes lambdas over to sequenceRunner to build and run the functions at their appropriate times
        () => makeTurnToPoint({ args: { x, y, timeoutMs: turnTimeout }, params: { reversed: p.reversed } }),
        () => makeDriveStraight({ // Lambda takes no arguments but parameters are passed in to makes for the drive motions later on
            args: { distanceInches: sign * Math.hypot(x - truePose.x, y - truePose.y), timeoutMs: driveTimeout }
        })
    ]);
}

function makeDriveToPose(cmd) {
    const {x, y, headingDeg, turnTimeout, driveTimeout} = cmd.args; // Construction things again
    // The lambdas only build their steps when they are called so coordinates are at the right time
    return sequenceRunner([ // Build sequence to run, each layer would call its update functions and would only run current step
        () => makeDriveToPoint({ args: { x, y, turnTimeout, driveTimeout }, params: cmd.params }),
        () => makeTurnToHeading({ args: { targetDeg: headingDeg, timeoutMs: turnTimeout } }),
    ]);
}

// AVery essential function, has it own update that command runner can call, but it runs its own sequence of events for multiple connected motions
function sequenceRunner(builders) { // Like those in the moveTo functions, command runner treats this as one "motion" and it handles its own sequences
    let i = 0;
    let current = null; // Current motion that is running, this is to ensure that when a motion is built and ready to run, 
                        // it is taking the correct coordinate from the right point in time right before it starts instead of all at the start

    function update(dt) {
        if (current === null) { // Not started or done the motions
            if (i >= builders.length) return true; // all done
            current = builders[i++](); // Move on to the next motion
        }
        if (current.update(dt)) current = null; // Current running motion is done, complete or move on; this rums each motion's "update" function
        return current === null && i >= builders.length; // If no motion is running and we are past the last motion, return true
    }

    return { update: update };
}

function updateRunner(dt) {
    if (activeMotion == null && commandIndex < route.length) {
        activeMotion = startMotion(route[commandIndex++]); // Hoping the ++ works the same as it does in Cpp
    }
    else if (activeMotion != null) {
        let done = activeMotion.update(dt);
        if (done) activeMotion = null;
    }
}

// ---------------------------------------------------------------------------
// Draw trail
// ---------------------------------------------------------------------------

const trueTrail = [];
const believedTrail = [];
const trailMinStep = 0.5; // in

function recordTrail(trail, pose) {
    const last = trail[trail.length - 1];
    if (trail.length == 0 || Math.hypot(pose.x - last.x, pose.y - last.y) >= trailMinStep) { // When nothing is stored in the trail yet or when we have moved the minimum amount of distance
        trail.push({ x: pose.x, y: pose.y }); // passes in raw values instead of copying the object
    }
}

function drawTrail(trail, color) { // Draws out the trail with ctx like we do with robot
    if (trail.length < 2) return;
    ctx.strokeStyle = color;
    ctx.lineWidth = 2;
    ctx.beginPath(); // Begin path to not let js redraw everything
    const first = fieldToCanvas(trail[0].x, trail[0].y);
    ctx.moveTo(first.px, first.py); // Start path at first coordinate
    for (let i = 1; i < trail.length; i++) { // Draw to each point
        const pt = fieldToCanvas(trail[i].x, trail[i].y); // converts to canvas pixels like above
        ctx.lineTo(pt.px, pt.py);
    }
    ctx.stroke();
}

// ---------------------------------------------------------------------------
// Main loop
// ---------------------------------------------------------------------------

let playing = false;
let speedMultiplier = 1;
let lastTime = null;

function resetSim() {
    Object.assign(truePose, START_POSE);
    Object.assign(believedPose, START_POSE);
    trueTrail.length = 0; // Clears on a global scale in place as opposed to pointing towards a new array []
    believedTrail.length = 0;
    commandIndex = 0;
    activeMotion = null;

    setVoltage(0, 0);
    wheels.left = wheels.right = 0;
    bufferTime = 0;
}

const TICK = 0.01; //s per frame
let bufferTime = 0; // For the same constant refresh rate on differnt screen/browser refresh rates

function frame(now) {
    if (lastTime === null) lastTime = now;
    const dt = Math.min((now - lastTime) / 1000, 0.05) * speedMultiplier; // cap so tab switches don't teleport
    lastTime = now;

    if (playing) {
        bufferTime += dt;
        while (bufferTime >= TICK) {
            updateRunner(TICK);
            updatePose(TICK);
            Object.assign(believedPose, truePose); // no noise yet
            recordTrail(trueTrail, truePose); // each tick frame, record the position of the poses for trail to draw back
            recordTrail(believedTrail, believedPose)
            bufferTime -= TICK;
        }
    }

    drawField();
    // Temp: Looks gray as noise isn't added yet, seperately draws their colour correctly
    drawTrail(believedTrail, "#8ab4f880"); // Draws trails under robot
    drawTrail(trueTrail, "#f5c54280"); // Same colour, more transparent
    drawRobot(believedPose, "ghost");
    drawRobot(truePose, "solid");
    updatePanel();

    requestAnimationFrame(frame);
}


// ---------------------------------------------------------------------------
// Side panel
// ---------------------------------------------------------------------------

function poseText(p) {
    return `x: ${p.x.toFixed(1)}  y: ${p.y.toFixed(1)}  θ: ${p.theta.toFixed(1)}°`;
}

function updatePanel() {
    document.getElementById("truePoseText").textContent = poseText(truePose);
    document.getElementById("believedPoseText").textContent = poseText(believedPose);
    const cmd = route[commandIndex - 1];
    document.getElementById("commandText").textContent =
    activeMotion && cmd ? `${cmd.fn}(${Object.values(cmd.args).join(", ")})` : "idle";
}

const playBtn = document.getElementById("playBtn");
playBtn.addEventListener("click", () => {
    playing = !playing;
    playBtn.textContent = playing ? "Pause" : "Play";
});

document.getElementById("resetBtn").addEventListener("click", () => {
    resetSim();
    playing = false;
    playBtn.textContent = "Play";
});

document.getElementById("speedSlider").addEventListener("input", (e) => {
    speedMultiplier = Number(e.target.value);
    document.getElementById("speedLabel").textContent = speedMultiplier + "x";
});

resetSim();
requestAnimationFrame(frame);