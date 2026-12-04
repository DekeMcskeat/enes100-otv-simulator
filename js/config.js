// config.js
// Every tunable number in the simulator lives here.
// Units: meters, seconds, radians, unless the name says otherwise (_ms, _us, _cm, _deg).
// The Config tab shows this as JSON so you can edit any value.
// Values marked "TBD" in a comment are placeholders: replace them with your real measurements.

var SIM = (typeof SIM !== 'undefined') ? SIM : {};

SIM.DEFAULT_CONFIG = {
  arena: {
    width: 4.0,
    height: 2.0,
    // Zone boundaries along x (from the arena PDF): landing 0-0.8, obstacles 0.8-2.8, open 2.8-3.4, goal 3.4-4.0
    landing_end_x: 0.8,
    obstacle_end_x: 2.8,
    open_end_x: 3.4,
    squareA: { x: 0.4, y: 1.6 },        // start (your measurement; the PDF drawing says 0.5, 1.5)
    squareB: { x: 0.41, y: 0.55 },      // mission site CENTER. Your measurement: its front face (LEDs, ball holes) is at (0.41, 0.65)
    square_size: 0.4,                    // blue square size (read off the PDF drawing, ~0.4 m)
    start_square: 'A',                   // 'A' = always start top, site bottom (your runs); 'B'; or 'random' (PDF rule)
    site_jitter: 0.0,                    // 0 = site always exactly centered in its square (PDF allows up to 0.05 m)
    site_size: 0.20,                     // mission details: fuel cell apparatus is ~200 x 200 mm (165 mm tall)
    site_solid: true,                    // touching the site counts as a collision
    site_front_overhang: 0.04,           // the OTV's front may reach this far over the site's front face (your ball-drop pose does ~3 cm)
    blue_line_width: 0.0285,             // 28.5 mm line between A and B (drawn only)
    // Obstacles (PDF): column centers x = 1.5 and 2.3. The PDF drawing shows THREE rows,
    // centered at y = 0.5, 1.0, 1.5 (bottom obstacle edge at 0.25 m, 0.5 m between markers).
    obstacle_columns_x: [1.5, 2.3],
    obstacle_rows_y: [0.5, 1.0, 1.5],
    obstacle_size_x: 0.2,
    obstacle_size_y: 0.5,
    limbo: {
      x: 3.4,                 // center x of the limbo rod
      y0: 1.0, y1: 2.0,       // top half of the arena
      clearance: 0.184,       // ground clearance under the rod
      rod_diameter: 0.025,
      wall_width: 0.22,       // side walls at each end (y 1.0-1.22 and 1.78-2.0)
      wall_thickness: 0.05    // wall thickness in x: NOT in the PDF, a guess
    },
    log: { x: 3.4, y0: 0.0, y1: 1.0, radius: 0.05 },
    goal_x: 3.6,               // drawn only. Success = the WHOLE OTV is past the limbo's far side (x = 3.425), no collisions
    walls_seen_by_ultrasonic: true,   // assume the arena has side walls the sensor can see
    rumble_seen_by_ultrasonic: false  // toggle (default off, as you asked)
  },

  otv: {
    length: 0.35,             // body length along heading
    width: 0.25,              // body width
    height: 0.179,            // must be < limbo clearance (0.184) to pass under
    // Mecanum geometry: wheel contact points at (+-lx, +-ly) from the center.
    wheel_lx: 0.12,           // guess: half the wheelbase
    wheel_ly: 0.11,           // guess: half the track
    marker_forward: 0.127,    // ArUco marker is 5 in (12.7 cm) ahead of the OTV center; the vision system reports the MARKER
    wheel_diameter: 0.097,    // 97 mm mecanum wheels (for reference: 3 cm/s = about 5.9 rpm)
    // Roller layout. "X" = the standard mecanum layout (the only one that can spin in place well).
    // "O" = rollers mounted the other way round. Warning: with a near-square wheel layout the O layout
    // can barely spin, so the model becomes extreme. Kept only for experiments.
    roller_layout: 'X',
    // Measured by you:
    speed_at_255: 0.061,      // m/s straight at PWM 255: 12 rpm x 97 mm wheel (pi x 0.097 m x 12/60 s). Scales linearly with PWM
    turn_rate_at_ref: 0.314,  // rad/s spin in place at PWM turn_ref_pwm (pi per 10 s)
    turn_ref_pwm: 55,
    // Which H-bridge direction counts as "wheel forward" for each motor.
    // +1: IN1 HIGH / IN2 LOW drives the wheel forward. -1: the motor is wired the other way.
    // Default: right-back is reversed, because that is what makes your forwardDrive() drive straight
    // (your code writes IN_RIGHT_B_1 LOW / IN_RIGHT_B_2 HIGH for "forward").
    motor_polarity: { LF: 1, LB: 1, RF: 1, RB: -1 },
    // Known hardware fault
    defect_on: true,
    front_right_efficiency: 0.7,   // 0.3 - 1.0, speed the weak wheel reaches vs the others
    // How the yaw caused by the weak wheel is computed:
    //  "none":     the weak wheel only slows/slides the OTV, no heading change (your call: tilt is negligible)
    //  "geometry": from real wheel positions (physical)
    //  "measured": scaled like your measured turn rate (about 11x stronger, see README)
    defect_yaw_model: 'none',
    slip_noise: 0.03,         // random per-wheel speed noise (fraction, std dev), re-drawn every 100 ms
    log_climb_speed_factor: 0.4,   // speed multiplier while climbing the log
    rumble_speed_factor: 0.6,      // speed multiplier on the rumble
    rumble_lateral_drift_sd: 0.01, // m/s random sideways drift on the rumble
    rumble_yaw_drift_sd: 0.05      // rad/s random yaw drift on the rumble
  },

  // Which Arduino pin goes to which motor (pin NUMBERS; the sim reads pins, not your variable names).
  // Default = what your sketch's constants say.
  wiring: {
    LF: { en: 5, in1: 22, in2: 24 },
    LB: { en: 6, in1: 26, in2: 28 },
    RF: { en: 3, in1: 29, in2: 27 },
    RB: { en: 4, in1: 25, in2: 23 }
  },

  ultrasonic: {
    trig_pin: 'A8',
    echo_pin: 'A9',
    side: 'right',            // faces heading - 90 deg
    mount_forward: 0.0,       // sensor position along the body (m from center, + = front)
    max_range_cm: 400,
    min_range_cm: 2,
    beam_angle_deg: 15,       // full cone angle
    noise_cm: 0.5,            // std dev
    no_echo_us: 38000,        // HC-SR04 echo pulse length when nothing is in range
    sound_cm_per_us: 0.0343   // same number as your code
  },

  vision: {
    update_hz: 10,
    latency_ms: 100,          // guess: age of the newest pose when you ask for it
    pos_noise_m: 0.005,       // std dev of x/y
    theta_noise_rad: 0.01,
    dropouts_on: false,
    dropout_rate_per_s: 0.05, // how often a dropout starts
    dropout_mean_s: 0.5       // average dropout length
  },

  arduino: {
    // Time costs (guesses, change them if you measure them)
    enes_call_latency_ms: 10,   // each getX/getY/getTheta/isVisible waits for the WiFi module
    enes_print_latency_ms: 5,   // each Enes100.print/println
    enes_begin_ms: 1000,
    cpu_us_per_statement: 4,
    pulsein_timeout_us: 1000000
  },

  run: {
    timeout_s: 900,
    stuck_window_s: 60,         // no progress for this long = stuck
    stuck_min_move_m: 0.03,
    stuck_min_turn_rad: 0.3,    // ...and turned less than this (so slow, careful alignment is not called stuck)
    lost_vision_s: 5,           // marker invisible this long = lost vision
    stop_on_print: 'DONE',      // stop the run when the sketch prints this text (staged.ino prints "STAGE n DONE"); '' = off
    stop_on_goal: true,         // real Arduino would run loop() again; untick to watch that
    physics_dt_ms: 5,
    start_heading_margin: 0.0   // headings drawn from (0, pi) or (-pi, 0), open interval
  },

  calibration: {
    target_offset_cm: 5,        // your rough real-world number: offset LEFT of heading at the site
    real_end: null              // {x, y, theta?, note} where your real OTV ended / got stuck
  },

  mission: {
    // Photoresistors on the BACK of the OTV, A0-A4, left to right (left = OTV's left).
    sensor_names: ['White', 'Red', 'Yellow', 'Green', 'Blue'],
    sensor_spacing: 0.02,       // about a fingertip apart (your estimate), same as the LEDs
    sensor_back_inset: 0.0,     // photoresistors are right at the back edge
    // LEDs on the mission site, same order. Positions relative to the site marker (world frame).
    led_spacing: 0.02,          // about a fingertip apart, lined up with the photoresistors
    led_row_center: { dx: 0.0, dy: 0.10 },  // LEDs are on the side facing the start (A, top): the top face, y + 0.10. Row center along x: TBD
    led_row_direction_deg: 0,   // TBD: 0 = row runs along +x (White at the -x end)
    light_height: 0.03,         // brightness model 1/(d^2 + h^2): only ONE LED is lit; the brightest photoresistor names its color
    // Servo arm for voltage + marble drop (pin 9), sweeps 10 -> 45 deg -> back
    servo_pin: 9,
    servo_from_deg: 10,
    servo_to_deg: 45,
    servo_sweep_time_s: 0.05,   // your code sweeps almost instantly (float pos truncated to int)
    // Arm: by default it swings in a vertical plane, reaching out over the BACK of the OTV and down.
    arm_plane: 'vertical',      // 'vertical' (reaches back and down) or 'horizontal' (swings flat like a gate)
    // Default design: arm LEVEL when the servo is at 45 deg, with two probes, one over each pad.
    // Numbers come from the Mission tab calculator at the stage-4 stop (back edge 2 cm from the LEDs).
    arm_length: 0.18,           // pivot to arm end
    arm_pivot: { forward: -0.155, left: 0.0, height: 0.19 },  // TBD: servo shaft: 2 cm in from the back edge, ~1 cm above the 17.9 cm top
    arm_offset_deg: -45,        // arm angle BELOW horizontal = servo angle + this (so 45 deg on the servo = level)
    arm_touch_angle_deg: 0,     // calculator: arm angle below horizontal when touching (0 = level)
    arm_probes: [               // probes stick out of the arm at a right angle (straight down when level)
      { at: 0.11, drop: 0.025, pad: 'front' },   // 'at' = meters from the pivot along the arm, 'drop' = probe length
      { at: 0.17, drop: 0.025, pad: 'back' }
    ],
    arm_zero_dir_deg: 180,      // which way the arm reaches, relative to the heading (180 = straight back)
    // Fuel cell contact pads (mission details): on top of the 165 mm box, middle panel, one in the
    // front half (the LED side) and one in the back half. 25 x 55 mm each, 35 mm apart (+-5 mm).
    pad_height: 0.165,
    pad_size_along: 0.025,      // front-to-back size (assumed: the 25 mm side runs front-to-back)
    pad_size_across: 0.055,     // left-to-right size
    pad_gap: 0.035,             // edge to edge
    arm_tolerance: 0.02
  }
};

// Small helper: deep copy (config objects are plain JSON)
SIM.clone = function (o) { return JSON.parse(JSON.stringify(o)); };
