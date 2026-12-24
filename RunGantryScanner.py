#!/usr/bin/env python3
"""
Run Gantry Scanner
--------------------------------------
What this script does:
  1. Prompts for a requested Z-bed startup lift (in mm) before initializing motion.
  2. Sets up BCM GPIO pins for X, Y, Z3, Z4 (RPi.GPIO) and Z5 (gpiozero for A4988).
  3. Reads the HG-C1200 distance sensor through an ADS1115 ADC over I2C (A0).
  4. Lifts the Z bed in 1 mm stages (Z3 & Z4 together by 1 mm, then Z5 by 1 mm at
     2x A4988 pulses) to reduce twisting/binding on large lifts.
  5. Moves to the scan start corner and runs a back-and-forth ("snake") XY scan,
     writing measurements to LOG_CSV_PATH.
  6. On completion, Ctrl+C, or error, attempts to return X/Y to (0, 0), reset Z
     motors back to their tracked counts, and release GPIO pins.

Important operator assumptions:
  - No endstops/homing sensors: assumes the head starts at your etched reference
    corner and tracks position purely by counting step pulses from (0, 0).
  - Z-bed mechanics: Tr8x8 lead screw (8 mm lead), 1.8 deg motor, TMC2209 at
    1/8 microstepping on Z3/Z4 (200 logical steps/mm), and A4988 at 1/16 on Z5
    (Z5_MICROSTEP_MULTIPLIER = 2).
  - Edit the constants below (pins, box bounds, step spacing, CSV path) before
    running if your hardware or scan area changes.
"""

import csv
import math
import time
import traceback
import board
import busio
import RPi.GPIO as GPIO
from gpiozero import DigitalOutputDevice
from adafruit_ads1x15 import ADS1115, AnalogIn, ads1x15

# --- Pin configuration (BCM numbering; *_INVERT_DIR flips logical forward/back) ---
X_STEP, X_DIR, X_INVERT_DIR = 5, 6, True
Y_STEP, Y_DIR, Y_INVERT_DIR = 23, 24, False

Z3_STEP, Z3_DIR, Z3_INVERT_DIR = 17, 27, True
Z4_STEP, Z4_DIR, Z4_INVERT_DIR = 12, 13, True
Z5_STEP, Z5_DIR, Z5_INVERT_DIR = 16, 26, True  # Managed via gpiozero for A4988

EN_PIN = None  # Optional shared enable pin (active-low if set)

# --- Motion & scan box settings (in motor steps unless marked _MM) ---
STEPS_PER_MM = 40.0
CENTER_X = 9500
CENTER_Y = 11500
HALF_BOX_STEPS = 9000

X_MIN, X_MAX = CENTER_X - HALF_BOX_STEPS, CENTER_X + HALF_BOX_STEPS  # 500, 18500
Y_MIN, Y_MAX = CENTER_Y - HALF_BOX_STEPS, CENTER_Y + HALF_BOX_STEPS  # 2500, 20500

INIT_POS = (X_MIN, Y_MIN)
Y_STEP_MM = 1.5          # Distance between scan rows
X_SAMPLE_MM = 1.5        # Spacing between samples along X
SETTLE_TIME_SEC = 0.0    # Optional pause after moving before reading sensor
LOG_CSV_PATH = "/home/pi/ME74/snake_hgc1200_log.csv"

# --- Z-bed (Tr8x8: 8 mm lead, 1.8 deg motor, 1/8 TMC2209) & A4988 compensation ---
Z_STEPS_PER_MM = 200.0       # 1600 pulses/rev / 8 mm lead = 200 logical steps/mm
Z_CHUNK_MM = 1.0             # Alternate Z3/Z4 and Z5 in 1 mm increments
Z_RAISE_DIR = 1
Z5_MICROSTEP_MULTIPLIER = 2  # A4988 at 1/16 needs 2x pulses vs TMC2209 at 1/8

# --- HG-C1200 + voltage divider calibration ---
DIVIDER_RATIO = 0.5      # ADC sees half of sensor voltage
OUT_OF_RANGE_V = 5.05    # Flag readings above this as out_of_range
BED_RELATIVE_MM = -61.8  # Reference offset to express height relative to bed

# --- Step timing (half-period delays; smaller = faster, riskier for stalling) ---
STEP_DELAY = 0.00025
Z5_STEP_DELAY = STEP_DELAY / Z5_MICROSTEP_MULTIPLIER

RPI_STEP_PINS = (X_STEP, Y_STEP, Z3_STEP, Z4_STEP)
RPI_DIR_PINS = (X_DIR, Y_DIR, Z3_DIR, Z4_DIR)
RPI_Z_STEP_PINS = (Z3_STEP, Z4_STEP)
RPI_Z_DIR_CONFIG = (
    ("z3", Z3_DIR, Z3_INVERT_DIR),
    ("z4", Z4_DIR, Z4_INVERT_DIR),
)


def log(msg):
    # flush=True ensures SSH logs appear immediately instead of buffering
    print(msg, flush=True)


def prompt_z_lift_mm():
    while True:
        raw = input("How much would you like to raise the Z bed (in mm, 0 to skip)? ").strip()
        try:
            value = float(raw)
        except ValueError:
            log("Please enter a valid number (for example: 0, 5, or 10.5).")
            continue
        if not math.isfinite(value) or value < 0:
            log("Please enter 0 or a positive number of mm.")
            continue
        return value


def setup_rpi_gpio():
    log("[1/3] Setting up RPi.GPIO pins for X, Y, Z3, Z4...")
    GPIO.setmode(GPIO.BCM)
    for pin in (*RPI_STEP_PINS, *RPI_DIR_PINS):
        GPIO.setup(pin, GPIO.OUT)
        GPIO.output(pin, GPIO.LOW)
    if EN_PIN is not None:
        GPIO.setup(EN_PIN, GPIO.OUT)
        GPIO.output(EN_PIN, GPIO.LOW)
    log("[1/3] RPi.GPIO ready.")


def setup_z5_gpiozero():
    log("[2/3] Setting up gpiozero for Z5 (STEP=GPIO16, DIR=GPIO26)...")
    z5_step_dev = DigitalOutputDevice(Z5_STEP, active_high=True, initial_value=False)
    z5_dir_dev = DigitalOutputDevice(Z5_DIR, active_high=True, initial_value=False)
    log("[2/3] Z5 gpiozero ready.")
    return z5_step_dev, z5_dir_dev


def setup_adc():
    log("[3/3] Initializing I2C and ADS1115...")
    i2c = busio.I2C(board.SCL, board.SDA)
    ads = ADS1115(i2c)
    ads.gain = 1
    ch = AnalogIn(ads, ads1x15.Pin.A0)
    test_v = ch.voltage / DIVIDER_RATIO
    log(f"[3/3] ADS1115 ready. Initial sensor voltage: {test_v:.3f} V")
    return ch


def read_hg_c1200(channel):
    # Convert divided ADC voltage back to sensor output, then map 0-5V -> +/-80mm relative
    sensor_voltage = channel.voltage / DIVIDER_RATIO
    if sensor_voltage > OUT_OF_RANGE_V:
        return sensor_voltage, None, None, None, "out_of_range"
    relative_mm = -80.0 + (sensor_voltage / 5.0) * 160.0
    distance_from_sensor = 200 - relative_mm
    distance_mm = 120.0 + (sensor_voltage / 5.0) * 160.0
    relative_from_bed_mm = relative_mm - BED_RELATIVE_MM
    return sensor_voltage, distance_mm, relative_mm, relative_from_bed_mm, distance_from_sensor, "ok"


def stop_all(z5_step_dev=None):
    for pin in RPI_STEP_PINS:
        GPIO.output(pin, GPIO.LOW)
    if z5_step_dev is not None:
        z5_step_dev.off()


def dir_level(invert, logical_dir):
    is_fwd = logical_dir > 0
    if invert:
        return GPIO.HIGH if is_fwd else GPIO.LOW
    return GPIO.LOW if is_fwd else GPIO.HIGH


def set_rpi_direction(dir_pin, invert, logical_dir):
    GPIO.output(dir_pin, dir_level(invert, logical_dir))
    time.sleep(0.005)


def set_z5_direction(z5_dir_dev, invert, logical_dir):
    is_fwd = logical_dir > 0
    z5_dir_dev.value = is_fwd if invert else (not is_fwd)
    time.sleep(0.005)


def step_axis_to(pos, axis_key, step_pin, dir_pin, invert_dir, target, z5_step_dev=None):
    if pos[axis_key] == target:
        return
    direction = 1 if target > pos[axis_key] else -1
    set_rpi_direction(dir_pin, invert_dir, direction)
    while pos[axis_key] != target:
        GPIO.output(step_pin, GPIO.HIGH)
        pos[axis_key] += direction
        time.sleep(STEP_DELAY)
        GPIO.output(step_pin, GPIO.LOW)
        time.sleep(STEP_DELAY)
    stop_all(z5_step_dev)


def step_z3_z4_only(pos, logical_dir, steps_count):
    if steps_count <= 0:
        return
    for _, dir_pin, invert_dir in RPI_Z_DIR_CONFIG:
        set_rpi_direction(dir_pin, invert_dir, logical_dir)
    for _ in range(steps_count):
        for step_pin in RPI_Z_STEP_PINS:
            GPIO.output(step_pin, GPIO.HIGH)
        for key, _, _ in RPI_Z_DIR_CONFIG:
            pos[key] += logical_dir
        time.sleep(STEP_DELAY)
        for step_pin in RPI_Z_STEP_PINS:
            GPIO.output(step_pin, GPIO.LOW)
        time.sleep(STEP_DELAY)
    stop_all(None)


def step_z5_only(pos, logical_dir, logical_steps_count, z5_step_dev, z5_dir_dev):
    if logical_steps_count <= 0:
        return
    set_z5_direction(z5_dir_dev, Z5_INVERT_DIR, logical_dir)
    # Send 2x pulses to A4988 so Z5 matches the bed travel of Z3/Z4
    z5_raw_pulses = logical_steps_count * Z5_MICROSTEP_MULTIPLIER
    for _ in range(z5_raw_pulses):
        z5_step_dev.on()
        if Z5_STEP_DELAY > 0:
            time.sleep(Z5_STEP_DELAY)
        z5_step_dev.off()
        if Z5_STEP_DELAY > 0:
            time.sleep(Z5_STEP_DELAY)
    pos["z5"] += logical_dir * logical_steps_count
    stop_all(z5_step_dev)


def move_z_bed_alternating(pos, logical_dir, total_mm, z5_step_dev, z5_dir_dev):
    """Move Z bed in 1 mm increments: Z3/Z4 by 1 mm, then Z5 by 1 mm, repeating."""
    if total_mm <= 0:
        return

    chunk_steps = max(1, int(round(Z_CHUNK_MM * Z_STEPS_PER_MM)))
    total_steps = int(round(total_mm * Z_STEPS_PER_MM))
    full_chunks, remainder_steps = divmod(total_steps, chunk_steps)

    action = "Raising" if logical_dir == Z_RAISE_DIR else "Lowering"
    total_chunks = full_chunks + (1 if remainder_steps > 0 else 0)

    for chunk_idx in range(total_chunks):
        steps_this_chunk = chunk_steps if chunk_idx < full_chunks else remainder_steps
        mm_this_chunk = steps_this_chunk / Z_STEPS_PER_MM
        log(
            f"  [{chunk_idx + 1}/{total_chunks}] {action} Z3/Z4 by {mm_this_chunk:.2f} mm "
            f"({steps_this_chunk} steps)..."
        )
        step_z3_z4_only(pos, logical_dir, steps_this_chunk)

        z5_pulses = steps_this_chunk * Z5_MICROSTEP_MULTIPLIER
        log(
            f"  [{chunk_idx + 1}/{total_chunks}] {action} Z5 by {mm_this_chunk:.2f} mm "
            f"({z5_pulses} A4988 pulses)..."
        )
        step_z5_only(pos, logical_dir, steps_this_chunk, z5_step_dev, z5_dir_dev)


def raise_z_bed_startup(pos, lift_mm, z5_step_dev, z5_dir_dev):
    if lift_mm <= 0:
        log("Requested Z lift is 0 mm; skipping startup Z lift.")
        return
    total_steps = int(round(lift_mm * Z_STEPS_PER_MM))
    log(
        f"Raising Z bed by {lift_mm:.2f} mm ({total_steps} logical steps; "
        f"Z5={total_steps * Z5_MICROSTEP_MULTIPLIER} A4988 pulses) in 1 mm stages..."
    )
    move_z_bed_alternating(pos, Z_RAISE_DIR, lift_mm, z5_step_dev, z5_dir_dev)
    log(f"Z bed raised -> Z3={pos['z3']}, Z4={pos['z4']}, Z5={pos['z5']}.")


def reset_z_bed_to_initial(pos, z5_step_dev, z5_dir_dev):
    # Lower any axis that is still above 0 back to its starting step count
    for key, label in (("z3", "Z3"), ("z4", "Z4")):
        current = pos[key]
        if current != 0:
            reset_dir = -Z_RAISE_DIR if current > 0 else Z_RAISE_DIR
            pin = Z3_DIR if key == "z3" else Z4_DIR
            inv = Z3_INVERT_DIR if key == "z3" else Z4_INVERT_DIR
            step_pin = Z3_STEP if key == "z3" else Z4_STEP
            log(f"  Resetting {label} from {current} to 0...")
            set_rpi_direction(pin, inv, reset_dir)
            while pos[key] != 0:
                GPIO.output(step_pin, GPIO.HIGH)
                pos[key] += reset_dir
                time.sleep(STEP_DELAY)
                GPIO.output(step_pin, GPIO.LOW)
                time.sleep(STEP_DELAY)
            stop_all(None)

    if pos["z5"] != 0:
        reset_dir = -Z_RAISE_DIR if pos["z5"] > 0 else Z_RAISE_DIR
        steps_to_reset = abs(pos["z5"])
        log(f"  Resetting Z5 from {pos['z5']} to 0 ({steps_to_reset * Z5_MICROSTEP_MULTIPLIER} pulses)...")
        step_z5_only(pos, reset_dir, steps_to_reset, z5_step_dev, z5_dir_dev)

    log(f"  Z reset complete -> Z3={pos['z3']}, Z4={pos['z4']}, Z5={pos['z5']}.")


def log_lidar_sample(writer, channel, pos, row_idx, sample_idx, t0):
    if SETTLE_TIME_SEC > 0:
        time.sleep(SETTLE_TIME_SEC)
    voltage_v, distance_mm, relative_mm, relative_from_bed_mm, distance_from_sensor_mm, status = read_hg_c1200(channel)
    elapsed = time.monotonic() - t0
    x_mm = pos["x"] / STEPS_PER_MM
    y_mm = pos["y"] / STEPS_PER_MM
    writer.writerow([
        f"{elapsed:.3f}",
        row_idx,
        sample_idx,
        pos["x"],
        pos["y"],
        f"{x_mm:.2f}",
        f"{y_mm:.2f}",
        f"{voltage_v:.4f}",
        "" if distance_mm is None else f"{distance_mm:.2f}",
        "" if relative_mm is None else f"{relative_mm:.2f}",
        "" if relative_from_bed_mm is None else f"{relative_from_bed_mm:.2f}",
         "" if distance_from_sensor_mm is None else f"{distance_from_sensor_mm:.2f}",
        status,
    ])


def build_x_targets(reverse=False):
    x_step_steps = max(1, int(round(X_SAMPLE_MM * STEPS_PER_MM)))
    if not reverse:
        targets = list(range(X_MIN, X_MAX + 1, x_step_steps))
        if targets[-1] != X_MAX:
            targets.append(X_MAX)
        return targets
    targets = list(range(X_MAX, X_MIN - 1, -x_step_steps))
    if targets[-1] != X_MIN:
        targets.append(X_MIN)
    return targets


def move_to_start(pos, z5_step_dev=None):
    target_x, target_y = INIT_POS
    log(f"Moving from ({pos['x']}, {pos['y']}) to start ({target_x}, {target_y})...")
    step_axis_to(pos, "x", X_STEP, X_DIR, X_INVERT_DIR, target_x, z5_step_dev)
    step_axis_to(pos, "y", Y_STEP, Y_DIR, Y_INVERT_DIR, target_y, z5_step_dev)
    stop_all(z5_step_dev)
    log(f"At start position X={pos['x']}, Y={pos['y']}.")


def run_snake_scan_with_lidar(pos, channel, z5_step_dev=None):
    y_step_steps = max(1, int(round(Y_STEP_MM * STEPS_PER_MM)))
    y_positions = list(range(Y_MIN, Y_MAX + 1, y_step_steps))
    if y_positions[-1] != Y_MAX:
        y_positions.append(Y_MAX)

    fwd_x = build_x_targets(reverse=False)
    bwd_x = build_x_targets(reverse=True)
    total_rows = len(y_positions)
    total_scans = total_rows * len(fwd_x)

    log(f"Starting snake scan: {total_rows} rows x {len(fwd_x)} X samples = {total_scans} scans -> {LOG_CSV_PATH}")
    t0 = time.monotonic()

    with open(LOG_CSV_PATH, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow([
            "elapsed_s",
            "row",
            "sample_idx",
            "x_steps",
            "y_steps",
            "x_mm",
            "y_mm",
            "voltage_v",
            "distance_mm",
            "relative_mm",
            "relative from bed",
            "distance_from_sensor_mm"
            "status",
        ])

        for row_idx, target_y in enumerate(y_positions):
            if pos["y"] != target_y:
                step_axis_to(pos, "y", Y_STEP, Y_DIR, Y_INVERT_DIR, target_y, z5_step_dev)

            # Alternate X sweep direction each row ("snake" pattern) to cut travel time
            x_targets = fwd_x if (row_idx % 2 == 0) else bwd_x
            direction_label = "FWD" if (row_idx % 2 == 0) else "BWD"
            log(f"Row {row_idx + 1}/{total_rows} at Y={pos['y']} ({direction_label})")

            for sample_idx, target_x in enumerate(x_targets):
                step_axis_to(pos, "x", X_STEP, X_DIR, X_INVERT_DIR, target_x, z5_step_dev)
                log_lidar_sample(writer, channel, pos, row_idx, sample_idx, t0)

    stop_all(z5_step_dev)
    log(f"Snake scan complete at X={pos['x']}, Y={pos['y']}. Saved to {LOG_CSV_PATH}.")


def return_x_then_y_to_zero(pos, z5_step_dev, z5_dir_dev):
    stop_all(z5_step_dev)
    log(f"\nReturning to (0, 0) from X={pos['x']}, Y={pos['y']}...")

    if pos["x"] != 0:
        log(f"  1) Stepping X to 0 from X={pos['x']}...")
        step_axis_to(pos, "x", X_STEP, X_DIR, X_INVERT_DIR, 0, z5_step_dev)
        log(f"  X at {pos['x']}.")

    if pos["y"] != 0:
        log(f"  2) Stepping Y to 0 from Y={pos['y']}...")
        step_axis_to(pos, "y", Y_STEP, Y_DIR, Y_INVERT_DIR, 0, z5_step_dev)
        log(f"  Y at {pos['y']}.")

    reset_z_bed_to_initial(pos, z5_step_dev, z5_dir_dev)
    stop_all(z5_step_dev)
    log(f"Returned to ({pos['x']}, {pos['y']}), Z3={pos['z3']}, Z4={pos['z4']}, Z5={pos['z5']}.")


def main():
    z5_step_dev = None
    z5_dir_dev = None
    gpio_ready = False
    pos = {"x": 0, "y": 0, "z3": 0, "z4": 0, "z5": 0}

    lift_mm = prompt_z_lift_mm()

    try:
        setup_rpi_gpio()
        z5_step_dev, z5_dir_dev = setup_z5_gpiozero()
        channel = setup_adc()
        gpio_ready = True

        raise_z_bed_startup(pos, lift_mm, z5_step_dev, z5_dir_dev)
        move_to_start(pos, z5_step_dev)
        run_snake_scan_with_lidar(pos, channel, z5_step_dev)
    except KeyboardInterrupt:
        log("\nCtrl+C received. Stopping scan and returning to initial state...")
    except Exception:
        log("\nERROR during execution:")
        traceback.print_exc()
    finally:
        if gpio_ready:
            stop_all(z5_step_dev)
            try:
                return_x_then_y_to_zero(pos, z5_step_dev, z5_dir_dev)
            except KeyboardInterrupt:
                log(
                    f"\nShutdown interrupted at X={pos['x']}, Y={pos['y']}, "
                    f"Z3={pos['z3']}, Z4={pos['z4']}, Z5={pos['z5']}."
                )
        if z5_step_dev is not None:
            z5_step_dev.off()
            z5_step_dev.close()
        if z5_dir_dev is not None:
            z5_dir_dev.off()
            z5_dir_dev.close()
        if gpio_ready:
            stop_all(None)
            if EN_PIN is not None:
                GPIO.output(EN_PIN, GPIO.HIGH)
            GPIO.cleanup()
        log("Cleanup complete.")


if __name__ == "__main__":
    main()