"""Data processing for the peripherals controller (no ROS dependencies)."""
import math

# ToF target status values (ST VL53L5CX): 5 = valid, 9 = valid (large pulse, possibly merged
# targets), 6 = valid with low confidence. 255 / others = no usable target.
DEFAULT_VALID_STATUSES = (5, 9)

ERROR_TEXTS = {
    'imu_unavailable': 'the IMU was not found at start-up',
    'servo_unavailable': 'the servo driver (PCA9685) was not found at start-up',
    'geiger_unavailable': 'the Geiger input is not available',
    'geiger_busy': 'a Geiger measurement is already running',
    'tof_initializing': 'the ToF sensor is still initialising (takes several seconds after power-up)',
    'tof_unavailable': 'the ToF sensor was not initialised; try the ToF re-init command',
    'tof_timeout': 'the ToF sensor delivered no frame in time',
    'tof_read_failed': 'reading the ToF frame failed',
    'tof_reconfigure_failed': 'switching the ToF resolution failed',
    'angle_out_of_range': 'angle out of range',
    'value_out_of_range': 'value out of range',
    'duration_out_of_range': 'duration out of range',
    'samples_out_of_range': 'samples out of range',
    'bad_json': 'the controller could not parse the request',
    'line_too_long': 'the request was too long for the controller',
}


def describe_error(code: str, doc: dict = None) -> str:
    """Human-readable text for an error code of the controller (with the allowed range if sent)."""
    text = ERROR_TEXTS.get(code, f'controller error: {code}')
    if doc and 'min' in doc and 'max' in doc:
        text += f" (allowed {doc['min']} .. {doc['max']})"
    return text


def select_rows(total_rows: int, which: str):
    """Rows of the sensor frame to keep: returns (first_row, row_count).

    'upper' = the first half (rows 0 .. n/2-1), 'lower' = the second half, 'all' = everything.
    Row 0 is the first row of the controller's row-major frame (index = x + y * width).
    """
    if which == 'all' or total_rows < 2:
        return 0, total_rows
    half = total_rows // 2
    if which == 'upper':
        return 0, half
    if which == 'lower':
        return total_rows - half, half
    raise ValueError(f"tof rows must be 'upper', 'lower' or 'all', got {which!r}")


def process_tof(distance_mm, status, width: int, which: str = 'upper',
                valid_statuses=DEFAULT_VALID_STATUSES):
    """Turn a raw sensor frame into the block the user asked for.

    Returns a dict with first_row, width, height, distance_m (NaN for zones without a valid
    target) and target_status, all row-major for the selected rows only.
    """
    if width <= 0 or len(distance_mm) != len(status) or len(distance_mm) % width != 0:
        raise ValueError('inconsistent ToF frame')
    total_rows = len(distance_mm) // width
    first_row, height = select_rows(total_rows, which)
    lo, hi = first_row * width, (first_row + height) * width
    valid = set(valid_statuses)
    distance_m = []
    for mm, st in zip(distance_mm[lo:hi], status[lo:hi]):
        distance_m.append(mm / 1000.0 if st in valid else math.nan)
    return {
        'first_row': first_row,
        'width': width,
        'height': height,
        'distance_m': distance_m,
        'target_status': [int(s) for s in status[lo:hi]],
    }


def geiger_uncertainty(counts: int, duration_s: float, cpm_per_usvh: float):
    """1-sigma Poisson uncertainty of a count: returns (cpm_stddev, usv_h_stddev).

    sigma(counts) = sqrt(counts), but at least 1, because a measurement of zero counts is
    not an exact zero.
    """
    if duration_s <= 0.0:
        return math.nan, math.nan
    sigma_counts = math.sqrt(max(counts, 1))
    cpm_sigma = sigma_counts * 60.0 / duration_s
    return cpm_sigma, cpm_sigma / cpm_per_usvh
