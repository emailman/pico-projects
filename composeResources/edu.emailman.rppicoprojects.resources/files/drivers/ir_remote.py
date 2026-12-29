"""
| NEC infrared remote decoder
| Reads raw edge timings and decodes a full NEC protocol frame.
| Returns the 32 decoded bits as a list, the string 'REPEAT' for a
| held-button repeat frame, or the string 'INVALID' for a corrupted,
| incomplete, or timed-out frame.

| For the VS1838B IR receiver, from the lens side, wiring:
| left = out to GPIO 0
| center = GND
| right = VCC from 3V3(OUT)
"""

import utime

# NEC protocol timings in microseconds, with tolerance margins
LEADER_MARK_MIN_US = 7000          # 9ms leader burst, -22%
LEADER_MARK_MAX_US = 11000         # 9ms leader burst, +22%

LEADER_SPACE_NEW_MIN_US = 3800     # 4.5ms space (new frame), -15%
LEADER_SPACE_NEW_MAX_US = 5200     # 4.5ms space (new frame), +15%

LEADER_SPACE_REPEAT_MIN_US = 1800  # 2.25ms space (repeat frame), -20%
LEADER_SPACE_REPEAT_MAX_US = 2700  # 2.25ms space (repeat frame), +20%

BIT_THRESHOLD_US = 1000            # boundary between a 0 (560 us) and 1 (1690 us) bit
BIT_SPACE_MIN_US = 300             # below this, the bit pulse is noise/corrupt
BIT_SPACE_MAX_US = 2200            # above this, the bit pulse is noise/corrupt

LEADER_MARK_TIMEOUT_US = 15000     # how long to wait for the leader mark's end
LEADER_SPACE_TIMEOUT_US = 8000     # how long to wait for the leader space's end
BIT_EDGE_TIMEOUT_US = 3000         # how long to wait for each bit edge

# Some remotes resend the full code every ~108ms instead of a short NEC
# repeat frame while a button is held. A caller that polls on an interval
# can treat the same code arriving again within this long a gap as
# "still held" rather than a deliberate new press.
REPEAT_WINDOW_MS = 1500


def wait_for_falling_edge(pin, timeout_us=None):
    start = utime.ticks_us()
    while pin.value() == 1:
        if timeout_us is not None and utime.ticks_diff(utime.ticks_us(), start) > timeout_us:
            return None
    return utime.ticks_us()


def wait_for_rising_edge(pin, timeout_us=None):
    start = utime.ticks_us()
    while pin.value() == 0:
        if timeout_us is not None and utime.ticks_diff(utime.ticks_us(), start) > timeout_us:
            return None
    return utime.ticks_us()


def decode_ir(pin):
    """
    Wait for and try to read one NEC IR frame on the given pin.
    Returns a list of 32 bits for a valid frame that passes the checksum,
    the string 'REPEAT' for a held-button repeat frame, or the string
    'INVALID' for a frame that started transmitting but was cut short,
    timed out, or failed the checksum. Ambient noise glitches that never
    look like a real NEC leader are ignored rather than reported, so this
    only returns 'INVALID' once a genuine transmission has begun. A
    KeyboardInterrupt is left to propagate to the caller, so each exercise
    can do its own cleanup (turn off LEDs, clear a display, etc.) before
    exiting.
    """
    while True:
        # Wait (indefinitely) for the next falling edge - this may be
        # the start of a real transmission, or just a noise glitch.
        t_mark_start = wait_for_falling_edge(pin)
        if t_mark_start is None:
            continue  # no timeout is set above, but satisfies the type checker

        # From here on, every edge is time-limited: a full NEC frame
        # takes well under 70ms, so a missing edge means noise, a
        # disconnected receiver, or a garbled transmission - not
        # "keep waiting forever".
        t_mark_end = wait_for_rising_edge(pin, LEADER_MARK_TIMEOUT_US)
        if t_mark_end is None:
            continue  # no rising edge followed - just noise

        # Leader mark should be ~9ms LOW
        leader_mark = utime.ticks_diff(t_mark_end, t_mark_start)
        if not (LEADER_MARK_MIN_US < leader_mark < LEADER_MARK_MAX_US):
            continue  # too short/long to be a real leader - just noise

        t_space_end = wait_for_falling_edge(pin, LEADER_SPACE_TIMEOUT_US)
        if t_space_end is None:
            continue  # noise

        # Leader space is ~4.5ms HIGH for a new frame, or ~2.25ms HIGH
        # for a repeat frame sent while a button is held down
        leader_space = utime.ticks_diff(t_space_end, t_mark_end)

        if LEADER_SPACE_REPEAT_MIN_US < leader_space < LEADER_SPACE_REPEAT_MAX_US:
            return 'REPEAT'

        if LEADER_SPACE_NEW_MIN_US < leader_space < LEADER_SPACE_NEW_MAX_US:
            break  # a real leader was found - go read the 32 data bits

        # neither a new-frame nor a repeat-frame space - just noise

    # Record 32 data bits (each: ~560us LOW + 560/1690us HIGH)
    pulses = []
    for i in range(32):
        t_high_start = wait_for_rising_edge(pin, BIT_EDGE_TIMEOUT_US)
        if t_high_start is None:
            return 'INVALID'

        t_high_end = wait_for_falling_edge(pin, BIT_EDGE_TIMEOUT_US)
        if t_high_end is None:
            return 'INVALID'

        pulse_width = utime.ticks_diff(t_high_end, t_high_start)
        if not (BIT_SPACE_MIN_US < pulse_width < BIT_SPACE_MAX_US):
            return 'INVALID'

        bit = 1 if pulse_width > BIT_THRESHOLD_US else 0
        pulses.append(bit)

    if not nec_checksum_ok(pulses):
        return 'INVALID'

    return pulses


def bits_to_hex(bits):
    value = 0
    for bit in bits:
        value = (value << 1) | bit
    return hex(value)


def nec_checksum_ok(bits):
    # The low 16 bits of an NEC frame are the command byte followed by
    # its bitwise inverse - use that to catch corrupted reads
    value = 0
    for bit in bits:
        value = (value << 1) | bit
    command = (value >> 8) & 0xFF
    inverted_command = value & 0xFF
    return command == (~inverted_command & 0xFF)
