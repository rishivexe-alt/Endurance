"""Validation of operator commands for the inspection console (pure Python, testable offline)."""
USAGE = {'FAIL': 'usage: fail N   (N = drone number)', 'RECOVER': 'usage: recover N   (N = drone number)'}
NO_ARGS = {'T', 'TAKEOFF', 'S', 'START', 'H', 'HOLD', 'L', 'LAND'}


def validate(line, n):
    """Returns (ok, text): ok=True -> text is the command to broadcast; ok=False -> a message for the operator."""
    a = line.split()
    if not a:
        return False, ''
    k = a[0].upper()
    if k in NO_ARGS:
        return (True, ' '.join(a)) if len(a) == 1 else (False, 'this command takes no arguments')
    if k in ('FAIL', 'RECOVER'):
        try:
            if len(a) == 2 and 0 <= int(a[1]) < n:
                return True, ' '.join(a)
        except ValueError:
            pass
        return False, f'{USAGE[k]}  (this swarm has drones 0..{n - 1})'
    return False, 'unknown command. T S H L | fail N | recover N | status | q'
