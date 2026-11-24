"""Run one unloaded trial using the west-bay field launcher."""

import argparse
import os
import signal
import sys
import time
import uuid

from run_clean_pair import FIELD, attempt, interrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('stationary', 'run'),
                        help='qualify the stationary sensors or enable one supervised drive')
    mode = parser.parse_args().mode
    if sys.platform != 'linux':
        parser.error('Use the prepared Raspberry Pi installation for this command.')
    if mode == 'run' and (not sys.stdin.isatty() or os.getpgrp() != os.tcgetpgrp(sys.stdin.fileno())):
        parser.error('Start the driving trial in the foreground Pi terminal.')

    for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(signum, interrupt)
    batch = FIELD / 'integration-runs' / f'west-bay-{time.strftime("%Y%m%dT%H%M%S")}-{uuid.uuid4().hex[:5]}'
    batch.mkdir(parents=True)
    try:
        attempt(mode, batch, 'west-bay', loaded=False)
    except KeyboardInterrupt:
        return 130
    return 0


if __name__ == '__main__':
    sys.exit(main())
