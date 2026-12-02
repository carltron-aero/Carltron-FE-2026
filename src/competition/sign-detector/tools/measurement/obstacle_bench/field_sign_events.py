"""Transport for qualified onboard sign decisions."""

import math

MAILBOX_NAME = 'navigation_signs'
MAILBOX_SIZE = 8192
HEARTBEAT_S = .050
MAX_INPUT_AGE_S = .300
RECORD_ONLY = 'discovery-route-generation.txt'


class SignPublisher:
    """Keep sign decisions through a lap reset and publish complete snapshots."""

    def __init__(self, mailbox):
        self.mailbox = mailbox
        self.signs = {}
        self.frames = {}
        self.generation = None
        self.version = 0
        self.sent_version = -1
        self.last_send = -math.inf

    def sensor(self, source, now, generation=None):
        if source == 'accepted_lidar' and generation != self.generation:
            if self.generation is not None:
                self.signs.clear()
                self.frames.clear()
                self.version += 1
            self.generation = generation
        self.frames[source] = now

    def observe(self, slot_id, event, now):
        if not slot_id or event.get('reset') or not event.get('presence') or self.generation is None:
            return
        colour, height = event.get('colour'), event.get('height')
        complete = (event.get('slot') and colour in ('red', 'green') and height in (50, 100, 150)
                    and (bool(event.get('lidar_confirmed')) == (height > 50)))
        current = self.signs.get(slot_id)
        if complete:
            candidate = [colour, height]
        elif current is None and (event.get('slot') or event.get('lidar_confirmed')):
            candidate = [None, None]
        else:
            return
        if current != candidate:
            self.signs[slot_id] = candidate
            self.version += 1
            self.flush(now)

    def flush(self, now):
        if self.version == self.sent_version and now-self.last_send < HEARTBEAT_S:
            return
        metadata = dict(version=self.version, generation=self.generation, created=now,
                        frame_times=self.frames, signs=self.signs)
        if self.mailbox.put(metadata, ()):
            self.last_send = now
            self.sent_version = self.version
