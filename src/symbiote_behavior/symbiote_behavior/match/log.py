"""Writes every state change to a file."""

import csv
from datetime import datetime
from pathlib import Path

COLUMNS = ('time', 'match_seconds', 'from', 'event', 'to', 'detail')


class StateLog:
    """A CSV file with one line per state change, written at once."""

    def __init__(self, folder, clock):
        """Start a new file; clock returns the robot's time in seconds."""
        folder = Path(folder).expanduser()
        folder.mkdir(parents=True, exist_ok=True)
        self.path = folder / f'match_{datetime.now():%Y-%m-%d_%H-%M-%S-%f}.csv'
        self._clock = clock
        self._file = self.path.open('w', newline='')
        self._writer = csv.writer(self._file)
        self._row(COLUMNS)

    def write(self, old, event, new, detail=''):
        """Add a line."""
        now = datetime.now().astimezone().isoformat(timespec='milliseconds')
        self._row((now, f'{self._clock():.3f}', old.name, event.name, new.name, detail))

    def _row(self, row):
        self._writer.writerow(row)
        self._file.flush()

    def close(self):
        """Finish the file."""
        self._file.close()
