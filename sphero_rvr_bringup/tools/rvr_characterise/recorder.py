"""CSV recording of encoder samples."""

import csv

FIELDS = ('host_time', 'core_time_ms', 'left', 'right', 'decode_errors')


class CsvRecorder:
    """Context manager writing one row per encoder sample."""

    def __init__(self, path, fields=FIELDS):
        self._path = path
        self._fields = fields
        self._file = None
        self._writer = None

    def __enter__(self):
        self._file = open(self._path, 'w', newline='')
        self._writer = csv.DictWriter(self._file, fieldnames=self._fields)
        self._writer.writeheader()
        return self

    def write(self, **row):
        self._writer.writerow(row)

    def __exit__(self, *exc):
        self._file.close()
        return False
