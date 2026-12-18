"""CSV files with one directory per attempt and no prepopulated measurements."""

import csv
from datetime import datetime, timezone
from pathlib import Path


SAMPLE_FIELDS = (
    'sim_time_s', 'elapsed_s', 'leg', 'phase', 'x_m', 'y_m', 'yaw_rad',
    'target_rad', 'heading_error_rad', 'cross_track_m', 'segment_error_m', 'vertex_error_m',
    'speed_m_s', 'yaw_rate_rad_s', 'pid_output', 'surge_command', 'yaw_command',
)
EVENT_FIELDS = (
    'elapsed_s', 'leg', 'event', 'x_m', 'y_m', 'yaw_rad', 'vertex_error_m',
    'side_chord_m', 'side_travel_m', 'turn_deg', 'closure_m', 'reason',
)


class RunLog:
    def __init__(self, root, mode, mission):
        stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ')
        self.path = Path(root).expanduser() / f'{mode}_{stamp}'
        self.path.mkdir(parents=True)
        self.samples, self.sample_writer = self.open_csv('samples', SAMPLE_FIELDS)
        self.events, self.event_writer = self.open_csv('events', EVENT_FIELDS)
        with (self.path / 'desired.csv').open('w', newline='', encoding='utf-8') as stream:
            writer = csv.writer(stream)
            writer.writerow(('vertex', 'x_m', 'y_m'))
            writer.writerows((index, x, y) for index, (x, y) in enumerate(mission.vertices))
        with (self.path / 'settings.csv').open('w', newline='', encoding='utf-8') as stream:
            writer = csv.writer(stream)
            writer.writerow(('parameter', 'value'))
            writer.writerow(('mode', mode))
            writer.writerows(vars(mission.config).items())

    def open_csv(self, name, fields):
        stream = (self.path / f'{name}.csv').open('w', newline='', encoding='utf-8', buffering=1)
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        return stream, writer

    def close(self):
        self.samples.close()
        self.events.close()
