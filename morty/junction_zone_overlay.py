"""World geometry of the junction collision zones of a generated task-11 model, for drawing them in the simulation."""

import re
from itertools import chain

import numpy as np

from .junction_conflict_geometry import Junction
from .junction_zones import ZONE_HEADER, alive_flags

NUMBER = r'(m?\d+)'
PREDICATE = re.compile(rf'veh_(\d+)_zone_([sc]\d+)_l(\d+)_{NUMBER}_{NUMBER}')


class ZoneOverlay:
    """Blocked lane stretches and box headings, taken from the zones the solver actually enforces."""

    def __init__(self, config, model):
        self.junction = Junction(config)
        base, _, zones = model.partition(ZONE_HEADER)
        sections, connectors = alive_flags(base)
        self.seclets = {car: [f's{section}' for section in sorted(own)]
                        + [f'c{a}{b}' for a, b in sorted(connectors.get(car, ()))] for car, own in sections.items()}
        self.blocking = {}  # (car, seclet, lane) -> {(open interval, blocked seclet, blocked lane, blocked open interval)}
        for terms in re.findall(r'DEFINE veh_\d+_and_veh_\d+_zone_\w+ := (.*?);', zones):
            for term in terms.split('|'):
                first, second = ((int(car), seclet, int(lane), tuple(int(n.replace('m', '-')) for n in (low, high)))
                                 for car, seclet, lane, low, high in PREDICATE.findall(term))
                for (car, seclet, lane, interval), (_, other, other_lane, other_interval) in ((first, second), (second, first)):
                    self.blocking.setdefault((car, seclet, lane), set()).add((interval, other, other_lane, other_interval))

    @classmethod
    def load(cls, config, path):
        """The overlay of a generated package, or None if its model has no junction zones."""
        model = path.read_text() if path.exists() else ''
        return cls(config, model) if ZONE_HEADER in model else None

    def locate(self, car, coord):
        """(seclet, normalized lane, model position, heading, distance in metres) of the nearest pose on the car's route.

        Sections are only sampled next to the junction, so the distance is large for cars further away."""
        best = None
        for seclet in self.seclets[car]:
            for lane in self.junction.normalized_lanes(seclet):
                positions, centres, headings = self.junction.poses(seclet, lane, 1.0)
                distances = np.hypot(*(centres - coord).T)
                index = int(np.argmin(distances))
                if best is None or distances[index] < best[4]:
                    best = (seclet, lane, positions[index], float(np.arctan2(*headings[index][::-1])), distances[index])
        return best

    def blocked_areas(self, coords, tolerance=0.6):
        """[(car, outline)] of the lane stretches that each car at `coords` closes to the centre of conflicting cars."""
        areas = []
        for car, coord in enumerate(coords):
            seclet, lane, position, _, distance = self.locate(car, coord)
            if distance > tolerance:
                continue
            blocked = {entry[1:] for entry in self.blocking.get((car, seclet, lane), ())
                       if entry[0][0] < position < entry[0][1]}
            areas += [(car, self.outline(*entry)) for entry in sorted(blocked)]
        return areas

    def outline(self, seclet, lane, interval):
        """Lane-wide outline around the positions inside an open interval."""
        length = (self.junction.section_lengths[int(seclet[1])] * self.junction.units if seclet.startswith('s')
                  else self.junction.model_length_units(seclet, lane // 2))
        low, high = np.clip((interval[0] + 0.5, interval[1] - 0.5), 0.0, length)
        centres, headings = self.junction.pose_along(seclet, lane, np.linspace(low, high, max(2, int(high - low) + 1)))
        side = np.stack([-headings[:, 1], headings[:, 0]], axis=1) * self.junction.lane_step
        return [(float(x), float(y)) for x, y in chain(centres + side, (centres - side)[::-1])]
