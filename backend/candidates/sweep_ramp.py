"""Independent offline J1 trials. Never change the installed FieldPlanner module."""
from functools import lru_cache
from importlib.util import module_from_spec, spec_from_file_location
import math

from app.control.ar60 import smoothstep
from candidates import field_glide


def ramp_lead(lead, gap, closing):
    """Replace the flat 60 mm shoulder with a distance slope during approach."""
    if closing <= .10 or not .120 < gap < .250:
        return lead
    ramp = .060 + .225 * (gap - .120)
    fade = smoothstep((.250-gap)/.040) * smoothstep((closing-.10)/.09)
    return lead + fade * max(0., min(gap, ramp) - lead)


class RampPlanner(field_glide.FieldPlanner):
    def plan(self, *args, **kwargs):
        self.adjustment = 0.
        return super().plan(*args, **kwargs)

    def sweep_horizon(self, budget, gap, closing, sustained):
        base = super().sweep_horizon(budget, gap, closing, sustained)
        samples = self.history.samples
        if (sustained or self.turn_pending or self.latest < self.brake_until
                or self.history.age(self.latest) < .50 or not samples
                or samples[-1][0]-samples[0][0] < .18):
            return base
        radius = math.hypot(*self.goal[:2])
        if any(abs(angle-samples[-1][1])*radius >= .002 for _,angle in samples):
            return base
        result = ramp_lead(base, gap, closing)
        self.adjustment = result - base
        return result


@lru_cache(maxsize=1)
def _isolated_cap_class():
    # The frozen module reads a module-level cap in both solve and validation.
    # Load a private copy for this test, never monkeypatch the shared module.
    spec = spec_from_file_location('candidates._isolated_cap50', field_glide.__file__)
    module = module_from_spec(spec)
    spec.loader.exec_module(module)
    if module.SITE_J1_CAP != .31 or field_glide.SITE_J1_CAP != .31:
        raise ValueError('unexpected_field_limit')
    module.SITE_J1_CAP = .50
    return module.FieldPlanner


def planner_class(profile):
    if profile == 'field':
        return field_glide.FieldPlanner
    if profile == 'ramp':
        return RampPlanner
    if profile == 'cap50':
        return _isolated_cap_class()
    raise ValueError('unknown_profile')
