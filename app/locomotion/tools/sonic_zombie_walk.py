"""Original SONIC simulation: walking styles with zombie upper-body styling."""
from __future__ import annotations

from dataclasses import dataclass

from sonic_g1_retarget_x2_planner import G1Intent, Reference


@dataclass(frozen=True)
class WalkLegIntent(G1Intent):
    """Generate one coherent walking root/leg trajectory; keep selected mode24."""

    leg_mode: int = 1

    @property
    def mode(self):
        if self.command.motion_mode == 24:
            return self.leg_mode if self.moving else 0
        return super().mode

    @property
    def reach_walk(self):
        # The existing reach template supplies zombie arms over either gait.
        # Zero translation retains the normal IDLE turning route.
        return self.command.motion_mode == 24 or super().reach_walk

    @property
    def target_velocity(self):
        if self.command.motion_mode == 24:
            return self.speed if self.moving else -1.
        return super().target_velocity


def configure_pipeline(pipeline, leg_mode=1):
    if isinstance(leg_mode, bool) or leg_mode not in (1, 18):
        raise ValueError('Zombie walking legs require mode1 or mode18')
    base = getattr(pipeline, 'reference_base', Reference)

    class WalkLegReference(base):
        def _motion_intent(self, intent):
            intent = super()._motion_intent(intent)
            return WalkLegIntent(**dict(intent.__dict__, leg_mode=leg_mode))

    pipeline.reference_base = WalkLegReference
    pipeline.metadata['simulation_zombie_leg_mode'] = dict(translation_mode=leg_mode,
        zero_translation_mode=0, selected_mode=24,
        scope='original SONIC simulation; all translation directions',
        upper_body='existing zombie reach arm template; independent upright torso compensation')
