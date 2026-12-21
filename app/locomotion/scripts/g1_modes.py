"""Selection and command handling for the available migrated G1 motion modes."""
import argparse
from dataclasses import replace
import math

MODE_NAMES = {1: 'SLOW_WALK', 2: 'WALK', 3: 'RUN', 18: 'STEALTH_WALK', 19: 'INJURED_WALK', 24: 'ZOMBIE_WALK'}
KEYBOARD_MAX_YAW_RATE = 0.9
KEY_MODES = {'1': 1, '2': 2, '3': 3, 'z': 24}


def parse_mode(value, *, allow_stealth=False):
    if isinstance(value, bool) or not isinstance(value, (str, int)):
        raise ValueError('mode must be 1, 2, 3, injured/19 or zombie/24')
    mode = {'zombie':24,'injured':19,'stealth':18}.get(str(value).lower())
    if mode is None:mode=int(value)
    if mode not in MODE_NAMES:
        raise ValueError('mode must be 1, 2, 3, injured/19 or zombie/24')
    if mode == 18 and not allow_stealth:
        raise ValueError('mode18/stealth is available only in original SONIC simulation')
    return mode


def add_mode_argument(parser, default=1, *, allow_stealth=False):
    def arg_type(value):
        try:
            return parse_mode(value, allow_stealth=allow_stealth)
        except ValueError as exc:
            raise argparse.ArgumentTypeError(str(exc)) from exc
    parser.add_argument('--mode', type=arg_type, default=default,
        metavar='{1,2,3,stealth,18,injured,19,zombie,24}' if allow_stealth else '{1,2,3,injured,19,zombie,24}',
        help='1=slow walk, 2=walk, 3=run, injured/19=injured walk, zombie/24=zombie walk; '
             + ('stealth/18=native Stealth whole-body simulation; ' if allow_stealth else '')
             + ('default: retain the running Planner selection' if default is None else f'default: {default}'))


def stopped_command(command):
    return replace(command, vx=0., vy=0., yaw_rate=0.)


def decode_command(message, previous, *, allow_stealth=False, max_yaw_rate=0.8):
    if not isinstance(message, dict):
        raise ValueError('command must be a JSON object')
    velocity = [float(message.get(k, 0.)) for k in ('vx', 'vy', 'yaw_rate')]
    ttl = float(message.get('ttl', .6))
    if not all(math.isfinite(v) for v in velocity+[ttl]) or not -.6 <= velocity[0] <= 1. or abs(velocity[1]) > .8 or abs(velocity[2]) > max_yaw_rate or not .1 <= ttl <= 2.:
        raise ValueError('invalid/out-of-range command')
    candidate = replace(previous, vx=velocity[0], vy=velocity[1], yaw_rate=velocity[2],
        max_yaw_rate=max_yaw_rate, motion_mode=parse_mode(message.get('mode', previous.motion_mode), allow_stealth=allow_stealth))
    candidate.intent()
    return candidate, ttl


def keyboard_update(values, key):
    result = values.copy()
    if key in KEY_MODES:
        result['mode'] = KEY_MODES[key]
    else:
        movement = {'w':(.35,0,0), 's':(-.35,0,0), 'a':(0,.35,0),
            'd':(0,-.35,0), 'q':(0,0,.65), 'e':(0,0,-.65), ' ':(0,0,0)}
        if key not in movement:
            return result
        result.update(zip(('vx','vy','yaw_rate'), movement[key]))
    return result
