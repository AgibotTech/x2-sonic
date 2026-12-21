#!/usr/bin/env python3
"""Install or launch the configurable Planner user service, without a shell."""
from pathlib import Path
import argparse
import datetime
import json
import math
import os
import re
import shlex
import shutil
import socket

ROOT = Path(__file__).resolve().parents[1]
FLAGS = frozenset(('keyboard-actions', 'j-hit'))


def load_arguments(path):
    value = json.loads(Path(path).read_text(encoding='utf-8'))
    if not isinstance(value, dict) or set(value) != {'arguments'} or not isinstance(value['arguments'], dict):
        raise ValueError('配置必须是包含 arguments 对象的 JSON')
    result = []
    for key, argument in value['arguments'].items():
        if not re.fullmatch(r'[a-z][a-z0-9-]*', key) or key in ('help', 'plan'):
            raise ValueError('无效启动参数：' + key)
        if key in FLAGS:
            if not isinstance(argument, bool):
                raise ValueError(key + ' 必须是 true 或 false')
            if argument:
                result.append('--' + key)
            continue
        if (isinstance(argument, bool) or not isinstance(argument, (str, int, float))
                or isinstance(argument, float) and not math.isfinite(argument)
                or isinstance(argument, str) and '\0' in argument):
            raise ValueError(key + ' 必须是字符串或有限数值')
        result.extend(('--' + key, str(argument)))
    return result


def notify_systemd(message):
    """The session's main PID signals readiness; ordinary CLI use is unchanged."""
    address = os.environ.get('NOTIFY_SOCKET')
    if not address:
        return False
    if address.startswith('@'):
        address = '\0' + address[1:]
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as notifier:
            notifier.sendto(message.encode('utf-8'), address)
    except OSError as exc:
        print('systemd notify: ' + str(exc), flush=True)
        return False
    return True


def _unit_value(value, *, command=False):
    text = str(value)
    if any(ord(character) < 32 for character in text):
        raise ValueError('服务路径不能包含控制字符')
    if not command:
        # WorkingDirectory= takes the complete unquoted path, unlike argv.
        return text.replace('%', '%%')
    text = text.replace('\\', '\\\\').replace('"', '\\"').replace('%', '%%')
    text = text.replace('$', '$$')
    return '"' + text + '"'


def render_unit(root, config):
    root, config = Path(root).resolve(), Path(config).resolve()
    command = [str(root/'bin/python'), str(root/'scripts/planner_ros_service.py'),
               'run', '--config', str(config)]
    template = (root/'config/systemd/sonic_planner.service.in').read_text()
    return template.replace('@WORKING_DIRECTORY@', _unit_value(root)).replace(
        '@EXEC_START@', ' '.join(_unit_value(part, command=True) for part in command))


def install_service(root, config_home):
    """Write user files only. Preserve edited arguments and back up old units."""
    config_home = Path(config_home).expanduser().resolve()
    config = config_home/'sonic/planner_ros.json'
    unit = config_home/'systemd/user/sonic_planner.service'
    source = Path(root)/'config/planner_ros_service.json'
    load_arguments(config if config.exists() else source)
    content = render_unit(root, config)
    config.parent.mkdir(parents=True, exist_ok=True)
    unit.parent.mkdir(parents=True, exist_ok=True)
    if not config.exists():
        shutil.copy2(source, config)
    if unit.exists() and unit.read_text() != content:
        stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        shutil.copy2(unit, unit.with_name(unit.name + '.bak_' + stamp))
    temporary = unit.with_name(unit.name + '.tmp')
    temporary.write_text(content, encoding='utf-8')
    temporary.replace(unit)
    return unit, config


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='operation', required=True)
    install = sub.add_parser('install', help='安装当前用户的服务文件；保留已有参数；不启动服务')
    config_home = Path(os.environ.get('XDG_CONFIG_HOME', Path.home()/'.config'))
    install.add_argument('--config-home', type=Path, default=config_home)
    for name in ('run', 'plan'):
        command = sub.add_parser(name, help='启动 Planner' if name == 'run' else '只检查并打印启动命令')
        command.add_argument('--config', type=Path, default=config_home/'sonic/planner_ros.json')
    args = parser.parse_args()
    try:
        if args.operation == 'install':
            if os.geteuid() == 0:
                parser.error('请作为 agi 等目标用户执行安装，例如 sudo -u agi -H <项目>/bin/python <本脚本> install')
            unit, config = install_service(ROOT, args.config_home)
            print('服务文件：' + str(unit) + '\n参数文件：' + str(config))
            print('安装完成；执行 systemctl --user daemon-reload 后可手动 start sonic_planner。')
            return
        command = [str(ROOT/'bin/sonic'), 'planner-ros', *load_arguments(args.config)]
        if args.operation == 'plan':
            command.append('--plan')
        else:
            print('Planner service command: ' + shlex.join(command), flush=True)
        os.execv(command[0], command)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
