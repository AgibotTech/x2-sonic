#!/usr/bin/env python3
"""Verify exact DDS writer GIDs. No MC service calls or motor commands."""
from pathlib import Path
import argparse
import json
import signal
import time

TOPICS = tuple('/aima/hal/joint/' + name + '/command'
               for name in ('leg', 'waist', 'arm', 'head'))


def gid_bytes(value):
    gid = tuple(value)
    if len(gid) != 24 or any(type(v) is not int or not 0 <= v <= 255 for v in gid) or not any(gid):
        raise ValueError('Invalid DDS endpoint GID')
    return gid


def identity_gids(identity, nonce, own_node):
    if (identity.get('version') != 1 or identity.get('nonce') != nonce or
            type(identity.get('pid')) is not int or identity['pid'] <= 1 or
            identity.get('node') != own_node or identity.get('namespace') != '/'):
        raise ValueError('Writer identity does not match this session')
    publishers = identity['publishers']
    if set(publishers) != set(TOPICS):
        raise ValueError('Writer identity must cover all four command topics')
    gids = {topic: gid_bytes(publishers[topic]) for topic in TOPICS}
    if len(set(gids.values())) != len(TOPICS):
        raise ValueError('Writer endpoint GIDs must be distinct')
    return gids


def inspect_publishers(snapshot, trusted=None):
    """Names are diagnostic only; even a same-name foreign writer is rejected."""
    collisions, observed = [], set()
    for topic in TOPICS:
        infos = snapshot[topic]
        own = []
        for info in infos:
            try:
                gid = gid_bytes(info.endpoint_gid)
            except ValueError:
                gid = None
            if trusted is not None and gid == trusted[topic]:
                own.append(info)
        if len(own) == 1:
            observed.add(topic)
        if len(own) != len(infos) or len(own) > 1:
            collisions.append(dict(topic=topic, publishers=[dict(
                node=i.node_name, namespace=i.node_namespace, gid=list(i.endpoint_gid))
                for i in infos]))
    return collisions, observed


def atomic_json(path, value):
    temporary = path.with_name(path.name + '.tmp')
    temporary.write_text(json.dumps(value, ensure_ascii=False) + '\n')
    temporary.replace(path)


def main():
    import rclpy
    p = argparse.ArgumentParser()
    p.add_argument('--own-node', required=True)
    p.add_argument('--ready', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--identity', type=Path, required=True)
    p.add_argument('--authorized', type=Path, required=True)
    p.add_argument('--starting', type=Path, required=True)
    p.add_argument('--nonce', required=True)
    args = p.parse_args()
    rclpy.init()
    node = rclpy.create_node('sonic_writer_guard_' + str(__import__('os').getpid()))
    stopped = False
    fault = None
    checks = 0
    ready = authorized = False
    trusted = identity = None
    startup_at = None
    verified_at = None

    def stop(*_):
        nonlocal stopped
        stopped = True
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    started = time.monotonic()
    try:
        while not stopped:
            rclpy.spin_once(node, timeout_sec=.1)
            now = time.monotonic()
            if args.starting.exists() and startup_at is None:
                if json.loads(args.starting.read_text()).get('nonce') != args.nonce:
                    raise RuntimeError('Tracker startup marker does not match this session')
                startup_at = now
            if args.identity.exists() and identity is None:
                identity = json.loads(args.identity.read_text())
                trusted = identity_gids(identity, args.nonce, args.own_node)
            snapshot = {topic: node.get_publishers_info_by_topic(topic) for topic in TOPICS}
            collisions, observed = inspect_publishers(snapshot, trusted)
            checks += 1
            # While launch is pending, the Tracker has no running executor or motor
            # output. UNKNOWN graph names can wait for the atomic identity commit.
            # Before launch, after identity arrives, and in operation: reject.
            pending_identity = startup_at is not None and trusted is None
            if collisions and (not pending_identity or any(
                    i.node_name not in (args.own_node, '_NODE_NAME_UNKNOWN_')
                    for infos in snapshot.values() for i in infos)):
                fault = collisions
                raise RuntimeError('关节命令已有其他发布者，请先停止现有控制程序：' +
                                   json.dumps(collisions, ensure_ascii=False))
            if not ready and not collisions and now - started >= 2.:
                atomic_json(args.ready, dict(exclusive=True, checked_topics=TOPICS))
                ready = True
                print('WRITER GUARD READY: command bus available', flush=True)
            if trusted is not None and observed == set(TOPICS) and not collisions:
                if verified_at is None:
                    verified_at = now
                if not authorized and now - verified_at >= .25:
                    atomic_json(args.authorized, dict(authorized=True, nonce=args.nonce,
                        pid=identity['pid'], checked_topics=TOPICS, identity_method='exact_gid'))
                    authorized = True
                    print('WRITER GUARD AUTHORIZED: all four exact writer GIDs verified', flush=True)
            else:
                verified_at = None
            if startup_at is not None and not authorized and now - startup_at > 15.:
                raise RuntimeError('DDS writer identity verification timed out; motor output remains gated')
    finally:
        atomic_json(args.output, dict(fault=fault, ready=ready, authorized=authorized,
            checks=checks, identity_method='exact_gid', mc_calls=0, motor_commands_published=0))
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
