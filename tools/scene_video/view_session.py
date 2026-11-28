#!/usr/bin/env python3
"""Allocate an isolated local viewer session, then exec its shell entry point.

Keep advisory locks across exec so simultaneous viewers cannot pick the same
domain or endpoint. Never connect to or terminate an existing simulation.
"""
import errno
import fcntl
import os
from pathlib import Path
import socket
import sys


class SessionUnavailable(RuntimeError):
    pass


def lock_resource(directory, name):
    handle = (directory / (name + '.lock')).open('a')
    try:
        fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        handle.close()
        return None
    return handle


def udp_domain_available(domain):
    # Default DDS/RTPS ports: discovery multicast at base/base+1, participant
    # unicast at base+10+2*n/base+11+2*n. Check all participants in this domain.
    base = 7400 + 250 * domain
    ports = [base, base + 1, *range(base + 10, min(base + 250, 65536))]
    for port in ports:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            try:
                sock.bind(('0.0.0.0', port))
            except OSError as exc:
                if exc.errno == errno.EADDRINUSE:
                    return False
                raise
    return True


def tcp_port_available(port):
    with socket.socket() as sock:
        try:
            sock.bind(('0.0.0.0', port))
        except OSError as exc:
            if exc.errno == errno.EADDRINUSE:
                return False
            raise
    return True


def allocate(directory, domain_override=None, port_override=None):
    """Return domain, port and open lock handles (caller owns their lifetime)."""
    try:
        domains = [int(domain_override)] if domain_override else [230, 229, 228, 232]
        ports = [int(port_override)] if port_override else range(11473, 11573)
    except ValueError as exc:
        raise SessionUnavailable('ROS 域和 Gazebo 端口须为整数。') from exc
    if any(d not in range(228, 233) for d in domains):
        raise SessionUnavailable('ROS 域须在 228..232 之间。')
    if any(p not in range(1024, 65536) for p in ports):
        raise SessionUnavailable('Gazebo 端口须为 1024..65535。')
    directory.mkdir(parents=True, exist_ok=True)
    for domain in domains:
        domain_lock = lock_resource(directory, f'domain_{domain}')
        if domain_lock is None:
            continue
        selected = False
        try:
            if not udp_domain_available(domain):
                continue
            for port in ports:
                port_lock = lock_resource(directory, f'gazebo_{port}')
                if port_lock is None:
                    continue
                try:
                    if tcp_port_available(port):
                        selected = True
                        return domain, port, [domain_lock, port_lock]
                finally:
                    if not selected:
                        port_lock.close()
            raise SessionUnavailable(
                '指定的 Gazebo 端口已占用。请取消 SA_VIEW_GAZEBO_PORT 以自动选择，'
                '或指定其他空闲端口。' if port_override else
                'Gazebo 端口 11473..11572 均不可用，请用 SA_VIEW_GAZEBO_PORT 指定其他空闲端口。')
        finally:
            if not selected:
                domain_lock.close()
    raise SessionUnavailable(
        '指定的 ROS 域已占用。请取消 SA_VIEW_ROS_DOMAIN 以自动选择，或指定其他空闲域。'
        if domain_override else
        '查看用 ROS 域 230/229/228/232 均被占用，请先关闭不再需要的查看窗口。')


def main():
    root, scene = sys.argv[1:]
    try:
        domain, port, handles = allocate(
            Path(root) / 'runtime_ros/log/view_sessions',
            os.environ.get('SA_VIEW_ROS_DOMAIN'), os.environ.get('SA_VIEW_GAZEBO_PORT'))
    except (SessionUnavailable, OSError) as exc:
        print(f'无法创建独立查看会话：{exc}', file=sys.stderr)
        return 2
    for handle in handles:
        os.set_inheritable(handle.fileno(), True)
    env = dict(os.environ, ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID=str(domain),
               GAZEBO_MASTER_URI=f'http://127.0.0.1:{port}',
               SA_VIEW_SESSION_OWNER=str(os.getpid()))
    if domain != 230 and not os.environ.get('SA_VIEW_ROS_DOMAIN'):
        print(f'默认 ROS 域 230 已占用，自动改用隔离域 {domain}。', flush=True)
    if port != 11473 and not os.environ.get('SA_VIEW_GAZEBO_PORT'):
        print(f'默认 Gazebo 端口 11473 已占用，自动改用端口 {port}。', flush=True)
    os.execve('/bin/bash', ['bash', str(Path(root) / 'tools/view_gazebo_scene.sh'), scene], env)


if __name__ == '__main__':
    sys.exit(main())
