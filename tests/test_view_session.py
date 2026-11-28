"""Viewer isolation: real occupied sockets and simultaneous session locks."""
import importlib.util
import os
from pathlib import Path
import socket
import subprocess
import sys

import pytest


spec = importlib.util.spec_from_file_location(
    'view_session', Path(__file__).resolve().parents[1] / 'tools/scene_video/view_session.py')
session = importlib.util.module_from_spec(spec)
spec.loader.exec_module(session)


def release(handles):
    for handle in handles:
        handle.close()


def test_simultaneous_viewers_use_distinct_domains_and_ports(tmp_path, monkeypatch):
    monkeypatch.setattr(session, 'udp_domain_available', lambda domain: True)
    monkeypatch.setattr(session, 'tcp_port_available', lambda port: True)
    first = session.allocate(tmp_path)
    second = session.allocate(tmp_path)
    try:
        assert first[:2] == (230, 11473)
        assert second[:2] == (229, 11474)
        with pytest.raises(session.SessionUnavailable, match='ROS 域已占用'):
            session.allocate(tmp_path, '230')
    finally:
        release(first[2])
        release(second[2])
    again = session.allocate(tmp_path)
    try:
        assert again[:2] == first[:2]
    finally:
        release(again[2])


def test_occupied_default_port_falls_back(tmp_path, monkeypatch):
    monkeypatch.setattr(session, 'udp_domain_available', lambda domain: True)
    monkeypatch.setattr(session, 'tcp_port_available', lambda port: port != 11473)
    domain, port, handles = session.allocate(tmp_path)
    try:
        assert (domain, port) == (230, 11474)
    finally:
        release(handles)


def test_fixed_occupied_tcp_port_is_preserved(tmp_path, monkeypatch):
    monkeypatch.setattr(session, 'udp_domain_available', lambda domain: True)
    with socket.socket() as existing:
        existing.bind(('127.0.0.1', 0))
        existing.listen()
        port = existing.getsockname()[1]
        with pytest.raises(session.SessionUnavailable, match='Gazebo 端口已占用'):
            session.allocate(tmp_path, '230', str(port))
        with socket.create_connection(('127.0.0.1', port), timeout=1):
            connection, _ = existing.accept()
            connection.close()
    # Failure must release the domain lock.
    handle = session.lock_resource(tmp_path, 'domain_230')
    assert handle is not None
    handle.close()


def test_live_dds_participant_port_marks_domain_busy():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as participant:
        participant.bind(('127.0.0.1', 7400 + 250 * 230 + 12))
        assert not session.udp_domain_available(230)


def test_locks_survive_exec_into_shell(tmp_path):
    tools = tmp_path / 'tools'
    tools.mkdir()
    (tools / 'view_gazebo_scene.sh').write_text(
        '#!/bin/bash\necho "READY $ROS_DOMAIN_ID $GAZEBO_MASTER_URI"\nexec sleep 30\n')
    env = dict(os.environ)
    env.pop('SA_VIEW_ROS_DOMAIN', None)
    env.pop('SA_VIEW_GAZEBO_PORT', None)
    proc = subprocess.Popen(
        [sys.executable, str(spec.origin), str(tmp_path), 'crossing'],
        env=env, stdout=subprocess.PIPE, text=True)
    try:
        for line in proc.stdout:
            if line.startswith('READY '):
                _, domain, uri = line.split()
                break
        else:
            pytest.fail('allocator did not exec the shell entry point')
        directory = tmp_path / 'runtime_ros/log/view_sessions'
        assert session.lock_resource(directory, f'domain_{domain}') is None
        port = uri.rsplit(':', 1)[1]
        assert session.lock_resource(directory, f'gazebo_{port}') is None
    finally:
        proc.terminate()
        proc.wait(timeout=5)
        proc.stdout.close()
    handle = session.lock_resource(directory, f'domain_{domain}')
    assert handle is not None
    handle.close()


@pytest.mark.parametrize('domain,port', [('227', None), (None, '65536'),
                                        ('abc', None), (None, '1')])
def test_invalid_overrides(tmp_path, domain, port):
    with pytest.raises(session.SessionUnavailable):
        session.allocate(tmp_path, domain, port)
