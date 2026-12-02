#!/usr/bin/env python3
"""spawn_objects.py."""

# Copyright 2026 Universidad Politécnica de Madrid
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the the copyright holder nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.


__authors__ = 'Pedro Arias Pérez, Javier Melero Deza, Rafael Pérez Seguí'
__copyright__ = 'Copyright (c) 2026 Universidad Politécnica de Madrid'
__license__ = 'BSD-3-Clause'

import argparse
import json
from pathlib import Path
import re
import subprocess
import sys
import time

import yaml

from as2_gazebo_assets.utils.launch_exception import InvalidSimulationConfigFile
from as2_gazebo_assets.world import World, create_multiple_request

REQUEST_TYPE = 'gz.msgs.EntityFactory_V'
RESPONSE_TYPE = 'gz.msgs.Boolean'

CONFIG_EXTENSIONS = ('.json', '.yaml', '.yml')
# Gazebo world names are a single path segment; anything else in the service
# name could let a crafted config rewrite the gz service call below.
_WORLD_NAME_RE = re.compile(r'^[A-Za-z0-9_][A-Za-z0-9_.-]*$')
MAX_SERVICE_TIMEOUT_MS = 3600000  # 1 hour; the default is 60 s


def load_world(config_file: str) -> World:
    """Load a World from a simulation config file (JSON or YAML)."""
    # The config path comes from the operator's own launch invocation, but
    # resolve it and refuse anything that is not an existing regular file
    # with a supported extension, so a typo or a crafted path can never make
    # this script open an unintended file.
    config_path = Path(config_file).resolve()
    if not config_path.is_file():
        raise InvalidSimulationConfigFile(
            f'Simulation config file not found: {config_file}')
    if config_path.suffix not in CONFIG_EXTENSIONS:
        raise InvalidSimulationConfigFile('Invalid configuration file extension.')
    with open(config_path, 'r', encoding='utf-8') as stream:
        if config_path.suffix == '.json':
            config = json.load(stream)
        else:
            config = yaml.safe_load(stream)
    return World(**config)


def validate_spawn_inputs(world: World, service_timeout: int) -> None:
    """Reject inputs that must never reach the gz service call."""
    if not _WORLD_NAME_RE.match(world.world_name):
        raise ValueError(
            f"Invalid world name [{world.world_name}]: use letters, digits, "
            "'_', '-' or '.'.")
    if not 0 < service_timeout <= MAX_SERVICE_TIMEOUT_MS:
        raise ValueError(
            f'Invalid service timeout [{service_timeout}]: expected '
            f'1..{MAX_SERVICE_TIMEOUT_MS} ms.')


def service_available(service: str) -> bool:
    """Check whether a Gazebo service is advertised."""
    try:
        process = subprocess.run(
            ['gz', 'service', '-l'],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=10)
    except (FileNotFoundError, subprocess.TimeoutExpired):
        return False
    if process.returncode != 0:
        return False
    for line in process.stdout.splitlines():
        if service in line:
            return True
    return False


def wait_for_service(service: str, timeout: float) -> bool:
    """Wait until a Gazebo service is advertised, up to timeout seconds."""
    deadline = time.monotonic() + timeout
    while True:
        if service_available(service):
            return True
        if time.monotonic() >= deadline:
            return False
        time.sleep(1.0)


def spawn_objects(world: World, request: str, service_timeout: int) -> bool:
    """Spawn all objects with a single create_multiple service call."""
    # The gz call below runs without a shell and takes its arguments as a
    # list, but validate the config-derived inputs anyway so a crafted
    # world name or timeout can never alter the command.
    validate_spawn_inputs(world, service_timeout)
    service = f'/world/{world.world_name}/create_multiple'
    try:
        process = subprocess.run(
            ['gz', 'service', '-s', service,
             '--reqtype', REQUEST_TYPE,
             '--reptype', RESPONSE_TYPE,
             '--timeout', str(service_timeout),
             '--req', request],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
            timeout=(service_timeout / 1000.0) + 30.0)
    except FileNotFoundError:
        print('gz command not found. Is Gazebo installed?', file=sys.stderr)
        return False
    except subprocess.TimeoutExpired:
        print(f'Timed out waiting for {service} to answer.', file=sys.stderr)
        return False
    if process.returncode != 0:
        print(f'gz service call to {service} failed:\n{process.stderr}', file=sys.stderr)
        return False
    if 'data: true' not in process.stdout:
        print(f'Gazebo refused to spawn the objects:\n{process.stdout}', file=sys.stderr)
        return False
    return True


def main(argv=None) -> int:
    """Spawn every object of a simulation config in a single Gazebo request."""
    parser = argparse.ArgumentParser(
        description='Spawn all objects of a simulation config file with one '
                    'call to the Gazebo create_multiple service.')
    parser.add_argument('--config', required=True,
                        help='Simulation config file (JSON or YAML format).')
    parser.add_argument('--wait-timeout', type=float, default=120.0,
                        help='Seconds to wait for the create_multiple service.')
    parser.add_argument('--service-timeout', type=int, default=60000,
                        help='Timeout in milliseconds for the service call.')
    args = parser.parse_args(argv)

    try:
        world = load_world(args.config)
    except (OSError, ValueError, InvalidSimulationConfigFile) as exc:
        print(f'Could not load simulation config [{args.config}]: {exc}', file=sys.stderr)
        return 1

    try:
        validate_spawn_inputs(world, args.service_timeout)
    except ValueError as exc:
        print(f'Invalid spawn inputs: {exc}', file=sys.stderr)
        return 1

    try:
        request = create_multiple_request(world)
    except (OSError, ValueError) as exc:
        print(f'Could not build the spawn request: {exc}', file=sys.stderr)
        return 1

    if not request:
        print(f'No objects to spawn in world [{world.world_name}].')
        return 0

    service = f'/world/{world.world_name}/create_multiple'
    print(f'Waiting for service [{service}] to become available ...')
    if not wait_for_service(service, args.wait_timeout):
        print(f'Service [{service}] did not become available '
              f'after {args.wait_timeout} seconds.', file=sys.stderr)
        return 1

    if spawn_objects(world, request, args.service_timeout):
        print(f'Spawned {len(world.objects)} objects in world '
              f'[{world.world_name}] with a single request.')
        return 0
    return 1


if __name__ == '__main__':
    sys.exit(main())
