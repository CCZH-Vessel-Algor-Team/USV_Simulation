"""Linux CPU reservation and temporary SDFs for the Gazebo server."""

import atexit
import os
from pathlib import Path
import shutil
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix


def reserve_gazebo_cpus():
    """Reserve two complete cores within the inherited mask, with two for ROS."""
    if not shutil.which('taskset'):
        return ''
    try:
        available = os.sched_getaffinity(0)
        remaining = set(available)
        cores = []
        while remaining:
            cpu = min(remaining)
            topology = Path(f'/sys/devices/system/cpu/cpu{cpu}/topology/thread_siblings_list')
            siblings = {cpu}
            for group in topology.read_text().strip().split(','):
                first, _, last = group.partition('-')
                siblings.update(range(int(first), int(last or first) + 1))
            cores.append(siblings & remaining)
            remaining.difference_update(siblings)
        if len(cores) < 4:
            return ''
        reserved = cores[0] | cores[1]
        os.sched_setaffinity(0, available - reserved)
    except (AttributeError, OSError, ValueError):
        return ''
    return ','.join(map(str, sorted(reserved)))


def stage_realtime_world(world_file):
    """Keep the original physics settings, except for the nominal 1x limiter."""
    source = Path(world_file)
    tree = ET.parse(source)
    worlds = tree.getroot().findall('world')
    if len(worlds) != 1:
        return world_file
    world = worlds[0]
    rate = world.find('physics/real_time_factor')
    # Adding the first world plugin would suppress Gazebo's default systems.
    # Leave such worlds and explicitly configured non-1x worlds untouched.
    if rate is None or not rate.text or float(rate.text) != 1.0 or world.find('plugin') is None:
        return world_file

    plugin = Path(get_package_prefix('usv_sim_realtime')) / 'lib/libUsvRealtimePacer.so'
    if not plugin.is_file():
        raise FileNotFoundError(f'Gazebo realtime pacing plugin not built: {plugin}')
    rate.text = '0'
    ET.SubElement(world, 'plugin', {
        'filename': str(plugin),
        'name': 'usv_sim_realtime::RealtimePacer',
    })
    # Preserve any URI that was resolved relative to the original SDF file.
    for uri in world.iter('uri'):
        text = (uri.text or '').strip()
        if text and '://' not in text and not Path(text).is_absolute():
            candidate = source.parent / text
            if candidate.exists():
                uri.text = str(candidate.resolve())

    stage = tempfile.TemporaryDirectory(prefix='usv_gazebo_world_')
    atexit.register(stage.cleanup)
    staged_world = Path(stage.name) / source.name
    tree.write(staged_world, encoding='utf-8', xml_declaration=True)
    return str(staged_world)
