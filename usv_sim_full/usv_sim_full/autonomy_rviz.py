"""Build the CCS v2 RViz configuration from its existing sensor/display template."""
import copy


def configure_autonomy_panel(document, namespace, simulation_tests=True, simulation_authority=False):
    config = copy.deepcopy(document)
    namespace = namespace.strip('/')
    panel_class = 'nav2_rviz_plugins/USV Autonomy'
    existing = next((p for p in config.get('Panels', []) if p.get('Class') == panel_class), None)
    panels = [p for p in config.get('Panels', []) if p.get('Class') != panel_class]
    for original in panels:
        if original.get('Class') == 'nav2_rviz_plugins/Navigation 2':
            # Keep the original widget and target workflow; its optional adapter
            # routes requests through the task lifecycle instead of bypassing it.
            original['Managed Task'] = True
            original['Namespace'] = namespace
    panel = dict(existing or {})
    panel.update({'Class': panel_class, 'Namespace': namespace, 'Global Frame': 'map',
                   'Simulation Tests': bool(simulation_tests),
                   'Simulation Authority': bool(simulation_tests and simulation_authority)})
    panel.setdefault('Name', 'USV BT v2')
    geometry = config.get('Window Geometry', {})
    if isinstance(geometry.get('Width'), int) and isinstance(geometry.get('Height'), int):
        panel['Base Window Width'] = geometry['Width']
        panel['Base Window Height'] = geometry['Height']
    panels.append(panel)
    config['Panels'] = panels
    manager = config.setdefault('Visualization Manager', {})
    previews = {'Draft Route (waypoints, not planned)': 'draft_route',
                'HOLD Region (inner / outer)': 'hold_region'}
    prefix = '/' + namespace if namespace else ''
    berthing_displays = [
        {'Class': 'rviz_default_plugins/Map', 'Name': '靠离泊规划障碍（规划输入）',
         'Enabled': True, 'Alpha': 0.45, 'Color Scheme': 'costmap', 'Draw Behind': False,
         'Use Timestamp': False, 'Value': True,
         'Topic': {'Value': prefix + '/docking/planning_map', 'Depth': 1,
                   'Durability Policy': 'Transient Local', 'Reliability Policy': 'Reliable',
                   'History Policy': 'Keep Last'},
         'Update Topic': {'Value': prefix + '/docking/planning_map_updates', 'Depth': 5,
                          'Durability Policy': 'Volatile', 'Reliability Policy': 'Reliable',
                          'History Policy': 'Keep Last'}},
        {'Class': 'rviz_default_plugins/Map', 'Name': '靠离泊雷达障碍（感知对照）',
         'Enabled': False, 'Alpha': 0.35, 'Color Scheme': 'costmap', 'Draw Behind': False,
         'Use Timestamp': False, 'Value': False,
         'Topic': {'Value': prefix + '/docking/perception_map', 'Depth': 1,
                   'Durability Policy': 'Transient Local', 'Reliability Policy': 'Reliable',
                   'History Policy': 'Keep Last'},
         'Update Topic': {'Value': prefix + '/docking/perception_map_updates', 'Depth': 5,
                          'Durability Policy': 'Volatile', 'Reliability Policy': 'Reliable',
                          'History Policy': 'Keep Last'}},
    ]
    path_specs = (
        ('靠泊规划路径', '/docking/path', '255; 140; 0', 0.15),
        ('靠泊参考轨迹', '/docking/trajectory', '0; 200; 255', 0.25),
        ('离泊规划路径', '/undocking/path', '255; 140; 0', 0.15),
        ('离泊参考轨迹', '/undocking/trajectory', '0; 200; 255', 0.25),
    )
    for display_name, suffix, color, width in path_specs:
        berthing_displays.append({
            'Class': 'rviz_default_plugins/Path', 'Name': display_name, 'Enabled': True,
            'Color': color, 'Line Style': 'Lines', 'Line Width': width,
            'Length': 0.3, 'Head Diameter': 0.3, 'Head Length': 0.2,
            'Offset': {'X': 0, 'Y': 0, 'Z': 0}, 'Pose Color': '255; 85; 255',
            'Pose Style': 'None', 'Radius': 0.03, 'Shaft Diameter': 0.1,
            'Shaft Length': 0.1, 'Value': True,
            'Topic': {'Value': prefix + suffix, 'Depth': 1,
                      'Durability Policy': 'Transient Local', 'Reliability Policy': 'Reliable',
                      'History Policy': 'Keep Last'},
        })
    managed_names = set(previews) | {display['Name'] for display in berthing_displays}
    displays = [d for d in manager.get('Displays', []) if d.get('Name') not in managed_names]
    displays.extend(berthing_displays)
    for display_name, topic_name in previews.items():
        displays.append({'Class': 'rviz_default_plugins/MarkerArray', 'Name': display_name,
                         'Enabled': True, 'Namespaces': {},
                         'Topic': {'Value': prefix + '/autonomy/' + topic_name, 'Depth': 1,
                                   'Durability Policy': 'Transient Local',
                                   'Reliability Policy': 'Reliable', 'History Policy': 'Keep Last'}})
    manager['Displays'] = displays
    goal_class = 'nav2_rviz_plugins/USV Goal'
    tools = [tool for tool in manager.get('Tools', []) if tool.get('Class') != goal_class]
    topic = '/' + namespace + '/autonomy/goal_pose' if namespace else '/autonomy/goal_pose'
    tools.append({'Class': goal_class, 'Topic': topic})
    manager['Tools'] = tools
    # In particular preserve QMainWindow State, camera docks, view, size and
    # all original panels/tools/displays; managed controls and previews append.
    return config
