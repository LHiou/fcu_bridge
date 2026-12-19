import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _launch_bridge(context, default_config):
    config = LaunchConfiguration('config').perform(context)
    namespace = LaunchConfiguration('namespace').perform(context)
    if not namespace:
        # 旧配置缺少 uav_namespace 时读取包内默认值。
        for path in (config, default_config.perform(context)):
            with open(path, encoding='utf-8') as stream:
                params = yaml.safe_load(stream).get('/**/fcu_bridge', {}).get('ros__parameters', {})
            if 'uav_namespace' in params:
                namespace = params['uav_namespace']
                break
        if not isinstance(namespace, str) or not namespace.strip():
            raise ValueError('uav_namespace 必须为非空字符串')

    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    return [Node(
        package='fcu_bridge', executable='bridge', namespace=namespace,
        parameters=[config, {'use_sim_time': use_sim_time}],
        output='screen',
    )]


def generate_launch_description():
    default_config = PathJoinSubstitution([FindPackageShare('fcu_bridge'), 'config', 'fcu_bridge.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument(
            'config', default_value=EnvironmentVariable('FCU_BRIDGE_CONFIG', default_value=default_config),
        ),
        DeclareLaunchArgument(
            'namespace', default_value=EnvironmentVariable('UAV_NAMESPACE', default_value=''),
            description='覆盖 YAML 中的 uav_namespace',
        ),
        DeclareLaunchArgument(
            'use_sim_time', choices=['true', 'false'],
            default_value=EnvironmentVariable('USE_SIM_TIME', default_value='false'),
        ),
        OpaqueFunction(function=_launch_bridge, args=[default_config]),
    ])
