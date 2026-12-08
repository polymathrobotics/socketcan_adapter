# Copyright (c) 2025-present Polymath Robotics, Inc. All rights reserved
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
# Copyright 2021 the Autoware Foundation
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# Co-developed by Tier IV, Inc. and Apex.AI, Inc.


from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessStart
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.parameter_descriptions import ParameterValue
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    # Define args
    can_interface_arg = DeclareLaunchArgument('can_interface', default_value='vcan0')
    ip_address_arg = DeclareLaunchArgument('ip_address', default_value='192.168.0.34')
    port_arg = DeclareLaunchArgument('port', default_value='4000')
    model_arg = DeclareLaunchArgument('model', default_value='ax140900')
    tcp_nodelay_arg = DeclareLaunchArgument('tcp_nodelay', default_value='true')

    axiomatic_bridge_node = LifecycleNode(
        package='axiomatic_adapter_ros',
        executable='axiomatic_bridge',
        name='axiomatic_bridge',
        namespace='',
        parameters=[
            {
                'can_interface': LaunchConfiguration('can_interface'),
                'ip_address': LaunchConfiguration('ip_address'),
                'port': ParameterValue(LaunchConfiguration('port'), value_type=int),
                'model': LaunchConfiguration('model'),
                'tcp_nodelay': ParameterValue(LaunchConfiguration('tcp_nodelay'), value_type=bool),
            }
        ],
        output='screen',
    )

    axiomatic_bridge_configure_event_handler = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=axiomatic_bridge_node,
            on_start=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(axiomatic_bridge_node),
                        transition_id=Transition.TRANSITION_CONFIGURE,
                    ),
                ),
            ],
        ),
        condition=IfCondition(LaunchConfiguration('auto_configure')),
    )

    axiomatic_bridge_activate_event_handler = RegisterEventHandler(
        event_handler=OnStateTransition(
            target_lifecycle_node=axiomatic_bridge_node,
            start_state='configuring',
            goal_state='inactive',
            entities=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(axiomatic_bridge_node),
                        transition_id=Transition.TRANSITION_ACTIVATE,
                    ),
                ),
            ],
        ),
        condition=IfCondition(LaunchConfiguration('auto_activate')),
    )

    return LaunchDescription([
        can_interface_arg,
        ip_address_arg,
        port_arg,
        model_arg,
        tcp_nodelay_arg,
        DeclareLaunchArgument('auto_configure', default_value='true'),
        DeclareLaunchArgument('auto_activate', default_value='true'),
        axiomatic_bridge_node,
        axiomatic_bridge_configure_event_handler,
        axiomatic_bridge_activate_event_handler,
    ])
