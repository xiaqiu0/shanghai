import launch
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.actions import SetLaunchConfiguration
from launch.conditions import IfCondition
from launch.conditions import UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.actions import LoadComposableNodes
from launch_ros.descriptions import ComposableNode


def parse_selected_lidar_indices(raw_value, topic_count):
    value = raw_value.strip()
    if not value:
        raise RuntimeError("selected_lidar_indices must not be empty.")

    tokens = [token.strip() for token in value.split(",")]
    if any(not token for token in tokens):
        raise RuntimeError(
            "selected_lidar_indices must be a comma-separated list, for example: 0,1,2,3,4."
        )

    selected_indices = []
    for token in tokens:
        try:
            index = int(token)
        except ValueError:
            raise RuntimeError(
                f"selected_lidar_indices contains an invalid index: '{token}'."
            )

        if index < 0 or index >= topic_count:
            raise RuntimeError(
                f"selected_lidar_indices index {index} is out of range [0, {topic_count - 1}]."
            )
        if index in selected_indices:
            raise RuntimeError(f"selected_lidar_indices contains duplicate index {index}.")
        selected_indices.append(index)

    if 0 not in selected_indices:
        raise RuntimeError("selected_lidar_indices must include index 0 because it is the main topic.")
    if len(selected_indices) < 2:
        raise RuntimeError("At least two lidar topics must be selected.")

    return selected_indices


def select_topic_transform_xyzrpy(all_topic_transform_xyzrpy, selected_indices):
    topic_transform_xyzrpy = []
    for index in selected_indices:
        transform_base = index * 6
        topic_transform_xyzrpy.extend(
            all_topic_transform_xyzrpy[transform_base:transform_base + 6]
        )
    return topic_transform_xyzrpy


def parse_min_topics_to_publish(raw_value, selected_topic_count):
    value = raw_value.strip().lower()
    if value in ("auto", "all", "selected"):
        return selected_topic_count

    try:
        min_topics_to_publish = int(value)
    except ValueError:
        raise RuntimeError(
            "min_topics_to_publish must be 'auto' or an integer in "
            f"[1, {selected_topic_count}]."
        )

    if min_topics_to_publish < 1 or min_topics_to_publish > selected_topic_count:
        raise RuntimeError(
            "min_topics_to_publish must be in "
            f"[1, {selected_topic_count}] for the selected lidar topics. "
            f"Current value: {min_topics_to_publish}"
        )

    return min_topics_to_publish


def parse_main_lidar_position(raw_value):
    value = raw_value.strip().lower()
    aliases = {
        "front": "front",
        "front_lidar": "front",
        "old": "front",
        "previous": "front",
        "rear": "rear",
        "rear_lidar": "rear",
        "back": "rear",
    }

    if value not in aliases:
        raise RuntimeError(
            "main_lidar_position must be one of: front, rear. "
            f"Current value: {raw_value}"
        )

    return aliases[value]


def launch_setup(context, *args, **kwargs):
    def launch_float(name):
        return float(LaunchConfiguration(name).perform(context))

    all_input_topics = [
        "/ouster/points",
        "/perception/lidar_master_front_pointcloud",
        "/perception/lidar_master_left_pointcloud",
        "/perception/lidar_master_right_pointcloud",
        "/perception/lidar_slave_front_pointcloud",
        "/perception/lidar_slave_left_pointcloud",
        "/perception/lidar_slave_right_pointcloud",
    ]

    # [x, y, z, roll, pitch, yaw]
    #

    # p_ouster = T_ouster_this_topic * p_this_topic
    #

    front_topic_transform_xyzrpy = [
        # /ouster/points
        0.0, 0.0, 0.0, 0.0, 0.0, 0.0,

        # /perception/lidar_master_front_pointcloud
        0.292236, 0.049771, -0.945670, 1.898976, -1.549679, 1.251651,

        # /perception/lidar_master_left_pointcloud
        -1.36157, 0.914950, -0.552123, -1.693919, -1.340898, 0.093920,

        # /perception/lidar_master_right_pointcloud
        -1.371747, -1.056525, -0.404930, 1.486316, -1.566308, 0.065811,

        # /perception/lidar_slave_front_pointcloud
        -20.731201, 0.449287, -1.013757, 1.625208, -1.283314, -1.626597,

        # /perception/lidar_slave_left_pointcloud
        -18.299484, 1.339535, -0.393351, 1.333517, -1.528020, -2.918728,

        # /perception/lidar_slave_right_pointcloud
        -19.165349, -0.448610, -0.387655, -1.736310, -1.557760, -2.976384,
    ]
    
    rear_topic_transform_xyzrpy = [
        # /ouster/points  rear
        0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
    # /perception/lidar_master_front_pointcloud
        -20.516341, -0.011474, -2.374531, 2.772848, -1.538619, -2.744639,
    # /perception/lidar_master_left_pointcloud
        -18.856223, -0.841999, -1.935528, -1.652586, -1.318277, -3.068897,
    # /perception/lidar_master_right_pointcloud
        -18.886597, 1.130393, -1.804263, 1.828788, -1.541938, 2.883868,
    # /perception/lidar_slave_front_pointcloud
        0.506714, -0.011921, -1.949896, 1.543674, -1.275521, 1.612012,
    # /perception/lidar_slave_left_pointcloud
        -1.921686, -0.943387, -1.379012, 0.802523, -1.544804, 0.791328,
    # /perception/lidar_slave_right_pointcloud
        -1.090000, 0.860878, -1.367781, 2.344468, -1.556226, 2.373492,
    ]

    main_lidar_position = parse_main_lidar_position(
        LaunchConfiguration("main_lidar_position").perform(context)
    )
    all_topic_transform_xyzrpy_by_position = {
        "front": front_topic_transform_xyzrpy,
        "rear": rear_topic_transform_xyzrpy,
    }
    all_topic_transform_xyzrpy = all_topic_transform_xyzrpy_by_position[main_lidar_position]
    ego_vehicle_filter_arg_prefix = f"{main_lidar_position}_"

    all_input_offset_msec = [0.0] * len(all_input_topics)
    selected_lidar_indices = parse_selected_lidar_indices(
        LaunchConfiguration("selected_lidar_indices").perform(context),
        len(all_input_topics),
    )
    input_topics = [all_input_topics[index] for index in selected_lidar_indices]
    input_offset_msec = [all_input_offset_msec[index] for index in selected_lidar_indices]
    topic_transform_xyzrpy = select_topic_transform_xyzrpy(
        all_topic_transform_xyzrpy, selected_lidar_indices
    )
    min_topics_to_publish = parse_min_topics_to_publish(
        LaunchConfiguration("min_topics_to_publish").perform(context),
        len(input_topics),
    )

    print(
        "pointcloud_concatenate main_lidar_position="
        f"{main_lidar_position}, selected_lidar_indices={selected_lidar_indices}, "
        f"input_topics={len(input_topics)}, "
        f"min_topics_to_publish={min_topics_to_publish}"
    )

    concat_component = ComposableNode(
        package="pointcloud_concatenate",
        plugin="pointcloud_concatenate::PointCloudOffsetConcatenationComponent",
        name="concatenate_data_with_offset",
        remappings=[("output", "/sensing/lidar/concatenated/pointcloud")],
        parameters=[
            {
                "input_topics": input_topics,
                "main_topic": input_topics[0],

                "input_offset_msec": input_offset_msec,

                "topic_transform_xyzrpy": topic_transform_xyzrpy,

                "output_frame": LaunchConfiguration("base_frame"),

                #  time_tolerance_msec
                "time_tolerance_msec": LaunchConfiguration("time_tolerance_msec"),
                "maximum_buffer_size": LaunchConfiguration("maximum_buffer_size"),
                "maximum_queue_size": LaunchConfiguration("maximum_queue_size"),
                "maximum_processing_queue_size": LaunchConfiguration("maximum_processing_queue_size"),
                "parallelize_transform": LaunchConfiguration("parallelize_transform"),
                "enable_performance_debug": LaunchConfiguration("enable_performance_debug"),
                "use_reliable_output_qos": LaunchConfiguration("use_reliable_output_qos"),
                "output_qos_depth": LaunchConfiguration("output_qos_depth"),
                "min_topics_to_publish": min_topics_to_publish,

                # enable_voxel_filter
                "enable_voxel_filter": LaunchConfiguration("enable_voxel_filter"),
                "voxel_leaf_size": LaunchConfiguration("voxel_leaf_size"),

                "enable_crop_filter": LaunchConfiguration("enable_crop_filter"),
                "crop_filter_min_xyz": [
                    launch_float("crop_filter_min_x"),
                    launch_float("crop_filter_min_y"),
                    launch_float("crop_filter_min_z"),
                ],
                "crop_filter_max_xyz": [
                    launch_float("crop_filter_max_x"),
                    launch_float("crop_filter_max_y"),
                    launch_float("crop_filter_max_z"),
                ],

                "enable_ego_vehicle_filter": LaunchConfiguration(
                    f"{ego_vehicle_filter_arg_prefix}enable_ego_vehicle_filter"
                ),
                "ego_vehicle_filter_min_xyz": [
                    launch_float(f"{ego_vehicle_filter_arg_prefix}ego_vehicle_filter_min_x"),
                    launch_float(f"{ego_vehicle_filter_arg_prefix}ego_vehicle_filter_min_y"),
                    launch_float(f"{ego_vehicle_filter_arg_prefix}ego_vehicle_filter_min_z"),
                ],
                "ego_vehicle_filter_max_xyz": [
                    launch_float(f"{ego_vehicle_filter_arg_prefix}ego_vehicle_filter_max_x"),
                    launch_float(f"{ego_vehicle_filter_arg_prefix}ego_vehicle_filter_max_y"),
                    launch_float(f"{ego_vehicle_filter_arg_prefix}ego_vehicle_filter_max_z"),
                ],

                "angle_range_deg": [-180.0, 180.0],
                "angle_limit_lidar_index": -1,
            }
        ],
        extra_arguments=[{"use_intra_process_comms": LaunchConfiguration("use_intra_process")}],
    )

    container = ComposableNodeContainer(
        name=LaunchConfiguration("container_name"),
        namespace="",
        package="rclcpp_components",
        executable=LaunchConfiguration("container_executable"),
        composable_node_descriptions=[],
        condition=UnlessCondition(LaunchConfiguration("use_pointcloud_container")),
        output="screen",
    )

    target_container = (
        container
        if UnlessCondition(LaunchConfiguration("use_pointcloud_container")).evaluate(context)
        else LaunchConfiguration("container_name")
    )

    concat_loader = LoadComposableNodes(
        composable_node_descriptions=[concat_component],
        target_container=target_container,
    )

    return [container, concat_loader]


def generate_launch_description():
    launch_arguments = []

    def add_launch_arg(name: str, default_value=None):
        launch_arguments.append(DeclareLaunchArgument(name, default_value=default_value))


    add_launch_arg("base_frame", "os_lidar")
    add_launch_arg("main_lidar_position", "rear")

    add_launch_arg("time_tolerance_msec", "300.0")
    add_launch_arg("maximum_buffer_size", "10")
    add_launch_arg("maximum_queue_size", "10")
    add_launch_arg("maximum_processing_queue_size", "1")
    add_launch_arg("parallelize_transform", "True")
    add_launch_arg("enable_performance_debug", "False")
    add_launch_arg("use_reliable_output_qos", "False")
    add_launch_arg("output_qos_depth", "10")
    add_launch_arg("selected_lidar_indices", "0,1,2,3,4,5,6")
    add_launch_arg("min_topics_to_publish", "auto")
    add_launch_arg("enable_voxel_filter", "True")
    add_launch_arg("voxel_leaf_size", "0.05")
    add_launch_arg("enable_crop_filter", "True")
    add_launch_arg("crop_filter_min_x", "-80.0")
    add_launch_arg("crop_filter_min_y", "-30.0")
    add_launch_arg("crop_filter_min_z", "-4.0")
    add_launch_arg("crop_filter_max_x", "120.0")
    add_launch_arg("crop_filter_max_y", "30.0")
    add_launch_arg("crop_filter_max_z", "8.0")
    add_launch_arg("front_enable_ego_vehicle_filter", "True")
    add_launch_arg("front_ego_vehicle_filter_min_x", "-21.1")
    add_launch_arg("front_ego_vehicle_filter_min_y", "-0.98")
    add_launch_arg("front_ego_vehicle_filter_min_z", "-1.62")
    add_launch_arg("front_ego_vehicle_filter_max_x", "0.4")
    add_launch_arg("front_ego_vehicle_filter_max_y", "1.02")
    add_launch_arg("front_ego_vehicle_filter_max_z", "0.98")
    add_launch_arg("rear_enable_ego_vehicle_filter", "True")
    add_launch_arg("rear_ego_vehicle_filter_min_x", "-21")
    add_launch_arg("rear_ego_vehicle_filter_min_y", "-1.03")
    add_launch_arg("rear_ego_vehicle_filter_min_z", "-2.6")
    add_launch_arg("rear_ego_vehicle_filter_max_x", "0.5")
    add_launch_arg("rear_ego_vehicle_filter_max_y", "0.99")
    add_launch_arg("rear_ego_vehicle_filter_max_z", "0.1")

    add_launch_arg("use_multithread", "True")
    add_launch_arg("use_intra_process", "True")
    add_launch_arg("use_pointcloud_container", "False")
    add_launch_arg("container_name", "pointcloud_concatenate_container")

    set_container_executable = SetLaunchConfiguration(
        "container_executable",
        "component_container",
        condition=UnlessCondition(LaunchConfiguration("use_multithread")),
    )

    set_container_mt_executable = SetLaunchConfiguration(
        "container_executable",
        "component_container_mt",
        condition=IfCondition(LaunchConfiguration("use_multithread")),
    )

    return launch.LaunchDescription(
        launch_arguments
        + [set_container_executable, set_container_mt_executable]
        + [OpaqueFunction(function=launch_setup)]
    )
