"""Apply and verify the measured box obstacles in the real sorting scene."""
import math
import re

import numpy as np
import rospy
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.msg import CollisionObject, PlanningSceneComponents
from moveit_msgs.srv import ApplyPlanningScene, ApplyPlanningSceneRequest, GetPlanningScene
from shape_msgs.msg import SolidPrimitive
from tf.transformations import quaternion_from_matrix, quaternion_matrix

BOX_PREFIX = 'thesis_box_'


def box_document(frame, rows):
    if not frame or any(char.isspace() for char in frame):
        raise ValueError('请填写 MoveIt 规划坐标系')
    boxes = []
    ids = set()
    for name, x, y, z, length, width, height, yaw in rows:
        if not re.fullmatch(r'[A-Za-z0-9_-]+', name) or name in ids:
            raise ValueError('盒子名称需唯一，只能包含字母、数字、下划线或连字符')
        ids.add(name)
        values = tuple(float(value) for value in (x, y, z, length, width, height, yaw))
        if not all(math.isfinite(value) for value in values) or min(values[3:6]) <= 0:
            raise ValueError('坐标和角度必须为有限数值，长宽高必须大于零')
        boxes.append(dict(id=BOX_PREFIX+name, center_m=values[:3], size_m=values[3:6], yaw_deg=values[6]))
    return dict(frame_id=frame, boxes=boxes)


def collision_object(frame, box):
    obstacle = CollisionObject(id=box['id'], operation=CollisionObject.ADD)
    obstacle.header.frame_id = frame
    x, y, z = box.get('planning_center_m', box['center_m'])
    obstacle.pose.position.x, obstacle.pose.position.y, obstacle.pose.position.z = x, y, z
    half_angle = math.radians(box['yaw_deg']) / 2
    orientation = box.get('planning_quaternion_xyzw', (0, 0, math.sin(half_angle), math.cos(half_angle)))
    (obstacle.pose.orientation.x, obstacle.pose.orientation.y,
     obstacle.pose.orientation.z, obstacle.pose.orientation.w) = orientation
    obstacle.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=box['size_m'])]
    local = Pose()
    local.orientation.w = 1
    obstacle.primitive_poses = [local]
    return obstacle


def pose_matrix(pose):
    orientation = pose.orientation
    matrix = quaternion_matrix([orientation.x, orientation.y, orientation.z, orientation.w])
    matrix[:3, 3] = [pose.position.x, pose.position.y, pose.position.z]
    return matrix


def transform_pose(pose, source, target, listener):
    if source == target:
        return pose
    listener.waitForTransform(target, source, rospy.Time(0), rospy.Duration(5))
    stamped = PoseStamped(pose=pose)
    stamped.header.frame_id = source
    return listener.transformPose(target, stamped).pose


def read_boxes(frame, listener):
    """Read the workbench's boxes from MoveIt into the chosen editing frame."""
    rospy.wait_for_service('/get_planning_scene', timeout=5)
    get_scene = rospy.ServiceProxy('/get_planning_scene', GetPlanningScene)
    components = PlanningSceneComponents(components=PlanningSceneComponents.WORLD_OBJECT_GEOMETRY)
    rows = []
    for obj in get_scene(components).scene.world.collision_objects:
        if not obj.id.startswith(BOX_PREFIX):
            continue
        if (len(obj.primitives) != 1 or len(obj.primitive_poses) != 1 or obj.meshes or obj.planes
                or obj.primitives[0].type != SolidPrimitive.BOX or len(obj.primitives[0].dimensions) != 3):
            raise ValueError('场景中的实验物体不是单个矩形盒子：' + obj.id)
        matrix = pose_matrix(obj.pose) @ pose_matrix(obj.primitive_poses[0])
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = matrix[:3, 3]
        (pose.orientation.x, pose.orientation.y, pose.orientation.z,
         pose.orientation.w) = quaternion_from_matrix(matrix)
        local = pose_matrix(transform_pose(pose, obj.header.frame_id, frame, listener))
        if not np.allclose(local[:3, 2], [0, 0, 1], atol=1e-6, rtol=0):
            raise ValueError('盒子在所选坐标系中有倾斜角，无法只用偏航编辑：' + obj.id)
        yaw = math.degrees(math.atan2(local[1, 0], local[0, 0]))
        rows.append((obj.id[len(BOX_PREFIX):], *local[:3, 3], *obj.primitives[0].dimensions, yaw))
    box_document(frame, rows)
    return sorted(rows)


def verify_boxes(objects, document, planning_frame):
    frame = document['frame_id']
    if frame != planning_frame:
        raise ValueError('盒子坐标系需与规划坐标系一致：{}'.format(planning_frame))
    actual = {obj.id: obj for obj in objects if obj.id.startswith(BOX_PREFIX)}
    if set(actual) != {box['id'] for box in document['boxes']}:
        raise ValueError('PlanningScene 中的实验盒子与本次设置不一致，请重新应用')
    for box in document['boxes']:
        obj = actual[box['id']]
        expected = collision_object(frame, box)
        if (obj.header.frame_id != frame or len(obj.primitives) != 1 or len(obj.primitive_poses) != 1
                or obj.meshes or obj.planes or obj.primitives[0].type != SolidPrimitive.BOX
                or len(obj.primitives[0].dimensions) != 3
                or not np.allclose(obj.primitives[0].dimensions, box['size_m'], atol=1e-6, rtol=0)
                or not np.allclose(pose_matrix(obj.pose) @ pose_matrix(obj.primitive_poses[0]),
                                   pose_matrix(expected.pose), atol=1e-6, rtol=0)):
            raise ValueError('PlanningScene 中的盒子位姿或尺寸不匹配：' + obj.id)


def apply_boxes(document, listener):
    frame = document['frame_id']
    rospy.wait_for_service('/get_planning_scene', timeout=5)
    rospy.wait_for_service('/apply_planning_scene', timeout=5)
    get_scene = rospy.ServiceProxy('/get_planning_scene', GetPlanningScene)
    components = PlanningSceneComponents(components=PlanningSceneComponents.WORLD_OBJECT_GEOMETRY |
                                          PlanningSceneComponents.ROBOT_STATE)
    current = get_scene(components).scene
    planning_frame = current.robot_state.joint_state.header.frame_id or frame
    boxes = document['boxes']
    if boxes and planning_frame != frame:
        listener.waitForTransform(planning_frame, frame, rospy.Time(0), rospy.Duration(5))
        stamp = listener.getLatestCommonTime(planning_frame, frame)
        transformed = []
        for box in boxes:
            obj = collision_object(frame, box)
            obj.header.stamp = stamp
            pose = listener.transformPose(planning_frame, PoseStamped(header=obj.header, pose=obj.pose)).pose
            transformed.append(dict(box, planning_center_m=[pose.position.x, pose.position.y, pose.position.z],
                                    planning_quaternion_xyzw=[pose.orientation.x, pose.orientation.y,
                                                              pose.orientation.z, pose.orientation.w]))
        boxes = transformed
    canonical = dict(source_frame_id=frame, frame_id=planning_frame, boxes=boxes)
    request = ApplyPlanningSceneRequest()
    request.scene.is_diff = request.scene.robot_state.is_diff = True
    additions = [collision_object(planning_frame, box) for box in boxes]
    keep = {obj.id for obj in additions}
    for obj in current.world.collision_objects:
        if obj.id.startswith(BOX_PREFIX) and obj.id not in keep:
            removal = CollisionObject(id=obj.id, operation=CollisionObject.REMOVE)
            removal.header.frame_id = planning_frame
            request.scene.world.collision_objects.append(removal)
    request.scene.world.collision_objects.extend(additions)
    if request.scene.world.collision_objects:
        if not rospy.ServiceProxy('/apply_planning_scene', ApplyPlanningScene)(request).success:
            raise RuntimeError('MoveIt 拒绝了实验盒子更新')
    verify_boxes(get_scene(components).scene.world.collision_objects, canonical, planning_frame)
    return canonical
