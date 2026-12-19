import numpy as np


def set_engine_gimbal(lists: list, gim: float):
    gim = max(min(gim, 1), 0)
    for item in lists:
        item.engine.gimbal_limit = gim


def create_relative_reference_frame(space_center, vessel):
    body_frame = vessel.orbit.body.reference_frame  # 地固系
    lon = vessel.flight(body_frame).longitude
    lat = vessel.flight(body_frame).latitude
    # 绕y轴旋转-lon度
    temp1 = space_center.ReferenceFrame.create_relative(body_frame, rotation=(0., np.sin(-lon / 2. * np.pi / 180), 0., np.cos(-lon / 2. * np.pi / 180)))
    # 绕z轴旋转lat度
    temp2 = space_center.ReferenceFrame.create_relative(temp1, rotation=(0., 0., np.sin(lat / 2. * np.pi / 180), np.cos(lat / 2. * np.pi / 180)))
    # 沿x轴平移
    height = vessel.orbit.body.surface_height(lat, lon) + vessel.orbit.body.equatorial_radius
    target_frame = space_center.ReferenceFrame.create_relative(temp2, position=(height, 0., 0.))
    return target_frame


def calculate_angle(vec1: np.ndarray, vec2: np.ndarray) -> float:
    dot_product = np.dot(vec1, vec2)
    norm1 = np.linalg.norm(vec1)
    norm2 = np.linalg.norm(vec2)
    cos_theta = dot_product / (norm1 * norm2)
    angle_radians = np.arccos(np.clip(cos_theta, -1.0, 1.0))
    return angle_radians
