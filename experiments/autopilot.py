import krpc
import time
import numpy as np
from simple_pid import PID
from scipy.spatial.transform import Rotation

from ksp.common import calculate_angle, create_relative_reference_frame

# same with krpc
stopping_time = np.array([0.5, 0.5, 0.5])
deceleration_time = np.array([5, 5, 5])
attenuation_angle = np.array([1, 1, 1])
RollThreshold = 5


def angles_to_angular_velocity(angles: np.ndarray, torque: tuple, moi: tuple) -> np.ndarray:
    result = np.zeros(3)
    for i in range(3):
        theta = np.deg2rad(angles[i])
        max_acceleration = torque[i] / moi[i]
        max_velocity = max_acceleration * stopping_time[i]
        acceleration = min(max_acceleration, max_velocity / deceleration_time[i])
        velocity = -np.sign(angles[i]) * min(max_velocity, np.sqrt(2.0 * np.abs(theta) * acceleration))
        attenuation_theta = np.deg2rad(attenuation_angle[i])
        exp_term = -((np.abs(theta) - attenuation_theta) * (6.0 / attenuation_theta)) if attenuation_theta != 0 else -1e6
        attenuation = 1.0 / (1.0 + np.exp(exp_term))
        if np.isnan(attenuation):
            attenuation = 0.0
        result[i] = velocity * attenuation
    return result


def clamp_angle_180(angle: float) -> float:
    angle = (angle + 180.0) % 360.0 - 180.0
    return angle


def compute_target_angular_velocity(torque: tuple, moi: tuple, vessel, target_rotation: Rotation, target_direction: np.ndarray) -> np.ndarray:
    current_rotation = Rotation.from_quat(vessel.rotation(referenceFrame))  # (x y z w), same in krpc and scipy
    current_direction = np.array(vessel.direction(referenceFrame))

    if not np.isnan(target_roll):
        # Use rotation difference (roll mode)
        rotation = target_rotation * current_rotation.inv()
    else:
        # Use direction difference
        v1 = current_direction / np.linalg.norm(current_direction)
        v2 = target_direction / np.linalg.norm(target_direction)
        cross = np.cross(v1, v2)
        dot = np.dot(v1, v2)
        if np.isclose(dot, -1.0):
            ortho = np.array([1.0, 0.0, 0.0]) if abs(v1[0]) < 0.9 else np.array([0.0, 1.0, 0.0])  # 靠近-180的时候不容易找旋转轴，固定这种情况给一个确定的轴
            axis = np.cross(v1, ortho)
            axis /= np.linalg.norm(axis)
            rotation = Rotation.from_rotvec(np.pi * axis)
        elif np.isclose(dot, 1.0):
            rotation = Rotation.identity()  # 快到的时候给eye矩阵，不用动了
        else:
            axis = cross / np.linalg.norm(cross)
            angle = np.arccos(dot)
            rotation = Rotation.from_rotvec(angle * axis)  # 一般情况解算轴和角

    angle_axis = rotation.as_rotvec()
    angle = np.linalg.norm(angle_axis)
    axis = angle_axis / angle if angle != 0 else np.zeros(3)
    angle_deg = clamp_angle_180(np.rad2deg(angle))
    angles = axis * angle_deg
    return angles_to_angular_velocity(angles, torque, moi)


def manual_control() -> None:
    while True:
        try:
            '''state.Pitch = (float)output.x;
               state.Roll = (float)output.y;
               state.Yaw = (float)output.z;'''

            # target
            targetRotation = Rotation.from_euler('xyz', [target_pitch, target_roll, target_heading], degrees=True)
            targetDirection = targetRotation.apply([0, 1, 0])
            targetAngularVelocity = compute_target_angular_velocity(torqueReactionWheel()[0], momentOfInertia(), activeVessel, targetRotation, targetDirection)

            # current
            currentDirection = activeVessel.direction(referenceFrame)
            currentAngularVelocity = activeVessel.angular_velocity(referenceFrame)

            if calculate_angle(targetDirection, currentDirection) < RollThreshold or not ENABLE_ROLL:
                targetDirection[1] = 0

            # reset point
            pitch_angular_velocity_controller.setpoint = targetAngularVelocity[0]
            heading_angular_velocity_controller.setpoint = targetAngularVelocity[2]
            if ENABLE_ROLL:
                roll_angular_velocity_controller.setpoint = targetAngularVelocity[1]

            # execute
            activeVessel.control.pitch = pitch_angular_velocity_controller(currentAngularVelocity[0])
            activeVessel.control.yaw = heading_angular_velocity_controller(currentAngularVelocity[2])
            if ENABLE_ROLL:
                activeVessel.control.roll = roll_angular_velocity_controller(currentAngularVelocity[1])

            time.sleep(0.05)
        except KeyboardInterrupt:
            break


def ap_control() -> None:
    activeVessel.auto_pilot.target_roll = 0
    activeVessel.auto_pilot.engage()
    while True:
        try:
            new_frame = create_relative_reference_frame(space_center, activeVessel)
            activeVessel.auto_pilot.reference_frame = new_frame
            activeVessel.auto_pilot.target_direction = -np.array(activeVessel.flight(new_frame).velocity)

            time.sleep(0.05)
        except KeyboardInterrupt:
            break


if __name__ == '__main__':
    conn = krpc.connect(name='default')
    space_center = conn.space_center
    activeVessel = space_center.active_vessel

    # pitch = conn.add_stream(getattr, activeVessel.flight(), 'pitch')
    # heading = conn.add_stream(getattr, activeVessel.flight(), 'heading')
    # roll = conn.add_stream(getattr, activeVessel.flight(), 'roll')
    torqueReactionWheel = conn.add_stream(getattr, activeVessel, 'available_reaction_wheel_torque')
    momentOfInertia = conn.add_stream(getattr, activeVessel, 'moment_of_inertia')
    referenceFrame = activeVessel.orbital_reference_frame

    ENABLE_ROLL = True
    if ENABLE_ROLL:
        target_roll = 0
        roll_angular_velocity_controller = PID(Kp=0.02, Ki=0, Kd=0.01, output_limits=(-1, 1))
    else:
        target_roll = np.nan
        roll_angular_velocity_controller = None
    target_heading = 45
    target_pitch = 45
    pitch_angular_velocity_controller = PID(Kp=0.1, Ki=0.01, Kd=0.4, output_limits=(-1, 1))
    heading_angular_velocity_controller = PID(Kp=0.1, Ki=0.01, Kd=0.4, output_limits=(-1, 1))

    # manual_control()
    ap_control()
