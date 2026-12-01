"""Numerical camera/BASE/grip preview. Never issues or authorizes robot motion."""
import math


def finite_vector(values,n):
    if not isinstance(values,(list,tuple)) or len(values)!=n or any(type(v) not in (int,float) or not math.isfinite(v) for v in values):
        raise ValueError('Finite numeric vector required')
    return list(values)


def multiply(a,b):
    return [[sum(a[i][k]*b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def identity():
    return [[float(i==j) for j in range(4)] for i in range(4)]


def rpy_transform(xyz,rpy):
    x,y,z=finite_vector(xyz,3)
    r,p,yaw=finite_vector(rpy,3)
    cr,sr,cp,sp,cy,sy=math.cos(r),math.sin(r),math.cos(p),math.sin(p),math.cos(yaw),math.sin(yaw)
    return [[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr,x],
            [sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr,y],[-sp,cp*sr,cp*cr,z],[0.,0.,0.,1.]]


def pose_transform(pose_mm_zyz):
    x,y,z,a,b,c=finite_vector(pose_mm_zyz,6)
    a,b,c=(math.radians(v) for v in (a,b,c))
    ca,sa,cb,sb,cc,sc=math.cos(a),math.sin(a),math.cos(b),math.sin(b),math.cos(c),math.sin(c)
    return [[ca*cb*cc-sa*sc,-ca*cb*sc-sa*cc,ca*sb,x/1000],
            [sa*cb*cc+ca*sc,-sa*cb*sc+ca*cc,sa*sb,y/1000],[-sb*cc,sb*sc,cb,z/1000],[0.,0.,0.,1.]]


def rigid_matrix(matrix):
    if not isinstance(matrix,list) or len(matrix)!=4:
        raise ValueError('4x4 transform required')
    matrix=[finite_vector(row,4) for row in matrix]
    if any(abs(a-b)>1e-7 for a,b in zip(matrix[3],[0,0,0,1])):
        raise ValueError('Invalid homogeneous transform')
    for i in range(3):
        for j in range(3):
            if abs(sum(matrix[k][i]*matrix[k][j] for k in range(3))-float(i==j))>1e-5:
                raise ValueError('Rotation must be orthonormal')
    a=matrix
    det=a[0][0]*(a[1][1]*a[2][2]-a[1][2]*a[2][1])-a[0][1]*(a[1][0]*a[2][2]-a[1][2]*a[2][0])+a[0][2]*(a[1][0]*a[2][1]-a[1][1]*a[2][0])
    if abs(det-1)>1e-5:
        raise ValueError('Reflection is not a rigid rotation')
    return matrix


def inverse(matrix):
    a=rigid_matrix(matrix)
    out=identity()
    for i in range(3):
        for j in range(3):out[i][j]=a[j][i]
        out[i][3]=-sum(a[k][i]*a[k][3] for k in range(3))
    return out


def point(matrix,xyz):
    xyz=finite_vector(xyz,3)
    return [sum(matrix[i][j]*xyz[j] for j in range(3))+matrix[i][3] for i in range(3)]


def grip_target(contact_base_m,rotation_base_grip,*,tcp_z_m,tip_z_m,contact_depth_from_tip_m):
    """Positive contact depth is behind the tip toward the flange, in tool axes."""
    contact=finite_vector(contact_base_m,3)
    finite_vector([tcp_z_m,tip_z_m,contact_depth_from_tip_m],3)
    if min(tcp_z_m,tip_z_m)<=0 or contact_depth_from_tip_m<0:
        raise ValueError('Positive TCP/tip and nonnegative contact depth required')
    rigid_matrix(rotation_base_grip)
    offset=tip_z_m-tcp_z_m-contact_depth_from_tip_m
    return [contact[i]-rotation_base_grip[i][2]*offset for i in range(3)]


def preview(report,history,settings,*,now):
    out={'robot_motion_enabled':False,'coordinates_are_robot_goals':False,
         'calibration_confirmed':False,'calibration_accuracy_validated':False,
         'xyz_base_m':None,'grip_target_base_m':None}
    if report.get('ambiguous') or len(report.get('detections',[]))!=1:
        return dict(out,reason='A single unambiguous object is required')
    if report.get('coordinate_frame')!='realsense_color_optical_frame':
        return dict(out,reason='Expected color optical camera coordinates; refusing a second/unknown transform')
    detection=report['detections'][0]
    if detection.get('depth_valid') is not True:
        return dict(out,reason='No valid object depth')
    if report.get('camera_timestamp_domain')!='timestamp_domain.global_time':
        return dict(out,reason='Camera Unix/global timestamp is required')
    stamp=report['camera_frame_timestamp_ms']/1000
    if not math.isfinite(stamp) or stamp>now+.1 or now-stamp>3:
        return dict(out,reason='Camera observation is stale or future-dated')
    samples=history.get('samples',[])
    if not samples:
        return dict(out,reason='No actual robot monitoring pose')
    sample=min(samples,key=lambda s:abs(s['received_at_unix']-stamp))
    if (sample.get('source')!='actual_robot_monitoring' or sample.get('robot_motion_enabled') is not False
            or abs(sample['received_at_unix']-stamp)>settings['max_time_skew_seconds']):
        return dict(out,reason='No time-matched actual robot pose')
    if sample['tcp_name']!=settings['tcp_name']:
        return dict(out,reason='Active TCP does not match the configured grip preset')
    base_flange=pose_transform(sample['flange_pos_mm_zyz_deg'])
    flange_tcp=multiply(inverse(base_flange),pose_transform(sample['tcp_pos_mm_zyz_deg']))
    out.update(actual_tcp_offset_flange_m=[flange_tcp[i][3] for i in range(3)],robot_state=sample['robot_state'],
               time_skew_seconds=abs(sample['received_at_unix']-stamp))
    calibrated=settings.get('calibration_confirmed') is True
    if calibrated:
        mount=rigid_matrix(settings['T_flange_color_optical'])
        source='calibrated_flange_to_color_optical'
    elif settings.get('reference_T_flange_color_optical') is not None:
        mount=rigid_matrix(settings['reference_T_flange_color_optical'])
        source='REFERENCE_HAND_EYE_NEEDS_CURRENT_MOUNT_VALIDATION'
    else:
        # Every element and the unresolved flange/tool0 relation stay explicit.
        mount=identity()
        for element in settings['nominal_mount_chain']:
            mount=multiply(mount,rpy_transform(element['xyz_m'],element['rpy_rad']))
        source='UNVERIFIED_URDF_mount_and_flange_tool0_assumption'
    xyz=point(multiply(base_flange,mount),detection['xyz_camera_m'])
    accuracy_validated=settings.get('calibration_accuracy_validated') is True
    out.update(xyz_base_m=xyz,calibration_confirmed=calibrated,
               calibration_accuracy_validated=accuracy_validated,mount_source=source)
    if not calibrated:
        return dict(out,reason='BASE preview only: current camera mount and placement accuracy still need validation')
    if not accuracy_validated:
        return dict(out,reason='Hand-eye reused with unchanged mount; current workcell point accuracy not yet checked')
    profile=settings['grasp_profile']
    required=('tcp_z_m','tip_z_m','contact_depth_from_tip_m','orientation_zyz_deg')
    if profile.get('confirmed') is not True or any(profile.get(k) is None for k in required):
        return dict(out,reason='Measured opening, contact depth and grip orientation are required')
    if profile.get('opening_width_mm') is None:
        return dict(out,reason='Tip geometry must be tied to a measured opening width')
    if (any(abs(flange_tcp[i][3]-(profile['tcp_z_m'] if i==2 else 0.))>.002 for i in range(3))
            or any(abs(flange_tcp[i][j]-float(i==j))>.02 for i in range(3) for j in range(3))):
        return dict(out,reason='Actual TCP transform differs from the measured axial grip profile')
    rotation=pose_transform([0,0,0]+finite_vector(profile['orientation_zyz_deg'],3))
    target=grip_target(xyz,rotation,tcp_z_m=profile['tcp_z_m'],tip_z_m=profile['tip_z_m'],
                       contact_depth_from_tip_m=profile['contact_depth_from_tip_m'])
    return dict(out,grip_target_base_m=target,reason='Geometry preview only; path/IK and execution checks remain mandatory')
