"""[미완성 초안] 저장된 RGB-D로 차 키 이동 계획 후보만 계산한다.

실제 로봇·그리퍼 실행 연결이 없고 트레이 영역 선택 오류가 확인되었다.
팀원에게 실물 파지 완성본으로 전달하거나 장비 실행 지시서로 사용하지 않는다.

No robot client. The physical table reference is from the current project's
measurement sheet: installation/table same height, tray top BASE Z=10mm.
The lowest commanded closed-tip/TCP Z is 20mm. This may miss a low object;
neither the planner nor executor retries lower when grip is absent.
"""
import json
import math
from pathlib import Path
import secrets
import time

import cv2
import numpy as np
from geometry_preview import multiply,pose_transform


def plan(packet,settings):
    report=json.loads(str(packet['report_json']));pose=json.loads(str(packet['pose_json']))
    intr=json.loads(str(packet['intrinsics_json']))
    assert pose and pose['tcp_name']=='grip' and pose['robot_state'] in (1,3)
    assert report['camera_timestamp_domain']=='timestamp_domain.global_time'
    stamp=report['camera_frame_timestamp_ms']/1000
    assert abs(pose['received_at_unix']-stamp)<=.25
    assert time.time()-stamp<5 and not report['ambiguous'] and len(report['detections'])==1
    d=report['detections'][0]
    assert d['label']=='car_key' and d['confidence']>.9 and d['depth_valid']
    assert settings['calibration_confirmed'] and not any(intr['coeffs'])
    depth=packet['depth_m'];image=packet['color_bgr']
    mask=np.zeros(depth.shape,np.uint8);cv2.fillPoly(mask,[np.array(d['mask_polygon_px'],np.int32)],1)
    transform=np.array(multiply(pose_transform(pose['flange_pos_mm_zyz_deg']),settings['T_flange_color_optical']))
    def project(region,stride=1):
        v,u=np.nonzero((region>0)&np.isfinite(depth)&(depth>.1)&(depth<1))
        v,u=v[::stride],u[::stride];z=depth[v,u]
        camera=np.array([(u-intr['ppx'])*z/intr['fx'],(v-intr['ppy'])*z/intr['fy'],z])
        return (transform[:3,:3]@camera+transform[:3,3,None]).T,u,v
    ring=cv2.dilate(mask,np.ones((101,101),np.uint8))-cv2.dilate(mask,np.ones((21,21),np.uint8))
    background,_,_=project(ring,4);assert len(background)>500
    keep=np.ones(len(background),bool)
    for _ in range(5):
        plane=np.linalg.lstsq(np.column_stack([background[keep,:2],np.ones(keep.sum())]),background[keep,2],rcond=None)[0]
        error=background[:,2]-np.column_stack([background[:,:2],np.ones(len(background))])@plane
        keep=np.abs(error)<.0025
        assert keep.sum()>len(background)*.6
    assert np.linalg.norm(plane[:2])<math.tan(math.radians(5))
    objects,_,_=project(cv2.erode(mask,np.ones((3,3),np.uint8)))
    heights=objects[:,2]-(objects[:,:2]@plane[:2]+plane[2])
    objects=objects[(heights>.008)&(heights<.03)];assert len(objects)>100
    center=objects[:,:2].mean(axis=0)
    _,vectors=np.linalg.eigh(np.cov(objects[:,:2].T))
    axes=vectors[:,::-1];coordinates=(objects[:,:2]-center)@axes
    edges=np.quantile(coordinates,[.02,.98],axis=0);length,width=edges[1]-edges[0]
    center+=((edges[0]+edges[1])/2)@axes.T
    assert .060<length<.105 and .028<width<.055,(length,width)
    tray_z=float(center@plane[:2]+plane[2])
    assert abs(tray_z-.010)<.008,'Tray does not match the measured 10mm BASE reference'
    # Select from the observed white tray, filling the key hole only to recover
    # its outer contour. Distance from edges includes the complete object radius.
    hsv=cv2.cvtColor(image,cv2.COLOR_BGR2HSV)
    white=cv2.inRange(hsv,np.array([0,0,95]),np.array([180,55,255]))
    white=cv2.morphologyEx(white,cv2.MORPH_CLOSE,np.ones((9,9),np.uint8))
    contours,_=cv2.findContours(white,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
    board=np.zeros(depth.shape,np.uint8)
    contour=max(contours,key=cv2.contourArea);assert cv2.contourArea(contour)>50000
    cv2.drawContours(board,[contour],-1,1,-1)
    # Zero padding makes the camera boundary an excluded edge too.
    distances=cv2.distanceTransform(np.pad(board,1),cv2.DIST_L2,5)[1:-1,1:-1]
    margin=math.hypot(length,width)/2+.012
    candidates=(distances*depth/intr['fx']>margin)&(mask==0)
    free,u,v=project(candidates.astype(np.uint8),3)
    onplane=np.abs(free[:,2]-(free[:,:2]@plane[:2]+plane[2]))<.0025
    interior=onplane&(np.linalg.norm(free[:,:2]-center,axis=1)>.05)
    indices=np.flatnonzero(interior)
    assert len(indices)>20,dict(reason='No observed free tray position with full-item edge margin',
        white_area=cv2.contourArea(contour),max_edge_distance_px=float(distances.max()),
        margin_mm=margin*1000,candidates=len(free),onplane=int(onplane.sum()),eligible=len(indices),
        max_displacement_mm=float(np.linalg.norm(free[:,:2]-center,axis=1).max()*1000) if len(free) else 0)
    i=int(indices[secrets.randbelow(len(indices))]);place=free[i,:2]
    initial=pose['tcp_pos_mm_zyz_deg'];assert 150<initial[2]<250
    rotation=np.array(pose_transform(initial))
    current_axis=math.degrees(math.atan2(rotation[1,0],rotation[0,0]))
    short_axis=math.degrees(math.atan2(axes[1,1],axes[0,1]))
    yaw_delta=math.remainder(short_axis-current_axis,180.)
    assert abs(yaw_delta)<=50,'Alignment requires more than the reviewed 50 degree turn'
    aligned=initial[3:].copy();aligned[2]-=yaw_delta
    def target(xy,z):return [float(xy[0]*1000),float(xy[1]*1000),z]+aligned
    high=initial[2]
    return dict(schema_version=1,created_at_unix=time.time(),expected_start=initial,
        camera_stamp=stamp,coordinate_source='existing_hand_eye_same_mount_and_actual_flange',
        tray_reference_base_z_mm=10.,observed_tray_z_mm=tray_z*1000,
        plane_residual_95_mm=float(np.quantile(np.abs(error[keep]),.95)*1000),
        measured_length_mm=float(length*1000),measured_width_mm=float(width*1000),
        chosen_place_pixel=[int(u[i]),int(v[i])],edge_margin_m=margin,
        grasp_base_xy_m=center.tolist(),place_base_xy_m=place.tolist(),
        grip_force_n=10.,close_width_mm=15.,open_width_mm=80.,
        min_tcp_z_mm=20.,lowest_closed_tip_clearance_above_reference_mm=10.,
        hand_eye_absolute_point_accuracy_validated=False,may_miss_at_conservative_height=True,
        steps=[dict(name='align_above_key',pose=target(center,high),speed=30.),
               dict(name='approach_key',pose=target(center,70.),speed=20.),
               dict(name='single_grasp_attempt',pose=target(center,20.),speed=5.,grip=True),
               dict(name='test_lift',pose=target(center,60.),speed=10.,holding=True),
               dict(name='lift_to_transfer',pose=target(center,high),speed=30.,holding=True),
               dict(name='transfer_inside_tray',pose=target(place,high),speed=30.,holding=True),
               dict(name='approach_place',pose=target(place,70.),speed=20.,holding=True),
               dict(name='place',pose=target(place,20.),speed=5.,holding=True,release=True),
               dict(name='retract',pose=target(place,high),speed=30.),
               dict(name='return_observation_pose',pose=initial,speed=30.)])


if __name__=='__main__':
    root=Path(__file__).parent
    result=plan(np.load(root/'output/window/latest_rgbd.npz'),json.loads((root/'camera_robot_geometry.json').read_text()))
    out=root/'../terminal_runtime/output/single_key_trial_plan.json'
    out.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(result,ensure_ascii=False,indent=2))
