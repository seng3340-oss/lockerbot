"""기존 RG2 TCP 형상을 카메라에 투영한다. 파지/경로 간섭 검사를 실행하지 않는다."""
from functools import lru_cache
import cv2
import numpy as np
from .geometry import rigid, project


def _image_polygon(points, intrinsics):
    """float64 볼록껍질/영상 경계 절단. 근접 링크의 큰 투영값을 int32로 넘기지 않는다."""
    points=sorted(set(map(tuple,points)))
    def cross(a,b,c):
        return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
    def half(sequence):
        result=[]
        for point in sequence:
            while len(result)>=2 and cross(result[-2],result[-1],point)<=0:
                result.pop()
            result.append(point)
        return result
    polygon=half(points)[:-1]+half(reversed(points))[:-1]
    for axis,bound,sign in ((0,0.,1),(0,intrinsics.width-1.,-1),
                            (1,0.,1),(1,intrinsics.height-1.,-1)):
        clipped=[]
        for a,b in zip(polygon,polygon[1:]+polygon[:1]):
            a,b=np.asarray(a),np.asarray(b)
            inside_a=(a[axis]-bound)*sign>=0
            inside_b=(b[axis]-bound)*sign>=0
            if inside_a:
                clipped.append(a)
            if inside_a != inside_b:
                clipped.append(a+(b-a)*(bound-a[axis])/(b[axis]-a[axis]))
        polygon=clipped
    return np.rint(polygon).astype(np.int32)


class GripperProjection:
    """보수적인 링크 상자의 예상 영상 가림. 장착 검증 상태와 예측을 구분한다.

    boxes_tcp: 닫힌 손끝 TCP 기준 mm 꼭짓점(8×3) 목록.
    flange_tcp / calibration: 각각 T_flange_TCP, T_flange_camera. 회전/이동 모두 사용.
    카메라와 그리퍼가 함께 움직이므로 영상 마스크는 고정이며, 관심 물품의 픽셀이 변한다.
    """
    def __init__(self, boxes_tcp, calibration, flange_tcp, *, source, verified=False, margin_px=2,
                 depth_margin_mm=0.):
        if (not source or not isinstance(margin_px,int) or isinstance(margin_px,bool) or margin_px < 0
                or not isinstance(verified,bool) or not np.isfinite(depth_margin_mm) or depth_margin_mm < 0):
            raise ValueError("그리퍼 형상 출처와 음수가 아닌 픽셀 여유가 필요합니다.")
        transform = np.linalg.inv(rigid(calibration)) @ rigid(flange_tcp)
        self.boxes_camera = []
        for corners in boxes_tcp:
            corners = np.asarray(corners,float)
            if corners.shape != (8,3) or not np.isfinite(corners).all():
                raise ValueError("TCP mm 기준 링크 상자 꼭짓점 8개가 필요합니다.")
            self.boxes_camera.append(corners@transform[:3,:3].T+transform[:3,3])
        if not self.boxes_camera:
            raise ValueError("그리퍼 형상이 없습니다.")
        self.source, self.verified, self.margin_px = source, verified, margin_px
        self.depth_margin_mm=float(depth_margin_mm)

    @classmethod
    def from_existing_rg2(cls, calibration, flange_tcp, opening_mm, *, verified=False, margin_px=2,
                          depth_margin_mm=0.):
        from lab_tray_grasp import RG2Geometry
        if not np.isfinite(opening_mm) or not 0 <= opening_mm <= 110:
            raise ValueError("관측 중 실제 RG2 개방 폭 0~110 mm가 필요합니다.")
        model = RG2Geometry()
        return cls([part[5] for part in model.envelopes(float(opening_mm))],calibration,flange_tcp,
                   source=f"existing RG2 collision envelopes:{model.model_signature.hex()}; opening_mm={opening_mm:g}",
                   verified=verified,margin_px=margin_px,depth_margin_mm=depth_margin_mm)

    @lru_cache(maxsize=8)
    def regions(self, intrinsics):
        """링크별 예상 영상 영역과 카메라 Z의 최댓값(mm). 후보 평가와 실측 제외를 분리한다."""
        regions=[]
        for corners in self.boxes_camera:
            mask = np.zeros((intrinsics.height,intrinsics.width),np.uint8)
            near=.001  # 투영 분모용 계산 경계(mm). 실제 이동 거리/안전 여유가 아니다.
            if np.all(corners[:,2] < near):
                continue
            front=list(corners[corners[:,2]>=near])
            for i,a in enumerate(corners):
                for b in corners[i+1:]:
                    if (a[2]<near) != (b[2]<near):
                        front.append(a+(b-a)*(near-a[2])/(b[2]-a[2]))
            front=np.asarray(front)
            xy = front[:,:2]/front[:,2,None]
            uv = xy*[intrinsics.fx,intrinsics.fy]+[intrinsics.cx,intrinsics.cy]
            hull = _image_polygon(uv,intrinsics)
            if len(hull)>=3:
                cv2.fillConvexPoly(mask,hull,1)
            if self.margin_px:
                size=2*self.margin_px+1
                mask=cv2.dilate(mask,np.ones((size,size),np.uint8))
            result=mask.astype(bool);result.flags.writeable=False
            regions.append((result,float(corners[:,2].max())+self.depth_margin_mm))
        return tuple(regions)

    @lru_cache(maxsize=8)
    def mask(self, intrinsics):
        """다음 시점의 보수적인 예상 가림. 이 2D 마스크를 실측 깊이에 무조건 적용하지 않는다."""
        result=np.zeros((intrinsics.height,intrinsics.width),bool)
        for region,_ in self.regions(intrinsics):
            result |= region
        result.flags.writeable=False
        return result

    def measured_mask(self,depth_mm,intrinsics):
        """실제 깊이가 링크 뒤로 측정되면 물품을 보존한다. 무효 깊이 뒤는 unknown이다."""
        depth=np.asarray(depth_mm)
        if depth.shape!=(intrinsics.height,intrinsics.width):
            raise ValueError("그리퍼 투영과 정렬 깊이 크기가 다릅니다.")
        mask=np.zeros(depth.shape,bool)
        for region,far in self.regions(intrinsics):
            mask |= region & (~np.isfinite(depth)|(depth<=far))
        return mask


def occlusion_fractions(camera_pose, intrinsics, mask, grid, interests):
    """관측된 물품별 최악 가림과 운영 영역 가림. 미관측 뒷면을 생성하지 않는다."""
    def fraction(points):
        uv,_,visible=project(points,camera_pose,intrinsics)
        if not visible.any():
            return 1.  # 화면 밖 관심 물품을 가림 0으로 보상하지 않는다.
        blocked=mask[uv[visible,1],uv[visible,0]]
        return float((blocked.sum()+(~visible).sum())/len(visible))
    return max((fraction(points) for points in interests),default=0.),fraction(grid)
