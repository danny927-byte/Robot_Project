# 재매칭한 대상의 위치 관측. valid=false면 position을 사용하지 않는다(가짜 원점 좌표 없음).
# header.stamp = 원본 RGB 영상 시각, header.frame_id = position의 좌표계(보통 map).
std_msgs/Header header
bool valid
string reason                  # ok 또는 무효 이유 (too_few_samples, tf_unavailable, stale ...)
geometry_msgs/Point position   # [m], header.frame_id 기준
float32 depth_m                # 카메라 광축 방향 거리 [m]
uint32 depth_samples           # 유효 depth 픽셀 수
float32 match_score            # 1 - Bhattacharyya, 0~1. 신원 확률이 아님
float32 match_margin           # 1위 - 2위 (후보 1명이면 NaN)
string observation_id          # 프레임 단위 검출 핸들. 환자 ID나 시뮬레이터 정답 ID가 아님
