# patient_perception

의복 외형 특징으로 배송 대상 환자를 다시 찾는 인지 패키지. ROS에 의존하지 않는 `core/`(특징·매칭·YOLO 전후처리)와 이를 감싸는 `appearance_node`(등록·재매칭·RGB-D 위치 서비스)가 있다. **노드는 서버에서 아직 실행하지 않았다.**

## core 구성

| 파일 | 역할 |
| --- | --- |
| `core/config.py` | `FeatureConfig`(특징 추출 파라미터, 지문 기반 `version`), `MatchConfig`(판정 임계값), YAML 로더 |
| `core/appearance.py` | 사람 박스 → 상·하의 ROI → HSV 특징, `Appearance` JSON 저장/로드 (`schema_version` 1) |
| `core/matching.py` | 유사도 계산, 후보 순위, MATCH/HOLD 판정 |
| `core/detector.py` | letterbox·좌표 복원, YOLO ONNX 출력 해석(NMS/end-to-end), OpenCV DNN 탐지기 |
| `appearance_node.py` | `/perception/register_appearance`, `/perception/find_target` 서비스, `/perception/debug_image` |
| `config/appearance_features.yaml` | 개발용 초기값. 시험 장면으로 튜닝하지 않는다 |

## 특징과 점수 정의

- 부위별 벡터: 유채색 픽셀(S≥50, V≥40)의 hue×saturation 히스토그램 + 무채색 픽셀의 밝기 히스토그램. 픽셀 비율로 가중해 합이 1.
- 빨강 wrap-around: hue를 반 bin만큼 회전해 0/180 양 끝의 빨강을 한 bin에 모은다.
- 부위 점수 = `1 − Bhattacharyya distance` (0~1, 1이 동일). 종합 점수는 **두 관측 모두 유효한 부위만** 가중 평균하고 가중치를 재정규화한다. 신원 확률이 아니다.
- 판정: 최고 점수 ≥ `min_score` 이고 (1위 − 2위) ≥ `min_margin` 일 때만 MATCH. 그 외에는 HOLD(추가 관찰). 비교 불가 후보가 있으면 기본값으로 HOLD.
- `FeatureConfig.version`이 다르면 비교하지 않고 `FeatureVersionMismatch`를 발생시킨다. 판정 임계값 변경은 version에 영향을 주지 않는다.
- `Candidate.observation_id`는 프레임·추적 단위 핸들이며 환자 ID나 시뮬레이터 정답 ID가 아니다.

## 사용 예

```python
import cv2
from patient_perception.core import Candidate, extract_appearance, load_config, match_candidates, save_appearance

fcfg, mcfg = load_config("config/appearance_features.yaml")
ref = extract_appearance(cv2.imread("reg.png"), (x1, y1, x2, y2), fcfg)  # 원본 영상 좌표 bbox
save_appearance(ref, "../../../data/reference/<delivery_id>/appearance.json")   # Git 제외 경로
result = match_candidates(ref, [Candidate("det-3", extract_appearance(frame, box, fcfg))], mcfg)
```

## 검증

```bash
cd ros2_ws/src/patient_perception
python3 -m unittest discover -s test -v
```

테스트는 **합성 색상 영상**만 사용한다. 통과는 추출·저장·판정 로직의 단위 검증이며 실제 Gazebo 인물 재탐색 성능을 뜻하지 않는다. 결과 기록은 `docs/08-implementation-log.md`.
