# 공개 병원 자산

소형 대기실·복도·약국의 배치는 프로젝트에서 작성하고, 외형은 아래 공개 모델을 재사용합니다.

| 자산 | 고정 버전 | 제작자·라이선스 | 적용 |
| --- | --- | --- | --- |
| [MaleVisitorOnPhone](https://app.gazebosim.org/OpenRobotics/fuel/models/MaleVisitorOnPhone) | Fuel 2 | OpenRobotics, CC BY 4.0 | 정지 환자 3명, 상하의 재질 변형 |
| [Chair](https://app.gazebosim.org/OpenRobotics/fuel/models/Chair) | Fuel 3 | OpenRobotics, CC BY 4.0 | 대기 의자 3개 |
| [AWS Hospital World](https://github.com/aws-robotics/aws-robomaker-hospital-world/tree/39969a9d250135835cf13b480865647d1a87b6f4) nursesstation / hospitalsign | `39969a9d250135835cf13b480865647d1a87b6f4` | Amazon, 원본 LICENSE·NOTICE 보존 | 약국 카운터·병원 표지 |

Fuel 자산은 [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)입니다. 원본 제작자·출처·라이선스·수정 사항은 각 준비 모델의 `ATTRIBUTION.txt`, `SOURCE.json`에도 기록합니다. AWS 코드 고지를 Fuel 자산에 적용하지 않습니다.

## 준비

저장소 루트에서 실행합니다. Python 3.12(서버)와 `curl`이 필요하며 Python 패키지는 추가 설치하지 않습니다.

```bash
python3 ros2_ws/src/hospital_sim/scripts/prepare_assets.py
# 다운로드 캐시가 이미 있으면 네트워크 없이 재현
python3 ros2_ws/src/hospital_sim/scripts/prepare_assets.py --offline
```

`config/public_assets.json`에 HTTPS 원본 URL·고정 버전·SHA-256을 기록했습니다. `assets/cache/`와 `hospital_sim/models/public_assets/`는 Git에서 제외하며 빌드 전에 준비합니다. 실행 중에는 다운로드하지 않습니다. 원본 설치 스크립트는 실행하지 않습니다. 출력 폴더는 준비 도구가 관리하는 생성물 전용입니다.

## 수정 내용과 한계

- AWS Collada 원본 메시·텍스처·고지는 그대로 보존합니다. 배치에서 균일 배율 0.3을 적용하고 카운터 충돌은 메시 경계를 포함하는 상자로 단순화했습니다. Collada의 cm 단위와 scene 변환을 확인했지만 Gazebo에서의 최종 경계는 서버 검증이 필요합니다.
- 사람은 원본 정적 OBJ와 충돌 메시를 사용합니다. 원본을 복제한 세 변형에 상의/하의 색을 적용합니다. 고정 버전 메시의 높이 구간에 완전히 들어가는 face만 재질을 바꾸는 근사이며, 의미 기반 의복 분할이 아닙니다. 머리·전화기 등은 원본 재질을 유지하고 손 등 경계 부위의 실제 외형은 서버 영상으로 확인해야 합니다.
- 기본 조합은 파랑/검정, 빨강/검정, 파랑/밝은 하의입니다. 상하의 색과 사전학습 person 검출 성공은 서로 다른 검증 항목입니다.
- QR 판은 기존 생성 PNG를 OBJ/MTL diffuse 텍스처로 연결해 Ogre1에서 PBR 재질에 의존하지 않게 했습니다. 실제 카메라의 QR 방향/디코딩은 미검증입니다.
- 로봇은 기존 `delivery_bot`을 유지합니다. TurtleBot3 전환과 움직이는 Actor는 이번 변경에 포함하지 않았습니다.
