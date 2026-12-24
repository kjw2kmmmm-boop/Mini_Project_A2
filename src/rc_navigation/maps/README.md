# 팀 기본 SLAM 지도

기본 map_id: `robot2_map_v2`. 사용자 제공 원본 YAML/PGM을 바이트 단위로 보존한다.
- YAML: `robot2_map_v2.yaml` (PGM 상대경로)
- PGM: `robot2_map_v2.pgm`, 117 × 266 cells
- resolution = 0.050 m/cell; origin = [-0.486, -2.716, 0] (m, m, rad)
- mode = trinary; negate = 0; occupied_thresh = 0.65; free_thresh = 0.196
- SHA256: `robot2_map_v2.sha256`

두 파일 및 checksum은 rc_navigation package share/maps에 설치한다.
`scripts/real_robot_env.sh`의 MAP_PATH는 설치된 YAML의 절대경로를 기본값으로 제공한다.
향후 Map Server / AMCL launch는 이 경로를 명시적으로 전달한다.
기존 system.launch.py는 fake/contract용이므로 기본 지도를 자동 로드하거나 실제 주행을 시작하지 않는다.

지도 무결성 확인: `(cd src/rc_navigation/maps && sha256sum -c robot2_map_v2.sha256)`.
기준 좌표는 외부 웹캠 설정의 map_id와 일치해야 한다. 이미 사용한 지도라는 이름만으로
교정 정확도나 AMCL 정합을 승인하지 않는다. 지도 원점/축/해상도/PGM 변경 시 새 map_id,
교정 및 검증 승인이 필요하다. 회전된 aligned 버전을 섞지 않는다.
