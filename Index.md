# KISTAR_URDF — 폴더 안내

KISTAR Hand(4지)와 KISTAR-SON(5지)의 URDF·MuJoCo MJCF 공개 배포 리포(github.com/JayLee00/KISTAR_URDF, public). 동료는 README의 "Which KISTAR Hand file should I use?" 표를 보고 파일을 고른다.

## 주요 파일
- `README.md` — 공개 안내, 세 KISTAR Hand 모델 비교표
- `robots/hands/kistar_hand/` — KISTAR Hand: 오른손(실리콘·촉각 팁), 오른손 Paxini 팁, 왼손 + 각각 Franka 브래킷판
- `robots/hands/kistar_hand/SYSID.md` — 2026-12-21 실제 손 서보·마찰 식별 결과
- `robots/hands/kistar_son/` — KISTAR-SON 5지 손
- `tools/` — URDF→MJCF 변환, 관성 수정, 서보 식별 스크립트
- `doc/` — 미리보기 GIF/PNG, 관성표, 렌더 안내

## 파일 트리
```
KISTAR_URDF/
├── README.md, LICENSE, CITATION.cff, Index.md
├── doc/                    # 미리보기·관성표 (14 files)
├── tools/                  # 파이썬 스크립트 (9 files)
└── robots/hands/
    ├── kistar_hand/        # URDF/XML 12개, SYSID.md, INERTIA.md, sysid/ (JSON 4), 01_kistar_hand_stl/ (STL)
    └── kistar_son/         # URDF 2, XML 2, 01_kistar_son_STL/ (STL)
```

## 다음 세션 참고
- 실제 손 식별은 cy 서버(`/mnt/ssd4tb/jay/projects/2_hand_ctrl`)에서 하고 번들로 가져왔다. 재현 명령은 SYSID.md 맨 아래.
- 로컬 체크아웃(01_Research/08_Github/KISTAR_URDF)에 2026-06 KISTAR-SON 관성표·색상 메모 미커밋 파일이 있다(이 배포와 무관).
