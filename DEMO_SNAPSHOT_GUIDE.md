# Demo Snapshot Guide

이 문서는 팀원이 내 PostgreSQL 데이터와 Metabase 대시보드를 같은 상태로 보는 방법입니다.

## 핵심 개념

GitHub 브랜치는 **레시피**입니다.

- `docker-compose.yml`: 어떤 Docker 상자를 켤지
- `db/init/*.sql`: 어떤 DB 표와 view를 만들지
- Python 코드: 어떤 ROS2 데이터를 저장할지

Docker volume은 **완성된 음식**입니다.

- `doobe_pgdata`: PostgreSQL 실제 데이터
- `doobe_metabase_data`: Metabase 카드, 질문, 대시보드, 계정 설정

팀원이 화면까지 똑같이 보려면 Git 브랜치만으로는 부족하고, snapshot 백업이 필요합니다.

## 내 PC에서 snapshot 만들기

```bash
./scripts/export_demo_snapshot.sh
```

결과 예시:

```text
backups/doobe_demo_snapshot_20260510_153000/
├── postgres_dump.sql
├── metabase_data.tar.gz
└── README.txt
```

이 폴더를 팀원에게 전달합니다.

## 팀원 PC에서 복원하기

팀원은 먼저 같은 브랜치를 받은 뒤 실행합니다.

```bash
git checkout <branch-name>
docker compose up -d postgres
./scripts/import_demo_snapshot.sh backups/doobe_demo_snapshot_20260510_153000
```

그 다음 접속합니다.

```text
http://127.0.0.1:3001
```

## 주의 사항

- snapshot은 Git에 올리지 않습니다.
- `backups/` 폴더는 `.gitignore`에 들어 있습니다.
- snapshot 안에는 명령 기록, 감지 기록, Metabase 계정 설정이 들어갈 수 있습니다.
- 믿을 수 있는 팀원에게만 공유합니다.
