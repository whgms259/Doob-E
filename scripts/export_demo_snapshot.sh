#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SNAPSHOT_NAME="${1:-doobe_demo_snapshot_$(date +%Y%m%d_%H%M%S)}"
SNAPSHOT_DIR="${ROOT_DIR}/backups/${SNAPSHOT_NAME}"
METABASE_VOLUME="${METABASE_VOLUME:-doobe_metabase_data}"
BACKUP_IMAGE="${BACKUP_IMAGE:-postgres:16}"
METABASE_WAS_RUNNING="false"

restart_metabase_if_needed() {
  if [[ "${METABASE_WAS_RUNNING}" == "true" ]]; then
    docker compose up -d metabase >/dev/null
  fi
}

trap restart_metabase_if_needed EXIT

mkdir -p "${SNAPSHOT_DIR}"

cd "${ROOT_DIR}"

echo "[1/4] Starting PostgreSQL if needed"
docker compose up -d postgres

echo "[2/4] Exporting PostgreSQL data"
docker compose exec -T postgres pg_dump \
  --clean \
  --if-exists \
  --no-owner \
  --no-privileges \
  -U doobe \
  doobe \
  > "${SNAPSHOT_DIR}/postgres_dump.sql"

echo "[3/4] Exporting Metabase dashboard volume"
if docker compose ps --status running --services | grep -qx "metabase"; then
  METABASE_WAS_RUNNING="true"
  docker compose stop metabase
fi

docker run --rm \
  -v "${METABASE_VOLUME}:/volume:ro" \
  -v "${SNAPSHOT_DIR}:/backup" \
  "${BACKUP_IMAGE}" \
  tar czf /backup/metabase_data.tar.gz -C /volume .

echo "[4/4] Writing restore notes"
cat > "${SNAPSHOT_DIR}/README.txt" <<'EOF'
DooB-E demo snapshot

Files:
- postgres_dump.sql: PostgreSQL telemetry/schema/data backup
- metabase_data.tar.gz: Metabase dashboard/card/account/settings backup

Restore:
  ./scripts/import_demo_snapshot.sh backups/<snapshot-directory>

Warning:
- This snapshot may contain transcripts, telemetry, Metabase user settings, and dashboard data.
- Share it only with trusted teammates.
EOF

echo "Done: ${SNAPSHOT_DIR}"
