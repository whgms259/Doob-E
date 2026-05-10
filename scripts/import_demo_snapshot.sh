#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SNAPSHOT_DIR="${1:-}"
METABASE_VOLUME="${METABASE_VOLUME:-doobe_metabase_data}"
BACKUP_IMAGE="${BACKUP_IMAGE:-postgres:16}"

if [[ -z "${SNAPSHOT_DIR}" ]]; then
  echo "Usage: $0 backups/<snapshot-directory>"
  exit 1
fi

if [[ ! -d "${SNAPSHOT_DIR}" ]]; then
  echo "Snapshot directory not found: ${SNAPSHOT_DIR}"
  exit 1
fi

if [[ ! -f "${SNAPSHOT_DIR}/postgres_dump.sql" ]]; then
  echo "Missing PostgreSQL dump: ${SNAPSHOT_DIR}/postgres_dump.sql"
  exit 1
fi

if [[ ! -f "${SNAPSHOT_DIR}/metabase_data.tar.gz" ]]; then
  echo "Missing Metabase backup: ${SNAPSHOT_DIR}/metabase_data.tar.gz"
  exit 1
fi

cd "${ROOT_DIR}"

echo "[1/4] Starting PostgreSQL"
docker compose up -d postgres

echo "[2/4] Restoring PostgreSQL data"
docker compose exec -T postgres psql -U doobe -d doobe < "${SNAPSHOT_DIR}/postgres_dump.sql"

echo "[3/4] Restoring Metabase dashboard volume"
docker compose stop metabase || true

docker run --rm \
  -v "${METABASE_VOLUME}:/volume" \
  -v "$(cd "${SNAPSHOT_DIR}" && pwd):/backup:ro" \
  "${BACKUP_IMAGE}" \
  sh -c 'rm -rf /volume/* /volume/.[!.]* /volume/..?* 2>/dev/null || true; tar xzf /backup/metabase_data.tar.gz -C /volume'

echo "[4/4] Starting Metabase"
docker compose up -d metabase

echo "Done. Open Metabase: http://127.0.0.1:3001"
