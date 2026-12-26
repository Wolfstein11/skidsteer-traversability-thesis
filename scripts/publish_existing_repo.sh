#!/usr/bin/env bash
# Publica el scaffold dentro del repositorio EXISTENTE de Wolfstein11.
set -euo pipefail
OWNER="Wolfstein11"
REPO="skidsteer-traversability-thesis"
FULL="$OWNER/$REPO"
SOURCE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
command -v gh >/dev/null || { echo 'Instala GitHub CLI (gh)' >&2; exit 1; }
command -v git >/dev/null || { echo 'Instala git' >&2; exit 1; }
CURRENT="$(gh api user --jq .login)"
if [[ "$CURRENT" != "$OWNER" ]]; then
  echo "Se requiere gh autenticado como $OWNER. Cuenta actual: $CURRENT" >&2
  exit 2
fi
gh repo view "$FULL" --json name --jq .name >/dev/null
WORKING="$(mktemp -d)"
trap 'rm -rf "$WORKING"' EXIT
gh repo clone "$FULL" "$WORKING/repo"
cd "$WORKING/repo"
if git ls-files | grep -v '^README\.md$' | grep -q .; then
  echo 'El repositorio ya tiene contenido adicional. Revisa manualmente para no sobrescribirlo.' >&2
  exit 3
fi
for item in .github .gitignore config docs ros2_ws scripts src tests README.md; do
  cp -a "$SOURCE/$item" .
done
git add -A
if git diff --cached --quiet; then
  echo 'No hay cambios por publicar.'
  exit 0
fi
git commit -m 'chore: add thesis research scaffold and dependency manifests'
git push origin HEAD:main
echo "Publicado: https://github.com/$FULL"
