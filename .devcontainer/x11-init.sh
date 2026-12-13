#!/bin/sh
# Roda no HOST (initializeCommand do devcontainer.json) toda vez que o VS Code abre o container.
# Grava em <projeto>/.x11/ o DISPLAY atual do host e um cookie X11 que vale para qualquer hostname.
# O ~/.bashrc do contêiner lê esses arquivos, então GUI (rviz, gazebo...) segue o display certo
# mesmo que ele mude entre logins (:0, :1, ...), sem recriar o container.
# Uso fora do VS Code: rode `sh .devcontainer/x11-init.sh` no host antes de `docker exec`.
# Não é usado no Windows/WSLg (lá o DISPLAY é fixo e o initializeCommand roda no Windows).

dir="$(cd "$(dirname "$0")/.." && pwd)/.x11"
mkdir -p "$dir"
chmod 700 "$dir"

if [ -z "${DISPLAY:-}" ]; then
  echo "x11-init: DISPLAY não definido no host; GUI no container não vai funcionar." >&2
  exit 0
fi
printf '%s\n' "$DISPLAY" > "$dir/display"

if ! command -v xauth >/dev/null 2>&1; then
  echo "x11-init: 'xauth' não encontrado no host (sudo apt install xauth)." >&2
  exit 0
fi

# Família 'ffff' (FamilyWild): o cookie vale independente do hostname do container.
tmp="$dir/xauth.tmp"
rm -f "$tmp"
touch "$tmp"
chmod 600 "$tmp"
xauth nlist "$DISPLAY" | sed -e 's/^..../ffff/' | xauth -f "$tmp" nmerge - 2>/dev/null
mv -f "$tmp" "$dir/xauth"
exit 0
