# Sourced by ./hands and ./g1_git: sets ssh options and $host, the first reachable address in the hosts file.
here="$(cd "$(dirname "$0")" && pwd)"
opts=(-o BatchMode=yes -o ConnectTimeout=3 -o ServerAliveInterval=2 -o ServerAliveCountMax=3)
host="${G1_HOST:-}"
if [ -z "$host" ]; then
  while read -r h _; do
    case "$h" in ""|\#*) continue ;; esac
    if ssh "${opts[@]}" "unitree@$h" true </dev/null 2>/dev/null; then host="$h"; break; fi
  done < "$here/hosts"
fi
if [ -z "$host" ]; then
  echo "Cannot reach the G1 (tried every address in hosts). The hands stay as they are." >&2
  echo "The Mac must be on the same network as the G1; its address is now $(ipconfig getifaddr en0 2>/dev/null || echo unknown)." >&2
  exit 1
fi
