#!/usr/bin/env bash
# Run `pytest --eo` for Claude Code and Codex, returning findings
# with exit code 2 so the agent fixes them before going on.
# Used for PostToolUse (after editing a Python or config file) and Stop.
set -u

payload=$(cat)
root="${CLAUDE_PROJECT_DIR:-$PWD}"
cd "$root" || exit 1
python="python3"

field() {
  printf '%s' "$payload" | "$python" -I -c '
import json, sys
value = json.load(sys.stdin)
for key in sys.argv[1].split("."):
    value = value.get(key, "") if isinstance(value, dict) else ""
print(value)
' "$1"
}

event=$(field hook_event_name)
if [ "$event" = "PostToolUse" ]; then
  case "$(field tool_name)" in
    *apply_patch) ;;
    *)
      case "$(field tool_input.file_path)" in
        *.py|*.pyi|*.toml|*.ini|*.cfg) ;;
        *) exit 0 ;;
      esac
      ;;
  esac
fi

if [ ! -x .venv-eo/bin/python ]; then
  echo "Install the host EO environment as described in docs/development.md" >&2
  exit 1
fi

report=$(
  MYPYPATH="$root/typings${MYPYPATH:+:$MYPYPATH}" \
    .venv-eo/bin/python -m pytest --eo -o required_plugins=pytest-eo==0.7.0 \
      -o python_files= -q --tb=short 2>&1
)
if [ $? -eq 0 ]; then
  exit 0
fi

summary=$(printf '%s\n' "$report" | tail -n 1)

if [ "$event" = "Stop" ] && [ "$(field stop_hook_active)" = "True" ]; then
  printf '{"systemMessage": %s}\n' \
    "$(printf 'pytest --eo is still red after a retry: %s' "$summary" | "$python" -I -c 'import json, sys; print(json.dumps(sys.stdin.read()))')"
  exit 0
fi

changed() {
  git diff --name-only HEAD -- '*.py'
  git ls-files --others --exclude-standard -- '*.py'
}

findings=$(grep -Ff <(changed | sed 's/$/:/') <<< "$report")
if [ -z "$findings" ]; then
  findings=$(grep -F '[flake8:' <<< "$report")
fi

{
  echo "pytest --eo failed, see docs/development.md for the full check"
  if [ -n "$findings" ]; then
    {
      grep -F '[flake8:' <<< "$findings"
      grep -Fv '[flake8:' <<< "$findings"
    } | head -n 120
    echo "$summary"
  else
    tail -n 120 <<< "$report"
  fi
} >&2
exit 2
