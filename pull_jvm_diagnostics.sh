#!/bin/sh
# Copies the JVM diagnostics that a deploy with -PjvmDiagnostics records on SystemCore (the garbage
# collection logs and the flight recordings) to the jvm-diagnostics folder; refer to
# docs/performance.md.
#
# Each run of the robot program writes its flight recording when it exits; so, restart the robot
# code (e.g., from the Driver Station) before running this. The running program's recording stays
# empty until then. This deletes the finished recordings from the robot once they're copied, so they
# don't pile up there.
#
# Usage: ./pull_jvm_diagnostics.sh [user@host]
#
# Without an argument, it tries the addresses that deploy tries, in the same order, and copies from
# the first one that answers: 10.TE.AM.2 (from the team number in .wpilib/wpilib_preferences.json),
# 172.27.0.1 (172.26.0.1 on Windows), 172.30.0.1, and robot.local. Deploy also asks the Driver
# Station for the robot's address; this script doesn't. Like deploy, it logs in as systemcore, whose
# password is systemcore.

if [ -n "$1" ]; then
  CANDIDATES="$1"
else
  TEAM=$(sed -n 's/.*"teamNumber": *\([0-9][0-9]*\).*/\1/p' \
    "$(dirname "$0")/.wpilib/wpilib_preferences.json" 2>/dev/null)
  case "$(uname -s)" in
    MINGW* | MSYS* | CYGWIN*) SECOND_ADDRESS=172.26.0.1 ;;
    *) SECOND_ADDRESS=172.27.0.1 ;;
  esac
  CANDIDATES="systemcore@$SECOND_ADDRESS systemcore@172.30.0.1 systemcore@robot.local"
  if [ -n "$TEAM" ]; then
    CANDIDATES="systemcore@10.$((TEAM / 100)).$((TEAM % 100)).2 $CANDIDATES"
  fi
fi

ROBOT=""
for CANDIDATE in $CANDIDATES; do
  # Without a password, this ssh fails whether or not the robot answers. It reports "connect to
  # host" or "Could not resolve hostname" only when nothing answered at that address.
  if ! ssh -o BatchMode=yes -o ConnectTimeout=3 "$CANDIDATE" true 2>&1 |
    grep -qE '^ssh: (connect to host|Could not resolve hostname)'; then
    ROBOT="$CANDIDATE"
    break
  fi
  echo "No answer from ${CANDIDATE#*@}"
done

if [ -z "$ROBOT" ]; then
  echo "Couldn't reach the robot. Pass its address, e.g., ./pull_jvm_diagnostics.sh systemcore@10.30.61.2" >&2
  exit 1
fi

echo "Copying from ${ROBOT#*@}; if asked, the password is systemcore."
mkdir -p jvm-diagnostics
# one copy for both kinds of file, so that the password is asked for once
scp "$ROBOT:/home/systemcore/jvm-*" jvm-diagnostics/ || exit 1

# keep the finished recordings, and delete them from the robot; the running program's is empty
FINISHED=""
for FILE in jvm-diagnostics/jvm-recording-*.jfr; do
  [ -f "$FILE" ] || continue
  if [ -s "$FILE" ]; then
    FINISHED="$FINISHED /home/systemcore/${FILE#jvm-diagnostics/}"
  else
    rm "$FILE"
  fi
done
if [ -n "$FINISHED" ]; then
  echo "Deleting the copied recordings from the robot"
  ssh "$ROBOT" "rm -f$FINISHED"
fi
ls -l jvm-diagnostics
