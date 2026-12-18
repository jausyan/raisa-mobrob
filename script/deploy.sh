#!/bin/bash
# PC: copy this workspace (src, script, zenoh configs) to the robot as ~/raisa-mobrob and build it there.
#   script/deploy.sh                 (asks for the SSH password; or: SSHPASS=... sshpass -e script/deploy.sh)
ROBOT=${ROBOT:-raisa@192.168.200.52}; DEST=${DEST:-raisa-mobrob}
cd "$(dirname "$0")/.." || exit 1
SSH="ssh"; [ -n "$SSHPASS" ] && SSH="sshpass -e ssh"
tar czf - src script zenoh README.md | $SSH "$ROBOT" "mkdir -p ~/$DEST && tar xzf - -C ~/$DEST && chmod +x ~/$DEST/script/*.sh && ~/$DEST/script/build.sh"
