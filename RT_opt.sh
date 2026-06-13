#!/bin/bash

set -euo pipefail

echo "Applying real-time tuning..."

if [ "${EUID}" -ne 0 ]; then
  echo "Run this script with sudo."
  exit 1
fi

TARGET_USER="${SUDO_USER:-${PKEXEC_UID:-}}"
if [ -n "${TARGET_USER}" ] && [[ "${TARGET_USER}" =~ ^[0-9]+$ ]]; then
  TARGET_USER="$(getent passwd "${TARGET_USER}" | cut -d: -f1)"
fi
if [ -z "${TARGET_USER}" ]; then
  TARGET_USER="$(logname 2>/dev/null || true)"
fi
if [ -z "${TARGET_USER}" ] || ! id "${TARGET_USER}" >/dev/null 2>&1; then
  echo "Could not determine the non-root login user. Re-run with sudo from that user session."
  exit 1
fi

CPU_COUNT="$(nproc)"
if [ "${CPU_COUNT}" -le 1 ]; then
  RT_CPUS=""
else
  RT_CPUS="1-$((CPU_COUNT - 1))"
fi

append_param() {
  local existing="$1"
  local param="$2"
  if [[ " ${existing} " == *" ${param} "* ]]; then
    printf '%s' "${existing}"
  elif [ -z "${existing}" ]; then
    printf '%s' "${param}"
  else
    printf '%s %s' "${existing}" "${param}"
  fi
}

write_file() {
  local path="$1"
  shift
  install -d -m 0755 "$(dirname "${path}")"
  cat > "${path}" <<EOF
$*
EOF
}

LIMITS_FILE="/etc/security/limits.d/99-realtime-${TARGET_USER}.conf"
write_file "${LIMITS_FILE}" "# Managed by RT_opt.sh
${TARGET_USER} soft rtprio 95
${TARGET_USER} hard rtprio 95
${TARGET_USER} soft memlock unlimited
${TARGET_USER} hard memlock unlimited
${TARGET_USER} soft nice -20
${TARGET_USER} hard nice -20"
echo "Configured PAM limits for ${TARGET_USER}: ${LIMITS_FILE}"

USER_OVERRIDE="/etc/systemd/system/user@.service.d/override.conf"
write_file "${USER_OVERRIDE}" "[Service]
LimitRTPRIO=95
LimitMEMLOCK=infinity
LimitNICE=-20"
echo "Configured systemd user limits: ${USER_OVERRIDE}"

SYSCTL_FILE="/etc/sysctl.d/99-realtime.conf"
write_file "${SYSCTL_FILE}" "# Managed by RT_opt.sh
kernel.sched_rt_runtime_us = -1
kernel.timer_migration = 0
kernel.sched_autogroup_enabled = 0"
echo "Configured sysctl tuning: ${SYSCTL_FILE}"

GRUB_FILE="/etc/default/grub"
if [ ! -f "${GRUB_FILE}" ]; then
  echo "Missing ${GRUB_FILE}"
  exit 1
fi

GRUB_DEFAULT_LINE="$(grep '^GRUB_CMDLINE_LINUX_DEFAULT=' "${GRUB_FILE}" || true)"
GRUB_LINUX_LINE="$(grep '^GRUB_CMDLINE_LINUX=' "${GRUB_FILE}" || true)"
CURRENT_DEFAULT="${GRUB_DEFAULT_LINE#GRUB_CMDLINE_LINUX_DEFAULT=\"}"
CURRENT_DEFAULT="${CURRENT_DEFAULT%\"}"
CURRENT_LINUX="${GRUB_LINUX_LINE#GRUB_CMDLINE_LINUX=\"}"
CURRENT_LINUX="${CURRENT_LINUX%\"}"

NEW_DEFAULT="${CURRENT_DEFAULT}"
NEW_LINUX="${CURRENT_LINUX}"

NEW_DEFAULT="$(append_param "${NEW_DEFAULT}" "transparent_hugepage=never")"
if [ -n "${RT_CPUS}" ]; then
  NEW_LINUX="$(append_param "${NEW_LINUX}" "nohz_full=${RT_CPUS}")"
  NEW_LINUX="$(append_param "${NEW_LINUX}" "isolcpus=domain,managed_irq,${RT_CPUS}")"
  NEW_LINUX="$(append_param "${NEW_LINUX}" "rcu_nocbs=${RT_CPUS}")"
fi
NEW_LINUX="$(append_param "${NEW_LINUX}" "irqaffinity=0")"

python3 - "$GRUB_FILE" "$NEW_DEFAULT" "$NEW_LINUX" <<'PY'
import pathlib
import re
import sys

path = pathlib.Path(sys.argv[1])
new_default = sys.argv[2]
new_linux = sys.argv[3]
text = path.read_text()
text = re.sub(r'^GRUB_CMDLINE_LINUX_DEFAULT=".*"$',
              f'GRUB_CMDLINE_LINUX_DEFAULT="{new_default}"',
              text, flags=re.M)
text = re.sub(r'^GRUB_CMDLINE_LINUX=".*"$',
              f'GRUB_CMDLINE_LINUX="{new_linux}"',
              text, flags=re.M)
path.write_text(text)
PY
echo "Updated ${GRUB_FILE}"

systemctl disable irqbalance >/dev/null 2>&1 || true
systemctl stop irqbalance >/dev/null 2>&1 || true

if [ -w /proc/irq/default_smp_affinity ]; then
  echo 1 > /proc/irq/default_smp_affinity || true
fi

if [ -w /sys/kernel/mm/transparent_hugepage/enabled ]; then
  echo never > /sys/kernel/mm/transparent_hugepage/enabled || true
fi
if [ -w /sys/kernel/mm/transparent_hugepage/defrag ]; then
  echo never > /sys/kernel/mm/transparent_hugepage/defrag || true
fi

for governor in /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor; do
  [ -w "${governor}" ] || continue
  echo performance > "${governor}" || true
done

sysctl --system >/dev/null
systemctl daemon-reload
update-grub

echo
echo "RT tuning staged successfully."
echo "User: ${TARGET_USER}"
if [ -n "${RT_CPUS}" ]; then
  echo "Isolated CPUs: ${RT_CPUS}"
else
  echo "CPU isolation skipped because only one CPU is online."
fi
echo "Reboot is required for kernel command-line changes."
