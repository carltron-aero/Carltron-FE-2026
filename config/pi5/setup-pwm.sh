#!/bin/sh
# Export the four channels and give the pwm group access to their controls.
set -eu

chip=${1:-/sys/class/pwm/pwmchip0}
for channel in 0 1 2 3; do
    directory="$chip/pwm$channel"
    if [ ! -d "$directory" ]; then
        printf '%s\n' "$channel" > "$chip/export"
    fi

    # Export can return before all channel attributes appear.
    retries=0
    until [ -e "$directory/polarity" ]; do
        if [ "$retries" -ge 10 ]; then
            printf 'PWM channel %s unavailable under %s\n' "$channel" "$chip" >&2
            exit 1
        fi
        sleep 0.1
        retries=$((retries + 1))
    done

    chown root:pwm "$directory" "$directory/period" "$directory/duty_cycle" \
        "$directory/enable" "$directory/polarity"
    chmod 0770 "$directory"
    chmod 0660 "$directory/period" "$directory/duty_cycle" \
        "$directory/enable" "$directory/polarity"
done
