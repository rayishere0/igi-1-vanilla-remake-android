# Android touch harness

Proves the old completed IGI 1 port's touch roles (`shim/src/android_touch.c`)
on Linux with synthetic touch events — no SDL, no game, no device.

```sh
gcc -std=c11 -Wall -Wextra -I../../shim/include -o android_touch_test \
    android_touch_test.c ../../shim/src/android_touch.c -lm
./android_touch_test   # exit 0 = all tests pass
```

Asserts: every old-port Play button, layout-order hit priority, right-Fire
drag-aim vs left-Fire fire-only, floating stick zone/origin, 0.35/0.22
hysteresis, diagonal/clamp, second-left-finger look, 3/4+1/4 look
smoothing with carried sub-count remainder (slow-drag total), same-poll
button release once the press was sent, shared-button release, ended
look finger's final delta, mode-change ignored fingers + release,
down+up between polls (press held one extra poll, never lost), the
70 ms tap-hold >=2-sample bound at 30 Hz, and inert Computer/Cutscene button routing (raw bridge / hold-to-skip own
those modes).
