# Android touch harness

Proves the Android-native touch layer (`shim/src/android_touch.c`) on Linux
with synthetic touch events — no SDL, no game, no device.

```sh
gcc -std=c11 -Wall -Wextra -I../../shim/include -o android_touch_test \
    android_touch_test.c ../../shim/src/android_touch.c -lm
./android_touch_test   # exit 0 = all tests pass
```

What it asserts (ground truth is derived in `android_touch.c`):
- full-width look drag = ~1276 counts = ~191 deg (2400 counts/turn, bench.c)
- re-anchor: no view jump on finger-down or recycled finger id
- every button down/up; FIRE drag aims while firing; look drag never fires
- joystick dead zone, 0.35 engage / 0.22 release hysteresis, diagonal, knob clamp
- SPLIT mode (stick zone / aim) and multi-touch move+fire
- old-port controls: left Fire fire-only, button roles kept by id,
  floating stick zone (left 42% below 30% height), touch sensitivity
- menu tap focus+activate, empty space inert, drag inert, over-long tap inert
- value rows: LEFT/RIGHT by third, 2-poll key hold
- dialog buttons: focus + steered real click on cursor arrival, 8-poll hold
- map computer: drag counts, tap seek+click, Map button closes it
- mode reset clears all state; between-polls fast tap is not lost
