# Compass and TAK operation

## Compass reference and calibration

The compass uses the LIS3MDL magnetometer, LSM6DS3TR-C accelerometer and gyro,
and the SensorFusion Mahony filter. Its tilt projection assumes that both
sensors report vectors in the same right-handed coordinate frame. It retains
the existing heading sign convention. Neither sensor alignment nor cap-forward
orientation can be established from the source code alone.

`declAngleRad` is magnetic declination in radians, positive east and negative
west. The displayed heading is magnetic heading plus `compassOffset` and
declination, normalized to 0–360 degrees. Existing offsets are retained; after
upgrading, an existing heading changes by the configured declination. Use a
current local declination value; it changes with location and time.

The Set North action uses the latest unfiltered magnetic reading to zero the
magnetic reference, and then applies declination. If the device points at
magnetic north when the action is used, the displayed heading is the local
declination, not zero. Set North fails if there is no valid compass sample.

The built-in magnetometer calibration collects hard-iron offsets while the
device is rotated. Rotate it through all three axes and keep it away from
motors and other magnetic interference. Calibration rejects an axis whose
observed range is under 5 microtesla. It does not estimate soft-iron
distortion: the `magSoftIron` calibration matrix defaults to identity and is
preserved when present in calibration JSON. A rejected calibration remains
uncalibrated and is reported on the serial console.

### Hardware verification

1. Establish the positive axes of both installed sensors from their orientation
   markings and board documentation; identify cap-forward and check whether
   the sensor frames align. The firmware does not automatically remap axes.
2. Calibrate, set local declination, and compare the level cap at several
   cardinal directions against a reliable true-north reference. Check that
   heading increases in the intended clockwise direction.
3. Keep the cap pointed at the same reference while applying positive and
   negative roll, pitch, and combined tilts. Repeat at several headings and
   away from magnetic disturbances. Record the observed heading variation.
4. If the frames or direction do not match, establish the actual mounting
   transform before changing the algorithm. Synthetic tests alone cannot
   establish physical alignment or absolute accuracy.

GPS navigation is paused when no valid, recent location is available. The
last known coordinates remain stored but are not used to generate guidance or
TAK position reports until a fresh location is received.

## TAK TLS and reconnect

TAK connection work runs in its own task, so a DNS lookup or TLS handshake
does not block the navigation loop. A failed initial connection or dropped
connection enters the configured reconnect cycle. The first retry uses
`takReconnectInitialDelayMs`; subsequent retries use the configured multiplier
and maximum delay. Retries stop when `takReconnectMaxDurationMs` expires; zero
means no duration limit. Manual disconnect suppresses retries. A connection
attempt may still be in progress when a disconnect or settings request arrives:
the API returns HTTP 503 with a retry message instead of racing the TLS client.

Server certificate verification is enabled by default. Configure a CA chain and
a TLS server name matching the server certificate. Client certificate mode
also requires verification in this ESP32 implementation; the client
certificate and key must match. Disabling verification is an explicit existing
option, not an automatic fallback. NTP supplies system time when available;
valid recent GPS UTC can initialize the clock when it is not synchronized.

The certificate diagnostics endpoint performs multiple live connection probes
and can block the web-server callback while they run. Avoid invoking it during
normal operation. Connection failure details and retry state are available
through TAK status when the service is not busy.

For on-device validation, use an authorized TAK test server and test a valid
CA/name/client pair, wrong CA, wrong server name, expired certificates, missing
or mismatched client keys, unavailable time, startup failure, WiFi interruption
and recovery, retry expiry, and manual disconnect. During a slow handshake,
verify compass updates and haptic/LED guidance remain responsive. Do not copy
private keys or credentials into test logs.

## Host-side regression checks

After PlatformIO has installed the project's existing dependencies, from the
project root:

```sh
g++ -std=c++11 -Wall -Wextra -Werror test/test_logic.cpp -o /tmp/hapticap-test-logic
/tmp/hapticap-test-logic
g++ -std=c++11 -Itest/support -I.pio/libdeps/esp32dev/SensorFusion/src \
  test/test_fusion.cpp .pio/libdeps/esp32dev/SensorFusion/src/SensorFusion.cpp \
  -o /tmp/hapticap-test-fusion
/tmp/hapticap-test-fusion
pio run -e esp32dev
```

The first test covers heading geometry, declination, UTC conversion and retry
timing. The second runs the actual SensorFusion library with synthetic tilted
sensor measurements. Neither replaces tests with the assembled hardware or a
live TAK server.
