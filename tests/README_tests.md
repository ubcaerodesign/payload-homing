# Payload test sketches

Each folder is a standalone sketch. Run these from the repo root.

    FQBN=esp32:esp32:esp32s3:CDCOnBoot=cdc
    arduino-cli compile --fqbn $FQBN tests/motor_test
    arduino-cli upload -p /dev/ttyACM0 --fqbn $FQBN tests/motor_test
    arduino-cli monitor -p /dev/ttyACM0

Swap `motor_test` for `detector_test` or `wireless_test`. Flash with the battery off.
Reflash the flight firmware (repo root) when you're done.

## motor_test

Prop the payload up with the wheels free. Motors need power.

| key | action |
|-----|--------|
| 1 2 3 | one motor, positive then negative |
| a | all three motors, one after another |
| t | all three positive together |
| w u | winch in / out for 1 s |
| + - | change duty |
| s | stop |

Pass: every wheel turns both ways. With `t`, all three push the payload around the same
rotational direction. If one disagrees, check its wiring or `MOTOR_SIGN`.

## detector_test

Pass:
1. No row says STUCK or FLAT.
2. Hold a beacon close to each detector in turn. Its beacon column (500 / 800 / 1340 Hz)
   should jump well above where it sits with the beacon off.
3. Walking around the ring, the responding row should go d0, d1, ... d15 in order.

A number that moves is not proof on its own: a disconnected pin can also read noise.
`best` is the biggest swing seen since you last pressed `r`.

## wireless_test

Flash over USB once. It measures ADC2 for a few seconds with the radio off, then starts
the access point `payload-test` (password in the sketch; change it).

    nc 192.168.4.1 23          # telemetry

Flash wirelessly while joined to that network:

    arduino-cli compile --fqbn $FQBN tests/wireless_test
    arduino-cli upload -p 192.168.4.1 --protocol network --fqbn $FQBN --upload-field password=change-me-123 tests/wireless_test

Only firmware that includes the OTA code can be reflashed wirelessly. If you OTA a sketch
without it (including the other two tests or the current flight firmware), you need USB again.

Compare the RADIO OFF line with the WIFI ON lines: with nobody joined, joined, and while
running `ping 192.168.4.1`.
