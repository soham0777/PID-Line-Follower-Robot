# Earlier and incomplete sketches

Compiled for Arduino Nano (arduino:avr 1.8.8, arduino-cli 1.6.0) on 9 Dec 2026. **None of these builds as it stands.**

| Sketch | Why it does not build |
|---|---|
| `8IR_sensor_reading` | calls `read_black_line()`; the only copy (in `../8IR_MUX_PID_Turns/`) expects globals this sketch does not declare |
| `8IR_MUX_Motor` | same, plus `motor()` |
| `8IR_MUX_PID_Algorithm` | the helper `PID_Controller()` uses `direction`, `led` and `delay_before_turn`, which this sketch does not declare |
| `8IR_MUX_PID_Part-06` | calls `distance()` and `stop()`, which are not anywhere in this repository |

They are kept as the step-by-step history of the build. Use [`../8IR_MUX_PID_Turns/`](../8IR_MUX_PID_Turns/) to flash the robot.
