# L298N PWM bench test

Open `l298n_pwm_test.ino` in the Arduino IDE, select **Arduino Uno**, and upload with the motor supply disconnected. Close Arduino Serial Monitor and double-click [Start PWM Recorder.cmd](Start%20PWM%20Recorder.cmd). Enter the Uno's COM port from the IDE. Wait for the sketch header before powering the motor supply. The recorder saves a dated `.txt` file in the `logs` folder next to the sketch.

## Wiring

| Signal | Uno R3 pin |
| --- | --- |
| L298N ENA | D6 |
| L298N IN1 | D7 |
| L298N IN2 | D8 |
| Built-in motor encoder A | D2 |
| Built-in motor encoder B | D3 |

Remove the L298N **ENA** jumper for PWM and connect the Uno, encoder, and driver grounds. Use the encoder supply and signal levels verified for your motor. With USB powering the Uno, disconnect the buck feed to the Uno’s 5 V pin. The driver still needs its correct logic supply. Secure the motor, uncouple the pendulum arm, and keep the output shaft free to turn. [Project wiring notes](../../wiring/wiring-notes.md) · [Arduino Uno interrupts](https://docs.arduino.cc/language-reference/en/functions/external-interrupts/attachInterrupt)

## Commands

| Command | Action |
| --- | --- |
| `F 20` | Start a forward trial at 20% duty |
| `R 20` | Start a reverse trial at 20% duty |
| `S` | Disable the bridge and let the shaft coast |
| `C 1234.5` | Enter measured encoder counts per gearbox output revolution. The number here is only an example. |
| `C 0` | Log raw counts with the RPM column blank |
| `Z` | Zero the displayed encoder count while drive is off |
| `M 1 11.9 0.23` | Save measured supply voltage and current for trial 1. Use your own readings. |
| `NOTE resistance leads 0.3 ohm motor 6.3, 6.4, 6.3 ohm` | Add manual measurements or observations to the text file. |
| `Q` | Send stop, close the serial port, and save the recording. |
| `N` | Print the current encoder count |

Send one command at a time. Replace `20` with the duty you want to try, starting low for a threshold test. Each trial runs for up to six seconds and stops early if the encoder shows no movement for 1.2 seconds. Let the shaft come to rest before the next command. D6 uses the Uno’s standard PWM frequency of approximately 980 Hz. [Arduino PWM reference](https://github.com/arduino/reference-en/blob/master/Language/Functions/Analog%20IO/analogWrite.adoc)

## Calibrate RPM and collect data

The sketch counts changes on both encoder signals. Enter the counts for that decoding method at the **gearbox output shaft**. To measure it, use `Z`, index the output shaft through several complete turns with the drive disabled if it turns freely, and use `N` to read the count. Divide the absolute count by the number of turns. If the gearbox resists hand rotation, use an optical tachometer during a steady PWM trial and compute `counts per revolution = 60000 × |delta_counts| / (window_ms × tachometer RPM)`. Average several steady samples before setting the result with `C`.

The CSV rows include the commanded direction, actual PWM duty, sample window, signed encoder count change, and output RPM magnitude. Use the `sample` rows for steady readings. Use `M` to attach the measured L298N supply voltage and supply current to each trial number, then send the complete `.txt` file from `logs`.
